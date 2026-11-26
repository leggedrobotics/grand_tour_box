#!/usr/bin/env python3
"""Inspection: every IMU of the mission seen in the robot frame (base), against the CPT7.

The box is rigid, so every IMU must measure the same rotation as the CPT7 once both are expressed in base through the
static TF of the frame they carry in the release (mapping frame override, else the message frame). Per IMU:
  lag       time shift that best aligns the gyro with the CPT7's (from the gyro magnitude first, so a wrong frame
            cannot hide it), for the mission and in 30 s windows (clock offsets, drift, steps)
  axes      angle between the TF rotation and the rotation fitted to the gyro data (wrong extrinsic, swapped axes);
            when it fails, the TF frame whose orientation matches the data is named
  scale     gyro gain against the CPT7 on the fitted axes (deg/s vs rad/s, wrong scale factor)
  gravity   mean specific force over the mission, through the TF: same direction as the CPT7's
  |g|       its magnitude near 9.81 m/s^2 (g instead of m/s^2)
Figures: imu_summary.png (scorecard), imu_gyro_robot_frame.png (gyro x/y/z over the most dynamic 10 s, raw stamps),
imu_lag_over_time.png; numbers in imu_agreement.json. Exits 1 when an IMU FAILs.
"""
from pathlib import Path
import sys

import numpy as np
from scipy.signal import butter, sosfiltfilt
from scipy.spatial.transform import Rotation

from box_auto.utils import MISSION_DATA
from box_auto.utils import imu_frames
from box_auto.utils import inspection as ins
from box_auto.utils.imu_frames import angle, fit_rotation, lag_seconds, read_imu, resample

IMUS = [  # name, bags in order of preference, topic
    ("CPT7", ["*_cpt7_raw_intrinsics.bag", "*_cpt7_raw_imu.bag"], "/gt_box/cpt7/offline_from_novatel_logs/imu"),
    ("STIM320", ["*_jetson_stim_intrinsics.bag", "*_jetson_stim.bag"], "/gt_box/stim320/imu"),
    ("ADIS16475", ["*_jetson_adis_intrinsics.bag", "*_jetson_adis.bag"], "/gt_box/adis16475_node/imu"),
    ("Alphasense", ["*_nuc_alphasense_intrinsics.bag", "*_nuc_alphasense.bag"], "/gt_box/alphasense_driver_node/imu"),
    ("Livox", ["*_nuc_livox_intrinsics.bag", "*_nuc_livox.bag"], "/gt_box/livox/imu_si_compliant"),
    ("ZED2i", ["*_jetson_zed_sensors_intrinsics.bag", "*_jetson_zed_sensors_*fixed.bag"], "/gt_box/zed2i_recording_driver/imu"),
    ("AP20", ["*_jetson_ap20_intrinsics.bag", "*_jetson_ap20_synced.bag"], "/gt_box/ap20/imu"),
    ("ANYmal", ["*_lpc_anymal_imu.bag"], "/sensors/imu"),
]
RATE = imu_frames.RATE  # Hz, common grid
WINDOW, STEP = 30.0, 10.0  # s, sliding lag
LIMITS = dict(axes_deg=(2.0, 5.0), scale_pct=(3.0, 6.0), lag_ms=(5.0, 20.0), lag_spread_ms=(5.0, 20.0),
              gravity_deg=(2.0, 5.0), g_error=(0.3, 1.0))
G = 9.80665
OUT = "inspection/imus"
WASH = "#eeeeea"


def band(values):
    """Zero-phase 0.2-25 Hz band-pass for lag estimates: content above the 100 Hz CPT7's 50 Hz Nyquist biases a broadband
    correlation (box_auto.utils.stim_offset); a zero-phase filter shifts no lag."""
    return sosfiltfilt(butter(4, (0.2, 25.0), btype="bandpass", fs=imu_frames.RATE, output="sos"), values, axis=0)


def closest_frame(tree, fitted, exclude):
    """The TF frame (other than `exclude`) whose orientation is nearest to the fitted data axes."""
    return imu_frames.matching_frame(tree, fitted, [f for f in tree.frames if f != exclude])


def analyse(mission):
    tree = imu_frames.tree_with_zed_aliases([ins.find(mission, "*_tf_minimal.bag"), ins.find(mission, "*_tf_model.bag")])
    frames = ins.release_frames()
    loaded = {}
    for name, patterns, topic in IMUS:
        path = ins.find(mission, *patterns, required=False)
        if path is None:
            continue
        t, gyro, acc, frame = read_imu(path, topic)
        if len(t) >= 100:
            loaded[name] = dict(name=name, bag=path.name, topic=topic, message_frame=frame, frame=frames.get(topic, frame),
                                t=t, gyro=gyro, acc=acc)
    if "CPT7" not in loaded:
        raise SystemExit("No CPT7 IMU in the mission: nothing to compare against")
    start = min(item["t"][0] for item in loaded.values())
    for item in loaded.values():
        try:
            item["R"] = tree.transform("base", item["frame"])[:3, :3]  # base <- imu
        except KeyError:
            item["R"] = None
    reference = loaded["CPT7"]
    if reference["R"] is None:
        raise SystemExit(f"CPT7 frame {reference['frame']} is not in the TF tree")
    results = []
    for name, item in loaded.items():
        row = dict(imu=name, bag=item["bag"], topic=item["topic"], message_frame=item["message_frame"], frame=item["frame"],
                   rate_hz=round(float((len(item["t"]) - 1) / (item["t"][-1] - item["t"][0])), 1), in_tf=item["R"] is not None)
        checks = {}
        lo, hi = max(item["t"][0], reference["t"][0]) + 1.0, min(item["t"][-1], reference["t"][-1]) - 1.0
        grid = np.arange(lo, hi, 1.0 / RATE)
        ref_gyro = resample(reference["t"], reference["gyro"], grid) @ reference["R"].T  # base
        ref_acc = resample(reference["t"], reference["acc"], grid) @ reference["R"].T
        own = resample(item["t"], item["gyro"], grid)  # own frame
        if name == "CPT7":
            row.update(lag_ms=0.0, correlation=1.0, axes_deg=0.0, scale=1.0, windows=[], lag_spread_ms=0.0)
            fitted = item["R"].T
        else:
            magnitude = lambda values: np.linalg.norm(values, axis=1)[:, None]
            lag, _ = lag_seconds(magnitude(ref_gyro), magnitude(own))  # rotation-free first guess
            fitted = fit_rotation(ref_gyro, resample(item["t"], item["gyro"], grid + lag))  # own <- base
            ref_band, own_band = band(ref_gyro), band(own @ fitted)
            lag, correlation = lag_seconds(ref_band, own_band)  # refined on the fitted axes, in band
            aligned = resample(item["t"], item["gyro"], grid + lag) @ fitted  # own data, in base, time-aligned
            scale = float(np.sum(aligned * ref_gyro) / np.sum(ref_gyro * ref_gyro))
            windows = []
            for w0 in np.arange(grid[0], grid[-1] - WINDOW, STEP):
                part = (grid >= w0) & (grid < w0 + WINDOW)
                if np.linalg.norm(ref_gyro[part].std(0)) < 0.03:
                    continue  # standing still: no lag information
                w_lag, w_corr = lag_seconds(ref_band[part], own_band[part])
                if w_corr > 0.5:
                    windows.append([round(float(w0 + WINDOW / 2 - start), 1), round(1e3 * w_lag, 2)])
            spread = float(np.ptp([w[1] for w in windows])) if len(windows) > 1 else float("nan")
            row.update(lag_ms=1e3 * lag, correlation=correlation, scale=scale, lag_spread_ms=spread, windows=windows,
                       fitted_rpy_deg=np.round(Rotation.from_matrix(fitted.T).as_euler("xyz", degrees=True), 2).tolist())
            checks["scale"] = ins.grade(100 * (scale - 1), *LIMITS["scale_pct"])
            checks["lag"] = ins.grade(1e3 * lag, *LIMITS["lag_ms"]) if correlation > 0.5 else "CHECK"
            checks["lag drift"] = ins.grade(spread, *LIMITS["lag_spread_ms"])
        if item["R"] is None:
            checks["frame"] = "FAIL"
            row["axes_deg"] = float("nan")
        else:
            if name != "CPT7":
                row["axes_deg"] = angle(item["R"].T, fitted)
                checks["axes"] = ins.grade(row["axes_deg"], *LIMITS["axes_deg"])
            acc = resample(item["t"], item["acc"], grid) @ item["R"].T
            g_ref, g_imu = ref_acc.mean(0), acc.mean(0)
            row["gravity_deg"] = float(np.degrees(np.arccos(np.clip(g_ref @ g_imu / np.linalg.norm(g_ref) / np.linalg.norm(g_imu), -1, 1))))
            checks["gravity"] = ins.grade(row["gravity_deg"], *LIMITS["gravity_deg"])
        row["g_mps2"] = float(np.linalg.norm(resample(item["t"], item["acc"], grid).mean(0)))
        checks["|g|"] = ins.grade(row["g_mps2"] - G, *LIMITS["g_error"])
        why = []
        if checks.get("frame") == "FAIL":
            why.append(f"frame {item['frame']} is not in the TF tree")
        if checks.get("axes") in ("CHECK", "FAIL") or checks.get("frame") == "FAIL":
            match, value = closest_frame(tree, fitted, item["frame"])
            row["data_axes_match"] = dict(frame=match, deg=round(value, 2))
            why.append(f"data axes are {row.get('axes_deg', float('nan')):.0f}° from {item['frame']}; they match {match} ({value:.1f}°)")
        if checks.get("scale") in ("CHECK", "FAIL"):
            why.append(f"gyro reads {100 * (row['scale'] - 1):+.1f}% vs the CPT7")
        if checks.get("lag") in ("CHECK", "FAIL"):
            why.append(f"stamps {row['lag_ms']:+.0f} ms off the CPT7's")
        if checks.get("lag drift") in ("CHECK", "FAIL"):
            why.append(f"lag wanders by {row['lag_spread_ms']:.0f} ms over the mission")
        if checks.get("|g|") in ("CHECK", "FAIL"):
            why.append(f"|g| = {row['g_mps2']:.2f} m/s²")
        if checks.get("gravity") in ("CHECK", "FAIL") and checks.get("axes") not in ("CHECK", "FAIL"):
            why.append(f"gravity {row['gravity_deg']:.1f}° from the CPT7's (accelerometer bias or tilt)")
        row["why"] = "; ".join(why) or "agrees with the CPT7"
        row.update(checks=checks, verdict=ins.worst(checks.values()))
        results.append(row)
    return loaded, results, start, tree


def plot_summary(plt, results, subtitle, verdict, folder, tf_note):
    names = [r["imu"] for r in results]
    y = np.arange(len(results))[::-1]
    height = 1.95 + 0.42 * len(results) + (0.25 if tf_note else 0)
    fig = plt.figure(figsize=(13.5, height))
    ins.header(fig, "IMUs in the robot frame", subtitle, verdict)
    columns = [("axes_deg", "Gyro axes vs TF", "°", LIMITS["axes_deg"]),
               ("scale_pct", "Gyro scale vs CPT7", "%", LIMITS["scale_pct"]),
               ("lag_ms", "Time lag vs CPT7", "ms", LIMITS["lag_ms"]),
               ("gravity_deg", "Gravity vs CPT7", "°", LIMITS["gravity_deg"])]
    left, width, gap = 0.1, 0.168, 0.03
    top, bottom = 1 - 1.12 / height, (0.85 + (0.25 if tf_note else 0)) / height
    for c, (key, label, unit, (ok, check)) in enumerate(columns):
        ax = fig.add_axes([left + c * (width + gap), bottom, width, top - bottom])
        values = [abs(100 * (r["scale"] - 1)) if key == "scale_pct" and "scale" in r else abs(r.get(key, np.nan)) for r in results]
        finite = [v for v in values if np.isfinite(v)]
        limit = min(max([check * 1.3] + [v * 1.18 for v in finite]), check * 4)
        ax.axvspan(0, ok, color=WASH, zorder=0, lw=0)
        ax.axvline(check, color=ins.MUTED, lw=0.6, zorder=1)
        for yi, value, row in zip(y, values, results):
            if not np.isfinite(value):
                ax.text(0.02 * limit, yi, "no TF frame" if key in ("axes_deg", "gravity_deg") else "–", va="center",
                        fontsize=7.5, color=ins.MUTED)
                continue
            shown = min(value, limit)
            ax.barh(yi, shown, height=0.46, color=ins.SERIES[0], zorder=2)
            text = f"{value:.1f}" if value < 100 else f"{value:.0f}"
            if key == "lag_ms" and np.isfinite(row.get("lag_spread_ms", np.nan)) and row["imu"] != "CPT7":
                text = f"{row['lag_ms']:+.1f}  ±{row['lag_spread_ms'] / 2:.1f}"
            ax.text(shown + 0.02 * limit, yi, text + ("  ›" if value > limit else ""), va="center", fontsize=7.5, color=ins.INK)
        ax.set_xlim(0, limit)
        ax.set_ylim(-0.6, len(results) - 0.4)
        ax.set_yticks(y)
        ax.set_yticklabels(names if c == 0 else [], fontsize=9, color=ins.INK)
        ax.tick_params(axis="y", length=0)
        ax.grid(axis="y", visible=False)
        ax.set_title(label, fontsize=9.5, pad=16)
        ax.text(0, 1.012, f"band: OK ≤ {ok:g} {unit} · line: FAIL > {check:g} {unit}", transform=ax.transAxes, fontsize=6.8,
                color=ins.MUTED, va="bottom")
        ax.set_xlabel(unit)
    for yi, row in zip(y, results):
        ins.chip(fig, left + 4 * (width + gap) - 0.005, bottom + (yi + 0.5) / len(results) * (top - bottom), row["verdict"],
                 size=7.5, ha="left", va="center")
    if tf_note:
        fig.text(0.012, 0.3 / height, tf_note, ha="left", va="bottom", fontsize=7.5, color=ins.INK_2, wrap=True)
    ins.footer(fig, "imu_agreement.py")
    return ins.save(fig, folder / "imu_summary.png")


def plot_gyro(plt, loaded, results, start, subtitle, folder):
    reference = loaded["CPT7"]
    rows = [r for r in results if r["imu"] != "CPT7"]
    t, gyro = reference["t"], reference["gyro"] @ reference["R"].T
    energy = np.convolve(np.linalg.norm(gyro - np.median(gyro, 0), axis=1), np.ones(1000) / 1000, mode="same")
    center = t[int(np.argmax(energy))]
    window = (center - 5.0, center + 5.0)
    height = 1.6 + 0.95 * len(rows)
    fig, axes = plt.subplots(len(rows), 3, figsize=(13.5, height), sharex=True, squeeze=False)
    fig.subplots_adjust(left=0.1, right=0.845, top=1 - 1.1 / height, bottom=0.55 / height, hspace=0.28, wspace=0.13)
    ins.header(fig, "Gyro in the robot frame", subtitle + " · most dynamic 10 s, raw stamps · gray: CPT7 · blue: the IMU through its TF frame")
    ref_mask = (t >= window[0]) & (t <= window[1])
    for i, row in enumerate(rows):
        item = loaded[row["imu"]]
        mask = (item["t"] >= window[0]) & (item["t"] <= window[1])
        for k, axis in enumerate("xyz"):
            ax = axes[i, k]
            ax.plot(t[ref_mask] - start, gyro[ref_mask, k], color=ins.AXIS, lw=1.7, zorder=2)
            if item["R"] is not None:
                ax.plot(item["t"][mask] - start, (item["gyro"][mask] @ item["R"].T)[:, k], color=ins.SERIES[0], lw=0.8, zorder=3)
            ax.tick_params(labelsize=6.5)
            if i == 0:
                ax.set_title(f"ω{axis} in base (rad/s)", fontsize=8.5)
            if k == 0:
                ax.set_ylabel(row["imu"], rotation=0, ha="right", va="center", fontsize=9, color=ins.INK, labelpad=10)
        text = f"lag {row['lag_ms']:+.1f} ms · scale {row['scale']:.3f}\naxes {row.get('axes_deg', np.nan):.1f}° from {row['frame']}"
        axes[i, 2].text(1.04, 0.66, text, transform=axes[i, 2].transAxes, fontsize=7.3, color=ins.INK_2, va="center")
        ins.chip(axes[i, 2], 1.04, 0.16, row["verdict"], size=7, ha="left", va="center")
    for ax in axes[-1]:
        ax.set_xlabel("mission time (s)")
    ins.footer(fig, "imu_agreement.py")
    return ins.save(fig, folder / "imu_gyro_robot_frame.png")


def plot_lag(plt, results, start, end, subtitle, folder):
    rows = [r for r in results if r["imu"] != "CPT7"]
    ok, check = LIMITS["lag_ms"]
    height = 1.5 + 0.72 * len(rows)
    fig, axes = plt.subplots(len(rows), 1, figsize=(13.5, height), sharex=True, squeeze=False)
    fig.subplots_adjust(left=0.1, right=0.9, top=1 - 1.1 / height, bottom=0.55 / height, hspace=0.32)
    ins.header(fig, "Time lag vs CPT7 over the mission", subtitle + f" · gyro cross-correlation in 30 s windows · band ±{ok:g} ms")
    for ax, row in zip(axes[:, 0], rows):
        windows = np.array(row["windows"]) if row.get("windows") else np.zeros((0, 2))
        ax.axhspan(-ok, ok, color=WASH, zorder=0, lw=0)
        ax.axhline(0, color=ins.AXIS, lw=0.6, zorder=1)
        span = check
        if len(windows):
            ax.plot(windows[:, 0], windows[:, 1], color=ins.SERIES[0], lw=1.0, zorder=3)
            ax.scatter(windows[:, 0], windows[:, 1], s=10, color=ins.SERIES[0], edgecolor=ins.SURFACE, linewidth=0.9, zorder=4)
            span = max(check, float(np.max(np.abs(windows[:, 1]))) * 1.25)
        ax.set_ylim(-span, span)
        ax.set_xlim(0, end - start)
        ax.set_ylabel(row["imu"], rotation=0, ha="right", va="center", fontsize=9, color=ins.INK, labelpad=10)
        ax.text(1.01, 0.5, f"{row['lag_ms']:+.1f} ms", transform=ax.transAxes, va="center", fontsize=8, color=ins.INK_2)
        ax.tick_params(labelsize=6.5)
    axes[-1, 0].set_xlabel("mission time (s)")
    ins.footer(fig, "imu_agreement.py")
    return ins.save(fig, folder / "imu_lag_over_time.png")


def main():
    mission = Path(MISSION_DATA)
    folder = mission / OUT
    folder.mkdir(parents=True, exist_ok=True)
    loaded, results, start, tree = analyse(mission)
    end = max(item["t"][-1] for item in loaded.values())
    verdict = ins.worst(r["verdict"] for r in results)
    prefix = ins.mission_prefix(mission)
    subtitle = f"{ins.mission_name(mission)} · {prefix} · {len(results)} IMUs, through tf_minimal + tf_model"
    conflicts = tree.unique_conflicts()
    tf_note = (f"TF: {len(conflicts)} frame{'s' * (len(conflicts) > 1)} with two parents in {conflicts[0]['bag'].split('_', 1)[-1]}: "
               + ", ".join(f"{c['child']} ({' / '.join(c['parents'])})" for c in conflicts[:3])
               + (f" and {len(conflicts) - 3} more" if len(conflicts) > 3 else "")) if conflicts else ""
    plt = ins.style()
    figures = [plot_summary(plt, results, subtitle, verdict, folder, tf_note), plot_gyro(plt, loaded, results, start, subtitle, folder),
               plot_lag(plt, results, start, end, subtitle, folder)]
    ins.write_report(folder, "imu_agreement", dict(check="imu_agreement", mission=ins.mission_name(mission), prefix=prefix, verdict=verdict,
                                                   limits=LIMITS, tf_conflicts=conflicts, imus=results,
                                                   figures=[f.name for f in figures if f]))
    for row in results:
        print(f"{row['imu']:11s} {row['verdict']:5s} {row['why']}")
    print(f"IMU agreement: {verdict}")
    return 1 if verdict == "FAIL" else 0


if __name__ == "__main__":
    sys.exit(main())
