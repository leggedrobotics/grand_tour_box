#!/usr/bin/env python3
"""Estimate a fixed rotation correction of the robot's VLP-16 against the box, pooled over many missions of one
deployment, from RAW bags (read only).

Per mission, at evenly spread moments: the VLP-16 packets are decoded (utils/velodyne_vlp16.py), the reference box
lidar (Livox, recorded as points) is read, both are deskewed with the state estimator's 400 Hz pose and expressed in
base at the reference scan's time through the deployment's processed static TF (--tf: tf_minimal/tf_model of a
processed mission; the live-recorded box TF is not the release calibration). Yaw comes from above-ground structures
(coarse search of the share of VLP-16 points within 12 cm of the reference's, then a robust yaw + x/y ICP in the
horizontal plane), roll/pitch and the vertical offset from the floor both lidars see (cell-wise height differences).
Missions are pooled by a precision-weighted median; a correction is proposed only when every mission lies within
max(--max-spread-deg, 3 standard errors) of it.

Output (--output folder): lidar_extrinsics.json, lidar_extrinsics.png and a correction entry for
box_auto/cfg/extrinsic_corrections.yaml. Nothing is written next to the missions.

Usage: estimate_lidar_extrinsics.py --tf <box calibration TF> --missions <dir> [<dir> ...] --output <dir>
  --tf: the static box TF the processing uses for the deployment, e.g. its tf_minimal/tf_model, or the calibration
  bag update_calibration.py selects (box_calibration/.../tf_static_metadata_new_<n>.bag). Each mission's own
  *_lpc_tf.bag (robot URDF) is added automatically.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import rosbag
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from box_auto.utils import inspection as ins
from box_auto.utils.velodyne_vlp16 import decode_scan

VLP_PATTERNS = ("*_npc_velodyne.bag",)
VLP_TOPICS = ("/lidar/packets", "/anymal/velodyne/packets")
LIVOX = ("*_nuc_livox.bag", "/gt_box/livox/lidar")
SE = ("*_lpc_state_estimator.bag", "/state_estimator/pose_in_odom")
YAWS = np.round(np.arange(-4.0, 4.0001, 0.05), 3)
STRUCTURE = dict(z=(-0.2, 3.0), r=(2.0, 25.0))  # base frame, m
GROUND = dict(z=-0.3, r=(2.0, 10.0))


def topic_of(path, candidates):
    with rosbag.Bag(str(path)) as bag:
        topics = bag.get_type_and_topic_info().topics
    return next((t for t in candidates if t in topics), None)


sys.path.insert(0, str(Path(__file__).resolve().parent))
import lidar_camera_overlay as lc  # noqa: E402  (point-cloud field types, nearest-message lookup)


def livox_points(message):
    fields = {f.name: f for f in message.fields}
    dtype = np.dtype({"names": [f.name for f in message.fields], "formats": [lc.TYPES[f.datatype] for f in message.fields],
                      "offsets": [f.offset for f in message.fields], "itemsize": message.point_step})
    data = np.frombuffer(message.data, dtype=dtype, count=message.width * message.height)
    xyz = np.column_stack([data["x"], data["y"], data["z"]]).astype(np.float64)
    if "timestamp" in fields:
        stamps = data["timestamp"].astype(np.float64)
        stamps = stamps * 1e-9 if np.nanmedian(stamps) > 1e15 else stamps
    else:
        stamps = np.full(len(xyz), message.header.stamp.to_sec())
    keep = np.isfinite(xyz).all(1) & (np.linalg.norm(xyz, axis=1) > 1.0)
    return xyz[keep], stamps[keep]


def deskew(points, stamps, sensor_in_base, motion, t_ref):
    """Points (sensor frame, per-point times) in base at t_ref, through the robot's odometry."""
    stamps = np.clip(stamps, motion.t[0], motion.t[-1])
    poses = motion.matrices(stamps)  # odom <- base at each point time
    base_points = ins.apply(sensor_in_base, points)
    odom = np.einsum("nij,nj->ni", poses[:, :3, :3], base_points) + poses[:, :3, 3]
    return ins.apply(np.linalg.inv(motion.matrices([t_ref])[0]), odom)


def voxel(points, size=0.1):
    if not len(points):
        return points
    _, index = np.unique(np.floor(points / size).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(index)]


def structure(points):
    r = np.linalg.norm(points[:, :2], axis=1)
    keep = (points[:, 2] > STRUCTURE["z"][0]) & (points[:, 2] < STRUCTURE["z"][1]) & (r > STRUCTURE["r"][0]) & (r < STRUCTURE["r"][1])
    return voxel(points[keep])


def icp_yaw_xy(moving, reference, yaw0, iterations=20):
    """Yaw about base z and x/y shift of `moving` onto `reference` (structures): robust point-to-point ICP in the
    horizontal plane, started at the coarse yaw. Separates a rotation from a lever-arm error, which a yaw-only search
    would absorb differently in every scene."""
    kd = cKDTree(reference[:, :2])
    yaw, shift = np.radians(yaw0), np.zeros(2)
    for i in range(iterations):
        c, s_ = np.cos(yaw), np.sin(yaw)
        moved = moving[:, :2] @ np.array([[c, -s_], [s_, c]]).T + shift
        distance, index = kd.query(moved, distance_upper_bound=0.4 if i < 5 else 0.15, workers=4)
        ok = np.isfinite(distance)
        if ok.sum() < 50:
            return None
        a, b = moving[ok, :2], reference[index[ok], :2]
        ca, cb = a.mean(0), b.mean(0)
        H = (b - cb).T @ (a - ca)
        yaw = np.arctan2(H[1, 0] - H[0, 1], H[0, 0] + H[1, 1])
        shift = cb - ca @ np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]).T
    return float(np.degrees(yaw)), shift.tolist(), float(ok.mean())


def peak(curve):
    i = int(np.argmax(curve))
    if 0 < i < len(curve) - 1:
        a, b, c = curve[i - 1], curve[i], curve[i + 1]
        delta = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0.0
        return float(YAWS[i] + delta * (YAWS[1] - YAWS[0]))
    return float(YAWS[i])


def mission(path, tree, scans):
    vlp_bag = ins.find(path, *VLP_PATTERNS, required=False)
    livox_bag = ins.find(path, LIVOX[0], required=False)
    se_bag = ins.find(path, SE[0], required=False)
    if not (vlp_bag and livox_bag and se_bag):
        return dict(mission=path.name, skipped="needs VLP-16 packets, Livox points and the state estimator")
    vlp_topic = topic_of(vlp_bag, VLP_TOPICS)
    motion = ins.read_odometry(se_bag, SE[1])
    robot_tf = ins.find(path, "*_lpc_tf.bag", required=False)  # the robot's own URDF (base -> lidar) for this mission
    if robot_tf is not None:
        tree = ins.StaticTree([robot_tf] + tree.paths)  # the deployment's box calibration (--tf) overrides box frames
    base_from_livox = tree.transform("base", "livox_lidar")
    base_from_vlp = tree.transform("base", "velodyne_lidar" if "velodyne_lidar" in tree else "lidar")
    heading = np.unwrap(motion.r.as_euler("xyz")[:, 2])
    yaw_rate = np.gradient(heading, motion.t)  # rad/s, to tell an extrinsic (constant) from a time offset (∝ rate)
    moments = np.linspace(motion.t[0] + 10, motion.t[-1] - 10, scans)
    livox = lc.nearest_messages(livox_bag, LIVOX[1], moments)
    vlp = lc.nearest_messages(vlp_bag, vlp_topic, [m.header.stamp.to_sec() for m in livox.values()], window=0.2)
    rows, curves, example = [], [], None
    for message in livox.values():
        t_ref = message.header.stamp.to_sec()
        other = vlp.get(t_ref)
        if other is None or abs(other.header.stamp.to_sec() - t_ref) > 0.1:
            continue
        reference = deskew(*livox_points(message), base_from_livox, motion, t_ref)
        xyz, _, stamps = decode_scan(other)
        moving = deskew(xyz, stamps, base_from_vlp, motion, t_ref)
        rs, ms = structure(reference), structure(moving)
        if len(rs) < 300 or len(ms) < 150:
            continue
        kd = cKDTree(rs)
        curve = np.array([np.mean(kd.query(ms @ Rotation.from_euler("z", y, degrees=True).as_matrix().T,
                                           distance_upper_bound=0.12, workers=4)[0] < 0.12) for y in YAWS])
        fit_tilt = ins.floor_tilt(moving, reference, below=GROUND["z"], radius=(GROUND["r"][0], 12.0))
        tilt = list(fit_tilt[:2]) if fit_tilt else None
        z_offset = fit_tilt[2] if fit_tilt else None
        fit = icp_yaw_xy(ms, rs, peak(curve))
        if fit is None:
            continue
        rows.append(dict(t=t_ref, rate=float(np.interp(t_ref, motion.t, yaw_rate)), yaw=fit[0], shift=fit[1], inliers=fit[2],
                         yaw_search=peak(curve), tilt=tilt, z_offset=z_offset,
                         overlap_zero=float(curve[len(YAWS) // 2]), overlap_best=float(curve.max())))
        curves.append(curve)
        if example is None or len(ms) > len(example[1]):
            example = (rs, ms)
    if len(rows) < 5:
        return dict(mission=path.name, skipped=f"only {len(rows)} usable scan pairs")
    total = np.mean(curves, axis=0)
    yaws = np.array([r["yaw"] for r in rows])
    rates = np.array([r["rate"] for r in rows])
    design = np.column_stack([np.ones(len(rows)), rates])
    coef = np.linalg.lstsq(design, yaws, rcond=None)[0]
    residual = yaws - design @ coef
    coef_sd = np.sqrt(np.diag(np.linalg.pinv(design.T @ design)) * max(residual.var(), 1e-12))
    timing = abs(coef[1]) > 3 * coef_sd[1]  # per mission this is noisy; a real clock offset shows in the pooled value
    shifts = np.array([r["shift"] for r in rows])
    tilts = np.array([r["tilt"] for r in rows if r["tilt"] is not None]) if any(r["tilt"] for r in rows) else np.zeros((0, 2))
    return dict(mission=path.name, prefix=ins.mission_prefix(path), scans=len(rows),
                yaw_deg=float(np.median(yaws)), yaw_median_deg=float(np.median(yaws)),
                yaw_at_zero_rate_deg=float(coef[0]), yaw_at_zero_rate_sd_deg=float(coef_sd[0]),
                time_offset_ms=float(1e3 * np.radians(coef[1])), time_offset_sd_ms=float(1e3 * np.radians(coef_sd[1])), timing=bool(timing),
                yaw_search_deg=peak(total), shift_xy_m=np.median(shifts, axis=0).round(4).tolist(),
                shift_iqr_m=np.subtract(*np.percentile(shifts, [75, 25], axis=0)).round(4).tolist(),
                z_offset_m=float(np.median([r["z_offset"] for r in rows if r["z_offset"] is not None])) if any(r["z_offset"] is not None for r in rows) else float("nan"),
                yaw_scan_median_deg=float(np.median(yaws)), yaw_iqr_deg=float(np.subtract(*np.percentile(yaws, [75, 25]))),
                roll_deg=float(np.median(tilts[:, 0])) if len(tilts) else float("nan"),
                pitch_deg=float(np.median(tilts[:, 1])) if len(tilts) else float("nan"),
                tilt_iqr_deg=float(np.max(np.subtract(*np.percentile(tilts, [75, 25], axis=0)))) if len(tilts) else float("nan"),
                overlap_at_zero=float(total[len(YAWS) // 2]), overlap_at_best=float(total.max()), curve=total.round(4).tolist(),
                _example=example)


def plot(rows, pooled, folder, title):
    plt = ins.style()
    used = [r for r in rows if "yaw_deg" in r]
    fig = plt.figure(figsize=(13.5, 2.2 + 0.36 * len(used)))
    ins.header(fig, "VLP-16 against the box, per mission", title, pooled["verdict"])
    height = fig.get_figheight()
    names = [r["mission"].replace("second_day_chiyun_", "") for r in used]
    y = np.arange(len(used))[::-1]
    for c, (key, label) in enumerate((("yaw", "yaw (°)"), ("roll", "roll (°)"), ("pitch", "pitch (°)"))):
        ax = fig.add_axes([0.16 + c * 0.28, 0.6 / height, 0.24, 1 - 1.5 / height])
        values = np.array([r[f"{key}_deg"] for r in used])
        spread = np.array([r["yaw_iqr_deg"] if key == "yaw" else r["tilt_iqr_deg"] for r in used]) / 2
        ax.axvline(0, color=ins.AXIS, lw=0.7)
        ax.axvspan(pooled[key] - pooled["max_spread"] / 2, pooled[key] + pooled["max_spread"] / 2, color="#eeeeea", lw=0)
        ax.axvline(pooled[key], color=ins.SERIES[1], lw=1.4, label=f"pooled {pooled[key]:+.2f}°")
        ax.errorbar(values, y, xerr=spread, fmt="o", color=ins.SERIES[0], ms=5, mec=ins.SURFACE, mew=1.2, elinewidth=1.0, capsize=0)
        ax.set_yticks(y)
        ax.set_yticklabels(names if c == 0 else [], fontsize=8.5, color=ins.INK)
        ax.tick_params(axis="y", length=0)
        ax.grid(axis="y", visible=False)
        ax.set_title(label, fontsize=9.5)
        ax.legend(loc="lower right", fontsize=7.5)
    ins.footer(fig, "estimate_lidar_extrinsics.py · dots: mission medians, bars: half the per-scan IQR · band: allowed spread")
    return ins.save(fig, folder / "lidar_extrinsics.png")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--missions", nargs="+", type=Path)
    parser.add_argument("--tf", nargs="+", type=Path, help="Processed static TF of the deployment")
    parser.add_argument("--repool", type=Path, help="lidar_extrinsics.json of an earlier run: pool its missions again "
                        "(no decoding) with the current rules")
    parser.add_argument("--scans", type=int, default=40)
    parser.add_argument("--max-spread-deg", type=float, default=0.3,
                        help="Each mission median must lie within max(this, 3 standard errors) of the pooled value")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--name", default="anymal_vlp16", help="Correction name")
    args = parser.parse_args(argv)
    if not args.repool and not (args.missions and args.tf):
        parser.error("give --missions and --tf, or --repool")
    args.output.mkdir(parents=True, exist_ok=True)
    if args.repool:
        found = json.loads(args.repool.read_text())["missions"]
        for row in found:
            if "yaw_median_deg" in row:
                row["yaw_deg"] = row["yaw_median_deg"]
    else:
        tree = ins.StaticTree(args.tf)
        found = (mission(path, tree, args.scans) for path in args.missions)  # printed as each mission finishes
    rows = []
    for row in found:
        rows.append(row)
        rate = (f"; zero-rate {row['yaw_at_zero_rate_deg']:+.2f}±{row['yaw_at_zero_rate_sd_deg']:.2f}, time "
                f"{row['time_offset_ms']:+.1f}±{row['time_offset_sd_ms']:.1f} ms{' TIMING' if row['timing'] else ''}"
                if "time_offset_ms" in row else "")  # runs before the turn-rate regression lack these
        print(f"{row['mission']:40s} " + (row.get("skipped") or f"yaw {row['yaw_deg']:+.2f}° (scan IQR {row['yaw_iqr_deg']:.2f}; "
              f"search {row['yaw_search_deg']:+.2f}{rate}) "
              f"shift {row['shift_xy_m']} m dz {row['z_offset_m']:+.3f} m "
              f"roll {row['roll_deg']:+.2f}° pitch {row['pitch_deg']:+.2f}° · {row['scans']} scans · overlap "
              f"{row['overlap_at_zero']:.3f} -> {row['overlap_at_best']:.3f}"), flush=True)
    used = [r for r in rows if "yaw_deg" in r]
    if len(used) < 2:
        raise SystemExit("Fewer than two usable missions: no pooled estimate")
    pooled = {}
    for key in ("yaw", "roll", "pitch"):
        values = np.array([r[f"{key}_deg"] for r in used])
        iqr = np.array([r["yaw_iqr_deg"] if key == "yaw" else r["tilt_iqr_deg"] for r in used])
        sigma = np.maximum(iqr / 1.349 / np.sqrt([r["scans"] for r in used]), 0.03)  # standard error of each mission median
        weights = 1.0 / sigma ** 2
        order = np.argsort(values)
        cumulative = np.cumsum(weights[order]) / weights.sum()
        pooled[key] = float(values[order][np.searchsorted(cumulative, 0.5)])  # precision-weighted median
        pooled[f"{key}_spread"] = float(np.ptp(values))
        # consistent: every mission within max(spread limit, 3 standard errors) of the pooled value
        pooled[f"{key}_outliers"] = [r["mission"] for r, v, e in zip(used, values, sigma)
                                     if abs(v - pooled[key]) > max(args.max_spread_deg, 3 * e)]
    timed = [r for r in used if "time_offset_ms" in r]
    if timed:
        offsets = np.array([r["time_offset_ms"] for r in timed])
        weights_t = 1.0 / np.maximum(np.array([r["time_offset_sd_ms"] for r in timed]), 1.0) ** 2
        pooled["time_offset_ms"] = float(np.sum(weights_t * offsets) / weights_t.sum())
        pooled["time_offset_sd_ms"] = float(1.0 / np.sqrt(weights_t.sum()))
        pooled["clock_offset_suspected"] = bool(abs(pooled["time_offset_ms"]) > 3 * pooled["time_offset_sd_ms"])
    dz = np.array([r["z_offset_m"] for r in used])
    pooled["z_offset"], pooled["z_offset_spread"] = float(np.median(dz)), float(np.ptp(dz))
    shifts = np.array([r["shift_xy_m"] for r in used])
    pooled["shift_xy"], pooled["shift_xy_spread"] = np.median(shifts, axis=0).tolist(), np.ptp(shifts, axis=0).tolist()
    pooled["max_spread"] = args.max_spread_deg
    pooled["fixed"] = not any(pooled[f"{k}_outliers"] for k in ("yaw", "roll", "pitch"))
    pooled["verdict"] = "OK" if pooled["fixed"] else "CHECK"
    prefixes = sorted(r["prefix"] for r in used)
    correction = dict(name=args.name, parent="base", children=["velodyne_lidar", "lidar"],
                      valid_from=prefixes[0][:10] + "T00:00:00+00:00", valid_until=prefixes[-1][:10] + "T23:59:59+00:00",
                      rotation_rpy_deg=[round(pooled["roll"], 3), round(pooled["pitch"], 3), round(pooled["yaw"], 3)],
                      # the floor gives the height offset reliably (cell-wise, every mission); x/y from structures is
                      # reported in the evidence but not applied
                      translation_xyz_m=[0.0, 0.0, round(-pooled["z_offset"], 4)] if pooled["z_offset_spread"] <= 0.01 else [0.0, 0.0, 0.0],
                      evidence=dict(tool="estimate_lidar_extrinsics.py", reference="livox_lidar (box calibration)",
                                    missions={r["mission"]: [round(r["roll_deg"], 3), round(r["pitch_deg"], 3), round(r["yaw_deg"], 3)] for r in used},
                                    spread_deg=[round(pooled["roll_spread"], 3), round(pooled["pitch_spread"], 3), round(pooled["yaw_spread"], 3)],
                                    z_offset_m=round(pooled["z_offset"], 4), z_offset_spread_m=round(pooled["z_offset_spread"], 4),
                                    shift_xy_m=[round(v, 4) for v in pooled["shift_xy"]],
                                    shift_xy_spread_m=[round(v, 4) for v in pooled["shift_xy_spread"]]))
    title = f"{len(used)} missions · reference Livox (box calibration) · {sum(r['scans'] for r in used)} scan pairs"
    figure = plot(rows, pooled, args.output, title)
    report = dict(pooled=pooled, correction=correction, missions=[{k: v for k, v in r.items() if k != "_example"} for r in rows],
                  figure=figure.name)
    (args.output / "lidar_extrinsics.json").write_text(json.dumps(report, indent=1) + "\n")
    if timed:
        print(f"pooled time offset VLP-16 vs box (from yaw vs turn rate): {pooled['time_offset_ms']:+.1f} ± {pooled['time_offset_sd_ms']:.1f} ms"
              + (" -> CLOCK OFFSET SUSPECTED" if pooled["clock_offset_suspected"] else " (none)"))
    print(f"pooled: roll {pooled['roll']:+.3f}° pitch {pooled['pitch']:+.3f}° yaw {pooled['yaw']:+.3f}° "
          f"(spread {pooled['roll_spread']:.2f}/{pooled['pitch_spread']:.2f}/{pooled['yaw_spread']:.2f}°) -> "
          + ("fixed offset" if pooled["fixed"] else "NOT consistent across missions: "
             + "; ".join(f"{k} {pooled[k + '_outliers']}" for k in ("yaw", "roll", "pitch") if pooled[k + "_outliers"])))
    return 0 if pooled["fixed"] else 1


if __name__ == "__main__":
    sys.exit(main())
