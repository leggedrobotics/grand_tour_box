#!/usr/bin/env python3
"""Inspection: the Inertial Explorer TC trajectory against the independent position sources of the mission.

All sources are compared at one physical point, the prism (the only point the AP20 measures), through the static TF:
  IE TC     cpt7_ie_tc.bag      cpt7_imu in enu_origin, with its claimed standard deviation
  DLIO      hesai_dlio.bag      hesai_lidar in dlio_map (lidar-inertial, no GNSS)
  SE        lpc_state_estimator ANYmal base in odom (legs + IMU, drifts)
  AP20      jetson_ap20_synced  prism in the total-station frame (no orientation)
Each source is time-aligned to IE by its speed profile and fitted with yaw + translation only (all frames are levelled:
a tilted total station or a wrong frame shows up as error). Checks:
  lag            time shift of each source against IE (clock or stamp errors)
  IE vs AP20     horizontal / vertical error and how often it exceeds IE's own 3 sigma (overconfident IE, bad prism)
  10 s motion    IE displacement over 10 s vs each source's (local glitches; drift-free for every source)
  odd one out    windows where IE disagrees with two sources that agree with each other
  IE velocity    IE position change vs its integrated velocity over 10 s; top speed (runaway ends)
Figures: trajectories_map.png, trajectories_agreement.png; numbers in trajectory_agreement.json. Exits 1 on FAIL.
"""
from pathlib import Path
import sys

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins

IE_TOPIC = "/boxi/inertial_explorer/tc/odometry"
SOURCES = [  # name, bags, topic, kind
    ("DLIO", ["*_hesai_dlio.bag"], "/dlio/lidar_map_odometry", "odometry"),
    ("SE", ["*_lpc_state_estimator.bag"], "/state_estimator/odometry", "odometry"),
    ("AP20", ["*_jetson_ap20_robot.bag", "*_jetson_ap20_synced.bag"], "/gt_box/ap20/prism_position", "point"),  # released first
]
COLORS = {"IE TC": ins.INK, "DLIO": ins.SERIES[0], "SE": ins.SERIES[2], "AP20": ins.SERIES[1]}  # IE = the reference
RATE = 20.0  # Hz grid
SPAN = 10.0  # s, relative-motion window
FLOOR = 0.02  # m, added to IE 3 sigma (prism + lever-arm + timing)
LIMITS = dict(lag_ms=(20.0, 100.0), ap20_horizontal_p95_m=(0.10, 0.30), ap20_vertical_p95_m=(0.15, 0.40),
              ap20_outside_3sigma_pct=(5.0, 20.0), ap20_outlier_pct=(1.0, 5.0), motion_p95_m=dict(DLIO=(0.10, 0.25), SE=(0.60, 1.20), AP20=(0.10, 0.25)),
              motion_p95_pct=dict(DLIO=(2.0, 5.0), SE=(8.0, 15.0), AP20=(2.0, 5.0)),
              ie_velocity_p99_m=(0.05, 0.15), ie_top_speed_mps=(2.5, 4.0), odd_one_out_s=(0.0, 10.0))
OUT = "inspection/trajectories"


def read_ie(path):
    stamps, positions, quaternions, sigma, velocity = [], [], [], [], []
    with rosbag.Bag(str(path)) as bag:
        for _, m, _ in bag.read_messages(topics=[IE_TOPIC]):
            p, o, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
            stamps.append(m.header.stamp.to_sec()); positions.append([p.x, p.y, p.z]); quaternions.append([o.x, o.y, o.z, o.w])
            sigma.append(np.sqrt(np.clip(np.diag(np.reshape(m.pose.covariance, (6, 6)))[:3], 0, None))); velocity.append([v.x, v.y, v.z])
            frame, child = m.header.frame_id, m.child_frame_id
    if not stamps:
        return None
    trajectory = ins.Trajectory(stamps, positions, Rotation.from_quat(quaternions), frame, child, sigma)
    order = np.argsort(stamps)
    body_velocity = np.asarray(velocity)[order]
    keep = np.concatenate([[True], np.diff(np.asarray(stamps)[order]) > 0])
    return trajectory, body_velocity[keep]


def static_prism_check(trajectory, prism_ie, lag, R, t, t0):
    """Split the AP20 samples into robot / static prism check / outliers.

    The AP20 protocol measures a static prism at the beginning and at the end of a mission to verify that the total
    station did not move: samples before the first and after the last robot sample that are off the robot and static.
    Off-robot samples in between are outliers (reflections, another target)."""
    robot = (prism_ie.at(trajectory.t - lag)[0] - t) @ R  # the IE prism, seen in the total-station frame
    off = np.linalg.norm(trajectory.p - robot, axis=1) > 0.5
    on = np.flatnonzero(~off)
    result = dict(static_prism={}, outlier_pct=0.0, outlier_intervals=[], outlier_median_m=0.0)
    if not len(on):
        return result
    for side, part in (("start", np.arange(0, on[0])), ("end", np.arange(on[-1] + 1, len(off)))):
        part = part[off[part]]
        if len(part) >= 10:
            spread = float(1e3 * np.linalg.norm(trajectory.p[part].std(0)))
            result["static_prism"][side] = dict(n=int(len(part)), seconds=[float(trajectory.t[part[0]] - t0), float(trajectory.t[part[-1]] - t0)],
                                                position=trajectory.p[part].mean(0).round(5).tolist(), spread_mm=spread,
                                                static=spread < 5.0, position_in_ie=(trajectory.p[part].mean(0) @ R.T + t).tolist())
    sides = result["static_prism"]
    if "start" in sides and "end" in sides:
        sides["shift_mm"] = float(1e3 * np.linalg.norm(np.subtract(sides["end"]["position"], sides["start"]["position"])))
        sides["range_m"] = float(np.linalg.norm(sides["start"]["position"]))
    middle = np.arange(on[0], on[-1] + 1)
    bad = middle[off[middle]]
    if len(middle):
        result["outlier_pct"] = 100.0 * len(bad) / len(middle)
        flags = np.zeros(len(off), dtype=bool)
        flags[bad] = True
        result["outlier_intervals"] = intervals(trajectory.t - t0, flags)
        result["outlier_median_m"] = float(np.median(np.linalg.norm(trajectory.p[bad] - robot[bad], axis=1))) if len(bad) else 0.0
    return result


def station_check(mission, topic):
    """ap20_validate.py's test that the total station did not move: medians of the first and last N synced prism
    positions (the static prism measured at the start and the end) must agree per axis within its threshold."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ap20"))
    import ap20_validate as validate
    path = ins.find(mission, validate.INPUT_BAG_GLOB, required=False)
    if path is None:
        return dict(status="CHECK", why="no synced AP20 bag")
    with rosbag.Bag(str(path)) as bag:
        positions = np.array([[m.point.x, m.point.y, m.point.z] for _, m, _ in bag.read_messages(topics=[topic])])
    n = validate.MEDIAN_WINDOW_SIZE
    if len(positions) < validate.MIN_MESSAGES_FOR_CHECK:
        return dict(status="CHECK", why=f"only {len(positions)} prism positions")
    difference = np.abs(np.median(positions[:n], axis=0) - np.median(positions[-n:], axis=0))
    ok = bool(np.all(difference < validate.MEDIAN_DIFF_THRESHOLD_M))
    return dict(status="OK" if ok else "FAIL", bag=path.name, difference_mm=(1e3 * difference).round(2).tolist(),
                threshold_mm=1e3 * validate.MEDIAN_DIFF_THRESHOLD_M, window=n)


def interp(t, values, grid):
    return np.column_stack([np.interp(grid, t, values[:, k]) for k in range(values.shape[1])])


def coverage(t, grid, gap=0.25):
    """Grid points within `gap` s of a real sample (no interpolation across tracking losses)."""
    index = np.clip(np.searchsorted(t, grid), 1, len(t) - 1)
    return np.minimum(np.abs(grid - t[index - 1]), np.abs(t[index] - grid)) <= gap


def speed(positions):
    v = np.gradient(positions, 1.0 / RATE, axis=0)
    kernel = np.ones(5) / 5
    return np.convolve(np.linalg.norm(v[:, :2], axis=1), kernel, mode="same")


def lag_1d(reference, signal, max_lag=1.0):
    reference, signal = reference - reference.mean(), signal - signal.mean()
    n, m = len(reference), int(max_lag * RATE)
    size = 1 << int(np.ceil(np.log2(2 * n)))
    total = np.fft.irfft(np.fft.rfft(signal, size) * np.conj(np.fft.rfft(reference, size)), size)
    values = np.r_[total[-m:], total[:m + 1]]
    i = int(np.argmax(values))
    delta = 0.0
    if 0 < i < len(values) - 1:
        a, b, c = values[i - 1], values[i], values[i + 1]
        delta = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0.0
    norm = np.sqrt(np.sum(signal ** 2) * np.sum(reference ** 2))
    return (i - m + delta) / RATE, float(values[i] / norm) if norm else 0.0


def fit_yaw(source, target):
    """Yaw + translation with target ~ R source + t (least squares)."""
    a, b = source - source.mean(0), target - target.mean(0)
    C = b[:, :2].T @ a[:, :2]
    yaw = np.arctan2(C[1, 0] - C[0, 1], C[0, 0] + C[1, 1])
    R = Rotation.from_euler("z", yaw).as_matrix()
    return R, target.mean(0) - source.mean(0) @ R.T


def tilt_deg(source, target):
    """Tilt of the full rigid fit target ~ R source + t (how far the source frame is from level)."""
    a, b = source - source.mean(0), target - target.mean(0)
    U, _, Vt = np.linalg.svd(b.T @ a)
    R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))


def robust_fit(source, target, moving):
    """fit_yaw started on the moving part, then gross outliers dropped (another target, reflections): R, t, inliers."""
    inliers = moving.copy() if moving.sum() > 100 else np.ones(len(source), dtype=bool)
    for floor in (1.0, 0.5, 0.3, 0.3):
        R, t = fit_yaw(source[inliers], target[inliers])
        residual = np.linalg.norm(source @ R.T + t - target, axis=1)
        inliers = residual < max(3 * np.median(residual[inliers]), floor)
    R, t = fit_yaw(source[inliers], target[inliers])
    return R, t, inliers


def displacement_error(grid, reference, other, valid):
    """|(p(t+SPAN)-p(t)) - (q(t+SPAN)-q(t))| at t with both ends valid."""
    k = int(SPAN * RATE)
    both = valid[:-k] & valid[k:]
    error = np.full(len(grid), np.nan)
    error[:-k][both] = np.linalg.norm((reference[k:] - reference[:-k])[both] - (other[k:] - other[:-k])[both], axis=1)
    return error


def p(values, q):
    values = np.asarray(values)[np.isfinite(values)]
    return float(np.percentile(values, q)) if len(values) else float("nan")


def intervals(times, flags, gap=1.0):
    """[(start, end)] runs of flagged times."""
    times = times[flags]
    if not len(times):
        return []
    runs, begin = [], times[0]
    for previous, current in zip(times[:-1], times[1:]):
        if current - previous > gap:
            runs.append((float(begin), float(previous))); begin = current
    runs.append((float(begin), float(times[-1])))
    return runs


def analyse(mission):
    tree = ins.StaticTree([ins.find(mission, "*_tf_minimal.bag"), ins.find(mission, "*_tf_model.bag")])
    ie_path = ins.find(mission, "*_cpt7_ie_tc.bag", required=False)
    loaded = read_ie(ie_path) if ie_path else None
    if loaded is None:
        return None
    ie, ie_body_velocity = loaded
    prism_ie = ie.with_offset(tree.transform(ie.child, "prism"))
    grid = np.arange(ie.t[0] + 1.0, ie.t[-1] - 1.0, 1.0 / RATE)
    reference, _ = prism_ie.at(grid)
    sigma = interp(ie.t, ie.sigma, grid)
    sources, results = {}, {}
    for name, patterns, topic, kind in SOURCES:
        path = ins.find(mission, *patterns, required=False)
        if path is None:
            continue
        trajectory = ins.read_odometry(path, topic) if kind == "odometry" else ins.read_points(path, topic)
        if trajectory is None or len(trajectory) < 20:
            continue
        extra = {}
        if kind == "odometry":
            trajectory = trajectory.with_offset(tree.transform(trajectory.child, "prism"))
        valid = trajectory.inside(grid) & coverage(trajectory.t, grid)
        raw, _ = trajectory.at(grid)
        lag, correlation = lag_1d(speed(reference)[valid], speed(raw)[valid]) if valid.sum() > 200 else (float("nan"), 0.0)
        shifted, _ = trajectory.at(grid + (lag if np.isfinite(lag) else 0.0))
        valid &= trajectory.inside(grid + (lag if np.isfinite(lag) else 0.0))
        if kind == "point":
            R, t, inliers = robust_fit(shifted[valid], reference[valid], speed(reference)[valid] > 0.2)
            valid[np.flatnonzero(valid)[~inliers]] = False
            extra = static_prism_check(trajectory, prism_ie, lag if np.isfinite(lag) else 0.0, R, t, ie.t[0])
            extra["released_static_samples"] = sum(extra["static_prism"].get(side, {}).get("n", 0) for side in ("start", "end"))
            extra["station"] = station_check(mission, topic)
            synced = ins.find(mission, "*_jetson_ap20_synced.bag", required=False)
            if synced is not None and synced != path:  # where and when the static prism was measured (for the map)
                extra["static_prism"] = static_prism_check(ins.read_points(synced, topic), prism_ie,
                                                           lag if np.isfinite(lag) else 0.0, R, t, ie.t[0])["static_prism"]
        else:
            R, t = fit_yaw(shifted[valid], reference[valid])
        aligned = shifted @ R.T + t
        error = aligned - reference
        row = dict(bag=path.name, topic=topic, frame=trajectory.frame, samples=int(len(trajectory)), lag_ms=1e3 * lag, **extra,
                   lag_correlation=correlation, coverage_pct=100.0 * valid.mean(),
                   horizontal_p95_m=p(np.linalg.norm(error[valid, :2], axis=1), 95),
                   vertical_p95_m=p(np.abs(error[valid, 2]), 95))
        motion = displacement_error(grid, reference, aligned, valid)
        k = int(SPAN * RATE)
        travelled = np.full(len(grid), np.nan)
        travelled[:-k] = np.linalg.norm(reference[k:] - reference[:-k], axis=1)
        walking = travelled > 2.0
        row["motion_p95_m"] = p(motion, 95)
        row["motion_p95_pct"] = p(100 * motion[walking] / travelled[walking], 95)
        if name == "AP20":
            h = np.linalg.norm(error[:, :2], axis=1)
            limit = 3 * np.linalg.norm(sigma[:, :2], axis=1) + FLOOR
            row["outside_3sigma_pct"] = 100.0 * float(np.mean(h[valid] > limit[valid])) if valid.any() else float("nan")
            row["tilt_deg"] = tilt_deg(shifted[valid], reference[valid])
        sources[name] = dict(aligned=aligned, valid=valid, error=error, motion=motion)
        results[name] = row
    # IE self-consistency: position change vs integrated velocity over SPAN
    world_velocity = ie.r.apply(ie_body_velocity)
    integral = np.concatenate([[[0, 0, 0]], np.cumsum(0.5 * (world_velocity[1:] + world_velocity[:-1]) * np.diff(ie.t)[:, None], axis=0)])
    integral_grid = interp(ie.t, integral, grid)
    ie_pos, _ = ie.at(grid)
    k = int(SPAN * RATE)
    velocity_error = np.full(len(grid), np.nan)
    velocity_error[:-k] = np.linalg.norm((ie_pos[k:] - ie_pos[:-k]) - (integral_grid[k:] - integral_grid[:-k]), axis=1)
    ie_speed = np.linalg.norm(world_velocity[:, :2], axis=1)
    # odd one out: IE disagrees with two sources that agree with each other
    odd = np.zeros(len(grid), dtype=bool)
    names = [n for n in sources if n in ("DLIO", "AP20", "SE")]
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            la, lb = LIMITS["motion_p95_m"][a][1], LIMITS["motion_p95_m"][b][1]
            pair = displacement_error(grid, sources[a]["aligned"], sources[b]["aligned"], sources[a]["valid"] & sources[b]["valid"])
            with np.errstate(invalid="ignore"):
                odd |= (sources[a]["motion"] > la) & (sources[b]["motion"] > lb) & (pair < min(la, lb))
    ie_row = dict(bag=ie_path.name, frame=ie.frame, child=ie.child, samples=int(len(ie)),
                  sigma_horizontal_median_m=float(np.median(np.linalg.norm(ie.sigma[:, :2], axis=1))),
                  sigma_horizontal_max_m=float(np.max(np.linalg.norm(ie.sigma[:, :2], axis=1))),
                  velocity_p99_m=p(velocity_error, 99), top_speed_mps=float(np.max(ie_speed)),
                  odd_one_out_s=float(odd.sum() / RATE), odd_one_out_intervals=intervals(grid - ie.t[0], odd))
    return dict(tree=tree, ie=ie, grid=grid, reference=reference, sigma=sigma, sources=sources, results=results,
                ie_row=ie_row, velocity_error=velocity_error, odd=odd, ie_speed=ie_speed)


def verdicts(data):
    checks = {}
    for name, row in data["results"].items():
        c = {"lag": ins.grade(row["lag_ms"], *LIMITS["lag_ms"]) if row["lag_correlation"] > 0.5 else "CHECK",
             "10 s motion": ins.grade(row["motion_p95_pct"], *LIMITS["motion_p95_pct"][name])}
        if name == "SE":
            c["10 s motion"] = "CHECK" if c["10 s motion"] == "FAIL" else c["10 s motion"]  # legged odometry: never decisive
        if name == "AP20":
            c["horizontal"] = ins.grade(row["horizontal_p95_m"], *LIMITS["ap20_horizontal_p95_m"])
            c["vertical"] = ins.grade(row["vertical_p95_m"], *LIMITS["ap20_vertical_p95_m"])
            c["IE 3σ"] = ins.grade(row["outside_3sigma_pct"], *LIMITS["ap20_outside_3sigma_pct"])
            c["outliers"] = ins.grade(row["outlier_pct"], *LIMITS["ap20_outlier_pct"])
            c["station did not move"] = row["station"]["status"]
            c["robot only"] = "OK" if row["released_static_samples"] == 0 or "synced" in row["bag"] else "FAIL"
        row["checks"], row["verdict"] = c, ins.worst(c.values())
        checks[name] = row["verdict"]
    ie = data["ie_row"]
    c = {"velocity": ins.grade(ie["velocity_p99_m"], *LIMITS["ie_velocity_p99_m"]),
         "top speed": ins.grade(ie["top_speed_mps"], *LIMITS["ie_top_speed_mps"]),
         "odd one out": "OK" if ie["odd_one_out_s"] == 0 else ins.grade(ie["odd_one_out_s"], *LIMITS["odd_one_out_s"])}
    ie["checks"], ie["verdict"] = c, ins.worst(c.values())
    checks["IE TC"] = ie["verdict"]
    return checks


def explain(data):
    lines = []
    ie = data["ie_row"]
    for name, row in data["results"].items():
        if row["checks"].get("lag") in ("CHECK", "FAIL"):
            lines.append(f"{name} stamps {row['lag_ms']:+.0f} ms off IE")
        if row["checks"].get("10 s motion") in ("CHECK", "FAIL"):
            lines.append(f"{name} and IE disagree on 10 s motion (p95 {row['motion_p95_m']:.2f} m, {row['motion_p95_pct']:.1f}% of the distance)")
    ap20 = data["results"].get("AP20")
    if ap20:
        station = ap20["station"]
        if station["status"] == "FAIL":
            lines.append(f"Static prism start vs end differs by {station['difference_mm']} mm (> {station['threshold_mm']:g} mm per axis, "
                         "ap20_validate): did the total station move?")
        elif station["status"] == "CHECK":
            lines.append("Total-station check not possible: " + station["why"])
        if ap20["checks"]["robot only"] == "FAIL":
            lines.append(f"Released prism topic ({ap20['bag']}) still holds {ap20['released_static_samples']} static-prism samples")
        if "synced" in ap20["bag"]:
            lines.append("No *_jetson_ap20_robot.bag (ap20_validate): compared with the unfiltered synced bag")
        if ap20["checks"]["outliers"] in ("CHECK", "FAIL"):
            lines.append(f"AP20: {ap20['outlier_pct']:.1f}% of robot-phase samples are {ap20['outlier_median_m']:.1f} m off the robot ("
                         + ", ".join(f"{a:.0f}–{b:.0f} s" for a, b in ap20["outlier_intervals"][:3]) + ")")
        if ap20["checks"]["horizontal"] in ("CHECK", "FAIL") or ap20["checks"]["vertical"] in ("CHECK", "FAIL"):
            lines.append(f"IE vs prism p95 {ap20['horizontal_p95_m']:.2f} m horizontal, {ap20['vertical_p95_m']:.2f} m vertical"
                         + (f"; total station tilted {ap20['tilt_deg']:.1f}°?" if ap20["tilt_deg"] > 0.5 else ""))
        if ap20["checks"]["IE 3σ"] in ("CHECK", "FAIL"):
            lines.append(f"IE outside its own 3σ for {ap20['outside_3sigma_pct']:.0f}% of prism samples (overconfident)")
    if ie["checks"]["velocity"] in ("CHECK", "FAIL"):
        lines.append(f"IE position and velocity disagree (p99 {ie['velocity_p99_m']:.2f} m per 10 s)")
    if ie["checks"]["top speed"] in ("CHECK", "FAIL"):
        lines.append(f"IE top speed {ie['top_speed_mps']:.1f} m/s (runaway?)")
    if ie["odd_one_out_s"] > 0:
        lines.append(f"IE alone disagrees for {ie['odd_one_out_s']:.0f} s: "
                     + ", ".join(f"{a:.0f}–{b:.0f} s" for a, b in ie["odd_one_out_intervals"][:4]))
    return lines


def notes(data):
    """Information that is not a verdict."""
    result = []
    ap20 = data["results"].get("AP20")
    static = ap20["static_prism"] if ap20 else {}
    station = ap20["station"] if ap20 else {}
    if station.get("difference_mm"):
        result.append(f"Static prism check (ap20_validate, first/last {station['window']} medians): start vs end "
                      f"{station['difference_mm']} mm (limit {station['threshold_mm']:g} mm per axis).")
    spans = [f"{side} {static[side]['seconds'][0]:.0f}–{static[side]['seconds'][1]:.0f} s" for side in ("start", "end") if side in static]
    if spans and ap20["released_static_samples"] == 0 and "robot" in ap20["bag"]:
        result.append(f"Static prism samples ({', '.join(spans)}) are not in the released {ap20['bag'].split('_', 1)[1]}.")
    return result


def plot_map(plt, data, subtitle, verdict, folder):
    grid, reference, t0 = data["grid"], data["reference"], data["ie"].t[0]
    fig = plt.figure(figsize=(13.5, 7.6))
    ins.header(fig, "Trajectories at the prism", subtitle, verdict)
    ax = fig.add_axes([0.045, 0.08, 0.5, 0.78])
    origin = reference[0, :2]
    series = [("IE TC", reference, np.ones(len(grid), bool))] + [(n, s["aligned"], s["valid"]) for n, s in data["sources"].items()]
    for name, values, valid in series:
        xy = np.where(valid[:, None], values[:, :2] - origin, np.nan)
        ax.plot(xy[:, 0], xy[:, 1], color=COLORS[name], lw=2.2 if name == "IE TC" else 1.0, label=name, zorder=3 if name == "IE TC" else 4,
                alpha=0.35 if name == "IE TC" else 1.0)
    ax.scatter(*(reference[0, :2] - origin), s=36, color=ins.INK, edgecolor=ins.SURFACE, linewidth=1.5, zorder=6)
    ax.annotate("start", reference[0, :2] - origin, xytext=(6, 6), textcoords="offset points", fontsize=7.5, color=ins.INK_2)
    ax.scatter(*(reference[-1, :2] - origin), s=36, marker="s", color=ins.INK, edgecolor=ins.SURFACE, linewidth=1.5, zorder=6)
    ax.annotate("end", reference[-1, :2] - origin, xytext=(6, -10), textcoords="offset points", fontsize=7.5, color=ins.INK_2)
    static = data["results"].get("AP20", {}).get("static_prism", {})
    for side in ("start", "end"):
        if side in static:
            xy = np.asarray(static[side]["position_in_ie"][:2]) - origin
            ax.scatter(*xy, s=46, marker="D", color=COLORS["AP20"], edgecolor=ins.SURFACE, linewidth=1.5, zorder=7)
    if static:
        side = "start" if "start" in static else "end"
        station = data["results"]["AP20"].get("station", {})
        label = "static prism" + (f" · start vs end {max(station['difference_mm']):.1f} mm" if station.get("difference_mm") else f" ({side} only)")
        ax.annotate(label, np.asarray(static[side]["position_in_ie"][:2]) - origin, xytext=(8, -3), textcoords="offset points",
                    fontsize=7.5, color=ins.INK_2)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("east (m)"); ax.set_ylabel("north (m)")
    ax.set_title("Top view · each source fitted to IE with yaw + translation", fontsize=9.5)
    ax.legend(loc="lower right", handlelength=1.6)
    t = grid - t0
    ax2 = fig.add_axes([0.62, 0.53, 0.36, 0.33])
    for name, values, valid in series:
        ax2.plot(t, np.where(valid, values[:, 2] - reference[0, 2], np.nan), color=COLORS[name], lw=2.2 if name == "IE TC" else 1.0,
                 alpha=0.35 if name == "IE TC" else 1.0)
    ax2.set_title("Height (m)", fontsize=9.5); ax2.set_xlim(t[0], t[-1])
    ax3 = fig.add_axes([0.62, 0.08, 0.36, 0.33], sharex=ax2)
    ax3.plot(data["ie"].t - t0, data["ie_speed"], color=ins.INK_2, lw=0.8)
    ax3.set_title("IE horizontal speed (m/s)", fontsize=9.5); ax3.set_xlabel("mission time (s)")
    ax3.axhline(LIMITS["ie_top_speed_mps"][0], color=ins.MUTED, lw=0.6)
    ins.footer(fig, "trajectory_agreement.py")
    return ins.save(fig, folder / "trajectories_map.png")


def plot_agreement(plt, data, subtitle, verdict, folder, lines, info):
    global _metres
    _metres = _metres_formatter()
    grid, t0 = data["grid"], data["ie"].t[0]
    t = grid - t0
    height = 9.2
    fig, axes = plt.subplots(4, 1, figsize=(13.5, height), sharex=True)
    fig.subplots_adjust(left=0.07, right=0.8, top=1 - 1.45 / height, bottom=0.6 / height, hspace=0.42)
    ins.header(fig, "Does IE TC agree with the other sources?", subtitle, verdict)
    band = 3 * np.linalg.norm(data["sigma"][:, :2], axis=1) + FLOOR
    panels = [
        (axes[0], "Horizontal distance to IE after the fit (m)", lambda s: np.linalg.norm(s["error"][:, :2], axis=1)),
        (axes[1], "Vertical distance to IE after the fit (m)", lambda s: np.abs(s["error"][:, 2])),
        (axes[2], f"Disagreement with IE on {SPAN:g} s of motion (m)", lambda s: s["motion"]),
    ]
    for ax, title, value in panels:
        if ax is axes[0]:
            ax.fill_between(t, 1e-3, band, color=ins.MUTED, alpha=0.16, lw=0, label="IE 3σ + 2 cm")
        tops = []
        for name, source in data["sources"].items():
            values = np.where(source["valid"], value(source), np.nan)
            ax.plot(t, np.clip(values, 1e-3, None), color=COLORS[name], lw=0.9, label=name)
            tops.append(p(values, 99.9))
        ax.set_title(title + " · log scale", fontsize=9.5)
        ax.set_yscale("log")
        ax.set_ylim(2e-3, max([0.2] + [v * 1.5 for v in tops if np.isfinite(v)]))
        ax.yaxis.set_major_formatter(_metres)
        for start, end in data["ie_row"]["odd_one_out_intervals"]:
            ax.axvspan(start, end, color=ins.STATUS["FAIL"], alpha=0.12, lw=0)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper left", bbox_to_anchor=(0.064, 1 - 0.95 / height), ncol=len(labels), handlelength=1.8,
               columnspacing=1.6, fontsize=8.5)
    ax = axes[3]
    ax.plot(t, data["velocity_error"], color=ins.INK_2, lw=0.9)
    ax.axhline(LIMITS["ie_velocity_p99_m"][0], color=ins.MUTED, lw=0.6)
    ax.set_title(f"IE position change vs its integrated velocity over {SPAN:g} s (m)", fontsize=9.5)
    ax.set_ylim(0, max(0.1, p(data["velocity_error"], 99.5) * 1.2))
    ax.set_xlabel("mission time (s)")
    ax.set_xlim(t[0], t[-1])
    # scorecard on the right
    x, y = 0.815, 1 - 1.4 / height
    rows = [("IE TC", data["ie_row"])] + list(data["results"].items())
    for name, row in rows:
        fig.text(x, y, name, fontsize=9.5, fontweight="semibold", color=ins.INK, va="top")
        ins.chip(fig, 0.988, y + 0.004, row["verdict"], size=7.5)
        y -= 0.026
        for key, value in row["checks"].items():
            fig.text(x + 0.008, y, f"{ins.ICON[value]}  {key}", fontsize=7.8, color=ins.INK_2, va="top")
            y -= 0.021
        y -= 0.012
    if lines:
        text = "\n".join(_wrap(line, 38) for line in lines)
        fig.text(x, y - 0.01, text, fontsize=7.5, color=ins.INK, va="top", linespacing=1.35)
        y -= 0.022 * (text.count("\n") + 1) + 0.02
    if info:
        fig.text(x, y - 0.01, "\n".join(_wrap(line, 40) for line in info), fontsize=7.2, color=ins.INK_2, va="top", linespacing=1.35)
    ins.footer(fig, "trajectory_agreement.py")
    return ins.save(fig, folder / "trajectories_agreement.png")


def _format_metres(value, _):
    return f"{value * 100:g} cm" if value < 1 else f"{value:g} m"


def _metres_formatter():
    from matplotlib.ticker import FuncFormatter
    return FuncFormatter(_format_metres)


def _wrap(text, width):
    import textwrap
    return "\n".join(textwrap.wrap(text, width))


def main():
    mission = Path(MISSION_DATA)
    folder = mission / OUT
    folder.mkdir(parents=True, exist_ok=True)
    prefix = ins.mission_prefix(mission)
    data = analyse(mission)
    if data is None:
        ins.write_report(folder, "trajectory_agreement", dict(check="trajectory_agreement", mission=ins.mission_name(mission), prefix=prefix,
                                                              verdict="N/A", why="no IE TC solution in this mission"))
        print("No IE TC bag: nothing to compare (indoor or no GNSS).")
        return 0
    checks = verdicts(data)
    verdict = ins.worst(checks.values())
    lines, info = explain(data), notes(data)
    subtitle = f"{ins.mission_name(mission)} · {prefix} · IE TC vs {', '.join(data['sources'])} at the prism, through tf_minimal + tf_model"
    plt = ins.style()
    figures = [plot_map(plt, data, subtitle, verdict, folder), plot_agreement(plt, data, subtitle, verdict, folder, lines, info)]
    report = dict(check="trajectory_agreement", mission=ins.mission_name(mission), prefix=prefix, verdict=verdict, why=lines or ["all sources agree"], notes=info,
                  limits=LIMITS, ie=data["ie_row"], sources=data["results"], figures=[f.name for f in figures])
    ins.write_report(folder, "trajectory_agreement", report)
    for name, value in checks.items():
        print(f"{name:6s} {value}")
    for line in lines + info:
        print(" -", line)
    print(f"Trajectory agreement: {verdict}")
    return 1 if verdict == "FAIL" else 0


if __name__ == "__main__":
    sys.exit(main())
