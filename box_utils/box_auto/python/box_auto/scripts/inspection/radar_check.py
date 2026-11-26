#!/usr/bin/env python3
"""Inspection (radar recordings only, opt-in): do the TI radar's Doppler velocities agree with the robot's motion?

For static surroundings every radar point's Doppler velocity is the radar's own velocity seen along that point's
direction: d = -u . v. Per scan the radar velocity v is solved from its points (RANSAC, static points only) and
compared with the velocity of the radar frame predicted from the IE TC solution (else the state estimator) and the public TF (calibration
radar_calibration.yaml). The comparison gives the radar's time offset (shift that best matches; graded, after the
radar_time stage's correction it should be ~0), and, reported but not graded, the fitted rotation between the two velocity
sets and a speed scale: both come from the radar's own (compressed) elevation estimates, not from its mount. Figure inspection/radar/radar_check.png; numbers in
radar_check.json. Runs only when the dataset settings enable radar (postprocessing.yaml, ticked in the explorer).
"""
from pathlib import Path
import sys

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins
from box_auto.utils.imu_frames import fit_rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lidar_camera_overlay as lc  # noqa: E402  (fallback motion source, point-cloud field types)

TOPIC = "/ti_mmwave/radar_scan_pcl_0"
IE_TC = (("*_cpt7_ie_tc.bag", "*_cpt7_ie_tc_stepfixed.bag"), "/boxi/inertial_explorer/tc/odometry")  # 20 Hz, cm level
SHIFTS = np.round(np.arange(-0.2, 0.2001, 0.005), 3)  # s
MIN_POINTS, INLIER_MPS, MIN_SPEED = 6, 0.08, 0.2  # points per scan, m/s Doppler residual, m/s radar speed
LIMITS = dict(time_ms=(15.0, 40.0))
OUT = "inspection/radar"


def scan_points(message):
    fields = {f.name: f for f in message.fields}
    dtype = np.dtype({"names": list(fields), "formats": [lc.TYPES[f.datatype] for f in message.fields],
                      "offsets": [f.offset for f in message.fields], "itemsize": message.point_step})
    data = np.frombuffer(message.data, dtype=dtype, count=message.width * message.height)
    xyz = np.column_stack([data["x"], data["y"], data["z"]]).astype(float)
    return xyz, data["velocity"].astype(float)


def radar_velocity(xyz, doppler, rng):
    """Radar velocity (radar frame) from one scan's static points, or None: RANSAC on d = -u . v."""
    r = np.linalg.norm(xyz, axis=1)
    keep = r > 0.3
    if keep.sum() < MIN_POINTS:
        return None
    u, d = xyz[keep] / r[keep, None], doppler[keep]
    best = None
    for _ in range(40):
        pick = rng.choice(len(d), 3, replace=False)
        if abs(np.linalg.det(u[pick])) < 0.05:
            continue
        v = np.linalg.solve(-u[pick], d[pick])
        inliers = np.abs(d + u @ v) < INLIER_MPS
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < MIN_POINTS or best.mean() < 0.6:
        return None
    v, *_ = np.linalg.lstsq(-u[best], d[best], rcond=None)
    return v


def analyse(mission):
    radar_bag = ins.find(mission, "*_nuc_radar_timefixed.bag", "*_nuc_radar.bag", required=False)  # as released
    if radar_bag is None:
        return dict(verdict="N/A", why="no radar bag (*_nuc_radar.bag)")
    tree = ins.StaticTree([ins.find(mission, "*_tf_minimal.bag"), ins.find(mission, "*_tf_model.bag")])
    ie_bag = ins.find(mission, *IE_TC[0], required=False)
    if ie_bag is not None:
        motion = ins.read_odometry(ie_bag, IE_TC[1])
        motion_name, child = "IE TC", motion.child or "cpt7_imu"
    else:
        motion_name, motion, child = lc.motion_source(mission)
    if motion is None:
        return dict(verdict="N/A", why="no motion source (state estimator or DLIO)")
    rng = np.random.default_rng(0)
    stamps, measured, frame = [], [], None
    with rosbag.Bag(str(radar_bag)) as bag:
        for _, message, _ in bag.read_messages(topics=[TOPIC]):
            frame = frame or message.header.frame_id
            t = message.header.stamp.to_sec()
            if not motion.t[0] + 1 < t < motion.t[-1] - 1:
                continue
            v = radar_velocity(*scan_points(message), rng)
            if v is not None:
                stamps.append(t)
                measured.append(v)
    try:
        base_radar = tree.transform(child, frame)
    except KeyError:
        return dict(verdict="N/A", why=f"radar frame {frame} not in the public TF (radar not enabled for this dataset?)")
    if len(stamps) < 100:
        return dict(verdict="N/A", why=f"only {len(stamps)} radar scans with enough static points")
    stamps, measured = np.array(stamps), np.array(measured)

    def predicted(shift):
        """Velocity of the radar frame in itself at stamps + shift (finite differences of odom <- radar)."""
        h = 0.05  # one IE TC epoch
        before, after = motion.matrices(stamps + shift - h) @ base_radar, motion.matrices(stamps + shift + h) @ base_radar
        velocity = (after[:, :3, 3] - before[:, :3, 3]) / (2 * h)
        rotation = motion.matrices(stamps + shift)[:, :3, :3] @ base_radar[:3, :3]
        return np.einsum("nji,nj->ni", rotation, velocity)

    moving = np.linalg.norm(predicted(0.0), axis=1) > MIN_SPEED
    if moving.sum() < 100:
        return dict(verdict="N/A", why=f"the radar moved faster than {MIN_SPEED} m/s in only {moving.sum()} scans")
    curve = np.array([np.median(np.linalg.norm(measured[moving] - predicted(s)[moving], axis=1)) for s in SHIFTS])
    i = int(np.argmin(curve))
    interior = 0 < i < len(SHIFTS) - 1
    shift = float(SHIFTS[i])
    reference = predicted(shift)[moving]
    rotation = fit_rotation(reference, measured[moving])  # measured ~ R reference
    angles = Rotation.from_matrix(rotation).as_euler("xyz", degrees=True)
    scale = float(np.median(np.linalg.norm(measured[moving], axis=1) / np.linalg.norm(reference, axis=1)))
    residual = float(np.median(np.linalg.norm(measured[moving] - reference @ rotation.T, axis=1)))
    result = dict(bag=radar_bag.name, frame=frame, motion=motion_name, scans=len(stamps), moving_scans=int(moving.sum()),
                  time_offset_ms=1e3 * shift, time_interior=interior, rotation_rpy_deg=angles.round(3).tolist(),
                  rotation_deg=float(Rotation.from_matrix(rotation).magnitude() * 180 / np.pi), scale=scale,
                  residual_mps=residual, residual_at_zero_mps=float(curve[len(SHIFTS) // 2]), curve=curve.round(4).tolist(),
                  calibration="box_auto/cfg/radar_calibration.yaml (nominal launch-file extrinsic)")
    # Only the time is graded. Rotation and scale come from fitting through the radar's own angles: the RS-1843AOPU is
    # azimuth optimised (38 deg elevation separation) and its elevations are compressed, which alone gives the ~9 deg
    # pitch and x0.97 speed (2026-11-09: a geometric fit to the Hesai map disagrees, and the Doppler reaches full speed).
    checks = dict(time=ins.grade(result["time_offset_ms"], *LIMITS["time_ms"]) if interior else "N/A")
    result["not_graded"] = ("rotation and speed scale are fitted through the radar's elevation estimates (azimuth-optimised "
                            "antenna, compressed elevations): reported, not graded")
    result.update(checks=checks, verdict=ins.worst(checks.values()), limits=LIMITS,
                  why="; ".join(f"{k} {v}" for k, v in checks.items() if v in ("CHECK", "FAIL")))
    return result, (stamps[moving] - stamps[0], measured[moving], reference @ rotation.T, predicted(0.0)[moving])


def plot(result, series, mission, folder):
    plt = ins.style()
    t, measured, aligned, raw = series
    fig = plt.figure(figsize=(13.5, 7.2))
    ins.header(fig, "Radar Doppler against the robot's motion", f"{ins.mission_name(mission)} · {ins.mission_prefix(mission)} · "
               f"{result['moving_scans']} moving scans · radar velocity from each scan's static points", result["verdict"])
    ax = fig.add_axes([0.06, 0.50, 0.62, 0.36])
    ax.plot(t, np.linalg.norm(raw, axis=1), color=ins.AXIS, lw=0.8, label="predicted (calibration as is)")
    ax.plot(t, np.linalg.norm(measured, axis=1), color=ins.SERIES[0], lw=0.8, label="radar Doppler")
    ax.set_title("radar speed")
    ax.set_ylabel("m/s")
    ax.legend(loc="upper right", ncol=2)
    curve = fig.add_axes([0.06, 0.08, 0.28, 0.30])
    curve.plot(1e3 * SHIFTS, result["curve"], color=ins.SERIES[1])
    curve.axvline(result["time_offset_ms"], color=ins.INK_2, lw=0.8)
    curve.set_title("velocity mismatch vs time shift")
    curve.set_xlabel("shift of the motion (ms)")
    curve.set_ylabel("median |Δv| (m/s)")
    scatter = fig.add_axes([0.40, 0.08, 0.28, 0.30])
    for k, label in enumerate("xyz"):
        scatter.scatter(aligned[:, k], measured[:, k], s=2, color=ins.SERIES[k], alpha=0.35, label=label, linewidths=0)
    lim = np.percentile(np.abs(np.concatenate([aligned, measured])), 99)
    scatter.plot([-lim, lim], [-lim, lim], color=ins.AXIS, lw=0.8)
    scatter.set_title("per-axis velocity (radar frame)")
    scatter.set_xlabel("predicted, aligned (m/s)")
    scatter.set_ylabel("Doppler (m/s)")
    scatter.legend(loc="upper left", markerscale=4)
    lines = [f"time offset: {result['time_offset_ms']:+.0f} ms", f"rotation error: {result['rotation_deg']:.2f}° "
             f"(rpy {', '.join(f'{a:+.2f}' for a in result['rotation_rpy_deg'])})", f"speed scale: {result['scale']:.3f}",
             f"median mismatch: {result['residual_at_zero_mps']:.3f} m/s as calibrated, {result['residual_mps']:.3f} m/s fitted",
             f"motion: {result['motion']} · frame {result['frame']}",
             "rotation and scale: radar elevation estimates, not graded"]
    fig.text(0.72, 0.84, "\n".join(lines), fontsize=9, color=ins.INK_2, va="top", linespacing=1.7)
    for k, (key, value) in enumerate(result["checks"].items()):
        ins.chip(fig, 0.72, 0.36 - 0.06 * k, value, text=f"{key} {value}", size=8, ha="left", va="bottom")
    ins.footer(fig, "radar_check.py")
    return ins.save(fig, folder / "radar_check.png")


def main():
    mission = Path(MISSION_DATA)
    folder = mission / OUT
    folder.mkdir(parents=True, exist_ok=True)
    data = analyse(mission)
    if isinstance(data, dict):
        ins.write_report(folder, "radar_check", dict(check="radar_check", mission=ins.mission_name(mission), **data, figures=[]))
        print(f"Radar check: {data['verdict']} ({data['why']})")
        return 0
    result, series = data
    figure = plot(result, series, mission, folder)
    ins.write_report(folder, "radar_check", dict(check="radar_check", mission=ins.mission_name(mission), **result, figures=[figure.name]))
    print(f"Radar check: {result['verdict']} time {result['time_offset_ms']:+.0f} ms, rotation {result['rotation_deg']:.2f}° "
          f"{result['rotation_rpy_deg']}, scale {result['scale']:.3f}")
    return 1 if result["verdict"] == "FAIL" else 0


if __name__ == "__main__":
    sys.exit(main())
