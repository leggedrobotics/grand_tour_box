#!/usr/bin/env python3
"""Estimate fixed tilt corrections of the robot's depth cameras (RealSense) against the box, pooled over the missions
of one deployment, from RAW bags (read only).

Per mission, every --every s: the ground through the robot's own closed-contact footholds of +-1 s (state estimator,
odom -> base at that time) is the reference when the footholds lie on one plane (rms <= 2 cm). Each depth camera's
floor (points within 25 cm of that plane, least squares with outlier rejection; base through the mission's robot TF)
and the box Livox floor (per-point deskewed with the state estimator; base through the robot TF and the box calibration
--tf) are compared with it as roll (about base x) and pitch (about base y): the rotation that brings the floor onto the
reference. Camera minus Livox per mission cancels the mission's foothold bias. Yaw is not observable from a floor.

Pooling per camera: the median over the missions. A correction is proposed when at least --min-missions missions agree
(IQR <= --max-iqr-deg on both axes), the tilt is at least --min-tilt-deg and at least twice the median error of a
held-out mission (each mission against the median of the others). Rough terrain (ETNA lava, caves) scatters the floor
comparison by several degrees: no correction there.

Output (--output folder): depth_extrinsics.json with the per-mission values and correction entries for
box_auto/cfg/extrinsic_corrections.yaml (one per proposed camera). Nothing is written next to the missions.

Usage: estimate_depth_extrinsics.py --tf <box calibration TF> --missions <dir> [<dir> ...] --output <dir> --name <tag>
  --tf: the static box TF the processing uses for the deployment (e.g. box_calibration/.../tf_static_metadata_new_<n>.bag
  or a processed mission's tf_model). Each mission's own *_lpc_tf.bag (robot URDF) is added automatically.
"""
import argparse
from datetime import datetime, timezone
import glob
import json
import math
from pathlib import Path
import sys

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

from box_auto.utils import inspection as ins

sys.path.insert(0, str(Path(__file__).resolve().parent))
import estimate_lidar_extrinsics as ele  # noqa: E402  (Livox decoding and deskewing)
import lidar_camera_overlay as lc  # noqa: E402  (depth image points, nearest-message lookup)

CAMERAS = (("front_upper", "lpc"), ("front_lower", "lpc"), ("rear_upper", "lpc"), ("rear_lower", "lpc"), ("left", "npc"), ("right", "npc"))
STATE = ("*_lpc_state_estimator*.bag", "/state_estimator/anymal_state", "/state_estimator/pose_in_odom")
LIVOX = ("*_nuc_livox*.bag", "/gt_box/livox/lidar")
MIN_FRAMES = 50  # per camera and for the Livox, per mission


def contacts(mission):
    """Base poses and the four feet (odom position, closed) from the state estimator, every 8th message."""
    t, pos, quat, feet = [], [], [], []
    for path in sorted(glob.glob(str(mission / STATE[0]))):
        with rosbag.Bag(path) as bag:
            for k, (_, m, _) in enumerate(bag.read_messages(topics=[STATE[1]])):
                if k % 8:
                    continue
                t.append(m.header.stamp.to_sec())
                p, q = m.pose.pose.position, m.pose.pose.orientation
                pos.append((p.x, p.y, p.z))
                quat.append((q.x, q.y, q.z, q.w))
                feet.append([(c.position.x, c.position.y, c.position.z, c.state == 1) for c in m.contacts[:4]])
    order = np.argsort(t)
    return np.array(t)[order], np.array(pos)[order], np.array(quat)[order], np.array(feet)[order]


def plane(points):
    """z = a x + b y + c least squares; returns (a, b, c)."""
    A = np.column_stack([points[:, 0], points[:, 1], np.ones(len(points))])
    return np.linalg.lstsq(A, points[:, 2], rcond=None)[0]


def foothold_plane(state, t):
    """The ground through the distinct closed footholds of t +- 1 s in base at t, or None when they are not one plane."""
    times, pos, quat, feet = state
    sel = (times > t - 1.0) & (times < t + 1.0)
    if sel.sum() < 20:
        return None
    k = int(np.argmin(np.abs(times - t)))
    holds = feet[sel].reshape(-1, 4)
    holds = holds[holds[:, 3] > 0.5][:, :3]
    if len(holds) < 20:
        return None
    holds = np.unique(np.round(holds / 0.02), axis=0) * 0.02  # distinct footholds (2 cm)
    base = (holds - pos[k]) @ Rotation.from_quat(quat[k]).as_matrix()
    if len(base) < 5 or np.ptp(base[:, 0]) < 0.3 or np.ptp(base[:, 1]) < 0.2:
        return None
    coefficients = plane(base)
    residual = base[:, 2] - base[:, :2] @ coefficients[:2] - coefficients[2]
    if np.sqrt(np.mean(residual ** 2)) > 0.02:  # stairs, rough ground: not a reference
        return None
    return coefficients


def floor_plane(points, reference):
    """The floor among points (base frame) within 25 cm of the reference plane, or None."""
    floor = points[np.abs(points[:, 2] - points[:, :2] @ reference[:2] - reference[2]) < 0.25]
    if len(floor) < 400 or np.ptp(floor[:, 0]) < 0.5 and np.ptp(floor[:, 1]) < 0.5:
        return None
    for _ in range(3):
        coefficients = plane(floor)
        residual = floor[:, 2] - floor[:, :2] @ coefficients[:2] - coefficients[2]
        keep = np.abs(residual) < max(0.03, 2.5 * np.std(residual))
        if keep.sum() < 300:
            return None
        floor = floor[keep]
    return plane(floor)


def tilt(floor, reference):
    """Rotation (small angles, deg) that brings the floor onto the reference: roll about base x, pitch about base y."""
    return -math.degrees(math.atan(floor[1]) - math.atan(reference[1])), math.degrees(math.atan(floor[0]) - math.atan(reference[0]))


def summary(rows):
    r = np.array(rows)
    iqr = lambda k: round(float(np.subtract(*np.percentile(r[:, k], [75, 25]))), 3)  # noqa: E731
    return dict(frames=len(r), roll=round(float(np.median(r[:, 0])), 3), pitch=round(float(np.median(r[:, 1])), 3),
                roll_iqr=iqr(0), pitch_iqr=iqr(1))


def camera_tilts(mission, state, tree, every):
    out = {}
    for camera, host in CAMERAS:
        bags = sorted(glob.glob(str(mission / f"*_{host}_depth_cameras*.bag")))
        image, info = f"/depth_camera_{camera}/depth/image_rect_raw", f"/depth_camera_{camera}/depth/camera_info"
        K, last, rows = None, -1e9, []
        for path in bags:
            with rosbag.Bag(path) as bag:
                for topic, m, _ in bag.read_messages(topics=[info, image]):
                    if topic == info:
                        K = np.array(m.K).reshape(3, 3)
                        continue
                    t = m.header.stamp.to_sec()
                    if K is None or t - last < every:
                        continue
                    last = t
                    reference = foothold_plane(state, t)
                    if reference is None or m.header.frame_id not in tree:
                        continue
                    points = ins.apply(tree.transform("base", m.header.frame_id), lc.depth_points(m, K, step=4, near=0.2, far=4.0))
                    floor = floor_plane(points, reference)
                    if floor is not None:
                        rows.append(tilt(floor, reference))
        out[camera] = summary(rows) if rows else dict(frames=0, why="no depth bag" if not bags else "no frame with a floor and a foothold plane")
    return out


def livox_tilt(mission, state, tree):
    bags = sorted(glob.glob(str(mission / LIVOX[0])))
    se = sorted(glob.glob(str(mission / STATE[0])))
    if not bags or not se:
        return dict(frames=0, why="needs Livox points and the state estimator")
    parts = [ins.read_odometry(path, STATE[2]) for path in se]
    motion = parts[0] if len(parts) == 1 else ins.Trajectory(
        np.concatenate([p.t for p in parts]), np.concatenate([p.p for p in parts]), Rotation.concatenate([p.r for p in parts]),
        parts[0].frame, parts[0].child)
    base_livox = tree.transform("base", "livox_lidar")
    rows = []
    for path in bags:
        for message in lc.nearest_messages(path, LIVOX[1], np.arange(motion.t[0] + 5, motion.t[-1] - 5, 1.0)).values():
            t = message.header.stamp.to_sec()
            reference = foothold_plane(state, t)
            if reference is None:
                continue
            p = ele.deskew(*ele.livox_points(message), base_livox, motion, t)
            r = np.hypot(p[:, 0], p[:, 1])
            floor = floor_plane(p[(r > 1.0) & (r < 6.0)], reference)
            if floor is not None:
                rows.append(tilt(floor, reference))
    return summary(rows) if rows else dict(frames=0, why="no scan with a floor and a foothold plane")


def mission_row(path, calibration, every):
    robot_tf = sorted(glob.glob(str(path / "*_lpc_tf*.bag")))
    if not robot_tf:
        return dict(mission=path.name, skipped="no robot TF (*_lpc_tf.bag)")
    state = contacts(path)
    if not len(state[0]):
        return dict(mission=path.name, skipped="no state estimator")
    with rosbag.Bag(robot_tf[0]) as bag:  # bag names do not always start with the recording time
        start = datetime.fromtimestamp(bag.get_start_time(), timezone.utc).isoformat(timespec="seconds")
    row = dict(mission=path.name, start=start)
    row["cameras"] = camera_tilts(path, state, ins.StaticTree(robot_tf), every)
    row["livox"] = livox_tilt(path, state, ins.StaticTree(robot_tf + list(calibration)))  # box calibration overrides box frames
    return row


def pool(rows, min_missions=6, max_iqr=0.5, min_tilt=0.5):
    """Per camera: camera minus Livox per mission, the median over missions, the spread and a leave-one-out check."""
    pooled = {}
    for camera, _ in CAMERAS:
        values, names = [], []
        for row in rows:
            box, own = row.get("livox", {}), row.get("cameras", {}).get(camera, {})
            if box.get("frames", 0) >= MIN_FRAMES and own.get("frames", 0) >= MIN_FRAMES:
                values.append((own["roll"] - box["roll"], own["pitch"] - box["pitch"]))
                names.append(row["mission"])
        if not values:
            continue
        x = np.array(values)
        median = np.median(x, axis=0)
        iqr = np.subtract(*np.percentile(x, [75, 25], axis=0))
        held_out = np.array([np.hypot(*(x[k] - np.median(np.delete(x, k, axis=0), axis=0))) for k in range(len(x))]) if len(x) > 2 else np.array([np.inf])
        size = float(np.hypot(*median))
        agree = len(x) >= min_missions and bool((iqr <= max_iqr).all())
        reasons = [] if agree else [f"{len(x)} missions, IQR {iqr[0]:.2f}/{iqr[1]:.2f} deg: missions disagree"]
        if size < min_tilt:
            reasons.append(f"tilt {size:.2f} deg below {min_tilt}")
        elif size < 2 * np.median(held_out):
            reasons.append(f"tilt {size:.2f} deg less than twice the held-out error {np.median(held_out):.2f}")
        pooled[camera] = dict(missions=len(x), roll=round(float(median[0]), 2), pitch=round(float(median[1]), 2), tilt=round(size, 2),
                              roll_iqr=round(float(iqr[0]), 2), pitch_iqr=round(float(iqr[1]), 2),
                              held_out_median=round(float(np.median(held_out)), 2), held_out_max=round(float(np.max(held_out)), 2),
                              propose=not reasons, why_not="; ".join(reasons),
                              per_mission={n: [round(float(a), 2), round(float(b), 2)] for n, (a, b) in zip(names, values)})
    return pooled


def corrections(pooled, rows, name):
    starts = sorted(r["start"] for r in rows if "start" in r)
    entries = []
    for camera, p in pooled.items():
        if not p["propose"]:
            continue
        entries.append(dict(name=f"anymal_depth_{camera}_{name}", parent="base",
                            children=[f"depth_camera_{camera}", f"depth_camera_{camera}_camera"],
                            valid_from=starts[0][:10] + "T00:00:00+00:00", valid_until=starts[-1][:10] + "T23:59:59+00:00",
                            rotation_rpy_deg=[p["roll"], p["pitch"], 0.0], translation_xyz_m=[0.0, 0.0, 0.0],
                            evidence=dict(tool="estimate_depth_extrinsics.py", missions=p["missions"],
                                          spread_iqr_deg=[p["roll_iqr"], p["pitch_iqr"]],
                                          held_out_mission_error_deg=dict(median=p["held_out_median"], max=p["held_out_max"]))))
    return entries


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--missions", nargs="+", type=Path)
    parser.add_argument("--tf", nargs="+", type=Path, help="Box calibration TF of the deployment")
    parser.add_argument("--repool", type=Path, help="depth_extrinsics.json of an earlier run: pool its missions again")
    parser.add_argument("--every", type=float, default=0.5, help="Depth frame spacing, s")
    parser.add_argument("--min-missions", type=int, default=6)
    parser.add_argument("--max-iqr-deg", type=float, default=0.5)
    parser.add_argument("--min-tilt-deg", type=float, default=0.5)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--name", required=True, help="Deployment tag for the correction names, e.g. radar_2026-02")
    args = parser.parse_args(argv)
    if not args.repool and not (args.missions and args.tf):
        parser.error("give --missions and --tf, or --repool")
    args.output.mkdir(parents=True, exist_ok=True)
    found = json.loads(args.repool.read_text())["missions"] if args.repool else (mission_row(p, args.tf, args.every) for p in args.missions)
    rows = []
    for row in found:
        rows.append(row)
        if "skipped" in row:
            print(f"{row['mission']:40s} {row['skipped']}", flush=True)
            continue
        cams = " ".join(f"{c} {v['roll']:+.2f}/{v['pitch']:+.2f}" for c, v in row["cameras"].items() if v.get("frames"))
        box = row["livox"]
        print(f"{row['mission']:40s} Livox {box['roll']:+.2f}/{box['pitch']:+.2f} ({box['frames']}) · " if box.get("frames")
              else f"{row['mission']:40s} Livox: {box.get('why')} · ", cams, flush=True)
    pooled = pool(rows, args.min_missions, args.max_iqr_deg, args.min_tilt_deg)
    entries = corrections(pooled, rows, args.name)
    for camera, p in pooled.items():
        print(f"{camera:12s} {p['missions']:2d} missions: roll {p['roll']:+.2f} (IQR {p['roll_iqr']:.2f}) pitch {p['pitch']:+.2f} "
              f"(IQR {p['pitch_iqr']:.2f}) · held-out error {p['held_out_median']:.2f} (max {p['held_out_max']:.2f}) -> "
              + ("PROPOSE" if p["propose"] else p["why_not"]))
    (args.output / "depth_extrinsics.json").write_text(json.dumps(dict(pooled=pooled, corrections=entries, missions=rows), indent=1) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
