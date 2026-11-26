#!/usr/bin/env python3
"""Recompose the Inertial Explorer attitude of an exported IE bag (*_cpt7_ie_tc.bag, also rt/lc/ppp) in IE's order.

Bags exported before box PR #1203 composed IE's angles as heading, then roll, then pitch (from_euler("ZXY", [h, r, p])
about the NED/FRD axes). NovAtel defines heading, then pitch about the lateral axis, then roll about the forward axis
(from_euler("ZYX", [h, p, r])). The two agree only where roll or pitch is zero. From the bag's own raw topic
(orientation_hrp: x heading, y roll, z pitch, degrees) and with the exporter's fixed functions, this rewrites:
  odometry, pose_with_covariance, gps_path   orientation, and its covariance where the bag has the exporter's one
  odometry twist                             only where it is in the body frame (checked against the positions)
  robot_heading_deg                          azimuth of body +x, now IE's heading
  /tf                                        cpt7_imu -> enu_origin, the inverse pose: rotation and -R^T t
Everything else is copied as it is: positions, raw, navsatfix, biases, stamps and message order. The input is only
read; the output is a new bag. A bag whose orientation is not the old composition (already fixed, or another export)
is refused.

As the pipeline stage ie_attitude (--mission-data): every IE bag of the working copy (*_cpt7_ie_*.bag) is recomposed in
place, each replaced in one rename, so a stage reading it beside this one sees the old or the new bag, never a partial
one (only the attitude, /tf and body twist change). A bag already in IE's order is left as it is. RAW keeps its bags:
this runs on the working copy only. Writes <prefix>_cpt7_ie_attitude.json.

Usage: fix_ie_attitude.py INPUT.bag OUTPUT.bag
       fix_ie_attitude.py --mission-data MISSION_DIR
"""
import json
import sys
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

from box_auto.utils.atomic_file import atomic_output
from box_auto.scripts.cpt7.export_gps_gt_trajectory_bag import (
    FRAME_ID_BODY,
    FRAME_ID_WORLD,
    build_rot_wb_from_ie_hrp,
    orientation_covariance_enu,
)

SAME_DEG = 1e-6  # two orientations this close are the same composition
SAME_M = 1e-6
BODY_TWIST_MPS = 0.1  # median 1 s velocity error under which the twist is taken as body-frame
NED_TO_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


class AlreadyFixed(SystemExit):
    """The bag's orientation is already heading, pitch, roll: nothing to do."""


def old_rotation(heading, roll, pitch):
    """BODY -> ENU as exported before the fix: heading, then roll, then pitch."""
    return Rotation.from_matrix(NED_TO_ENU) * Rotation.from_euler("ZXY", [heading, roll, pitch], degrees=True)


def old_covariance(heading, roll, pitch, std_hrp_deg):
    """The exporter's attitude covariance for the old composition (to recognise it)."""
    rz = Rotation.from_euler("z", heading, degrees=True).as_matrix()
    rx = Rotation.from_euler("x", roll, degrees=True).as_matrix()
    jacobian = NED_TO_ENU @ np.column_stack((np.array([0.0, 0.0, 1.0]), rz[:, 0], (rz @ rx)[:, 1]))
    return (jacobian * np.square(np.deg2rad(std_hrp_deg))) @ jacobian.T


def angle_deg(a, b):
    return np.degrees(np.linalg.norm((a.inv() * b).as_rotvec(), axis=-1))


def quat(rotation):
    return rotation.as_quat().tolist()


def set_quaternion(target, values):
    target.x, target.y, target.z, target.w = values


def ie_prefixes(bag):
    topics = bag.get_type_and_topic_info().topics
    return [
        t[: -len("/raw")] for t, info in topics.items() if t.endswith("/raw") and info.msg_type == "gnss_msgs/GnssRaw"
    ]


def read_solution(bag, prefix):
    """Per stamp (ns): IE angles and deviations, and the published pose and twist."""
    raw, odom = {}, {}
    for topic, message, _ in bag.read_messages(topics=[prefix + "/raw", prefix + "/odometry"]):
        stamp = message.header.stamp.to_nsec()
        if topic.endswith("/raw"):
            o, s = message.orientation_hrp, message.orientation_hrp_std
            raw[stamp] = ([o.x, o.y, o.z], [s.x, s.y, s.z])
        else:
            if message.header.frame_id != FRAME_ID_WORLD:
                raise SystemExit(f"{topic}: frame {message.header.frame_id!r}, expected {FRAME_ID_WORLD!r}")
            p, q, v = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist.linear
            odom[stamp] = ([p.x, p.y, p.z], [q.x, q.y, q.z, q.w], [v.x, v.y, v.z])
    missing = sorted(set(odom) - set(raw))
    if not odom or missing:
        raise SystemExit(
            f"{prefix}: {len(odom)} odometry messages, {len(missing)} without a raw message at their stamp"
        )
    return raw, odom


def twist_in_body(stamps, positions, velocities, rotations):
    """Whether the odometry twist is body-frame: its mean over 1 s windows, rotated to ENU, matches the positions."""
    t = stamps * 1e-9
    j = np.searchsorted(t, t + 1.0)
    i = np.flatnonzero(j < len(t))
    j = j[i]
    moved = (positions[j] - positions[i]) / (t[j] - t[i])[:, None]

    def error(world):
        cumulative = np.vstack([np.zeros(3), np.cumsum(world, axis=0)])
        mean = (cumulative[j] - cumulative[i]) / (j - i)[:, None]
        return float(np.median(np.linalg.norm(mean - moved, axis=1)))

    as_body, as_world = error(rotations.apply(velocities)), error(velocities)
    return as_body < BODY_TWIST_MPS and as_body < as_world / 3.0, as_body, as_world


def fix(input_path, output_path, overwrite=False):
    """Write the recomposed bag (overwrite: may replace output_path, also the input itself); returns per IE solution
    what changed."""
    with rosbag.Bag(input_path) as bag:
        prefixes = ie_prefixes(bag)
        if not prefixes:
            raise SystemExit(f"{input_path}: no IE raw topic (gnss_msgs/GnssRaw .../raw)")
        tables = {}  # stamp -> new rotation, old rotation, position, std; per prefix
        for prefix in prefixes:
            raw, odom = read_solution(bag, prefix)
            stamps = np.array(sorted(odom), dtype=np.int64)
            hrp = np.array([raw[s][0] for s in stamps])
            published = Rotation.from_quat([odom[s][1] for s in stamps])
            old = Rotation.concatenate([old_rotation(*a) for a in hrp])
            new = Rotation.concatenate([build_rot_wb_from_ie_hrp(*a) for a in hrp])
            if angle_deg(published, new).max() < SAME_DEG:
                raise AlreadyFixed(f"{prefix}: the orientation is already heading, pitch, roll; nothing to fix")
            if angle_deg(published, old).max() > SAME_DEG:
                raise SystemExit(
                    f"{prefix}: the orientation is not the old heading, roll, pitch composition of raw "
                    f"(max {angle_deg(published, old).max():.3g} deg off); not a bag this tool knows"
                )
            positions = np.array([odom[s][0] for s in stamps])
            body, as_body, as_world = twist_in_body(stamps, positions, np.array([odom[s][2] for s in stamps]), old)
            forward = new.apply([1.0, 0.0, 0.0])
            azimuth = np.degrees(np.arctan2(forward[:, 0], forward[:, 1])) % 360.0
            heading_error = np.abs((azimuth - hrp[:, 0] + 180.0) % 360.0 - 180.0).max()
            if heading_error > SAME_DEG:
                raise SystemExit(f"{prefix}: recomposed forward axis is {heading_error:.3g} deg off IE's heading")
            change = angle_deg(old, new)
            print(
                f"{prefix}: {len(stamps)} epochs; |roll| max {np.abs(hrp[:, 1]).max():.1f}, |pitch| max "
                f"{np.abs(hrp[:, 2]).max():.1f} deg"
            )
            print(
                f"  orientation change: median {np.median(change):.3f}, p95 {np.percentile(change, 95):.3f}, max "
                f"{change.max():.3f} deg; {np.mean(change > 1.0) * 100:.1f} % of epochs over 1 deg"
            )
            print(
                f"  twist: {'body frame, rotated' if body else 'not body frame, unchanged'} (1 s velocity error: "
                f"as body {as_body:.3f}, as world {as_world:.3f} m/s); forward azimuth = IE heading to {heading_error:.1e} deg"
            )
            tables[prefix] = dict(
                new={s: new[k] for k, s in enumerate(stamps)},
                old={s: old[k] for k, s in enumerate(stamps)},
                position={s: positions[k] for k, s in enumerate(stamps)},
                angles={s: raw[s] for s in stamps},
                body=body,
                counts=dict(covariance=0, kept=0, tf=0),
                summary=dict(
                    epochs=len(stamps),
                    roll_max_deg=round(float(np.abs(hrp[:, 1]).max()), 3),
                    pitch_max_deg=round(float(np.abs(hrp[:, 2]).max()), 3),
                    change_deg=dict(
                        median=round(float(np.median(change)), 4),
                        p95=round(float(np.percentile(change, 95)), 4),
                        max=round(float(change.max()), 4),
                    ),
                    epochs_over_1deg_percent=round(float(np.mean(change > 1.0) * 100), 2),
                    twist_rotated=bool(body),
                    forward_azimuth_minus_heading_deg=float(heading_error),
                ),
            )

        def table_of(topic):
            return next(((p, tables[p]) for p in tables if topic.startswith(p + "/")), (None, None))

        def fix_pose(pose, covariance, table, stamp):
            set_quaternion(pose.orientation, quat(table["new"][stamp]))
            if covariance is None:
                return None
            cov = np.array(covariance, dtype=float).reshape(6, 6)
            angles, std = table["angles"][stamp]
            if not cov[3:, 3:].any():
                return covariance  # the bag has no attitude covariance (releases before #1201)
            if not np.allclose(cov[3:, 3:], old_covariance(*angles, std), rtol=1e-6, atol=1e-15):
                table["counts"]["kept"] += 1
                return covariance
            cov[3:, 3:] = orientation_covariance_enu(*angles, std)
            table["counts"]["covariance"] += 1
            return cov.flatten().tolist()

        compression = bag.get_compression_info().compression
        with atomic_output(output_path, overwrite=overwrite) as temporary, rosbag.Bag(
            str(temporary), "w", compression=compression
        ) as out:
            for topic, message, t, header in bag.read_messages(return_connection_header=True):
                prefix, table = table_of(topic)
                name = topic[len(prefix) + 1 :] if prefix else None
                if name in ("odometry", "pose_with_covariance"):
                    stamp = message.header.stamp.to_nsec()
                    message.pose.covariance = fix_pose(message.pose.pose, message.pose.covariance, table, stamp)
                    if name == "odometry" and table["body"]:
                        turn = (table["new"][stamp].inv() * table["old"][stamp]).as_matrix()
                        v = message.twist.twist.linear
                        v.x, v.y, v.z = (turn @ [v.x, v.y, v.z]).tolist()
                        cov = np.array(message.twist.covariance, dtype=float).reshape(6, 6)
                        cov[:3, :3] = turn @ cov[:3, :3] @ turn.T
                        message.twist.covariance = cov.flatten().tolist()
                elif name == "gps_path":
                    for pose in message.poses:
                        fix_pose(pose.pose, None, table, pose.header.stamp.to_nsec())
                elif name == "robot_heading_deg":
                    forward = table["new"][t.to_nsec()].apply([1.0, 0.0, 0.0])
                    message.data = float((np.degrees(np.arctan2(forward[0], forward[1])) + 360.0) % 360.0)
                elif topic in ("/tf", "/tf_static"):
                    for item in message.transforms:
                        if item.header.frame_id != FRAME_ID_BODY or item.child_frame_id != FRAME_ID_WORLD:
                            continue
                        stamp = item.header.stamp.to_nsec()
                        owner = [table for table in tables.values() if stamp in table["new"]]
                        if len(owner) != 1:
                            raise SystemExit(
                                f"{topic} {FRAME_ID_BODY}->{FRAME_ID_WORLD} at {stamp}: {len(owner)} IE solutions"
                            )
                        owner = owner[0]
                        r, p = item.transform.rotation, item.transform.translation
                        old_inverse, position = owner["old"][stamp].inv(), owner["position"][stamp]
                        if (
                            angle_deg(Rotation.from_quat([r.x, r.y, r.z, r.w]), old_inverse) > SAME_DEG
                            or np.abs(np.array([p.x, p.y, p.z]) + old_inverse.apply(position)).max() > SAME_M
                        ):
                            raise SystemExit(f"{topic} at {stamp}: not the inverse of the published pose")
                        inverse = owner["new"][stamp].inv()
                        set_quaternion(r, quat(inverse))
                        p.x, p.y, p.z = (-inverse.apply(position)).tolist()
                        owner["counts"]["tf"] += 1
                out.write(topic, message, t, connection_header=header)
    for prefix, table in tables.items():
        counts = table["counts"]
        print(
            f"  {prefix}: attitude covariance recomposed in {counts['covariance']} messages, {counts['kept']} kept "
            f"(not the exporter's); {counts['tf']} TF transforms rewritten"
        )
        table["summary"].update(covariance_recomposed=counts["covariance"], covariance_kept=counts["kept"], tf=counts["tf"])
    return {prefix: table["summary"] for prefix, table in tables.items()}


def fix_mission(mission):
    """The ie_attitude stage: every IE bag of a working copy in IE's order, in place; writes <prefix>_cpt7_ie_attitude.json."""
    mission = Path(mission)
    markers = sorted(mission.glob("*__original__*.yml"))
    if len(markers) != 1:
        raise SystemExit(f"Expected one mission marker (*__original__*.yml) in {mission}, found {len(markers)}")
    prefix = markers[0].name.split("__original__", 1)[0]
    bags = {}
    for bag in sorted(mission.glob("*_cpt7_ie_*.bag")):
        print(f"{bag.name}:")
        try:
            bags[bag.name] = dict(status="recomposed", solutions=fix(str(bag), str(bag), overwrite=True))
        except AlreadyFixed as done:
            print(f"  {done}")
            bags[bag.name] = dict(status="already heading, pitch, roll", detail=str(done))
    if not bags:  # accepted only where the registry marks the IE solution as never made (13 missions)
        gaps = mission / "known_gaps.json"
        marked = json.loads(gaps.read_text()).get("marked", {}).get("ie_tc") if gaps.is_file() else None
        if not marked:
            raise SystemExit("No IE bags (*_cpt7_ie_*.bag) in this mission, and cfg/missions.yaml does not mark ie_tc: "
                             "the public TF, heading check and release would lack the IE solution")
        print(f"[NOTE] No IE bags (*_cpt7_ie_*.bag): marked in the mission registry ({marked})")
    report = mission / f"{prefix}_cpt7_ie_attitude.json"
    with atomic_output(report) as temporary:
        temporary.write_text(json.dumps(dict(order="heading, pitch, roll (NovAtel)", bags=bags), indent=1) + "\n")
    print(f"Wrote {report}")


def main():
    if len(sys.argv) == 3 and sys.argv[1] == "--mission-data":
        fix_mission(sys.argv[2])
        return
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    source, target = Path(sys.argv[1]), Path(sys.argv[2])
    if target.resolve() == source.resolve() or target.exists():
        raise SystemExit(f"{target}: exists or is the input; give a new output path")
    fix(str(source), str(target))
    print(f"Wrote {target}")


if __name__ == "__main__":
    main()
