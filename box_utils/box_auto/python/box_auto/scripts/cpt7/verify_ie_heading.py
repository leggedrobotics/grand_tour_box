#!/usr/bin/env python3
"""Check the Inertial Explorer TC heading of a working copy against independent data; writes one JSON report.

The release heading is the IE TC attitude (cpt7_ie_tc.bag: odometry orientation = cpt7_imu in ENU, and raw
orientation_hrp = IE Heading/Roll/Pitch with their standard deviations). It is valid where IE has converged. Checks:
  heading      body +x azimuth of the odometry quaternion = the IE Heading column (the conversion)
  body_rates   rates from successive quaternions = CPT7 raw gyro, axis by axis (axes, signs, time)
  dlio         IE attitude vs DLIO (LiDAR-inertial, no GNSS) through the static TF: constant up to DLIO's drift
               (utils/dlio_heading.py; the dlio stage checks the same itself). DLIO that lost its heading is an error
               (its trajectory is wrong), one that wanders more than its drift a note.
  walking      robot forward axis (base, via TF) vs direction of travel while walking
  converged    heading standard deviation <= HEADING_SD_DEG at every epoch
Any failed check exits 1. Without an IE TC bag (indoor, tunnels) the report says so and the stage passes.

Output: <prefix>_cpt7_ie_heading_check.json
"""
import json
from pathlib import Path

import numpy as np
import rosbag

from box_auto.utils import MISSION_DATA
from box_auto.utils import dlio_heading
from box_auto.utils.dlio_heading import ie_solution, static_rotations

HEADING_SD_DEG = 1.0  # converged
# heading_p95_deg: the published quaternion's forward azimuth vs IE's own heading, the same numbers composed: 1e-13 deg in
# IE's order (heading, pitch, roll). 0.5 let the old order (roll before pitch, box PR #1203; 0.06 deg p95 on dubendorf_1) pass.
LIMITS = dict(heading_p95_deg=0.01, body_rate_corr=0.9, gyro_lag_ms=25, dlio_lost_deg=dlio_heading.LOST_DEG,
              dlio_wander_p95_deg=dlio_heading.WANDER_DEG, walking_median_deg=5.0)
MIN_RATE_STD = 0.02  # rad/s on every axis: less rotation makes the body-rate correlation meaningless (noted, not checked)
IE = "/boxi/inertial_explorer/tc/"
GYRO = "/gt_box/cpt7/offline_from_novatel_logs/imu"
wrap = lambda angle: (np.asarray(angle) + 180.0) % 360.0 - 180.0


def stats(values):
    values = np.asarray(values, dtype=float)
    return dict(n=int(len(values)), median=round(float(np.median(values)), 4),
                p95_abs=round(float(np.percentile(np.abs(values), 95)), 4), max_abs=round(float(np.max(np.abs(values))), 4))


def one(mission, pattern):
    paths = sorted(mission.glob(pattern))
    if len(paths) != 1:
        raise SystemExit(f"Expected one {pattern} in {mission}, found {len(paths)}")
    return str(paths[0])


def main():
    mission = Path(MISSION_DATA)
    prefix = one(mission, "*__original__*.yml").rsplit("/", 1)[1].split("__original__")[0]
    output = mission / f"{prefix}_cpt7_ie_heading_check.json"
    ie_bags = sorted(mission.glob("*_cpt7_ie_tc.bag"))
    if not ie_bags:
        output.write_text(json.dumps(dict(status="no IE TC solution: no release heading for this mission"), indent=1) + "\n")
        print("[NOTE] No IE TC solution in this working copy: no release heading to check")
        return 0
    t_ie, R_ie, v_body, heading, heading_sd = ie_solution(str(ie_bags[0]))
    # failed: the release heading or its body rates are wrong, or DLIO lost its heading (an error); noted: what only
    # describes the mission (DLIO's yaw wandering, how the robot walked, IE's own convergence) or a check that had nothing
    # to compare. errors: each failure in plain words
    report, failed, noted, errors = {}, [], [], []

    # The conversion: azimuth of the body +x axis (clockwise from north) = IE Heading
    forward = R_ie.apply([1.0, 0.0, 0.0])
    report["heading_quaternion_minus_ie_deg"] = stats(wrap(np.degrees(np.arctan2(forward[:, 0], forward[:, 1])) - heading))
    if report["heading_quaternion_minus_ie_deg"]["p95_abs"] > LIMITS["heading_p95_deg"]:
        failed.append("heading")

    # Body rates from the quaternions vs the raw gyro averaged over each 20 Hz interval
    t_g, w_g = [], []
    with rosbag.Bag(one(mission, "*_cpt7_raw_imu.bag")) as bag:
        for _, message, _ in bag.read_messages(topics=[GYRO]):
            a = message.angular_velocity; t_g.append(message.header.stamp.to_nsec()); w_g.append([a.x, a.y, a.z])
    t_g, cumulative = np.array(t_g), np.vstack([np.zeros(3), np.cumsum(w_g, axis=0)])
    w_q = (R_ie[:-1].inv() * R_ie[1:]).as_rotvec() / (np.diff(t_ie) / 1e9)[:, None]

    def gyro_mean(lag_ns):
        low, high = np.searchsorted(t_g, t_ie[:-1] + lag_ns), np.searchsorted(t_g, t_ie[1:] + lag_ns)
        valid = (high > low) & (high < len(t_g))
        return valid, (cumulative[high] - cumulative[low]) / np.maximum(high - low, 1)[:, None]
    valid, w_m = gyro_mean(0)
    correlation = [float(np.corrcoef(w_q[valid, axis], w_m[valid, axis])[0, 1]) for axis in range(3)]
    lag = min((float(np.mean(np.sum((w_q[v] - w[v]) ** 2, axis=1))), ms)
              for ms in range(-200, 201, 5) for v, w in [gyro_mean(ms * 1_000_000)])[1]
    turning = float(np.std(w_q[valid], axis=0).min()) if valid.any() else 0.0  # rad/s: a mission standing still has none
    report["body_rates_vs_gyro"] = dict(correlation_xyz=[round(c, 3) for c in correlation], best_lag_ms=lag,
                                        rate_std_min_rad_s=round(turning, 4))
    if turning < MIN_RATE_STD:
        noted.append("body_rates (too little rotation to compare)")
    elif min(correlation) < LIMITS["body_rate_corr"] or abs(lag) > LIMITS["gyro_lag_ms"]:
        failed.append("body_rates")

    # IE vs DLIO: R_enu<-cpt7 * (R_map<-lidar * R_lidar<-cpt7)^-1 stays at its start value up to DLIO's drift
    rotation, graph = static_rotations([one(mission, "*_tf_minimal.bag"), one(mission, "*_tf_model.bag")])
    t_d, R_d, xyz, frame = dlio_heading.dlio_poses(one(mission, "*_hesai_dlio.bag"))
    ie_xyz = []
    with rosbag.Bag(str(ie_bags[0])) as bag:
        for _, message, _ in bag.read_messages(topics=[IE + "odometry"]):
            ie_xyz.append([message.pose.pose.position.x, message.pose.pose.position.y])
    lidars = sorted(mission.glob("*_nuc_hesai_ready.bag"))
    zero = None
    if lidars:
        with rosbag.Bag(str(lidars[0])) as bag:
            zero = int(bag.get_start_time() * 1e9)  # the recording's start
    dlio = dlio_heading.compare(t_ie, R_ie, t_d, R_d, rotation(frame, "cpt7_imu"), zero, ie_xyz, xyz) if R_d is not None else None
    report["ie_minus_dlio_yaw_deg"] = dict(dlio or {}, said=dlio_heading.describe(dlio))
    if dlio is None:
        noted.append("dlio: " + dlio_heading.describe(dlio))
    elif dlio["lost"]:
        failed.append("dlio")
        errors.append(dlio_heading.describe(dlio))
    elif dlio["detrended_p95_deg"] > dlio_heading.WANDER_DEG:
        noted.append(dlio_heading.describe(dlio))

    # Robot forward axis vs direction of travel while walking (> 0.5 m/s)
    base = "base" if "base" in graph else "cpt7_imu"
    v_enu = R_ie.apply(v_body); moving = np.linalg.norm(v_enu[:, :2], axis=1) > 0.5
    robot = (R_ie * rotation("cpt7_imu", base)).apply([1.0, 0.0, 0.0])
    if moving.sum() >= 200:
        report[f"{base}_forward_minus_travel_deg"] = stats(wrap(np.degrees(np.arctan2(robot[moving, 0], robot[moving, 1]))
                                                              - np.degrees(np.arctan2(v_enu[moving, 0], v_enu[moving, 1]))))
        if abs(report[f"{base}_forward_minus_travel_deg"]["median"]) > LIMITS["walking_median_deg"]:
            noted.append("walking (the robot's forward axis is not its direction of travel)")

    # Convergence: IE's own heading standard deviation
    report["heading_sd_deg"] = dict(max=round(float(heading_sd.max()), 4), p95=round(float(np.percentile(heading_sd, 95)), 4),
                                    epochs_over_limit=int((heading_sd > HEADING_SD_DEG).sum()), limit=HEADING_SD_DEG)
    if report["heading_sd_deg"]["epochs_over_limit"]:
        noted.append(f"converged ({report['heading_sd_deg']['epochs_over_limit']} epochs with IE's heading SD over {HEADING_SD_DEG} deg)")
    report.update(epochs=int(len(t_ie)), duration_s=round(float((t_ie[-1] - t_ie[0]) / 1e9), 1),
                  moving_fraction=round(float(moving.mean()), 3), limits=LIMITS, failed=failed, noted=noted,
                  status="FAILED" if failed else "verified")
    output.write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps(report, indent=1))
    for note in noted:
        print("[NOTE] IE heading check: " + note)
    wrong = [check for check in failed if check != "dlio"]
    if wrong:
        errors.insert(0, "the release IE heading failed its checks: " + ", ".join(wrong))
    for error in errors:
        print("[ERROR] " + error)
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
