#!/usr/bin/env python3

import os
import shutil
import argparse
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time
import rosbag
from box_auto.utils import dlio_heading
from box_auto.utils.pipeline_inputs import require_topic, resolve_dlio_imu
from box_auto.utils import (
    get_bag,
    upload_bag,
    BOX_AUTO_SCRIPTS_DIR,
    MISSION_DATA,
    check_duplicate_timestamps,
)
from box_auto.utils.ros_session import private_ros_session, stop

# DLIO offline (dlio_offline.launch): OpenMP threads of its registration (fixed, so two runs write the same messages)
# and threads of its submap build (any number gives the same result). 16 + 12 keep up with the 10 Hz Hesai on this
# 32-core machine; a busy machine makes the stage slower, never different.
DLIO_THREADS = 16
DLIO_BUILD_THREADS = 12
# A scan registers against the submap built 3 scans before it (as live DLIO does when its builds take that long; same
# result in every run). Oxford 2026-11-24 against every scan's own previous submap: as accurate or better (heading
# 0.30-0.40° vs 0.30-0.78° from IE TC; trajectory within 0-15 mm) and twice as fast (Jesus 11:48 for 10:57 of data).
DLIO_SUBMAP_LAG = 3
# No new output for this long: DLIO is stuck (it writes every scan's clouds as it goes)
DLIO_STALL_S = 15 * 60


def compute_gravity(lat_deg, altitude_m):
    """
    Compute the local gravitational acceleration using the International Gravity Formula 1980.

    Parameters:
        lat_deg (float): Latitude in degrees.
        altitude_m (float): Altitude in meters above sea level.

    Returns:
        float: Gravitational acceleration in m/s².
    """
    # Convert latitude from degrees to radians
    lat_rad = math.radians(lat_deg)

    # Calculate sine of latitude and sine of twice the latitude
    sin_lat = math.sin(lat_rad)
    sin2_lat = math.sin(2 * lat_rad)

    # International Gravity Formula 1980
    g = 9.780327 * (1 + 0.0053024 * sin_lat**2 - 0.0000058 * sin2_lat**2) - 3.086e-6 * altitude_m
    return g


def gnss_origin(mission):
    """(latitude, longitude, altitude, source) of the mission for its local gravity: the IE TC solution's origin (its
    navsatfix_origin topic, whatever its namespace: /boxi in the release bags, /gt_box from the exporter), else the median
    of the CPT7's own valid GNSS fixes, else None (no GNSS at all, e.g. a tunnel). An IE TC bag without its origin is an
    error: the bag is broken, and standard gravity would hide it."""
    for path in sorted(mission.glob("*_cpt7_ie_tc*.bag")):
        with rosbag.Bag(str(path)) as bag:
            topics = [t for t in bag.get_type_and_topic_info().topics if t.endswith("/inertial_explorer/tc/navsatfix_origin")]
            if not topics:
                raise SystemExit(f"{path.name} has no IE TC origin topic (*/inertial_explorer/tc/navsatfix_origin)")
            for _, message, _ in bag.read_messages(topics=topics[:1]):
                return message.latitude, message.longitude, message.altitude, f"IE TC origin, {path.name}"
            raise SystemExit(f"{path.name}: its IE TC origin topic {topics[0]} has no message")
    fixes = []
    for path in sorted(mission.glob("*_nuc_cpt7*.bag")):
        with rosbag.Bag(str(path)) as bag:
            for _, message, _ in bag.read_messages(topics=["/gt_box/cpt7/gps/fix"]):
                if message.status.status >= 0 and math.isfinite(message.latitude) and abs(message.latitude) > 1e-6:
                    fixes.append((message.latitude, message.longitude, message.altitude))
    if fixes:
        fixes.sort()
        lat, lon, alt = (sorted(column)[len(column) // 2] for column in zip(*fixes))
        return lat, lon, alt, f"median of {len(fixes)} CPT7 GNSS fixes"
    return None


def launch_nodes(
    patterns, output_bag_name, lidar_topic, imu_topic, tag, post_fix, rotational_offset, translation_offset
):
    """Run DLIO offline on the merged IMU + TF + lidar bag (dlio_offline.launch), in a private ROS master (the launch
    needs one for its parameters), so the stage can run beside other stages in one container.

    DLIO reads the bag itself in recording order and processes every scan to completion before the next message: no
    rosbag play at rate 1, where a busy machine made DLIO fall behind, register scans against IMU data seconds ahead and
    lose its heading. The result no longer depends on the machine's speed or load, and two runs write the same messages.
    DLIO writes a summary file only when it reached the end of its data; without it the stage fails. The merged input
    and DLIO's output live in a hidden staging folder of the working copy; the output is moved into place only when
    complete."""
    inputs = []
    for pattern in patterns:
        f = get_bag(pattern)
        inputs.append(f)
        timestamp = str(f).split("/")[-1]
        timestamp = timestamp.split("_")[0]

    assert len(inputs) == len(patterns), "Failure did not find all the bags required"
    # Never infer a topic from the filename alone. In particular, internal STIM
    # bags contain /gt_box/stim320/imu and replayed ZED uses /boxi/zed2i/imu/data.
    require_topic(inputs[0], imu_topic, "sensor_msgs/Imu")
    require_topic(inputs[-1], lidar_topic, "sensor_msgs/PointCloud2")

    output_bag_path = os.path.join(MISSION_DATA, f"{timestamp}_{tag}dlio{post_fix}.bag")
    staging = Path(tempfile.mkdtemp(prefix=".dlio_replay_", dir=MISSION_DATA))
    try:
        merged_rosbag_path = str(staging / "merged_for_dlio_prep.bag")
        print(f"Merging bags into {merged_rosbag_path}")
        subprocess.run(
            [
                "python3",
                str(Path(BOX_AUTO_SCRIPTS_DIR) / "general/merge_bags.py"),
                "--input=" + ",".join(inputs),
                "--output=" + merged_rosbag_path,
            ],
            check=True,
        )

        # Local gravity at the mission's GNSS position (IE TC origin, else the CPT7's own fix)
        origin = gnss_origin(Path(MISSION_DATA))
        if origin is not None:
            lat, lon, alt, source = origin
            gravity = compute_gravity(lat, alt)
            print(f"Local gravity {gravity:.5f} m/s² at {lat:.6f}, {lon:.6f}, {alt:.1f} m ({source})", flush=True)
        else:
            gravity = 9.80665
            print("[NOTE] No GNSS position in this mission (no IE TC origin, no CPT7 fix): DLIO uses standard gravity "
                  "9.80665 m/s²", flush=True)

        check_duplicate_timestamps(merged_rosbag_path, lidar_topic)

        staged = staging / f"{output_bag_name}.bag"
        summary_path = staging / "dlio_offline_summary.json"
        with private_ros_session() as env:
            env = dict(env, OMP_NUM_THREADS=str(DLIO_THREADS))
            launch = subprocess.Popen(
                [
                    "roslaunch", "direct_lidar_inertial_odometry", "dlio_offline.launch", f"gravity:={gravity}",
                    f"abliation_rotation_offset:={rotational_offset}",
                    f"abliation_translation_offset:={translation_offset}", f"input_rosbag_path:={merged_rosbag_path}",
                    f"output_rosbag_folder_path:={staging}", f"output_rosbag_name:={output_bag_name}",
                    f"imu_topic:={imu_topic}", f"pointcloud_topic:={lidar_topic}",
                    f"offline_build_threads:={DLIO_BUILD_THREADS}", f"offline_submap_lag:={DLIO_SUBMAP_LAG}",
                    f"offline_summary_path:={summary_path}",
                ],
                env=env,
            )
            try:
                wait_for_dlio(launch, staged)
            finally:
                stop(launch)
        if not summary_path.is_file():
            print("[ERROR] DLIO stopped before the end of its data (no completion summary); see its log above", flush=True)
            raise SystemExit(1)
        summary = json.loads(summary_path.read_text())
        print(f"DLIO offline: {summary['scans']} of {summary['scans_in_bag']} scans ({summary['ended']}), "
              f"{summary['seconds']:.0f} s, {summary['peak_gib']:.1f} GiB peak memory", flush=True)

        with rosbag.Bag(str(staged)) as bag:  # also fails on a bag DLIO did not close
            clouds = bag.get_message_count(topic_filters=["/dlio/deskewed_point_cloud"])
        if not clouds:
            raise ValueError("DLIO wrote no deskewed point clouds")
        check_duplicate_timestamps(str(staged), "/dlio/deskewed_point_cloud")
        os.replace(staged, output_bag_path)
    finally:
        shutil.rmtree(staging, ignore_errors=True)
    check_heading(output_bag_path, inputs[1], inputs[-1])

    upload_bag(output_bag_path)


def wait_for_dlio(launch, output):
    """Wait until DLIO's roslaunch ends (DLIO is required there: the launch ends with it). DLIO stuck (its output not
    growing for DLIO_STALL_S) is an error, not a wait without end."""
    size, since = -1, time.monotonic()
    while True:
        try:
            launch.wait(timeout=5)
            return
        except subprocess.TimeoutExpired:
            pass
        now = output.stat().st_size if output.exists() else -1
        if now != size:
            size, since = now, time.monotonic()
        elif time.monotonic() - since > DLIO_STALL_S:
            print(f"[ERROR] DLIO wrote nothing for {DLIO_STALL_S // 60} minutes: stuck, stopped", flush=True)
            raise SystemExit(1)


def check_heading(dlio_bag, tf_bag, lidar_bag):
    """DLIO's yaw against the IE TC heading (utils/dlio_heading.py): DLIO that lost its heading fails the stage (its
    trajectory is wrong; the stages using it wait), its bag stays to be looked at. Without an IE TC solution: nothing to
    compare."""
    ie_bags = sorted(Path(MISSION_DATA).glob("*_cpt7_ie_tc.bag"))
    if not ie_bags:
        print("DLIO heading: no IE TC solution in this working copy, nothing to compare it with")
        return
    t_ie, R_ie, _, _, _ = dlio_heading.ie_solution(str(ie_bags[0]))
    t_d, R_d, xyz, frame = dlio_heading.dlio_poses(str(dlio_bag))
    rotation, _ = dlio_heading.static_rotations([str(tf_bag)])
    with rosbag.Bag(str(ie_bags[0])) as bag:
        ie_xyz = [[m.pose.pose.position.x, m.pose.pose.position.y] for _, m, _ in bag.read_messages(topics=[dlio_heading.IE + "odometry"])]
    with rosbag.Bag(str(lidar_bag)) as bag:
        zero = int(bag.get_start_time() * 1e9)  # the recording's start
    result = dlio_heading.compare(t_ie, R_ie, t_d, R_d, rotation(frame, "cpt7_imu"), zero, ie_xyz, xyz)
    said = dlio_heading.describe(result)
    if result is not None and result["lost"]:
        print("[ERROR] " + said)
        raise SystemExit(1)
    print(("[NOTE] " if result is None or result["detrended_p95_deg"] > dlio_heading.WANDER_DEG else "DLIO heading: ") + said)


def parse_arguments():
    parser = argparse.ArgumentParser(description="Configure LiDAR and IMU options.")
    parser.add_argument(
        "--lidar",
        choices=["hesai", "livox", "velodyne"],
        default="hesai",
        help="Select the LiDAR configuration (default: hesai).",
    )
    parser.add_argument(
        "--imu",
        choices=["stim320", "cpt7", "ap20", "adis", "alphasense", "livox", "zed2i"],
        default="cpt7",
        help="Select the IMU configuration (default: cpt7).",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_arguments()

    imu_path, imu_topic = resolve_dlio_imu(args.imu, MISSION_DATA)
    imu_pattern = Path(imu_path).name

    # Check the existence of the TF static bag
    res = get_bag("*_tf_static_start_end.bag", return_upon_no_files=True)
    # Resolve LiDAR information prefer filtered pointclouds
    if args.lidar == "hesai":
        get_bag("*_nuc_hesai_ready.bag")
        if res is None:
            patterns = [imu_pattern, "*_tf_static.bag", "*_nuc_hesai_ready.bag"]
        else:
            patterns = [imu_pattern, "*_tf_static_start_end.bag", "*_nuc_hesai_ready.bag"]

        lidar_topic = "/gt_box/hesai/points"
        tag = "hesai_"
    elif args.lidar == "livox":
        get_bag("*_nuc_livox_ready.bag")
        if res is None:
            patterns = [imu_pattern, "*_tf_static.bag", "*_nuc_livox_ready.bag"]
        else:
            patterns = [imu_pattern, "*_tf_static_start_end.bag", "*_nuc_livox_ready.bag"]

        lidar_topic = "/gt_box/livox/lidar"
        tag = "livox_"
    elif args.lidar == "velodyne":
        get_bag("*_npc_velodyne_ready.bag")
        patterns = [imu_pattern, "*_tf_minimal.bag", "*_npc_velodyne_ready.bag"]
        lidar_topic = "/anymal/velodyne/points"
        tag = "velodyne_"
    else:
        print(f"LiDAR not supported: {args.lidar}")
        exit(2)

    # Ablation study
    post_fix = ""
    rotational_offset = 0.0  # degree
    if not rotational_offset == 0.0:
        if rotational_offset < 0:
            rotational_offset_str = str(abs(rotational_offset)).replace(".", "_point_")
            post_fix = "_rot_minus_" + rotational_offset_str + "deg"
        else:
            rotational_offset_str = str(rotational_offset).replace(".", "_point_")
            post_fix = "_rot_" + rotational_offset_str + "deg"

    translation_offset = 0.0  # millimeter
    if not translation_offset == 0.0:
        if translation_offset < 0:
            post_fix = "_trans_minus_" + str(abs(translation_offset)) + "mm"
        else:
            post_fix = "_trans_" + str(translation_offset) + "mm"

    output_bag_name = f"dlio_replayed_{args.lidar}_{args.imu}"
    launch_nodes(
        patterns, output_bag_name, lidar_topic, imu_topic, tag, post_fix, rotational_offset, translation_offset
    )
    exit(0)
