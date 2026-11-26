#!/usr/bin/env python3
"""Velodyne VLP-16 packets to point clouds (<prefix>_npc_velodyne_processed.bag).

1. Merges the robot TF, the static TF and the Velodyne packets into one bag (hidden staging folder in the working copy)
2. Replays it through the Velodyne driver's transform nodelet (any_velodyne_pointcloud grandtour_replay.launch) in a
   private ROS master, so the stage can run beside other stages in one container
3. The nodelet converts the packets to point clouds (/anymal/velodyne/points) and writes them with the packets
4. The motion-undistorted clouds (/anymal/velodyne/points_undistorted) are computed offline from those clouds and the
   recorded robot trajectory (pointcloud_undistortion, the deskewer of the Hesai and Livox): every point moved to the
   scan's first point with the transform at its own time. The nodelet's own undistortion looked TF up live and silently
   reused the previous transform when TF for a packet had not arrived yet, so it differed from run to run; this gives
   the same clouds on every run; scans before the trajectory's first or after its last pose are left out of this topic
   (they stay in /anymal/velodyne/points). Same format as before: stamped
   at the scan's first point, per-point "time" relative to it, frame velodyne_lidar.

Playback starts as soon as the nodelet and its TF listener are connected and the stage ends when the nodelet has
written the last packet (it is required: roslaunch exits with it); no fixed waits. The bag is moved into place only
when complete."""

import bisect
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import rosbag

from box_auto.utils import get_bag, upload_bag, BOX_AUTO_SCRIPTS_DIR
from box_auto.utils.ros_session import bag_closed, finish, private_ros_session, start_playback, stop, stop_tree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pointcloud_undistortion import launch_undistorter  # noqa: E402

PATTERNS = ["*_lpc_tf.bag", "*_tf_static_start_end.bag", "*_npc_velodyne.bag"]
PACKETS = "/lidar/packets"
CONSUMED = [PACKETS, "/tf", "/tf_static"]  # the transform nodelet's packets and its TF listener
OUTPUT_TOPICS = ["/anymal/velodyne/packets", "/anymal/velodyne/points", "/anymal/velodyne/points_undistorted"]
RATE = 3
# Clouds just outside the robot trajectory (the VLP-16 records before the first and after the last robot pose) have no
# pose to undistort with. Where the robot stood still over the trajectory's first / last STILL_S (moved < STILL_M, turned
# < STILL_DEG), a cloud up to HOLD_S beyond it is the undistorted cloud already (no motion in its 0.1 s): kept as measured.
STILL_S, STILL_M, STILL_DEG, HOLD_S = 3.0, 0.02, 1.0, 5.0
POINTS, PACKETS_OUT = "/anymal/velodyne/points", "/anymal/velodyne/packets"


def trajectory_ends(tf_bag):
    """(first, last) stamp of the robot trajectory (odom -> base in the robot TF) and, per end, whether the robot stood
    still over STILL_S there."""
    import numpy as np
    from scipy.spatial.transform import Rotation
    poses = []
    with rosbag.Bag(str(tf_bag)) as bag:
        for _, message, _ in bag.read_messages(topics=["/tf"]):
            for transform in message.transforms:
                if transform.header.frame_id == "odom" and transform.child_frame_id == "base":
                    p, q = transform.transform.translation, transform.transform.rotation
                    poses.append((transform.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    if not poses:
        return None, None, (False, False)
    poses = np.array(sorted(poses))

    def still(window):
        moved = np.linalg.norm(window[:, 1:4] - window[0, 1:4], axis=1).max()
        turned = np.degrees((Rotation.from_quat(window[:, 4:]) * Rotation.from_quat(window[0, 4:]).inv()).magnitude()).max()
        return bool(moved < STILL_M and turned < STILL_DEG)
    first, last = poses[0, 0], poses[-1, 0]
    return first, last, (still(poses[poses[:, 0] <= first + STILL_S]), still(poses[poses[:, 0] >= last - STILL_S]))


def replay(inputs, output_bag_path):
    output_bag_path = Path(output_bag_path)
    staging = Path(tempfile.mkdtemp(prefix=".velodyne_replay_", dir=output_bag_path.parent))
    try:
        merged = staging / "merged_for_velodyne_replay.bag"
        print(f"Merging bags into {merged}", flush=True)
        subprocess.run(
            ["python3", str(Path(BOX_AUTO_SCRIPTS_DIR) / "general/merge_bags.py"), "--input=" + ",".join(inputs),
             "--output=" + str(merged)],
            check=True,
        )
        with rosbag.Bag(str(inputs[-1])) as bag:
            packets = bag.get_message_count(topic_filters=[PACKETS])
        staged = staging / output_bag_path.name
        with private_ros_session() as env:
            launch = subprocess.Popen(
                ["roslaunch", "any_velodyne_pointcloud", "grandtour_replay.launch", "input_rosbag_path:=" + str(merged),
                 "output_rosbag_path:=" + str(staged)],
                env=env,
            )
            player = None
            try:
                player = start_playback(env, merged, CONSUMED, RATE, watch={"Velodyne replay (roslaunch)": launch})
                # The nodelet closes its bag after the last packet and then ends (it is required: roslaunch follows),
                # but roslaunch waits up to 19 s more for its nodelet manager: the closed bag is the end.
                finish(launch, player, done=lambda: bag_closed(staged))
            finally:
                if player is not None:
                    stop(player)
                stop_tree(launch)
        with rosbag.Bag(str(staged)) as bag:
            counts = {topic: bag.get_message_count(topic_filters=[topic]) for topic in OUTPUT_TOPICS}
        print("Velodyne replay: %s from %d packet messages" % (counts, packets), flush=True)
        if not counts[PACKETS_OUT] or not counts[POINTS]:  # the nodelet's own undistorted clouds are not used (offline below)
            raise ValueError("The Velodyne replay wrote no point clouds: %s" % counts)
        if counts[POINTS] != packets:
            # The nodelet's TF filter drops scans it cannot transform (e.g. packets long before the first /tf): a few at
            # the ends are a note; more than the undistortion's 10 % below is missing data
            if counts[POINTS] < 0.9 * packets:
                raise ValueError("The Velodyne replay converted only %d of %d scans" % (counts[POINTS], packets))
            print("[NOTE] %d of %d Velodyne scans converted (the others had no robot TF yet or any more)" % (counts[POINTS], packets), flush=True)
        deskewed = staging / "deskewed.bag"
        launch_undistorter(run_camera_sync=False, input_image_path=None, input_image_topic="", input_rosbag_path=str(staged),
                           input_trajectory_bag_path=str(inputs[0]), input_tf_static_bag_path=str(inputs[1]),
                           output_bag_path=str(deskewed), pcd_topic_in=POINTS, child_frame="base", target_frame="odom",
                           unified_undistortion=True)
        final = staging / ("final_" + output_bag_path.name)
        with rosbag.Bag(str(staged)) as nodelet, rosbag.Bag(str(deskewed)) as offline, \
                rosbag.Bag(str(final), "w", compression="lz4") as out:
            for topic, raw, t in nodelet.read_messages(topics=[PACKETS_OUT, POINTS], raw=True):
                out.write(topic, raw, t, raw=True)
            written, done = 0, []
            for topic, message, t in offline.read_messages(topics=[POINTS + "_undistorted"]):
                out.write(topic, message, t)
                done.append(message.header.stamp.to_sec())  # the undistorter's stamp lies within a scan of the cloud's
                written += 1
            done.sort()
            # clouds the trajectory does not cover: kept as measured where the robot stood still at that end
            first, last, (still_first, still_last) = trajectory_ends(inputs[0])
            kept = left = 0
            for topic, message, t in nodelet.read_messages(topics=[POINTS]):
                stamp = message.header.stamp.to_sec()
                near = bisect.bisect_left(done, stamp - 0.05)
                if near < len(done) and done[near] <= stamp + 0.05:
                    continue
                if first is not None and ((still_first and first - HOLD_S <= stamp <= first + 0.2)
                                          or (still_last and last - 0.2 <= stamp <= last + HOLD_S)):
                    out.write(POINTS + "_undistorted", message, t)
                    kept += 1
                else:
                    left += 1
        print("VLP-16 undistorted: %d of %d clouds; %d just outside the robot trajectory kept as measured (the robot stood "
              "still there)" % (written, counts[POINTS], kept), flush=True)
        if written + kept < 0.9 * counts[POINTS]:
            raise ValueError("Offline undistortion wrote only %d of %d clouds" % (written + kept, counts[POINTS]))
        if left:
            print("[NOTE] %d of %d VLP-16 clouds outside the robot trajectory left out (the robot moved there, or they lie "
                  "more than %.0f s beyond it)" % (left, counts[POINTS], HOLD_S), flush=True)
        os.replace(final, output_bag_path)
    finally:
        shutil.rmtree(staging, ignore_errors=True)
    return output_bag_path


if __name__ == "__main__":
    inputs = [get_bag(pattern) for pattern in PATTERNS]
    output_bag_path = get_bag("*_npc_velodyne.bag").replace(".bag", "_processed.bag")
    replay(inputs, output_bag_path)
    upload_bag(output_bag_path)
    exit(0)
