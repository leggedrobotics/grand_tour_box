#!/usr/bin/env python3
"""Decode the Hesai packets (<prefix>_nuc_hesai.bag) into point clouds (<prefix>_nuc_hesai_post_processed.bag).

The driver replays the packets in a private ROS master, so the stage can run beside other stages in one container.
Playback starts as soon as the driver is connected (every packet message is decoded, the first one included) and the
stage ends when the driver has decoded its queue and exits by itself: no fixed waits. The driver writes into a hidden
staging folder of the working copy, not the container's RAM /tmp (which long recordings would overflow); the complete
bag is then moved into place, so a failed run never replaces an existing output."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import rosbag

from box_auto.utils import WS, get_bag, upload_bag
from box_auto.utils.ros_session import finish, private_ros_session, start_playback, stop

PACKETS = "/gt_box/hesai/packets"
POINTS = "/gt_box/hesai/points"
CONFIG = Path(WS) / "src/grand_tour_box/box_drivers/hesai_lidar_ros_driver/config/packet_replay.yaml"
RATE = 5  # replay speed; the driver decodes every message in order, so the output does not depend on it


def decode(input_bag, output_bag):
    """Replay input_bag through the Hesai driver and publish output_bag; raises on any failure."""
    input_bag, output_bag = Path(input_bag), Path(output_bag)
    staging = Path(tempfile.mkdtemp(prefix=".hesai_replay_", dir=output_bag.parent))
    try:
        staged = staging / output_bag.name
        with private_ros_session() as env:
            # ~output_rosbag_path: the driver writes exactly this file and leaves publishing to this script. Its SDK
            # logs to ./log.log: run it in the staging folder so that file is not left in the working copy.
            driver = subprocess.Popen(
                ["rosrun", "hesai_ros_driver", "hesai_ros_driver_node", "_config_path:=" + str(CONFIG),
                 "_input_rosbag_path:=" + str(input_bag), "_output_rosbag_path:=" + str(staged)],
                env=env, cwd=staging,
            )
            player = None
            try:
                player = start_playback(env, input_bag, [PACKETS], RATE, watch={"Hesai driver": driver}, topics=[PACKETS])
                # The driver ends by itself once the last packet message is decoded (it knows the count from the bag).
                finish(driver, player)
            finally:
                for process in (player, driver):
                    if process is not None:
                        stop(process)
        if driver.returncode != 0:
            # 1: the driver received fewer packet messages than the bag holds, or out-of-order stamps.
            raise RuntimeError("Hesai driver failed (exit %d); see its messages above" % driver.returncode)
        if not staged.is_file():
            raise RuntimeError("The Hesai driver ignored ~output_rosbag_path; rebuild hesai_ros_driver")
        with rosbag.Bag(str(staged)) as bag:
            clouds = bag.get_message_count(topic_filters=[POINTS])
        if not clouds:
            raise ValueError("The Hesai replay wrote no point clouds")
        print("Hesai replay: %d point clouds" % clouds, flush=True)
        os.replace(staged, output_bag)
    finally:
        shutil.rmtree(staging, ignore_errors=True)
    return output_bag


if __name__ == "__main__":
    input_rosbag_path = get_bag("*_nuc_hesai.bag")
    output_bag_path = input_rosbag_path.replace("_nuc_hesai.bag", "_nuc_hesai_post_processed.bag")
    decode(input_rosbag_path, output_bag_path)
    upload_bag(output_bag_path)
