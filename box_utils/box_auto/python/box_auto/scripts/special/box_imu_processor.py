#!/usr/bin/env python3
"""Legacy STIM post-processing (C++ post_processor_node): adds one constant time offset to every STIM stamp and
replaces the working copy's *_jetson_stim.bag with the result.

The offset comes from the recording's stim entry in the mission registry (box_auto/cfg/missions.yaml, offset_ns: the
slips before the recording started), or --stim-offset-ms. The node cannot undo FIFO slips during a recording, so an
entry with slips is refused: the ledger's imu_intrinsics stage (update_imu_intrinsics.py) applies both. Do not run
both on one working copy: the offset would be added twice.
"""
from time import sleep
from box_auto.utils import (
    WS,
    get_bag,
    MISSION_DATA,
    kill_roscore,
    upload_bag,
    run_ros_command,
)
from box_auto.utils import mission_registry
from pathlib import Path
import argparse
import shutil
import os


def stim_offset_ms(mission):
    """The registry's constant STIM offset for this working copy, in ms."""
    key, entry = mission_registry.entry_for(mission)
    stim = (entry or {}).get("stim")
    if not stim or stim.get("offset_ns") is None:
        raise ValueError(f"No stim.offset_ns in the mission registry for {mission} (entry {key}); set it or pass --stim-offset-ms")
    if stim.get("slips"):
        raise ValueError(f"Registry entry {key} lists {len(stim['slips'])} STIM slips during the recording; this constant-offset "
                         "processor cannot undo them: use update_imu_intrinsics.py")
    return stim["offset_ns"] / 1e6


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Script configuration")
    parser.add_argument(
        "--config_name",
        type=str,
        default="boxi_imu_processor",  # boxi_imu_processor
        help="The name of the configuration file. Default is 'boxi_imu_processor'.",
    )
    parser.add_argument("--stim-offset-ms", type=float, help="Constant offset to add, in ms (default: the mission registry)")
    args = parser.parse_args()
    print(f"Using configuration: {args.config_name}")

    config_path = str(Path(WS) / "src/grand_tour_box/box_utils/box_auto/cfg" / (args.config_name + ".yaml"))
    bag_pattern = "*_jetson_stim.bag"
    mode = "stim"

    # Iterate through each output pattern to ensure it is located where its expected.
    global_bag_path = get_bag(pattern=bag_pattern, auto_download=False, rglob=False)
    global_outbag_path = global_bag_path.replace("_jetson_stim.bag", "_jetson_stim_ready.bag")
    # Remove global_outbag_path if it exists
    if os.path.exists(global_outbag_path):
        os.remove(global_outbag_path)
        print(f"Removed existing file: {global_outbag_path}")

    timeoffset = args.stim_offset_ms if args.stim_offset_ms is not None else stim_offset_ms(MISSION_DATA)
    print(f"STIM time offset to add: {timeoffset:+.3f} ms")

    kill_roscore()
    run_ros_command(
        f"roslaunch box_auto box_imu_processor.launch time_offset_to_apply:={timeoffset} input_rosbag_file:={global_bag_path} output_rosbag_file:={global_outbag_path} mode:={mode}",
        background=False,
    )

    failed_file = Path("/tmp/stim320_failed")
    if failed_file.exists():
        raise RuntimeError("File 'stim320_failed' found in mission data.")

    # Replace the original bag with the processed bag
    shutil.move(global_outbag_path, global_bag_path)
    upload_bag([global_bag_path])

    print("\033[92mBox IMU processing finished.\033[0m")
    sleep(1)
