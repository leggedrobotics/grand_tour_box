"""Filter the decoded lidar clouds (box_auto filter_lidar_node): <prefix>_nuc_hesai_ready.bag, _nuc_livox_ready.bag,
_npc_velodyne_ready.bag.

The node reads its input bag and writes the output itself; it runs in a private ROS master (its parameters live
there), so filter stages for different lidars can run side by side in one container. Each output is written into a
hidden staging folder of the working copy and moved into place only when complete."""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from box_auto.utils import get_bag, upload_bag
from box_auto.utils.ros_session import private_ros_session


BAG_PATTERNS = {
    "livox": "*nuc_livox.bag",
    "hesai": "*nuc_hesai_post_processed.bag",
    "velodyne": "*npc_velodyne_processed.bag",
}
SUFFIXES = {
    "livox": ("nuc_livox.bag", "nuc_livox_ready.bag"),
    "hesai": ("nuc_hesai_post_processed.bag", "nuc_hesai_ready.bag"),
    "velodyne": ("npc_velodyne_processed.bag", "npc_velodyne_ready.bag"),
}


def resolve_inputs(lidars=None):
    """Discover local sensors, or require selected sensors (including downloads)."""
    selected = list(BAG_PATTERNS) if lidars is None else list(dict.fromkeys(lidars))
    unknown = set(selected) - set(BAG_PATTERNS)
    if unknown:
        raise ValueError(f"Unknown LiDAR(s): {', '.join(sorted(unknown))}")
    bags = []
    for lidar in selected:
        bag = get_bag(
            BAG_PATTERNS[lidar],
            auto_download=lidars is not None,
            return_upon_no_files=lidars is None,
        )
        if bag:
            bags.append((lidar, bag))
    if not bags:
        raise FileNotFoundError("No LiDAR input bags found")
    return bags


def run_filter(env, bag, out_bag):
    """Exit status of the filter node on bag -> out_bag (roslaunch in the session env)."""
    return subprocess.call(
        ["roslaunch", "box_auto", "box_filter_lidars.launch", "global_input_bag_path:=" + str(bag),
         "global_output_bag_path:=" + str(out_bag)],
        env=env,
    )


def filter_bag(env, bag, out_bag):
    out_bag = Path(out_bag)
    # The node picks hesai/livox/velodyne settings from the input path; the output name is free.
    staging = Path(tempfile.mkdtemp(prefix=".lidar_filter_", dir=out_bag.parent))
    try:
        staged = staging / out_bag.name
        status = run_filter(env, bag, staged)
        if status != 0:
            raise RuntimeError(f"LiDAR filtering failed for {bag} (exit status {status})")
        if not staged.is_file():
            raise RuntimeError(f"LiDAR filtering wrote no output for {bag}")
        os.replace(staged, out_bag)
    finally:
        shutil.rmtree(staging, ignore_errors=True)
    return str(out_bag)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Filter selected LiDAR bags, or discover local inputs.")
    parser.add_argument("--lidars", nargs="+", help="LiDAR names separated by spaces or commas: livox, hesai, velodyne")
    args = parser.parse_args(argv)
    selected = None if args.lidars is None else [name for item in args.lidars for name in item.split(",")]
    bags = resolve_inputs(selected)
    out_bags = []
    with private_ros_session() as env:
        for lidar, bag in bags:
            source_suffix, output_suffix = SUFFIXES[lidar]
            out_bags.append(filter_bag(env, bag, bag[:-len(source_suffix)] + output_suffix))
    upload_bag(out_bags)


if __name__ == "__main__":
    main()
