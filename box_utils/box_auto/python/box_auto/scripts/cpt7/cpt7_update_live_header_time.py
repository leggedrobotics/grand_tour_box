#!/usr/bin/env python3
"""Replay CPT7 products with the same verified clock convention as RAWIMUSX."""

import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile

import rosbag

from box_auto.utils import get_bag, upload_bag
from box_auto.utils.atomic_file import atomic_output
from box_auto.utils.cpt7_time import receiver_seconds, resolve_time_convention
from box_auto.utils.ros_session import private_ros_session


def validate_replay(path, convention, *, transforms=False):
    """Catch failed/partial replays and a stale binary ignoring the new parameter."""
    expected = (
        {"/tf"}
        if transforms
        else {
            "/gt_box/cpt7/corrimu",
            "/gt_box/cpt7/gps/imu",
            "/gt_box/cpt7/gps/gps",
            "/gt_box/cpt7/gps/fix",
            "/gt_box/cpt7/inspva",
            "/gt_box/cpt7/odom",
        }
    )
    counts = {}
    with rosbag.Bag(str(path)) as bag:
        for topic, message, stamp in bag.read_messages():
            headers = [t.header for t in message.transforms] if transforms else [message.header]
            if not headers or any(h.stamp != stamp for h in headers):
                raise ValueError(f"Replay header/bag timestamps disagree: {path}, {topic}")
            if hasattr(message, "nov_header"):
                expected_time = receiver_seconds(message.nov_header) + convention.gps_to_mission_seconds
                if abs(stamp.to_sec() - expected_time) > 0.000002:
                    raise ValueError("CPT7 replay ignored the resolved clock convention; rebuild novatel_oem7_driver")
            counts[topic] = counts.get(topic, 0) + 1
    if not expected <= counts.keys():
        raise ValueError(f"Incomplete CPT7 replay {path}: missing {sorted(expected - counts.keys())}")
    return counts


def run_replayer(staged, convention):
    """Exit status of the CPT7 replayer on staged; in a private ROS master (its parameters), so this stage can run beside
    others in one container (roslaunch would otherwise start or join a master on the shared default port)."""
    with private_ros_session() as env:
        return subprocess.call(
            [
                "roslaunch",
                "novatel_oem7_driver",
                "cpt7_replay.launch",
                f"input_bag_path:={staged}",
                f"gps_to_mission_offset_seconds:={int(convention.gps_to_mission_seconds)}",
            ],
            env=env,
        )


def process(input_bag, *, utc_offset=None):
    # Keep outputs beside the caller's working path, even when the input is a
    # read-only symlink into the raw archive.
    input_bag = Path(input_bag).absolute()
    convention = resolve_time_convention([input_bag], utc_offset=utc_offset)
    if not convention.gps_to_mission_seconds.is_integer():
        raise ValueError("CPT7 live replay accepts only a verified whole-second time convention")
    output = input_bag.with_name(input_bag.stem + "_post_processed.bag")
    output_tf = input_bag.with_name(input_bag.stem + "_post_processed_tf.bag")
    # The submodule replayer deletes its prior output before running. Give it a
    # private copy of the input (a few MB to ~100 MB) so a failure cannot replace an
    # existing complete bag; all generated products stay in this directory. A copy,
    # not a link: the ledger refuses links in work storage, and exFAT has none.
    with tempfile.TemporaryDirectory(prefix=".cpt7_replay.", dir=input_bag.parent) as directory:
        staged = Path(directory) / input_bag.name
        shutil.copyfile(input_bag, staged)
        if run_replayer(staged, convention) != 0:
            raise RuntimeError("CPT7 replayer failed; existing outputs preserved")
        staged_output = staged.with_name(staged.stem + "_post_processed.bag")
        staged_tf = staged.with_name(staged.stem + "_post_processed_tf.bag")
        counts = validate_replay(staged_output, convention)
        tf_counts = validate_replay(staged_tf, convention, transforms=True)
        for source, destination in [(staged_output, output), (staged_tf, output_tf)]:
            with atomic_output(destination) as pending:
                shutil.copyfile(source, pending)
    convention.evidence["output_topic_counts"] = counts
    convention.evidence["tf_topic_counts"] = tf_counts
    convention.write_report(output.with_suffix(".time.json"))
    return output, output_tf


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-bag", type=Path)
    parser.add_argument("--utc-offset", type=float, help="Independently verified manual GPS-to-mission offset")
    parser.add_argument("--no-upload", action="store_true", help="Keep local outputs only")
    args = parser.parse_args()
    input_bag = args.input_bag or get_bag("*_nuc_cpt7.bag")
    output, _ = process(input_bag, utc_offset=args.utc_offset)
    if not args.no_upload:
        upload_bag(str(output))


if __name__ == "__main__":
    main()
