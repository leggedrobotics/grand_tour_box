#!/usr/bin/env python3
"""Radar time correction: <prefix>_nuc_radar_timefixed.bag, every radar header stamp plus the installation's measured
time_offset_s (box_auto/cfg/radar_calibration.yaml; -0.118 s for the Chiyun radar: the driver stamps a frame ~118 ms
after the radar measured it). Bag record times stay. A /boxi/postprocessing/radar_time message records what was applied.
Runs only when the dataset settings enable the radar (postprocessing.yaml radar: true, the explorer's Radar tick).
"""
import json
from pathlib import Path

import rosbag
import rospy
from std_msgs.msg import String

from box_auto.utils import MISSION_DATA
from box_auto.utils.atomic_file import atomic_output
from box_auto.utils.dataset_settings import load_dataset_settings, resolve_dataset_config
from box_auto.utils.radar_calibration import load_radar_calibration
from box_auto.utils.stage_status import run_stage

CALIBRATION = Path(__file__).resolve().parents[4] / "cfg" / "radar_calibration.yaml"
TOPIC, PROVENANCE = "/ti_mmwave/radar_scan_pcl_0", "/boxi/postprocessing/radar_time"


def main(report):
    mission = Path(MISSION_DATA)
    if not load_dataset_settings(resolve_dataset_config(mission)).radar:
        report.skipped("radar not enabled for this dataset (postprocessing.yaml radar: false)")
        return
    sources = sorted(path for path in mission.glob("*_nuc_radar*.bag") if not path.name.endswith("_timefixed.bag"))
    if len(sources) != 1:
        raise SystemExit(f"Expected one merged *_nuc_radar.bag in {mission}, found {[p.name for p in sources]}")
    profile = load_radar_calibration(CALIBRATION)
    offset = rospy.Duration.from_sec(profile["time_offset_s"])
    output = sources[0].with_name(sources[0].name[:-len(".bag")] + "_timefixed.bag")
    with rosbag.Bag(str(sources[0])) as reader:  # the release reads only this topic: a bag without it is no radar data
        if not reader.get_message_count(topic_filters=[TOPIC]):
            raise SystemExit(f"{sources[0].name} has no {TOPIC} messages")
    count = 0
    with atomic_output(output, overwrite=False) as temporary, rosbag.Bag(str(sources[0])) as reader, \
            rosbag.Bag(str(temporary), "w", compression="lz4") as writer:
        t = None
        for topic, message, t in reader.read_messages():
            if topic == TOPIC:
                message.header.stamp += offset
                count += 1
            writer.write(topic, message, t)
        writer.write(PROVENANCE, String(json.dumps(dict(time_offset_s=profile["time_offset_s"], calibration=profile["calibration_id"],
                                                      profile_sha256=profile["profile_sha256"], messages=count))), t)
    report.output(output, f"{count} radar frames, stamps {profile['time_offset_s'] * 1e3:+.0f} ms")


if __name__ == "__main__":
    raise SystemExit(run_stage("radar_time", main))
