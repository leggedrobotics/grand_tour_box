#!/usr/bin/env python3
"""Correct the recorded ZED IMU, magnetometer and barometer of a working copy with merged/ZED_IMU_TIME.json.

The ZED replay writes no IMU: the release ZED IMU comes from the recorder's <prefix>_jetson_zed_sensors.bag, whose SDK
stamps carry the old driver's clock mapping error. $GRANDTOUR_ZED_IMU_TIME's table holds, per recording, the offset to
add to those stamps: the time-varying correction_table_ns where adopted, else the single offset. The recording is
found by its RAW split names (zed_bags), which merge_mission keeps in ORIGINAL_FILES. Barometer values above 2e5 are
divided by 100 (SDK 4.1 already gave Pa; the old recording driver multiplied by 100). Record times stay.

Output: <prefix>_jetson_zed_sensors_curvefixed.bag (curve) or <prefix>_jetson_zed_sensors_timefixed.bag (single
offset), never overwritten. Recordings without a recorded ZED IMU (ETNA: the IMU is inside the SVO2) are not handled.
"""
import json
import os
from pathlib import Path

import rosbag
import rospy

from box_auto.scripts.camera.zed2i import time_fix_offset
from box_auto.utils import MISSION_DATA
from box_auto.utils.atomic_file import atomic_output

TABLE_ENV = "GRANDTOUR_ZED_IMU_TIME"
TOPICS = ("/gt_box/zed2i_recording_driver/imu", "/gt_box/zed2i_recording_driver/mag", "/gt_box/zed2i_recording_driver/baro")
NS = 1_000_000_000


def table_entry(table, mission):
    """The table entry whose RAW ZED splits are this working copy's (top level or ORIGINAL_FILES)."""
    names = {path.name for folder in (mission, mission / "ORIGINAL_FILES") for path in folder.glob("*.bag")}
    hits = [entry for entry in table["recordings"].values() if entry.get("zed_bags") and set(entry["zed_bags"]) <= names]
    if len(hits) != 1:
        raise SystemExit(f"Expected one {TABLE_ENV} entry for the ZED bags in {mission}, found {len(hits)}")
    return hits[0]


def main():
    mission = Path(MISSION_DATA)
    sources = sorted(mission.glob("*_jetson_zed_sensors.bag"))
    if len(sources) != 1:
        raise SystemExit(f"Expected one merged *_jetson_zed_sensors.bag in {mission}, found {len(sources)} "
                         "(ETNA recordings need their ZED IMU recovered from the SVO2)")
    table_path = os.environ.get(TABLE_ENV)
    if not table_path:
        raise SystemExit(f"Set ${TABLE_ENV} to merged/ZED_IMU_TIME.json")
    entry = table_entry(json.loads(Path(table_path).read_text()), mission)
    adopted = bool(entry.get("adopted"))
    offset = time_fix_offset({"correction_table_ns": entry["correction_table_ns"]} if adopted
                             else {"offset_s": entry["single_offset_s"]})
    shift = offset if callable(offset) else (lambda stamp: offset)
    output = sources[0].with_name(sources[0].name[:-len(".bag")] + ("_curvefixed.bag" if adopted else "_timefixed.bag"))
    counts, scaled = {}, 0
    with atomic_output(output, overwrite=False) as temporary, rosbag.Bag(str(sources[0])) as reader, \
            rosbag.Bag(str(temporary), "w", compression="lz4") as writer:
        for topic, message, t in reader.read_messages():
            if topic in TOPICS:
                stamp = message.header.stamp.to_nsec()
                message.header.stamp = rospy.Time(*divmod(stamp + shift(stamp), NS))
            if topic == TOPICS[2] and message.fluid_pressure > 2e5:
                message.fluid_pressure /= 100.0
                scaled += 1
            writer.write(topic, message, t)
            counts[topic] = counts.get(topic, 0) + 1
    print(json.dumps(dict(input=sources[0].name, output=output.name, recording=entry["name"],
                          correction="time-varying curve" if adopted else f"single offset {entry['single_offset_s']} s",
                          messages=counts, barometer_scaled_to_pa=scaled), indent=1))


if __name__ == "__main__":
    main()
