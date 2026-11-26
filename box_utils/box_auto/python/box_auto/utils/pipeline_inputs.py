"""Resolve processing-stage bags together with their actual topic contracts."""

from pathlib import Path

import rosbag


def require_topic(path, topic, message_type):
    with rosbag.Bag(str(path), "r") as bag:
        info = bag.get_type_and_topic_info().topics.get(topic)
        if info is None or info.msg_type != message_type or info.message_count == 0:
            raise ValueError(f"{path} requires nonempty {topic} ({message_type})")


def resolve_stream(directory, patterns, topic, message_type):
    """Prefer the first available processing stage; reject ambiguous/bad input."""
    for pattern in patterns:
        matches = sorted(Path(directory).glob(pattern))
        if len(matches) > 1:
            raise ValueError("Ambiguous input for " + pattern + ": " + str(matches))
        if matches:
            require_topic(matches[0], topic, message_type)
            return str(matches[0]), topic
    raise FileNotFoundError("Missing input: " + ", ".join(patterns))


# These are pre-release bag/topic pairs. Public /boxi names are introduced only
# by release export (except ZED replay, which already writes a /boxi namespace).
DLIO_IMU_INPUTS = {
    "stim320": (("*_jetson_stim_intrinsics.bag", "*_jetson_stim.bag"), "/gt_box/stim320/imu"),
    "cpt7": (("*_cpt7_raw_intrinsics.bag", "*_cpt7_raw_imu.bag"), "/gt_box/cpt7/offline_from_novatel_logs/imu"),
    "ap20": (("*_jetson_ap20_intrinsics.bag", "*_jetson_ap20_synced.bag"), "/gt_box/ap20/imu"),
    "adis": (("*_jetson_adis_intrinsics.bag", "*_jetson_adis.bag"), "/gt_box/adis16475_node/imu"),
    "zed2i": (("*_jetson_zed2i_prop_intrinsics.bag", "*_jetson_zed2i_prop.bag"), "/boxi/zed2i/imu/data"),
    "alphasense": (("*_nuc_alphasense_intrinsics.bag", "*_nuc_alphasense.bag"), "/gt_box/alphasense_driver_node/imu"),
    "livox": (("*_nuc_livox_intrinsics.bag", "*_nuc_livox.bag"), "/gt_box/livox/imu_si_compliant"),
}


# Time-corrected ZED IMU bags, best first (stepfixed: New_college 2025-09-15-11-34-58; curvefixed: time-varying;
# timefixed: one offset per recording; recovered: decoded from the SVO2 where no bag was recorded).
ZED_IMU_FIXES = ("stepfixed", "curvefixed", "timefixed", "recovered")


def resolve_dlio_imu(imu, directory):
    patterns, topic = DLIO_IMU_INPUTS[imu]
    if imu == "zed2i":
        # This recording keeps sensor samples in auxiliary bags; SVO replay can
        # contain only VIO. Prefer calibrated inputs, then the recorded IMU,
        # before falling back to an SVO-derived IMU that may not exist. The old
        # recording driver mis-mapped the ZED IMU clock: a time-corrected copy
        # (clock step undone, time-varying, single offset) or one recovered from
        # the SVO2 replaces the recorded bag wherever it exists.
        recorded = "/gt_box/zed2i_recording_driver/imu"
        candidates = [
            (patterns[0], topic),
            ("*_jetson_zed_sensors_intrinsics.bag", recorded),
            *((f"*_jetson_zed_sensors_{fix}.bag", recorded) for fix in ZED_IMU_FIXES),
            ("*_jetson_zed_sensors.bag", recorded),
            (patterns[1], topic),
        ]
        for pattern, selected_topic in candidates:
            if list(Path(directory).glob(pattern)):
                return resolve_stream(directory, (pattern,), selected_topic, "sensor_msgs/Imu")
    return resolve_stream(directory, patterns, topic, "sensor_msgs/Imu")
