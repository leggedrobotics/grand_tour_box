#!/usr/bin/env python3

import argparse
import json
import rosbag
from tqdm import tqdm
from pathlib import Path
from box_auto.utils import get_bag, upload_bag, WS
from box_auto.utils import mission_registry
from box_auto.utils.stim_offset import SAMPLE_MS, slips_before_start
from box_auto.utils.stim_time import slips_from_entry, stim_offset_ns
from std_msgs.msg import String
import numpy as np
import yaml
import rospy

from box_auto.utils import imu_frames

CALIB_PATH = Path(WS) / "src/grand_tour_box/box_calibration/box_calibration/calibration/allan_variances"
CONFIG = {
    "stim320": {
        "pattern": "_jetson_stim.bag",
        "topics": ["/gt_box/stim320/imu"],
        "out_pattern": "_jetson_stim_intrinsics.bag",
        "frequency": 500,
    },
    "ap20": {
        "pattern": "_jetson_ap20_synced.bag",
        "topics": ["/gt_box/ap20/imu"],
        "out_pattern": "_jetson_ap20_intrinsics.bag",
        "frequency": 100,
    },
    "livox": {
        "pattern": "_nuc_livox.bag",
        "topics": ["/gt_box/livox/imu_si_compliant"],
        "out_pattern": "_nuc_livox_intrinsics.bag",
        "frequency": 200,
    },
    "adis": {
        "pattern": "_jetson_adis.bag",
        "topics": ["/gt_box/adis16475_node/imu"],
        "out_pattern": "_jetson_adis_intrinsics.bag",
        "frequency": 200,
    },
    "cpt7": {
        "pattern": "_cpt7_raw_imu.bag",
        "topics": [
            "/gt_box/cpt7/offline_from_novatel_logs/imu",
        ],
        "out_pattern": "_cpt7_raw_intrinsics.bag",
        "frequency": 100,
    },
    "alphasense": {
        "pattern": "_nuc_alphasense.bag",
        "topics": ["/gt_box/alphasense_driver_node/imu"],
        "out_pattern": "_nuc_alphasense_intrinsics.bag",
        "frequency": 200,
    },
    "zed2i": {  # The recorded ZED IMU with its time corrected (zed_imu_time.py: *_curvefixed or *_timefixed)
        "pattern": "_jetson_zed_sensors_*fixed.bag",
        "topics": ["/gt_box/zed2i_recording_driver/imu", "/gt_box/zed2i_recording_driver/mag"],
        "out_pattern": "_jetson_zed_sensors_intrinsics.bag",
        "frequency": 400,
    },
}


# ADIS16475: the driver multiplied the raw counts by the IIO sysfs scale, which the kernel prints with nine decimals
# (box_drivers/adi_imu_driver adis16475.cpp, exact scales since 2026-11-08). Recordings whose values lie on such a
# truncated grid are rescaled by exact / truncated: gyro x1.10965 and accel x1.01106 for the -2 variant (GrandTour gain
# 0.8990 against STIM320/CPT7 in 40 missions). Data from the fixed driver lies on no such grid and is left alone.
ADIS_SCALES = {  # field: [(truncated sysfs step, exact scale)], coarsest first (a 6e-9 grid also lies on 1e-9)
    "angular_velocity": [(2.6e-8, np.pi / 180 / (10 * 65536)), (6e-9, np.pi / 180 / (40 * 65536)), (1e-9, np.pi / 180 / (160 * 65536))],
    "linear_acceleration": [(3.7e-8, 9.80665 * 0.25e-3 / 65536)],
}


def adis_scale_factors(path, topic, sample=3000):
    """{field: factor} undoing the truncated-scale bug, found from the value grid of the first samples."""
    values = {field: [] for field in ADIS_SCALES}
    with rosbag.Bag(path) as bag:
        for i, (_, msg, _) in enumerate(bag.read_messages(topics=[topic])):
            if i >= sample:
                break
            for field in values:
                vector = getattr(msg, field)
                values[field] += [vector.x, vector.y, vector.z]
    factors = {}
    for field, candidates in ADIS_SCALES.items():
        data = np.array([v for v in values[field] if v != 0.0])
        for step, exact in candidates:
            if len(data) and np.max(np.abs(data / step - np.round(data / step))) < 1e-3:
                factors[field] = exact / step
                break
        else:
            factors[field] = 1.0
    return factors


ZED_IMU_FRAME = "zed2i_imu"
REFERENCE_IMUS = (("*_jetson_stim.bag", "/gt_box/stim320/imu"), ("*_cpt7_raw_imu.bag", "/gt_box/cpt7/offline_from_novatel_logs/imu"))


def zed_imu_rotation(path):
    """Rotation (zed2i_imu <- recorded data axes), found from the data: the ZED gyro fitted to a reference IMU through
    the calibration TF names the frame the recorder wrote (the SDK coordinate system depends on the driver version).
    No TF frame within imu_frames.MATCH_DEG of the data axes is an error, not a guess."""
    folder = Path(path).parent
    tf = sorted(folder.glob("*_tf_static.bag")) or sorted(folder.glob("*_tf_minimal.bag"))
    if not tf:
        raise RuntimeError("ZED IMU frame: no *_tf_static.bag (calibration stage) or *_tf_minimal.bag in " + str(folder))
    tree = imu_frames.tree_with_zed_aliases(tf)
    reference = next(((p, topic) for pattern, topic in REFERENCE_IMUS for p in sorted(folder.glob(pattern))), None)
    if reference is None:
        raise RuntimeError("ZED IMU frame: no reference IMU (STIM320 or CPT7 raw) in " + str(folder))
    t_ref, gyro_ref, _, ref_frame = imu_frames.read_imu(*reference)
    t, gyro, _, frame = imu_frames.read_imu(path, CONFIG["zed2i"]["topics"][0])
    fitted, _, correlation = imu_frames.fit_axes(t, gyro, t_ref, gyro_ref @ tree.transform("base", ref_frame)[:3, :3].T)
    match, deviation = imu_frames.matching_frame(tree, fitted)
    if deviation > imu_frames.MATCH_DEG or correlation < 0.8:
        raise RuntimeError(f"ZED IMU axes match no TF frame (nearest {match}, {deviation:.1f}°, correlation {correlation:.2f})")
    rotation = tree.transform(ZED_IMU_FRAME, match)[:3, :3]
    print(f"ZED IMU: recorded axes ({frame}) = {match} within {deviation:.1f}° (gyro correlation {correlation:.2f} with "
          f"{Path(reference[0]).name}); rotated into {ZED_IMU_FRAME}")
    return rotation


def rotate(msg, rotation):
    """Express an Imu or MagneticField message in another frame (vectors and covariances)."""
    turn = lambda v: rotation @ np.array([v.x, v.y, v.z])
    cov = lambda c: tuple((rotation @ np.reshape(c, (3, 3)) @ rotation.T).reshape(-1)) if c[0] >= 0 else c
    if msg._type == "sensor_msgs/Imu":
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = turn(msg.angular_velocity)
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = turn(msg.linear_acceleration)
        msg.angular_velocity_covariance = cov(msg.angular_velocity_covariance)
        msg.linear_acceleration_covariance = cov(msg.linear_acceleration_covariance)
        if msg.orientation_covariance[0] >= 0:
            raise RuntimeError("ZED IMU orientation present: rotating it is not implemented")
    else:
        msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z = turn(msg.magnetic_field)
        msg.magnetic_field_covariance = cov(msg.magnetic_field_covariance)
    msg.header.frame_id = ZED_IMU_FRAME
    return msg


STIM_TIME_TOPIC = "/boxi/postprocessing/stim_time"
ADIS_IMU = ("*_jetson_adis.bag", "/gt_box/adis16475_node/imu")


def stim_time(stim_bag, topic, stim_offset_ms=None):
    """(slip function or None, constant offset ns, provenance) for one recording's STIM: the FIFO slips during the
    recording, and 2 ms per slip before it started. Only slips are corrected; the STIM's own filter delay stays in the
    data. Both come from the recording's stim entry in the mission registry (cfg/missions.yaml); an explicit
    --stim-offset-ms replaces the constant; without either the slips before start are counted here against the ADIS
    (stim_offset), and a recording none of these covers stops the stage."""
    key, mission = mission_registry.entry_for(Path(stim_bag).parent)
    entry = (mission or {}).get("stim")
    slips = slips_from_entry(entry)
    provenance = dict(schema_version=2, registry=mission_registry.REGISTRY.name, registry_key=key,
                      slips=len(entry["slips"]) if slips else 0)
    if stim_offset_ms is not None:
        return slips, int(round(stim_offset_ms * 1e6)), dict(provenance, offset_source="--stim-offset-ms")
    if stim_offset_ns(entry) is not None:
        return slips, stim_offset_ns(entry), dict(provenance, offset_source="registry", stim=entry)
    reference = get_bag(ADIS_IMU[0], return_upon_no_files=True)
    if reference:
        stim_t, stim_g, _, _ = imu_frames.read_imu(stim_bag, topic)
        if slips:
            stim_t = stim_t + np.array([slips(int(round(t * 1e9))) for t in stim_t]) * 1e-9
        ref_t, ref_g, _, _ = imu_frames.read_imu(reference, ADIS_IMU[1])
        result = slips_before_start(ref_t, ref_g, stim_t, stim_g)
        if result["ok"]:
            return slips, int(round(result["slips"] * SAMPLE_MS * 1e6)), dict(
                provenance, offset_source="slips before start counted against " + Path(reference).name, measurement=result)
        raise ValueError(f"STIM slips before start not countable against {Path(reference).name}: {result['why']}; set "
                         f"stim.offset_ns in the mission registry entry {key or '(none: add the recording)'}")
    raise ValueError(f"No STIM time offset for {Path(stim_bag).name}: no stim.offset_ns in the mission registry (entry "
                     f"{key}) and no {ADIS_IMU[0]} to count slips against")


def process_bags(calibrations, stim_offset_ms=None) -> None:
    for k, v in CONFIG.items():
        calib = calibrations[k]

        accel_variance = calib["accelerometer_noise_density"] ** 2 * v["frequency"]
        gyro_variance = calib["gyroscope_noise_density"] ** 2 * v["frequency"]
        linear_acceleration_covariance = [accel_variance, 0.0, 0.0, 0.0, accel_variance, 0.0, 0.0, 0.0, accel_variance]

        # Angular velocity covariance
        angular_velocity_covariance = [gyro_variance, 0.0, 0.0, 0.0, gyro_variance, 0.0, 0.0, 0.0, gyro_variance]
        if not type(v["pattern"]) is list:
            v["pattern"] = [v["pattern"]]
            v["out_pattern"] = [v["out_pattern"]]

        for pattern, out_pattern in zip(v["pattern"], v["out_pattern"]):
            try:
                input_bag_path = get_bag("*" + pattern)
            except FileNotFoundError:  # not recorded: only the STIM (DLIO's IMU) must be there; two of one stays an error
                if k == "stim320":
                    raise
                print(f"[NOTE] No *{pattern} in the working copy: no {k} IMU intrinsics bag", flush=True)
                continue
            # The part of the name before the pattern (its literal start when it holds a wildcard) + out_pattern.
            name = Path(input_bag_path).name
            output_bag_path = str(Path(input_bag_path).with_name(name[:name.rindex(pattern.split("*")[0])] + out_pattern))
            slips, offset_ns, provenance = None, 0, None
            rotation = zed_imu_rotation(input_bag_path) if k == "zed2i" else None
            adis = adis_scale_factors(input_bag_path, v["topics"][0]) if k == "adis" else None
            if adis:
                print("ADIS16475 truncated-scale correction: " + ", ".join(f"{f} x{x:.5f}" for f, x in adis.items()))
            if k == "stim320":  # FIFO slips during the recording, then its constant offset against the CPT7
                slips, offset_ns, provenance = stim_time(input_bag_path, v["topics"][0], stim_offset_ms)
                print(f"STIM time: {provenance['slips']} slips undone, offset {offset_ns / 1e6:+.3f} ms "
                      f"({provenance['offset_source']}, registry entry {provenance['registry_key']})")

            with rosbag.Bag(input_bag_path, "r") as input_bag, rosbag.Bag(
                output_bag_path, "w", compression="lz4"
            ) as output_bag:
                with tqdm(total=input_bag.get_message_count(), desc=f"Processing {k}") as pbar:
                    for topic, msg, t in input_bag.read_messages(topics=v["topics"]):
                        if msg._type == "sensor_msgs/Imu":
                            msg.linear_acceleration_covariance = linear_acceleration_covariance
                            msg.angular_velocity_covariance = angular_velocity_covariance
                        if rotation is not None:
                            msg = rotate(msg, rotation)
                        if adis:
                            for field, factor in adis.items():
                                vector = getattr(msg, field)
                                vector.x, vector.y, vector.z = vector.x * factor, vector.y * factor, vector.z * factor

                        if "stim320" in topic:
                            add = (slips(msg.header.stamp.to_nsec()) if slips else 0) + offset_ns
                            msg.header.stamp = rospy.Time(*divmod(msg.header.stamp.to_nsec() + add, 10**9))

                        output_bag.write(topic, msg, t)
                        pbar.update(1)
                if provenance is not None:
                    output_bag.write(STIM_TIME_TOPIC, String(json.dumps(dict(provenance, offset_ns=offset_ns))), t)

            upload_bag(output_bag_path)


def load_calibrations():
    calibrations = {}
    for k, v in CONFIG.items():
        with open(CALIB_PATH / k / "imu.yaml", "r") as f:
            calibrations[k] = yaml.safe_load(f)
    return calibrations


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="IMU covariance metadata and STIM time corrections")
    parser.add_argument("--stim-offset-ms", type=float,
                        help="Constant STIM time offset to add, in ms (default: the mission registry's stim.offset_ns, else "
                             "the slips before the recording counted against the ADIS)")
    args = parser.parse_args()
    calibrations = load_calibrations()
    process_bags(calibrations, args.stim_offset_ms)
    exit(0)
