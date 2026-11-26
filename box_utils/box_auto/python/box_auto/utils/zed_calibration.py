"""ZED camera_info from the SDK's own calibration of the recording (the SVO2), written into replayed bags.

mount_replay() finishes a replay made with the exact 180° flip (zed2i_dataset_replay.launch, flip_images): the
upright pixels are on the public topics (right = the physical left camera, which the depth belongs to). It checks
that each topic's CameraInfo K is that physical camera's SDK calibration (the left/right association), writes the
SDK calibration rotated with the pixels, and sets the public frames zed2i_left / zed2i_right on images, CameraInfo,
depth and confidence. fix_bag() is the same correction for native (unrotated) replays.

The replay driver fills CameraInfo with the first five SDK distortion terms as plumb_bob. The ZED 2i's raw (unrectified)
calibration is a rational model with eight terms (k1, k2, p1, p2, k3, k4, k5, k6); dropping k4..k6 bends every
projection (GrandTour dataset issue #25). Here each raw camera_info gets distortion_model rational_polynomial with the
eight SDK terms, K is checked against the SDK, and P[3] is 0: each camera_info describes its own frame (the stereo
baseline is in TF), so tools that also apply TF do not add the baseline twice (box issue #1181).

CLI (fix bags replayed before this existed, e.g. an anonymized copy):
  python3 -m box_auto.utils.zed_calibration --svo <mission>_jetson_zed2i.svo2 --bags <bag> [<bag> ...]
"""
import argparse
import copy
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np
import rosbag

from box_auto.utils.atomic_file import atomic_output

CAMERA_INFO = {"/boxi/zed2i/left/camera_info": "left", "/boxi/zed2i/right/camera_info": "right"}  # native SDK sides
# Mounted replay: public topic prefix -> (public frame, physical SDK camera). The ZED hangs upside down.
MOUNTED = {"/boxi/zed2i/right": ("zed2i_right", "left"), "/boxi/zed2i/left": ("zed2i_left", "right")}
DEPTH_TOPICS = ("/boxi/zed2i/depth/image_raw/compressed", "/boxi/zed2i/confidence/image_raw/compressed")
DEPTH_INFO = "/boxi/zed2i/depth/camera_info"
DEPTH_FRAME = "zed2i_right"  # the SDK computes depth for the physical left camera
CALIBRATION_TOPIC = "/boxi/postprocessing/zed_calibration"


def sdk_calibration(svo):
    """{'left'|'right': dict(fx, fy, cx, cy, disto[12]), 'width', 'height', 'serial', 'baseline_m'} of the raw calibration."""
    import pyzed.sl as sl

    init = sl.InitParameters()
    init.set_from_svo_file(str(svo))
    init.depth_mode = sl.DEPTH_MODE.NONE
    init.svo_real_time_mode = False
    camera = sl.Camera()
    status = camera.open(init)
    if status != sl.ERROR_CODE.SUCCESS:
        raise RuntimeError(f"ZED SDK cannot open {svo}: {status}")
    try:
        info = camera.get_camera_information()
        raw = info.camera_configuration.calibration_parameters_raw
        result = {side: dict(fx=float(cam.fx), fy=float(cam.fy), cx=float(cam.cx), cy=float(cam.cy),
                             disto=[float(v) for v in cam.disto])
                  for side, cam in (("left", raw.left_cam), ("right", raw.right_cam))}
        result.update(width=int(info.camera_configuration.resolution.width), height=int(info.camera_configuration.resolution.height),
                      serial=int(info.serial_number), baseline_m=float(raw.get_camera_baseline()) / 1000.0)
    finally:
        camera.close()
    return result


def corrected(message, side):
    """CameraInfo with the SDK's full raw distortion, K checked, P[3] = 0."""
    result = copy.deepcopy(message)
    disto = side["disto"]
    if any(abs(v) > 1e-12 for v in disto[8:]):
        raise ValueError("ZED thin-prism distortion terms are set; ROS CameraInfo has no model for them")
    K = np.array(message.K).reshape(3, 3)
    expected = np.array([[side["fx"], 0, side["cx"]], [0, side["fy"], side["cy"]], [0, 0, 1]])
    if not np.allclose(K, expected, atol=1e-2):
        raise ValueError(f"camera_info K {K.tolist()} is not the SDK raw calibration {expected.tolist()}")
    if any(abs(v) > 1e-12 for v in disto[5:8]):
        result.distortion_model, result.D = "rational_polynomial", list(disto[:8])
    else:
        result.distortion_model, result.D = "plumb_bob", list(disto[:5])
    P = list(result.P)
    P[3] = 0.0
    result.P = P
    return result


def fix_bag(path, calibration):
    """Rewrite one replayed bag's raw camera_info in place (atomic); returns the number of messages changed."""
    path = Path(path)
    changed = 0
    with tempfile.TemporaryDirectory(prefix=".zed_calibration_", dir=path.parent) as directory:
        staged = Path(directory) / path.name
        with rosbag.Bag(str(path), "r") as source, rosbag.Bag(str(staged), "w", compression="lz4") as destination:
            for topic, raw, stamp, connection in source.read_messages(raw=True, return_connection_header=True):
                if topic in CAMERA_INFO:
                    message = raw[4]()
                    message.deserialize(raw[1])
                    destination.write(topic, corrected(message, calibration[CAMERA_INFO[topic]]), stamp, connection_header=connection)
                    changed += 1
                elif topic != CALIBRATION_TOPIC:  # an earlier note is replaced below
                    destination.write(topic, raw, stamp, raw=True, connection_header=connection)
            if changed:
                from std_msgs.msg import String
                import rospy
                note = String(data=json.dumps(dict(schema_version=1, source="ZED SDK calibration_parameters_raw",
                                                   distortion_model="rational_polynomial", p3="0 (own frame; baseline in TF)",
                                                   serial=calibration.get("serial"),
                                                   left=calibration["left"]["disto"][:8], right=calibration["right"]["disto"][:8])))
                destination.write(CALIBRATION_TOPIC, note, rospy.Time.from_sec(source.get_start_time()))
        if changed:
            with atomic_output(path) as pending:
                shutil.copyfile(staged, pending)
    return changed


def _deserialize(raw):
    message = raw[4]()
    message.deserialize(raw[1])
    return message


def _rewrite(path, change, note):
    """Rewrite one bag in place (atomic): change(topic, message) returns a message to write, or None to copy raw;
    message() deserializes the raw message."""
    from std_msgs.msg import String
    import rospy
    path = Path(path)
    with tempfile.TemporaryDirectory(prefix=".zed_mount_", dir=path.parent) as directory:
        staged = Path(directory) / path.name
        with rosbag.Bag(str(path), "r") as source, rosbag.Bag(str(staged), "w", compression="lz4") as destination:
            for topic, raw, stamp, connection in source.read_messages(raw=True, return_connection_header=True):
                if topic == CALIBRATION_TOPIC:
                    continue
                message = change(topic, lambda: _deserialize(raw))
                if message is None:
                    destination.write(topic, raw, stamp, raw=True, connection_header=connection)
                else:
                    destination.write(topic, message, stamp, connection_header=connection)
            destination.write(CALIBRATION_TOPIC, String(data=json.dumps(note)), rospy.Time.from_sec(source.get_start_time()))
        with atomic_output(path) as pending:
            shutil.copyfile(staged, pending)


def mounted_changes(calibration):
    """What mount_replay does to a flipped replay, for one pass over each bag: (images, depth, note, counts).

    images/depth(topic, message) return the message to write on a public topic (public frame; CameraInfo with the
    SDK calibration rotated with the pixels), or None for a message to keep; message() gives the deserialized
    message. note is the CALIBRATION_TOPIC note (a dict); counts counts the changed messages (check_mounted)."""
    from box_auto.utils.release_camera import rotate_camera_info
    counts = dict(images=0, camera_info=0, depth=0)

    def images(topic, message):
        prefix = topic.rsplit("/", 2)[0] if topic.endswith("/image_raw/compressed") else topic.rsplit("/", 1)[0]
        if prefix not in MOUNTED:
            return None
        frame, side = MOUNTED[prefix]
        message = message()
        if topic.endswith("/camera_info"):
            native = corrected(message, calibration[side])  # raises if K is not this physical camera's
            counts["camera_info"] += 1
            return rotate_camera_info(native, frame)
        message.header.frame_id = frame
        counts["images"] += 1
        return message

    def depth(topic, message):
        if topic not in DEPTH_TOPICS + (DEPTH_INFO,):
            return None
        message = message()
        counts["depth"] += 1
        if topic == DEPTH_INFO:
            return rotate_camera_info(message, DEPTH_FRAME)
        message.header.frame_id = DEPTH_FRAME
        return message

    note = dict(schema_version=1, source="ZED SDK calibration_parameters_raw", pixel_convention="grandtour_mounted",
                distortion_model="rational_polynomial", p3="0 (own frame; baseline in TF)", serial=calibration.get("serial"),
                zed2i_right="physical left camera (depth)", zed2i_left="physical right camera",
                left=calibration["left"]["disto"][:8], right=calibration["right"]["disto"][:8])
    return images, depth, note, counts


def check_mounted(counts):
    if not counts["images"] or not counts["camera_info"] or not counts["depth"]:
        raise ValueError(f"Mounted ZED replay incomplete: {counts}")


def mount_replay(images_bag, depth_bag, calibration):
    """Public frames and the SDK calibration, rotated with the pixels, for a flipped replay. Returns counts."""
    images, depth, note, counts = mounted_changes(calibration)
    _rewrite(images_bag, images, note)
    _rewrite(depth_bag, depth, note)
    check_mounted(counts)
    return counts


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--svo", type=Path, required=True)
    parser.add_argument("--bags", type=Path, nargs="+", required=True)
    args = parser.parse_args(argv)
    calibration = sdk_calibration(args.svo)
    for bag in args.bags:
        print(f"{bag.name}: {fix_bag(bag, calibration)} camera_info messages now carry the SDK's 8-term distortion, P[3] = 0")


if __name__ == "__main__":
    main()
