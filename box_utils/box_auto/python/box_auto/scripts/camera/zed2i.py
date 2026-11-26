#!/usr/bin/env python3
"""Replay SVO2 recordings into validated bags without modifying the input files."""

import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

import numpy as np
import rosbag
import rospy
from std_msgs.msg import String

from box_auto.utils.atomic_file import publish_no_replace
from box_auto.utils.ros_session import private_ros_session
from box_auto.utils.release_camera import ZED_REPLAY_TOPIC
from box_auto.utils.svo_frame_time import BROKEN_DRIFT_NS, frame_drift, frame_time_consistency
from box_auto.utils.zed_calibration import CALIBRATION_TOPIC, check_mounted, mounted_changes, sdk_calibration


REPLAY_TOPICS = {
    "images": {
        "/boxi/zed2i/" + side + suffix: kind
        for side in ("left", "right")
        for suffix, kind in (
            ("/image_raw/compressed", "sensor_msgs/CompressedImage"),
            ("/camera_info", "sensor_msgs/CameraInfo"),
        )
    },
    "depth": {
        "/boxi/zed2i/depth/image_raw/compressed": "sensor_msgs/CompressedImage",
        "/boxi/zed2i/confidence/image_raw/compressed": "sensor_msgs/CompressedImage",
        "/boxi/zed2i/depth/camera_info": "sensor_msgs/CameraInfo",
    },
    "prop": {"/boxi/zed2i/odom": "nav_msgs/Odometry"},
    "tf": {"/tf": "tf2_msgs/TFMessage"},
}


def stamp_shift(offset_ns):
    """rospy.Time -> rospy.Time moved by offset_ns: a constant, or a function of the stamp (ns)."""
    offset = offset_ns if callable(offset_ns) else (lambda _: offset_ns)
    return lambda stamp: rospy.Time(*divmod(stamp.to_nsec() + offset(stamp.to_nsec()), 1_000_000_000))


def _deserialize(raw):
    message = raw[4]()
    message.deserialize(raw[1])
    return message


def finish_bag(source, output, offset_ns=None, change=None, notes=()):
    """Write the published form of one replayed bag in one pass (the replay itself stays untouched).

    offset_ns (a constant, or a function of the stamp in ns; None: keep the times): every header stamp (TF transforms
    included) and record time moves by it. change(topic, message) returns the message to write instead (message()
    gives the deserialized, already shifted message) or None to keep it. notes ((topic, message) pairs) replace any
    message on their topics and come first, at the time of the first message: in the bag's first chunk, so the bag's
    start and end are those of its data (a note appended last at the start time made `rosbag info` report 0 s).
    Each message keeps the connection header the earlier separate passes gave it: the replay's, or after a time shift
    the one of the shifted (deserialized) message."""
    shift = stamp_shift(offset_ns) if offset_ns is not None else None
    replaced = {topic for topic, _ in notes}
    pending = list(notes)
    with rosbag.Bag(str(source), "r") as bag, rosbag.Bag(str(output), "w", compression="lz4") as destination:
        for topic, raw, t, connection in bag.read_messages(raw=True, return_connection_header=True):
            if topic in replaced:
                continue
            message = None
            if shift is not None:
                message = _deserialize(raw)
                for item in getattr(message, "transforms", ()):
                    item.header.stamp = shift(item.header.stamp)
                if hasattr(message, "header"):
                    message.header.stamp = shift(message.header.stamp)
                t = shift(t)
                kind = type(message)
                connection = dict(topic=topic, type=kind._type, md5sum=kind._md5sum, message_definition=kind._full_text)
            if pending:
                for note_topic, note in pending:
                    destination.write(note_topic, note, t)
                pending = []
            if change is not None:
                get = (lambda raw=raw: _deserialize(raw)) if message is None else (lambda message=message: message)
                changed = change(topic, get)
                if changed is not None:
                    message = changed
            if message is None:
                destination.write(topic, raw, t, raw=True, connection_header=connection)
            else:
                destination.write(topic, message, t, connection_header=connection)
    if pending:
        raise ValueError("ZED replay produced an empty bag: " + Path(source).name)


def shift_stamps(path, offset_ns):
    """Rewrite a replayed bag with every header stamp (TF transforms included) and record time moved by offset_ns:
    a constant, or a function of the SDK stamp (ns) for a mapping that wandered."""
    path = Path(path)
    shifted = path.with_name(path.name + ".shifted")
    finish_bag(path, shifted, offset_ns)
    shifted.replace(path)


def check_replayed(path, topics):
    """The replay wrote every expected topic, with messages, and nothing is missing."""
    with rosbag.Bag(str(path), "r") as bag:
        if not bag.get_message_count():
            raise ValueError("ZED replay produced an empty bag: " + Path(path).name)
        found = bag.get_type_and_topic_info().topics
    for topic, kind in topics.items():
        info = found.get(topic)
        if info is None or info.msg_type != kind or info.message_count == 0:
            raise ValueError(f"{path} requires nonempty {topic} ({kind})")


def time_fix_offset(path):
    """Offset (ns) to add to this recording's SDK stamps, from tools/fix_zed_time.py's report (a path, or the report
    itself). A report with a correction_table_ns ([SDK stamp ns, offset ns] pairs, tools/zed_curve.py) gives a
    function of the SDK stamp instead: piecewise linear between the pairs, held at the ends."""
    report = path if isinstance(path, dict) else json.loads(Path(path).read_text())
    if report.get("correction_table_ns"):
        stamps, offsets = (np.array(column, dtype=np.int64) for column in zip(*report["correction_table_ns"]))
        if len(stamps) < 2 or np.any(np.diff(stamps) <= 0) or not np.all(np.abs(offsets) < 2e18):
            raise ValueError("Implausible ZED time correction table in " + str(path))
        x, y = (stamps - stamps[0]).astype(float), (offsets - offsets[0]).astype(float)
        return lambda stamp: int(offsets[0]) + int(round(np.interp(stamp - stamps[0], x, y)))
    offset = float(report["offset_s"])
    if not abs(offset) < 2e9:
        raise ValueError("Implausible ZED time offset in " + str(path))
    return int(round(offset * 1e9))


def frame_imu_times(svo):
    """[(SVO2 frame time, SDK time of the IMU sample attached to that frame)], sorted, from the SVO2's per-frame
    integrated_sensors records (uint64 at byte 16 of each record's decoded data)."""
    from mcap.reader import make_reader  # SVO2 files are MCAP; only a time fix reads them

    rows = []
    with Path(svo).open("rb") as stream:
        for _, channel, message in make_reader(stream).iter_messages():
            if channel.topic.endswith("/integrated_sensors"):
                data = base64.b64decode(json.loads(message.data)["data"])
                rows.append((message.log_time, struct.unpack_from("<Q", data, 16)[0]))
    if not rows:
        raise ValueError("No per-frame IMU records in " + str(svo))
    return sorted(rows)


CONSTANT_FRAME_SPREAD_NS = 100_000_000


def frame_correction(svo, offset_ns):
    """Function of a replayed stamp (an SVO2 frame time): ns to add so that the frame sits on the IMU clock plus the
    IMU's offset (offset_ns: constant, or function of the IMU time).

    Most recordings keep frame time - attached IMU time constant (a few ms of per-frame jitter; the old driver
    mis-mapped only its IMU stream, sometimes with a step where the SDK re-mapped it): their frames move by that
    constant, keeping the SDK's own frame spacing, which is usually a ~1 ms change. In a few the SDK wrote frame times
    that trail the capture by up to 77 s at a wrong rate (a steady drift from frame to frame): there each frame goes to
    its attached IMU time plus the offset, and stamps that are no frame time are interpolated between frames."""
    offset = offset_ns if callable(offset_ns) else (lambda _: offset_ns)
    rows = frame_imu_times(svo)
    frames = np.array([frame for frame, _ in rows], dtype=np.int64)
    lead = frames - np.array([imu for _, imu in rows], dtype=np.int64)
    constant = int(np.median(lead))
    if np.percentile(np.abs(lead - constant), 99) < CONSTANT_FRAME_SPREAD_NS or abs(frame_drift(rows)) < BROKEN_DRIFT_NS:
        return lambda stamp: offset(int(stamp - constant)) - constant
    delta = np.array([imu + offset(int(imu)) - frame for frame, imu in rows], dtype=np.int64)
    exact = dict(zip(frames.tolist(), delta.tolist()))
    base = int(delta[0])  # interpolate the small remainder: a 1980 recording's delta does not fit a float exactly
    x, y = (frames - frames[0]).astype(float), (delta - base).astype(float)
    return lambda stamp: exact[stamp] if stamp in exact else base + int(round(np.interp(stamp - frames[0], x, y)))


def video_time(table_path, source):
    """(IMU offset, frame delay) in ns for one SVO2 from ZED_VIDEO_TIME.json, looked up by file name. The IMU offset
    comes from its time_fix report (a path below the table's folder), or its measured imu_offset_s; 0 keeps the
    frame times as recorded."""
    table_path = Path(table_path)
    names = {Path(source).name}
    for marker in Path(source).parent.glob("*__original__*.yml"):  # merge_mission renamed it to the UTC prefix
        time_str, original = marker.stem.split("__original__", 1)
        if Path(source).name.startswith(time_str + "_"):
            names.add(original + Path(source).name[len(time_str):])
    entries = [entry for key, entry in json.loads(table_path.read_text())["recordings"].items() if Path(key).name in names]
    if len(entries) != 1:
        raise ValueError(f"{Path(source).name}: {len(entries)} entries in {table_path}")
    (entry,) = entries
    if entry.get("time_fix"):
        offset = time_fix_offset(table_path.parent / entry["time_fix"])
    else:
        offset = int(round(float(entry.get("imu_offset_s", 0.0)) * 1e9))
    delay = float(entry["frame_delay_s"])
    if not -0.1 <= delay < 0.2:
        raise ValueError(f"Implausible ZED frame delay {delay} s for {Path(source).name}")
    return offset, int(round(delay * 1e9))


def replay_svo(source, output_folder, offset_ns=0, frame_delay_ns=0):
    """offset_ns: the recording's ZED IMU clock offset (old driver; a constant, or a function of the SDK stamp from
    time_fix_offset of a correction table). Replayed frames move to their attached IMU time plus that offset.
    frame_delay_ns: then added to every replayed stamp; the SDK's frame time lies this far before the image content."""
    source = Path(source).resolve(strict=True)
    if source.suffix != ".svo2" or not source.is_file():
        raise ValueError("Expected an SVO2 recording: " + str(source))
    output_folder = Path(output_folder)
    output_folder.mkdir(parents=True, exist_ok=True)
    suffixes = ("images", "depth", "prop", "tf")
    outputs = [output_folder / (source.stem + "_" + suffix + ".bag") for suffix in suffixes]
    for path in outputs:
        if os.path.lexists(path):
            raise FileExistsError(path)
    if not offset_ns:
        # A few SVO2 files carry frame times that are not the capture times; replaying them as recorded would put the
        # video seconds to minutes off. Their attached IMU times are right: require the correction.
        frames = frame_time_consistency(source)
        if frames["status"] == "FAIL":
            raise ValueError(f"{source.name}: {frames['message']}")
    # Upstream replay writes beside its SVO and removes existing output names.
    # Give it an owned copy so failure cannot damage the source dataset.
    with tempfile.TemporaryDirectory(prefix=".zed_replay_", dir=output_folder) as directory:
        staged = Path(directory) / source.name
        shutil.copyfile(source, staged)
        with private_ros_session() as environment:
            subprocess.run(
                ["roslaunch", "box_auto", "zed2i_dataset_replay.launch", "svo_file:=" + str(staged)],
                env=environment,
                check=True,
            )
        replayed = [staged.parent / destination.name for destination in outputs]
        for suffix, path in zip(suffixes, replayed):
            check_replayed(path, REPLAY_TOPICS[suffix])
        offset = None
        if offset_ns or frame_delay_ns:
            # The old recording driver kept the SDK's camera-to-host mapping for its IMU stream from camera open.
            # Each frame carries the SDK time of its IMU sample, so the IMU's offset places every frame; the SVO2
            # frame times themselves are not shifted by it (they are usually right already).
            correction = frame_correction(source, offset_ns) if offset_ns else (lambda _: 0)
            offset = lambda stamp: correction(stamp) + frame_delay_ns
        # The replay rotated the pixels exactly (flip_images) and put the physical left camera on the public "right"
        # topics. Set the public frames and the SDK calibration of this recording rotated with the pixels; the
        # driver's own CameraInfo has five plumb_bob terms of the eight-term rational model and a stereo P[3].
        images_change, depth_change, calibration_note, counts = mounted_changes(sdk_calibration(staged))
        digest = hashlib.sha256()
        with source.open("rb") as stream:
            for chunk in iter(lambda: stream.read(8 * 1024 * 1024), b""):
                digest.update(chunk)
        # Record the convention (rotated at replay, public frames) so the anonymizer and the release export know it
        # and refuse older native or half-rotated replays instead of trusting their headers.
        metadata = String(
            data=json.dumps(
                dict(
                    schema_version=1,
                    pixel_convention="grandtour_mounted",
                    rgb_geometry="unrectified",
                    camera_info="sdk_raw_calibration",
                    source_svo_sha256=digest.hexdigest(),
                    **(
                        {"time_correction": "frame_imu_time", "imu_offset": "table"}
                        if callable(offset_ns)
                        else {"time_correction": "frame_imu_time", "time_offset_s": offset_ns / 1e9} if offset_ns else {}
                    ),
                    **({"frame_delay_s": frame_delay_ns / 1e9} if frame_delay_ns else {}),
                )
            )
        )
        calibration_note = String(data=json.dumps(calibration_note))
        changes = dict(images=images_change, depth=depth_change)
        notes = dict(
            images=[(CALIBRATION_TOPIC, calibration_note), (ZED_REPLAY_TOPIC, metadata)],
            depth=[(CALIBRATION_TOPIC, calibration_note), (ZED_REPLAY_TOPIC, metadata)],
        )
        # One pass per bag (time shift, public frames and calibration, notes) into the staging folder, beside the
        # outputs: publishing is a rename once all four are complete.
        finished = []
        for suffix, path in zip(suffixes, replayed):
            final = path.with_name(path.name + ".final")
            finish_bag(path, final, offset, changes.get(suffix), notes.get(suffix, [(ZED_REPLAY_TOPIC, metadata)]))
            path.unlink()
            finished.append(final)
        check_mounted(counts)
        for final, destination in zip(finished, outputs):
            publish_no_replace(final, destination)
    return outputs


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission-data", type=Path, default=Path(os.environ.get("MISSION_DATA", "/tmp_disk")))
    parser.add_argument(
        "--svo", type=Path, nargs="+", help="Explicit recordings; otherwise discover *_jetson_zed2i.svo2"
    )
    parser.add_argument("--output-folder", type=Path)
    parser.add_argument(
        "--time-fix",
        type=Path,
        help="zed_time_fix.json of this recording: place replayed frames at their attached IMU time plus its offset "
        "(or correction table)",
    )
    parser.add_argument(
        "--frame-delay",
        type=float,
        default=0.0,
        help="seconds added to every replayed frame time: the SDK stamps a frame this long before its image content",
    )
    parser.add_argument(
        "--video-time",
        type=Path,
        default=os.environ.get("GRANDTOUR_ZED_VIDEO_TIME") or None,
        help="ZED_VIDEO_TIME.json: per SVO2 its IMU offset report and measured frame delay (instead of --time-fix and "
        "--frame-delay); default $GRANDTOUR_ZED_VIDEO_TIME",
    )
    args = parser.parse_args(argv)
    if args.video_time and (args.time_fix or args.frame_delay):
        parser.error("--video-time replaces --time-fix and --frame-delay")
    if not -0.1 <= args.frame_delay < 0.2:
        parser.error("--frame-delay must be between -0.1 and 0.2 s")
    offset_ns = time_fix_offset(args.time_fix) if args.time_fix else 0
    frame_delay_ns = int(round(args.frame_delay * 1e9))
    # get_file() returns (path, success), not a sequence of filenames. Discover
    # paths directly so both single-recording and multi-recording runs are clear.
    sources = args.svo if args.svo is not None else sorted(args.mission_data.glob("*_jetson_zed2i.svo2"))
    if not sources:
        parser.error("No ZED SVO2 recordings found")
    for source in sources:
        if args.video_time:
            offset_ns, frame_delay_ns = video_time(args.video_time, source)
        for output in replay_svo(source, args.output_folder or args.mission_data, offset_ns, frame_delay_ns):
            print("Exported:", output)


if __name__ == "__main__":
    main()
