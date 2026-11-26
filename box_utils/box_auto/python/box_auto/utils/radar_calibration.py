"""Add an explicitly selected radar calibration to a completed TF export."""

from collections import defaultdict
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path

import rosbag
import rospy
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf.transformations import quaternion_from_euler
from tf2_msgs.msg import TFMessage
import yaml

from .atomic_file import atomic_output


PROVENANCE_TOPIC = "/boxi/postprocessing/radar_calibration"


def _frame(value):
    if not isinstance(value, str) or not value or value.startswith("/") or any(c.isspace() for c in value):
        raise ValueError("Calibration frame IDs must be nonempty, relative names without whitespace")
    return value


def _vector(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError("Calibration xyz and rpy must each contain three finite numbers")
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value):
        raise ValueError("Calibration xyz and rpy must each contain three finite numbers")
    return [float(v) for v in value]


def _utc(value):
    if value is None:
        return None
    # YAML may decode unquoted timestamps to datetime objects.
    stamp = value if isinstance(value, datetime) else datetime.fromisoformat(str(value).replace("Z", "+00:00"))
    if stamp.tzinfo is None:
        raise ValueError("Calibration validity dates must include a UTC offset")
    return stamp.astimezone(timezone.utc)


def load_radar_calibration(path):
    raw = Path(path).read_bytes()
    profile = yaml.safe_load(raw)
    if not isinstance(profile, dict):
        raise ValueError("Radar calibration must be a mapping")
    for key in ("calibration_id", "source"):
        if not isinstance(profile.get(key), str) or not profile[key].strip():
            raise ValueError("Radar calibration requires " + key)
    for key in ("reference_frame", "parent_frame", "child_frame"):
        profile[key] = _frame(profile[key])
    for key in ("translation_xyz_m", "rotation_rpy_rad"):
        profile[key] = _vector(profile[key])
    aliases = profile.get("identity_aliases", [])
    if not isinstance(aliases, list):
        raise ValueError("identity_aliases must be a list")
    parents = {profile["child_frame"]: profile["parent_frame"]}
    for alias in aliases:
        parent, child = _frame(alias["parent"]), _frame(alias["child"])
        if child in parents:
            raise ValueError("Duplicate radar calibration child: " + child)
        parents[child] = parent
    for child in parents:
        seen = set()
        frame = child
        while frame in parents:
            if frame in seen:
                raise ValueError("Cycle in radar calibration")
            seen.add(frame)
            frame = parents[frame]
        if frame != profile["parent_frame"]:
            raise ValueError("Radar aliases must connect to the calibrated parent")
    if profile["parent_frame"] in parents or profile["reference_frame"] in parents:
        raise ValueError("Radar calibration cannot redefine its parent or reference frame")
    start, end = _utc(profile.get("valid_from")), _utc(profile.get("valid_until"))
    if start is not None and end is not None and end <= start:
        raise ValueError("Radar calibration validity interval is empty or reversed")
    profile["valid_from"] = start.isoformat() if start else None
    profile["valid_until"] = end.isoformat() if end else None
    profile["identity_aliases"] = aliases
    offset = profile.get("time_offset_s", 0.0)  # added to every radar header stamp (radar_time.py)
    if isinstance(offset, bool) or not isinstance(offset, (int, float)) or not math.isfinite(offset) or abs(offset) > 0.5:
        raise ValueError("time_offset_s must be a number of seconds within +-0.5")
    profile["time_offset_s"] = float(offset)
    profile["profile_sha256"] = hashlib.sha256(raw).hexdigest()
    return profile


def _transforms(profile, stamp):
    result = []
    pairs = [(profile["parent_frame"], profile["child_frame"])]
    pairs.extend((alias["parent"], alias["child"]) for alias in profile["identity_aliases"])
    for index, (parent, child) in enumerate(pairs):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.rotation.w = 1.0
        if index == 0:
            translation = transform.transform.translation
            translation.x, translation.y, translation.z = profile["translation_xyz_m"]
            rotation = transform.transform.rotation
            rotation.x, rotation.y, rotation.z, rotation.w = quaternion_from_euler(*profile["rotation_rpy_rad"])
        result.append(transform)
    return result


def _same_geometry(actual, expected):
    a, b = actual.transform, expected.transform
    if any(abs(getattr(a.translation, key) - getattr(b.translation, key)) > 1e-9 for key in ("x", "y", "z")):
        return False
    qa = [getattr(a.rotation, key) for key in ("x", "y", "z", "w")]
    qb = [getattr(b.rotation, key) for key in ("x", "y", "z", "w")]
    # q and -q encode the same rotation. Reject NaN, including in translation.
    values = qa + [a.translation.x, a.translation.y, a.translation.z]
    return all(math.isfinite(v) for v in values) and any(
        all(abs(x - sign * y) <= 1e-9 for x, y in zip(qa, qb)) for sign in (1, -1)
    )


def _check_existing_transform(transform, expected):
    child = transform.child_frame_id
    if child in expected:
        target = expected[child]
        if transform.header.frame_id != target.header.frame_id or not _same_geometry(transform, target):
            raise ValueError("Conflicting existing radar transform: " + transform.header.frame_id + " -> " + child)


def validate_recorded_radar_transforms(paths, profile_path):
    """Check source samples before the TF processor filters/deduplicates them."""
    profile = load_radar_calibration(profile_path)
    expected = {t.child_frame_id: t for t in _transforms(profile, rospy.Time(0))}
    for path in paths:
        with rosbag.Bag(str(path), "r") as bag:
            for _, message, _ in bag.read_messages(topics=["/tf", "/tf_static"]):
                for transform in message.transforms:
                    _check_existing_transform(transform, expected)


def add_radar_calibration(source, destination, profile_path, accept_outside_validity=False):
    """Preserve non-radar records and cloud coordinates; publish a new bag atomically.

    The profile explicitly defines the calibrated frame and coincident aliases.
    Existing matching edges, including identity aliases recorded on /tf, are
    replaced by one latched /tf_static message. Inspect *every* existing sample
    before doing this: moving or conflicting edges must never become static.
    """
    source, destination = Path(source), Path(destination)
    if source.resolve() == destination.resolve():
        raise ValueError("Radar output must differ from its input")
    profile = load_radar_calibration(profile_path)
    with rosbag.Bag(str(source), "r") as bag:
        if not bag.get_message_count():
            raise ValueError("Cannot add radar calibration to an empty bag")
        start, end = bag.get_start_time(), bag.get_end_time()
        stamp = rospy.Time.from_sec(start)
        transforms = _transforms(profile, stamp)
        expected = {transform.child_frame_id: transform for transform in transforms}
        parents = defaultdict(set)
        neighbors = defaultdict(set)
        for _, message, _ in bag.read_messages(topics=["/tf", "/tf_static"]):
            if getattr(message, "_type", "") != "tf2_msgs/TFMessage":
                raise ValueError("TF topics must contain tf2_msgs/TFMessage")
            for transform in message.transforms:
                parent, child = transform.header.frame_id, transform.child_frame_id
                parents[child].add(parent)
                neighbors[parent].add(child)
                neighbors[child].add(parent)
                _check_existing_transform(transform, expected)

        # The parent must already belong to the Boxi tree. An added extrinsic
        # alone cannot repair an absent body/IMU calibration.
        if profile["reference_frame"] not in neighbors or profile["parent_frame"] not in neighbors:
            raise ValueError("Radar parent is not connected to " + profile["reference_frame"])
        reached, pending = set(), [profile["reference_frame"]]
        while pending:
            frame = pending.pop()
            if frame not in reached:
                reached.add(frame)
                pending.extend(neighbors[frame] - reached)
        if profile["parent_frame"] not in reached:
            raise ValueError("Radar parent is not connected to " + profile["reference_frame"])
        for child, transform in expected.items():
            parents[child] = {transform.header.frame_id}
        for child in expected:
            frame, seen = child, set()
            while frame in parents:
                if frame in seen or len(parents[frame]) != 1:
                    raise ValueError("Cycle or multiple parents in the radar TF chain")
                seen.add(frame)
                frame = next(iter(parents[frame]))

        lower, upper = _utc(profile["valid_from"]), _utc(profile["valid_until"])
        outside = (lower is not None and start < lower.timestamp()) or (upper is not None and end > upper.timestamp())
        if outside and not accept_outside_validity:
            raise ValueError("Radar calibration is outside its validity range; explicit acceptance is required")
        provenance = dict(
            schema_version=1,
            radar_enabled=True,
            selection="explicit_postprocessing_setting",
            calibration=profile,
            input_time_range_unix_s=[start, end],
            outside_validity=outside,
            outside_validity_accepted=bool(outside and accept_outside_validity),
        )
        with atomic_output(destination, overwrite=False) as temporary:
            with rosbag.Bag(str(temporary), "w", compression="lz4") as output:
                for topic, message in (
                    ("/tf_static", TFMessage(transforms=transforms)),
                    (PROVENANCE_TOPIC, String(data=json.dumps(provenance, sort_keys=True))),
                ):
                    latch = {
                        "callerid": "/box_auto/radar_calibration",
                        "latching": "1",
                        "type": message._type,
                        "md5sum": message._md5sum,
                        "message_definition": message._full_text,
                    }
                    output.write(topic, message, stamp, connection_header=latch)
                for topic, message, time, connection in bag.read_messages(return_connection_header=True):
                    if topic == PROVENANCE_TOPIC:
                        continue  # Rerunning records one selection, not accumulated copies.
                    if topic in ("/tf", "/tf_static"):
                        message.transforms = [t for t in message.transforms if t.child_frame_id not in expected]
                        if not message.transforms:
                            continue
                    output.write(topic, message, time, connection_header=connection)
    return provenance
