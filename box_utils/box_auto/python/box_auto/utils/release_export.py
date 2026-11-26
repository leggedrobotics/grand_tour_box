"""Local, atomic GrandTour release export from a reviewed, versioned mapping."""

import copy
import hashlib
import json
import math
from pathlib import Path
import shutil

import cv2
import numpy as np
import rosbag
import rospy
import yaml

from . import mission_registry
from .atomic_file import atomic_directory
from .raw_mission_profile import MARKED_INPUTS, marked_topics
from .release_camera import ZED_REPLAY_TOPIC

KNOWN_GAPS = "known_gaps.json"  # written into the working copy by the ledger from the mission profile's marks
# Processed topics that exist only when their marked RAW stream was recorded.
DERIVED_TOPICS = {"velodyne": ("/anymal/velodyne/points", "/anymal/velodyne/points_undistorted")}


def _has_messages(path, topic):
    with rosbag.Bag(str(path), "r") as bag:
        info = bag.get_type_and_topic_info().topics.get(topic)
    return bool(info and info.message_count)


def known_gaps(input_directory):
    """{RAW or derived topic: why} for streams the mission profile marks as not recorded; {} without marks."""
    path = Path(input_directory) / KNOWN_GAPS
    if not path.is_file():
        return {}
    gaps = json.loads(path.read_text())
    if gaps.get("schema_version") != 1 or not isinstance(gaps.get("marked"), dict):
        raise ValueError(f"Invalid {KNOWN_GAPS}")
    return {topic: why for key, why in gaps["marked"].items() for topic in marked_topics(key) + DERIVED_TOPICS.get(key, ())}


def marked_inputs(input_directory):
    """{input pattern: why} for whole processed inputs the mission profile marks as absent (e.g. no IE TC solution)."""
    path = Path(input_directory) / KNOWN_GAPS
    marked = json.loads(path.read_text()).get("marked", {}) if path.is_file() else {}
    return {pattern: why for key, why in marked.items() for pattern in MARKED_INPUTS.get(key, ())}

ZED_PUBLIC_FRAMES = ("zed2i_left", "zed2i_right")
RELEASE_MAPPING = Path(__file__).resolve().parents[4] / "box_kleinkram/configs/grandtour_release_mapping.yaml"


def release_input_bags(input_directory, radar, mapping_path=RELEASE_MAPPING):
    """The working copy's bags the release mapping reads, selected as plan_release selects inputs: radar rules only with
    radar, an input the mission profile marks as absent or whose stream is marked not recorded left out.

    Returns (bags, absent, missing): bags {path: [release outputs reading it]}, absent {input pattern: why it is left
    out}, missing [input patterns the release expects but the working copy lacks]."""
    mapping = yaml.safe_load(Path(mapping_path).read_text())
    if mapping.get("schema_version") != 1 or not isinstance(mapping.get("outputs"), dict):
        raise ValueError("Expected release mapping schema_version: 1")
    gaps, absent_inputs = known_gaps(input_directory), marked_inputs(input_directory)
    bags, absent, missing = {}, {}, []
    for output, rules in mapping["outputs"].items():
        for rule in rules:
            pattern = rule["input"]
            if rule.get("when") == "radar" and not radar:
                absent.setdefault(pattern, "radar disabled")
                continue
            paths = sorted(Path(input_directory).glob(pattern))
            if not paths:
                why = gaps.get(rule["topic"]) or absent_inputs.get(pattern)
                if why:
                    absent.setdefault(pattern, "not recorded: " + why)
                elif pattern not in missing:
                    missing.append(pattern)
                continue
            for path in paths:
                bags.setdefault(path, [])
                if output not in bags[path]:
                    bags[path].append(output)
    # An input another rule reads anyway is not left out.
    used = {pattern for pattern in absent if set(Path(input_directory).glob(pattern)) & set(bags)}
    return bags, {k: v for k, v in absent.items() if k not in used}, missing


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(8 * 1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_release_config(path):
    path = Path(path).resolve(strict=True)
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or config.get("schema_version") != 1:
        raise ValueError("Expected release config schema_version: 1")
    mission = config.get("mission_id")
    if not isinstance(mission, str) or not mission or Path(mission).name != mission or mission in (".", ".."):
        raise ValueError("Invalid release mission_id")
    mapping_path = (path.parent / config["mapping"]).resolve(strict=True)
    mapping = yaml.safe_load(mapping_path.read_text())
    if mapping.get("schema_version") != 1 or not isinstance(mapping.get("outputs"), dict):
        raise ValueError("Expected release mapping schema_version: 1")
    outputs = config.get("outputs")
    if not isinstance(outputs, list) or not outputs or len(set(outputs)) != len(outputs):
        raise ValueError("Select distinct release output bags")
    for name in outputs:
        if name not in mapping["outputs"] or Path(name).name != name or not name.endswith(".bag"):
            raise ValueError("Invalid release output: " + str(name))
    overrides = config.get("input_overrides", {})
    if not isinstance(overrides, dict) or set(overrides) - set(outputs):
        raise ValueError("Input overrides must name configured output bags")
    mapping["outputs"].update(overrides)
    for bound in ("start_time", "stop_time"):
        value = config.get(bound)
        if value is not None and (
            isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0
        ):
            raise ValueError("Invalid " + bound)
    if config.get("start_time") is not None and config.get("stop_time") is not None:
        if config["start_time"] >= config["stop_time"]:
            raise ValueError("Release time interval must be increasing")
    files = mapping.get("files", {})  # non-bag release files (RINEX), copied next to the bags
    if not isinstance(files, dict) or not all(
        isinstance(rule, dict) and Path(name).name == name and isinstance(rule.get("input"), str)
        and rule.get("kind") in ("rinex_obs", "copy") for name, rule in files.items()
    ):
        raise ValueError("Release mapping files must map plain names to {input, kind: rinex_obs | copy}")
    config["files"] = files
    config["config_sha256"] = sha256(path)
    config["mapping_sha256"] = sha256(mapping_path)
    return config, mapping["outputs"]


def _needs_review(rule):
    return rule["type"] in ("sensor_msgs/Image", "sensor_msgs/CompressedImage") and any(
        rule["output_topic"].startswith(prefix)
        for prefix in ("/boxi/alphasense/", "/boxi/hdr/", "/boxi/zed2i/left/", "/boxi/zed2i/right/")
    )


def plan_release(config, mapping, input_directory, settings, outputs=None, camera_review=None):
    selected = config["outputs"] if outputs is None else outputs
    if not selected or len(set(selected)) != len(selected) or set(selected) - set(config["outputs"]):
        raise ValueError("Output selection must be a nonempty subset of the mission configuration")
    plan = dict(
        mission_id=config["mission_id"],
        robot_type=settings.robot_type,
        radar=settings.radar,
        outputs={},
        skipped={},
        not_recorded={},
        errors=[],
    )
    gaps = known_gaps(input_directory)
    absent_inputs = marked_inputs(input_directory)
    # Cut-off times are set per mission in the registry (cfg/missions.yaml); a release config only for a recording
    # that has no entry.
    key, entry = mission_registry.entry_for(input_directory)
    start, stop = mission_registry.cut(entry)
    if (start, stop) != (None, None) and (config.get("start_time"), config.get("stop_time")) != (None, None):
        plan["errors"].append(f"Cut-off times are set both in the release config and in the mission registry entry {key}; "
                              "keep them only in the registry")
    plan["cut"] = dict(registry_key=key, start=start, stop=stop)
    review = {}
    if camera_review is not None:
        review = yaml.safe_load(Path(camera_review).read_text())
        if (
            not isinstance(review, dict)
            or review.get("schema_version") != 1
            or not isinstance(review.get("bags"), dict)
        ):
            raise ValueError("Invalid camera review manifest")
        review = review["bags"]
    checked_reviews = {}
    for output in selected:
        if output in config.get("blocked_outputs", {}):
            plan["errors"].append(output + ": " + config["blocked_outputs"][output])
        active = [rule for rule in mapping[output] if rule.get("when") != "radar" or settings.radar]
        if not active:
            plan["skipped"][output] = "radar disabled"
            continue
        rules = []
        for original in active:
            rule = dict(original)
            paths = sorted(Path(input_directory).glob(rule["input"]))
            if not paths and (rule["topic"] in gaps or rule["input"] in absent_inputs):  # marked: left out and documented
                plan["not_recorded"][rule["output_topic"]] = gaps.get(rule["topic"]) or absent_inputs[rule["input"]]
                continue
            if not paths or (len(paths) != 1 and not rule.get("split", False)):
                plan["errors"].append(
                    f"{output}: expected {'split inputs' if rule.get('split') else 'one input'} for {rule['input']}; found {len(paths)}"
                )
                continue
            if rule["topic"] in gaps and not any(_has_messages(source, rule["topic"]) for source in paths):
                plan["not_recorded"][rule["output_topic"]] = gaps[rule["topic"]]  # bag recorded, this stream not
                continue
            # Sort split recordings by their actual start, not lexically (_10 before _2).
            starts = {}
            for source in paths:
                prefixes = (config.get("source_recording"), config["mission_id"])
                if config.get("source_recording") and not any(
                    source.name.startswith(prefix + "_") for prefix in prefixes
                ):
                    plan["errors"].append(
                        f"{source.name}: does not belong to configured mission {config['source_recording']}"
                    )
                with rosbag.Bag(str(source), "r") as bag:
                    info = bag.get_type_and_topic_info().topics.get(rule["topic"])
                    starts[source] = bag.get_start_time() if bag.get_message_count() else 0.0  # empty: reported below
                    if info is None or info.msg_type != rule["type"] or info.message_count == 0:
                        plan["errors"].append(f"{source.name}: missing/wrong/empty {rule['topic']} ({rule['type']})")
                    if rule.get("camera_transform") == "zed_mounted":
                        metadata = [json.loads(m.data) for _, m, _ in bag.read_messages(topics=[ZED_REPLAY_TOPIC])]
                        if (
                            len(metadata) != 1
                            or metadata[0].get("schema_version") != 1
                            or metadata[0].get("pixel_convention") != "grandtour_mounted"
                            or metadata[0].get("rgb_geometry") != "unrectified"
                            or metadata[0].get("camera_info") != "sdk_raw_calibration"
                        ):
                            plan["errors"].append(
                                f"{source.name}: not a mounted ZED replay (exact flip, SDK CameraInfo, public frames); "
                                "replay it again with camera/zed2i.py"
                            )
                    if _needs_review(rule):
                        detection = bag.get_type_and_topic_info().topics.get(rule["topic"] + "/n_detections")
                        if (
                            info is None
                            or detection is None
                            or detection.msg_type != "std_msgs/Int32"
                            or detection.message_count != info.message_count
                        ):
                            plan["errors"].append(f"{source.name}: incomplete anonymization counts for {rule['topic']}")
                if _needs_review(rule):
                    entry = review.get(source.name, {})
                    if source not in checked_reviews:
                        checked_reviews[source] = sha256(source) if entry.get("sha256") else None
                    if (
                        entry.get("reviewed") is not True
                        or not entry.get("reviewer")
                        or not entry.get("reviewed_at")
                        or not entry.get("sha256")
                        or entry.get("sha256") != checked_reviews[source]
                        or rule["topic"] not in entry.get("topics", [])
                    ):
                        plan["errors"].append(f"{source.name}: missing/stale camera output review for {rule['topic']}")
            rule["paths"] = [str(path) for path in sorted(paths, key=lambda p: starts[p])]
            rules.append(rule)
        if rules:
            plan["outputs"][output] = rules
        elif all(rule["output_topic"] in plan["not_recorded"] for rule in active):
            plan["skipped"][output] = "not recorded (marked in the mission profile)"
        else:
            plan["outputs"][output] = rules
    plan["files"] = {}
    for name, rule in config.get("files", {}).items():
        found = sorted(Path(input_directory).glob(rule["input"]))
        if len(found) > 1:
            plan["errors"].append(f"{name}: several inputs {[p.name for p in found]}")
        elif not found:
            plan["skipped"][name] = f"no {rule['input']} in the working copy (no receiver log, or no satellites)"
        else:
            plan["files"][name] = dict(path=str(found[0]), kind=rule["kind"])
    plan["camera_review_sha256"] = sha256(camera_review) if camera_review is not None else None
    return plan


def _static_geometry(plan):
    """Validate each TF preset independently: minimal/model have different trees."""
    sources = {
        path
        for rules in plan["outputs"].values()
        for rule in rules
        if rule["topic"] == "/tf_static"
        for path in rule["paths"]
    }
    cameras = any(rule.get("camera_transform") == "zed_mounted" for rules in plan["outputs"].values() for rule in rules)
    radar = plan["radar"] and "radar.bag" in plan["outputs"]
    if (cameras or radar) and not sources:
        raise ValueError("Camera/radar release requires a selected TF output")
    for source in sources:
        edges = {}
        with rosbag.Bag(source, "r") as bag:
            for _, message, _ in bag.read_messages(topics=["/tf_static"]):
                for transform in message.transforms:
                    child = transform.child_frame_id
                    geometry = (transform.header.frame_id, transform.transform)
                    if child in edges and edges[child] != geometry:
                        raise ValueError("Conflicting static TF for " + child + " in " + source)
                    edges[child] = geometry
        required = list(ZED_PUBLIC_FRAMES) if cameras else []
        if radar:
            required.append("ti_mmwave_0")
        for native in required:
            frame, seen = native, set()
            while frame != "box_base":
                if frame in seen or frame not in edges:
                    raise ValueError("Sensor frame is not connected to box_base: " + native + " in " + source)
                seen.add(frame)
                frame = edges[frame][0]
    return cameras


def validate_camera_pairs(path):
    """Require matching camera calibration for every exported ZED image stamp."""
    with rosbag.Bag(str(path), "r") as bag:
        infos = {}
        for topic, message, _ in bag.read_messages():
            if topic.startswith("/boxi/zed2i/") and message._type == "sensor_msgs/CameraInfo":
                key = (topic, message.header.stamp.to_nsec())
                if key in infos:
                    raise ValueError("Duplicate ZED CameraInfo: " + topic)
                infos[key] = message
        for topic, message, _ in bag.read_messages():
            if not topic.startswith("/boxi/zed2i/") or message._type != "sensor_msgs/CompressedImage":
                continue
            info_topic = topic.split("/image_")[0] + "/camera_info"
            if "/confidence/" in topic:
                info_topic = "/boxi/zed2i/depth/camera_info"
            info = infos.get((info_topic, message.header.stamp.to_nsec()))
            if info is None or info.header.frame_id != message.header.frame_id:
                raise ValueError("ZED image has no matching CameraInfo/frame: " + topic)
            pixels = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
            if pixels is None or pixels.shape[:2] != (info.height, info.width):
                raise ValueError("ZED image dimensions disagree with CameraInfo: " + topic)


def _converted_records(rule, start, stop):
    previous = None
    for path in rule["paths"]:
        with rosbag.Bag(path, "r") as bag:
            for _, message, record_time, connection in bag.read_messages(
                topics=[rule["topic"]], return_connection_header=True
            ):
                message = copy.deepcopy(message)
                stamp = message.header.stamp if hasattr(message, "header") else record_time
                if message._type == "tf2_msgs/TFMessage":
                    if rule["topic"] == "/tf_static":
                        if stop is not None and record_time > stop:
                            continue
                        stamp = max(record_time, start) if start is not None else record_time
                        for transform in message.transforms:
                            transform.header.stamp = stamp
                    else:
                        message.transforms = [
                            t
                            for t in message.transforms
                            if (start is None or t.header.stamp >= start) and (stop is None or t.header.stamp <= stop)
                        ]
                        if not message.transforms:
                            continue
                        stamp = min(t.header.stamp for t in message.transforms)
                elif (start is not None and stamp < start) or (stop is not None and stamp > stop):
                    continue
                if rule.get("split") and hasattr(message, "header"):
                    if previous is not None and stamp <= previous:
                        raise ValueError("Overlapping or non-increasing split stream: " + rule["topic"])
                    previous = stamp
                if rule.get("camera_transform") == "zed_mounted":
                    # Rotated at replay (exact flip before the single encode): the pixels are copied unchanged.
                    if message.header.frame_id != rule["frame"]:
                        raise ValueError("ZED side/frame disagrees with release mapping")
                elif rule.get("frame"):
                    if not hasattr(message, "header"):
                        raise ValueError("Frame override requires a Header")
                    message.header.frame_id = rule["frame"]
                if rule["output_topic"] == "/boxi/zed2i_vio/odom":
                    message.child_frame_id = "zed2i_base"
                connection = dict(connection or {}, topic=rule["output_topic"])
                if rule["output_topic"] == "/tf_static":
                    connection["latching"] = "1"
                yield message, stamp, connection


def export_release(config, plan, destination):
    if plan["errors"]:
        raise ValueError("Release inputs are incomplete:\n" + "\n".join(plan["errors"]))
    if not plan["outputs"]:
        raise ValueError("No enabled release outputs")
    cameras = _static_geometry(plan)
    cut = plan.get("cut") or {}
    bounds = [config.get(name) if config.get(name) is not None else cut.get(bound)
              for name, bound in (("start_time", "start"), ("stop_time", "stop"))]
    start, stop = [rospy.Time.from_sec(bound) if bound is not None else None for bound in bounds]
    report = dict(
        mission_id=plan["mission_id"],
        robot_type=plan["robot_type"],
        radar=plan["radar"],
        config_sha256=config["config_sha256"],
        mapping_sha256=config["mapping_sha256"],
        camera_review_sha256=plan["camera_review_sha256"],
        zed_camera_convention="grandtour_mounted" if cameras else None,
        not_recorded=plan.get("not_recorded", {}),
        cut=dict(start=bounds[0], stop=bounds[1], registry_key=cut.get("registry_key")),
        outputs={},
    )
    # The whole export is published only after every requested topic succeeds.
    # A missing/corrupt input never leaves a plausible partial release directory.
    with atomic_directory(destination) as staged:
        for output, rules in plan["outputs"].items():
            name = plan["mission_id"] + "_" + output
            counts = {}
            with rosbag.Bag(str(staged / name), "w", compression="lz4") as bag:
                for rule in rules:
                    count = 0
                    for message, stamp, connection in _converted_records(rule, start, stop):
                        bag.write(rule["output_topic"], message, stamp, connection_header=connection)
                        count += 1
                    if not count:
                        raise ValueError(f"No release messages in selected interval: {output} {rule['topic']}")
                    counts[rule["output_topic"]] = counts.get(rule["output_topic"], 0) + count
            if output in ("zed2i_images.bag", "zed2i_depth.bag"):
                validate_camera_pairs(staged / name)
            report["outputs"][name] = dict(topics=counts, sha256=sha256(staged / name))
        report["files"] = {}
        for output, rule in plan.get("files", {}).items():
            name = plan["mission_id"] + "_" + output
            if rule["kind"] == "rinex_obs":  # the observations of the release interval only, like the bags
                from .novatel_gnss import cut_rinex_obs
                epochs = cut_rinex_obs(rule["path"], staged / name, bounds[0], bounds[1])
                if not epochs:
                    raise ValueError(f"No release epochs in selected interval: {output}")
                report["files"][name] = dict(epochs=epochs, sha256=sha256(staged / name))
            else:
                shutil.copyfile(rule["path"], staged / name)
                report["files"][name] = dict(sha256=sha256(staged / name))
        (staged / "release_manifest.json").write_text(json.dumps(report, indent=2) + "\n")
    return report
