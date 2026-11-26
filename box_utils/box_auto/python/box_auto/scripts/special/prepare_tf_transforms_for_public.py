#!/usr/bin/env python3
"""Export the existing public TF presets, with an optional radar calibration.

Every preset then gets the deployment's fixed extrinsic corrections (cfg/extrinsic_corrections.yaml, entries valid at
the mission start; utils/tf_corrections.py) and exactly one parent per frame (preferredParents in the preset for real
conflicts). What was applied is recorded on /boxi/postprocessing/tf_corrections in each bag."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import os
import json
from pathlib import Path
import re
import shutil
import signal
import subprocess
import tempfile
import threading
import xmlrpc.client

import rosbag
import yaml

from box_auto.utils.atomic_file import atomic_output
from box_auto.utils.dataset_settings import SUPPORTED_ROBOT_TYPES, load_dataset_settings, resolve_dataset_config
from box_auto.utils.radar_calibration import add_radar_calibration, validate_recorded_radar_transforms
from box_auto.utils.ros_session import _exit_on_sigterm, private_ros_session
from box_auto.utils import tf_corrections


PACKAGE = Path(__file__).resolve().parents[4]
INPUT_PATTERNS = ("*_lpc_tf.bag", "*_tf_static_start_end.bag", "*_cpt7_ie_tc.bag", "*_hesai_dlio.bag")


def find_inputs(directory):
    inputs = []
    for pattern in INPUT_PATTERNS:
        matches = sorted(directory.glob(pattern))
        if len(matches) > 1:
            raise ValueError("Ambiguous TF input: " + pattern)
        inputs.extend(matches)
    if not inputs:
        raise ValueError("No processed TF input bags found; select recorded bags explicitly with --tf-bags")
    # the calibration's static TF and DLIO always exist after their stages; IE TC unless the registry marks it absent.
    # Without one the public TF would silently lack its transforms (the robot TF stays optional: missions without a robot).
    gaps = directory / "known_gaps.json"
    marked = json.loads(gaps.read_text()).get("marked", {}) if gaps.is_file() else {}
    required = ["*_tf_static_start_end.bag", "*_hesai_dlio.bag"] + ([] if "ie_tc" in marked else ["*_cpt7_ie_tc.bag"])
    missing = [pattern for pattern in required if not any(directory.glob(pattern))]
    if missing:
        raise ValueError("Missing TF input: " + ", ".join(missing) + ("" if "ie_tc" in marked else
                         " (an IE TC that was never made is marked ie_tc in cfg/missions.yaml)"))
    return inputs


def export_transforms(
    inputs, output_folder, configs, radar_calibration=None, accept_outside_validity=False, processor=None,
    corrections=None,
):
    inputs = [Path(path).resolve(strict=True) for path in inputs]
    if not inputs:
        raise ValueError("At least one TF input bag is required")
    if len(set(inputs)) != len(inputs):
        raise ValueError("Duplicate TF input bags")
    if not configs or len({Path(path).stem for path in configs}) != len(configs):
        raise ValueError("Select distinct TF presets")
    if radar_calibration is not None:
        validate_recorded_radar_transforms(inputs, radar_calibration)
    output_folder = Path(output_folder)
    output_folder.mkdir(parents=True, exist_ok=True)
    date = re.match(r"^\d{4}-\d{2}-\d{2}-\d{2}-\d{2}-\d{2}", inputs[0].name)
    prefix = date.group() if date else inputs[0].stem
    destinations = [output_folder / (prefix + "_" + Path(config).stem + ".bag") for config in configs]
    selected = []
    if corrections is not None and date:
        selected = tf_corrections.select(tf_corrections.load_corrections(corrections), tf_corrections.mission_time(prefix))
    for destination in destinations:
        if os.path.lexists(destination):
            raise FileExistsError(destination)

    # The C++ TF processor writes directly and may return zero after an internal
    # failure. Keep its outputs private until both its exit and bag contents pass.
    # The presets are independent (each its own private ROS master, staging folder and output): built side by side.
    def build(index, config, destination):
        stage = Path(temporary) / str(index)
        stage.mkdir()
        with private_ros_session() as environment:
            master = xmlrpc.client.ServerProxy(environment["ROS_MASTER_URI"])
            parameters = yaml.safe_load(Path(config).read_text())
            parameters.update(
                {
                    "use_sim_time": True,
                    "tf_containing_bag_paths": [str(path) for path in inputs],
                    "box_tf_processor/output_folder": str(stage),
                    "box_tf_processor/bag_post_fix": Path(config).stem,
                }
            )
            for key, value in parameters.items():
                if master.setParam("/box_auto_tf_export", "/" + key, value)[0] != 1:
                    raise RuntimeError("Could not configure TF processor: " + key)
            command = [str(processor)] if processor else ["rosrun", "box_auto", "tf_processor_node"]
            subprocess.run(command, env=environment, check=True)
        result = stage / destination.name
        with rosbag.Bag(str(result), "r") as bag:
            if not any(message.transforms for _, message, _ in bag.read_messages(topics=["/tf_static"])):
                raise ValueError("TF export contains no static transforms: " + str(result))
        if radar_calibration is not None:
            augmented = stage / "radar.bag"
            add_radar_calibration(result, augmented, radar_calibration, accept_outside_validity)
            result = augmented
        preferred = {item["child"]: item["parent"] for item in parameters.get("preferredParents", [])}
        corrected = stage / "corrected.bag"
        provenance = tf_corrections.apply(result, corrected, selected, preferred)
        for item in provenance["corrections"]:
            print(f"Correction {item['name']}: {item['parent']} -> {item['children']} rpy {item['rotation_rpy_deg']} deg")
        for child, decision in provenance["single_parent"].items():
            print(f"Single parent for {child}: {decision}")
        return corrected

    with tempfile.TemporaryDirectory(prefix=".tf_export_", dir=output_folder) as temporary:
        if threading.current_thread() is threading.main_thread() and signal.getsignal(signal.SIGTERM) == signal.SIG_DFL:
            signal.signal(signal.SIGTERM, _exit_on_sigterm)  # a stopped stage leaves through the masters' cleanup
        with ThreadPoolExecutor(max_workers=len(configs)) as pool:
            futures = [pool.submit(build, index, config, destination)
                       for index, (config, destination) in enumerate(zip(configs, destinations))]
            staged = [future.result() for future in futures]
        # Complete every selected preset before publishing any output. Each bag
        # uses the existing no-replace atomic publisher, including on exFAT SSDs.
        for source, destination in zip(staged, destinations):
            with atomic_output(destination, overwrite=False) as pending:
                shutil.copyfile(source, pending)
    return destinations


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config_name", nargs="+", default=["tf_minimal", "tf_model"], help="Public TF presets from box_auto/cfg"
    )
    parser.add_argument("--mission-data", type=Path, default=Path(os.environ.get("MISSION_DATA", "/tmp_disk")))
    parser.add_argument(
        "--dataset-config",
        type=Path,
        help="High-level settings (default: mission postprocessing.yaml, then repository postprocessing.yaml)",
    )
    parser.add_argument(
        "--robot-type",
        "--robot_type",
        choices=SUPPORTED_ROBOT_TYPES,
        help="Override robot_type in the dataset settings",
    )
    parser.add_argument(
        "--output-folder", type=Path, help="Output directory (default: mission directory); existing bags are preserved"
    )
    parser.add_argument("--tf-bags", nargs="+", type=Path, help="Explicit TF inputs, including recorded/split bags")
    radar_flags = parser.add_mutually_exclusive_group()
    radar_flags.add_argument(
        "--radar", dest="radar", action="store_true", help="Override dataset settings: enable radar TF"
    )
    radar_flags.add_argument(
        "--no-radar", dest="radar", action="store_false", help="Override dataset settings: disable radar TF"
    )
    parser.set_defaults(radar=None)  # Omission must preserve the file's true/false value.
    parser.add_argument("--radar-calibration", type=Path, default=PACKAGE / "cfg/radar_calibration.yaml")
    parser.add_argument(
        "--accept-radar-calibration-outside-validity",
        action="store_true",
        help="Accept a dated radar profile outside its interval; the output records this override",
    )
    parser.add_argument("--processor", type=Path, help="Explicit compiled tf_processor_node; otherwise use rosrun")
    parser.add_argument("--extrinsic-corrections", type=Path, default=PACKAGE / "cfg/extrinsic_corrections.yaml",
                        help="Fixed per-deployment corrections; entries valid at the mission start are applied")
    parser.add_argument("--no-extrinsic-corrections", action="store_true", help="Export the recorded extrinsics as they are")
    args = parser.parse_args(argv)
    settings_path = resolve_dataset_config(args.mission_data, args.dataset_config)
    try:
        settings = load_dataset_settings(settings_path)
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.error(str(settings_path) + ": " + str(error))
    radar = settings.radar if args.radar is None else args.radar
    robot_type = args.robot_type or settings.robot_type
    # Both shipped TF presets describe ANYmal. Reject unsupported robots in the
    # loader/CLI instead of silently applying ANYmal frame rules to another robot.
    if args.accept_radar_calibration_outside_validity and not radar:
        parser.error("--accept-radar-calibration-outside-validity requires radar to be enabled")
    if any(Path(name).name != name or name in (".", "..") for name in args.config_name):
        parser.error("--config_name expects preset names, not paths")
    configs = [PACKAGE / "cfg" / (name + ".yaml") for name in args.config_name]
    print("Dataset settings:", settings_path, "robot_type=" + robot_type, "radar=" + str(radar).lower())
    outputs = export_transforms(
        args.tf_bags if args.tf_bags is not None else find_inputs(args.mission_data),
        args.output_folder or args.mission_data,
        configs,
        args.radar_calibration if radar else None,
        args.accept_radar_calibration_outside_validity,
        args.processor,
        None if args.no_extrinsic_corrections else args.extrinsic_corrections,
    )
    for output in outputs:
        print("Exported:", output)


if __name__ == "__main__":
    main()
