"""Radar TF contracts, using disposable bags without a running ROS master."""

import importlib.util
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import rosbag
import rospy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
from box_auto.utils.radar_calibration import (
    PROVENANCE_TOPIC,
    add_radar_calibration,
    load_radar_calibration,
    validate_recorded_radar_transforms,
)

spec = importlib.util.spec_from_file_location(
    "radar_tf_export", PACKAGE / "python/box_auto/scripts/special/prepare_tf_transforms_for_public.py"
)
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


def transform(parent, child, x=0.0):
    value = TransformStamped()
    value.header.frame_id = parent
    value.child_frame_id = child
    value.header.stamp = rospy.Time(1700000000)
    value.transform.translation.x = x
    value.transform.rotation.w = 1
    return value


def serialize(message):
    stream = io.BytesIO()
    message.serialize(stream)
    return stream.getvalue()


class RadarPostprocessing(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="radar-contract-")
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.source = self.root / "input.bag"
        self.output = self.root / "output.bag"
        self.profile = PACKAGE / "cfg/radar_calibration.yaml"
        self.anchor = transform("box_base", "cpt7_imu", 0.25)
        self.alias = transform("ti_mmwave_pcl", "ti_mmwave_0")

    def write_source(self, alias=None, anchor=True, extra=None):
        with rosbag.Bag(str(self.source), "w") as bag:
            bag.write(
                "/tf_static",
                TFMessage([self.anchor] if anchor else [transform("other", "unrelated")]),
                rospy.Time(1700000000),
            )
            if alias is None:
                alias = self.alias
            bag.write("/tf", TFMessage([alias, transform("odom", "body", 1.0)]), rospy.Time(1700000001))
            cloud = PointCloud2()
            cloud.header.stamp = rospy.Time(1700000002)
            cloud.header.frame_id = "ti_mmwave_0"
            cloud.height = cloud.width = 1
            cloud.point_step = cloud.row_step = 20
            cloud.fields = [
                PointField(name=name, offset=4 * i, datatype=7, count=1)
                for i, name in enumerate(("x", "y", "z", "intensity", "velocity"))
            ]
            cloud.data = bytes(range(20))
            bag.write("/ti_mmwave/radar_scan_pcl_0", cloud, cloud.header.stamp)
            if extra:
                bag.write("/tf_static", TFMessage([extra]), rospy.Time(1700000003))

    def records(self, path):
        with rosbag.Bag(str(path)) as bag:
            return list(bag.read_messages())

    def test_profile_matches_existing_launch_extrinsic(self):
        # Check the selected profile against the existing live installation,
        # including the launch's yaw/pitch/roll versus the profile's roll/pitch/yaw.
        root = ET.parse(PACKAGE.parents[1] / "box_model/box_model/launch/boxi_standalone.launch").getroot()
        xyz_ypr = list(map(float, root.find("arg[@name='radar_xyz_ypr']").get("default").split()))
        profile = load_radar_calibration(self.profile)
        self.assertEqual(profile["translation_xyz_m"], xyz_ypr[:3])
        self.assertEqual(profile["rotation_rpy_rad"], xyz_ypr[3:][::-1])

    def test_connection_preserves_points_and_unrelated_transforms(self):
        self.write_source()
        provenance = add_radar_calibration(self.source, self.output, self.profile)
        records = self.records(self.output)
        edges = {
            (t.header.frame_id, t.child_frame_id): t
            for topic, msg, _ in records
            if topic == "/tf_static"
            for t in msg.transforms
        }
        self.assertIn(("cpt7_imu", "radar"), edges)
        self.assertIn(("radar", "ti_mmwave_pcl"), edges)
        self.assertIn(("ti_mmwave_pcl", "ti_mmwave_0"), edges)
        self.assertEqual(serialize(edges[("box_base", "cpt7_imu")]), serialize(self.anchor))
        self.assertFalse(
            any(
                t.child_frame_id == "ti_mmwave_0" for topic, msg, _ in records if topic == "/tf" for t in msg.transforms
            )
        )
        original = next(r for r in self.records(self.source) if "radar_scan" in r.topic)
        actual = next(r for r in records if "radar_scan" in r.topic)
        self.assertEqual(
            (original.topic, original.timestamp, serialize(original.message)),
            (actual.topic, actual.timestamp, serialize(actual.message)),
        )
        metadata = [json.loads(m.data) for topic, m, _ in records if topic == PROVENANCE_TOPIC]
        self.assertEqual(metadata, [provenance])
        self.assertFalse(provenance["outside_validity"])

    def test_repeated_processing_does_not_accumulate_edges_or_metadata(self):
        self.write_source()
        add_radar_calibration(self.source, self.output, self.profile)
        second = self.root / "second.bag"
        add_radar_calibration(self.output, second, self.profile)
        a = [(r.topic, r.timestamp, serialize(r.message)) for r in self.records(self.output)]
        b = [(r.topic, r.timestamp, serialize(r.message)) for r in self.records(second)]
        self.assertEqual(a, b)

    def test_conflicting_parent_or_moving_alias_is_rejected(self):
        for alias in (transform("other", "ti_mmwave_0"), transform("ti_mmwave_pcl", "ti_mmwave_0", 0.1)):
            with self.subTest(alias=alias):
                self.write_source(alias=alias)
                with self.assertRaisesRegex(ValueError, "Conflicting"):
                    add_radar_calibration(self.source, self.output, self.profile)
                self.assertFalse(self.output.exists())

    def test_later_conflicting_static_sample_is_rejected_before_deduplication(self):
        self.write_source(extra=transform("ti_mmwave_pcl", "ti_mmwave_0", 0.1))
        with self.assertRaisesRegex(ValueError, "Conflicting"):
            validate_recorded_radar_transforms([self.source], self.profile)

    def test_disconnected_parent_and_cycle_are_rejected(self):
        self.write_source(anchor=False)
        with self.assertRaisesRegex(ValueError, "not connected"):
            add_radar_calibration(self.source, self.output, self.profile)
        self.write_source(extra=transform("ti_mmwave_0", "box_base"))
        with self.assertRaisesRegex(ValueError, "Cycle"):
            add_radar_calibration(self.source, self.output, self.profile)

    def test_existing_output_and_source_are_preserved(self):
        self.write_source()
        original = self.source.read_bytes()
        self.output.write_bytes(b"existing output")
        with self.assertRaises(FileExistsError):
            add_radar_calibration(self.source, self.output, self.profile)
        self.assertEqual(self.output.read_bytes(), b"existing output")
        self.assertEqual(self.source.read_bytes(), original)
        with self.assertRaises(ValueError):
            add_radar_calibration(self.source, self.source, self.profile)

    def test_parent_equal_to_reference_still_requires_a_recorded_frame(self):
        self.write_source(anchor=False)
        profile = yaml.safe_load(self.profile.read_text())
        profile["reference_frame"] = profile["parent_frame"]
        path = self.root / "unrecorded-parent.yaml"
        path.write_text(yaml.safe_dump(profile))
        with self.assertRaisesRegex(ValueError, "not connected"):
            add_radar_calibration(self.source, self.output, path)

    def test_expired_profile_requires_recorded_override(self):
        self.write_source()
        profile = yaml.safe_load(self.profile.read_text())
        profile["valid_until"] = "2020-01-01T00:00:00Z"
        path = self.root / "expired.yaml"
        path.write_text(yaml.safe_dump(profile))
        with self.assertRaisesRegex(ValueError, "explicit acceptance"):
            add_radar_calibration(self.source, self.output, path)
        self.assertFalse(self.output.exists())
        result = add_radar_calibration(self.source, self.output, path, accept_outside_validity=True)
        self.assertTrue(result["outside_validity"])
        self.assertTrue(result["outside_validity_accepted"])

    def test_invalid_profiles_are_rejected(self):
        original = yaml.safe_load(self.profile.read_text())
        for patch_values in (
            {"translation_xyz_m": [float("nan"), 0, 0]},
            {"rotation_rpy_rad": [0, 0]},
            {"child_frame": "cpt7_imu"},
            {"identity_aliases": [{"parent": "ti_mmwave_0", "child": "ti_mmwave_0"}]},
            {"identity_aliases": [{"parent": "other", "child": "ti_mmwave_0"}]},
            {"valid_until": "2020-01-01T00:00:00"},
        ):
            with self.subTest(values=patch_values):
                profile = dict(original, **patch_values)
                path = self.root / "invalid.yaml"
                path.write_text(yaml.safe_dump(profile))
                with self.assertRaises(ValueError):
                    load_radar_calibration(path)

    def test_radar_is_opt_in_and_flag_selects_profile(self):
        with patch.object(runner, "find_inputs", return_value=[self.source]), patch.object(
            runner, "export_transforms", return_value=[]
        ) as export:
            runner.main(["--mission-data", str(self.root)])
            self.assertIsNone(export.call_args.args[3])
            runner.main(["--mission-data", str(self.root), "--radar"])
            self.assertEqual(export.call_args.args[3], self.profile)

    def test_dataset_settings_enable_radar_and_cli_overrides_both_directions(self):
        (self.root / "postprocessing.yaml").write_text("robot_type: anymal\nradar: true\n")
        selected = self.root / "selected.yaml"
        selected.write_text("robot_type: anymal\nradar: false\n")
        with patch.object(runner, "find_inputs", return_value=[self.source]), patch.object(
            runner, "export_transforms", return_value=[]
        ) as export, contextlib.redirect_stdout(io.StringIO()):
            base = ["--mission-data", str(self.root)]
            for extra, enabled in (
                ([], True),
                (["--robot_type", "anymal"], True),
                (["--robot-type", "anymal", "--no-radar"], False),
                (["--dataset-config", str(selected)], False),
                (["--dataset-config", str(selected), "--radar"], True),
            ):
                with self.subTest(extra=extra):
                    runner.main(base + extra)
                    self.assertEqual(export.call_args.args[3], self.profile if enabled else None)
            runner.main(base + ["--accept-radar-calibration-outside-validity"])
            self.assertIs(export.call_args.args[4], True)

    def test_invalid_settings_fail_before_input_discovery_or_processing(self):
        config = self.root / "postprocessing.yaml"
        base = ["--mission-data", str(self.root)]
        with patch.object(runner, "find_inputs") as find, patch.object(
            runner, "export_transforms"
        ) as export, contextlib.redirect_stderr(io.StringIO()):
            for contents, extra in (
                ("robot_type: spot\nradar: true", []),
                ('robot_type: anymal\nradar: "false"', []),
                ("robot_type: anymal\nradar: false", ["--robot_type", "spot"]),
                ("robot_type: anymal\nradar: true", ["--radar", "--no-radar"]),
                ("robot_type: anymal\nradar: true", ["--dataset-config", str(self.root / "missing.yaml")]),
                ("robot_type: anymal\nradar: true", ["--no-radar", "--accept-radar-calibration-outside-validity"]),
            ):
                with self.subTest(contents=contents, extra=extra):
                    config.write_text(contents)
                    with self.assertRaises(SystemExit) as error:
                        runner.main(base + extra)
                    self.assertEqual(error.exception.code, 2)
            find.assert_not_called()
            export.assert_not_called()


if __name__ == "__main__":
    unittest.main()
