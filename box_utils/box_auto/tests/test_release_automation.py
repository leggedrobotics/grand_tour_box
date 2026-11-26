"""Release geometry, input contracts and atomic publication on disposable bags."""

import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np
import rosbag
import rospy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu
from std_msgs.msg import Int32, String
from tf2_msgs.msg import TFMessage
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
from box_auto.scripts.camera import zed2i
from box_auto.utils import mission_registry
from box_auto.utils.dataset_settings import DatasetSettings
from box_auto.utils.google_sheet import parse_mission_rows
from box_auto.utils.pipeline_inputs import DLIO_IMU_INPUTS, resolve_dlio_imu
from box_auto.utils.release_camera import ZED_REPLAY_TOPIC, mounted_camera_info, mounted_image
from box_auto.utils.release_export import export_release, load_release_config, plan_release, sha256


def transform(parent, child):
    value = TransformStamped()
    value.header.frame_id, value.child_frame_id = parent, child
    value.header.stamp = rospy.Time(100)
    value.transform.rotation.w = 1
    return value


def camera_info(frame="zed2i_left_camera_optical_frame", stamp=100):
    value = CameraInfo()
    value.header.frame_id, value.header.stamp = frame, rospy.Time(stamp)
    value.width, value.height = 8, 6
    value.distortion_model = "plumb_bob"
    value.K = [5.0, 0, 3.1, 0, 5.5, 2.2, 0, 0, 1]
    value.R = np.eye(3).reshape(-1).tolist()
    value.P = [5.0, 0, 3.1, -0.6, 0, 5.5, 2.2, 0.1, 0, 0, 1, 0]
    value.D = [-0.1, 0.01, 0.002, -0.003, 0.0]
    return value


def image(info, numeric=False):
    pixels = np.arange(48, dtype=np.uint16).reshape(6, 8)
    if not numeric:
        pixels = np.repeat(pixels[:, :, None].astype(np.uint8), 3, axis=2)
    msg = CompressedImage(header=info.header, format="16UC1_compressed_png" if numeric else "bgr8; png compressed bgr8")
    msg.data = cv2.imencode(".png", pixels)[1].tobytes()
    return msg, pixels


class ReleaseAutomation(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="release-contract-")
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.config, self.mapping = load_release_config(
            ROOT / "box_utils/box_kleinkram/configs/chiyun_radar_test_hall_long_REAL.yaml"
        )
        self.settings = DatasetSettings(robot_type="anymal", radar=False)
        self.config["source_recording"] = "sample"

    def fixtures(self, counts=True, wrong_dimensions=False, provenance=True, convention="grandtour_mounted"):
        self.images = self.root / "sample_jetson_zed2i_images_anon.bag"
        metadata = String(json.dumps(dict(schema_version=1, pixel_convention=convention, rgb_geometry="unrectified",
                                          camera_info="sdk_raw_calibration")))
        topics = []
        with rosbag.Bag(str(self.images), "w") as bag:
            if provenance:
                bag.write(ZED_REPLAY_TOPIC, metadata, rospy.Time(100))
            for side in ("left", "right"):
                info = camera_info("zed2i_" + side)  # mounted replay: public frames
                msg, _ = image(info)
                if wrong_dimensions:
                    info.width += 1
                base = "/boxi/zed2i/" + side
                topic = base + "/image_raw/compressed"
                topics.append(topic)
                bag.write(base + "/camera_info", info, rospy.Time(100))
                bag.write(topic, msg, rospy.Time(100))
                if counts:
                    bag.write(topic + "/n_detections", Int32(0), rospy.Time(100))
        with rosbag.Bag(str(self.root / "sample_tf_model.bag"), "w") as bag:
            bag.write(
                "/tf_static",
                TFMessage(
                    [
                        transform("box_base", "zed2i_right"),
                        transform("zed2i_right", "zed2i_left"),
                    ]
                ),
                rospy.Time(100),
            )
            bag.write("/tf", TFMessage([transform("odom", "box_base")]), rospy.Time(100))
        review = dict(
            schema_version=1,
            bags={
                self.images.name: dict(
                    sha256=sha256(self.images),
                    reviewed=True,
                    reviewer="synthetic fixture",
                    reviewed_at="2026-01-01T00:00:00Z",
                    topics=topics,
                )
            },
        )
        self.review = self.root / "review.yaml"
        self.review.write_text(yaml.safe_dump(review))

    def plan(self, review=True):
        return plan_release(
            self.config,
            self.mapping,
            self.root,
            self.settings,
            ["zed2i_images.bag", "tf_model.bag"],
            self.review if review else None,
        )

    def test_projected_rays_and_distortion_agree_after_rotation(self):
        info = camera_info()
        result = mounted_camera_info(info)
        points = np.array([[0.2, 0.1, 2.0], [-0.5, 0.2, 1.5]], dtype=float)
        old, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), np.array(info.K).reshape(3, 3), np.array(info.D))
        new, _ = cv2.projectPoints(
            points * [-1, -1, 1], np.zeros(3), np.zeros(3), np.array(result.K).reshape(3, 3), np.array(result.D)
        )
        np.testing.assert_allclose(
            new.reshape(-1, 2), [info.width - 1, info.height - 1] - old.reshape(-1, 2), atol=1e-12
        )
        p = np.r_[points[0], 1]
        old_projection = np.array(info.P).reshape(3, 4) @ p
        new_projection = np.array(result.P).reshape(3, 4) @ (p * [-1, -1, 1, 1])
        np.testing.assert_allclose(
            new_projection[:2] / new_projection[2], [7, 5] - old_projection[:2] / old_projection[2], atol=1e-12
        )

    def test_depth_rotation_is_exact_and_preserves_units(self):
        info = camera_info()
        msg, original = image(info, numeric=True)
        result = mounted_image(msg, numeric=True)
        actual = cv2.imdecode(np.frombuffer(result.data, np.uint8), cv2.IMREAD_UNCHANGED)
        np.testing.assert_array_equal(actual, original[::-1, ::-1])
        self.assertEqual(result.header.frame_id, "zed2i_right")
        self.assertEqual(result.header.stamp, msg.header.stamp)
        self.assertEqual(result.format, msg.format)

    def test_legacy_compressed_depth_and_already_mounted_images_rejected(self):
        msg, _ = image(camera_info(), numeric=True)
        msg.format = "16UC1; compressedDepth png"
        with self.assertRaisesRegex(ValueError, "compressedDepth"):
            mounted_image(msg, numeric=True)
        msg.format = "16UC1_compressed_png"
        msg.header.frame_id = "zed2i_right"
        with self.assertRaisesRegex(ValueError, "native"):
            mounted_image(msg, numeric=True)

    def test_release_has_published_names_camera_info_and_tf(self):
        self.fixtures()
        plan = self.plan()
        self.assertEqual(plan["errors"], [])
        output = self.root / "release"
        result = export_release(self.config, plan, output)
        self.assertEqual(len(result["outputs"]), 2)
        with rosbag.Bag(str(output / (self.config["mission_id"] + "_zed2i_images.bag"))) as bag:
            records = list(bag.read_messages())
        for topic, msg, _ in records:
            side = "left" if "/left/" in topic else "right"
            self.assertEqual(msg.header.frame_id, "zed2i_" + side)
        with rosbag.Bag(str(output / (self.config["mission_id"] + "_tf_model.bag"))) as bag:
            frames = {t.child_frame_id for _, m, _ in bag.read_messages(topics=["/tf_static"]) for t in m.transforms}
        self.assertEqual(frames, {"zed2i_left", "zed2i_right"})  # public frames only; no native optical aliases
        with self.assertRaises(FileExistsError):
            export_release(self.config, plan, output)

    def test_mapping_keeps_current_names_and_drops_unavailable_products(self):
        # Heading is the IE TC attitude; 2025-26 recordings have no PPP solution and no locomotion data.
        for removed in ("cpt7_heading.bag", "cpt7_ie_rt.bag", "anymal_locomotion.bag"):
            self.assertNotIn(removed, self.mapping)
        self.assertTrue(all(rule["topic"].startswith(("/boxi/inertial_explorer/tc/", "/tf")) for rule in self.mapping["cpt7_ie_tc.bag"]))
        self.assertEqual(self.mapping["anymal_elevation.bag"][0]["topic"], "/near_field_mapping/elevation_map")
        self.assertEqual({rule["input"] for rule in self.mapping["zed2i_prop.bag"]},
                         {"*_jetson_zed_sensors_*fixed.bag", "*_jetson_zed_sensors_intrinsics.bag"})

    def test_marked_streams_are_left_out_and_documented(self):
        # silver1: the robot's npc never recorded (VLP-16, left/right depth, elevation map); lpc depth cameras exist
        self.config["outputs"] = ["anymal_velodyne_packets.bag", "anymal_velodyne.bag", "anymal_velodyne_undist.bag",
                                  "anymal_elevation.bag", "anymal_depth_cameras.bag"]
        why = "npc did not record"
        (self.root / "known_gaps.json").write_text(json.dumps(dict(
            schema_version=1, marked={"velodyne": why, "elevation_map": why, "depth_left": why, "depth_right": why})))
        with rosbag.Bag(str(self.root / "sample_lpc_depth_cameras.bag"), "w") as bag:
            for camera in ("front_lower", "front_upper", "rear_lower", "rear_upper"):
                bag.write(f"/depth_camera_{camera}/depth/camera_info", CameraInfo(), rospy.Time(100))
                bag.write(f"/depth_camera_{camera}/depth/image_rect_raw", Image(), rospy.Time(100))
        plan = plan_release(self.config, self.mapping, self.root, self.settings)
        self.assertEqual(plan["errors"], [])
        for output in ("anymal_velodyne_packets.bag", "anymal_velodyne.bag", "anymal_velodyne_undist.bag", "anymal_elevation.bag"):
            self.assertIn("not recorded", plan["skipped"][output])
        depth = {rule["output_topic"] for rule in plan["outputs"]["anymal_depth_cameras.bag"]}
        self.assertEqual(len(depth), 8)
        self.assertFalse(any("/left/" in topic or "/right/" in topic for topic in depth))
        self.assertEqual(plan["not_recorded"]["/anymal/depth_camera/left/depth/image_rect_raw"], why)
        # a marked stream whose bag exists but holds no messages of it: left out too
        with rosbag.Bag(str(self.root / "sample_npc_elevation_mapping.bag"), "w") as bag:
            bag.write("/other_topic", String("x"), rospy.Time(100))
        plan = plan_release(self.config, self.mapping, self.root, self.settings)
        self.assertEqual(plan["errors"], [])
        self.assertIn("/anymal/near_field_mapping/elevation_map", plan["not_recorded"])
        (self.root / "sample_npc_elevation_mapping.bag").unlink()
        # an unmarked missing stream is still an error
        (self.root / "known_gaps.json").write_text(json.dumps(dict(schema_version=1, marked={"velodyne": why})))
        plan = plan_release(self.config, self.mapping, self.root, self.settings)
        self.assertTrue(any("depth_cameras" in error for error in plan["errors"]))

    def test_a_mission_marked_without_ie_solution_releases_without_it(self):
        self.config["outputs"] = ["cpt7_ie_tc.bag"]
        why = "indoors (tunnel): no GNSS, so no Inertial Explorer solution"
        plan = plan_release(self.config, self.mapping, self.root, self.settings)
        self.assertTrue(any("cpt7_ie_tc" in error for error in plan["errors"]))  # unmarked: an error
        (self.root / "known_gaps.json").write_text(json.dumps(dict(schema_version=1, marked={"ie_tc": why})))
        plan = plan_release(self.config, self.mapping, self.root, self.settings)
        self.assertEqual(plan["errors"], [])
        self.assertIn("not recorded", plan["skipped"]["cpt7_ie_tc.bag"])
        self.assertEqual(plan["not_recorded"]["/boxi/inertial_explorer/tc/odometry"], why)
        self.assertEqual(plan["not_recorded"]["/tf"], why)  # the solution's own /tf, through its marked input file

    def test_empty_input_bag_is_reported_not_raised(self):
        self.config["outputs"] = ["adis.bag"]
        with rosbag.Bag(str(self.root / "sample_jetson_adis_intrinsics.bag"), "w"):
            pass
        plan = plan_release(self.config, self.mapping, self.root, self.settings)
        self.assertTrue(any("missing/wrong/empty" in error for error in plan["errors"]))

    def test_missing_review_wrong_hash_or_missing_counts_block_release(self):
        self.fixtures()
        self.assertTrue(self.plan(review=False)["errors"])
        review = yaml.safe_load(self.review.read_text())
        review["bags"][self.images.name]["sha256"] = "0" * 64
        self.review.write_text(yaml.safe_dump(review))
        self.assertTrue(self.plan()["errors"])
        del review["bags"][self.images.name]["sha256"]
        self.review.write_text(yaml.safe_dump(review))
        self.assertTrue(self.plan()["errors"])
        self.fixtures(counts=False)
        plan = self.plan()
        self.assertTrue(any("counts" in e for e in plan["errors"]))
        with self.assertRaises(ValueError):
            export_release(self.config, plan, self.root / "release")
        self.assertFalse((self.root / "release").exists())

    def test_native_or_missing_replay_provenance_is_refused(self):
        self.fixtures(provenance=False)
        self.assertTrue(any("mounted ZED replay" in e for e in self.plan()["errors"]))
        self.fixtures(convention="sdk_native")  # rotating at export would re-encode the JPEGs: replay again
        self.assertTrue(any("mounted ZED replay" in e for e in self.plan()["errors"]))

    def test_camera_dimension_failure_leaves_no_partial_release(self):
        self.fixtures(wrong_dimensions=True)
        with self.assertRaisesRegex(ValueError, "dimensions"):
            export_release(self.config, self.plan(), self.root / "release")
        self.assertFalse((self.root / "release").exists())
        self.assertFalse(list(self.root.glob(".release.*")))

    def test_conflicting_camera_tf_is_rejected(self):
        self.fixtures()
        with rosbag.Bag(str(self.root / "sample_tf_model.bag"), "a") as bag:
            bag.write("/tf_static", TFMessage([transform("cpt7_imu", "zed2i_right")]), rospy.Time(101))
        with self.assertRaisesRegex(ValueError, "Conflicting static TF"):
            export_release(self.config, self.plan(), self.root / "release")

    def test_minimal_and_model_are_validated_as_separate_trees(self):
        self.fixtures()
        with rosbag.Bag(str(self.root / "sample_tf_model.bag"), "r") as source, rosbag.Bag(
            str(self.root / "sample_tf_minimal.bag"), "w"
        ) as destination:
            for topic, msg, stamp in source.read_messages():
                destination.write(topic, msg, stamp)
            destination.write("/tf_static", TFMessage([transform("box_base", "unrelated")]), rospy.Time(100))
        with rosbag.Bag(str(self.root / "sample_tf_model.bag"), "a") as bag:
            bag.write(
                "/tf_static", TFMessage([transform("zed2i_left", "unrelated")]), rospy.Time(100)
            )
        plan = plan_release(
            self.config,
            self.mapping,
            self.root,
            self.settings,
            ["zed2i_images.bag", "tf_model.bag", "tf_minimal.bag"],
            self.review,
        )
        self.assertEqual(plan["errors"], [])
        result = export_release(self.config, plan, self.root / "release")
        self.assertEqual(len(result["outputs"]), 3)

    def test_zed_dlio_uses_recorded_auxiliary_imu_when_svo_has_only_vio(self):
        path = self.root / "mission_jetson_zed_sensors.bag"
        with rosbag.Bag(str(path), "w") as bag:
            bag.write("/gt_box/zed2i_recording_driver/imu", Imu(), rospy.Time(100))
        with rosbag.Bag(str(self.root / "mission_jetson_zed2i_prop.bag"), "w") as bag:
            bag.write("/vio_only", String("fixture"), rospy.Time(100))
        resolved, topic = resolve_dlio_imu("zed2i", self.root)
        self.assertEqual(Path(resolved), path)
        self.assertEqual(topic, "/gt_box/zed2i_recording_driver/imu")

    def test_zed_dlio_prefers_the_time_corrected_imu(self):
        for name in ("mission_jetson_zed_sensors.bag", "mission_jetson_zed_sensors_timefixed.bag",
                     "mission_jetson_zed_sensors_curvefixed.bag"):
            with rosbag.Bag(str(self.root / name), "w") as bag:
                bag.write("/gt_box/zed2i_recording_driver/imu", Imu(), rospy.Time(100))
        resolved, _ = resolve_dlio_imu("zed2i", self.root)
        self.assertEqual(Path(resolved).name, "mission_jetson_zed_sensors_curvefixed.bag")

    def test_radar_disabled_by_settings_excludes_output(self):
        plan = plan_release(self.config, self.mapping, self.root, self.settings, ["radar.bag"])
        self.assertEqual(plan["errors"], [])
        self.assertEqual(plan["outputs"], {})
        self.assertIn("radar.bag", plan["skipped"])

    def test_empty_time_selection_preserves_existing_inputs(self):
        self.fixtures()
        before = sha256(self.images)
        config = dict(self.config, start_time=200, stop_time=300)
        with self.assertRaisesRegex(ValueError, "No release messages"):
            export_release(config, self.plan(), self.root / "release")
        self.assertEqual(before, sha256(self.images))
        self.assertFalse((self.root / "release").exists())

    def test_cut_off_times_come_from_the_mission_registry(self):
        self.fixtures()
        registry = self.root / "missions.yaml"
        registry.write_text("campaign/sample:\n  kind: mission\n  cut: {start: 200, stop: 300}\n")
        (self.root / "known_gaps.json").write_text(json.dumps(dict(schema_version=1, mission="campaign/sample", marked={})))
        with patch.object(mission_registry, "REGISTRY", registry):
            plan = self.plan()
            self.assertEqual(plan["cut"], dict(registry_key="campaign/sample", start=200, stop=300))
            with self.assertRaisesRegex(ValueError, "No release messages"):  # the fixture's messages lie at t = 100
                export_release(self.config, plan, self.root / "release")
            self.config.update(start_time=50, stop_time=150)
            self.assertTrue(any("both in the release config and in the mission registry" in e for e in self.plan()["errors"]))

    def test_raw_gnss_rinex_files_ship_next_to_the_bags(self):
        from box_auto.utils import novatel_gnss as ng
        self.fixtures()
        self.assertIn("no receiver log", self.plan()["skipped"]["cpt7_gnss_raw.obs"])  # missing: left out, with the reason
        ng.write_rinex_obs(self.root / "sample_cpt7_gnss_raw.obs", [(2404, 488400.0, {"G07": {"1C": (2.1e7, 1e8, -5.0, 44.0, 0)}})],
                           {"G": ["1C"]})
        (self.root / "sample_cpt7_gnss_raw.nav").write_text("navigation\n")
        plan = self.plan()
        self.assertEqual(sorted(plan["files"]), ["cpt7_gnss_raw.nav", "cpt7_gnss_raw.obs"])
        result = export_release(self.config, plan, self.root / "release")
        name = self.config["mission_id"] + "_cpt7_gnss_raw.obs"
        self.assertEqual(result["files"][name]["epochs"], 1)
        self.assertEqual(result["files"][name]["sha256"], sha256(self.root / "release" / name))
        self.assertEqual((self.root / "release" / (self.config["mission_id"] + "_cpt7_gnss_raw.nav")).read_text(), "navigation\n")

    def test_dlio_internal_topics_and_preference_are_validated(self):
        for sensor, (patterns, topic) in DLIO_IMU_INPUTS.items():
            with self.subTest(sensor=sensor):
                directory = self.root / sensor
                directory.mkdir()
                for pattern in patterns:
                    path = directory / ("mission" + pattern[1:])
                    with rosbag.Bag(str(path), "w") as bag:
                        bag.write(topic, Imu(), rospy.Time(100))
                path, selected = resolve_dlio_imu(sensor, directory)
                self.assertTrue(Path(path).match(patterns[0]))
                self.assertEqual(selected, topic)
                with rosbag.Bag(path, "w") as bag:
                    bag.write("/wrong", Imu(), rospy.Time(100))
                with self.assertRaisesRegex(ValueError, "requires"):
                    resolve_dlio_imu(sensor, directory)

    def test_sheet_summary_is_not_a_mission_but_malformed_rows_fail(self):
        rows = [["mission_id", "duration", "GOOD_MISSION"], ["a", "4", "TRUE"], ["", "4", "1", "VALID MISSIONS"]]
        self.assertEqual(list(parse_mission_rows(rows)), ["a"])
        with self.assertRaisesRegex(ValueError, "Missing"):
            parse_mission_rows(rows[:-1] + [["", "4", "TRUE"]])

    def test_zed_discovery_processes_only_paths_and_missing_inputs_fail(self):
        with patch.object(zed2i, "replay_svo", return_value=[]) as run, contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                zed2i.main(["--mission-data", str(self.root)])
            source = self.root / "mission_jetson_zed2i.svo2"
            source.write_bytes(b"fixture")
            zed2i.main(["--mission-data", str(self.root)])
            run.assert_called_once_with(source, self.root, 0, 0)  # no IMU offset, no frame delay

    def test_zed_failed_replay_cleans_staging_and_preserves_source(self):
        source = self.root / "mission_jetson_zed2i.svo2"
        source.write_bytes(b"fixture")
        with patch.object(zed2i, "private_ros_session", return_value=contextlib.nullcontext({})), patch.object(
            zed2i.subprocess, "run", side_effect=RuntimeError("replay failed")
        ):
            with self.assertRaisesRegex(RuntimeError, "replay failed"):
                zed2i.replay_svo(source, self.root)
        self.assertEqual(source.read_bytes(), b"fixture")
        self.assertEqual(list(self.root.iterdir()), [source])

    def test_livox_main_supplies_camera_sync_arguments(self):
        # Execute the actual entry point but bind the launch function's full
        # signature. The original Livox positional call fails this contract.
        script = PACKAGE / "python/box_auto/scripts/lidar/pointcloud_undistortion.py"
        import ast
        import inspect

        tree = ast.parse(script.read_text())
        function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "launch_undistorter")
        signature = inspect.Signature(
            [inspect.Parameter(a.arg, inspect.Parameter.POSITIONAL_OR_KEYWORD) for a in function.args.args]
        )
        main = next(n for n in tree.body if isinstance(n, ast.If) and isinstance(n.test, ast.Compare))
        calls = []

        def launch(*args, **kwargs):
            calls.append(signature.bind(*args, **kwargs).arguments)

        namespace = dict(
            get_bag=lambda pattern, **kwargs: str(self.root / ("mission" + pattern.lstrip("*"))),
            launch_undistorter=launch,
        )
        with contextlib.redirect_stdout(io.StringIO()):
            exec(compile(ast.Module(body=main.body, type_ignores=[]), str(script), "exec"), namespace)
        self.assertEqual(len(calls), 2)
        self.assertEqual(calls[1]["pcd_topic_in"], "/gt_box/livox/lidar")
        self.assertEqual(calls[1]["input_image_topic"], calls[0]["input_image_topic"])
        self.assertTrue(calls[1]["run_camera_sync"])


if __name__ == "__main__":
    unittest.main()
