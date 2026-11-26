"""Status/exit integration checks using temporary synthetic bags only."""

import contextlib
import io
import os
import subprocess
import sys
import unittest
from unittest.mock import patch

import cv2
import numpy as np
import rosbag
import rospy
from sensor_msgs.msg import CompressedImage, TimeReference

from test_dataset_reliability import TemporaryCase, SCRIPTS, hdr, load_script, merge, string_bag
from box_auto.utils.stage_status import StageError, run_stage

mcap = load_script("general/mcap_to_rosbag.py")


def capture(stage, operation, color="0", no_color=""):
    output, error = io.StringIO(), io.StringIO()
    with patch.dict(os.environ, {"FORCE_COLOR": color, "NO_COLOR": no_color}), contextlib.redirect_stdout(
        output
    ), contextlib.redirect_stderr(error):
        code = run_stage(stage, operation)
    return code, error.getvalue()


class StatusTests(unittest.TestCase):
    def test_partial_failure_preserves_exit_codes_without_green_success(self):
        for error, expected in [
            (StageError("bad timing", 2), 2),
            (SystemExit(2), 2),
            (SystemExit("bad argument"), 1),
            (RuntimeError("disk full"), 1),
            (KeyboardInterrupt(), 130),
        ]:
            with self.subTest(error=type(error).__name__):
                def operation(report, error=error):
                    report.output("first-complete.bag")
                    raise error

                code, log = capture("fixture", operation, color="1")
                self.assertEqual(code, expected)
                self.assertNotIn("[SUCCESS]", log)
                self.assertIn("\033[31m[FAILED]", log.splitlines()[-1])
                self.assertIn("outputs=1", log.splitlines()[-1])
                self.assertIn(f"exit={expected}", log.splitlines()[-1])

    def test_warnings_and_skips_are_not_green_success(self):
        for category in ["warning", "skipped"]:
            with self.subTest(category=category):
                def operation(report, category=category):
                    report.output("complete.bag")
                    getattr(report, category)("review required")

                code, log = capture("fixture", operation, color="1")
                self.assertEqual(code, 0)
                self.assertIn("\033[33m[WARNING]", log.splitlines()[-1])
                self.assertNotIn("[SUCCESS]", log)
        code, log = capture("fixture", lambda report: report.skipped("already exists"))
        self.assertEqual(code, 0)
        self.assertTrue(log.splitlines()[-1].startswith("[SKIPPED]"))
        self.assertIn("No new outputs", log)

    def test_success_colors_and_plain_logs(self):
        for color, no_color, expected in [("1", "", True), ("0", "", False), ("1", "1", False)]:
            with self.subTest(color=color, no_color=no_color):
                code, log = capture("fixture", lambda report: report.output("result.bag"), color, no_color)
                self.assertEqual(code, 0)
                self.assertEqual("\033[32m[SUCCESS]" in log, expected)
                self.assertIn("[SUCCESS] fixture", log)
                self.assertIn("Output: result.bag", log)

    def test_help_does_not_claim_processing_success(self):
        def help_command(report):
            raise SystemExit(0)

        code, log = capture("fixture", help_command)
        self.assertEqual(code, 0)
        self.assertIn("[SKIPPED]", log)
        self.assertNotIn("[SUCCESS]", log)


class ScriptStatusTests(TemporaryCase):
    def test_mcap_empty_and_missing_metadata_fail(self):
        with patch.object(mcap, "MISSION_DATA", str(self.directory)):
            code, log = capture("hdr_convert", mcap.main)
            self.assertEqual(code, 1)
            self.assertIn("No HDR MCAP directories", log)
            directory = self.directory / "mission_jetson_hdr_front"
            directory.mkdir()
            (directory / "recording.mcap").touch()
            code, log = capture("hdr_convert", mcap.main)
            self.assertEqual(code, 1)
            self.assertIn("Missing MCAP metadata", log)
            self.assertNotIn("[SUCCESS]", log)

    def test_mcap_existing_output_is_explicitly_unvalidated_and_untouched(self):
        directory = self.directory / "mission_jetson_hdr_front"
        directory.mkdir()
        (directory / "recording.mcap").touch()
        (directory / "metadata.yaml").write_text("fixture")
        output = self.directory / "mission_jetson_hdr_front.bag"
        output.write_bytes(b"existing unvalidated output")
        with patch.object(mcap, "MISSION_DATA", str(self.directory)), patch.object(mcap, "shell_run") as convert:
            code, log = capture("hdr_convert", mcap.main)
        self.assertEqual(code, 0)
        convert.assert_not_called()
        self.assertIn("without revalidation", log)
        self.assertTrue(log.splitlines()[-1].startswith("[SKIPPED]"))
        self.assertEqual(output.read_bytes(), b"existing unvalidated output")

    def test_merge_success_then_noop_and_failure(self):
        for index in range(2):
            string_bag(self.directory / f"mission_nuc_livox_{index}.bag")
        with patch.object(merge, "MISSION_DATA", str(self.directory)), patch.object(sys, "argv", ["merge_mission"]):
            code, log = capture("merge_mission", merge.main)
            self.assertEqual(code, 0)
            self.assertTrue(log.splitlines()[-1].startswith("[SUCCESS]"))
            self.assertIn("6 messages from 2 source bags", log)
            code, log = capture("merge_mission", merge.main)
            self.assertEqual(code, 0)
            self.assertTrue(log.splitlines()[-1].startswith("[SKIPPED]"))
            (self.directory / "mission_broken_0.bag").write_bytes(b"bad")
            (self.directory / "mission_broken_1.bag").write_bytes(b"bad")
            code, log = capture("merge_mission", merge.main)
            self.assertEqual(code, 1)
            self.assertTrue(log.splitlines()[-1].startswith("[FAILED]"))
            self.assertNotIn("[SUCCESS]", log)

    def camera_bag(self, camera, timing="valid"):
        path = self.directory / f"mission_jetson_{camera}.bag"
        _, jpeg = cv2.imencode(".jpg", np.zeros((8, 12, 3), dtype=np.uint8))
        with rosbag.Bag(str(path), "w") as bag:
            for index in range(3):
                kernel_ns = 100_000_000_000 + index * 33_333_333
                capture_ns = kernel_ns + 1_000_000
                if timing == "frozen":
                    capture_ns -= 36_000_000_000
                if timing == "bad_delta" and index == 1:
                    capture_ns += 10_000_000
                for name, stamp in [("kernel_timestamp", kernel_ns), ("v4l2_timestamp", capture_ns)]:
                    msg = TimeReference()
                    msg.header.seq = index
                    msg.time_ref = rospy.Time(stamp // 1_000_000_000, stamp % 1_000_000_000)
                    bag.write(f"/gt_box/{camera}/{name}", msg, rospy.Time(100 + index))
                image = CompressedImage()
                image.header.seq = index
                image.header.stamp = rospy.Time(capture_ns // 1_000_000_000, capture_ns % 1_000_000_000)
                image.format = "jpeg"
                image.data = jpeg.tobytes()
                bag.write(f"/gt_box/{camera}/image_raw/compressed", image, rospy.Time(100 + index))
        return path

    def run_hdr(self, arguments=()):
        def get_bag(pattern, return_upon_no_files=False):
            matches = list(self.directory.glob(pattern))
            if not matches and return_upon_no_files:
                return None
            self.assertEqual(len(matches), 1)
            return str(matches[0])

        with patch.object(hdr, "get_bag", side_effect=get_bag), patch.object(hdr, "upload_bag"), patch.object(
            sys, "argv", ["hdr_process", *arguments]
        ):
            return capture("hdr_process", hdr.main)

    def test_hdr_success_and_optional_collage_failure(self):
        for camera in ["hdr_front", "hdr_left", "hdr_right"]:
            self.camera_bag(camera)
        code, log = self.run_hdr()
        self.assertEqual(code, 0)
        self.assertTrue(log.splitlines()[-1].startswith("[SUCCESS]"))
        self.assertIn("outputs=4", log)
        self.assertEqual(len(list(self.directory.glob("*_encoding.bag"))), 3)
        self.assertEqual(len(list(self.directory.glob("*.png"))), 1)
        with patch.object(hdr, "createRandomCollageFromEncodingBags", side_effect=OSError("preview disk full")):
            code, log = self.run_hdr()
        self.assertEqual(code, 0)
        self.assertIn("preview disk full", log)
        self.assertIn("warnings=1", log.splitlines()[-1])
        self.assertTrue(log.splitlines()[-1].startswith("[WARNING]"))
        self.assertNotIn("[SUCCESS]", log)

    def test_hdr_partial_failure_retains_previous_output_and_code_two(self):
        self.camera_bag("hdr_front")
        self.camera_bag("hdr_left", timing="bad_delta")
        previous = self.directory / "mission_jetson_hdr_left_encoding.bag"
        previous.write_bytes(b"previous complete output")
        code, log = self.run_hdr()
        self.assertEqual(code, 2)
        self.assertTrue(log.splitlines()[-1].startswith("[FAILED]"))
        self.assertIn("outputs=1", log.splitlines()[-1])
        self.assertNotIn("[SUCCESS]", log)
        self.assertEqual(previous.read_bytes(), b"previous complete output")

    def test_hdr_no_valid_starting_pair_has_no_encoding_fallback_claim(self):
        self.camera_bag("hdr_front", timing="frozen")
        code, log = self.run_hdr()
        self.assertEqual(code, 1)
        self.assertIn("No valid starting kernel/V4L2 timestamp pair", log)
        self.assertNotIn("continuing with encoding-only", log)
        self.assertFalse(list(self.directory.glob("*_encoding.bag")))

    def test_hdr_skip_update_is_a_warning(self):
        for camera in ["hdr_front", "hdr_left", "hdr_right"]:
            self.camera_bag(camera)
        code, log = self.run_hdr(["--skip_update"])
        self.assertEqual(code, 0)
        self.assertIn("Timestamp validation bypassed", log)
        self.assertTrue(log.splitlines()[-1].startswith("[WARNING]"))
        self.assertNotIn("[SUCCESS]", log)

    def test_actual_mcap_cli_propagates_failure(self):
        environment = dict(os.environ, MISSION_DATA=str(self.directory), FORCE_COLOR="1", NO_COLOR="")
        environment["PYTHONPATH"] = str(SCRIPTS.parents[1]) + os.pathsep + environment.get("PYTHONPATH", "")
        result = subprocess.run(
            [sys.executable, str(SCRIPTS / "general/mcap_to_rosbag.py")],
            env=environment, capture_output=True, text=True, check=False,
        )
        self.assertEqual(result.returncode, 1)
        self.assertIn("\033[31m[FAILED] hdr_convert", result.stderr)
        self.assertNotIn("[SUCCESS]", result.stderr)

    def test_legacy_hdr_cli_keeps_timing_error_exit_code(self):
        self.camera_bag("hdr_front", timing="bad_delta")
        environment = dict(
            os.environ, MISSION_DATA=str(self.directory), FORCE_COLOR="1", NO_COLOR="", KLEINKRAM_ACTIVE="False"
        )
        environment["PYTHONPATH"] = str(SCRIPTS.parents[1]) + os.pathsep + environment.get("PYTHONPATH", "")
        result = subprocess.run(
            [sys.executable, str(SCRIPTS / "camera/hdr_timestamp_adjuster.py")],
            env=environment, capture_output=True, text=True, check=False,
        )
        self.assertEqual(result.returncode, 2)
        self.assertIn("\033[31m[FAILED] hdr_timestamp_adjuster", result.stderr)
        self.assertNotIn("[SUCCESS]", result.stderr)


if __name__ == "__main__":
    unittest.main()
