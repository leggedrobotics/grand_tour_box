"""The HDR anonymization as two ledger stages (anonymize_fast.py --step detect / finish): the same anonymizer calls as one
run, the detection reading no mission data, its boxes complete or absent; the early blur (in the detect stage) taken by
the finish stage only when the lidar check kept every box, with the outputs of a blur after the check. The anonymizer
and the lidar check are stand-ins here (no GPU, no bags)."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[1] / "python/box_auto/scripts/camera"
sys.path.insert(0, str(SCRIPTS))

import anonymize_fast as af  # noqa: E402


class Reader:
    report = {}

    def join(self):
        pass


class StepTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.mission = Path(temp.name)
        self.calls, self.reads = [], []
        self.fail_blur, self.drop = False, False
        (self.mission / "x_jetson_hdr_front_encoding.bag").write_text("camera images")

    def anonymizer(self, python, folder, camera, source, *extra, topics=None, nice=0):
        early = af.EARLY in " ".join(extra)
        self.calls.append(("early blur" if early else "anonymizer", camera, nice,
                           [part.replace(str(self.mission), "<m>") for part in extra if af.EARLY not in part]))
        if "--boxes-out" in extra:
            path = Path(extra[extra.index("--boxes-out") + 1])
            if self.fail:
                path.write_text("{half")
                raise subprocess.CalledProcessError(1, "anonymizer")
            path.write_text(json.dumps(dict(settings={}, topics={"/image": [[1.0, [["face", 1, 2, 3, 4, 0.9, [7]]]]]})))
        if "--output" in extra:  # the blur: outputs named by the paths given, contents from the boxes it read only
            if early and self.fail_blur:
                raise subprocess.CalledProcessError(1, "anonymizer")
            boxes = Path(extra[extra.index("--boxes-in") + 1])
            output = Path(extra[extra.index("--output") + 1])
            output.write_text("blurred with " + boxes.read_text())
            output.with_name(output.stem + "_review.json").write_text(json.dumps(dict(input=Path(source).name, output=output.name)))
            Path(extra[extra.index("--boxes-final") + 1]).write_text("final from " + boxes.name + boxes.read_text())
            if "--preview-dir" in extra:
                previews = Path(extra[extra.index("--preview-dir") + 1])
                (previews / "flagged").mkdir(parents=True, exist_ok=True)
                (previews / "flagged/00000001.jpg").write_text("preview of " + boxes.read_text())

    def filtered(self, path, out, mission, cache):
        """The stand-in lidar check: keeps every box, or drops them all (self.drop); written as the real one writes."""
        self.calls.append(("lidar check", path.name, out.name))
        data = json.loads(path.read_text())
        topics = {topic: [[stamp, []] for stamp, _ in images] for topic, images in data["topics"].items()} if self.drop else data["topics"]
        out.write_text(af.kept_text(data, topics, 1 if self.drop else 0))
        return dict(data, topics=topics)

    def outputs(self):
        """Every file the stages made in the working copy (not the hidden early-blur folder), with its contents."""
        return {str(path.relative_to(self.mission)): path.read_text() for path in sorted(self.mission.rglob("*"))
                if path.is_file() and not any(part.startswith(af.EARLY) for part in path.parts) and path.name != "x_jetson_hdr_front_encoding.bag"}

    def run_step(self, step=None, fail=False):
        self.fail = fail
        argv = ["python", "anonymizer", "hdr_front", str(self.mission / "x_jetson_hdr_front_encoding.bag"),
                str(self.mission / "x_jetson_hdr_front_anon.bag"), "--preview-dir", str(self.mission / "anonymization_previews/hdr_front")
                ] + (["--step", step] if step else [])
        with patch.object(af, "anonymizer", side_effect=self.anonymizer), patch.object(af, "filtered", side_effect=self.filtered), \
                patch.object(af, "read_ahead", side_effect=lambda *args: self.reads.append(args) or Reader()):
            return af.main(argv)

    def one_run(self):
        """The outputs and anonymizer calls of the anonymization in one run (no steps, no early blur)."""
        import shutil
        for path in self.mission.iterdir():
            if path.name != "x_jetson_hdr_front_encoding.bag":
                shutil.rmtree(path) if path.is_dir() else path.unlink()
        self.calls, self.reads = [], []
        self.assertEqual(self.run_step(), 0)
        return self.outputs(), self.calls

    def test_detect_then_finish_takes_the_early_blur_when_the_lidar_check_keeps_every_box(self):
        self.assertEqual(self.run_step("detect"), 0)
        self.assertEqual(self.reads, [])  # the lidars, TF and poses may not exist yet: the detection reads none of them
        self.assertTrue((self.mission / "anonymization_boxes/hdr_front_boxes.json").is_file())
        self.assertEqual([(call[0], call[2]) for call in self.calls], [("anonymizer", 0), ("early blur", af.EARLY_NICE)])
        self.assertTrue((af.early_folder(self.mission / "anonymization_boxes", "hdr_front") / "complete.json").is_file())
        self.calls = []
        self.assertEqual(self.run_step("finish"), 0)
        self.assertEqual([call[0] for call in self.calls], ["lidar check"])  # no blur: taken
        self.assertEqual(list((self.mission / "anonymization_boxes").glob(af.EARLY + "*")), [])  # nothing left behind
        self.assertFalse(af.early_folder(self.mission / "anonymization_boxes", "hdr_front").exists())
        split = self.outputs()
        whole, calls = self.one_run()
        self.assertEqual(split, whole)  # the same files with the same contents as a blur after the check
        self.assertEqual([call[0] for call in calls], ["anonymizer", "lidar check", "anonymizer"])

    def test_boxes_dropped_by_the_lidar_check_blur_again(self):
        self.drop = True
        self.run_step("detect")
        self.calls = []
        self.run_step("finish")
        self.assertEqual([call[0] for call in self.calls], ["lidar check", "anonymizer"])
        self.assertFalse(af.early_folder(self.mission / "anonymization_boxes", "hdr_front").exists())
        split = self.outputs()
        self.assertEqual(split, self.one_run()[0])
        self.assertIn('"topics": {"/image": [[1.0, []]]}', split["x_jetson_hdr_front_anon.bag"])

    def test_a_failed_early_blur_leaves_the_blur_to_the_finish_stage(self):
        self.fail_blur = True
        self.assertEqual(self.run_step("detect"), 0)  # the detection itself is done
        self.assertFalse(af.early_folder(self.mission / "anonymization_boxes", "hdr_front").exists())
        self.calls = []
        self.run_step("finish")
        self.assertEqual([call[0] for call in self.calls], ["lidar check", "anonymizer"])

    def test_a_camera_bag_changed_after_the_early_blur_blurs_again(self):
        self.run_step("detect")
        (self.mission / "x_jetson_hdr_front_encoding.bag").write_text("camera images, rewritten")
        self.calls = []
        self.run_step("finish")
        self.assertEqual([call[0] for call in self.calls], ["lidar check", "anonymizer"])

    def test_finish_without_its_detection_stops(self):
        with self.assertRaisesRegex(SystemExit, "detect step has not run"):
            self.run_step("finish")

    def test_a_failed_detection_leaves_no_boxes(self):
        with self.assertRaises(subprocess.CalledProcessError):
            self.run_step("detect", fail=True)
        self.assertEqual(sorted(p.name for p in (self.mission / "anonymization_boxes").iterdir()), [])  # nor an early blur

    def test_moved_cameras_have_no_steps(self):
        with self.assertRaises(SystemExit), patch("sys.stderr"):
            af.main(["python", "anonymizer", "alphasense", "in.bag", str(self.mission / "out.bag"), "--step", "detect"])


if __name__ == "__main__":
    unittest.main()
