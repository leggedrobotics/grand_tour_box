"""Anonymization lidar filter: real size from the lidar points in a box, and what is dropped with a rejected detection."""
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "python/box_auto/scripts/camera"
sys.path.insert(0, str(SCRIPTS))

import anonymization_lidar_filter as lf  # noqa: E402

FOCAL = 1000.0


def points_in(box, distance, count=20, seed=0):
    """Pixels and ranges of count lidar points spread over the middle of a box, all at one distance."""
    rng = np.random.RandomState(seed)
    x0, y0, x1, y1 = box
    u = rng.uniform(x0 + 0.3 * (x1 - x0), x1 - 0.3 * (x1 - x0), count)
    v = rng.uniform(y0 + 0.3 * (y1 - y0), y1 - 0.3 * (y1 - y0), count)
    return np.column_stack([u, v]), np.full(count, float(distance))


class JudgeTests(unittest.TestCase):
    def test_width_from_distance(self):
        pixels, ranges = points_in((100, 100, 200, 160), 10.0)
        distance, width = lf.judge((100, 100, 200, 160), pixels, ranges, FOCAL)
        self.assertAlmostEqual(distance, 10.0)
        self.assertAlmostEqual(width, 1.0)  # 100 px at 10 m with f = 1000 px: a bench, not a face

    def test_a_face_in_front_of_a_wall_gets_the_face_distance(self):
        box = (300, 200, 340, 250)
        face, face_ranges = points_in(box, 3.0, count=6, seed=1)
        wall, wall_ranges = points_in(box, 12.0, count=14, seed=2)
        distance, width = lf.judge(box, np.vstack([face, wall]), np.concatenate([face_ranges, wall_ranges]), FOCAL)
        self.assertAlmostEqual(distance, 3.0)
        self.assertFalse(lf.too_big("face", width))

    def test_too_few_points_cannot_be_judged(self):
        pixels, ranges = points_in((0, 0, 50, 50), 5.0, count=2)
        self.assertIsNone(lf.judge((0, 0, 50, 50), pixels, ranges, FOCAL))
        far_away = np.array([[500.0, 500.0]] * 10)
        self.assertIsNone(lf.judge((0, 0, 50, 50), far_away, np.full(10, 5.0), FOCAL))

    def test_limits(self):
        self.assertTrue(lf.too_big("face", 0.6))
        self.assertFalse(lf.too_big("face", 0.3))
        self.assertTrue(lf.too_big("lp", 1.5))
        self.assertFalse(lf.too_big("lp", 0.52))


class FilterTests(unittest.TestCase):
    """filter_boxes with a pinhole camera, one cloud, an identity pose and TF."""

    TOPIC = "/gt_box/hdr_front/image_raw/compressed"

    def camera(self):
        K = np.array([[FOCAL, 0, 960], [0, FOCAL, 640], [0, 0, 1]])

        def project(points):
            z = points[:, 2]
            pixels = np.column_stack([FOCAL * points[:, 0] / z + 960, FOCAL * points[:, 1] / z + 640])
            return pixels, z > 0.2
        return SimpleNamespace(name="hdr_front", frame="hdr_front", topic=self.TOPIC, K=K, size=(1920, 1280), rotated=False,
                               project=project)

    def cloud(self):
        bench = [[x, 0.0, 10.0] for x in np.linspace(-0.4, 0.4, 30)]  # 10 m ahead, straight in front of the camera
        face = [[1.0 + x, 0.0, 2.0] for x in np.linspace(-0.04, 0.04, 10)]  # a face 2 m ahead, right of it
        return dict(xyz=np.array(bench + face), stamp=100.0, frame="lidar", times=None)

    def run_filter(self, data):
        trajectory = SimpleNamespace(matrices=lambda times: [np.eye(4) for _ in times])
        tree = SimpleNamespace(transform=lambda target, source: np.eye(4))
        reader = SimpleNamespace(nearest=lambda t: self.cloud(), close=lambda: None)
        with patch.object(lf.overlay, "load_cameras", return_value=[self.camera()]), \
                patch.object(lf.overlay, "load_lidars", return_value=([dict(name="Hesai")], {})), \
                patch.object(lf.overlay, "motion_source", return_value=("SE", trajectory, "base")), \
                patch.object(lf.ins, "find", return_value=Path("tf.bag")), \
                patch.object(lf.ins, "StaticTree", return_value=tree), \
                patch.object(lf, "Clouds", return_value=reader):
            return lf.filter_boxes(data, Path("/mission"))

    def test_a_bench_and_everything_carried_from_it_is_dropped_a_face_stays(self):
        bench = ["face", 920.0, 610.0, 1000.0, 670.0, 0.55, ["face0.0"]]  # 80 px at 10 m: 0.8 m wide
        face = ["face", 1475.0, 610.0, 1525.0, 670.0, 0.9, ["face0.1"]]  # 50 px at 2 m: 0.1 m wide
        carried_bench = ["face", 930.0, 612.0, 1012.0, 672.0, -1.0, ["face0.0"]]
        between = ["face", 1200.0, 600.0, 1260.0, 680.0, -1.0, ["face0.0", "face0.1"]]  # interpolated from both: stays
        data = dict(topics={self.TOPIC: [[100 * 10**9, [bench, face]], [int(100.1e9), [carried_bench, between]]]})
        kept, report = self.run_filter(data)
        self.assertEqual(kept[self.TOPIC][0][1], [face])
        self.assertEqual(kept[self.TOPIC][1][1], [between])
        self.assertEqual(report["topics"][self.TOPIC]["dropped_faces"], 1)
        self.assertEqual(report["dropped"][0]["width_m"], 0.8)

    def test_nothing_to_check_reads_nothing(self):
        data = dict(topics={self.TOPIC: [[100 * 10**9, [["face", 1.0, 2.0, 30.0, 40.0, -1.0, ["face0.0"]]]]]})  # carried only
        with patch.object(lf.overlay, "load_cameras", side_effect=AssertionError("read the cameras")):
            kept, report = lf.filter_boxes(data, Path("/mission"))
        self.assertEqual(kept, data["topics"])
        self.assertEqual(report["why"], "no detection")

    def test_without_a_pose_nothing_changes(self):
        data = dict(topics={self.TOPIC: [[100 * 10**9, [["face", 920.0, 610.0, 1000.0, 670.0, 0.55, ["face0.0"]]]]]})
        with patch.object(lf.overlay, "load_cameras", return_value=[self.camera()]), \
                patch.object(lf.overlay, "load_lidars", return_value=([dict(name="Hesai")], {})), \
                patch.object(lf.overlay, "motion_source", return_value=(None, None, None)):
            kept, report = lf.filter_boxes(data, Path("/mission"))
        self.assertEqual(kept, data["topics"])
        self.assertEqual(report["why"], "no robot pose")


if __name__ == "__main__":
    unittest.main()
