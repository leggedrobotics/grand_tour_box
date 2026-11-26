"""Anonymization transfer: HDR boxes moved to another camera's moment and into it; images without HDR get own detection."""
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "python/box_auto/scripts/camera"
sys.path.insert(0, str(SCRIPTS))

import anonymization_transfer as tr  # noqa: E402

FOCAL = 1000.0
HDR, ALPHA = "/gt_box/hdr_front/image_raw/compressed", "/gt_box/alphasense_driver_node/cam1/color_corrected/image/compressed"


def camera(name, topic, frame, size=(1920, 1280), rotated=False):
    info = SimpleNamespace(K=[FOCAL, 0, size[0] / 2, 0, FOCAL, size[1] / 2, 0, 0, 1], D=[0.0] * 5, distortion_model="plumb_bob",
                           width=size[0], height=size[1])
    c = tr.overlay.Camera(name, info, frame, rotated)
    c.topic, c.path = topic, Path("/mission") / f"{name}.bag"
    return c


def beside(dx):
    """target_from_source: the target camera dx m to the source's right (same orientation)."""
    T = np.eye(4)
    T[0, 3] = -dx
    return T


def covers(outer, inner):
    return outer[0] <= inner[0] and outer[1] <= inner[1] and outer[2] >= inner[2] and outer[3] >= inner[3]


class MoveTests(unittest.TestCase):
    def test_a_face_lands_where_the_target_camera_sees_it(self):
        source, target = camera("hdr_front", "/hdr", "hdr"), camera("alpha", "/alpha", "alpha")
        # a 0.16 m face 4 m ahead and 0.5 m left: 40 px wide in the source
        face = np.array([[-0.58, -0.08, 4.0], [-0.42, 0.08, 4.0]])
        px = lambda p, shift=0.0: [FOCAL * (p[0] - shift) / p[2] + 960, FOCAL * p[1] / p[2] + 640]
        box = ["face", *px(face[0]), *px(face[1])]
        moved = tr.moved_box(box, source, target, beside(0.1))
        truth = [*px(face[0], 0.1), *px(face[1], 0.1)]  # the target is 0.1 m to the right: the face is further left
        self.assertTrue(covers(moved, truth), (moved, truth))
        self.assertLess(moved[2] - moved[0], 2.5 * (truth[2] - truth[0]))  # the distance range does not blow it up

    def test_a_native_zed_gets_rotated_pixels(self):
        source, target = camera("hdr_front", "/hdr", "hdr"), camera("zed", "/zed", "zed", rotated=True)
        moved = tr.moved_box(["face", 940, 620, 980, 660], source, target, np.eye(4))
        self.assertTrue(covers(moved, [1919 - 980, 1279 - 660, 1919 - 940, 1279 - 620]), moved)

    def test_overlap(self):
        source = camera("hdr_front", "/hdr", "hdr")
        self.assertTrue(tr.overlaps(source, camera("alpha", "/alpha", "alpha"), beside(0.05)))
        behind = np.diag([-1.0, 1.0, -1.0, 1.0])  # the target looks backwards
        self.assertFalse(tr.overlaps(source, camera("back", "/back", "back"), behind))


class TimeTests(unittest.TestCase):
    def test_boxes_move_to_the_moment_between_two_images(self):
        source = tr.Source("final.json", "/hdr", [
            [10_000_000_000, [["face", 100, 50, 140, 90, 0.9, ["face0.0"], [0, 0, 20, 0]]]],
            [10_100_000_000, [["face", 120, 50, 160, 90, -2.0, ["face0.0"], [20, 0, 20, 0]]]]])
        pair = source.around(10.025)
        self.assertEqual(pair[:2], (0, 1))
        boxes = source.at(pair)
        self.assertAlmostEqual(boxes[0][1], 105.0)  # forward a quarter of the way
        self.assertAlmostEqual(boxes[1][1], 105.0)  # backward three quarters
        self.assertIsNone(source.around(9.5))  # before the first image
        self.assertIsNone(source.around(10.3))  # after the last

    def test_a_lag_between_two_cameras_is_found(self):
        t = np.arange(0, 60, 0.1)
        rng = np.random.RandomState(0)
        turn = np.convolve(rng.randn(len(t) + 40), np.ones(20) / 20, mode="same")[20:-20]  # smooth turning
        reference = (t, turn)
        late = 0.0175
        target_t = np.arange(0.033, 60, 1 / 15)
        target = (target_t + late, -np.interp(target_t, t, turn))  # stamps 17.5 ms late, upside down
        lag, correlation = tr.time_lag(reference, target)
        self.assertAlmostEqual(lag, late, delta=0.003)
        self.assertGreater(correlation, 0.9)
        self.assertEqual(tr.time_lag(reference, (target_t, np.zeros(len(target_t))))[0], 0.0)

    def test_spans(self):
        self.assertEqual(tr.spans([True, True, False, True]), [(0, 1), (3, 3)])


class CacheTests(unittest.TestCase):
    def test_read_once_while_the_files_stay_the_same(self):
        import tempfile
        import anonymization_geometry as geometry
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            source, cache, calls = Path(folder) / "poses.bag", Path(folder) / "cache", []
            source.write_bytes(b"one")
            build = lambda: calls.append(1) or len(calls)
            self.assertEqual(geometry.cached(cache, "motion", [source], build), 1)
            self.assertEqual(geometry.cached(cache, "motion", [source], build), 1)  # from the cache
            source.write_bytes(b"changed")
            self.assertEqual(geometry.cached(cache, "motion", [source], build), 2)  # read again
            self.assertEqual(geometry.cached(None, "motion", [source], build), 3)  # no cache folder: always read

    def test_stages_side_by_side_build_the_same_value(self):
        """Several stages read the mission at once: each gets the value, the kept file is whole, no part-files stay."""
        import pickle
        import tempfile
        import threading
        import time
        import anonymization_geometry as geometry
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            source, cache, results = Path(folder) / "poses.bag", Path(folder) / "cache", []
            source.write_bytes(b"one")
            build = lambda: time.sleep(0.05) or list(range(100_000))
            stages = [threading.Thread(target=lambda: results.append(geometry.cached(cache, "motion", [source], build)))
                      for _ in range(6)]
            for stage in stages:
                stage.start()
            for stage in stages:
                stage.join()
            self.assertEqual(len(results), 6)
            self.assertTrue(all(r == list(range(100_000)) for r in results))
            self.assertEqual(pickle.loads((cache / "motion.pkl").read_bytes())[1], list(range(100_000)))
            self.assertEqual(sorted(p.name for p in cache.iterdir()), ["motion.lock", "motion.pkl"])  # no part-file

    def test_cached_cameras_load_in_another_process(self):
        """Cameras are cached without their CameraInfo message, whose class rosbag makes up on the fly (found on a run)."""
        import pickle
        import subprocess
        import tempfile
        import anonymization_geometry as geometry
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            camera_model = camera("hdr_front", "/gt_box/hdr_front/image_raw/compressed", "hdr_front")
            camera_model.info = type("CameraInfoFromBag", (), {})()  # stands for a class that exists only in this process
            with patch.object(geometry.overlay, "load_cameras", return_value=[camera_model]), \
                    patch.object(geometry.ins, "find", return_value=None):
                geometry.cameras(Path("/mission"), ["/gt_box/hdr_front/image_raw/compressed"], Path(folder))
            path = Path(folder) / "camera_hdr_front.pkl"
            code = (f"import pickle, sys; sys.path.insert(0, {str(SCRIPTS)!r}); sys.path.insert(0, {str(SCRIPTS.parent / 'inspection')!r}); "
                    f"key, value = pickle.loads(open({str(path)!r}, 'rb').read()); print(value[0].topic)")
            result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
            self.assertEqual(result.stdout.strip(), "/gt_box/hdr_front/image_raw/compressed", result.stderr[-500:])

    def test_only_the_cameras_of_the_topics(self):
        import anonymization_geometry as geometry
        self.assertEqual(geometry.camera_names(["/gt_box/hdr_front/image_raw/compressed"]), ["hdr_front"])
        self.assertEqual(geometry.camera_names(["/boxi/zed2i/left/image_raw/compressed"]), ["zed2i_left", "zed2i_right"])

    def test_camera_models_never_come_from_an_anonymized_bag(self):
        """A stage beside it may be writing that *_anon.bag; the input bag holds the same camera_info."""
        import tempfile
        import anonymization_geometry as geometry
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            mission = Path(folder)
            for name in ("x_jetson_hdr_front_anon.bag", "x_jetson_hdr_front_encoding.bag"):
                (mission / name).write_bytes(b"bag")
            info = SimpleNamespace(K=[FOCAL, 0, 960, 0, FOCAL, 640, 0, 0, 1], D=[0.0] * 5, distortion_model="plumb_bob",
                                   width=1920, height=1280, header=SimpleNamespace(frame_id="hdr_front"))
            with patch.object(geometry.overlay, "topic_span", return_value=(0.0, 1.0)), \
                    patch.object(geometry.overlay, "first_message", return_value=info), \
                    patch.object(geometry.overlay.ins, "release_frames", return_value={}):
                self.assertEqual(geometry.overlay.load_cameras(mission, ["hdr_front"])[0].path.name, "x_jetson_hdr_front_anon.bag")
                self.assertEqual(geometry.camera(mission, "hdr_front")[0].path.name, "x_jetson_hdr_front_encoding.bag")


class ReadAheadTests(unittest.TestCase):
    def test_stages_side_by_side_read_each_item_once(self):
        import tempfile
        import threading
        import time
        import anonymization_geometry as geometry
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            cache, built = Path(folder), []

            def item(name):
                return name, lambda: geometry.cached(cache, name, [], lambda: built.append(name) or time.sleep(0.05) or name)

            def missing():
                raise SystemExit("None of ('*_tf_model.bag',)")

            items = [item(f"item{k}") for k in range(6)] + [("tf", missing)]
            reports = [None] * 3
            stages = [threading.Thread(target=lambda k=k: reports.__setitem__(k, geometry.read_ahead(cache, items, 2 * k)))
                      for k in range(3)]
            for stage in stages:
                stage.start()
            for stage in stages:
                stage.join()
            self.assertEqual(sorted(built), [f"item{k}" for k in range(6)])  # each read once, by whichever stage came first
            self.assertTrue(all(len(report) == 7 and report["tf"].startswith("SystemExit") for report in reports), reports)

    def test_the_transfer_finds_what_was_read_ahead(self):
        import tempfile
        import anonymization_geometry as geometry
        hdr, alpha = camera("hdr_front", HDR, "hdr"), camera("alphasense_front_center", ALPHA, "alpha")
        turn = (np.linspace(0.0, 10.0, 100), np.sin(np.linspace(0.0, 10.0, 100)))
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent) as folder:
            mission, cache = Path(folder), Path(folder) / "cache"
            bag, hdr.path = mission / "x_nuc_alphasense_color.bag", mission / "x_jetson_hdr_front_encoding.bag"
            bag.write_bytes(b"alphasense")
            hdr.path.write_bytes(b"hdr")
            models = lambda mission, names, inputs_only=False: [c for c in (hdr, alpha) if c.name in names]
            with patch.object(tr.overlay, "load_cameras", side_effect=models), patch.object(tr.ins, "find", return_value=None), \
                    patch.object(tr, "image_stamps", return_value={ALPHA: [1]}), patch.object(tr, "turn_rate", return_value=turn):
                report = geometry.read_ahead(cache, tr.read_ahead_items(mission, bag, [ALPHA], cache))
            self.assertTrue(all(isinstance(seconds, float) for seconds in report.values()), report)
            again = AssertionError("read again")
            with patch.object(tr.overlay, "load_cameras", side_effect=again), patch.object(tr.ins, "find", return_value=None), \
                    patch.object(tr, "image_stamps", side_effect=again), patch.object(tr, "turn_rate", side_effect=again):
                self.assertEqual(tr.stamps(bag, [ALPHA], cache), {ALPHA: [1]})
                models = geometry.cameras(mission, [HDR, ALPHA], cache)
                front, target = models[HDR], models[ALPHA]
                self.assertEqual(len(tr.reference(front, cache)[0]), 100)
                self.assertEqual(len(tr.target_turn_rate(bag, ALPHA, target, front, cache)[0]), 100)


class TransferTests(unittest.TestCase):
    def test_moved_boxes_and_own_detection_where_hdr_is_missing(self):
        hdr, alpha = camera("hdr_front", HDR, "hdr"), camera("alphasense_front_center", ALPHA, "alpha")
        final = Path(self.id() + ".json")
        hdr_images = [[10_000_000_000 + i * 100_000_000, [["face", 900, 600, 940, 640, 0.9, [f"face{i}.0"], [0, 0, 0, 0]]]]
                      for i in range(5)]
        target_stamps = [9_700_000_000 + i * 100_000_000 for i in range(12)]  # starts 0.3 s before HDR, ends 0.3 s after
        tree = SimpleNamespace(transform=lambda target, source: beside(0.05))
        models = lambda mission, names, inputs_only=False: [c for c in (hdr, alpha) if c.name in names]
        with patch.object(tr.Path, "read_text", return_value=__import__("json").dumps(dict(topics={HDR: hdr_images}))), \
                patch.object(tr.overlay, "load_cameras", side_effect=models), \
                patch.object(tr.ins, "find", return_value=Path("tf.bag")), \
                patch.object(tr.ins, "StaticTree", return_value=tree), \
                patch.object(tr, "image_stamps", return_value={ALPHA: target_stamps}), \
                patch.object(tr, "turn_rate", return_value=(np.zeros(0), np.zeros(0))):
            moved, detect, report = tr.transfer(Path("alpha.bag"), [ALPHA], [final], Path("/mission"))
        rows = moved[ALPHA]
        covered = [i for i, (_, boxes) in enumerate(rows) if boxes]
        self.assertEqual(covered, [3, 4, 5, 6, 7])
        self.assertTrue(all(b[5] == tr.MOVED and b[6] == [f"{HDR}:face{(i - 3)}.0"] for i in (3,) for b in rows[i][1][:1]))
        self.assertEqual(detect[ALPHA], [0, 2, 8, 11])  # every 3rd image of each span without HDR, and its last
        self.assertEqual(report["topics"][ALPHA]["images_without_hdr"], 7)
        self.assertEqual(report["lag_s"], 0.0)


if __name__ == "__main__":
    unittest.main()
