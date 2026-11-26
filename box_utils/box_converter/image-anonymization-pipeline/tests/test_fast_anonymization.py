"""Faster settings: boxes carried between detected images, boxes followed by their appearance, size limits, boxes written
and read back, a bag blurred from given boxes (with following, final boxes and moved-over boxes). Synthetic fixtures,
no detector inference.

Run with: conda run -n christian_grandtour python -m unittest discover -s tests -v
"""
import json
from pathlib import Path
import sys
import tempfile
import unittest

import cv2
import numpy as np
import rosbag
import rospy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import anonimization_standalone_chat as anon  # noqa: E402
import box_carry  # noqa: E402
import box_track  # noqa: E402
import parallel_anonymization as parallel  # noqa: E402
from image_codec import JPEGTRAN  # noqa: E402


def covered(outer, inner):
    return outer[0] <= inner[0] and outer[1] <= inner[1] and outer[2] >= inner[2] and outer[3] >= inner[3]


def textured(width=320, height=192, seed=3):
    rng = np.random.RandomState(seed)
    return cv2.GaussianBlur(rng.randint(0, 256, (height, width), np.uint8), (0, 0), 2.0)


class CarryTests(unittest.TestCase):
    def uniform_flow(self, n, dx, shape=(12, 20)):
        field = np.zeros((*shape, 2), np.float16)
        field[..., 0] = dx
        return [field] * (n - 1)

    def test_a_moving_face_stays_covered_between_detections(self):
        n, step, speed = 13, 4, 12.0
        truth = [[100 + speed * i, 60, 140 + speed * i, 100] for i in range(n)]
        detected = [[box] if i % step == 0 else [] for i, box in enumerate(truth)]
        carried = box_carry.carry(detected, step, self.uniform_flow(n, speed))
        for i, box in enumerate(truth):
            self.assertTrue(any(covered(c, box) for c in carried[i]), f"image {i} not covered")

    def test_speed_and_interpolation_cover_a_face_the_flow_misses(self):
        n, step, speed = 9, 4, 15.0
        truth = [[50 + speed * i, 40, 80 + speed * i, 76] for i in range(n)]
        detected = [[box] if i % step == 0 else [] for i, box in enumerate(truth)]
        carried = box_carry.carry(detected, step, self.uniform_flow(n, 0.0))  # flow says: nothing moves
        for i, box in enumerate(truth):
            self.assertTrue(any(covered(c, box) for c in carried[i]), f"image {i} not covered")

    def test_origins_travel_with_carried_and_interpolated_boxes(self):
        detected = [[[10, 10, 40, 40, "face0.0"]], [], [], [[16, 10, 46, 40, "face3.0"]]]
        carried = box_carry.carry(detected, 3, self.uniform_flow(4, 2.0))
        self.assertEqual(carried[0], detected[0])
        origins = sorted(tuple(box[4:]) for box in carried[1])
        self.assertIn(("face0.0",), origins)  # forward with the flow
        self.assertIn(("face3.0",), origins)  # backward with the flow
        self.assertIn(("face0.0", "face3.0"), origins)  # interpolated between the two

    def test_every_image_detected_changes_nothing(self):
        detected = [[[1, 2, 3, 4]], [], [[5, 6, 7, 8]]]
        self.assertEqual(box_carry.carry(detected, 1, []), detected)

    def test_hold_adds_the_neighbours_boxes(self):
        boxes = [[], [[1, 1, 2, 2]], [], []]
        self.assertEqual(box_carry.hold(boxes, 2), [[[1, 1, 2, 2]]] * 4)
        self.assertEqual(box_carry.hold(boxes, 1)[3], [])

    def test_flow_measures_a_shift_in_image_pixels(self):
        flow = box_carry.Flow()
        first = textured()
        second = np.roll(first, 8, axis=1)  # the scene moves 8 px right
        for image in (first, second):
            ok, data = cv2.imencode(".jpg", image)
            flow.add(data.tobytes())
        self.assertEqual(len(flow.fields), 1)
        middle = flow.fields[0][3:-3, 3:-3, 0].astype(float)
        self.assertAlmostEqual(float(np.median(middle)), 8.0, delta=1.5)
        moved = box_carry._shift([120, 80, 160, 120], flow.fields[0], 1)
        self.assertTrue(covered(moved, [128, 80, 168, 120]))


class TrackTests(unittest.TestCase):
    """A textured face-sized patch moving over a textured background, found by appearance."""

    def scene(self, n, speed, hide_from=None):
        background = textured(480, 320, seed=1)
        face = textured(40, 48, seed=7) // 2 + 100  # different texture and brightness than the background
        images, truth = [], []
        for i in range(n):
            image = background.copy()
            x, y = int(100 + speed * i), 120
            if hide_from is None or i < hide_from:
                image[y:y + 48, x:x + 40] = face
            images.append(image)
            truth.append([x, y, x + 40, y + 48])
        return images, truth

    def test_a_face_detected_once_is_followed_both_ways(self):
        images, truth = self.scene(15, 7.0)
        seeds = {7: [[*truth[7], "face", "face7.0"]]}
        found = box_track.track(seeds, enumerate(images), len(images), reach=6)
        for i in range(1, 14):
            if i == 7:
                continue
            self.assertTrue(any(covered(b, truth[i]) for b in found.get(i, [])), f"image {i} not covered")
            self.assertTrue(all(b[5] == "face7.0" for b in found[i]))
        self.assertNotIn(0, found)  # beyond the reach

    def test_a_hidden_face_ends_the_track(self):
        images, truth = self.scene(12, 5.0, hide_from=6)
        found = box_track.track({2: [[*truth[2], "face", "face2.0"]]}, enumerate(images), len(images), reach=9)
        self.assertTrue(any(covered(b, truth[5]) for b in found.get(5, [])))
        self.assertFalse(any(i >= 7 for i in found), sorted(found))

    def test_a_track_stops_at_a_detection_of_the_same_face(self):
        images, truth = self.scene(10, 4.0)
        seeds = {2: [[*truth[2], "face", "a"]], 5: [[*truth[5], "face", "b"]]}
        found = box_track.track(seeds, enumerate(images), len(images), reach=9)
        self.assertEqual({b[5] for b in found.get(5, [])}, set())  # neither follows into the other's detected image
        self.assertEqual({b[5] for b in found[4]}, {"a", "b"})  # forward from 2, backward from 5

    def test_only_images_near_a_seed_are_needed(self):
        tracker = box_track.Tracker({50: [[0, 0, 10, 10, "face", "x"]]}, 100, reach=3, also=[90])
        self.assertEqual([i for i in range(100) if tracker.needed(i)], [47, 48, 49, 50, 51, 52, 53, 89, 90, 91])

    def test_final_images_come_with_their_flow(self):
        first = textured(480, 320, seed=1)
        images = [np.roll(first, 8 * i, axis=1) for i in range(4)]  # the camera turns: everything moves 8 px a step
        tracker = box_track.Tracker({}, 4, reach=0, also=[0, 1, 2, 3])
        out = [item for i, image in enumerate(images) for item in tracker.add(i, image)] + tracker.finish()
        self.assertEqual([item[0] for item in out], [0, 1, 2, 3])
        self.assertIsNone(out[0][2])  # no image before the first
        self.assertIsNone(out[3][3])  # none after the last
        dx, dy = box_track.motion([200, 120, 240, 168], out[1][3])  # flow from image 1 to 2 under a box
        self.assertAlmostEqual(dx, 8.0, delta=1.5)


class LimitTests(unittest.TestCase):
    def test_small_faces_and_wide_plates_are_dropped(self):
        face = lambda w, h: anon.Detection("face", (0, 0, w, h), 0.9, 0.4)
        plate = lambda w: anon.Detection("lp", (0, 0, w, w / 4), 0.9, 0.85)
        self.assertTrue(parallel._kept(face(32, 40), 20, 0, None))
        self.assertFalse(parallel._kept(face(40, 19), 20, 0, None))
        self.assertTrue(parallel._kept(plate(200), 0, 30, 300))
        self.assertFalse(parallel._kept(plate(420), 0, 30, 300))
        self.assertFalse(parallel._kept(plate(25), 0, 30, 300))
        self.assertTrue(parallel._kept(plate(5000), 0, 0, None))
        big = lambda w, score: anon.Detection("face", (0, 0, w, w * 1.2), score, 0.5)
        self.assertFalse(parallel._kept(big(500, 0.62), 20, 0, None, (150, 0.95)))  # a van door
        self.assertTrue(parallel._kept(big(500, 0.99), 20, 0, None, (150, 0.95)))  # someone right at the camera
        self.assertTrue(parallel._kept(big(120, 0.6), 20, 0, None, (150, 0.95)))


class BoxesFileTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="anonymization-fast-")
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)

    def test_boxes_round_trip(self):
        boxes = {"/cam": [(5, [(anon.Detection("face", (1.0, 2.0, 30.0, 40.0), 0.75, 0.4), ["face5.0"])]), (6, [])]}
        path = self.directory / "boxes.json"
        parallel.write_boxes(path, boxes, dict(scale=0.75))
        back = parallel.read_boxes(path, 0.4, 0.85)
        self.assertEqual(back["/cam"][1], (6, []))
        self.assertEqual(back["/cam"][0][0], 5)
        self.assertEqual(back["/cam"][0][1][0][0].box, (1.0, 2.0, 30.0, 40.0))

    @unittest.skipUnless(JPEGTRAN.is_file(), "libjpeg-turbo jpegtran is not next to this Python")
    def test_bag_blurred_from_given_boxes_with_hold(self):
        source, output, path = self.directory / "in.bag", self.directory / "out.bag", self.directory / "boxes.json"
        image = cv2.cvtColor(textured(), cv2.COLOR_GRAY2BGR)
        ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 95])
        with rosbag.Bag(str(source), "w") as bag:
            for i in range(4):
                bag.write("/cam", CompressedImage(header=Header(stamp=rospy.Time(10 + i)), format="jpeg", data=data.tobytes()),
                          rospy.Time(10 + i))
        box = anon.Detection("face", (64.0, 64.0, 128.0, 128.0), 0.9, 0.4)
        parallel.write_boxes(path, {"/cam": [(10, []), (11, [(box, ["face11.0"])]), (12, []), (13, [])]}, {})
        review = parallel.anonymize_bag(source, output, image_topics=["/cam"], models=None, variant="gen1", face_threshold=0.4,
                                        plate_threshold=0.85, flip=False, gpu_workers=1, cpu_workers=1, hold=1, boxes_in=path)
        self.assertEqual(review["blurred_from_neighbour_only"], {"/cam": 2})
        with rosbag.Bag(str(output)) as bag:
            written = [m for _, m, _ in bag.read_messages(topics=["/cam"])]
        changed = [bytes(m.data) != data.tobytes() for m in written]
        self.assertEqual(changed, [True, True, True, False])  # image 11 and its neighbours (hold 1)

    def write_moving_bag(self, path, count=8, speed=10.0):
        background = textured(320, 192, seed=1)
        face = textured(40, 48, seed=7) // 2 + 100
        truth = []
        with rosbag.Bag(str(path), "w") as bag:
            for i in range(count):
                image = background.copy()
                x = int(40 + speed * i)
                image[60:108, x:x + 40] = face
                truth.append([x, 60, x + 40, 108])
                ok, data = cv2.imencode(".jpg", cv2.cvtColor(image, cv2.COLOR_GRAY2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
                bag.write("/cam", CompressedImage(header=Header(stamp=rospy.Time(10 + i)), format="jpeg", data=data.tobytes()),
                          rospy.Time(10 + i))
        return truth

    @unittest.skipUnless(JPEGTRAN.is_file(), "libjpeg-turbo jpegtran is not next to this Python")
    def test_followed_boxes_and_final_boxes_with_motion(self):
        source, output, path, final = (self.directory / name for name in ("in.bag", "out.bag", "boxes.json", "final.json"))
        truth = self.write_moving_bag(source)
        detected = anon.Detection("face", tuple(float(v) for v in truth[4]), 0.9, 0.5)
        parallel.write_boxes(path, {"/cam": [(10 + i, [(detected, ["face4.0"])] if i == 4 else []) for i in range(8)]}, {})
        review = parallel.anonymize_bag(source, output, image_topics=["/cam"], models=None, variant="gen1", face_threshold=0.5,
                                        plate_threshold=0.85, flip=False, gpu_workers=1, cpu_workers=1, hold=0, boxes_in=path,
                                        track=3, boxes_final=final)
        self.assertIn("track_s", review["seconds"])
        images = json.loads(final.read_text())["topics"]["/cam"]
        for i in (1, 2, 3, 5, 6, 7):  # followed 3 images each way from image 4
            boxes = images[i][1]
            self.assertTrue(any(b[5] == parallel.TRACKED and covered(b[1:5], truth[i]) for b in boxes), f"image {i}")
            self.assertTrue(all(len(b) == 8 and abs(b[7][2] - 10.0) < 3 for b in boxes if i < 7), boxes)  # 10 px a step
            self.assertTrue(all(b[6] == ["face4.0"] for b in boxes))
        self.assertEqual(images[0][1], [])
        with rosbag.Bag(str(output)) as bag:
            written = [bytes(m.data) for _, m, _ in bag.read_messages(topics=["/cam"])]
        with rosbag.Bag(str(source)) as bag:
            original = [bytes(m.data) for _, m, _ in bag.read_messages(topics=["/cam"])]
        self.assertEqual([a != b for a, b in zip(written, original)], [False] + [True] * 7)

    @unittest.skipUnless(JPEGTRAN.is_file(), "libjpeg-turbo jpegtran is not next to this Python")
    def test_moved_boxes_are_not_held(self):
        source, output, path = self.directory / "in.bag", self.directory / "out.bag", self.directory / "boxes.json"
        self.write_moving_bag(source, count=4)
        moved = anon.Detection("face", (64.0, 64.0, 128.0, 128.0), parallel.MOVED, 0.5)
        parallel.write_boxes(path, {"/cam": [(10, []), (11, [(moved, ["/hdr:face3.0"])]), (12, []), (13, [])]}, {})
        parallel.anonymize_bag(source, output, image_topics=["/cam"], models=None, variant="gen1", face_threshold=0.5,
                               plate_threshold=0.85, flip=False, gpu_workers=1, cpu_workers=1, hold=2, boxes_in=path)
        with rosbag.Bag(str(output)) as bag:
            written = [bytes(m.data) for _, m, _ in bag.read_messages(topics=["/cam"])]
        with rosbag.Bag(str(source)) as bag:
            original = [bytes(m.data) for _, m, _ in bag.read_messages(topics=["/cam"])]
        self.assertEqual([a != b for a, b in zip(written, original)], [False, True, False, False])

    def test_stamp_from_the_serialized_header(self):
        import io
        message = CompressedImage(header=Header(stamp=rospy.Time(1758036205, 868377600)), format="jpeg", data=b"x")
        buffer = io.BytesIO()
        message.serialize(buffer)
        self.assertEqual(parallel._stamp("sensor_msgs/CompressedImage", buffer.getvalue()), 1758036205868377600)

    @unittest.skipUnless(JPEGTRAN.is_file(), "libjpeg-turbo jpegtran is not next to this Python")
    def test_boxes_past_the_image_edge_are_clipped(self):
        """A carried box that moved partly or fully out of the image (found on a real run: it hung the writer)."""
        image = cv2.cvtColor(textured(), cv2.COLOR_GRAY2BGR)
        ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 95])
        message = CompressedImage(header=Header(stamp=rospy.Time(5)), format="jpeg", data=data.tobytes())
        import io
        buffer = io.BytesIO()
        message.serialize(buffer)
        item = ("/cam", 0, "sensor_msgs/CompressedImage", buffer.getvalue(), rospy.Time(5))
        partly = anon.Detection("face", (-3.2, 50.0, 30.8, 90.0), -1.0, 0.4)
        outside = anon.Detection("face", (-80.0, 50.0, -10.0, 90.0), -1.0, 0.4)
        _, written, mode = parallel._redact((item, [partly, outside], 1, None))
        self.assertEqual(mode, "jpeg_blocks")
        after = cv2.imdecode(np.frombuffer(parallel._message("sensor_msgs/CompressedImage", written).data, np.uint8), cv2.IMREAD_COLOR)
        self.assertGreater(np.abs(after[55:85, 0:30].astype(int) - image[55:85, 0:30].astype(int)).max(), 0)
        self.assertEqual(parallel._redact((item, [outside], 1, None))[2], "copied")


if __name__ == "__main__":
    unittest.main()
