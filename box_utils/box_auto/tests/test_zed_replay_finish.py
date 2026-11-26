"""ZED replay finishing (zed2i.finish_bag): one pass per bag gives every message the bytes, stamps, order and connection
header that the earlier separate passes (time shift, mount, appended note, copy) gave, and the bag keeps its duration.
Synthetic bags only."""
import json
from pathlib import Path
import shutil
import tempfile
import unittest

import rosbag
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from box_auto.scripts.camera.zed2i import finish_bag
from box_auto.utils.release_camera import ZED_REPLAY_TOPIC
from box_auto.utils.zed_calibration import CALIBRATION_TOPIC, mount_replay, mounted_changes

T = 1770392300 * 10 ** 9 + 450_123_457  # odd nanoseconds: a float round trip would move them
FRAMES = 6
LEFT = dict(fx=1071.59, fy=1071.52, cx=955.79, cy=552.78, disto=[-0.68, 1.97, 0.0003, -8e-05, 0.18, -0.58, 1.82, 0.33, 0, 0, 0, 0])
RIGHT = dict(fx=1070.79, fy=1071.06, cx=956.55, cy=552.33, disto=[-1.61, 2.98, -1e-05, -0.0001, 0.047, -1.53, 2.82, 0.22, 0, 0, 0, 0])
CALIBRATION = dict(left=LEFT, right=RIGHT, serial=1)
SUFFIXES = ("images", "depth", "prop", "tf")


def stamp(k):
    return rospy.Time(*divmod(T + k * 66_666_667, 10 ** 9))


def info(side, t, seq):
    message = CameraInfo(width=1920, height=1080, distortion_model="plumb_bob", D=side["disto"][:5])
    message.header.stamp, message.header.seq, message.header.frame_id = t, seq, "zed2i_left_camera_optical_frame"
    message.K = [side["fx"], 0, side["cx"], 0, side["fy"], side["cy"], 0, 0, 1]
    message.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]
    message.P = [side["fx"], 0, side["cx"], -128.4, 0, side["fy"], side["cy"], 0, 0, 0, 1, 0]
    return message


def write(bag, topic, message, t):
    """As the C++ replay writes: its connection header carries a field the Python default lacks."""
    header = dict(topic=topic, type=message._type, md5sum=message._md5sum, message_definition=message._full_text,
                  callerid="/zed2i/zed_node")
    bag.write(topic, message, t, connection_header=header)


def replay(folder):
    """The four bags of a flipped replay (physical left camera on the public "right" topics)."""
    paths = {suffix: folder / f"x_jetson_zed2i_{suffix}.bag" for suffix in SUFFIXES}
    with rosbag.Bag(str(paths["images"]), "w") as images, rosbag.Bag(str(paths["depth"]), "w") as depth, \
            rosbag.Bag(str(paths["prop"]), "w") as prop, rosbag.Bag(str(paths["tf"]), "w") as tf:
        for k in range(FRAMES):
            t = stamp(k)
            for prefix, side in (("/boxi/zed2i/right", LEFT), ("/boxi/zed2i/left", RIGHT)):
                image = CompressedImage(format="bgr8;jpg compressed bgr8", data=bytes([k, len(prefix)]) * 40)
                image.header.stamp, image.header.seq, image.header.frame_id = t, k, "zed2i_right_camera_optical_frame"
                write(images, prefix + "/image_raw/compressed", image, t)
                write(images, prefix + "/camera_info", info(side, t, k), t)
            for topic in ("/boxi/zed2i/depth/image_raw/compressed", "/boxi/zed2i/depth/camera_info",
                          "/boxi/zed2i/confidence/image_raw/compressed"):
                if topic.endswith("camera_info"):
                    message = info(dict(LEFT, disto=[0.0] * 12), t, k)
                else:
                    message = CompressedImage(format="16UC1_compressed_png", data=bytes([k, 7]) * 30)
                    message.header.stamp, message.header.seq = t, k
                    message.header.frame_id = "zed2i_left_camera_optical_frame"
                write(depth, topic, message, t)
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id, odom.pose.pose.position.x = t, "zed2i_odom", 0.1 * k
            write(prop, "/boxi/zed2i/odom", odom, t)
            pose = PoseWithCovarianceStamped()
            pose.header.stamp, pose.pose.pose.orientation.w = t, 1.0
            write(prop, "/boxi/zed2i/map_pose", pose, t)
            transform = TransformStamped()
            transform.header.stamp, transform.header.frame_id, transform.child_frame_id = t, "zed2i_odom", "zed_base_link"
            write(tf, "/tf", TFMessage(transforms=[transform]), t)
    return paths


def separate_shift(path, offset_ns):
    """The time-shift pass replay_svo ran before (zed2i.shift_stamps up to 2026-11-10), kept as the reference."""
    offset = offset_ns if callable(offset_ns) else (lambda _: offset_ns)
    shift = lambda stamp: rospy.Time(*divmod(stamp.to_nsec() + offset(stamp.to_nsec()), 1_000_000_000))
    shifted = path.with_name(path.name + ".shifted")
    with rosbag.Bag(str(path), "r") as source, rosbag.Bag(str(shifted), "w", compression="lz4") as output:
        for topic, message, t in source.read_messages():
            for item in getattr(message, "transforms", ()):
                item.header.stamp = shift(item.header.stamp)
            if hasattr(message, "header"):
                message.header.stamp = shift(message.header.stamp)
            output.write(topic, message, shift(t))
    shifted.replace(path)


def separate_passes(paths, offset, metadata):
    """Before: shift every bag, mount images and depth (rewrite + copy), then append the note at the start time."""
    if offset is not None:
        for path in paths.values():
            separate_shift(path, offset)
    mount_replay(paths["images"], paths["depth"], CALIBRATION)
    for path in paths.values():
        with rosbag.Bag(str(path), "a") as bag:
            bag.write(ZED_REPLAY_TOPIC, metadata, rospy.Time.from_sec(bag.get_start_time()))


def one_pass(paths, folder, offset, metadata):
    images, depth, note, counts = mounted_changes(CALIBRATION)
    notes = [(CALIBRATION_TOPIC, String(data=json.dumps(note))), (ZED_REPLAY_TOPIC, metadata)]
    finished = {}
    for suffix, path in paths.items():
        finished[suffix] = folder / path.name
        finish_bag(path, finished[suffix], offset, dict(images=images, depth=depth).get(suffix),
                   notes if suffix in ("images", "depth") else notes[1:])
    return finished, counts


def content(path):
    """(read order of data messages with time and bytes, connection header per topic, notes)."""
    with rosbag.Bag(str(path)) as bag:
        messages, notes = [], {}
        for topic, raw, t in bag.read_messages(raw=True):
            if topic in (ZED_REPLAY_TOPIC, CALIBRATION_TOPIC):
                notes[topic] = raw[1]
            else:
                messages.append((topic, t.to_nsec(), raw[1]))
        headers = {connection.topic: connection.header for connection in bag._connections.values()}
        return messages, headers, notes, (bag.get_start_time(), bag.get_end_time())


class ZedReplayFinishTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.metadata = String(data=json.dumps(dict(schema_version=1, pixel_convention="grandtour_mounted")))

    def compare(self, offset):
        before, source, after = (self.root / name for name in ("before", "source", "after"))
        for folder in (before, source, after):
            folder.mkdir()
        paths = replay(source)
        for path in paths.values():
            shutil.copyfile(path, before / path.name)
        separate_passes({suffix: before / path.name for suffix, path in paths.items()}, offset, self.metadata)
        finished, counts = one_pass(paths, after, offset, self.metadata)
        self.assertEqual(counts, dict(images=2 * FRAMES, camera_info=2 * FRAMES, depth=3 * FRAMES))
        for suffix in SUFFIXES:
            old, new = content(before / paths[suffix].name), content(finished[suffix])
            self.assertEqual(old[0], new[0], suffix)  # same messages, bytes, record times and read order
            self.assertEqual(old[1], new[1], suffix)  # same connection headers
            self.assertEqual(old[2], new[2], suffix)  # same notes
            data_times = [t for _, t, _ in new[0]]
            first, last = min(data_times), max(data_times)
            self.assertEqual(new[3], (rospy.Time(nsecs=first).to_sec(), rospy.Time(nsecs=last).to_sec()), suffix)
            self.assertEqual(old[3][0], old[3][1], suffix)  # the appended note made the old bags 0 s long
        return finished

    def test_one_pass_equals_the_separate_passes_with_a_constant_shift(self):
        finished = self.compare(-1_429_177_131)
        with rosbag.Bag(str(finished["images"])) as bag:
            header = next(c.header for c in bag._connections.values() if c.topic == "/boxi/zed2i/right/camera_info")
        self.assertNotIn("callerid", header)  # shifted: the header of the rewritten message, as before

    def test_one_pass_equals_the_separate_passes_with_a_varying_shift(self):
        self.compare(lambda stamp: -1_429_177_131 + (stamp - T) // 1000 + 36_500_000)

    def test_one_pass_equals_the_separate_passes_without_a_shift(self):
        finished = self.compare(None)
        with rosbag.Bag(str(finished["prop"])) as bag:
            self.assertEqual({c.header.get("callerid") for c in bag._connections.values() if c.topic != ZED_REPLAY_TOPIC},
                             {b"/zed2i/zed_node"})  # not shifted: the replay's own connection headers are kept

    def test_notes_are_replaced_and_come_first(self):
        paths = replay(self.root)
        once, twice = self.root / "once.bag", self.root / "twice.bag"
        finish_bag(paths["tf"], once, None, None, [(ZED_REPLAY_TOPIC, String(data="old"))])
        finish_bag(once, twice, None, None, [(ZED_REPLAY_TOPIC, String(data="new"))])
        with rosbag.Bag(str(twice)) as bag:
            read = [(topic, message, t.to_nsec()) for topic, message, t in bag.read_messages()]
            self.assertGreater(bag.get_end_time(), bag.get_start_time())
        self.assertEqual([(topic, message.data, t) for topic, message, t in read if topic == ZED_REPLAY_TOPIC],
                         [(ZED_REPLAY_TOPIC, "new", T)])
        self.assertEqual(read[0][0], ZED_REPLAY_TOPIC)
        self.assertEqual(len(read), FRAMES + 1)

    def test_an_empty_replay_is_refused(self):
        empty = self.root / "empty.bag"
        with rosbag.Bag(str(empty), "w"):
            pass
        with self.assertRaisesRegex(ValueError, "empty"):
            finish_bag(empty, self.root / "out.bag", None, None, [(ZED_REPLAY_TOPIC, String(data="x"))])


if __name__ == "__main__":
    unittest.main()
