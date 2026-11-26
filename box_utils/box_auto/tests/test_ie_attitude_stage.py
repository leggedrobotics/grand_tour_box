"""The ie_attitude stage on a synthetic working copy: IE bags in the old order are recomposed in place, others kept."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
import rosbag
import rospy
from geometry_msgs.msg import TransformStamped
from gnss_msgs.msg import GnssRaw
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage

from box_auto.scripts.cpt7 import fix_ie_attitude as fix
from box_auto.scripts.cpt7.export_gps_gt_trajectory_bag import build_rot_wb_from_ie_hrp

PREFIX = "2026-02-06-15-38-37"
TOPIC = "/boxi/inertial_explorer/tc/"


def write_ie_bag(path, compose):
    """40 epochs at 20 Hz with roll and pitch up to 20 deg, composed by compose(heading, roll, pitch)."""
    angles = []
    with rosbag.Bag(str(path), "w") as bag:
        for k in range(40):
            stamp = rospy.Time(1770392300) + rospy.Duration(0.05 * k)
            heading, roll, pitch = 30.0 + 3.0 * k, 20.0 * np.sin(k / 6.0), 20.0 * np.cos(k / 5.0)
            angles.append((heading, roll, pitch))
            rotation, position = compose(heading, roll, pitch), np.array([0.05 * k, 0.02 * k, 0.0])
            raw = GnssRaw()
            raw.header.stamp = stamp
            raw.orientation_hrp.x, raw.orientation_hrp.y, raw.orientation_hrp.z = heading, roll, pitch
            raw.orientation_hrp_std.x = raw.orientation_hrp_std.y = raw.orientation_hrp_std.z = 0.01
            odometry = Odometry()
            odometry.header.stamp, odometry.header.frame_id, odometry.child_frame_id = stamp, fix.FRAME_ID_WORLD, fix.FRAME_ID_BODY
            p = odometry.pose.pose.position
            p.x, p.y, p.z = position.tolist()
            fix.set_quaternion(odometry.pose.pose.orientation, fix.quat(rotation))
            transform = TransformStamped()
            transform.header.stamp, transform.header.frame_id, transform.child_frame_id = stamp, fix.FRAME_ID_BODY, fix.FRAME_ID_WORLD
            fix.set_quaternion(transform.transform.rotation, fix.quat(rotation.inv()))
            t = transform.transform.translation
            t.x, t.y, t.z = (-rotation.inv().apply(position)).tolist()
            bag.write(TOPIC + "raw", raw, stamp)
            bag.write(TOPIC + "odometry", odometry, stamp)
            bag.write("/tf", TFMessage([transform]), stamp)
    return angles


def read_poses(path):
    poses, tfs, raw = [], [], []
    with rosbag.Bag(str(path)) as bag:
        for topic, message, _ in bag.read_messages():
            if topic.endswith("/odometry"):
                p, q = message.pose.pose.position, message.pose.pose.orientation
                poses.append((np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])))
            elif topic == "/tf":
                item = message.transforms[0].transform
                r, t = item.rotation, item.translation
                tfs.append((Rotation.from_quat([r.x, r.y, r.z, r.w]), np.array([t.x, t.y, t.z])))
            else:
                o = message.orientation_hrp
                raw.append((o.x, o.y, o.z))
    return poses, tfs, raw


def angle_deg(a, b):
    return float(np.degrees(np.linalg.norm((a.inv() * b).as_rotvec())))


class IeAttitudeStageTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.mission = Path(self.temp.name)
        (self.mission / f"{PREFIX}__original__dubendorf_1.yml").write_text("{}\n")
        self.bag = self.mission / f"{PREFIX}_cpt7_ie_tc.bag"

    def report(self):
        return json.loads((self.mission / f"{PREFIX}_cpt7_ie_attitude.json").read_text())["bags"][self.bag.name]

    def test_old_order_is_recomposed_in_place(self):
        angles = write_ie_bag(self.bag, fix.old_rotation)
        before, _, raw_before = read_poses(self.bag)
        fix.fix_mission(self.mission)
        after, tfs, raw_after = read_poses(self.bag)
        self.assertEqual(raw_after, raw_before)  # IE's own angles are input, never changed
        for (heading, roll, pitch), (position, rotation), (old_position, _), (tf_rotation, tf_translation) in zip(angles, after, before, tfs):
            self.assertLess(angle_deg(rotation, build_rot_wb_from_ie_hrp(heading, roll, pitch)), 1e-9)
            forward = rotation.apply([1.0, 0.0, 0.0])
            self.assertAlmostEqual(np.degrees(np.arctan2(forward[0], forward[1])) % 360.0, heading % 360.0, places=9)
            self.assertAlmostEqual(np.degrees(np.arcsin(forward[2])), pitch, places=9)
            np.testing.assert_array_equal(position, old_position)
            self.assertLess(angle_deg(tf_rotation, rotation.inv()), 1e-9)  # /tf is the inverse pose
            np.testing.assert_allclose(-tf_rotation.inv().apply(tf_translation), position, atol=1e-9)
        report = self.report()
        self.assertEqual(report["status"], "recomposed")
        self.assertEqual(report["solutions"][TOPIC[:-1]]["tf"], 40)
        self.assertGreater(report["solutions"][TOPIC[:-1]]["change_deg"]["max"], 0.1)
        self.assertEqual([path.name for path in self.mission.iterdir() if path.name.startswith(".")], [])  # no leftover

    def test_a_bag_already_in_iE_order_is_left_as_it_is(self):
        write_ie_bag(self.bag, build_rot_wb_from_ie_hrp)
        content = self.bag.read_bytes()
        fix.fix_mission(self.mission)
        self.assertEqual(self.bag.read_bytes(), content)
        self.assertEqual(self.report()["status"], "already heading, pitch, roll")

    def test_an_unknown_composition_stops_the_stage(self):
        write_ie_bag(self.bag, lambda h, r, p: fix.old_rotation(h + 5.0, r, p))
        content = self.bag.read_bytes()
        with self.assertRaisesRegex(SystemExit, "not the old heading, roll, pitch"):
            fix.fix_mission(self.mission)
        self.assertEqual(self.bag.read_bytes(), content)


if __name__ == "__main__":
    unittest.main()
