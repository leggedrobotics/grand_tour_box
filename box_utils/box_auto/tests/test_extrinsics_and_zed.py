"""Fixed extrinsic corrections, one-parent TF trees, ZED camera_info/IMU frames and the VLP-16 decoder (synthetic data)."""
import copy
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import rosbag
import rospy
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Imu
from tf2_msgs.msg import TFMessage

from box_auto.utils import imu_frames, tf_corrections, zed_calibration
from box_auto.utils.velodyne_vlp16 import decode_packet

SCRIPTS = Path(__file__).resolve().parents[1] / "python/box_auto/scripts"
sys.path.insert(0, str(SCRIPTS / "calibration"))


def transform(parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    item = TransformStamped()
    item.header.frame_id, item.child_frame_id = parent, child
    item.header.stamp = rospy.Time(100)
    item.transform.translation.x, item.transform.translation.y, item.transform.translation.z = xyz
    q = Rotation.from_euler("xyz", rpy, degrees=True).as_quat()
    item.transform.rotation.x, item.transform.rotation.y, item.transform.rotation.z, item.transform.rotation.w = q
    return item


def write_tf(path, items):
    with rosbag.Bag(str(path), "w") as bag:
        bag.write("/tf_static", TFMessage(items), rospy.Time(100))


def read_tf(path):
    edges = {}
    with rosbag.Bag(str(path)) as bag:
        for _, message, _ in bag.read_messages(topics=["/tf_static"]):
            for item in message.transforms:
                edges.setdefault(item.child_frame_id, {})[item.header.frame_id] = item
    return edges


class TfCorrectionTests(unittest.TestCase):
    def setUp(self):
        self.folder = Path(tempfile.mkdtemp())
        self.corrections = self.folder / "corrections.yaml"
        self.corrections.write_text("""corrections:
  - name: vlp
    parent: base
    children: [velodyne_lidar, lidar]
    valid_from: '2026-02-06T00:00:00+00:00'
    valid_until: '2026-02-06T23:59:59+00:00'
    rotation_rpy_deg: [0.6, 0.2, -1.9]
""")

    def test_correction_rotates_only_inside_its_validity(self):
        entries = tf_corrections.load_corrections(self.corrections)
        self.assertEqual(len(tf_corrections.select(entries, tf_corrections.mission_time("2026-02-06-15-38-37"))), 1)
        self.assertEqual(tf_corrections.select(entries, tf_corrections.mission_time("2026-02-07-09-00-00")), [])
        source, out = self.folder / "in.bag", self.folder / "out.bag"
        write_tf(source, [transform("base", "velodyne_lidar", (-0.31, 0, 0.16), (0, 0, 180)), transform("base", "box_base", (0.1, 0, 0.3))])
        provenance = tf_corrections.apply(source, out, entries)
        edges = read_tf(out)
        q = edges["velodyne_lidar"]["base"].transform.rotation
        expected = Rotation.from_euler("xyz", [0.6, 0.2, -1.9], degrees=True) * Rotation.from_euler("z", 180, degrees=True)
        self.assertLess((Rotation.from_quat([q.x, q.y, q.z, q.w]).inv() * expected).magnitude(), 1e-9)
        self.assertAlmostEqual(edges["velodyne_lidar"]["base"].transform.translation.x, -0.31)  # position kept
        self.assertEqual(provenance["corrections"][0]["children"], ["velodyne_lidar"])
        with rosbag.Bag(str(out)) as bag:
            self.assertIn(tf_corrections.PROVENANCE_TOPIC, bag.get_type_and_topic_info().topics)

    def test_correction_reaches_a_child_deeper_than_its_parent_once(self):
        # tf_model-like chain: base -> face -> camera -> optical; the entry names base and both camera frames
        entry = dict(name="depth", parent="base", children=["cam", "cam_camera"], valid_from="a", valid_until="b",
                     rotation_rpy_deg=[1.0, 2.0, 0.0], translation_xyz_m=[0.0, 0.0, 0.01])
        source, out = self.folder / "chain.bag", self.folder / "chain_out.bag"
        write_tf(source, [transform("base", "face", (0.4, 0, 0.1), (0, 0, 30)), transform("face", "cam_camera", (0.05, 0, 0), (0, 25, 0)),
                          transform("cam_camera", "cam", (0.01, 0.02, 0), (-90, 0, -90))])
        provenance = tf_corrections.apply(source, out, [entry])
        self.assertEqual(provenance["corrections"][0]["children"], ["cam_camera"])  # cam moves with cam_camera, not twice

        def pose(path, frame):
            edges, matrix = read_tf(path), np.eye(4)
            while frame != "base":
                parent, item = next(iter(edges[frame].items()))
                step = np.eye(4)
                q, t = item.transform.rotation, item.transform.translation
                step[:3, :3], step[:3, 3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), (t.x, t.y, t.z)
                matrix, frame = step @ matrix, parent
            return matrix
        before, after = pose(source, "cam_camera"), pose(out, "cam_camera")
        R = Rotation.from_euler("xyz", [1.0, 2.0, 0.0], degrees=True).as_matrix()
        np.testing.assert_allclose(after[:3, :3], R @ before[:3, :3], atol=1e-9)
        np.testing.assert_allclose(after[:3, 3], before[:3, 3] + [0, 0, 0.01], atol=1e-9)

    def test_overlapping_entries_for_one_frame_are_refused(self):
        self.corrections.write_text(self.corrections.read_text() + """  - name: vlp_again
    parent: base
    children: [velodyne_lidar]
    valid_from: '2026-02-06T12:00:00+00:00'
    valid_until: '2026-02-08T00:00:00+00:00'
    rotation_rpy_deg: [0, 0, 0.1]
""")
        with self.assertRaises(ValueError):
            tf_corrections.load_corrections(self.corrections)

    def test_repository_corrections_load(self):
        entries = tf_corrections.load_corrections(Path(__file__).resolve().parents[1] / "cfg/extrinsic_corrections.yaml")
        names = [e["name"] for e in tf_corrections.select(entries, tf_corrections.mission_time("2026-02-06-15-38-37"))]
        self.assertEqual(names, ["box_hesai_yaw_calibration_2024-11-25", "box_prism_2025-26", "anymal_vlp16_radar_2026-02"]
                         + [f"anymal_depth_{camera}_radar_2026-02" for camera in ("front_upper", "front_lower", "rear_upper", "rear_lower", "left", "right")])

    def test_duplicate_parents_keep_the_chain_or_the_preference(self):
        source, out = self.folder / "dup.bag", self.folder / "dedup.bag"
        write_tf(source, [
            transform("base", "depth_frame", (0, 0.1, 0), (0, 0, 90)),
            transform("depth_frame", "depth_camera", (0, 0, 0), (-90, 0, -90)),
            transform("base", "depth_camera", (0, 0.1, 0), tuple(Rotation.from_euler("z", 90, degrees=True).__mul__(
                Rotation.from_euler("xyz", (-90, 0, -90), degrees=True)).as_euler("xyz", degrees=True))),
            transform("base", "box_base", (0.1, 0, 0.3)), transform("base", "stim320_imu", (0.2, 0, 0.3)),
            transform("box_base", "box_base_model"), transform("stim320_imu", "box_base_model"),
        ])
        with self.assertRaises(ValueError):  # box_base_model: two different poses, no preference
            tf_corrections.apply(source, out, [])
        provenance = tf_corrections.apply(source, out, [], {"box_base_model": "box_base"})
        edges = read_tf(out)
        self.assertEqual(set(edges["depth_camera"]), {"depth_frame"})  # same pose: the longer chain stays
        self.assertEqual(set(edges["box_base_model"]), {"box_base"})
        self.assertIn("depth_camera", provenance["single_parent"])


class ZedTests(unittest.TestCase):
    SIDE = dict(fx=1071.59, fy=1071.52, cx=955.79, cy=552.78,
                disto=[-0.6846, 1.96757, 0.00033, -8e-05, 0.17895, -0.58168, 1.82332, 0.33362, 0, 0, 0, 0])

    def info(self):
        message = CameraInfo(width=1920, height=1080, distortion_model="plumb_bob", D=self.SIDE["disto"][:5])
        message.K = [self.SIDE["fx"], 0, self.SIDE["cx"], 0, self.SIDE["fy"], self.SIDE["cy"], 0, 0, 1]
        message.P = [self.SIDE["fx"], 0, self.SIDE["cx"], -128.4, 0, self.SIDE["fy"], self.SIDE["cy"], 0, 0, 0, 1, 0]
        return message

    def test_camera_info_gets_all_eight_terms_and_no_baseline(self):
        fixed = zed_calibration.corrected(self.info(), self.SIDE)
        self.assertEqual(fixed.distortion_model, "rational_polynomial")
        self.assertEqual(list(fixed.D), self.SIDE["disto"][:8])
        self.assertEqual(fixed.P[3], 0.0)
        wrong = copy.deepcopy(self.SIDE)
        wrong["fx"] += 5
        with self.assertRaises(ValueError):  # a camera_info that is not this recording's raw calibration
            zed_calibration.corrected(self.info(), wrong)

    def test_imu_data_frame_is_found_and_rotated(self):
        import update_imu_intrinsics as intrinsics
        tree = imu_frames.tree_with_zed_aliases([])
        tree.add("box_base", "base", np.eye(4))
        tree.add("zed2i_right", "box_base", np.r_[np.c_[Rotation.from_euler("xyz", [-90, 0, -90], degrees=True).as_matrix(), [0, 0, 0]], [[0, 0, 0, 1]]])
        tree.add("zed2i_imu", "box_base", np.eye(4))
        tree.add("zed2i_left_camera_optical_frame", "zed2i_right", np.diag([-1.0, -1.0, 1.0, 1.0]))
        rng = np.random.default_rng(5)
        t = np.arange(0, 120, 0.005)
        base = np.column_stack([np.convolve(rng.normal(size=len(t)), np.ones(50) / 50, "same") for _ in range(3)])
        native = tree.transform("zed2i_left_camera_optical_frame", "base")[:3, :3]
        fitted, lag, correlation = imu_frames.fit_axes(t, base @ native.T, t, base)
        frame, deviation = imu_frames.matching_frame(tree, fitted)
        self.assertEqual(frame, "zed2i_left_camera_optical_frame")
        self.assertLess(deviation, 0.5)
        R = tree.transform("zed2i_imu", frame)[:3, :3]
        msg = Imu()
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = native @ [0, 0, 1.0]  # yaw about base z
        msg.angular_velocity_covariance = [1e-6, 0, 0, 0, 1e-6, 0, 0, 0, 1e-6]
        msg.linear_acceleration_covariance = msg.angular_velocity_covariance
        msg.orientation_covariance = [-1] + [0] * 8
        out = intrinsics.rotate(msg, R)
        np.testing.assert_allclose([out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z], [0, 0, 1.0], atol=1e-9)
        self.assertEqual(out.header.frame_id, "zed2i_imu")


class ZedMountedReplayTests(unittest.TestCase):
    LEFT = dict(fx=1071.59, fy=1071.52, cx=955.79, cy=552.78, disto=[-0.68, 1.97, 0.0003, -8e-05, 0.18, -0.58, 1.82, 0.33, 0, 0, 0, 0])
    RIGHT = dict(fx=1070.79, fy=1071.06, cx=956.55, cy=552.33, disto=[-1.61, 2.98, -1e-05, -0.0001, 0.047, -1.53, 2.82, 0.22, 0, 0, 0, 0])

    def info(self, side, frame):
        message = CameraInfo(width=1920, height=1080, distortion_model="plumb_bob", D=side["disto"][:5])
        message.header.frame_id = frame
        message.K = [side["fx"], 0, side["cx"], 0, side["fy"], side["cy"], 0, 0, 1]
        message.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        message.P = [side["fx"], 0, side["cx"], -128.4, 0, side["fy"], side["cy"], 0, 0, 0, 1, 0]
        return message

    def bags(self, swapped=False):
        from sensor_msgs.msg import CompressedImage
        folder = Path(tempfile.mkdtemp())
        images, depth = folder / "x_images.bag", folder / "x_depth.bag"
        # flipped replay: the physical left camera is on the public "right" topics (unless the test swaps them)
        right_side, left_side = (self.RIGHT, self.LEFT) if swapped else (self.LEFT, self.RIGHT)
        with rosbag.Bag(str(images), "w") as bag:
            for prefix, side in (("/boxi/zed2i/right", right_side), ("/boxi/zed2i/left", left_side)):
                bag.write(prefix + "/camera_info", self.info(side, "zed2i_whatever"), rospy.Time(100))
                image = CompressedImage(format="bgr8; jpeg compressed bgr8", data=b"\xff\xd8")
                image.header.frame_id = "zed2i_whatever"
                bag.write(prefix + "/image_raw/compressed", image, rospy.Time(100))
        with rosbag.Bag(str(depth), "w") as bag:
            rect = CameraInfo(width=1920, height=1080, distortion_model="plumb_bob", D=[0.0] * 5)
            rect.K, rect.R = [1052.8, 0, 956.3, 0, 1052.8, 554.0, 0, 0, 1], [1, 0, 0, 0, 1, 0, 0, 0, 1]
            rect.P = [1052.8, 0, 956.3, 0, 0, 1052.8, 554.0, 0, 0, 0, 1, 0]
            bag.write("/boxi/zed2i/depth/camera_info", rect, rospy.Time(100))
            bag.write("/boxi/zed2i/depth/image_raw/compressed", CompressedImage(format="16UC1_compressed_png", data=b"\x89PNG"), rospy.Time(100))
        return images, depth

    def test_public_frames_and_sdk_calibration_rotated_with_the_pixels(self):
        images, depth = self.bags()
        counts = zed_calibration.mount_replay(images, depth, dict(left=self.LEFT, right=self.RIGHT, serial=1))
        self.assertEqual(counts, dict(images=2, camera_info=2, depth=2))
        found = {}
        with rosbag.Bag(str(images)) as bag:
            for topic, message, _ in bag.read_messages():
                found[topic] = message
        right = found["/boxi/zed2i/right/camera_info"]
        self.assertEqual(right.header.frame_id, "zed2i_right")
        self.assertEqual(right.distortion_model, "rational_polynomial")
        self.assertAlmostEqual(right.K[2], 1919 - self.LEFT["cx"])  # physical left camera, rotated 180°
        self.assertAlmostEqual(right.D[2], -self.LEFT["disto"][2])  # tangential terms change sign
        self.assertEqual(right.P[3], 0.0)
        self.assertEqual(found["/boxi/zed2i/left/image_raw/compressed"].header.frame_id, "zed2i_left")
        with rosbag.Bag(str(depth)) as bag:
            frames = {topic: message.header.frame_id for topic, message, _ in bag.read_messages() if hasattr(message, "header")}
        self.assertEqual(frames["/boxi/zed2i/depth/image_raw/compressed"], "zed2i_right")
        self.assertEqual(frames["/boxi/zed2i/depth/camera_info"], "zed2i_right")

    def test_swapped_left_right_association_is_refused(self):
        images, depth = self.bags(swapped=True)
        with self.assertRaises(ValueError):
            zed_calibration.mount_replay(images, depth, dict(left=self.LEFT, right=self.RIGHT, serial=1))


class AdisScaleTests(unittest.TestCase):
    def bag(self, step_gyro, step_accel):
        path = Path(tempfile.mkdtemp()) / "adis.bag"
        rng = np.random.default_rng(6)
        with rosbag.Bag(str(path), "w") as bag:
            for i in range(500):
                msg = Imu()
                msg.header.stamp = rospy.Time(100 + i * 0.005)
                g = rng.integers(-2 ** 26, 2 ** 26, 3) * step_gyro
                a = rng.integers(-2 ** 28, 2 ** 28, 3) * step_accel
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = g
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = a
                bag.write("/gt_box/adis16475_node/imu", msg, msg.header.stamp)
        return str(path)

    def test_truncated_grid_gets_the_exact_scale_and_fixed_data_none(self):
        import update_imu_intrinsics as intrinsics
        factors = intrinsics.adis_scale_factors(self.bag(6e-9, 3.7e-8), "/gt_box/adis16475_node/imu")
        self.assertAlmostEqual(factors["angular_velocity"], 1.10965, places=4)
        self.assertAlmostEqual(factors["linear_acceleration"], 1.01106, places=4)
        exact = intrinsics.adis_scale_factors(self.bag(np.pi / 180 / (40 * 65536), 9.80665 * 0.25e-3 / 65536), "/gt_box/adis16475_node/imu")
        self.assertEqual(exact, {"angular_velocity": 1.0, "linear_acceleration": 1.0})


class DepthExtrinsicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(SCRIPTS / "inspection"))
        import estimate_depth_extrinsics
        cls.tool = estimate_depth_extrinsics

    def test_measured_tilt_as_a_correction_levels_the_floor(self):
        rng = np.random.default_rng(3)
        floor = np.column_stack([rng.uniform(0.5, 3.0, 3000), rng.uniform(-1.0, 1.0, 3000), np.full(3000, -0.55)])
        seen = Rotation.from_euler("xyz", (0.8, -1.2, 0.0), degrees=True).apply(floor)  # camera mounted tilted
        reference = np.array([0.0, 0.0, -0.55])
        roll, pitch = self.tool.tilt(self.tool.floor_plane(seen, reference), reference)
        # applied as tf_corrections does for a child of base: R_correction @ R_old
        corrected = Rotation.from_euler("xyz", (roll, pitch, 0.0), degrees=True).apply(seen)
        a, b, _ = self.tool.plane(corrected)
        self.assertLess(np.degrees(np.hypot(np.arctan(a), np.arctan(b))), 0.02)

    def test_pooling_proposes_only_consistent_large_tilts(self):
        rng = np.random.default_rng(4)
        rows = []
        for k in range(8):
            livox = dict(frames=200, roll=rng.normal(0, 0.3), pitch=rng.normal(0, 0.3))
            cameras = {}
            for camera, offset, noise in (("rear_upper", (2.8, 1.3), 0.1), ("front_lower", (0.2, 0.1), 0.1), ("left", (0.8, 1.8), 1.5)):
                cameras[camera] = dict(frames=300, roll=livox["roll"] + offset[0] + rng.normal(0, noise),
                                       pitch=livox["pitch"] + offset[1] + rng.normal(0, 0.1))
            rows.append(dict(mission=f"m{k}", start=f"2026-02-0{5 + k % 2}T10:00:00+00:00", cameras=cameras, livox=livox))
        pooled = self.tool.pool(rows)
        self.assertTrue(pooled["rear_upper"]["propose"])
        self.assertAlmostEqual(pooled["rear_upper"]["roll"], 2.8, delta=0.15)
        self.assertIn("below", pooled["front_lower"]["why_not"])
        self.assertIn("disagree", pooled["left"]["why_not"])
        (entry,) = self.tool.corrections(pooled, rows, "radar_2026-02")
        self.assertEqual(entry["children"], ["depth_camera_rear_upper", "depth_camera_rear_upper_camera"])
        self.assertEqual((entry["valid_from"], entry["valid_until"]), ("2026-02-05T00:00:00+00:00", "2026-02-06T23:59:59+00:00"))


class VelodyneTests(unittest.TestCase):
    def test_one_point_lands_where_the_driver_puts_it(self):
        data = bytearray(1206)
        for block in range(12):
            base = block * 100
            data[base:base + 2] = b"\xff\xee"
            azimuth = (9000 + block * 40) % 36000  # 90.00 deg + 0.4 deg per block
            data[base + 2:base + 4] = azimuth.to_bytes(2, "little")
        data[4 + 3 * 1:4 + 3 * 1 + 2] = (5000).to_bytes(2, "little")  # block 0, firing 0, laser 1 (+1 deg): 10 m
        data[1205] = 0x22
        xyz, ring, time = decode_packet(bytes(data), 100.0)
        self.assertEqual(len(xyz), 1)
        azimuth = np.radians(90.0 + 0.4 * (1 * 2.304) / (2 * 55.296))
        horizontal = 10.0 * np.cos(np.radians(1.0))
        np.testing.assert_allclose(xyz[0], [horizontal * np.cos(azimuth), -horizontal * np.sin(azimuth), 10.0 * np.sin(np.radians(1.0))], atol=1e-6)
        self.assertLess(time[0], 100.0)


if __name__ == "__main__":
    unittest.main()
