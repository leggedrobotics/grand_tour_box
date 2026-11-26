"""Inspection stages: the geometry and signal pieces their verdicts rest on (synthetic data, no bags)."""
import sys
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

SCRIPTS = Path(__file__).resolve().parents[1] / "python/box_auto/scripts/inspection"
sys.path.insert(0, str(SCRIPTS))

from box_auto.utils import inspection as ins  # noqa: E402
import imu_agreement  # noqa: E402
import lidar_camera_overlay  # noqa: E402
import lidar_on_camera  # noqa: E402
import radar_check  # noqa: E402
import run_all  # noqa: E402
import trajectory_agreement  # noqa: E402


class StaticTreeTests(unittest.TestCase):
    def tree(self):
        tree = ins.StaticTree([])
        tree.add("box_base", "base", ins.matrix([0.1, 0, 0.5], Rotation.from_euler("z", 90, degrees=True).as_quat()))
        tree.add("imu", "box_base", ins.matrix([0, 0.2, 0], Rotation.from_euler("x", 180, degrees=True).as_quat()))
        tree.add("lidar", "box_base", ins.matrix([0, 0, 0.3], [0, 0, 0, 1]))
        return tree

    def test_transform_maps_source_points_into_target(self):
        tree = self.tree()
        point = ins.apply(tree.transform("base", "imu"), np.array([[0.0, 0.0, 0.0]]))[0]
        np.testing.assert_allclose(point, [0.1 - 0.2, 0.0, 0.5], atol=1e-12)  # box_base y (0.2) is base -x after Rz(90)
        round_trip = tree.transform("imu", "lidar") @ tree.transform("lidar", "imu")
        np.testing.assert_allclose(round_trip, np.eye(4), atol=1e-12)

    def test_unknown_frames_and_conflicts_are_reported(self):
        tree = self.tree()
        with self.assertRaises(KeyError):
            tree.transform("base", "nowhere")
        tree.conflicts = [dict(child="x", parents=["a", "b"], bag="t.bag"), dict(child="x", parents=["b", "a"], bag="t.bag")]
        self.assertEqual(tree.unique_conflicts(), [dict(child="x", parents=["a", "b"], bag="t.bag")])


class SignalTests(unittest.TestCase):
    def test_imu_lag_is_positive_when_stamps_are_late(self):
        t = np.arange(0, 60, 1 / imu_agreement.RATE)
        rng = np.random.default_rng(1)
        reference = np.column_stack([np.convolve(rng.normal(size=len(t)), np.ones(40) / 40, "same") for _ in range(3)])
        late = np.column_stack([np.interp(t - 0.012, t, reference[:, k]) for k in range(3)])  # sample at t shows t-12 ms
        lag, correlation = imu_agreement.lag_seconds(reference, late)
        self.assertAlmostEqual(lag, 0.012, delta=0.001)
        self.assertGreater(correlation, 0.95)

    def test_fitted_rotation_and_axis_angle(self):
        rng = np.random.default_rng(2)
        reference = rng.normal(size=(2000, 3))
        R = Rotation.from_euler("xyz", [90, 0, 10], degrees=True).as_matrix()
        fitted = imu_agreement.fit_rotation(reference, reference @ R.T)
        self.assertLess(imu_agreement.angle(fitted, R), 1e-6)

    def test_yaw_fit_recovers_rotation_and_translation(self):
        rng = np.random.default_rng(3)
        source = rng.uniform(-20, 20, size=(500, 3))
        R = Rotation.from_euler("z", 37, degrees=True).as_matrix()
        target = source @ R.T + [5, -2, 1]
        fitted, t = trajectory_agreement.fit_yaw(source, target)
        np.testing.assert_allclose(source @ fitted.T + t, target, atol=1e-9)

    def test_peak_needs_an_interior_maximum(self):
        offsets = np.linspace(-2, 2, 41)
        best, sharp = lidar_camera_overlay.peak(np.exp(-((offsets - 0.42) / 0.5) ** 2) + 0.1, offsets)
        self.assertAlmostEqual(best, 0.42, delta=0.03)
        self.assertGreater(sharp, 0.5)
        self.assertEqual(lidar_camera_overlay.peak(offsets + 3, offsets)[1], 0.0)  # rising to the edge: no optimum

    def test_floor_tilt_on_a_curved_floor_with_different_coverage(self):
        # tunnel-like floor rising to the sides; the second lidar sees only part of it and is rolled by 0.3°
        rng = np.random.default_rng(1)
        xy = rng.uniform([-10, -6], [10, 6], size=(15000, 2))
        floor = np.column_stack([xy, -0.6 + 0.03 * xy[:, 1] ** 2])
        reference = floor[np.abs(floor[:, 1]) < 5.5]
        moving = floor[(floor[:, 1] > -3) & (floor[:, 0] > 0)] @ Rotation.from_euler("x", 0.3, degrees=True).as_matrix().T
        roll, pitch, dz = ins.floor_tilt(moving, reference)
        self.assertAlmostEqual(roll, -0.3, delta=0.05)  # the correction that levels `moving`
        self.assertAlmostEqual(pitch, 0.0, delta=0.05)
        normal = lambda p: np.linalg.svd(p - p.mean(0))[2][2]
        planes = np.degrees(np.arccos(abs(normal(reference[reference[:, 2] < -0.3]) @ normal(moving[moving[:, 2] < -0.3]))))
        self.assertGreater(abs(planes - 0.3), 2 * abs(roll + 0.3))  # two plane normals: off by more

    def test_moments_follow_the_path_not_the_clock(self):
        # 100 s standing (prism check), 100 s walking 1 m/s, 100 s standing at the start point again
        t = np.arange(0.0, 300.0, 0.01)
        x = np.clip(t - 100.0, 0.0, 100.0)
        motion = ins.Trajectory(t, np.column_stack([x, 0 * t, 0 * t]), Rotation.identity(len(t)))
        moments = lidar_camera_overlay.spread_moments(0.0, 300.0, motion, 24)
        standing = np.sum((moments < 99.0) | (moments > 201.0))
        self.assertLessEqual(standing, 2)  # a standstill is one view, not a third of the moments each
        still = ins.Trajectory(t, np.zeros((len(t), 3)), Rotation.identity(len(t)))
        np.testing.assert_allclose(lidar_camera_overlay.spread_moments(0.0, 300.0, still, 4), [0, 100, 200, 300])


class StaticPrismTests(unittest.TestCase):
    def test_start_and_end_static_prism_split_from_the_robot(self):
        t = np.arange(0, 100, 0.05)
        robot = np.column_stack([np.cos(t / 10) * 10, np.sin(t / 10) * 10, np.zeros_like(t)])
        prism_ie = ins.Trajectory(t, robot, None)
        measured = robot.copy()
        static = np.array([6.0, 1.0, 0.5])
        measured[t < 10] = static + 1e-5 * np.random.default_rng(4).normal(size=((t < 10).sum(), 3))
        measured[t > 90] = static + [0.0002, 0, 0]
        measured[1000] += [3, 0, 0]  # one reflection in the middle
        trajectory = ins.Trajectory(t, measured, None)
        result = trajectory_agreement.static_prism_check(trajectory, prism_ie, 0.0, np.eye(3), np.zeros(3), 0.0)
        sides = result["static_prism"]
        self.assertTrue(sides["start"]["static"] and sides["end"]["static"])
        self.assertAlmostEqual(sides["shift_mm"], 0.2, delta=0.05)
        self.assertAlmostEqual(result["outlier_pct"], 100 / ((t >= 10) & (t <= 90)).sum(), delta=0.01)


class RadarAndDepthTests(unittest.TestCase):
    def test_radar_velocity_from_static_points_ignores_moving_ones(self):
        rng = np.random.default_rng(1)
        v = np.array([0.9, -0.1, -0.15])
        xyz = rng.uniform([1, -2, -0.5], [4, 2, 1], size=(30, 3))
        u = xyz / np.linalg.norm(xyz, axis=1, keepdims=True)
        doppler = -u @ v + rng.normal(0, 0.01, 30)
        doppler[:5] += 0.8  # a walking person
        np.testing.assert_allclose(radar_check.radar_velocity(xyz, doppler, rng), v, atol=0.02)
        self.assertIsNone(radar_check.radar_velocity(xyz[:4], doppler[:4], rng))

    def test_overview_lines_for_ins_and_radar(self):
        radar = dict(verdict="FAIL", time_offset_ms=-120.0, rotation_deg=9.1, rotation_rpy_deg=[-0.6, -9.0, 1.0], scale=0.968)
        lines = run_all.findings("radar", radar)
        self.assertIn("radar stamps 120 ms after the motion they measure (after the radar_time correction)", lines)
        self.assertEqual(len(lines), 1)  # rotation and scale are the radar's elevation estimates: not reported as findings
        self.assertEqual(run_all.findings("ins", dict(verdict="OK")), [])
        self.assertEqual(run_all.findings("radar", dict(verdict="N/A", why="no radar bag")), ["no radar bag"])

    def test_depth_points_and_overview_line_for_a_tilted_depth_camera(self):
        class Message:
            height, width, step = 4, 6, 12
        depth = np.full((4, 6), 2000, np.uint16)
        depth[0, 0] = 0  # no depth
        Message.data = depth.tobytes()
        K = np.array([[100.0, 0, 2.0], [0, 100.0, 1.0], [0, 0, 1]])
        points = lidar_camera_overlay.depth_points(Message, K, step=1)
        self.assertEqual(len(points), 23)
        np.testing.assert_allclose(points[:, 2], 2.0)
        np.testing.assert_allclose(points[0], [(1 - 2.0) / 100 * 2, -1.0 / 100 * 2, 2.0])  # row 0, column 1
        report = dict(depth_vs_hesai=dict(depth_rear_upper=dict(verdict="FAIL", why="floor tilt 3.3° (roll +2.9°, pitch +1.6°, height -0.1 cm)"),
                                          depth_left=dict(verdict="N/A", why="its floor is closer than the Hesai's nearest floor returns")))
        self.assertEqual(run_all.findings("lidar_camera", report), ["depth_rear_upper vs Hesai floor: floor tilt 3.3° (roll +2.9°, pitch +1.6°, height -0.1 cm)"])


class LidarOnCameraTests(unittest.TestCase):
    def test_moments_by_motion(self):
        # 20 s standing, 20 s walking straight at 0.8 m/s, 10 s turning on the spot at 30°/s, 10 s standing
        t = np.arange(0.0, 60.0, 0.01)
        x = 0.8 * np.clip(t - 20.0, 0.0, 20.0)
        yaw = np.radians(30.0) * np.clip(t - 40.0, 0.0, 10.0)
        motion = ins.Trajectory(t, np.column_stack([x, 0 * t, 0 * t]), Rotation.from_euler("z", yaw))
        grid, speed, rate = lidar_on_camera.motion_profile(motion, 1.0, 59.0)
        self.assertAlmostEqual(float(np.interp(30.0, grid, speed)), 0.8, places=3)
        self.assertAlmostEqual(float(np.interp(45.0, grid, rate)), 30.0, places=1)
        moments = lidar_on_camera.candidate_moments(grid, speed, rate)
        self.assertTrue(moments["standing"] and all(m < 19.0 or m > 51.0 for m in moments["standing"]))
        self.assertTrue(moments["walking"] and all(21.0 < m < 39.0 for m in moments["walking"]))
        self.assertTrue(moments["turning"] and all(40.0 < m < 50.0 for m in moments["turning"]))
        for times in moments.values():
            self.assertTrue(np.all(np.diff(times) >= lidar_on_camera.SPACING - 1e-9))
        self.assertEqual(lidar_on_camera.candidate_moments(np.zeros(0), np.zeros(0), np.zeros(0)), dict(standing=[], walking=[], turning=[]))

    def test_point_times_in_seconds_from_every_lidar_format(self):
        import rospy
        from sensor_msgs import point_cloud2
        from sensor_msgs.msg import PointField
        from std_msgs.msg import Header
        stamp = 1770392417.5

        def cloud(name, datatype, values):
            fields = [PointField("x", 0, PointField.FLOAT32, 1), PointField("y", 4, PointField.FLOAT32, 1),
                      PointField("z", 8, PointField.FLOAT32, 1), PointField("ring", 12, PointField.UINT16, 1),
                      PointField(name, 14, datatype, 1)]
            message = point_cloud2.create_cloud(Header(stamp=rospy.Time.from_sec(stamp), frame_id="lidar"), fields,
                                                [(5.0, 0.1 * i, 0.0, 0, v) for i, v in enumerate(values)])
            return lidar_on_camera.read_cloud(message)
        absolute = cloud("timestamp", PointField.FLOAT64, [stamp + 0.01, stamp + 0.05])
        nanoseconds = cloud("timestamp", PointField.FLOAT64, [(stamp + 0.01) * 1e9, (stamp + 0.05) * 1e9])
        relative = cloud("time", PointField.FLOAT32, [0.01, 0.05])
        for result in (absolute, nanoseconds, relative):
            np.testing.assert_allclose(result["times"] - stamp, [0.01, 0.05], atol=2e-4)

    def test_sweep_seam_where_neighbours_were_captured_a_sweep_apart(self):
        u = np.tile(np.arange(0.0, 200.0, 2.0), 4)
        line = np.repeat(np.arange(4), 100)
        times = np.where(u < 120.0, 0.05 + u / 4000.0, u / 4000.0 - 0.05)  # the sweep ends at u = 120 and starts again
        pixels = np.column_stack([u, 10.0 * line + 5.0])
        inside = np.ones(len(u), bool)
        seam, apart = lidar_on_camera.sweep_seam(pixels, inside, dict(line=line, times=times))
        self.assertEqual(len(seam), 4)
        np.testing.assert_allclose([point[0] for point in seam], 119.0)
        self.assertAlmostEqual(apart, 100.0, places=0)
        self.assertEqual(lidar_on_camera.sweep_seam(pixels, inside, dict(line=line, times=u / 4000.0)), (None, None))

    def test_deskew_and_time_move_sizes_in_pixels(self):
        # Camera, base and lidar share one frame (z forward); the robot turns about the image's vertical axis at 1 rad/s.
        info = type("Info", (), dict(K=[100.0, 0, 50.0, 0, 100.0, 50.0, 0, 0, 1], D=[0.0] * 5, distortion_model="plumb_bob", width=100, height=100))
        camera = lidar_camera_overlay.Camera("test", info, "camera", False)
        t = np.arange(0.0, 2.0, 0.001)
        motion = ins.Trajectory(t, np.zeros((len(t), 3)), Rotation.from_euler("y", 1.0 * t))
        xyz = np.column_stack([np.linspace(-0.5, 0.5, 21), np.zeros(21), np.full(21, 10.0)])
        cloud = dict(xyz=xyz, line=np.zeros(21, int), weights=np.zeros(21), times=np.full(21, 1.05), frame="lidar", stamp=1.0)
        numbers, pixels, distance, captured = lidar_on_camera.project_example(camera, np.eye(4), np.eye(4), cloud, 1.0, motion, True, False)
        self.assertEqual(numbers["points"], 21)
        np.testing.assert_allclose(captured, 0.05)
        self.assertEqual(numbers["sweep_ms"], [50.0, 50.0])
        self.assertAlmostEqual(numbers["deskew_px"]["median"], 5.0, delta=0.3)  # 100 px focal × 1 rad/s × 50 ms
        self.assertEqual(numbers["captured_ms"], [50.0, 50.0])
        self.assertEqual(numbers["time_move_px"]["max"], 0.0)  # the image is at the cloud's time
        numbers, _, _, _ = lidar_on_camera.project_example(camera, np.eye(4), np.eye(4), cloud, 1.016, motion, True, False)
        self.assertAlmostEqual(numbers["time_move_px"]["median"], 1.6, delta=0.15)  # 16 ms later
        self.assertEqual(numbers["cloud_dt_ms"], -16.0)
        np.testing.assert_allclose(distance[10], 10.0)
        untimed = lidar_on_camera.project_example(camera, np.eye(4), np.eye(4), dict(cloud, times=None), 1.0, motion, True, True)
        self.assertTrue(untimed[3] is None and "sweep_ms" not in untimed[0])

    def test_points_coloured_by_capture_time_in_the_sweep(self):
        # The Livox's sweep runs 30-126 ms after its stamp: cyan at its start, magenta at its end, a straight blend between.
        colours = lidar_on_camera.sweep_colours(np.array([0.030, 0.078, 0.126, 0.0, 0.2]), [30.0, 126.0])
        np.testing.assert_array_equal(colours, [[0, 255, 255], [128, 128, 255], [255, 0, 255], [0, 255, 255], [255, 0, 255]])
        np.testing.assert_array_equal(lidar_on_camera.sweep_colours(np.array([0.05]), [50.0, 50.0]), [[0, 255, 255]])  # no span
        # Drawn with the given colours, near points on top: the far magenta point is hidden under the near cyan one.
        layer = np.zeros((20, 40, 4), np.uint8)
        pixels = np.array([[10.0, 10.0], [10.0, 10.0], [30.0, 10.0]])
        lidar_on_camera.draw(layer, pixels, np.array([5.0, 20.0, 20.0]), 1.5,
                             rgb=np.array([[0, 255, 255], [255, 0, 255], [255, 0, 255]], np.uint8))
        np.testing.assert_array_equal(layer[10, 10], [255, 255, 0, 255])  # BGRA: cyan
        np.testing.assert_array_equal(layer[10, 30], [255, 0, 255, 255])  # magenta
        self.assertEqual(int(layer[2, 20, 3]), 0)  # transparent elsewhere

    def test_overview_line_for_the_examples(self):
        report = dict(verdict="N/A", examples=[dict(camera="hdr_front"), dict(camera="hdr_front"), dict(camera="hdr_left")],
                      motions=["standing", "turning"], notes=["no walking moment (never ≥ 0.3 m/s straight for 1 s)"])
        self.assertEqual(run_all.findings("lidar_on_camera", report), [
            "for eyes: 3 examples on 2 cameras (standing, turning), full size in the explorer's Lidar on camera view",
            "no walking moment (never ≥ 0.3 m/s straight for 1 s)"])
        self.assertEqual(run_all.findings("lidar_on_camera", dict(verdict="N/A", why="no deskewed lidar cloud")), ["no deskewed lidar cloud"])


if __name__ == "__main__":
    unittest.main()


class SideBySideTests(unittest.TestCase):
    """run_all runs the checks side by side, each in its own process: a FAIL verdict (exit 1) is an answer, an exception
    (a missing input it exits on included) is a crash named as before, and every check runs although one crashed."""

    def test_checks_in_their_own_processes(self):
        import tempfile
        import types
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            (folder / "fails_check.py").write_text("import sys\ndef main():\n    print('verdict FAIL', sys.argv)\n    return 1\n")
            (folder / "crash_check.py").write_text("def main():\n    raise ValueError('boom')\n")
            (folder / "exits_check.py").write_text("def main():\n    raise SystemExit('no deskewed cloud')\n")
            (folder / "killed_check.py").write_text("import os, signal\ndef main():\n    os.kill(os.getpid(), signal.SIGKILL)\n")
            checks = [(name, name, types.SimpleNamespace(__name__=name + "_check"), name + ".json")
                      for name in ("fails", "crash", "exits", "killed")]
            with patch.object(run_all, "HERE", folder):
                outcome = run_all.run_checks(checks, folder / "inspection")
        self.assertEqual(outcome, {"fails": None, "crash": ("ValueError", "boom"), "exits": ("SystemExit", "no deskewed cloud"),
                                   "killed": ("ExitCode", "ended with exit -9")})
