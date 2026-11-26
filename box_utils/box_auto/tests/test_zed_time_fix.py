"""ZED clock-mapping correction of replayed SVO2 bags: synthetic bags only."""
import json
from pathlib import Path
import tempfile
import unittest

import rosbag
import rospy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

from box_auto.scripts.camera.zed2i import frame_correction, replay_svo, shift_stamps, time_fix_offset, video_time

T = 1770392300 * 1_000_000_000


def svo2(path, frames):
    """Minimal SVO2 (MCAP): per-frame integrated_sensors records holding the attached IMU time at byte 16."""
    import base64
    import struct
    from mcap.writer import Writer

    with open(path, 'wb') as stream:
        writer = Writer(stream)
        writer.start(profile='', library='test')
        schema = writer.register_schema('sensors', 'jsonschema', b'{}')
        channel = writer.register_channel('Camera_SN1/integrated_sensors', 'json', schema)
        for frame, imu in frames:
            data = base64.b64encode(bytes(16) + struct.pack('<Q', imu) + bytes(16)).decode()
            writer.add_message(channel, log_time=frame, data=json.dumps(dict(data=data)).encode(), publish_time=frame)
        writer.finish()
    return path


class ZedTimeFixTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def test_header_tf_and_record_times_move_by_the_offset(self):
        path = self.root / 'x_jetson_zed2i_images.bag'
        with rosbag.Bag(str(path), 'w') as bag:
            imu = Imu()
            imu.header.stamp = rospy.Time(*divmod(T, 10 ** 9))
            bag.write('/boxi/zed2i/imu', imu, imu.header.stamp)
            tf = TFMessage(transforms=[TransformStamped()])
            tf.transforms[0].header.stamp = imu.header.stamp
            bag.write('/tf', tf, imu.header.stamp)
        shift_stamps(path, -1_429_177_131)
        with rosbag.Bag(str(path), 'r') as bag:
            (_, a, ta), (_, b, tb) = list(bag.read_messages())
        expected = T - 1_429_177_131
        self.assertEqual((a.header.stamp.to_nsec(), ta.to_nsec()), (expected, expected))
        self.assertEqual((b.transforms[0].header.stamp.to_nsec(), tb.to_nsec()), (expected, expected))

    def test_correction_table_moves_each_stamp_by_its_own_offset(self):
        base = 1_441_963_274 * 10 ** 9
        report = self.root / 'zed_time_fix.json'
        report.write_text(json.dumps(dict(offset_s=base / 1e9, correction_table_ns=[
            [T, base + 20_000_000], [T + 10 ** 9, base], [T + 2 * 10 ** 9, base - 4_000_000]])))
        offset = time_fix_offset(report)
        self.assertEqual(offset(T + 500_000_000), base + 10_000_000)
        self.assertEqual(offset(T - 10 ** 9), base + 20_000_000)  # ends held
        self.assertEqual(offset(T + 5 * 10 ** 9), base - 4_000_000)
        path = self.root / 'x_jetson_zed2i_images.bag'
        with rosbag.Bag(str(path), 'w') as bag:
            for k in (0, 1, 2):
                imu = Imu()
                imu.header.stamp = rospy.Time(*divmod(T + k * 500_000_000, 10 ** 9))
                bag.write('/boxi/zed2i/imu', imu, imu.header.stamp)
        shift_stamps(path, offset)
        with rosbag.Bag(str(path), 'r') as bag:
            stamps = [(m.header.stamp.to_nsec(), t.to_nsec()) for _, m, t in bag.read_messages()]
        expected = [T + base + 20_000_000, T + 500_000_000 + base + 10_000_000, T + 10 ** 9 + base]
        self.assertEqual(stamps, [(e, e) for e in expected])
        report.write_text(json.dumps(dict(offset_s=0.0, correction_table_ns=[[T, 0], [T, 1]])))
        with self.assertRaises(ValueError):
            time_fix_offset(report)

    def test_frames_go_to_their_imu_time_plus_offset(self):
        offset = -1_429_000_000
        # usual recording: frame times equal the attached IMU time plus the IMU offset up to a little per-frame
        # jitter -> every frame moves by the same small constant, keeping its own spacing
        jitter = [0, 2_500_000, -1_000_000, 2_000_000, -2_500_000]
        good = svo2(self.root / 'good.svo2', [(T + k * 67_000_000, T + k * 67_000_000 - offset + 1_000_000 + j)
                                              for k, j in enumerate(jitter)])
        correction = frame_correction(good, offset)
        self.assertEqual({correction(T + k * 67_000_000) for k in range(5)}, {1_000_000})
        # broken recording: frame times trail the capture at a wrong rate; 1980 IMU clock and a table offset
        base = 1_441_963_274 * 10 ** 9
        imu = [315965624 * 10 ** 9 + k * 68_000_000 for k in range(100)]
        frames = [imu[k] + 36 * 10 ** 9 + k * 3_000_000 for k in range(100)]  # 71 ms apart, trailing more and more
        table = lambda stamp: base + (stamp - imu[0]) // 1000
        correction = frame_correction(svo2(self.root / 'broken.svo2', list(zip(frames, imu))), table)
        self.assertEqual([f + correction(f) for f in frames], [i + table(i) for i in imu])
        between = (frames[1] + frames[2]) // 2  # no frame time: interpolated between its neighbours
        self.assertTrue(frames[1] + correction(frames[1]) < between + correction(between) < frames[2] + correction(frames[2]))

    def test_video_time_table_gives_each_recording_its_fix_and_delay(self):
        (self.root / 'a').mkdir()
        (self.root / 'a' / 'zed_time_fix.json').write_text(json.dumps(dict(offset_s=-1.429177131)))
        table = self.root / 'ZED_VIDEO_TIME.json'
        table.write_text(json.dumps(dict(recordings={
            'x/a/a_jetson_zed2i.svo2': dict(time_fix='a/zed_time_fix.json', frame_delay_s=0.0415),
            'x/b/b_jetson_zed2i.svo2': dict(time_fix=None, frame_delay_s=-0.0115),
            'x/c/c_jetson_zed2i.svo2': dict(time_fix=None, imu_offset_s=-2.717, frame_delay_s=0.0)})))
        self.assertEqual(video_time(table, Path('/work/a_jetson_zed2i.svo2')), (-1_429_177_131, 41_500_000))
        self.assertEqual(video_time(table, 'b_jetson_zed2i.svo2'), (0, -11_500_000))
        self.assertEqual(video_time(table, 'c_jetson_zed2i.svo2'), (-2_717_000_000, 0))
        with self.assertRaises(ValueError):
            video_time(table, 'd_jetson_zed2i.svo2')

    def test_broken_frame_times_are_never_replayed_uncorrected(self):
        imu = [T + k * 68_000_000 for k in range(200)]
        broken = svo2(self.root / 'x_jetson_zed2i.svo2', [(i + 36 * 10 ** 9 + k * 3_000_000, i) for k, i in enumerate(imu)])
        with self.assertRaisesRegex(ValueError, '--video-time'):
            replay_svo(broken, self.root / 'out')
        self.assertFalse(any((self.root / 'out').glob('*.bag')))

    def test_offset_comes_from_the_fix_report_and_is_checked(self):
        report = self.root / 'zed_time_fix.json'
        report.write_text(json.dumps(dict(offset_s=-1.429177131)))
        self.assertEqual(time_fix_offset(report), -1_429_177_131)
        report.write_text(json.dumps(dict(offset_s=float('nan'))))
        with self.assertRaises(ValueError):
            time_fix_offset(report)


if __name__ == '__main__':
    unittest.main()
