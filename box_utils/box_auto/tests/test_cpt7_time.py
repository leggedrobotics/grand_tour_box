"""Clock-domain regression fixtures with real ROS bag I/O and physical sample identity."""

from datetime import datetime, timezone
import io
import json
import sys
from unittest.mock import patch

import rosbag
import rospy
from novatel_oem7_msgs.msg import TIME, CORRIMU
from sensor_msgs.msg import Imu

from test_dataset_reliability import TemporaryCase, PACKAGE, load_script

sys.path.insert(0, str(PACKAGE / "python"))
from box_auto.utils.cpt7_time import find_reference_bags, resolve_time_convention, validate_raw_imu_reference


def recording(directory, *, indoor=False, legacy_shift=0, host_shift=0, transition=False, calendar_error=0, unlocked=0,
              unlocked_gps_error=0):
    """Ten seconds; receiver time can have the legacy -36 s startup error.

    TIME arrives 240 ms late indoors; raw IMU 4 ms late with occasional 60 ms
    latency. Correct conversion preserves those delays instead of fitting them.
    unlocked: the first samples whose TIME reports a not-yet-valid clock model (outdoor), their receiver time off by
    unlocked_gps_error seconds.
    """
    bag_path = directory / "mission_nuc_cpt7.bag"
    ascii_path = directory / "mission_RAWIMUSX.ASCII"
    week, sow = 2404, 472200
    utc = 315964800 + week * 604800 + sow - 18
    lines = []
    with rosbag.Bag(str(bag_path), "w") as bag:
        for i in range(1000):
            delta = legacy_shift if not transition or i < 500 else 0
            gps_sow = sow + i / 100 - delta + (unlocked_gps_error if i < unlocked else 0)
            host = utc + i / 100 + host_shift
            corr = CORRIMU()
            corr.header.stamp = rospy.Time.from_sec(host + (0.225 if indoor else 0.003))
            corr.nov_header.gps_week_number = week
            corr.nov_header.gps_week_milliseconds = round(gps_sow * 1000)
            bag.write("/gt_box/cpt7/corrimu", corr, corr.header.stamp)
            if i % 50 == 0:
                t = TIME()
                t.header.stamp = rospy.Time.from_sec(host + (0.240 if indoor else 0.03))
                t.nov_header.gps_week_number = week
                t.nov_header.gps_week_milliseconds = round(gps_sow * 1000)
                t.nov_header.time_status = 60 if indoor else 120 if i < unlocked else 180
                t.utc_status = 0 if indoor else 1
                t.clock_status = 1 if not indoor and i < unlocked else 0
                if not indoor:
                    d = datetime.fromtimestamp(utc + i / 100 + calendar_error, timezone.utc)
                    t.utc_year, t.utc_month, t.utc_day = d.year, d.month, d.day
                    t.utc_hour, t.utc_min = d.hour, d.minute
                    t.utc_msec = d.second * 1000 + d.microsecond // 1000
                    t.utc_offset = -18
                bag.write("/gt_box/cpt7/time", t, t.header.stamp)
            counts = [50000000 + i, 3000 + i, 4000 + i, 5000 + i, 6000 + i, 7000 + i]
            lines.append(
                f"%RAWIMUSXA,{week},0;04,68,{week},{gps_sow:.6f},c00d6200," + ",".join(map(str, counts)) + "\n"
            )
            m = Imu()
            m.header.stamp = rospy.Time.from_sec(host + (0.060 if i % 99 == 0 else 0.004))
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (
                counts[5] * 2**-33 * 100,
                -counts[4] * 2**-33 * 100,
                counts[3] * 2**-33 * 100,
            )
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (
                counts[2] * 2**-29 * 100,
                -counts[1] * 2**-29 * 100,
                counts[0] * 2**-29 * 100,
            )
            bag.write("/gt_box/cpt7/imu/data_raw", m, m.header.stamp)
    ascii_path.write_text("".join(lines))
    return bag_path, ascii_path, utc


class CPT7TimeTests(TemporaryCase):
    def test_outdoor_and_both_indoor_initializations_through_cli(self):
        export = load_script("cpt7/export_raw_imu_bag.py")
        for indoor, shift in [(False, 0), (True, 0), (True, 36)]:
            with self.subTest(indoor=indoor, legacy_shift=shift):
                source = self.directory / f"case_{indoor}_{shift}"
                source.mkdir()
                bag_path, ascii_path, utc = recording(source, indoor=indoor, legacy_shift=shift)
                before = bag_path.read_bytes(), ascii_path.read_bytes()
                output = source / "cpt7_raw_imu.bag"
                with patch.object(
                    sys, "argv", ["export", "--mission-data", str(source), "--skip_verify", "--output_bag", str(output)]
                ):
                    with self.assertRaises(SystemExit) as exit_code:
                        export.main()
                self.assertEqual(exit_code.exception.code, 0)
                with rosbag.Bag(str(output)) as bag:
                    messages = list(bag.read_messages())
                self.assertEqual(len(messages), 1000)
                for i, (_, message, stamp) in enumerate(messages):
                    self.assertEqual(stamp, message.header.stamp)
                    self.assertEqual(stamp.to_nsec(), utc * 10**9 + i * 10000000)
                report = json.loads(output.with_suffix(".time.json").read_text())
                self.assertEqual(report["gps_to_mission_seconds"], -18 + shift)
                self.assertEqual(report["absolute_utc_verified"], not indoor)
                self.assertEqual(report["evidence"]["raw_imu_crosscheck"]["identical_six_axis_samples"], 1000)
                self.assertEqual(before, (bag_path.read_bytes(), ascii_path.read_bytes()))

    def test_receiver_clock_still_locking_uses_the_locked_part(self):
        # New_college 10-46-20: valid only after ~2 min; every message still shows GPS-18.
        bag, _, _ = recording(self.directory, unlocked=300)
        convention = resolve_time_convention([bag])
        self.assertEqual((convention.gps_to_mission_seconds, convention.source), (-18.0, "receiver_valid_utc_after_convergence"))
        self.assertFalse(convention.absolute_utc_verified)
        self.assertEqual(convention.evidence["time_messages_with_unlocked_clock"]["count"], 6)

    def test_receiver_that_never_locks_is_aligned_like_indoors(self):
        bag, _, _ = recording(self.directory, unlocked=1000)
        convention = resolve_time_convention([bag])
        self.assertEqual((convention.gps_to_mission_seconds, convention.source), (-18.0, "unlocked_receiver_aligned_to_recorded_host"))
        self.assertFalse(convention.absolute_utc_verified)

    def test_unlocked_messages_must_still_fit_the_offset(self):
        # Receiver time 2 s off while unlocked: no single offset fits every message, so it needs review.
        bag, _, _ = recording(self.directory, unlocked=300, unlocked_gps_error=2)
        with self.assertRaisesRegex(ValueError, "inconsistent or delivery is ambiguous"):
            resolve_time_convention([bag])

    def test_locked_throughout_and_indoor_resolve_as_before(self):
        for indoor, source in ((False, "receiver_valid_utc"), (True, "approximate_receiver_aligned_to_recorded_host")):
            with self.subTest(indoor=indoor):
                folder = self.directory / ("indoor" if indoor else "outdoor")
                folder.mkdir()
                convention = resolve_time_convention([recording(folder, indoor=indoor)[0]])
                self.assertEqual((convention.gps_to_mission_seconds, convention.source), (-18.0, source))
                self.assertEqual(convention.absolute_utc_verified, not indoor)
                self.assertNotIn("time_messages_with_unlocked_clock", convention.evidence)

    def test_uncertain_reference_preserves_existing_output(self):
        export = load_script("cpt7/export_raw_imu_bag.py")
        for kwargs in [
            dict(indoor=True, legacy_shift=37),
            dict(host_shift=36),
            dict(calendar_error=1),
            dict(indoor=True, legacy_shift=36, transition=True),
        ]:
            with self.subTest(kwargs=kwargs):
                bag, source, _ = recording(self.directory, **kwargs)
                output = source.with_suffix(".bag")
                output.write_bytes(b"previous complete output")
                with self.assertRaises(ValueError):
                    export.convert_all_rawimu(self.directory, export.logging.getLogger("test"))
                self.assertEqual(output.read_bytes(), b"previous complete output")

    def test_missing_reference_requires_explicit_convention(self):
        with self.assertRaises(ValueError):
            find_reference_bags(self.directory)
        with self.assertRaises(ValueError):
            resolve_time_convention()
        decision = resolve_time_convention(utc_offset=19)
        self.assertEqual(decision.gps_to_mission_seconds, 19)
        self.assertFalse(decision.absolute_utc_verified)
        for bad in [float("nan"), float("inf"), 86400]:
            with self.assertRaises(ValueError):
                resolve_time_convention(utc_offset=bad)

    def test_wrong_ascii_or_wrong_offset_cannot_pass_identical_sample_check(self):
        export = load_script("cpt7/export_raw_imu_bag.py")
        bag, source, _ = recording(self.directory, indoor=True, legacy_shift=36)
        parser = export.RAWIMUDataParser("/imu", -18)
        self.assertTrue(parser.process_imu_data(str(source)))
        with self.assertRaises(ValueError):
            validate_raw_imu_reference(parser, [bag])
        parser = export.RAWIMUDataParser("/imu", 18)
        parser.process_imu_data(str(source))
        parser.x_gyro += 1
        with self.assertRaises(ValueError):
            validate_raw_imu_reference(parser, [bag])

    def test_whole_second_fix_changes_only_serialized_timestamps(self):
        export = load_script("cpt7/export_raw_imu_bag.py")
        _, source, _ = recording(self.directory, indoor=True, legacy_shift=36)
        bags = []
        for offset in [-18, 18]:
            parser = export.RAWIMUDataParser("/imu", offset)
            parser.process_imu_data(str(source))
            out = self.directory / f"offset{offset}.bag"
            self.assertTrue(parser.write_to_rosbag(str(out)))
            with rosbag.Bag(str(out)) as bag:
                bags.append(list(bag.read_messages()))
        for (_, a, ta), (_, b, tb) in zip(*bags):
            self.assertEqual((tb - ta).to_nsec(), 36000000000)
            self.assertEqual((b.header.stamp - a.header.stamp).to_nsec(), 36000000000)
            b.header.stamp = a.header.stamp
            aa, bb = io.BytesIO(), io.BytesIO()
            a.serialize(aa)
            b.serialize(bb)
            self.assertEqual(aa.getvalue(), bb.getvalue())

    def test_ambiguous_merged_and_split_inputs_rejected(self):
        recording(self.directory)
        (self.directory / "mission_nuc_cpt7_0.bag").touch()
        with self.assertRaises(ValueError):
            find_reference_bags(self.directory)

    def test_replay_failure_preserves_old_products_and_cleans_staging(self):
        replay = load_script("cpt7/cpt7_update_live_header_time.py")
        bag, _, _ = recording(self.directory)
        old = self.directory / "mission_nuc_cpt7_post_processed.bag"
        old.write_bytes(b"complete previous replay")
        with patch.object(replay, "run_replayer", return_value=1):
            with self.assertRaises(RuntimeError):
                replay.process(bag)
        self.assertEqual(old.read_bytes(), b"complete previous replay")
        self.assertFalse(list(self.directory.glob(".cpt7_replay.*")))

    def test_stale_replayer_binary_is_rejected(self):
        replay = load_script("cpt7/cpt7_update_live_header_time.py")
        bag, _, _ = recording(self.directory, indoor=True, legacy_shift=36)
        convention = resolve_time_convention([bag])
        stale = self.directory / "stale_replay.bag"
        with rosbag.Bag(str(bag)) as source, rosbag.Bag(str(stale), "w") as output:
            message = next(source.read_messages(topics=["/gt_box/cpt7/corrimu"])).message
            old_time = rospy.Time.from_sec(replay.receiver_seconds(message.nov_header) - 18)
            message.header.stamp = old_time
            output.write("/gt_box/cpt7/corrimu", message, old_time)
        with self.assertRaisesRegex(ValueError, "rebuild"):
            replay.validate_replay(stale, convention)

    def test_export_cannot_replace_its_reference_bag(self):
        export = load_script("cpt7/export_raw_imu_bag.py")
        bag, _, _ = recording(self.directory)
        before = bag.read_bytes()
        with patch.object(
            sys, "argv", ["export", "--mission-data", str(self.directory), "--skip_verify", "--output_bag", str(bag)]
        ):
            with self.assertRaisesRegex(ValueError, "replace an input"):
                export.main()
        self.assertEqual(bag.read_bytes(), before)
