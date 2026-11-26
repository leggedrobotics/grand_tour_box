"""GNSS-only products of the CPT7 (GNSS handover of 2026-11-24, 6.9 contract tests): the bag has only the GNSS-only topics,
at the antenna frames, stamped in UTC from GPS time on whole seconds, with the right covariance types and status mapping,
without unsolved or repeated epochs and without INS or origin topics; the decoders and the epoch-wise single point."""
import math
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np
import rosbag

from box_auto.utils import cpt7_gnss_products as gp
from box_auto.utils import novatel_gnss as ng

WEEK, TOW = 2339, 25075.0  # 2024-11-03 06:57:37 GPS
HEADER = ("UTC-Corr, X-ECEF, Y-ECEF, Z-ECEF, SDX-ECEF, SDY-ECEF, SDZ-ECEF, Cx11, Cx21, Cx22, Cx31, Cx32, Cx33, VX-ECEF, VY-ECEF, VZ-ECEF, "
          "Vel-Cx11, Vel-Cx22, Vel-Cx33, NS, PDOP, Q, COG")
XYZ = (4354080.41, 610905.95, 4609893.11)


def export(path, rows):
    lines = [HEADER]
    for t, q, solved in rows:
        cov = "1e-4, 1e-6, 2e-4, 1e-6, 1e-6, 3e-4" if solved else ",,,,,"
        lines.append(f"{t:.9f}, {XYZ[0]}, {XYZ[1]}, {XYZ[2]}, 0.01, 0.014, 0.017, {cov}, 0.1, 0.0, -0.1, 1e-4, 1e-4, 1e-4, 20, 1.4, {q}, 90.0")
    Path(path).write_text("\n".join(lines) + "\n")


def receiver(tow, sol=0, ptype=50):
    return dict(week=WEEK, tow=tow, sol_status=sol, pos_type=ptype, lat=46.5, lon=7.9, hgt=3400.0, undulation=50.0, datum_id=61,
                lat_stdev=0.02, lon_stdev=0.03, hgt_stdev=0.05, stn_id="0", diff_age=1.0, sol_age=0.0, num_svs=20, num_sol_svs=18,
                num_sol_l1_svs=18, num_sol_multi_svs=18, reserved=0, ext_sol_stat=0, galileo_beidou_sig_mask=0x11,
                gps_glonass_sig_mask=0x01, ellipsoidal_height=3450.0)


def heading(tow, sol=0, ptype=50):
    return dict(week=WEEK, tow=tow, sol_status=sol, pos_type=ptype, length=0.59, heading=181.0, pitch=14.0, reserved=0.0,
                heading_stdev=0.3, pitch_stdev=0.5, rover_stn_id="0", master_stn_id="0", num_sv_tracked=20, num_sv_in_sol=18,
                num_sv_obs=18, num_sv_multi=18, sol_source=0, ext_sol_status=0, galileo_beidou_sig_mask=0x11, gps_glonass_sig_mask=0x01)


class GnssOnlyBagContract(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.dir = Path(folder.name)
        t0 = gp.utc(WEEK, TOW)
        export(self.dir / "front.txt", [(t0, 1, True), (t0 + 1, 2, True), (t0 + 2, 1, False)])  # the last: unsolved
        export(self.dir / "back.txt", [(t0, 2, True)])
        self.bag = self.dir / "m_cpt7_gnss.bag"
        sp = [dict(week=WEEK, tow=TOW, xyz=list(XYZ), cov=np.diag([4.0, 4.0, 9.0]).tolist(), nsat=12, systems=["E", "G"], s0=1.0, pdop=1.5)]
        self.counts = gp.write_gnss_bag(
            self.bag, rtk={"front": gp.ie_export_rows(self.dir / "front.txt"), "back": gp.ie_export_rows(self.dir / "back.txt")},
            receiver=[receiver(TOW), receiver(TOW + 0.1), receiver(TOW + 1, sol=1), receiver(TOW + 2, ptype=gp.SBAS)],
            single_point=sp, heading=[heading(TOW), heading(TOW + 1, ptype=49), heading(TOW + 2, sol=1)])
        with rosbag.Bag(str(self.bag)) as bag:
            self.messages = [(topic, msg) for topic, msg, _ in bag.read_messages()]

    def of(self, topic):
        return [m for t, m in self.messages if t == topic]

    def test_only_gnss_only_topics_and_no_ins_or_origin(self):
        allowed = {t for names in gp.TOPICS.values() for t in names}
        topics = {t for t, _ in self.messages}
        self.assertTrue(topics <= allowed, topics - allowed)
        forbidden = {"odometry", "pose", "pose_with_covariance", "tf", "tf_static", "path", "gps_path", "imu", "origin", "navsatfix_origin",
                     "cpt7_imu_acc_bias", "cpt7_imu_gyro_drift", "attitude", "heading"}  # INS products and per-mode origins
        self.assertFalse([t for t in topics if forbidden & set(t.split("/"))], topics)

    def test_frames_stamps_and_dropped_epochs(self):
        for topic, msg in self.messages:
            frame = gp.BACK if topic.startswith("/boxi/gnss/back/") else gp.FRONT
            self.assertEqual(msg.header.frame_id, frame, topic)
            self.assertEqual(msg.header.stamp.nsecs, 0, topic)  # whole UTC seconds
        t0 = gp.utc(WEEK, TOW)
        self.assertEqual(round(t0) + 18, round((ng.gps_datetime(WEEK, TOW) - ng.datetime(1970, 1, 1)).total_seconds()))  # UTC = GPS - 18 s
        self.assertEqual([m.header.stamp.secs for m in self.of("/boxi/gnss/front/rtk/navsatfix")], [round(t0), round(t0) + 1])  # unsolved dropped
        self.assertEqual([m.header.stamp.secs for m in self.of("/boxi/gnss/front/receiver/navsatfix")], [round(t0), round(t0) + 2])  # 10 Hz and not computed dropped
        self.assertEqual(len(self.of("/boxi/gnss/dual_antenna_heading")), 1)  # NARROW_INT and computed only
        self.assertEqual(self.of("/boxi/gnss/dual_antenna_heading")[0].header.stamp.secs, round(t0))

    def test_covariance_types_and_status_mapping(self):
        from gnss_msgs.msg import GnssRaw
        from sensor_msgs.msg import NavSatFix, NavSatStatus
        rtk, sol = self.of("/boxi/gnss/front/rtk/navsatfix"), self.of("/boxi/gnss/front/rtk/solution")
        self.assertEqual([m.status.status for m in rtk], [NavSatStatus.STATUS_GBAS_FIX, NavSatStatus.STATUS_FIX])  # fixed, float
        self.assertEqual([m.ambiguity_status.data for m in sol], [GnssRaw.FIXED, GnssRaw.FLOAT])
        self.assertTrue(all(m.position_covariance_type == NavSatFix.COVARIANCE_TYPE_KNOWN for m in rtk))
        self.assertTrue(any(abs(v) > 0 for v in rtk[0].position_covariance[1:4]))  # the full ENU covariance, not a diagonal
        rec = self.of("/boxi/gnss/front/receiver/navsatfix")
        self.assertEqual([m.status.status for m in rec], [NavSatStatus.STATUS_GBAS_FIX, NavSatStatus.STATUS_SBAS_FIX])
        self.assertTrue(all(m.position_covariance_type == NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN for m in rec))
        self.assertAlmostEqual(rec[0].position_covariance[0], 0.03 ** 2, places=6)  # east = longitude sigma
        self.assertAlmostEqual(rec[0].altitude, 3450.0)  # ellipsoidal height
        sp = self.of("/boxi/gnss/front/single_point/navsatfix")
        self.assertEqual((sp[0].status.status, sp[0].position_covariance_type), (NavSatStatus.STATUS_FIX, NavSatFix.COVARIANCE_TYPE_KNOWN))
        passthrough = self.of("/boxi/gnss/front/receiver/solution")[0]
        self.assertEqual((passthrough.nov_header.gps_week_number, passthrough.nov_header.gps_week_milliseconds), (WEEK, int(TOW * 1000)))


class Decoders(unittest.TestCase):
    def test_the_back_antennas_abbreviated_ascii_records(self):
        record = bytes(range(24))
        data = (b"\xaa\x44\x12binary-noise<RANGECMP_1 COM1 0 77.0 FINESTEERING 2339 25075.000 02000020 9691 17402\r\n"
                b"<     1 \r\n<" + record.hex().encode() + b"\r\n")
        found = gp.back_antenna(data)
        self.assertEqual(len(found), 1)
        mid, week, tow, body = found[0]
        self.assertEqual((mid, week, tow), (ng.MESSAGES["RANGECMP"], 2339, 25075.0))
        self.assertEqual(body, struct.pack("<I", 1) + record)

    def test_receiver_position_fields(self):
        body = (struct.pack("<II", 0, 50) + struct.pack("<ddd", 46.5, 7.9, 3400.0) + struct.pack("<fI", 50.0, 61)
                + struct.pack("<fff", 0.02, 0.03, 0.05) + b"0\0\0\0" + struct.pack("<ff", 1.0, 0.0) + bytes([20, 18, 18, 18, 0, 0, 0x11, 0x01]))
        m = gp.receiver_positions([(gp.BESTGNSSPOS, WEEK, TOW, body)])[0]
        self.assertEqual((m["sol_status"], m["pos_type"], m["num_svs"]), (0, 50, 20))
        self.assertAlmostEqual(m["ellipsoidal_height"], 3450.0, places=3)

    def test_the_epoch_wise_single_point_recovers_a_known_position(self):
        truth = np.array(XYZ)
        lat, lon, h = gp.llh(truth)
        R = gp.enu_rotation(lat, lon)
        meas = []
        for k, (az, el, system) in enumerate([(0, 70, "G"), (60, 40, "G"), (120, 25, "G"), (180, 55, "G"), (240, 30, "G"), (300, 45, "G"),
                                             (30, 20, "E"), (150, 65, "E"), (270, 35, "E")]):
            a, e = math.radians(az), math.radians(el)
            los = R.T @ np.array([math.sin(a) * math.cos(e), math.cos(a) * math.cos(e), math.sin(e)])
            pos = truth + los * 2.2e7
            th = ng.OMEGA_E[system] * np.linalg.norm(pos - truth) / ng.CLIGHT
            rp = np.array([pos[0] * math.cos(th) + pos[1] * math.sin(th), -pos[0] * math.sin(th) + pos[1] * math.cos(th), pos[2]])
            el_true = math.asin(float(np.dot(rp - truth, R[2]) / np.linalg.norm(rp - truth)))
            pr = np.linalg.norm(rp - truth) + 30.0 + (5.0 if system == "E" else 0.0) + gp.saastamoinen(lat, h, el_true)
            meas.append((system, f"{system}{k:02d}", pos, pr, 45.0))
        x, cov, n, systems, s0, pdop = gp.solve(meas, truth + np.array([50.0, -40.0, 30.0]))
        self.assertLess(np.linalg.norm(x[:3] - truth), 1e-3)
        self.assertEqual((n, systems), (9, {"G", "E"}))
        self.assertTrue(np.all(np.linalg.eigvalsh(cov) > 0))

    def test_the_raw_driver_bag_gives_range_when_there_is_no_rangecmp(self):
        rng, cmp_ = (ng.MESSAGES["RANGE"], WEEK, TOW, b""), (ng.MESSAGES["RANGECMP"], WEEK, TOW, b"")
        self.assertEqual(gp.front_observations([rng]), [rng])
        self.assertEqual(gp.front_observations([rng, cmp_]), [cmp_])  # the receiver log's RANGECMP first
        self.assertEqual(gp.front_observations([(ng.MESSAGES["RANGE"], 0, 1.0, b"")]), [])  # no valid GPS week

    def test_split_raw_bags_are_read_in_order(self):
        import importlib.util
        path = Path(__file__).resolve().parents[1] / "python/box_auto/scripts/cpt7/export_gnss_only_bag.py"
        spec = importlib.util.spec_from_file_location("export_gnss_only_bag", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as folder:
            for n in (10, 2, 0, 1):
                (Path(folder) / f"m_nuc_cpt7_{n}.bag").write_bytes(b"")
            self.assertEqual([p.name for p in module.raw_bags(Path(folder))], [f"m_nuc_cpt7_{n}.bag" for n in (0, 1, 2, 10)])

    def test_a_log_without_satellites_writes_nothing(self):
        import importlib.util
        path = Path(__file__).resolve().parents[1] / "python/box_auto/scripts/cpt7/export_gnss_only_bag.py"
        spec = importlib.util.spec_from_file_location("export_gnss_only_bag", path)
        export_gnss_only_bag = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(export_gnss_only_bag)
        with tempfile.TemporaryDirectory() as folder:
            mission = Path(folder)
            (mission / "x.LOG").write_bytes(b"no satellites, no messages")
            self.assertEqual(export_gnss_only_bag.main(["--mission", str(mission)]), 0)
            self.assertFalse((mission / "gnss").exists())


if __name__ == "__main__":
    unittest.main()
