"""Raw CPT7 GNSS: NovAtel framing and CRC, RANGECMP/RANGE/GPSEPHEM decoding against messages built with known values,
RINEX 3.04 writing and cutting."""
import math
from pathlib import Path
import struct
import tempfile
import unittest

from box_auto.utils import novatel_gnss as ng

WEEK, TOW = 2404, 488400.0
LAMBDA_L1 = ng.CLIGHT / 1575.42e6


def frame(message_id, body, week=WEEK, tow=TOW):
    """A long-header NovAtel binary message with its CRC."""
    header = struct.pack("<3sBHbBHHBBHIIHH", b"\xaa\x44\x12", 28, message_id, 0, 0, len(body), 0, 0, 0, week,
                         int(round(tow * 1000)), 0, 0, 0)
    return header + body + struct.pack("<I", ng.crc32(header + body))


def status(system=0, signal=0, phase_lock=True, parity=True):
    return (system << 16) | (signal << 21) | (phase_lock << 10) | (parity << 11) | (1 << 12)


def rangecmp_record(prn, pseudorange, phase, doppler, cn0, lock, system=0, signal=0):
    doppler_raw = int(round(doppler * 256)) & 0x0FFFFFFF
    psr_raw = int(round(pseudorange * 128))
    adr_raw = int(round(-phase * 256)) & 0xFFFFFFFF  # the receiver keeps -phase, modulo 2^23 cycles
    first8 = doppler_raw | ((psr_raw & 0xFFFFFFFFF) << 28)
    lock_cn0 = int(lock * 32) & 0x1FFFFF | (int(cn0 - 20) & 0x1F) << 21
    return struct.pack("<IQIBBIH", status(system, signal), first8, adr_raw, 0, prn, lock_cn0, 0)


class NovatelGnssTests(unittest.TestCase):
    def test_crc_is_novatels(self):
        def reference(data):  # bit by bit, as in the OEM7 reference
            crc = 0
            for byte in data:
                crc ^= byte
                for _ in range(8):
                    crc = (crc >> 1) ^ 0xEDB88320 if crc & 1 else crc >> 1
            return crc
        sample = bytes(range(256)) * 3
        self.assertEqual(ng.crc32(sample), reference(sample))

    def test_compressed_and_full_range_decode_to_the_same_signal(self):
        pseudorange = 21_000_123.4609375  # a multiple of 1/128 m
        phase = pseudorange / LAMBDA_L1 + 1234.5  # cycles, far beyond the 2^23-cycle rollover
        compressed = frame(140, struct.pack("<I", 1) + rangecmp_record(7, pseudorange, phase, -1234.5, 44, 120.0))
        full = frame(43, struct.pack("<I", 1) + struct.pack("<HHdfdffffI", 7, 0, pseudorange, 0.1, -phase, 0.01, -1234.5, 44.0,
                                                               120.0, status()))
        broken = bytearray(compressed)
        broken[40] ^= 0xFF  # a corrupted message is skipped and counted
        for data in (compressed, full):
            found, failed = ng.messages(data + bytes(broken))
            self.assertEqual(failed, 1)
            epochs, codes = ng.observations(found)
            self.assertEqual(codes, {"G": ["1C"]})
            week, tow, satellites = epochs[0]
            c, l, d, s, lli = satellites["G07"]["1C"]
            self.assertEqual((week, tow), (WEEK, TOW))
            self.assertAlmostEqual(c, pseudorange, places=6)
            self.assertAlmostEqual(l, phase, delta=1 / 256)
            self.assertAlmostEqual(d, -1234.5, delta=1 / 256)
            self.assertEqual((s, lli), (44.0, 0))

    def test_systems_signals_and_lost_lock(self):
        records = [rangecmp_record(12, 23e6, 23e6 / ng.CLIGHT * 1575.42e6, 10.0, 40, 50.0, system=3, signal=2),  # Galileo E1C
                   rangecmp_record(20, 22e6, 22e6 / ng.CLIGHT * 1561.098e6, 10.0, 40, 50.0, system=4, signal=0),  # BeiDou B1I
                   rangecmp_record(136, 38e6, 38e6 / LAMBDA_L1, 0.0, 40, 50.0, system=2, signal=0)]  # SBAS PRN 136
        first = frame(140, struct.pack("<I", 3) + b"".join(records))
        again = frame(140, struct.pack("<I", 1) + rangecmp_record(12, 23e6, 23e6 / ng.CLIGHT * 1575.42e6, 10.0, 40, 2.0,
                                                                   system=3, signal=2), tow=TOW + 1)
        epochs, codes = ng.observations(ng.messages(first + again)[0])
        self.assertEqual(sorted(epochs[0][2]), ["C20", "E12", "S36"])
        self.assertEqual(codes, {"E": ["1C"], "C": ["2I"], "S": ["1C"]})
        self.assertEqual(epochs[1][2]["E12"]["1C"][4], 1)  # lock time went down: loss of lock

    def test_gps_ephemeris_fields_and_orbit(self):
        a = 26_560_000.0
        body = struct.pack("<IdIIIII", 7, TOW, 0, 107, 107, WEEK, WEEK)
        body += struct.pack("<16d", 489600.0, a, 0.0, 0.3, 0.0, 0.5, *([0.0] * 6), 0.95, 0.0, 1.2, 0.0)
        body += struct.pack("<Id4dIdd", 107, 489600.0, -1e-8, -1.4e-4, -5e-12, 0.0, 0, 0.0, 4.0)  # iodc, toc, tgd, af0-2, AS, N, URA²
        (eph,) = ng.ephemerides(ng.messages(frame(7, body))[0])
        self.assertEqual((eph["sat"], eph["week"], eph["toe"], eph["iode"], eph["iodc"]), ("G07", WEEK, 489600.0, 107, 107))
        self.assertAlmostEqual(eph["sqrta"], math.sqrt(a))
        self.assertEqual((eph["af0"], eph["tgd"], eph["accuracy"]), (-1.4e-4, -1e-8, 2.0))
        position, _ = ng.satellite_state(eph, 489600.0 + 900.0)
        self.assertAlmostEqual(math.dist(position, (0, 0, 0)), a, delta=1e-3)  # circular orbit

    def test_rinex_observations_are_written_and_cut(self):
        epochs = [(WEEK, TOW + k, {"G07": {"1C": (21e6 + k, 1e8 + k, -5.0, 44.0, 1 if k == 1 else 0)}}) for k in range(3)]
        with tempfile.TemporaryDirectory() as folder:
            path, cut = Path(folder) / "x.obs", Path(folder) / "y.obs"
            ng.write_rinex_obs(path, epochs, {"G": ["1C"]}, marker="test")
            lines = path.read_text().splitlines()
            header = lines[:lines.index(next(l for l in lines if l[60:].startswith("END OF HEADER"))) + 1]
            self.assertTrue(all(len(line) <= 80 for line in header))
            self.assertIn("G    4 C1C L1C D1C S1C", path.read_text())
            data = [line for line in lines if line.startswith("G07")]
            self.assertEqual(data[1], f"G07{21e6 + 1:14.3f}  {1e8 + 1:14.3f}1 {-5.0:14.3f}  {44.0:14.3f}")  # LLI on the phase
            second = ng.unix_seconds(WEEK, TOW + 1)
            self.assertEqual(ng.cut_rinex_obs(path, cut, second, second), 1)
            text = cut.read_text()
            self.assertEqual(text.count("\n> "), 1)
            first_obs = ng.gps_datetime(WEEK, TOW + 1)
            self.assertIn(f"{first_obs.minute:6d}{first_obs.second:13.7f}     GPS", text)


if __name__ == "__main__":
    unittest.main()
