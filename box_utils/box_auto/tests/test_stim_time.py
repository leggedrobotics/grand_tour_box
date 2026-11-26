"""STIM FIFO slip table: stamps from each slip on move by the slips so far; unlisted recordings stay as recorded."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from box_auto.utils.stim_offset import measure, slips_before_start
from box_auto.utils.stim_time import recording_entry, slip_correction, stim_offset_ns

T = 1758030000 * 1_000_000_000


class StimSlipTableTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.table = Path(self.tmp.name) / "STIM_TIME.json"
        # port_meadow 12-48-08: three slips of one sample period each
        self.table.write_text(json.dumps({"recordings": {"2025-09-16-12-48-08": {"slips": [
            {"stamp_ns": T + 26_000_000_000, "add_ns": 2_000_000}, {"stamp_ns": T + 36_000_000_000, "add_ns": 2_000_000},
            {"stamp_ns": T + 337_000_000_000, "add_ns": 2_000_000}]}, "no_slips": {"slips": []}}}))

    def test_each_slip_adds_from_its_first_stamp_on(self):
        correction = slip_correction(self.table, "/data/2025-09-16-12-48-08_jetson_stim.bag")
        self.assertEqual([correction(T + seconds * 1_000_000_000) for seconds in (0, 25.998, 26, 30, 36, 400)],
                         [0, 0, 2_000_000, 2_000_000, 4_000_000, 6_000_000])
        split = slip_correction(self.table, "2025-09-16-12-48-08_jetson_stim_1.bag")  # recorder splits share the prefix
        self.assertEqual(split(T + 30_000_000_000), 2_000_000)

    def test_recordings_without_slips_are_not_changed(self):
        self.assertIsNone(slip_correction(self.table, "2025-09-16-11-36-59_jetson_stim.bag"))
        self.assertIsNone(slip_correction(self.table, "no_slips_jetson_stim.bag"))


class StimTableLookupTests(unittest.TestCase):
    def test_merged_working_copy_finds_its_recording_by_marker_or_alias(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            table = folder / "STIM_TIME_v2.json"
            table.write_text(json.dumps({"recordings": {
                "dubendorf_2": {"slips": [{"stamp_ns": T, "add_ns": 2_000_000}], "offset": {"add_ns": 3_300_000}},
                "2025-09-15-15-14-54": {"slips": [], "aliases": ["2025-09-15-13-14-57"], "offset": {"add_ns": 1_300_000}}}}))
            (folder / "2026-02-06-15-45-01__original__dubendorf_2.yml").write_text("")
            key, entry = recording_entry(table, folder / "2026-02-06-15-45-01_jetson_stim.bag")
            self.assertEqual((key, stim_offset_ns(entry)), ("dubendorf_2", 3_300_000))
            self.assertEqual(slip_correction(table, folder / "2026-02-06-15-45-01_jetson_stim.bag")(T + 1), 2_000_000)
            self.assertEqual(recording_entry(table, folder / "2025-09-15-13-14-57_jetson_stim.bag")[0], "2025-09-15-15-14-54")
            self.assertEqual(recording_entry(table, folder / "unknown_jetson_stim.bag"), (None, None))


class StimOffsetMeasurementTests(unittest.TestCase):
    def test_known_lag_is_recovered_from_the_gyro(self):
        rng = np.random.default_rng(3)
        t_ref = np.arange(0.0, 300.0, 0.01)  # CPT7-like 100 Hz
        kernel = np.exp(-np.linspace(-3, 3, 41) ** 2)
        gyro = np.column_stack([np.convolve(rng.normal(size=t_ref.size), kernel, "same") for _ in range(3)]) * 0.2
        t_stim = np.arange(0.5, 299.5, 0.002)  # STIM-like 500 Hz, stamped 2.4 ms early, other axes
        rotation = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
        stim = np.column_stack([np.interp(t_stim + 0.0024, t_ref, gyro[:, k]) for k in range(3)]) @ rotation.T
        result = measure(t_ref, gyro, t_stim, stim)
        self.assertTrue(result["ok"], result)
        self.assertAlmostEqual(result["lag_ms"], -2.4, delta=0.05)  # early stamps: negative lag, add +2.4 ms
        # vibration above the reference's 50 Hz Nyquist (present in the STIM, absent from the 100 Hz CPT7) is ignored
        vibration = 0.3 * np.sin(2 * np.pi * 80.0 * t_stim)[:, None] * np.array([[1.0, 0.5, -0.7]])
        shaken = measure(t_ref, gyro, t_stim, stim + vibration)
        self.assertTrue(shaken["ok"], shaken)
        self.assertAlmostEqual(shaken["lag_ms"], -2.4, delta=0.05)


class SlipsBeforeStartTests(unittest.TestCase):
    def test_slip_count_from_the_stim_adis_lag(self):
        rng = np.random.default_rng(5)
        t_adis = np.arange(0.0, 300.0, 0.005)  # ADIS-like 200 Hz
        kernel = np.exp(-np.linspace(-3, 3, 61) ** 2)
        gyro = np.column_stack([np.convolve(rng.normal(size=t_adis.size), kernel, "same") for _ in range(3)]) * 0.2
        t_stim = np.arange(0.5, 299.5, 0.002)
        for slips in (0, 1, 6):  # the STIM sits 1.353 ms + 2 ms per slip early against the ADIS
            early = (1.353 + 2.0 * slips) / 1e3
            stim = np.column_stack([np.interp(t_stim + early, t_adis, gyro[:, k]) for k in range(3)])
            result = slips_before_start(t_adis, gyro, t_stim, stim)
            self.assertTrue(result["ok"], result)
            self.assertEqual(result["slips"], slips)
        off_grid = np.column_stack([np.interp(t_stim + 0.0024, t_adis, gyro[:, k]) for k in range(3)])
        self.assertFalse(slips_before_start(t_adis, gyro, t_stim, off_grid)["ok"])  # 2.4 ms: not 1.353 + 2k


if __name__ == "__main__":
    unittest.main()
