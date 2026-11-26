"""Mission registry (box_auto/cfg/missions.yaml): the one place for mission-specific settings. The shipped file is valid
and complete, working copies find their entry, and STIM, cut-off times and the 2024 sheet data are read from it."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np
import rosbag
import rospy
from geometry_msgs.msg import PoseStamped

from box_auto.utils import mission_registry
from box_auto.utils.safe_paths import SafetyError
from box_auto.utils.raw_mission_catalog import load_profiles
from box_auto.utils.stim_time import slips_from_entry, stim_offset_ns

SCRIPTS = Path(__file__).resolve().parents[1] / "python/box_auto/scripts"


def script(relative):
    spec = importlib.util.spec_from_file_location(Path(relative).stem, SCRIPTS / relative)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ENTRIES = """\
campaign/rec_a:
  kind: mission
  aliases: [2025-01-01-00-00-00]
  cut: {start: 200, stop: 300}
  stim: {offset_ns: 2000000, slips: [{stamp_ns: 250000000000, add_ns: 2000000}], source: test}
campaign/rec_b:
  kind: mission
  stim: {offset_ns: null, slips: [], source: test}
'2024-10-01-11-29-55':
  kind: mission
  on_ssd: false
  sheet_2024: {mission_start_time: '1727775008', GOOD_MISSION: 'TRUE'}
"""


class ShippedRegistryTests(unittest.TestCase):
    def test_every_entry_is_valid_and_cancelled_recordings_come_last(self):
        registry = mission_registry.load()
        self.assertGreater(len(registry), 100)
        campaigns = {}
        for name, entry in registry.items():
            self.assertIn("kind", entry, name)
            self.assertIn("cut", entry, name)
            if entry.get("on_ssd", True):
                campaigns.setdefault(name.split("/")[0], []).append(entry["kind"] == "cancelled")
            else:
                self.assertIn("sheet_2024", entry, name)
        for campaign, cancelled in campaigns.items():
            self.assertEqual(cancelled, sorted(cancelled), campaign)  # never a recording after a cancelled one

    def test_every_recording_names_the_lever_arm_and_prism_of_its_collection(self):
        from box_auto.utils.gnss_lever_arms import LEVER_ARMS_RFU_M
        registry = mission_registry.load()
        prisms = {}
        for name, entry in registry.items():
            gnss = entry.get("gnss")
            self.assertIsInstance(gnss, dict, name)
            tour_2024 = not entry.get("on_ssd", True)
            self.assertEqual(gnss["collection"] == "tour_2024", tour_2024, name)
            prisms.setdefault(tour_2024, set()).add(tuple(gnss["prism_frd_mm"]))
            parts = ("release_2024", "regenerated") if tour_2024 else ("pipeline", "raw_bag", "alternative")
            self.assertFalse(set(gnss) & {"pipeline", "raw_bag", "alternative", "release_2024", "regenerated"} - set(parts), name)
            for part in parts:
                lever = (gnss.get(part) or {}).get("lever_arm")
                # the 2024 box and the 2025-26 box were measured separately: never the other one's value
                self.assertNotEqual(lever, "measured_2025_26" if tour_2024 else "measured_2024", (name, part))
            pipeline = gnss.get("pipeline") or {}
            if pipeline.get("lever_arm") == "measured_2025_26":  # a chosen solution: the value new IE runs use too
                self.assertEqual(tuple(pipeline["lever_arm_rfu_m"]), tuple(round(v, 4) for v in LEVER_ARMS_RFU_M["measured_2025_26"]), name)
                self.assertTrue(pipeline["solution"].startswith("grandtour_2025_26_ie_tc/runs/"), name)
            if gnss["collection"] == "oxford_2025-09" and pipeline and pipeline.get("lever_arm") != "measured_2025_26":
                self.assertIn("warning", gnss, name)  # an Oxford recording unlike the others says so
        self.assertEqual({k: len(v) for k, v in prisms.items()}, {True: 1, False: 1})  # one prism per box

    def test_read_sheet_data_comes_from_the_repository(self):
        from box_auto.utils import read_sheet_data
        sys.modules.pop("gspread", None)
        topics, missions = read_sheet_data("ignored")
        self.assertNotIn("gspread", sys.modules)
        self.assertEqual(missions["2024-10-01-11-29-55"]["mission_start_time"], "1727775008")
        self.assertEqual(sum(row["GOOD_MISSION"] == "TRUE" for row in missions.values()), 50)
        self.assertTrue(topics and all(topic["topic_name_orig"].startswith("/") for topic in topics))


class RegistryLookupTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.registry = self.root / "missions.yaml"
        self.registry.write_text(ENTRIES)
        patch = mock.patch.object(mission_registry, "REGISTRY", self.registry)
        patch.start()
        self.addCleanup(patch.stop)

    def copy(self, name, *files):
        folder = self.root / name
        folder.mkdir()
        for file in files:
            (folder / file).write_text("")
        return folder

    def test_a_working_copy_finds_its_entry(self):
        by_ledger = self.copy("work_1")
        (by_ledger / "known_gaps.json").write_text(json.dumps(dict(mission="campaign/rec_b")))
        self.assertEqual(mission_registry.entry_for(by_ledger)[0], "campaign/rec_b")
        by_marker = self.copy("work_2", "2026-01-01-10-00-00__original__rec_b.yml")
        self.assertEqual(mission_registry.entry_for(by_marker)[0], "campaign/rec_b")
        by_alias = self.copy("work_3", "2025-01-01-00-00-00_jetson_stim.bag")
        key, entry = mission_registry.entry_for(by_alias)
        self.assertEqual((key, mission_registry.cut(entry)), ("campaign/rec_a", (200, 300)))
        self.assertEqual(mission_registry.entry_for(self.copy("unknown")), (None, None))
        stale = self.copy("work_4")
        (stale / "known_gaps.json").write_text(json.dumps(dict(mission="campaign/gone")))
        with self.assertRaisesRegex(ValueError, "not in the mission registry"):
            mission_registry.entry_for(stale)

    def test_invalid_settings_are_refused(self):
        for text in ("a:\n  kind: mission\na:\n  kind: test\n",  # a repeated key would silently win
                     "a:\n  cut: {start: 300, stop: 200}\n",
                     "a:\n  stim: {offset_ns: 2.5, slips: []}\n",
                     "a:\n  stim: {offset_ns: 0, slips: [{stamp_ns: 1}]}\n",
                     "a:\n  on_ssd: no-such\n",
                     "a:\n  sheet_2024: {x: 1}\n",
                     "a:\n  colour: red\n",
                     "a:\n  gnss: {collection: somewhere}\n",
                     "a:\n  gnss: {collection: tour_2024, regenerated: {solution: x, lever_arm: guessed, lever_arm_rfu_m: [0, 0, 0]}}\n",
                     # a named lever arm with a different number beside it
                     "a:\n  gnss: {collection: tour_2024, regenerated: {solution: x, lever_arm: measured_2024,"
                     " lever_arm_rfu_m: [-0.0371, 0.1387, 0.1820]}}\n"):
            self.registry.write_text(text)
            with self.assertRaises(SafetyError, msg=text):
                load_profiles(self.registry)

    def test_stim_time_and_the_legacy_processor_read_the_registry(self):
        entry = mission_registry.load()["campaign/rec_a"]["stim"]
        self.assertEqual(stim_offset_ns(entry), 2_000_000)
        self.assertIsNone(stim_offset_ns(dict(offset_ns=None, slips=[])))
        self.assertEqual(stim_offset_ns(dict(offset=dict(add_ns=4_000_000))), 4_000_000)  # SSD measurement table format
        self.assertEqual([slips_from_entry(entry)(t) for t in (249_999_999_999, 250_000_000_000)], [0, 2_000_000])
        copy = self.copy("work", "2025-01-01-00-00-00_jetson_stim.bag")
        intrinsics = script("calibration/update_imu_intrinsics.py")
        slips, offset, provenance = intrinsics.stim_time(str(copy / "2025-01-01-00-00-00_jetson_stim.bag"), "/gt_box/stim320/imu")
        self.assertEqual((offset, provenance["offset_source"], provenance["registry_key"]), (2_000_000, "registry", "campaign/rec_a"))
        self.assertEqual(slips(260_000_000_000), 2_000_000)
        processor = script("special/box_imu_processor.py")
        with self.assertRaisesRegex(ValueError, "cannot undo"):
            processor.stim_offset_ms(copy)  # one constant cannot undo slips during the recording
        (copy / "known_gaps.json").write_text(json.dumps(dict(mission="campaign/rec_b")))
        with self.assertRaisesRegex(ValueError, "No stim.offset_ns"):
            processor.stim_offset_ms(copy)

    def test_videos_cover_the_registry_cut(self):
        from box_auto.utils.overview_video import Stream, VideoOut, interval
        copy = self.copy("work", "2025-01-01-00-00-00_jetson_stim.bag")
        bag_path = copy / "poses.bag"
        with rosbag.Bag(str(bag_path), "w") as bag:
            for t in np.arange(100.0, 400.0, 0.5):
                message = PoseStamped()
                message.header.stamp = rospy.Time.from_sec(t)
                bag.write("/pose", message, rospy.Time.from_sec(t))
        self.assertEqual(interval(copy, [bag_path])[:2], (200, 300))
        stream = Stream(bag_path, "/pose", 200, max_dt=0.3)
        self.assertEqual([stream.at(t).header.stamp.to_sec() for t in (200.1, 250.4)], [200.0, 250.5])
        self.assertIsNone(Stream(bag_path, "/pose", 390, max_dt=0.3).at(450))
        video = VideoOut(self.root / "out" / "clip.mp4", 10, (64, 48), 5)
        for k in range(5):
            video.write(np.full((48, 64, 3), 40 * k, np.uint8))
        path, poster = video.close()
        self.assertTrue(path.stat().st_size > 0 and poster.is_file())
        self.assertEqual(sorted(p.name for p in path.parent.iterdir()), ["clip.mp4", "clip.png"])


if __name__ == "__main__":
    unittest.main()
