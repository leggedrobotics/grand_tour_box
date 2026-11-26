"""merge_mission copies the recorded bytes: every connection keeps its recorded type (two types with one md5sum, like
novatel_oem7_msgs/BESTPOS and BESTGNSSPOS, used to come out under one name), message counts come from the chunk
records, and groups merged side by side give the same files and the same report order as one after another."""
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import rosbag
import rospy
from std_msgs.msg import String

from box_auto.utils.stage_status import StageReport
from test_dataset_reliability import load_script

merge = load_script("general/merge_mission.py")


def raw_bag(path, items):
    """items: (topic, type name, text, second); every type has std_msgs/String's definition and md5sum."""
    with rosbag.Bag(str(path), "w") as bag:
        for topic, typename, text, second in items:
            buffer = io.BytesIO()
            String(data=text).serialize(buffer)
            bag.write(topic, (typename, buffer.getvalue(), String._md5sum, String), rospy.Time(1700000000 + second), raw=True)


def connections(path):
    with rosbag.Bag(str(path)) as bag:
        return {c.topic: (c.datatype, c.md5sum) for c in bag._connections.values()}


class MergeRawCopyTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)

    def mission(self, name):
        folder = self.directory / name
        folder.mkdir()
        for index in range(2):  # the GNSS group: two topics, two type names, one md5sum
            raw_bag(folder / f"mission_nuc_cpt7_{index}.bag", [
                ("/gt_box/cpt7/bestgnsspos", "novatel_oem7_msgs/BESTGNSSPOS", f"gnss {index}", 3 * index),
                ("/gt_box/cpt7/bestpos", "novatel_oem7_msgs/BESTPOS", f"pos {index}", 3 * index + 1)])
        for group in ("nuc_livox", "jetson_stim", "lpc_tf"):
            for index in range(2):
                raw_bag(folder / f"mission_{group}_{index}.bag",
                        [("/" + group, "std_msgs/String", f"{group} {index} {k}", 10 * index + k) for k in range(5 + index)])
        return folder

    def run_merge(self, folder, jobs):
        report = StageReport("merge_mission")
        with patch.object(merge, "MISSION_DATA", str(folder)), patch.object(sys, "argv", ["merge_mission", "--jobs", str(jobs)]):
            merge.main(report)
        return [Path(path).name for path in report.outputs]

    def test_recorded_types_and_side_by_side_equals_one_after_another(self):
        one, many = self.mission("one"), self.mission("many")
        first, second = self.run_merge(one, 1), self.run_merge(many, 4)
        self.assertEqual(first, second)  # same report order
        self.assertEqual(len(first), 4)
        for name in first:
            self.assertEqual((one / name).read_bytes(), (many / name).read_bytes(), name)
        cpt7 = next(one.glob("*_nuc_cpt7.bag"))
        self.assertEqual(connections(cpt7)["/gt_box/cpt7/bestpos"][0], "novatel_oem7_msgs/BESTPOS")
        self.assertEqual(connections(cpt7)["/gt_box/cpt7/bestgnsspos"][0], "novatel_oem7_msgs/BESTGNSSPOS")
        with rosbag.Bag(str(cpt7)) as bag:
            self.assertEqual([m.data for _, m, _ in bag.read_messages()], ["gnss 0", "pos 0", "gnss 1", "pos 1"])
        with rosbag.Bag(str(next(one.glob("*_jetson_stim.bag")))) as bag:
            self.assertEqual(bag.get_message_count(), 11)
        self.assertEqual(len(list((one / "ORIGINAL_FILES").glob("*.bag"))), 8)

    def test_counts_from_chunk_records_match_the_index(self):
        folder = self.mission("counts")
        for path in folder.glob("*.bag"):
            with rosbag.Bag(str(path)) as bag:
                self.assertEqual(merge.message_count(str(path)), bag.get_message_count())
        broken = folder / "broken.bag"
        broken.write_bytes(b"not a bag")
        self.assertIsNone(merge.message_count(str(broken)))

    def test_a_failed_group_keeps_its_splits_and_the_others_are_merged(self):
        folder = self.mission("failing")
        (folder / "mission_npc_general_0.bag").write_bytes(b"corrupt")
        (folder / "mission_npc_general_1.bag").write_bytes(b"corrupt")
        report = StageReport("merge_mission")
        with patch.object(merge, "MISSION_DATA", str(folder)), patch.object(sys, "argv", ["merge_mission", "--jobs", "3"]):
            with self.assertRaises(RuntimeError) as failure:
                merge.main(report)
        self.assertIn("npc_general", str(failure.exception))
        self.assertEqual(len(report.outputs), 4)  # the other groups were merged and listed
        self.assertTrue((folder / "mission_npc_general_0.bag").exists())
        self.assertFalse(list(folder.glob("*_npc_general.bag")))


if __name__ == "__main__":
    unittest.main()
