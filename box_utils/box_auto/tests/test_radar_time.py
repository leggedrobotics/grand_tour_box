"""Radar time correction: the installation's measured offset is added to every radar header stamp (record times stay),
only when the dataset enables the radar; the calibration file validates the value."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import rosbag
import rospy
from sensor_msgs.msg import PointCloud2

from box_auto.utils.radar_calibration import load_radar_calibration

SCRIPT = Path(__file__).resolve().parents[1] / "python/box_auto/scripts/calibration/radar_time.py"
PACKAGE_CFG = Path(__file__).resolve().parents[1] / "cfg/radar_calibration.yaml"


def stage(mission):
    with mock.patch.dict(os.environ, {"MISSION_DATA": str(mission)}):
        spec = importlib.util.spec_from_file_location("radar_time", SCRIPT)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    module.MISSION_DATA = str(mission)
    return module


class RadarTimeTests(unittest.TestCase):
    def test_shipped_calibration_carries_the_measured_offset(self):
        self.assertAlmostEqual(load_radar_calibration(PACKAGE_CFG)["time_offset_s"], -0.118)
        with tempfile.TemporaryDirectory() as folder:
            bad = Path(folder) / "radar.yaml"
            bad.write_text(PACKAGE_CFG.read_text().replace("time_offset_s: -0.118", "time_offset_s: 2.0"))
            with self.assertRaisesRegex(ValueError, "time_offset_s"):
                load_radar_calibration(bad)

    def test_stamps_move_by_the_offset_and_record_times_stay(self):
        with tempfile.TemporaryDirectory() as folder:
            mission = Path(folder)
            with rosbag.Bag(str(mission / "x_nuc_radar.bag"), "w") as bag:
                for k in range(3):
                    cloud = PointCloud2()
                    cloud.header.stamp = rospy.Time(100 + k)
                    bag.write("/ti_mmwave/radar_scan_pcl_0", cloud, rospy.Time(100 + k))
            (mission / "postprocessing.yaml").write_text("robot_type: anymal\nradar: false\n")
            self.assertEqual(stage(mission).run_stage("radar_time", stage(mission).main), 0)
            self.assertFalse((mission / "x_nuc_radar_timefixed.bag").exists())  # radar not enabled: nothing written
            (mission / "postprocessing.yaml").write_text("robot_type: anymal\nradar: true\n")
            module = stage(mission)
            self.assertEqual(module.run_stage("radar_time", module.main), 0)
            with rosbag.Bag(str(mission / "x_nuc_radar_timefixed.bag")) as bag:
                rows = [(topic, m, t) for topic, m, t in bag.read_messages()]
            clouds = [(m.header.stamp.to_sec(), t.to_sec()) for topic, m, t in rows if topic == "/ti_mmwave/radar_scan_pcl_0"]
            self.assertEqual([round(s, 3) for s, _ in clouds], [99.882, 100.882, 101.882])
            self.assertEqual([t for _, t in clouds], [100.0, 101.0, 102.0])
            provenance = json.loads(next(m.data for topic, m, _ in rows if topic == "/boxi/postprocessing/radar_time"))
            self.assertEqual((provenance["time_offset_s"], provenance["messages"]), (-0.118, 3))


if __name__ == "__main__":
    unittest.main()
