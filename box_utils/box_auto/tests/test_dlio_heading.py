"""DLIO's heading against the IE TC solution (utils/dlio_heading.py): DLIO that lost its heading is told apart from
its normal drift, and said in plain words with when and how far."""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from box_auto.utils import dlio_heading as h


def trajectories(dlio_yaw_deg, seconds=420.0, rate=10.0):
    """IE turning about (heading changes) and DLIO seeing the same turns plus dlio_yaw_deg(t) of its own error, both
    in the same frame (the lidar-to-IMU rotation is the identity here)."""
    t = np.arange(0.0, seconds, 1.0 / rate)
    heading = 40.0 * np.sin(t / 15.0)  # the robot turning while it walks
    R_ie = Rotation.from_euler("z", heading, degrees=True)
    R_dlio = Rotation.from_euler("z", heading - 30.0 - dlio_yaw_deg(t), degrees=True)  # DLIO's own map yaw: 30 deg off
    ns = (t * 1e9).astype(np.int64) + 10**18
    return ns, R_ie, ns, R_dlio


class DlioHeadingTests(unittest.TestCase):
    def compare(self, error):
        t_ie, R_ie, t_d, R_d = trajectories(error)
        return h.compare(t_ie, R_ie, t_d[1:-1], R_d[1:-1], Rotation.identity(), zero_ns=t_ie[0])

    def test_dlio_drifting_slowly_follows_ie(self):
        result = self.compare(lambda t: 0.1 * t / 60.0)  # 0.1 deg per minute, as DLIO does
        self.assertIsNone(result["lost"])
        self.assertAlmostEqual(result["drift_deg_per_min"], 0.1, places=2)
        self.assertTrue(h.describe(result).startswith("DLIO's yaw follows the IE TC heading within"))

    def test_dlio_losing_its_heading_is_said_with_when_and_how_far(self):
        # within 0.2 deg until 1:35, a 10 deg wobble for 1 s at 1:50, then turned round from 2:18 on
        result = self.compare(lambda t: np.where(t < 95, 0.2 * np.sin(t), np.where((t > 110) & (t < 111), 10.0,
                                                                                    np.where(t < 138, 2.0, 180.0))))
        lost = result["lost"]
        self.assertEqual((h.clock(lost["off_s"]), h.clock(lost["lost_s"])), ("1:35", "2:18"))
        said = h.describe(result)
        self.assertTrue(said.startswith("DLIO lost its heading 2:18 into the recording: its yaw follows the IE TC heading "
                                        "within 0.2° until 1:35, then wavers (up to 10°) and parts from it at 2:18"), said)
        self.assertIn("180° at its end (6:60)".replace("6:60", h.clock(result["end_s"])), said)
        self.assertIn("DLIO's trajectory is wrong from 1:35 on", said)

    def test_one_bad_pose_is_not_a_lost_heading_but_wandering_is_said(self):
        result = self.compare(lambda t: np.where(np.abs(t - 200) < 0.5, 20.0, 2.5 * np.sin(t / 7.0)))
        self.assertIsNone(result["lost"])
        self.assertTrue(h.describe(result).startswith("DLIO's yaw wanders up to"))

    def test_nothing_to_compare_without_overlap(self):
        t_ie, R_ie, t_d, R_d = trajectories(lambda t: 0 * t)
        self.assertIsNone(h.compare(t_ie[:100], R_ie[:100], t_d[200:], R_d[200:], Rotation.identity()))
        self.assertIn("could not be compared", h.describe(None))


if __name__ == "__main__":
    unittest.main()
