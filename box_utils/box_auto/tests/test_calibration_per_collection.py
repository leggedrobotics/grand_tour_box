"""One calibration per collection: every recording of a collection must get the same box calibration bag
(update_calibration.py: newest validity_start before the recording) and the same extrinsic corrections
(cfg/extrinsic_corrections.yaml). The calibration may only change between collections, or inside one for a physical
reason (e.g. a broken prism), which must then be listed in ALLOWED_CHANGES with the reason.

Collection spans are the first and last recording start (UTC) of each 2025-26 collection, from the bags on the grandtour
SSD (scan 2026-11-23, incl. tests, lab tests, calibration and robot-only recordings). The 2024 tour is out of scope: its
per-session calibration files stay as the 2024 release used them (user, 2026-11-23: "don't mix old 2024 runs")."""
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path

import rosbag
import yaml

from box_auto.utils import tf_corrections

HERE = Path(__file__).resolve().parent
CORRECTIONS = HERE.parent / "cfg" / "extrinsic_corrections.yaml"
CALIBRATIONS = HERE.parents[2] / "box_calibration" / "box_calibration" / "calibration"
UTC = timezone.utc

COLLECTIONS = {
    "boxi_etna": ("2025-05-29-18-21-25", "2025-06-06-11-06-17"),
    "oxford_trials": ("2025-09-12-15-37-09", "2025-09-16-22-15-08"),
    "06_feb_chiyun_second_day": ("2026-02-06-10-34-47", "2026-02-06-16-07-01"),
}
ALLOWED_CHANGES = {}  # {collection: {correction or bag name: reason}}


def _t(s):
    return datetime.strptime(s, "%Y-%m-%d-%H-%M-%S").replace(tzinfo=UTC)


def _bags():
    starts = {}
    for path in sorted(CALIBRATIONS.glob("*tf_static_metadata_new_*.bag")):
        with rosbag.Bag(str(path)) as bag:
            meta = yaml.safe_load(next(m for _, m, _ in bag.read_messages(topics=["/calibration_metadata"])).data)
        starts.setdefault(meta["validity_start"], []).append(path.name)
    return starts


def _bag_at(starts, moment):
    earlier = [s for s in starts if _t(s) < moment]  # update_calibration.py: strictly before the recording
    return starts[max(earlier, key=_t)][0] if earlier else None


class CalibrationPerCollection(unittest.TestCase):
    def test_one_calibration_per_collection(self):
        starts = _bags()
        entries = tf_corrections.load_corrections(CORRECTIONS)
        boundaries = [_t(s) + timedelta(seconds=1) for s in starts] + [e["_from"] for e in entries] + [e["_until"] + timedelta(seconds=1) for e in entries]
        problems = {}  # every collection is checked before failing
        for name, (first, last) in COLLECTIONS.items():
            a, b = _t(first), _t(last)
            moments = sorted(set([a, b] + [x for x in boundaries if a < x <= b]))
            seen = {}
            for m in moments:
                state = (_bag_at(starts, m), tuple(sorted(e["name"] for e in tf_corrections.select(entries, m))))
                seen.setdefault(state, m)
            if len(seen) > 1:
                allowed = ALLOWED_CHANGES.get(name, {})
                differing = set()
                states = list(seen)
                for s in states[1:]:
                    differing |= ({states[0][0], s[0]} - {None}) if s[0] != states[0][0] else set()
                    differing |= set(states[0][1]) ^ set(s[1])
                unexplained = sorted(differing - set(allowed))
                if unexplained:
                    problems[name] = "; ".join(f"from {m:%Y-%m-%d %H:%M} {s}" for s, m in sorted(seen.items(), key=lambda kv: kv[1]))
        self.assertEqual(problems, {}, "calibration changes inside a collection")


if __name__ == "__main__":
    unittest.main()
