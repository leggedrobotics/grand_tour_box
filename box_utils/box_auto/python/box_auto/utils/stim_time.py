"""STIM stamps corrected for the driver's FIFO slips.

After a lost serial datagram the STIM driver pairs every following sample with the stamp of the one before: from that
sample on the stamps are one sample period (2 ms) early, and each further slip adds another. The RAW checker reports
the slips ("Capture clock steps"). Processing takes them from the recording's stim entry in the mission registry
(box_auto/cfg/missions.yaml: offset_ns and the first stamp after each slip with the time to add from there on); the
measurement tables on the SSD (merged/STIM_TIME*.json, read by stim_time_offset.py) hold the same values with their
checks against the ADIS.
"""
from bisect import bisect_right
from itertools import accumulate
import json
from pathlib import Path


def recording_names(stim_bag):
    """Names the STIM bag's recording goes by: its file prefix, and the original recording name the merge left next to
    it (<prefix>__original__<name>.yml/.txt), since merged working copies carry a UTC prefix instead."""
    folder, prefix = Path(stim_bag).parent, Path(stim_bag).name.split("_jetson_stim")[0]
    originals = [m.name.split("__original__", 1)[1].rsplit(".", 1)[0] for m in sorted(folder.glob(prefix + "__original__*"))]
    return [prefix] + originals


def entry_by_names(table_path, names):
    """(key, entry) of the first name that is a table key or an entry's alias; (None, None)."""
    table = json.loads(Path(table_path).read_text())["recordings"]
    for name in names:
        if name in table:
            return name, table[name]
        for key, entry in table.items():
            if name in entry.get("aliases", []):
                return key, entry
    return None, None


def recording_entry(table_path, stim_bag):
    """(key, entry) of the recording a STIM bag belongs to: by any of its names or an entry's aliases; (None, None)."""
    return entry_by_names(table_path, recording_names(stim_bag))


def slip_correction(table_path, stim_bag):
    """Function of a recorded STIM stamp (ns) giving the ns to add, for the recording this STIM bag belongs to; None
    when the table lists no slips for it."""
    return slips_from_entry(recording_entry(table_path, stim_bag)[1])


def stim_offset_ns(entry):
    """The recording's constant STIM offset (ns to add after the slips), None when the entry has none: a registry stim
    entry's offset_ns, or a measurement table entry's offset.add_ns."""
    entry = entry or {}
    if "offset_ns" in entry:
        return None if entry["offset_ns"] is None else int(entry["offset_ns"])
    offset = entry.get("offset")
    return int(offset["add_ns"]) if offset else None


def slips_from_entry(entry):
    if not entry or not entry.get("slips"):
        return None
    slips = sorted((int(slip["stamp_ns"]), int(slip["add_ns"])) for slip in entry["slips"])
    starts, totals = [start for start, _ in slips], list(accumulate(add for _, add in slips))

    def correction(stamp_ns):
        k = bisect_right(starts, stamp_ns)
        return totals[k - 1] if k else 0

    return correction
