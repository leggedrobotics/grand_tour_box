#!/usr/bin/env python3
"""Measure the STIM's constant time offset per recorded mission against the CPT7 (from its receiver log), and the ADIS
against the same CPT7, for the STIM time table (grandtour merged/STIM_TIME_v2.json, see utils/stim_time.py).

The STIM driver's FIFO slips during a recording are undone first (from the existing table). What remains is constant
per recording: the STIM's own delay plus 0, 1 or 2 sample periods from slips before the recording started. The CPT7
reference is the IMU of the receiver's .LOG (RAWIMUSX), converted by cpt7/export_raw_imu_bag.py exactly as the
processing stage cpt7_raw_imu does. Reads RAW in place; writes only below --work.

  stim_time_offset.py --recording <RAW recording folder> [--log <receiver .LOG>] --table merged/STIM_TIME.json \\
      --work <scratch folder> --output <json>
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

import numpy as np

from box_auto.utils.imu_frames import read_imu
from box_auto.utils.stim_offset import measure
from box_auto.utils.stim_time import recording_entry, slips_from_entry

SCRIPTS = Path(__file__).resolve().parents[1]
STIM_TOPIC, ADIS_TOPIC = "/gt_box/stim320/imu", "/gt_box/adis16475_node/imu"
CPT7_TOPIC = "/gt_box/cpt7/offline_from_novatel_logs/imu"
LOG_NAME = re.compile(r"NMZT\w+?_(?:\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}|\d{3})(?![\w-])")


def recorded_bags(folder, group):
    """The recording's own bags of one group (splits in order), not merged-copy originals or derived bags."""
    pattern = re.compile(rf"_jetson_{group}(_\d+)?\.bag$|_nuc_{group}(_\d+)?\.bag$")
    bags = [p for p in Path(folder).rglob("*.bag") if pattern.search(p.name) and "ORIGINAL_FILES" not in p.parts]
    return sorted(bags, key=lambda p: (len(p.name), p.name))


def one_file(paths):
    """The file when all paths are copies of the same file (same size and SHA-256), else None."""
    paths = sorted(set(paths), key=lambda p: (len(p.parts), str(p)))
    if not paths or len({p.stat().st_size for p in paths}) != 1:
        return None
    if len(paths) > 1 and len({hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}) != 1:
        return None
    return paths[0]


def receiver_log(folder, raw_root):
    """The recording's CPT7 receiver .LOG: inside the folder (ie/), else the one the campaign notes name for it
    (identical copies in several places count as one)."""
    inside = one_file([p for p in Path(folder).rglob("*.LOG") if LOG_NAME.match(p.name) and "ORIGINAL_FILES" not in p.parts])
    if inside:
        return inside, "in the recording folder"
    name, current = Path(folder).name, Path(folder)
    while current != raw_root and raw_root in current.parents:
        current = current.parent
        for notes in sorted(current.glob("*.txt")):
            for line in notes.read_text(errors="replace").splitlines():
                tokens = line.replace("--->", " ").split()
                if name in tokens and LOG_NAME.search(line):
                    log_name = LOG_NAME.search(line).group(0) + ".LOG"
                    found = one_file([p for p in current.rglob(log_name) if not p.name.startswith("(")])
                    if found:
                        return found, f"named in {notes.relative_to(raw_root)}"
    return None, "no receiver .LOG found"


def cpt7_reference(log, cpt7_bags, work):
    """The CPT7 IMU (receiver time) as the processing stage builds it, in work/; None and why on failure."""
    sys.path.insert(0, str(SCRIPTS / "cpt7"))
    from novatel_log_rawimusx import rawimusx_lines
    work.mkdir(parents=True, exist_ok=True)
    ascii_path, bag = work / (log.stem + "_RAWIMUSX.ASCII"), work / "cpt7_raw_imu.bag"
    if not bag.exists():
        lines = list(rawimusx_lines(log.read_bytes()))
        if not lines:
            return None, f"no RAWIMUSX records in {log.name}"
        ascii_path.write_text("".join(lines))
        command = [sys.executable, str(SCRIPTS / "cpt7/export_raw_imu_bag.py"), "--mission-data", str(work),
                   "--skip_verify", "--output_bag", str(bag)] + [arg for b in cpt7_bags for arg in ("--reference-bag", str(b))]
        done = subprocess.run(command, capture_output=True, text=True)
        if done.returncode or not bag.exists():
            return None, "export_raw_imu_bag failed: " + (done.stderr or done.stdout).strip().splitlines()[-1:][0]
    return bag, f"RAWIMUSX of {log.name}"


def load(bags, topic):
    parts = [read_imu(b, topic) for b in bags]
    parts = [p for p in parts if len(p[0])]
    if not parts:
        return None, None
    t, gyro = np.concatenate([p[0] for p in parts]), np.concatenate([p[1] for p in parts])
    order = np.argsort(t, kind="stable")
    return t[order], gyro[order]


def run(folder, log, table, work, raw_root, stim_bags=None, adis_bags=None):
    """One recording; stim_bags/adis_bags replace the folder's own (the corrected *_retimed / *_stepfixed copies)."""
    folder = Path(folder)
    row = dict(recording=str(folder.relative_to(raw_root)) if raw_root in folder.parents else str(folder))
    stim_bags = stim_bags or recorded_bags(folder, "stim_stepfixed") or recorded_bags(folder, "stim")
    adis_bags, cpt7_bags = adis_bags or recorded_bags(folder, "adis"), recorded_bags(folder, "cpt7")
    row.update(stim_bags=[b.name for b in stim_bags], adis_bags=[b.name for b in adis_bags])
    if not stim_bags:
        return dict(row, ok=False, why="no STIM bag")
    key, entry = recording_entry(table, stim_bags[0]) if table else (None, None)
    corrected = any(tag in stim_bags[0].name for tag in ("stepfixed", "retimed"))  # their slips are already undone
    slips = None if corrected else slips_from_entry(entry)
    row.update(table_key=key, slips_undone=len(entry["slips"]) if slips and entry else 0, corrected_copy=corrected)
    stim_t, stim_g = load(stim_bags, STIM_TOPIC)
    if stim_t is None:
        return dict(row, ok=False, why="STIM bag without samples")
    if slips:
        stim_t = stim_t + np.array([slips(int(round(s * 1e9))) for s in stim_t]) * 1e-9
    adis_t, adis_g = load(adis_bags, ADIS_TOPIC) if adis_bags else (None, None)
    if log is None:
        log, row["log_source"] = receiver_log(folder, raw_root)
    else:
        log, row["log_source"] = Path(log), "given"
    row["receiver_log"] = str(log) if log else None
    reference, why = cpt7_reference(log, cpt7_bags, Path(work)) if log else (None, row["log_source"])
    row["reference"] = why
    if reference is not None:
        ref_t, ref_g = load([reference], CPT7_TOPIC)
        row["stim_vs_cpt7"] = measure(ref_t, ref_g, stim_t, stim_g)
        if adis_t is not None:
            row["adis_vs_cpt7"] = measure(ref_t, ref_g, adis_t, adis_g)
    if adis_t is not None:
        row["stim_vs_adis"] = measure(adis_t, adis_g, stim_t, stim_g)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--recording", type=Path, required=True)
    parser.add_argument("--log", type=Path)
    parser.add_argument("--table", type=Path, help="STIM time table with the slips (merged/STIM_TIME.json)")
    parser.add_argument("--work", type=Path, required=True, help="Scratch folder for the CPT7 reference")
    parser.add_argument("--raw-root", type=Path, default=Path("/media/tutuna/grandtour"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--stim-bag", type=Path, action="append", help="Use these STIM bags (e.g. *_stim_retimed.bag)")
    parser.add_argument("--adis-bag", type=Path, action="append", help="Use these ADIS bags")
    args = parser.parse_args()
    row = run(args.recording, args.log, args.table, args.work, args.raw_root, args.stim_bag, args.adis_bag)
    args.output.write_text(json.dumps(row, indent=1) + "\n")
    summary = {k: row[k].get("lag_ms", row[k].get("why")) for k in ("stim_vs_cpt7", "adis_vs_cpt7", "stim_vs_adis") if k in row}
    print(row["recording"], summary, row.get("reference"))


if __name__ == "__main__":
    main()
