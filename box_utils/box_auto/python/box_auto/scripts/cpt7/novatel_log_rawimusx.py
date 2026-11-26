#!/usr/bin/env python3
"""Write the CPT7 receiver log's RAWIMUSX records as NovAtel ASCII (*_RAWIMUSX.ASCII), the input of export_raw_imu_bag.py.

NovAtel Convert (Windows) is not needed: each binary RAWIMUSX record (message 1462, short header) is printed as the
short-ASCII line NovAtel writes, CRC included, so the file is byte-identical to NovAtel's conversion (checked on
NMZT24120004N_215.LOG, 49,500 records). Reads the .LOG only; refuses to overwrite.

Usage: novatel_log_rawimusx.py [--log PATH] [--output PATH]
Default: the single *.LOG under MISSION_DATA (receiver logs sit in ie/ next to the Inertial Explorer project), written to
MISSION_DATA/<log name>_RAWIMUSX.ASCII.
"""
import argparse
import hashlib
from pathlib import Path
import struct

from box_auto.utils import MISSION_DATA
from box_auto.utils.atomic_file import atomic_output
from box_auto.utils.stage_status import StageError, run_stage

SYNC, RAWIMUSX = b"\xaa\x44\x13", 1462


def _table():
    table = []
    for value in range(256):
        for _ in range(8):
            value = (value >> 1) ^ 0xEDB88320 if value & 1 else value >> 1
        table.append(value)
    return table


TABLE = _table()


def crc32(text):
    """NovAtel's CRC32 (start 0, no final inversion) over the ASCII between '%' and '*'."""
    crc = 0
    for byte in text:
        crc = TABLE[(crc ^ byte) & 0xFF] ^ (crc >> 8)
    return crc


def rawimusx_lines(data):
    index = 0
    while True:
        index = data.find(SYNC, index)
        if index < 0:
            return
        length, message, week, milliseconds = struct.unpack_from("<BHHI", data, index + 3)
        end = index + 12 + length
        if message == RAWIMUSX and length == 40 and end + 4 <= len(data):
            info, kind, gnss_week, seconds, status, *axes = struct.unpack_from("<BBHdI6i", data, index + 12)
            body = (f"RAWIMUSXA,{week},{milliseconds / 1000:.3f};{info:02x},{kind},{gnss_week},{seconds:.6f},{status:08x},"
                    + ",".join(str(axis) for axis in axes))
            yield f"%{body}*{crc32(body.encode()):08x}\r\n"
            index = end + 4
        else:
            index += 3


def main(report):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--log", type=Path, help="NovAtel receiver .LOG (default: the single *.LOG under MISSION_DATA)")
    parser.add_argument("--output", type=Path, help="ASCII to write (default: MISSION_DATA/<log name>_RAWIMUSX.ASCII)")
    args = parser.parse_args()
    log = args.log
    if log is None:
        logs = sorted(path for path in Path(MISSION_DATA).rglob("*.LOG") if "ORIGINAL_FILES" not in path.parts)
        # copies of one receiver log (ie/ and ie_l1/) are one log; different logs are an error
        if not logs or len({hashlib.sha256(path.read_bytes()).hexdigest() for path in logs}) != 1:
            raise StageError(f"Expected one receiver .LOG under {MISSION_DATA}, found {len(logs)}: {[str(p) for p in logs]}")
        log = logs[0]
        if len(logs) > 1:
            report.info(f"{len(logs)} identical copies of {log.name}; using {log}")
    output = args.output or Path(MISSION_DATA) / (log.stem + "_RAWIMUSX.ASCII")
    lines = list(rawimusx_lines(log.read_bytes()))
    if not lines:
        raise StageError(f"No RAWIMUSX records in {log}")
    with atomic_output(output, overwrite=False) as pending:  # a stopped run leaves no partial file behind
        with open(pending, "x", newline="") as handle:
            handle.writelines(lines)
    report.output(output, f"{len(lines):,} RAWIMUSX records from {log.name}")


if __name__ == "__main__":
    raise SystemExit(run_stage("cpt7_rawimusx", main))
