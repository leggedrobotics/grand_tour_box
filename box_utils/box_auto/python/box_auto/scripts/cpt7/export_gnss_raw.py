#!/usr/bin/env python3
"""Raw GNSS measurements of the CPT7 receiver as RINEX 3.04, from its own log, else from the live driver's bag.

Source: the receiver log (*.LOG in the working copy; identical copies in ie/ and ie_l1/ count as one), else the raw
receiver messages the driver forwarded into the recording (/gt_box/cpt7/oem7raw in *_nuc_cpt7*.bag: RANGE, sometimes
without ephemerides, e.g. ETNA).

Writes <prefix>_cpt7_gnss_raw.obs (1 Hz pseudorange, carrier phase, Doppler and C/N0 per satellite and signal, as the
receiver measured them: no SBAS, base station or Inertial Explorer corrections), <prefix>_cpt7_gnss_raw.nav (the broadcast
GPS, Galileo and BeiDou ephemerides the receiver decoded, when the source has them) and <prefix>_cpt7_gnss_raw.json:
counts per system, CRC failures, and a check against the IE TC solution: single-point positions per constellation from
these pseudoranges and ephemerides (OK under 30 m median, CHECK to 100 m, FAIL beyond: a decoding error would be
kilometres). A working copy with neither source gets only the JSON, saying so.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

from box_auto.utils import MISSION_DATA
from box_auto.utils import novatel_gnss as ng
from box_auto.utils.stage_status import run_stage

IE_TC = ("*_cpt7_ie_tc.bag", "/boxi/inertial_explorer/tc/navsatfix")
LIVE = ("*_nuc_cpt7*.bag", "/gt_box/cpt7/oem7raw")


def source(mission, log=None):
    """(raw receiver bytes or a log path, description) of the working copy, or (None, why)."""
    import hashlib
    if log is not None:
        return log, f"receiver log {log.name}"
    logs = sorted(path for path in Path(mission).rglob("*.LOG") if "ORIGINAL_FILES" not in path.parts)
    if logs:
        digests = {hashlib.sha256(path.read_bytes()).hexdigest() for path in logs}
        if len(digests) > 1:
            raise SystemExit(f"Several different receiver logs in {mission}: {[str(p) for p in logs]}")
        return logs[0], f"receiver log {logs[0].name}" + (f" ({len(logs)} identical copies)" if len(logs) > 1 else "")
    import rosbag
    bags = sorted(path for path in Path(mission).glob(LIVE[0]) if "post_processed" not in path.name)
    chunks = []
    for path in bags:
        with rosbag.Bag(str(path)) as bag:
            chunks += [(t.to_nsec(), bytes(m.message_data)) for _, m, t in bag.read_messages(topics=[LIVE[1]])]
    if chunks:
        return b"".join(data for _, data in sorted(chunks, key=lambda item: item[0])), \
            f"live driver bag {', '.join(p.name for p in bags)} ({LIVE[1]})"
    return None, "no receiver .LOG and no forwarded receiver messages in the working copy"
CHECKS = (("G", ("1C", "2W")), ("G", "1C"), ("E", ("1C", "7Q")), ("E", "1C"), ("C", "2I"))


def prefix_of(mission):
    markers = sorted(Path(mission).glob("*__original__*.yml"))
    return markers[0].name.split("__original__", 1)[0] if len(markers) == 1 else Path(mission).name


def position_check(found, mission, every=2):
    """Single-point position error (horizontal median/p95, vertical median, m) per system and signal against IE TC."""
    import rosbag
    bags = sorted(Path(mission).glob(IE_TC[0]))
    if len(bags) != 1:
        return dict(status="N/A", why="no IE TC solution in the working copy")
    times, truth = [], []
    with rosbag.Bag(str(bags[0])) as bag:
        for _, message, _ in bag.read_messages(topics=[IE_TC[1]]):
            times.append(message.header.stamp.to_sec())
            truth.append(ng.ecef_from_llh(message.latitude, message.longitude, message.altitude))
    if not times:
        return dict(status="N/A", why=f"{bags[0].name} has no {IE_TC[1]}")
    times, truth = np.array(times), np.array(truth)
    epochs, index = ng.attach_wavelengths(found), ng.index_ephemerides(ng.ephemerides(found))
    approx = truth[len(truth) // 2]
    lat, lon = math.atan2(approx[2], math.hypot(approx[0], approx[1])), math.atan2(approx[1], approx[0])
    enu = np.array([[-math.sin(lon), math.cos(lon), 0.0],
                    [-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)],
                    [math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)]])
    results = {}
    for system, combination in CHECKS:
        errors = []
        for epoch in epochs[::every]:
            solution = ng.single_point(epoch, index, system, combination, approx)
            if solution is None:
                continue
            unix = ng.unix_seconds(epoch[0], epoch[1])
            k = int(np.argmin(np.abs(times - unix)))
            if abs(times[k] - unix) <= 0.2:
                errors.append(enu @ (solution[0] - truth[k]))
        name = f"{system} {'+'.join(combination) if isinstance(combination, tuple) else combination}"
        if errors:
            e = np.array(errors)
            horizontal = np.hypot(e[:, 0], e[:, 1])
            results[name] = dict(epochs=len(e), horizontal_median_m=round(float(np.median(horizontal)), 2),
                                 horizontal_p95_m=round(float(np.percentile(horizontal, 95)), 2),
                                 up_median_m=round(float(np.median(e[:, 2])), 2))
    worst = max((r["horizontal_median_m"] for r in results.values()), default=None)
    # Open sky gives 1-3 m (single frequency more in height), courtyards and street canyons some tens of metres; a
    # decoding or time-tag error is kilometres.
    status = "N/A" if worst is None else "OK" if worst < 30 else "CHECK" if worst < 100 else "FAIL"
    return dict(status=status, reference=bags[0].name, systems=results,
                why="" if status == "OK" else "no constellation had 5 satellites" if worst is None else
                f"a constellation's single-point position is {worst} m off (median)" + (": decoding or time tags wrong"
                                                                                       if status == "FAIL" else ""))


def main(report):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--log", type=Path, help="NovAtel receiver .LOG (default: the single *.LOG in the working copy)")
    args = parser.parse_args()
    mission = Path(MISSION_DATA)
    prefix = prefix_of(mission)
    summary_path = mission / f"{prefix}_cpt7_gnss_raw.json"
    raw, description = source(mission, args.log)
    if raw is None:
        summary_path.write_text(json.dumps(dict(status="N/A", why=description), indent=1) + "\n")
        report.output(summary_path, description)
        return
    found, failed = ng.messages(raw)
    epochs, codes = ng.observations(found)
    ephemerides = ng.ephemerides(found)
    version = next((body for message_id, _, _, body in found if message_id == ng.MESSAGES["VERSION"]), b"")
    firmware = version[24:40].split(b"\0")[0].decode(errors="replace") if version else ""
    serial = Path(raw).name.split("_")[0] if isinstance(raw, Path) else ""
    summary = dict(source=description, crc_failures=failed, epochs=len(epochs), signals_per_system={s: c for s, c in codes.items()},
                   observations_per_system=dict(Counter(sat[0] for _, _, sats in epochs for sat in sats)),
                   ephemerides_per_system=dict(Counter(e["system"] for e in ephemerides)))
    obs_path, nav_path = mission / f"{prefix}_cpt7_gnss_raw.obs", mission / f"{prefix}_cpt7_gnss_raw.nav"
    if epochs:
        ng.write_rinex_obs(obs_path, epochs, codes, receiver=(serial, "NOVATEL CPT7", firmware), marker=prefix,
                           approx_xyz=ng.first_fix(found))
        summary.update(first_utc_unix=ng.unix_seconds(*epochs[0][:2]), last_utc_unix=ng.unix_seconds(*epochs[-1][:2]))
        report.output(obs_path, f"{len(epochs)} epochs, signals {codes}")
    if ephemerides:
        ng.write_rinex_nav(nav_path, ephemerides)
        report.output(nav_path, f"{len(ephemerides)} broadcast ephemerides")
    else:
        summary["navigation"] = "no broadcast ephemerides in the source: use the IGS broadcast navigation files (BRDC) of the day"
    summary["position_check"] = position_check(found, mission) if epochs and ephemerides else dict(
        status="N/A", why="no observations or no ephemerides in the receiver log (indoors?)")
    summary_path.write_text(json.dumps(summary, indent=1) + "\n")
    report.output(summary_path, "position check: " + summary["position_check"]["status"])
    if failed:
        report.warning(f"{failed} receiver log messages failed their CRC and were skipped")
    if summary["position_check"]["status"] == "CHECK":
        report.warning("position check: " + summary["position_check"]["why"])
    if summary["position_check"]["status"] == "FAIL":
        raise SystemExit(summary["position_check"]["why"])


if __name__ == "__main__":
    raise SystemExit(run_stage("cpt7_gnss_raw", main))
