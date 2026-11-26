#!/usr/bin/env python3
"""ie_tc stage: the mission's Inertial Explorer TC solution from its CPT7 receiver log.

A solution chosen for the receiver log comes first (utils/ie_runs.CHOSEN, since 2026-11-26: the Oxford logs with the OXFR
base at its ITRF2020 position and the best front lever arm): its export is copied into ie_tc/chosen/<run>/ and converted
as below, the bag copied from RAW moves to ie_tc/from_raw/, and the summary records the chosen run.

A solution made already is used, not made again: when the working copy's IE TC bag (copied from RAW) is byte for byte
the release bag of an earlier IE run (utils/ie_runs.py: the 3 Nov 2026 runs made every IE TC bag in RAW), that run read
this receiver log and both its directions read the log to the end, the bag stays as it is and the stage records where
it came from (<prefix>_cpt7_ie_tc_processing.json). Made from another receiver log is an error.

Otherwise Inertial Explorer runs on the host (box_auto/utils/ie_runner.py, licensed to that computer; the SmartNet login stays
there) and writes into ie_tc/ie/ of the working copy. This stage asks it, follows its console, checks that both
processing directions read the log to its end, converts the export (export_gps_gt_trajectory_bag.py, attitude in IE's
order) and writes <prefix>_cpt7_ie_tc.bag with the topics the release reads (/boxi/inertial_explorer/tc/..., the release
mapping's cpt7_ie_tc.bag), as the delivered IE TC bags have them. The IE TC bag copied from RAW (the 3 Nov 2026
delivery) moves to ie_tc/from_raw/ for comparison: the stages after this one read the new one.

Errors: no single receiver log (identical copies count as one), a position outside the SmartNet regions, no SmartNet
password saved (the explorer asks for it), IE failing or not reading the log to its end, an empty export."""
import json
import os
from pathlib import Path
import subprocess
import sys

from box_auto.utils import MISSION_DATA
from box_auto.utils import ie_runs
from box_auto.utils.ie_runner import EXPORT, LEVER_ARM_RFU_M, PROFILE, REGIONS, ask, region_of
from box_auto.utils.stage_status import StageError, run_stage

REPO = Path(__file__).resolve().parents[6]  # the repository (scripts/cpt7 -> grand_tour_box)
MAPPING = REPO / "box_utils/box_kleinkram/configs/grandtour_release_mapping.yaml"
CONVERTER = Path(__file__).resolve().with_name("export_gps_gt_trajectory_bag.py")
RELEASE_RATE_HZ = ie_runs.RELEASE_RATE_HZ  # the IE TC bags' rate in the release (the 3 Nov 2026 delivery)


def receiver_log(mission):
    """The mission's CPT7 receiver log (copies of one log, e.g. in ie/ and ie_l1/, are one)."""
    log = ie_runs.receiver_log(mission)
    if log is None:
        found = sorted(str(path.relative_to(mission)) for path in mission.rglob("*.LOG") if "ORIGINAL_FILES" not in path.parts)
        raise StageError(f"Expected one receiver .LOG in the working copy, found {found}")
    return log


def mission_position(mission):
    """(latitude, longitude): the median of the CPT7's own valid GNSS fixes, else the origin of an IE TC bag copied from
    RAW; None without either."""
    import rosbag
    fixes = []
    for path in sorted(mission.glob("*_nuc_cpt7*.bag")):
        with rosbag.Bag(str(path)) as bag:
            for _, message, _ in bag.read_messages(topics=["/gt_box/cpt7/gps/fix"]):
                if message.status.status >= 0 and abs(message.latitude) > 1e-6:
                    fixes.append((message.latitude, message.longitude))
    if fixes:
        return tuple(sorted(column)[len(column) // 2] for column in zip(*fixes))
    for path in sorted(mission.glob("*_cpt7_ie_tc*.bag")) + sorted((mission / "ie_tc" / "from_raw").glob("*.bag")):
        with rosbag.Bag(str(path)) as bag:
            topics = [t for t in bag.get_type_and_topic_info().topics if t.endswith("/inertial_explorer/tc/navsatfix_origin")]
            for _, message, _ in bag.read_messages(topics=topics[:1]):
                return message.latitude, message.longitude
    return None


def release_topics(source, destination):
    """The converter's bag with the release mapping's cpt7_ie_tc.bag topics only, named as the release reads them."""
    import rosbag
    import yaml
    rules = yaml.safe_load(MAPPING.read_text())["outputs"]["cpt7_ie_tc.bag"]
    renamed = {rule["topic"].replace("/boxi/", "/gt_box/", 1): rule["output_topic"] for rule in rules}
    counts = {}
    with rosbag.Bag(str(source)) as reader, rosbag.Bag(str(destination), "w", compression="lz4") as writer:
        for topic, message, stamp in reader.read_messages(topics=list(renamed), raw=True):
            writer.write(renamed[topic], message, stamp, raw=True)
            counts[renamed[topic]] = counts.get(renamed[topic], 0) + 1
    missing = sorted(set(renamed.values()) - set(counts))
    if missing:
        raise StageError("The converted IE TC bag lacks " + ", ".join(missing))
    return counts


def release_rate(export, rate_hz=RELEASE_RATE_HZ):
    """IE exports every IMU epoch (200 Hz); the IE TC bags of the release (the 3 Nov 2026 delivery, every mission's bag in
    RAW) hold 20 Hz. Keep the epochs on the 1/rate grid of GPS time: the full export moves to <name>.full.txt (not read by
    the converter), the export becomes its decimated copy. Returns (kept, all) epochs."""
    full = export.with_name(export.name[:-len(".txt")] + ".full.txt")
    os.replace(export, full)
    kept = total = 0
    with open(full) as source, open(export, "w") as target:
        target.write(source.readline())
        for line in source:
            total += 1
            try:
                t = float(line.split(",", 1)[0])
            except ValueError:
                continue
            if abs(t * rate_hz - round(t * rate_hz)) < 1e-3 * rate_hz:  # within 1 ms of the grid
                target.write(line)
                kept += 1
    return kept, total


def keep_from_raw(mission, prefix):
    """The IE TC bag copied from RAW and its statistics (named after the recording folder by the 3 Nov delivery) move to
    ie_tc/from_raw/, out of the way of the stages after this one (inspection expects one statistics file)."""
    for path in [mission / f"{prefix}_cpt7_ie_tc.bag", *sorted(mission.glob("*_cpt7_ie_tc_statistics.json"))]:
        if path.exists():
            (mission / "ie_tc" / "from_raw").mkdir(parents=True, exist_ok=True)
            os.replace(path, mission / "ie_tc" / "from_raw" / path.name)


def convert(mission, prefix, data):
    """Convert the IE TC export in data/ie (decimated to the release's 20 Hz, then the converter, attitude in IE's order)
    into <prefix>_cpt7_ie_tc.bag with the release topics; the IE TC bag and statistics there before (copied from RAW) move
    to ie_tc/from_raw/. Returns the bag and its topic counts."""
    export = data / "ie" / f"output_tc_{EXPORT}.txt"
    if export.is_file():
        kept, total = release_rate(export)
        if not kept:
            raise StageError(f"No epoch of the IE export lies on the {RELEASE_RATE_HZ} Hz grid ({total} epochs)")
    subprocess.run([sys.executable, str(CONVERTER)], cwd=str(data), check=True,
                   env=dict(os.environ, MISSION_DATA=str(data), GT_MISSION_PREFIX=prefix, MPLBACKEND="Agg"))
    converted = data / f"{prefix}_cpt7_ie_tc.bag"
    if not converted.is_file():
        raise StageError(f"The converter wrote no {converted.name}")
    final = mission / f"{prefix}_cpt7_ie_tc.bag"
    staged = data / ("release_" + final.name)
    counts = release_topics(converted, staged)
    keep_from_raw(mission, prefix)
    os.replace(staged, final)
    return final, counts


def use_chosen(report, mission, prefix, log, choice, summary):
    """The receiver log's chosen IE TC solution (utils/ie_runs.CHOSEN): its export, SBET, SMRMSG and KML are copied into
    ie_tc/chosen/<run>/ie (copies, the chosen folder is never written) and converted as after an IE run here."""
    import shutil
    run = Path(choice["run"])
    data = mission / "ie_tc" / "chosen" / run.name
    if data.exists():  # an earlier conversion of the same choice (this stage ran again): set aside, never deleted
        os.replace(data, data.with_name(f".{run.name}.earlier-{os.getpid()}"))
    (data / "ie" / "tc" / "Html").mkdir(parents=True)
    source = Path(choice["ie"])
    for name in (Path(choice["export"]).name, "tc/SBET_tc.OUT", "tc/SMRMSG_tc.OUT", "tc/Html/ie_tc.GE.kml", "tc/ie_tc.ftl", "tc/ie_tc.rtl"):
        if not (source / name).is_file():
            raise StageError(f"The chosen IE TC solution {run} lacks ie/{name}")
        shutil.copy2(source / name, data / "ie" / name)
    report.info(f"IE TC: the chosen solution for receiver log {log.name}: {run} (base {choice['station']}, "
                f"{choice['base_coordinate_source']}; {choice['lever_arm']}; {choice['fixed_pct']} % fixed). "
                "Inertial Explorer is not run again.")
    final, counts = convert(mission, prefix, data)
    report.output(final, ", ".join(f"{topic.rsplit('/', 1)[1]} {count}" for topic, count in sorted(counts.items())))
    statistics = data / f"{prefix}_cpt7_ie_tc_statistics.json"
    if statistics.is_file():
        os.replace(statistics, mission / statistics.name)
        report.output(mission / statistics.name)
    summary.write_text(json.dumps(dict(chosen=choice, receiver_log=str(log.relative_to(mission)), topics=counts, release_rate_hz=RELEASE_RATE_HZ,
                                       from_raw_kept=(mission / "ie_tc" / "from_raw" / final.name).is_file()), indent=1) + "\n")
    report.output(summary)


def main(report):
    mission = Path(MISSION_DATA)
    markers = sorted(mission.glob("*__original__*.yml"))
    if len(markers) != 1:
        raise StageError(f"Expected one mission marker (*__original__*.yml), found {len(markers)}")
    prefix = markers[0].name.split("__original__", 1)[0]
    channel = os.environ.get("GT_IE_CHANNEL")
    if not channel:
        raise StageError("The IE runner is not available here: GT_IE_CHANNEL is not set (the runner runs on the host, with the "
                         "explorer's launcher or as python3 -m box_auto.utils.ie_runner serve)")
    log = receiver_log(mission)
    summary = mission / f"{prefix}_cpt7_ie_tc_processing.json"
    existing = sorted(mission.glob("*_cpt7_ie_tc.bag"))
    origin = ie_runs.made_by(existing[0], log) if len(existing) == 1 else None
    if origin and origin["same_receiver_log"] is False:
        raise StageError(f"{existing[0].name} was made from another receiver log ({', '.join(origin['receiver_logs'])} in "
                         f"{origin['run']}), not {log.name}: it belongs to another recording")
    choice = ie_runs.chosen(log)
    if choice is not None:
        use_chosen(report, mission, prefix, log, choice, summary)
        return
    if origin and origin["passes_complete"]:
        report.info(f"IE TC made already: {existing[0].name} is the release bag of {origin['run']} (same SHA-256)"
                    + (", from this receiver log" if origin["same_receiver_log"] else "") + ", both directions read to the "
                    "end. Inertial Explorer is not run again.")
        summary.write_text(json.dumps(dict(reused=origin, receiver_log=str(log.relative_to(mission)), bag=existing[0].name),
                                      indent=1) + "\n")
        report.output(summary)
        return
    position = mission_position(mission)
    region = region_of(*position) if position else None
    if region is None:
        raise StageError(f"No SmartNet region for this mission's position {position} (Switzerland or the UK)")
    report.info(f"Receiver log {log.relative_to(mission)}; base station from {REGIONS[region]['label']} SmartNet "
                f"({REGIONS[region]['server']}); profile {PROFILE}, front lever arm fixed (RFU) {LEVER_ARM_RFU_M} m")

    record = ask(channel, mission, log, region, progress=lambda line: print(line, flush=True))
    if record.get("state") == "failed":
        if record.get("kind") == "no_login":
            raise StageError(record["error"] + " (in the explorer: the key button at the bottom left, or SmartNet login on this stage; then Continue)")
        raise StageError("The IE runner refused: " + str(record.get("error")))
    folder = mission / "ie_tc" / "ie"
    if record.get("returncode") != 0:
        raise StageError(f"Inertial Explorer failed (exit {record.get('returncode')}): "
                         + ("; ".join(record.get("errors", [])[:3]) or "see ie_tc/ie/console.log"))
    for suffix, direction in (("ftl", "forward"), ("rtl", "reverse")):
        text = (folder / "tc" / f"ie_tc.{suffix}").read_text(errors="replace") if (folder / "tc" / f"ie_tc.{suffix}").is_file() else ""
        if "End-of-file Reached" not in text or "FATAL ERROR" in text:
            raise StageError(f"The {direction} TC pass did not read the receiver log to its end (ie_tc/ie/tc/ie_tc.{suffix})")
    export = folder / f"output_tc_{EXPORT}.txt"
    if not export.is_file() or export.stat().st_size == 0:
        raise StageError(f"Inertial Explorer wrote no export ({export.name})")
    report.info(f"Inertial Explorer done in {record.get('seconds')} s")

    final, counts = convert(mission, prefix, mission / "ie_tc")
    report.output(final, ", ".join(f"{topic.rsplit('/', 1)[1]} {count}" for topic, count in sorted(counts.items())))
    statistics = mission / "ie_tc" / f"{prefix}_cpt7_ie_tc_statistics.json"
    if statistics.is_file():
        os.replace(statistics, mission / statistics.name)
        report.output(mission / statistics.name)
    summary.write_text(json.dumps(dict(receiver_log=str(log.relative_to(mission)), region=region, server=record.get("server"),
                                       username=record.get("username"), profile=PROFILE, lever_arm_fixed_rfu_m=LEVER_ARM_RFU_M, release_rate_hz=RELEASE_RATE_HZ,
                                       seconds=record.get("seconds"), command=record.get("command"), topics=counts,
                                       from_raw_kept=(mission / "ie_tc" / "from_raw" / final.name).is_file()), indent=1) + "\n")
    report.output(summary)


if __name__ == "__main__":
    raise SystemExit(run_stage("ie_tc", main))
