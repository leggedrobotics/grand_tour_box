#!/usr/bin/env python3
"""Ledger stage "mcap_export": the mission's release-input bags as MCAP (ROS 2 profile, CDR) in <mission>/mcap/.

Which bags: the ones the release mapping (box_kleinkram/configs/grandtour_release_mapping.yaml) reads, selected as the
release export selects its inputs (release_export.release_input_bags): radar inputs only with the mission's radar
setting (postprocessing.yaml), inputs the mission profile marks as not recorded (known_gaps.json) left out. An input
the release expects but the working copy lacks makes the stage WARNING.

Each bag is converted by special/generizableROS2conversion.py in its conda environment (rosbags 0.10, mcap 1.3;
--python, default $GT_ROS2_CONVERT_PYTHON or the boxi_ros2_convert environment) at zstd level 3 (--level), several
bags side by side (--jobs, largest first; one process per bag, about 0.1-1 GB each). A bag is written to
mcap/.<name>.mcap.partial and renamed to mcap/<name>.mcap only after this check of the finished file:
  - every message of the bag was read (per topic, against the bag's index) and none was left out;
  - the MCAP reads back completely (every chunk decompressed, CRCs checked) and its summary counts are what it holds;
  - per topic it holds as many messages as the bag (minus TF messages without any transform, dropped by design);
    a split type (AnymalState, SEA readings) at most as many per derived topic, and nothing else.
An existing mcap/<name>.mcap is kept as it is (reported as skipped). Per-bag logs: mcap/logs/<name>.log; the summary
(sizes, messages, seconds per bag): mcap/mcap_export.json. "Further compress" in the web explorer
(general/mcap_recompress.py) can later rewrite the files at a higher level.

  python3 mcap_export.py [--jobs N] [--level 3] [--group early|dlio|final]   (MISSION_DATA = the working copy)
Groups (the ledger runs one stage per group, each as soon as its bags are final): "early" converts every release-input
bag that none of the LATE patterns names (all made before DLIO; stage mcap_export_early), "dlio" the DLIO bag
(mcap_export_dlio), "final" (default; stage mcap_export) the rest. Early and dlio write mcap/mcap_export_<group>.json and
run their conversions at a lower CPU priority (DLIO plays its bag in real time beside them); final takes their MCAPs as
made (checked when they were written; refused if the bag changed since) and writes the summary of all of them.

dubendorf_1 (2026-11-11, 8 side by side): 36 bags, 39.1 GB -> 31.7 GB of MCAP in 223 s (the longest bag,
lpc_depth_cameras, 223 s); the earlier level-19 export took 54 min.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import subprocess
import sys
import time

CONVERTER = Path(__file__).resolve().parents[1] / "special" / "generizableROS2conversion.py"
CONVERT_PYTHON = os.environ.get("GT_ROS2_CONVERT_PYTHON", "/home/tutuna/anaconda3/envs/boxi_ros2_convert/bin/python")
LEVEL = 3
OUT = "mcap"
SUMMARY = "mcap_export.json"
SPLIT_KINDS = ("astate", "sear")  # one ROS 1 message becomes messages on several derived topics
# The bags of the groups that cannot convert early (by file name): what DLIO, the public TF, the deskewing and the
# anonymization make. Every other release input is final before DLIO starts (mission_ledger.MCAP_LATE).
LATE = {"dlio": ("*_hesai_dlio.bag",), "final": ("*_anon.bag", "*_tf_minimal.bag", "*_tf_model.bag", "*_undist.bag")}
STAGE = {"early": "mcap_export_early", "dlio": "mcap_export_dlio", "final": "mcap_export"}


def group_of(name):
    """The group whose stage converts a bag (or a release pattern) of this file name."""
    from fnmatch import fnmatch
    return next((group for group, patterns in LATE.items() if any(fnmatch(name, pattern) for pattern in patterns)), "early")


def group_summary(folder, group):
    return folder / f"mcap_export_{group}.json"


def default_jobs():
    return max(1, min(8, (os.cpu_count() or 2) // 2))


# ------------------------------------------------------------------------------------------- worker (conda python)
def verify(index, report, partial):
    """Raise unless the finished .partial holds what the bag holds (see the module text); returns the counts."""
    from mcap.reader import make_reader
    from mcap.records import DataEnd, Message
    from mcap.stream_reader import StreamReader

    problems = []
    if report.get("left_out"):
        problems.append(f"messages not converted: {report['left_out']}")
    read = report["read"]
    for topic, count in sorted(index.items()):
        if read.get(topic, 0) != count:
            problems.append(f"{topic}: {read.get(topic, 0)} of {count} messages read")
    counts, by_channel = Counter(), Counter()
    with open(partial, "rb") as stream:
        summary = make_reader(stream).get_summary()
    if summary is None:
        raise RuntimeError("MCAP check failed: no summary section")
    with open(partial, "rb") as stream:  # in file order, one chunk in memory at a time, every chunk CRC checked
        for record in StreamReader(stream, validate_crcs=True).records:
            if isinstance(record, Message):
                by_channel[record.channel_id] += 1
            elif isinstance(record, DataEnd):
                break
    for channel_id, count in by_channel.items():
        counts[summary.channels[channel_id].topic] += count
    if summary is None or summary.statistics is None:
        problems.append("no summary section")
    else:
        stated = Counter()
        for channel_id, count in summary.statistics.channel_message_counts.items():
            stated[summary.channels[channel_id].topic] += count
        if stated != counts or summary.statistics.message_count != sum(counts.values()):
            problems.append(f"summary counts {summary.statistics.message_count} disagree with the {sum(counts.values())} "
                            "messages read back")
    kinds, dropped, accounted = report["kinds"], report.get("dropped_empty", {}), set()
    for topic, count in sorted(index.items()):
        if kinds.get(topic) in SPLIT_KINDS:
            derived = {name: n for name, n in counts.items() if name.startswith(topic.rstrip("/") + "/")}
            accounted |= set(derived)
            if count and not derived:
                problems.append(f"{topic}: nothing written for {count} messages")
            problems += [f"{name}: {n} messages from {count}" for name, n in sorted(derived.items()) if n > count]
        else:
            accounted.add(topic)
            want = count - dropped.get(topic, 0)
            if counts.get(topic, 0) != want:
                problems.append(f"{topic}: {counts.get(topic, 0)} messages in the MCAP, {want} expected")
    extra = sorted(set(counts) - accounted)
    if extra:
        problems.append(f"topics not from the bag: {extra}")
    if problems:
        raise RuntimeError("MCAP check failed: " + "; ".join(problems[:20]))
    return dict(bag_messages=sum(index.values()), mcap_messages=sum(counts.values()), topics=len(index),
                mcap_topics=len(counts), dropped_empty_tf=sum(dropped.values()))


def worker(bag, out, level, result_path):
    """Convert one bag to out (via out's .partial), check it, publish it; write the result as JSON."""
    import importlib.util
    from types import SimpleNamespace

    from rosbags.highlevel import AnyReader

    def load(name, path):
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    raw_guard = load("raw_guard", Path(__file__).resolve().parents[2] / "utils" / "raw_guard.py")
    raw_guard.require_not_raw(out.parent)
    converter = load("ros2_converter", CONVERTER)
    started = time.monotonic()
    with AnyReader([bag]) as reader:
        index = Counter()
        for connection in reader.connections:
            index[connection.topic] += connection.msgcount
    checked = {}
    args = SimpleNamespace(decompress_images=0, print_random_sample=0, sample_prefer=None, zstd_level=level)
    converter.convert_single_bag(bag, args, out_path=out, check=lambda partial, report: checked.update(
        verify(index, report, partial)))
    import resource
    result = dict(checked, bag=bag.name, mcap=out.name, level=level, bag_bytes=bag.stat().st_size,
                  mcap_bytes=out.stat().st_size, seconds=round(time.monotonic() - started, 1),
                  max_rss_mb=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss // 1024)
    Path(result_path).write_text(json.dumps(result) + "\n")
    print("Checked and published", out, json.dumps(result), flush=True)


# ------------------------------------------------------------------------------------- stage (processing python)
def main():
    from box_auto.utils import MISSION_DATA
    from box_auto.utils.atomic_file import atomic_output
    from box_auto.utils.dataset_settings import load_dataset_settings, resolve_dataset_config
    from box_auto.utils.release_export import release_input_bags
    from box_auto.utils.stage_status import StageError, run_stage
    import tqdm

    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--jobs", type=int, default=default_jobs(), help="bags converted side by side")
    parser.add_argument("--level", type=int, default=LEVEL, choices=range(1, 23), metavar="1-22", help="zstd level")
    parser.add_argument("--python", default=CONVERT_PYTHON, help="python of the converter's conda environment")
    parser.add_argument("--group", choices=tuple(STAGE), default="final", help="which bags (see the module text)")
    args = parser.parse_args()
    early = args.group != "final"  # a group converting beside DLIO: its own summary, lower CPU priority
    mission = Path(MISSION_DATA)
    folder, logs = mission / OUT, mission / OUT / "logs"

    def operation(report):
        if not Path(args.python).is_file():
            raise StageError(f"No converter environment at {args.python} (mount it read-only; see "
                             "compose/processing_runtime.local.json)")
        settings = load_dataset_settings(resolve_dataset_config(mission))
        bags, absent, missing = release_input_bags(mission, settings.radar)
        if early:  # this group's bags only; the others are made later (a missing one is the last stage's to report)
            bags = {bag: outputs for bag, outputs in bags.items() if group_of(bag.name) == args.group}
            missing = [pattern for pattern in missing if group_of(pattern) == args.group]
        for pattern, why in sorted(absent.items()):
            report.info(f"{pattern}: left out ({why})")
        for pattern in missing:
            report.warning(f"{pattern}: the release reads it, the working copy has none; not converted")
        if not bags:
            if early:  # e.g. no DLIO bag (DLIO marked or failed elsewhere): nothing for this group
                report.skipped(f"No release-input bags of group {args.group} in the working copy")
                return
            raise StageError("No release-input bags in the working copy")
        folder.mkdir(exist_ok=True)
        logs.mkdir(exist_ok=True)
        # MCAPs the earlier groups made in this working copy, checked when they were written: taken as they are unless
        # their bag changed since (a stage that rewrote it after the export started: refused, not silently kept)
        made_before = {}
        if not early:
            for group in STAGE:
                path = group_summary(folder, group)
                if group != "final" and path.is_file():
                    made_before.update({name: dict(entry, made_by=STAGE[group]) for name, entry in json.loads(path.read_text()).get("bags", {}).items()})
        todo, taken, changed = [], {}, []
        for bag in sorted(bags, key=lambda path: -path.stat().st_size):  # largest first
            out = folder / (bag.stem + ".mcap")
            entry = made_before.get(out.name)
            if out.exists() and entry is not None:
                state = bag.stat()
                if (entry.get("bag_bytes"), entry.get("bag_mtime_ns")) != (state.st_size, state.st_mtime_ns):
                    changed.append(f"{bag.name} (changed after {entry['made_by']} converted it)")
                else:
                    taken[bag] = entry
                    report.info(f"{out.name}: made by {entry['made_by']}")
            elif out.exists():
                report.skipped(f"Existing output retained without revalidation: {out}")
            else:
                todo.append(bag)
        if changed:
            raise StageError("Bags changed after their MCAP was made: " + "; ".join(changed))
        jobs = max(1, min(args.jobs, len(todo))) if todo else 0
        states = {bag: bag.stat() for bag in todo}  # the bag as converted: the last stage checks it is still that
        report.info(f"{len(bags)} release-input bags; converting {len(todo)} at zstd level {args.level}, {jobs} side by side")
        # The conda environment brings its own Python and libraries: none of the ROS/host paths of this container.
        env = {key: value for key, value in os.environ.items() if key not in ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH")}
        env.update(PYTHONNOUSERSITE="1", PYTHONUNBUFFERED="1")
        results, failures, running = {}, [], {}
        pending = list(todo)
        with tqdm.tqdm(total=sum(bag.stat().st_size for bag in todo), desc="MCAP export", unit="B", unit_scale=True) as bar:
            try:
                while pending or running:
                    while pending and len(running) < jobs:
                        bag = pending.pop(0)
                        result = logs / (bag.stem + ".result.json")
                        result.unlink(missing_ok=True)
                        with (logs / (bag.stem + ".log")).open("w") as log:
                            running[bag] = subprocess.Popen(
                                [args.python, str(Path(__file__).resolve()), "--worker", str(bag),
                                 str(folder / (bag.stem + ".mcap")), str(args.level), str(result)],
                                stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=env,
                                preexec_fn=(lambda: os.nice(10)) if early else None)
                    time.sleep(0.5)
                    for bag, process in list(running.items()):
                        if process.poll() is None:
                            continue
                        del running[bag]
                        result = logs / (bag.stem + ".result.json")
                        if process.returncode == 0 and result.is_file():
                            results[bag] = dict(json.loads(result.read_text()), bag_mtime_ns=states[bag].st_mtime_ns)
                            result.unlink()
                            r = results[bag]
                            print(f"{bag.name}: {r['bag_messages']} messages -> {r['mcap_messages']} in "
                                  f"{r['mcap_bytes'] / 1e9:.2f} GB ({r['mcap_bytes'] / r['bag_bytes']:.0%} of the bag), "
                                  f"{r['seconds']:.0f} s", flush=True)
                        else:
                            tail = (logs / (bag.stem + ".log")).read_text(errors="replace").strip().splitlines()[-3:]
                            failures.append(f"{bag.name}: exit {process.returncode}; " + " | ".join(tail))
                            print(f"{bag.name} FAILED (exit {process.returncode}); see {logs / (bag.stem + '.log')}",
                                  flush=True)
                        bar.update(bag.stat().st_size)
            finally:
                for process in running.values():  # stopped stage: stop the conversions too
                    process.kill()
                    process.wait()
        summary_path = group_summary(folder, args.group) if early else folder / SUMMARY
        previous = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
        entries = dict(previous.get("bags", {}))
        for bag, entry in taken.items():
            entries[entry["mcap"]] = dict(entry, release_outputs=sorted(bags[bag]))
        for bag, result in results.items():
            entries[result["mcap"]] = dict(result, release_outputs=sorted(bags[bag]))
        with atomic_output(summary_path) as pending_summary:
            pending_summary.write_text(json.dumps(dict(
                schema_version=1, converter=str(CONVERTER.name), absent=absent, missing=missing,
                bags=dict(sorted(entries.items()))), indent=1) + "\n")
        for bag in sorted(results, key=lambda path: path.name):
            report.output(folder / results[bag]["mcap"], f"{results[bag]['mcap_messages']} messages, level {args.level}")
        report.output(summary_path)
        if failures:
            raise StageError(f"{len(failures)} bag(s) not converted: " + "; ".join(failures))

    return run_stage(STAGE[args.group], operation)


if __name__ == "__main__":
    if len(sys.argv) == 6 and sys.argv[1] == "--worker":
        worker(Path(sys.argv[2]), Path(sys.argv[3]), int(sys.argv[4]), sys.argv[5])
        sys.exit(0)
    sys.exit(main())
