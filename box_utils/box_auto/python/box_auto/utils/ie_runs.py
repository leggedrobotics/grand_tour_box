"""IE TC solutions made already, so Inertial Explorer is not run again for them.

The IE runs of 3 November 2026 (grandtour_ie_runs/: Chiyun day 2 with SmartNet, Oxford with the local base station) made
the IE TC bags in the missions' RAW folders: each is byte for byte the release bag of one run (35 of 35 traced,
2026-11-16). A working copy's IE TC bag (copied from RAW) whose SHA-256 is such a release bag is that run's solution;
the run's folder keeps its IE settings, receiver log and both processing directions' logs.

Chosen solutions (CHOSEN, 2026-11-26) replace the 3 Nov ones for their receiver logs: the 2025-26 logs processed again
with the measured front lever arm (Oxford: OXFR at its ITRF2020 position; Chiyun / Dübendorf: DUEB). The ie_tc stage converts the chosen solution's export
instead of keeping the bag copied from RAW, and records it; a finished run whose bag is not its log's chosen solution runs
ie_tc and the stages reading it again when extended.

Read-only; the result per bag is kept while its size and time stay the same (the explorer asks often)."""
from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path

RUNS = Path(os.environ.get("GRANDTOUR_IE_RUNS", "/media/tutuna/grandtour/grandtour_ie_runs"))
# Chosen solutions take the place of the 3 Nov ones for their receiver logs: every 2025-26 log processed again with the
# measured front lever arm, fixed (grandtour_2025_26_ie_tc): Oxford on OXFR at its ITRF2020 position (the 3 Nov runs used
# OXFR's ETRS89 coordinate, 0.9 m away), Chiyun / Dübendorf on DUEB (the 3 Nov runs let IE estimate the lever arm per
# run; 3-9 mm apart). One folder per log: run_spec.json, qc.json, ie/ (the receiver log, the export, tc/).
CHOSEN = Path(os.environ.get("GRANDTOUR_IE_CHOSEN", "/media/tutuna/grandtour/grandtour_2025_26_ie_tc/runs"))
CHOSEN_STATIONS = ("OXFR", "DUEB")
CHOSEN_EXPORT = "output_tc_GrandTour-LocalFrame-extended.txt"
SUMMARY = "*_cpt7_ie_tc_processing.json"  # what the ie_tc stage wrote about the working copy's IE TC bag
RELEASE_RATE_HZ = 20  # the IE TC bags of the release (the 3 Nov delivery); IE exports 200 Hz, the ie_tc stage decimates
from box_auto.utils.gnss_lever_arms import LEVER_ARMS_RFU_M  # noqa: E402,F401 (the front-antenna lever arms, named)


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 22), b""):
            digest.update(block)
    return digest.hexdigest()


def passes_complete(ie):
    """Both TC directions read the receiver log to its end (IE's forward and reverse logs)."""
    for suffix in ("ftl", "rtl"):
        log = Path(ie) / "tc" / f"ie_tc.{suffix}"
        text = log.read_text(errors="replace") if log.is_file() else ""
        if "End-of-file Reached" not in text or "FATAL ERROR" in text:
            return False
    return True


@lru_cache(maxsize=1024)
def _sha256(path, size, mtime_ns):
    return sha256(path)


def cached_sha256(path):
    info = Path(path).stat()
    return _sha256(str(path), info.st_size, info.st_mtime_ns)


def positions(bag):
    """The IE TC solution's positions with their stamps (any namespace), which the IE attitude stage never changes."""
    import rosbag
    with rosbag.Bag(str(bag)) as reader:
        topics = [t for t in reader.get_type_and_topic_info().topics if t.endswith("/inertial_explorer/tc/navsatfix")]
        return [(m.header.stamp.to_nsec(), m.latitude, m.longitude, m.altitude) for _, m, _ in reader.read_messages(topics=topics[:1])]


def describe(release, receiver_log, how):
    run = release.parent.parent
    ie = run / "ie"
    logs = sorted(ie.glob("*.LOG"))
    same_log = None
    if receiver_log and logs:
        same_log = any(log.stat().st_size == Path(receiver_log).stat().st_size and cached_sha256(log) == cached_sha256(receiver_log)
                       for log in logs)
    settings = None
    for name in ("command.json", "ie_options.json"):  # the Chiyun run's IE command, the Oxford run's options
        if (run / name).is_file():
            settings = json.loads((run / name).read_text())
            break
    return dict(run=str(run), release_bag=str(release), ie=str(ie), matched_by=how, settings=settings,
                receiver_logs=[log.name for log in logs], same_receiver_log=same_log, passes_complete=passes_complete(ie))


@lru_cache(maxsize=256)
def _made_by(bag, size, mtime_ns, receiver_log):
    releases = sorted(RUNS.glob("**/release/*_cpt7_ie_tc.bag")) if RUNS.is_dir() else []
    for release in releases:  # a working copy's bag as copied from RAW: the same bytes
        if release.stat().st_size == size and cached_sha256(release) == cached_sha256(bag):
            return describe(release, receiver_log, "the same bytes")
    if not receiver_log:
        return None
    ours = None  # rewritten in place since (the IE attitude stage): an earlier run of this receiver log with its positions
    log_size, log_hash = Path(receiver_log).stat().st_size, cached_sha256(receiver_log)
    for release in releases:
        logs = list((release.parent.parent / "ie").glob("*.LOG"))
        if not any(log.stat().st_size == log_size and cached_sha256(log) == log_hash for log in logs):
            continue
        ours = ours if ours is not None else positions(bag)
        if ours and positions(release) == ours:
            return describe(release, receiver_log, "the same receiver log and the same positions (the attitude recomposed since)")
    return None


def made_by(bag, receiver_log=None):
    """The earlier IE run whose release bag this bag is (the same bytes, or rewritten in place since: the same receiver log
    and positions): dict(run, release_bag, ie, matched_by, settings, receiver_logs, same_receiver_log (None when it
    cannot be told), passes_complete), else None."""
    info = Path(bag).stat()
    return _made_by(str(bag), info.st_size, info.st_mtime_ns, str(receiver_log) if receiver_log else None)


def receiver_log(work):
    """The working copy's CPT7 receiver log when there is one (copies of one log count as one), else None."""
    work = Path(work)
    logs = sorted(path for path in work.rglob("*.LOG") if not {"ORIGINAL_FILES", "ie_tc"} & set(path.relative_to(work).parts)
                  and not any(part.startswith(".") for part in path.relative_to(work).parts))
    return logs[0] if logs and len({cached_sha256(path) for path in logs}) == 1 else None


@lru_cache(maxsize=256)
def _chosen(receiver_log, size, mtime_ns):
    if not CHOSEN.is_dir():
        return None
    log_hash = cached_sha256(receiver_log)
    for spec_path in sorted(CHOSEN.glob("*/run_spec.json")):
        run = spec_path.parent
        try:
            spec = json.loads(spec_path.read_text())
        except (OSError, ValueError):
            continue
        if spec.get("station") not in CHOSEN_STATIONS:
            continue
        if not any(log.stat().st_size == size and cached_sha256(log) == log_hash for log in (run / "ie").glob("*.LOG")):
            continue
        export = run / "ie" / CHOSEN_EXPORT
        if not (export.is_file() and export.stat().st_size > 0 and passes_complete(run / "ie")):
            return None  # the run of this log has no complete solution (IE could not process it): nothing is chosen
        qc = json.loads((run / "qc.json").read_text()) if (run / "qc.json").is_file() else {}
        return dict(run=str(run), ie=str(run / "ie"), export=str(export), station=spec.get("station"),
                    base_coordinate_llh=spec.get("base_coordinate_llh"), base_coordinate_source=spec.get("base_coordinate_source"),
                    profile=spec.get("profile"), lever_arm=spec.get("lever_arm"), fixed_pct=qc.get("fixed_pct"),
                    sd3d_median_m=(qc.get("sd3d_m") or {}).get("median"))
    return None


def chosen(receiver_log):
    """The IE TC solution chosen for this receiver log (CHOSEN: a run of the same log, by SHA-256, on a CHOSEN_STATIONS
    base, both directions read to the end), else None: dict(run, ie, export, station, base position, profile, lever arm,
    fixed_pct, sd3d_median_m)."""
    if not receiver_log:
        return None
    info = Path(receiver_log).stat()
    return _chosen(str(receiver_log), info.st_size, info.st_mtime_ns)


def summary(work):
    """What the ie_tc stage recorded about the working copy's IE TC bag ({} when it has not run)."""
    found = sorted(Path(work).glob(SUMMARY))
    try:
        return json.loads(found[0].read_text()) if len(found) == 1 else {}
    except (OSError, ValueError):
        return {}


def outdated(work):
    """A finished ie_tc stage's solution is to be replaced: the working copy's receiver log has a chosen solution the
    stage did not convert (or not at the release rate), or the stage converted one that is no longer chosen. A copy
    without a chosen solution keeps what it has, a recording without IE included (extending it redoes nothing)."""
    made = summary(work)
    choice = chosen(receiver_log(work))
    if choice is not None:
        return not ((made.get("chosen") or {}).get("run") == choice["run"] and made.get("release_rate_hz") == RELEASE_RATE_HZ)
    return bool(made.get("chosen"))


def reusable(work):
    """The working copy's IE TC bag is the solution to keep, so the ie_tc stage need not run again: the chosen solution of
    its receiver log, when one is chosen (converted by the ie_tc stage, which records it); else the IE run this stage made;
    else (copied from RAW) a complete earlier IE run's solution."""
    bags = sorted(Path(work).glob("*_cpt7_ie_tc.bag"))
    if len(bags) != 1:
        return False
    log = receiver_log(work)
    made = summary(work)
    choice = chosen(log)
    if choice is not None:  # converted from it, at the release rate (a conversion at IE's 200 Hz is made again)
        return (made.get("chosen") or {}).get("run") == choice["run"] and made.get("release_rate_hz") == RELEASE_RATE_HZ
    if made.get("chosen"):  # converted from a solution chosen then, no longer chosen: made again
        return False
    if "command" in made:  # Inertial Explorer ran in this stage for this working copy
        return True
    origin = made_by(bags[0], log)
    return bool(origin and origin["passes_complete"] and origin["same_receiver_log"] is not False)
