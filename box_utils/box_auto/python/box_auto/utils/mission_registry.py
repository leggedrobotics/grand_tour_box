"""The mission registry, box_auto/cfg/missions.yaml: one entry per recording on the grandtour SSD with its
mission-specific settings (kind, notes, marks, cut-off times, STIM slips). Processing reads it from the repository.

A working copy finds its entry by the registry key the ledger wrote into its known_gaps.json; a copy made without the
ledger by its names (the folder, the merge marker <prefix>__original__<name>.yml, the recorder's file prefix) against
the keys' last part and each entry's aliases.
"""
import json
from pathlib import Path

from box_auto.utils.raw_mission_catalog import load_profiles

REGISTRY = Path(__file__).resolve().parents[3] / "cfg" / "missions.yaml"
KNOWN_GAPS = "known_gaps.json"


def load(path=None):
    return load_profiles(Path(path or REGISTRY).resolve())


def find(registry, names):
    """(key, entry) of the one entry named by any of names (key, its last part, or an alias); (None, None)."""
    names = [name for name in names if name]
    for name in names:
        if name in registry:
            return name, registry[name]
    hits = {key for key, entry in registry.items() for name in names
            if Path(key).name == name or name in entry.get("aliases", [])}
    if len(hits) > 1:
        raise ValueError(f"{', '.join(names)} name several registry entries: {', '.join(sorted(hits))}")
    return (next(iter(hits)), registry[next(iter(hits))]) if hits else (None, None)


def mission_names(mission):
    """Names a working copy goes by: its folder, the original name in the merge marker, the recorder's file prefixes."""
    mission = Path(mission)
    names = [mission.name]
    names += [marker.name.split("__original__", 1)[1].rsplit(".", 1)[0] for marker in sorted(mission.glob("*__original__*"))]
    names += sorted({path.name.split("_jetson_")[0] for path in mission.glob("*_jetson_*.bag")})
    return names


def entry_for(mission, path=None):
    """(key, entry) of a working copy's recording; (None, None) when the registry has none."""
    path = path or REGISTRY
    registry = load(path)
    gaps = Path(mission) / KNOWN_GAPS
    key = json.loads(gaps.read_text()).get("mission") if gaps.is_file() else None
    if key:
        if key not in registry:
            raise ValueError(f"{key} (from {gaps.name}) is not in the mission registry {path}")
        return key, registry[key]
    return find(registry, mission_names(mission))


def cut(entry):
    """(start, stop) UNIX seconds of the release/overview interval; None = the recording's own start/end."""
    bounds = (entry or {}).get("cut") or {}
    return bounds.get("start"), bounds.get("stop")
