"""Find the RAW recordings under a data root, read-only: one entry per mission, whatever its folder layout.

Layouts:
  single                 one folder with recorder bags and/or HDR MCAP folders
  merged_with_originals  a merged folder whose ORIGINAL_FILES/ keeps the recorder splits (one mission)
  per_host               unmerged per-computer folders (.../jetson/<name>, .../nuc/<name>, .../lpc|npc/.../<name>)
                         combined by campaign and mission name

Kinds (mission, cancelled, test, calibration, robot only, or a profile's own) and the ANYmal/radar profile come
from folder names, CANCELLED.txt markers, campaign notes ("<name> --> text" lines in notes*.txt / details*.txt)
and the mission registry (box_auto/cfg/missions.yaml, the profiles file) outside RAW. Nothing is written.
"""
import hashlib
import json
import os
from pathlib import Path
import re

from box_auto.utils.safe_paths import SafetyError, safe_path
from box_auto.utils.raw_mission_profile import raw_bag_identity

DEFAULT_RAW_ROOT = Path('/media/tutuna/grandtour')
HOSTS = ('jetson', 'nuc', 'lpc', 'npc')
NOTE_LINE = re.compile(r'^\s*(?:CANCELLED_?\s*)?([\w().-]+)\s*-{2,3}>\s*(.+?)\s*$')
ROBOT_LOST = re.compile(r'robot data (?:lost|missing)', re.IGNORECASE)
PROFILE_KEYS = {'kind', 'robot', 'radar', 'note', 'marked', 'fixed',  # marked / fixed: {sensor key: why}
                'aliases', 'cut', 'stim',  # the mission registry's (box_auto/cfg/missions.yaml) processing settings
                'on_ssd', 'tags', 'sheet_2024',  # 2024 release missions (not on the SSD) and their Google sheet row
                'gnss'}  # what the recording's IE TC uses: lever arm, base, prism (a record; conventions in the file header)
GNSS_KEYS = {'collection', 'pipeline', 'raw_bag', 'alternative', 'warning', 'prism_frd_mm', 'prism', 'release_2024',
             'regenerated'}
GNSS_COLLECTIONS = {'tour_2024', 'etna_2025-06', 'oxford_2025-09', 'chiyun_2026-02'}
GNSS_SOLUTION_KEYS = {'solution', 'lever_arm', 'lever_arm_rfu_m', 'base', 'grade', 'kept_in', 'note', 'check'}
# The data root's folders for the ledger's working copies and its state (database, manifests, logs): the only places on
# the RAW drive processing may write.
WORK_FOLDER, LEDGER_FOLDER = 'processing_work', 'processing_ledger'
# Top-level folders of the data root that hold no recordings: merged bags made from RAW, copies restored from a trash,
# processing, and the archived Inertial Explorer runs, supplementary copies and storage audit (they hold backup copies
# of recorder bags, e.g. grandtour_ie_runs/<run>/raw_backup/<mission>/, that must not be listed as recordings).
# A top-level folder whose name starts with '_' is never searched either (e.g. _storage_audit, or a folder set aside).
NOT_RECORDINGS = {'merged', 'restored_from_lacie_trash', WORK_FOLDER, LEDGER_FOLDER, 'grandtour_ie_runs', 'supplementary'}


def mission_id(path):
    return hashlib.sha256(str(path).encode()).hexdigest()[:16]


def has_raw(path):
    """A recording folder directly holds recorder bags or native HDR MCAP folders."""
    try:
        children = list(path.iterdir())
    except OSError:
        return False
    return any((child.is_file() and raw_bag_identity(child)) or
               (child.is_dir() and any(child.name.endswith('_jetson_hdr_' + camera) for camera in ('front', 'left', 'right')))
               for child in children if not child.is_symlink())


def _unique_keys(loader, node):
    keys = [loader.construct_object(key) for key, _ in node.value]
    if len(keys) != len(set(keys)):
        raise SafetyError('Repeated key in the mission profiles: ' + ', '.join(sorted({k for k in keys if keys.count(k) > 1})))
    return loader.construct_mapping(node)


def _number(value):
    return value is None or (type(value) in (int, float) and value >= 0 and value == value and value != float('inf'))


def _finite(value):
    return type(value) in (int, float) and abs(value) != float('inf') and value == value


def check_gnss(name, gnss):
    """The gnss record: known fields, a known collection, and every solution's lever arm named; a named value
    (gnss_lever_arms.LEVER_ARMS_RFU_M) must be the number written beside it (to 0.05 mm), so the two cannot drift apart."""
    if gnss is None:
        return
    from box_auto.utils.gnss_lever_arms import LEVER_ARMS_RFU_M
    where = f'Mission profile {name!r}: gnss'
    if not isinstance(gnss, dict) or set(gnss) - GNSS_KEYS or gnss.get('collection') not in GNSS_COLLECTIONS:
        raise SafetyError(f'{where} may only set {sorted(GNSS_KEYS)} and needs a collection ({", ".join(sorted(GNSS_COLLECTIONS))})')
    prism = gnss.get('prism_frd_mm')
    if prism is not None and not (isinstance(prism, list) and len(prism) == 3 and all(_finite(v) for v in prism)):
        raise SafetyError(f'{where}: prism_frd_mm must be three numbers (mm)')
    for part in ('pipeline', 'raw_bag', 'alternative', 'release_2024', 'regenerated'):
        solution = gnss.get(part)
        if solution is None:
            continue
        if not isinstance(solution, dict) or set(solution) - GNSS_SOLUTION_KEYS or not solution.get('solution'):
            raise SafetyError(f'{where}.{part} must be null or {{solution, lever_arm, lever_arm_rfu_m, base, ...}}')
        lever, value = solution.get('lever_arm'), solution.get('lever_arm_rfu_m')
        if lever not in set(LEVER_ARMS_RFU_M) | {'ie_solved'}:
            raise SafetyError(f'{where}.{part}: lever_arm must be one of {sorted(LEVER_ARMS_RFU_M)} or ie_solved')
        if not (isinstance(value, list) and len(value) == 3 and all(_finite(v) for v in value)):
            raise SafetyError(f'{where}.{part}: lever_arm_rfu_m must be three numbers (m, right / forward / up)')
        if lever in LEVER_ARMS_RFU_M and max(abs(a - b) for a, b in zip(value, LEVER_ARMS_RFU_M[lever])) > 5e-5:
            raise SafetyError(f'{where}.{part}: lever_arm_rfu_m {value} is not {lever} {LEVER_ARMS_RFU_M[lever]}')


def check_settings(name, entry):
    """The registry's processing settings: aliases, cut (release interval) and stim (STIM slips and offset); on_ssd,
    tags and the 2024 sheet row."""
    if type(entry.get('on_ssd', True)) is not bool:
        raise SafetyError(f'Mission profile {name!r}: on_ssd must be true or false')
    for key in ('aliases', 'tags'):
        if not isinstance(entry.get(key, []), list) or not all(isinstance(item, str) and item for item in entry.get(key, [])):
            raise SafetyError(f'Mission profile {name!r}: {key} must be a list of names')
    sheet = entry.get('sheet_2024', {})
    if not isinstance(sheet, dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in sheet.items()):
        raise SafetyError(f'Mission profile {name!r}: sheet_2024 must map column names to the sheet\'s text')
    check_gnss(name, entry.get('gnss'))
    cut = entry.get('cut', {})
    if not isinstance(cut, dict) or set(cut) - {'start', 'stop'} or not all(_number(cut.get(k)) for k in ('start', 'stop')):
        raise SafetyError(f'Mission profile {name!r}: cut must be {{start, stop}}, each null or UNIX seconds')
    if cut.get('start') is not None and cut.get('stop') is not None and cut['start'] >= cut['stop']:
        raise SafetyError(f'Mission profile {name!r}: cut start must lie before its stop')
    stim = entry.get('stim')
    if stim is None:
        return
    integer = lambda value: type(value) is int  # noqa: E731
    if not isinstance(stim, dict) or set(stim) - {'offset_ns', 'slips', 'source'} or \
            not (stim.get('offset_ns') is None or integer(stim['offset_ns'])) or not isinstance(stim.get('slips', []), list) or \
            not all(isinstance(slip, dict) and set(slip) == {'stamp_ns', 'add_ns'} and all(integer(v) for v in slip.values())
                    for slip in stim.get('slips', [])):
        raise SafetyError(f'Mission profile {name!r}: stim must be null or {{offset_ns, slips: [{{stamp_ns, add_ns}}], source}}')


def load_profiles(path):
    """{relative mission name: {kind, robot, radar, note, marked, fixed, aliases, cut, stim}} from the mission registry
    (YAML, box_auto/cfg/missions.yaml) or a JSON profiles file outside RAW; {} without a file."""
    if path is None or not Path(path).is_file():
        return {}
    text = safe_path(path).read_text()
    if Path(path).suffix in ('.yaml', '.yml'):
        import yaml

        class Loader(yaml.SafeLoader):
            pass

        Loader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_keys)
        data = yaml.load(text, Loader=Loader)
    else:
        data = json.loads(text)
    if not isinstance(data, dict):
        raise SafetyError('Mission profiles must map mission names to settings')
    from box_auto.utils.raw_mission_profile import EXTRA_MARKS, FILE_SENSORS, sensors
    known = {sensor.key for sensor in sensors(robot=True, radar=True)} | set(FILE_SENSORS) | set(EXTRA_MARKS)
    for name, entry in data.items():
        if not isinstance(entry, dict) or set(entry) - PROFILE_KEYS:
            raise SafetyError(f'Mission profile {name!r} may only set {sorted(PROFILE_KEYS)}')
        for key in ('robot', 'radar'):
            if entry.get(key, 'auto') not in ('auto', 'required', 'off'):
                raise SafetyError(f'Mission profile {name!r}: {key} must be auto, required or off')
        for key in ('marked', 'fixed'):
            reasons = entry.get(key, {})
            if not isinstance(reasons, dict) or set(reasons) - known or not all(isinstance(why, str) and why for why in reasons.values()):
                raise SafetyError(f'Mission profile {name!r}: {key} must map sensor keys ({", ".join(sorted(known))}) to a reason')
        check_settings(name, entry)
    return data


def campaign_notes(raw_root, folder):
    """Note lines naming a recording, from notes*/details* text files in the folders above it."""
    found = {}
    current = folder
    while current != raw_root and raw_root in current.parents:
        current = current.parent
        for path in sorted(current.glob('*.txt')):
            if not path.is_file() or path.is_symlink() or not re.match(r'(notes|details)', path.name, re.IGNORECASE):
                continue
            for line in path.read_text(errors='replace').splitlines():
                match = NOTE_LINE.match(line)
                if match and not match.group(1).startswith('NMZT') and not match.group(2).startswith('NMZT'):
                    found.setdefault(match.group(1), []).append(dict(path=str(path), text=line.strip()))
    return found


def _notes_for(name, notes):
    return [entry for key, entries in notes.items() if name == key or name.endswith('_' + key) for entry in entries]


def describe(raw_root, primary, roots, layout, profiles):
    """Mission entry: id and path (primary folder) as the ledger expects, plus roots, layout, kind and profile."""
    base = raw_root if raw_root and (primary == raw_root or raw_root in primary.parents) else primary.parent
    relative = primary.relative_to(base)
    if layout == 'per_host':
        # The host folder names the computer, not the mission: .../<campaign>/<host>/[...]/<name>.
        name = f'{relative.parts[0]}/{primary.name}' if len(relative.parts) > 1 else primary.name
    else:
        name = str(relative)
    notes = _notes_for(primary.name, campaign_notes(raw_root, primary)) if raw_root and raw_root in primary.parents else []
    profile = profiles.get(name, {})
    lower = [part.lower() for part in relative.parts]
    if 'kind' in profile:
        kind = profile['kind']
    elif 'cancel' in primary.name.lower() or any((root / 'CANCELLED.txt').is_file() for root in roots) \
            or any('cancel' in entry['text'].split('>', 1)[-1].lower() for entry in notes):
        kind = 'cancelled'
    elif any('calib' in part for part in lower):
        kind = 'calibration'
    elif 'test' in primary.name.lower():
        kind = 'test'
    elif layout == 'per_host' and all(_host(root) in ('lpc', 'npc') for root in roots):
        kind = 'robot only'
    else:
        kind = 'mission'
    robot = profile.get('robot') or ('required' if any(ROBOT_LOST.search(entry['text']) for entry in notes) else 'auto')
    return dict(id=mission_id(primary), path=primary, name=name, roots=list(roots), layout=layout, kind=kind,
                campaign=relative.parts[0] if len(relative.parts) > 1 else '', robot=robot,
                radar=profile.get('radar', 'auto'), notes=notes, profile_note=profile.get('note', ''), marked=profile.get('marked', {}),
                fixed=profile.get('fixed', {}), registered=name in profiles, stim=profile.get('stim'), cut=profile.get('cut') or {})


def _host(path):
    return next((part for part in reversed(path.parts[:-1]) if part in HOSTS), None)


def discover_missions(raw_root, profiles=None):
    """All recordings below raw_root, sorted by name with cancelled recordings at the bottom of their campaign.

    Reads directory listings and note files only."""
    raw_root = safe_path(raw_root)
    if not raw_root.is_dir():
        raise SafetyError(f'RAW data root is unavailable: {raw_root}')
    profiles = profiles or {}
    singles, per_host = [], {}
    def unreadable(error):
        if not isinstance(error, PermissionError):  # e.g. lost+found
            raise error
    for current, directories, _ in os.walk(raw_root, onerror=unreadable):
        folder = Path(current)
        directories[:] = sorted(name for name in directories if not (folder / name).is_symlink()
                                and not (folder == raw_root and (name in NOT_RECORDINGS or name.startswith('_'))))
        if folder == raw_root or not has_raw(folder):
            continue
        directories[:] = []  # A recording's subfolders (HDR MCAP, logs, ORIGINAL_FILES) belong to it.
        relative = folder.relative_to(raw_root)
        if _host(folder) and _host(folder) in relative.parts[1:-1]:
            per_host.setdefault((relative.parts[0], folder.name), []).append(folder)
        else:
            originals = folder / 'ORIGINAL_FILES'
            layout = 'merged_with_originals' if originals.is_dir() and not originals.is_symlink() and has_raw(originals) else 'single'
            singles.append(describe(raw_root, folder, [folder], layout, profiles))
    taken = {mission['name'] for mission in singles}
    combined = []
    for folders in per_host.values():
        folders = sorted(folders, key=lambda path: HOSTS.index(_host(path)))
        mission = describe(raw_root, folders[0], folders, 'per_host', profiles)
        if mission['name'] in taken:  # A merged folder of the same name is a separate recording entry.
            mission['name'] += ' · per-computer folders'
        combined.append(mission)
    missions = sorted(singles + combined, key=lambda mission: (mission['campaign'] or mission['name'], mission['kind'] == 'cancelled', mission['name']))
    names = [mission['name'] for mission in missions]
    if len(names) != len(set(names)):
        raise SafetyError('Two recordings share a mission name: ' + ', '.join(sorted({n for n in names if names.count(n) > 1})))
    # A registered recording without its folder (renamed, moved, a typo in the registry) is listed as offline with the
    # reason, never a reason for the whole explorer to refuse to start.
    for name in sorted({name for name, entry in profiles.items() if entry.get('on_ssd', True)} - set(names)):
        mission = describe(raw_root, raw_root / name, [raw_root / name], 'single', profiles)
        mission.update(missing=True, profile_note=f'Not on the data drive: the mission registry names {name}, but there is no such '
                                                  f'folder under {raw_root} (renamed or moved?). ' + mission['profile_note'])
        missions.append(mission)
    return missions


def listed_mission(path, raw_root, profiles):
    """A mission named in the missions file: one folder, its ORIGINAL_FILES kept with it."""
    path = safe_path(path)
    originals = path / 'ORIGINAL_FILES'
    layout = 'merged_with_originals' if originals.is_dir() and not originals.is_symlink() and has_raw(originals) else 'single'
    return describe(raw_root, path, [path], layout, profiles)
