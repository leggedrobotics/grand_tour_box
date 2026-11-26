"""Fixed extrinsic corrections and TF-tree hygiene for the public TF presets (prepare_tf_transforms_for_public.py).

Corrections (box_auto/cfg/extrinsic_corrections.yaml) are measured offsets of a recorded/nominal extrinsic that hold
for a whole deployment, e.g. the robot's VLP-16 mount against the box (scripts/inspection/estimate_lidar_extrinsics.py
pools many missions and proposes the entry). Each entry names a parent, the child frames it changes, a UTC validity
interval, rotation_rpy_deg (the child's orientation becomes R(rpy, about the parent's axes) * R_old) and optionally
translation_xyz_m (added to the child's position, in the parent frame). The parent may be an ancestor (tf_model's deeper
chains): the child's own edge changes, so that its pose in the parent changes exactly so; a child below another listed
child is left to move with it. Entries whose interval contains the mission start apply; nothing else is touched.

After corrections every child must have exactly one parent. Duplicates that describe the same pose keep the edge of
the longer chain (the URDF detail); conflicting duplicates need an explicit preferredParents entry in the preset,
otherwise the export fails instead of publishing a tree that tf2 would flip between.
"""
from datetime import datetime, timezone
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml
# rosbag / rospy are imported where bags are read and written: loading and selecting corrections needs no ROS (the
# explorer shows them per mission).

PROVENANCE_TOPIC = "/boxi/postprocessing/tf_corrections"
SAME_POSE = (1e-3, 0.05)  # m, deg


def _utc(value):
    if value is None:
        return None
    moment = datetime.fromisoformat(str(value))
    if moment.tzinfo is None:
        raise ValueError("Correction validity must include a UTC offset: " + str(value))
    return moment.astimezone(timezone.utc)


def load_corrections(path):
    entries = (yaml.safe_load(Path(path).read_text()) or {}).get("corrections") or []
    for entry in entries:
        missing = {"name", "parent", "children", "valid_from", "valid_until", "rotation_rpy_deg"} - set(entry)
        if missing:
            raise ValueError(f"{path}: correction {entry.get('name')} lacks {sorted(missing)}")
        if len(entry["rotation_rpy_deg"]) != 3 or not entry["children"]:
            raise ValueError(f"{path}: correction {entry['name']} needs children and three rpy angles")
        entry["_from"], entry["_until"] = _utc(entry["valid_from"]), _utc(entry["valid_until"])
        if entry["_until"] < entry["_from"]:
            raise ValueError(f"{path}: correction {entry['name']} has a reversed validity interval")
    for i, a in enumerate(entries):  # two overlapping entries for one frame would stack their rotations
        for b in entries[i + 1:]:
            shared = set(a["children"]) & set(b["children"])
            if shared and a["_from"] <= b["_until"] and b["_from"] <= a["_until"]:
                raise ValueError(f"{path}: corrections {a['name']} and {b['name']} overlap in time for {sorted(shared)}")
    return entries


def mission_time(prefix):
    return datetime.strptime(prefix[:19], "%Y-%m-%d-%H-%M-%S").replace(tzinfo=timezone.utc)


def select(entries, moment):
    return [e for e in entries if e["_from"] <= moment <= e["_until"]]


def _matrix(transform):
    t, q = transform.translation, transform.rotation
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    result[:3, 3] = [t.x, t.y, t.z]
    return result


def _set(transform, rotation):
    q = Rotation.from_matrix(rotation).as_quat()
    transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w = q


def _edges(path):
    import rosbag
    edges = {}
    with rosbag.Bag(str(path)) as bag:
        for _, message, _ in bag.read_messages(topics=["/tf_static"]):
            for item in message.transforms:
                edges.setdefault(item.child_frame_id, {})[item.header.frame_id] = _matrix(item.transform)
    return edges


def _depth(edges, frame, chosen, seen=()):
    parent = chosen.get(frame)
    if parent is None or frame in seen:
        return 0
    return 1 + _depth(edges, parent, chosen, seen + (frame,))


def _pose(edges, frame, chosen, parent_override=None):
    result, current, seen = np.eye(4), frame, set()
    while True:
        parent = parent_override if (current == frame and parent_override) else chosen.get(current)
        if parent is None or current in seen:
            return current, result
        seen.add(current)
        result = edges[current][parent] @ result
        current = parent


def _above(edges, frame, ancestor):
    """(pose of frame in ancestor, frames on the way) walking up single-parent edges, or None if ancestor is not above."""
    result, current, path = np.eye(4), frame, []
    while current != ancestor:
        parents = edges.get(current, {})
        if len(parents) != 1 or current in path:
            return None
        path.append(current)
        parent = next(iter(parents))
        result = edges[current][parent] @ result
        current = parent
    return result, path


def resolve_parents(edges, preferred):
    """{child: parent} with one parent per child; raises on unresolved conflicts."""
    chosen = {child: next(iter(parents)) for child, parents in edges.items() if len(parents) == 1}
    decisions = {}
    duplicates = {child: parents for child, parents in edges.items() if len(parents) > 1}
    for child, parents in sorted(duplicates.items()):
        if child in preferred:
            if preferred[child] not in parents:
                raise ValueError(f"preferredParents: {child} has no parent {preferred[child]} (has {sorted(parents)})")
            chosen[child], decisions[child] = preferred[child], f"preferred parent {preferred[child]}"
            continue
        poses = {parent: _pose(edges, child, {**chosen, **{c: p for c, p in chosen.items()}}, parent) for parent in parents}
        roots = {root for root, _ in poses.values()}
        matrices = [matrix for _, matrix in poses.values()]
        same = len(roots) == 1 and all(
            np.linalg.norm(m[:3, 3] - matrices[0][:3, 3]) <= SAME_POSE[0]
            and np.degrees(Rotation.from_matrix(m[:3, :3].T @ matrices[0][:3, :3]).magnitude()) <= SAME_POSE[1]
            for m in matrices)
        if not same:
            raise ValueError(f"TF frame {child} has conflicting parents {sorted(parents)}; add preferredParents to the preset")
        best = max(parents, key=lambda parent: (_depth(edges, parent, chosen) + 1, parent))
        chosen[child], decisions[child] = best, f"same pose via {sorted(parents)}; kept {best} (longer chain)"
    return chosen, decisions


def apply(source, destination, entries, preferred=None):
    """Rewrite one exported TF bag with the corrections and one parent per child. Returns a provenance dict."""
    import rosbag
    import rospy
    from std_msgs.msg import String

    edges = _edges(source)
    applied = []
    for entry in entries:
        rotation = Rotation.from_euler("xyz", entry["rotation_rpy_deg"], degrees=True).as_matrix()
        shift = np.asarray(entry.get("translation_xyz_m") or [0.0, 0.0, 0.0], dtype=float)
        hit = []
        for child in entry["children"]:
            parents = edges.get(child, {})
            if entry["parent"] in parents:
                matrix = edges[child][entry["parent"]]
                matrix[:3, :3] = rotation @ matrix[:3, :3]
                matrix[:3, 3] = matrix[:3, 3] + shift
                hit.append(child)
            elif len(parents) == 1:
                # The child hangs deeper (e.g. tf_model's camera chains): change its own edge, with the rotation and
                # shift expressed in its direct parent's axes. A child below another listed child moves with it.
                direct = next(iter(parents))
                above = _above(edges, direct, entry["parent"])
                if above is None or any(frame in entry["children"] for frame in above[1]):
                    continue
                parent_axes = above[0][:3, :3]  # the direct parent's orientation in the entry's parent frame
                matrix = edges[child][direct]
                matrix[:3, :3] = parent_axes.T @ rotation @ parent_axes @ matrix[:3, :3]
                matrix[:3, 3] = matrix[:3, 3] + parent_axes.T @ shift
                hit.append(child)
        if hit:
            applied.append(dict(name=entry["name"], parent=entry["parent"], children=hit, rotation_rpy_deg=entry["rotation_rpy_deg"],
                                translation_xyz_m=shift.tolist(),
                                valid_from=str(entry["valid_from"]), valid_until=str(entry["valid_until"]), evidence=entry.get("evidence")))
    chosen, decisions = resolve_parents(edges, preferred or {})
    with rosbag.Bag(str(source)) as bag, rosbag.Bag(str(destination), "w") as out:
        start = bag.get_start_time()
        for topic, message, stamp, connection in bag.read_messages(return_connection_header=True):
            if topic == "/tf_static":
                kept = []
                for item in message.transforms:
                    if chosen.get(item.child_frame_id) != item.header.frame_id:
                        continue
                    matrix = edges[item.child_frame_id][item.header.frame_id]
                    _set(item.transform, matrix[:3, :3])
                    item.transform.translation.x, item.transform.translation.y, item.transform.translation.z = matrix[:3, 3]
                    kept.append(item)
                message.transforms = kept
                if not kept:
                    continue
            out.write(topic, message, stamp, connection_header=connection)
        provenance = dict(schema_version=1, corrections=applied, single_parent=decisions)
        out.write(PROVENANCE_TOPIC, String(data=json.dumps(provenance)), rospy.Time.from_sec(start))
    return provenance
