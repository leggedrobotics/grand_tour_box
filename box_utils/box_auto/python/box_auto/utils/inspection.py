"""Shared pieces of the inspection stages (scripts/inspection): one house style for crisp figures, verdicts, the
static TF tree, interpolated trajectories and bag lookup.

Every inspection stage writes PNGs and one JSON report into <mission>/inspection/<check>/ and exits 1 when a check
FAILs, so the explorer shows the stage as failed and lists the figures.
"""
from datetime import datetime, timezone
import json
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation, Slerp

# Palette (dataviz reference): categorical slots in fixed order, chrome and ink, status colors never used for series.
SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"]
SURFACE, PAGE = "#fcfcfb", "#f9f9f7"
INK, INK_2, MUTED = "#0b0b0b", "#52514e", "#898781"
GRID, AXIS = "#e1e0d9", "#c3c2b7"
STATUS = {"OK": "#0ca30c", "CHECK": "#fab219", "FAIL": "#d03b3b", "N/A": AXIS}
ICON = {"OK": "✓", "CHECK": "!", "FAIL": "✕", "N/A": "–"}
RANK = {"N/A": 0, "OK": 1, "CHECK": 2, "FAIL": 3}
DPI = 160


def style():
    """Matplotlib in the house style; call once before plotting."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
        "font.family": "DejaVu Sans", "font.size": 9, "text.color": INK,
        "axes.edgecolor": AXIS, "axes.linewidth": 0.6, "axes.labelcolor": INK_2, "axes.labelsize": 8.5,
        "axes.titlesize": 10, "axes.titleweight": "semibold", "axes.titlecolor": INK, "axes.titlelocation": "left",
        "axes.titlepad": 6, "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.45, "grid.linestyle": "-",
        "axes.axisbelow": True, "xtick.color": MUTED, "ytick.color": MUTED, "xtick.labelcolor": INK_2,
        "ytick.labelcolor": INK_2, "xtick.labelsize": 7.5, "ytick.labelsize": 7.5, "xtick.major.width": 0.5,
        "ytick.major.width": 0.5, "xtick.major.size": 2.5, "ytick.major.size": 2.5,
        "lines.linewidth": 0.95, "lines.solid_capstyle": "round", "lines.solid_joinstyle": "round",
        "legend.frameon": False, "legend.fontsize": 8, "legend.labelcolor": INK_2,
        "axes.prop_cycle": matplotlib.cycler(color=SERIES), "image.interpolation": "antialiased",
    })
    return plt


def worst(verdicts):
    verdicts = [v for v in verdicts if v]
    return max(verdicts, key=RANK.__getitem__) if verdicts else "N/A"


def grade(value, ok, check):
    """OK below ok, CHECK below check, else FAIL (value is a magnitude; NaN -> N/A)."""
    if value is None or not np.isfinite(value):
        return "N/A"
    return "OK" if abs(value) <= ok else "CHECK" if abs(value) <= check else "FAIL"


def chip(fig_or_ax, x, y, verdict, text=None, size=9, transform=None, ha="right", va="top"):
    """A status chip: icon + label on the status color (never color alone)."""
    label = f"{ICON[verdict]}  {text or verdict}"
    target = fig_or_ax
    kwargs = dict(transform=transform if transform is not None else getattr(target, "transFigure", None) or target.transAxes)
    dark = verdict in ("CHECK", "N/A")
    target.text(x, y, label, ha=ha, va=va, fontsize=size, fontweight="semibold", color=INK if dark else "#ffffff",
                bbox=dict(boxstyle="round,pad=0.35,rounding_size=0.5", facecolor=STATUS[verdict], edgecolor="none"),
                **kwargs)


def header(fig, title, subtitle, verdict=None, top=0.985):
    fig.text(0.012, top, title, ha="left", va="top", fontsize=14, fontweight="semibold", color=INK)
    fig.text(0.012, top - 0.032 * (8.0 / fig.get_figheight()) ** 0.6, subtitle, ha="left", va="top", fontsize=9, color=INK_2)
    if verdict:
        chip(fig, 0.988, top, verdict, size=10)


def footer(fig, source):
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
    fig.text(0.012, 0.006, f"GrandTour inspection · {source} · {stamp}", ha="left", va="bottom", fontsize=6.5, color=MUTED)


def save(fig, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=DPI)
    import matplotlib.pyplot as plt
    plt.close(fig)
    return path


def write_report(folder, name, report):
    path = Path(folder) / f"{name}.json"
    path.write_text(json.dumps(report, indent=1, default=lambda value: round(float(value), 6)) + "\n")
    return path


# ---------------------------------------------------------------------------------------------------- bags and frames
def find(mission, *patterns, required=True):
    """The first pattern with exactly one match in the mission folder (patterns in order of preference)."""
    for pattern in patterns:
        paths = sorted(Path(mission).glob(pattern))
        if len(paths) == 1:
            return paths[0]
        if len(paths) > 1:
            raise SystemExit(f"Expected one {pattern} in {mission}, found {[p.name for p in paths]}")
    if required:
        raise SystemExit(f"None of {patterns} in {mission}")
    return None


def known_gaps(mission):
    """{mission-profile key: why} for streams marked as not recorded (known_gaps.json written by the ledger)."""
    path = Path(mission) / "known_gaps.json"
    return json.loads(path.read_text()).get("marked", {}) if path.is_file() else {}


def mission_prefix(mission):
    markers = sorted(Path(mission).glob("*__original__*.yml"))
    return markers[0].name.split("__original__", 1)[0] if len(markers) == 1 else Path(mission).name


def mission_name(mission):
    """The mission's own name (merge_mission's <prefix>__original__<name>.yml marker); a working copy may be /mission."""
    markers = sorted(Path(mission).glob("*__original__*.yml"))
    return markers[0].name.split("__original__", 1)[1][:-4] if len(markers) == 1 else Path(mission).name


def release_frames():
    """topic -> frame_id the release mapping gives it (only topics with a frame override)."""
    import yaml
    mapping = Path(__file__).resolve().parents[4] / "box_kleinkram/configs/grandtour_release_mapping.yaml"
    frames = {}
    for rules in yaml.safe_load(mapping.read_text())["outputs"].values():
        for rule in rules:
            if rule.get("frame") and not rule.get("camera_transform"):
                frames[rule["topic"]] = rule["frame"]
    return frames


def matrix(translation, quaternion):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    result[:3, 3] = translation
    return result


def transform_matrix(transform):
    t, q = transform.translation, transform.rotation
    return matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


class StaticTree:
    """The /tf_static tree of the given bags. transform(target, source) maps source coordinates into target."""

    def __init__(self, paths):
        self.paths = [Path(p) for p in paths]
        self.edges, self.conflicts = {}, []
        for path in paths:
            own = {}  # a frame with two definitions in one bag is a conflict; later bags (other presets) override
            with rosbag.Bag(str(path)) as bag:
                for _, message, _ in bag.read_messages(topics=["/tf_static"]):
                    for item in message.transforms:
                        value = (item.header.frame_id, transform_matrix(item.transform))
                        old = own.get(item.child_frame_id)
                        if old and (old[0] != value[0] or not np.allclose(old[1], value[1], atol=1e-6)):
                            self.conflicts.append(dict(child=item.child_frame_id, parents=[old[0], value[0]], bag=Path(path).name))
                        own[item.child_frame_id] = value
            self.edges.update(own)
        self.frames = set(self.edges) | {parent for parent, _ in self.edges.values()}

    def __contains__(self, frame):
        return frame in self.frames

    def add(self, child, parent, value):
        self.edges[child] = (parent, value)
        self.frames |= {child, parent}

    def unique_conflicts(self):
        seen = {}
        for item in self.conflicts:
            seen.setdefault(item["child"], dict(child=item["child"], parents=sorted(set(item["parents"])), bag=item["bag"]))
            seen[item["child"]]["parents"] = sorted(set(seen[item["child"]]["parents"]) | set(item["parents"]))
        return list(seen.values())

    def _to_root(self, frame):
        result, seen = np.eye(4), set()
        while frame in self.edges:
            if frame in seen:
                raise KeyError(f"TF loop at {frame}")
            seen.add(frame)
            parent, step = self.edges[frame]
            result, frame = step @ result, parent
        return frame, result

    def transform(self, target, source):
        if target not in self or source not in self:
            raise KeyError(f"No static TF between {source} and {target}")
        root_target, target_in_root = self._to_root(target)
        root_source, source_in_root = self._to_root(source)
        if root_target != root_source:
            raise KeyError(f"{source} and {target} are in separate TF trees")
        return np.linalg.inv(target_in_root) @ source_in_root


def apply(transform, points):
    return points @ transform[:3, :3].T + transform[:3, 3]


def floor_tilt(moving, reference, cell=0.5, below=-0.3, radius=(2.0, 12.0)):
    """Roll/pitch correction (deg) and vertical offset (m) of `moving` from the floor both clouds see (both in base): per
    0.5 m cell the median floor height of each, then dz = a + pitch*x - roll*y fitted robustly (rotating the moving
    points by roll about x and pitch about y removes dz). Insensitive to sloped or curved floors (tunnels), unlike two
    plane normals, which also tilt with each lidar's own coverage. None when fewer than 30 cells are shared."""
    def cells(points):
        r = np.linalg.norm(points[:, :2], axis=1)
        floor = points[(points[:, 2] < below) & (r > radius[0]) & (r < radius[1])]
        keys = np.floor(floor[:, :2] / cell).astype(np.int64)
        result = {}
        for key, z in zip(map(tuple, keys), floor[:, 2]):
            result.setdefault(key, []).append(z)
        return {k: np.median(v) for k, v in result.items() if len(v) >= 3}
    a, b = cells(moving), cells(reference)
    common = [k for k in a if k in b]
    if len(common) < 30:
        return None
    xy = (np.array(common, dtype=float) + 0.5) * cell
    dz = np.array([a[k] - b[k] for k in common])
    design = np.column_stack([np.ones(len(xy)), xy[:, 0], -xy[:, 1]])
    keep = np.ones(len(dz), dtype=bool)
    for _ in range(4):  # trimmed least squares
        coef = np.linalg.lstsq(design[keep], dz[keep], rcond=None)[0]
        residual = np.abs(design @ coef - dz)
        keep = residual < max(0.03, 2.5 * np.median(residual[keep]))
    offset, pitch, roll = coef
    return float(np.degrees(roll)), float(np.degrees(pitch)), float(offset)


class Trajectory:
    """Poses of `child` in `frame` (positions + scipy Rotations) at sorted stamps (s); at() interpolates."""

    def __init__(self, stamps, positions, rotations, frame="", child="", sigma=None):
        order = np.argsort(stamps)
        stamps = np.asarray(stamps, dtype=float)[order]
        keep = np.concatenate([[True], np.diff(stamps) > 0])
        self.t = stamps[keep]
        self.p = np.asarray(positions, dtype=float)[order][keep]
        self.r = rotations[order][keep] if rotations is not None else None
        self.sigma = np.asarray(sigma, dtype=float)[order][keep] if sigma is not None else None
        self.frame, self.child = frame, child
        self._slerp = Slerp(self.t, self.r) if self.r is not None and len(self.t) > 1 else None

    def __len__(self):
        return len(self.t)

    def inside(self, stamps):
        return (np.asarray(stamps) >= self.t[0]) & (np.asarray(stamps) <= self.t[-1])

    def at(self, stamps):
        stamps = np.clip(np.asarray(stamps, dtype=float), self.t[0], self.t[-1])
        positions = np.column_stack([np.interp(stamps, self.t, self.p[:, k]) for k in range(3)])
        return positions, (self._slerp(stamps) if self._slerp is not None else None)

    def matrices(self, stamps):
        positions, rotations = self.at(stamps)
        result = np.repeat(np.eye(4)[None], len(positions), axis=0)
        result[:, :3, :3] = rotations.as_matrix()
        result[:, :3, 3] = positions
        return result

    def with_offset(self, offset):
        """The trajectory of a point/frame rigidly attached to child (offset: 4x4 child <- point)."""
        poses = self.matrices(self.t) @ offset
        return Trajectory(self.t, poses[:, :3, 3], Rotation.from_matrix(poses[:, :3, :3]), self.frame, self.child, self.sigma)


def read_odometry(path, topic, with_sigma=False):
    stamps, positions, quaternions, sigma = [], [], [], []
    frame = child = ""
    with rosbag.Bag(str(path)) as bag:
        for _, message, _ in bag.read_messages(topics=[topic]):
            pose = message.pose.pose if hasattr(message.pose, "pose") else message.pose
            stamps.append(message.header.stamp.to_sec())
            positions.append([pose.position.x, pose.position.y, pose.position.z])
            quaternions.append([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
            if with_sigma:
                covariance = np.asarray(message.pose.covariance).reshape(6, 6)
                sigma.append(np.sqrt(np.clip(np.diag(covariance)[:3], 0, None)))
            frame, child = message.header.frame_id, getattr(message, "child_frame_id", "")
    if not stamps:
        raise SystemExit(f"No {topic} in {Path(path).name}")
    return Trajectory(stamps, positions, Rotation.from_quat(quaternions), frame, child, sigma if with_sigma else None)


def read_points(path, topic):
    stamps, positions = [], []
    frame = ""
    with rosbag.Bag(str(path)) as bag:
        for _, message, _ in bag.read_messages(topics=[topic]):
            stamps.append(message.header.stamp.to_sec())
            positions.append([message.point.x, message.point.y, message.point.z])
            frame = message.header.frame_id
    return Trajectory(stamps, positions, None, frame) if stamps else None
