"""DLIO's heading against the IE TC solution: the dlio stage's own check and the IE heading check's.

DLIO (LiDAR-inertial, no GNSS) keeps its yaw up to a slow drift; the IE TC solution has the absolute heading. Through
the static TF (DLIO's lidar frame -> cpt7_imu) their difference stays at its start value up to that drift: within 0.8 deg
over 5-6 minutes on dubendorf_1 and dubendorf_2 (2026-11-16). On dubendorf_3 DLIO followed IE within 0.9 deg until 1:35,
wavered (up to 10 deg) and lost its heading at 2:18 (about 180 deg to the end; its path 466 m long against IE's 202 m)
while the robot walked normally: a wrong DLIO trajectory, which the stages using it (public TF, inspection, MCAP) must not
take.
A constant difference (an extrinsic error, the Hesai yaw correction) cancels: only the change from the start counts.
Times are from the recording's start (the lidar bag's first message) when it is given, else from DLIO's first pose."""
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation, Slerp

IE = "/boxi/inertial_explorer/tc/"
DLIO_ODOMETRY = "/dlio/lidar_map_odometry"
LOST_DEG = 5.0  # DLIO's yaw this far from IE's (against their difference at the start): DLIO lost its heading
LOST_FOR_S = 2.0  # ... for at least this long (not one bad pose)
WANDER_DEG = 1.0  # within LOST_DEG but over this (detrended, p95): DLIO's yaw wanders more than its drift (a note)
START_S = 30.0  # the start difference: the median over DLIO's first 30 s inside the IE solution
AGREE_DEG = 1.0  # "follows IE's": within this


def ie_solution(path):
    """The IE TC solution of an IE TC bag: stamps (ns), attitude (cpt7_imu in ENU), body velocity, heading, heading SD."""
    stamps, quaternions, velocity, heading, heading_sd = [], [], [], {}, {}
    with rosbag.Bag(path) as bag:
        for topic, message, _ in bag.read_messages(topics=[IE + "odometry", IE + "raw"]):
            stamp = message.header.stamp.to_nsec()
            if topic.endswith("odometry"):
                o, v = message.pose.pose.orientation, message.twist.twist.linear
                stamps.append(stamp); quaternions.append([o.x, o.y, o.z, o.w]); velocity.append([v.x, v.y, v.z])
            else:
                heading[stamp], heading_sd[stamp] = message.orientation_hrp.x, message.orientation_hrp_std.x
    stamps = np.array(stamps)
    return (stamps, Rotation.from_quat(quaternions), np.array(velocity),
            np.array([heading[s] for s in stamps]), np.array([heading_sd[s] for s in stamps]))


def static_rotations(paths):
    """rotation(parent, child) over the /tf_static of the bags (mapping child vectors into parent), and the graph."""
    edges = {}
    for path in paths:
        with rosbag.Bag(path) as bag:
            for _, message, _ in bag.read_messages(topics=["/tf_static"]):
                for item in message.transforms:
                    r = item.transform.rotation
                    edges[(item.header.frame_id, item.child_frame_id)] = Rotation.from_quat([r.x, r.y, r.z, r.w])
    graph = {}
    for (parent, child), rotation in edges.items():
        graph.setdefault(parent, []).append((child, rotation)); graph.setdefault(child, []).append((parent, rotation.inv()))

    def rotation(parent, child):
        todo, seen = [(parent, Rotation.identity())], {parent}
        while todo:
            frame, value = todo.pop(0)
            if frame == child:
                return value
            for following, step in graph.get(frame, []):
                if following not in seen:
                    seen.add(following); todo.append((following, value * step))
        raise SystemExit(f"No static TF path {parent} -> {child}")
    return rotation, graph


def dlio_poses(path):
    """DLIO's poses: stamps (ns), attitude (lidar in DLIO's map), positions, the lidar frame."""
    stamps, quaternions, positions, frame = [], [], [], None
    with rosbag.Bag(path) as bag:
        for _, message, _ in bag.read_messages(topics=[DLIO_ODOMETRY]):
            o, p = message.pose.pose.orientation, message.pose.pose.position
            stamps.append(message.header.stamp.to_nsec()); quaternions.append([o.x, o.y, o.z, o.w]); positions.append([p.x, p.y, p.z])
            frame = frame or message.child_frame_id
    return np.array(stamps), Rotation.from_quat(quaternions) if quaternions else None, np.array(positions), frame or "hesai_lidar"


def clock(seconds):
    seconds = int(round(seconds))
    return f"{seconds // 60}:{seconds % 60:02d}"


def compare(t_ie, R_ie, t_dlio, R_dlio, R_lidar_cpt7, zero_ns=None, ie_xyz=None, dlio_xyz=None):
    """IE minus DLIO yaw at DLIO's poses inside the IE solution, against its start value: a dict with the numbers and
    `lost` (DLIO lost its heading: where, how far) or None when there is nothing to compare."""
    inside = (t_dlio > t_ie[0]) & (t_dlio < t_ie[-1])
    if inside.sum() < 2:
        return None
    offset = Slerp(t_ie / 1e9, R_ie)(t_dlio[inside] / 1e9) * (R_dlio[inside] * R_lidar_cpt7).inv()
    forward = offset.apply([1.0, 0.0, 0.0])
    yaw = np.degrees(np.unwrap(np.arctan2(forward[:, 1], forward[:, 0])))
    zero = t_dlio[0] if zero_ns is None else zero_ns
    seconds = (t_dlio[inside] - zero) / 1e9
    deviation = yaw - np.median(yaw[seconds - seconds[0] <= START_S])
    over = np.abs(deviation) > LOST_DEG
    lost_at = None
    for k in np.flatnonzero(over):
        window = (seconds >= seconds[k]) & (seconds <= seconds[k] + LOST_FOR_S)
        if over[window].all():
            lost_at = int(k)
            break
    kept = slice(None) if lost_at is None else slice(0, lost_at)
    minutes = seconds[kept] / 60.0
    trend = np.polyfit(minutes, deviation[kept], 1) if len(minutes) > 1 else np.zeros(2)
    detrended = deviation[kept] - np.polyval(trend, minutes)
    result = dict(n=int(inside.sum()), start_s=round(float(seconds[0]), 1), end_s=round(float(seconds[-1]), 1),
                  max_abs_deg=round(float(np.abs(deviation).max()), 2), end_deg=round(float(deviation[-1]), 2),
                  drift_deg_per_min=round(float(trend[0]), 3), detrended_p95_deg=round(float(np.percentile(np.abs(detrended), 95)), 3),
                  limit_deg=LOST_DEG, lost=None)
    if lost_at is not None:
        off = int(np.argmax(np.abs(deviation) > AGREE_DEG))  # the first pose more than AGREE_DEG off: the trouble starts
        steps = [(float(seconds[k]), float(deviation[k])) for k in
                 sorted({int(np.searchsorted(seconds, at)) for at in np.arange(seconds[lost_at] + 20, seconds[-1], 20)} - {len(seconds)})]
        result["lost"] = dict(off_s=round(float(seconds[off]), 1), lost_s=round(float(seconds[lost_at]), 1),
                              agreed_within_deg=round(float(np.abs(deviation[:off]).max()) if off else 0.0, 2),
                              wavered_deg=round(float(np.abs(deviation[off:lost_at]).max()) if lost_at > off else 0.0, 1),
                              steps=[(round(at, 1), round(value, 1)) for at, value in steps])
    if ie_xyz is not None and dlio_xyz is not None and len(ie_xyz) > 1 and len(dlio_xyz) > 1:
        length = lambda xy: float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))
        result["path_m"] = dict(ie=round(length(np.asarray(ie_xyz)[:, :2]), 1), dlio=round(length(np.asarray(dlio_xyz)[:, :2]), 1))
    return result


def describe(result):
    """The finding in plain words: DLIO lost its heading (an error), wanders (a note) or follows IE (fine)."""
    if result is None:
        return "no DLIO pose inside the IE TC solution: DLIO's heading could not be compared"
    lost = result["lost"]
    if lost:
        parts = ", ".join(f"{abs(value):.0f}° at {clock(at)}" for at, value in lost["steps"][:3])  # every 20 s after they part
        path = result.get("path_m")
        wavers = lost["lost_s"] - lost["off_s"] > LOST_FOR_S
        return (f"DLIO lost its heading {clock(lost['lost_s'])} into the recording: its yaw follows the IE TC heading within "
                f"{max(lost['agreed_within_deg'], 0.1):.1f}° until {clock(lost['off_s'])}"
                + (f", then wavers (up to {lost['wavered_deg']:.0f}°)" if wavers else "")
                + f" and parts from it at {clock(lost['lost_s'])} (more than {LOST_DEG:.0f}° for over {LOST_FOR_S:.0f} s)"
                + (f": {parts}" if parts else "") + f"; {abs(result['end_deg']):.0f}° at its end ({clock(result['end_s'])})"
                + (f". DLIO's path is {path['dlio']:.0f} m long, IE's {path['ie']:.0f} m" if path else "")
                + f". DLIO's trajectory is wrong from {clock(lost['off_s'])} on.")
    if result["detrended_p95_deg"] > WANDER_DEG:
        return (f"DLIO's yaw wanders up to {result['max_abs_deg']:.1f}° from the IE TC heading (95 % within "
                f"{result['detrended_p95_deg']:.1f}° after its drift of {result['drift_deg_per_min']:+.2f}°/min); under the "
                f"{LOST_DEG:.0f}° that would mean DLIO lost its heading")
    return (f"DLIO's yaw follows the IE TC heading within {result['max_abs_deg']:.2f}° over "
            f"{clock(result['end_s'] - result['start_s'])} (drift {result['drift_deg_per_min']:+.2f}°/min)")
