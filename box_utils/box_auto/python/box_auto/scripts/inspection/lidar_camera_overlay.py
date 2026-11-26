#!/usr/bin/env python3
"""Inspection: every lidar (Hesai, Livox, VLP-16 on the robot) projected into every box camera, the way users get them.

Each cloud is moved to its image's time with the robot's state-estimator pose (else DLIO), then projected through the
static TF of the release frames and the camera's own model (equidistant for HDR/Alphasense; the ZED after the release's
180° mount rotation, with its public frames). Lidar depth edges must land on image edges. The alignment score (mean
edge strength under the lidar's depth discontinuities, over 24 moments spread along the walked path, so a standstill
counts once) is searched over small rotations of the camera (yaw, pitch, roll) and a small image time shift: the best
offsets measure calibration and sync errors directly (robot-to-box for the VLP-16). A flat score means too little
structure to judge (N/A, not a pass).
The robot's depth cameras see only to ~4 m, mostly smooth floor, where edges are rare and the lidars' structures lie
beyond their range; they are checked on the floor instead: in base, their floor cells against the Hesai's give each
camera's roll, pitch and height (3 of its 6 extrinsic degrees of freedom).
Also checked: ZED camera_info P[3] (a baseline in P together with the camera's own frame is applied twice, box #1181).

Figures (inspection/lidar_camera/): lidar_camera_summary.png, <camera>.png (lidars × 2 moments + score curves),
<camera>_full.jpg (full resolution, Hesai); numbers in lidar_camera.json. Exits 1 when a pair FAILs.
"""
import multiprocessing
import os
from pathlib import Path
import sys

import cv2
import numpy as np
import rosbag
import rospy
from scipy.spatial.transform import Rotation

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins
from box_auto.utils.release_camera import ZED_FRAMES, mounted_camera_info

CAMERAS = [  # name, bags, image topic, info topic
    ("hdr_front", ["*_jetson_hdr_front_anon.bag", "*_jetson_hdr_front_encoding.bag"], "/gt_box/hdr_front/image_raw/compressed", "/gt_box/hdr_front/camera_info"),
    ("hdr_left", ["*_jetson_hdr_left_anon.bag", "*_jetson_hdr_left_encoding.bag"], "/gt_box/hdr_left/image_raw/compressed", "/gt_box/hdr_left/camera_info"),
    ("hdr_right", ["*_jetson_hdr_right_anon.bag", "*_jetson_hdr_right_encoding.bag"], "/gt_box/hdr_right/image_raw/compressed", "/gt_box/hdr_right/camera_info"),
] + [(f"alphasense_{side}", ["*_nuc_alphasense_anon.bag", "*_nuc_alphasense_color.bag"],
      f"/gt_box/alphasense_driver_node/cam{i}/color_corrected/image/compressed", f"/gt_box/alphasense_driver_node/cam{i}/color/camera_info")
     for i, side in enumerate(["front_center", "front_right", "front_left", "left", "right"], 1)] + [
    ("zed2i_left", ["*_jetson_zed2i_images_anon.bag", "*_jetson_zed2i_images.bag"], "/boxi/zed2i/left/image_raw/compressed", "/boxi/zed2i/left/camera_info"),
    ("zed2i_right", ["*_jetson_zed2i_images_anon.bag", "*_jetson_zed2i_images.bag"], "/boxi/zed2i/right/image_raw/compressed", "/boxi/zed2i/right/camera_info"),
]
DEPTH_CAMERAS = [  # the robot's released depth cameras (ANYmal TF): name, bag, image topic, info topic
    (f"depth_{n}", f"*_{pc}_depth_cameras.bag", f"/depth_camera_{n}/depth/image_rect_raw", f"/depth_camera_{n}/depth/camera_info")
    for pc, n in [("lpc", "front_upper"), ("lpc", "front_lower"), ("lpc", "rear_upper"), ("lpc", "rear_lower"), ("npc", "left"), ("npc", "right")]
]
# Deskewed clouds only (every point moved to the cloud stamp): a raw sweep spans 100 ms, i.e. up to 10 cm at walking
# speed, which is larger than the offsets graded here. Without a deskewed cloud the lidar is not judged.
LIDARS = [  # name, bags, topic
    ("Hesai", ["*_nuc_hesai_undist.bag"], ["/gt_box/hesai/points_undistorted"]),
    ("Livox", ["*_nuc_livox_undist.bag"], ["/gt_box/livox/lidar_undistorted"]),
    ("VLP-16", ["*_npc_velodyne_ready.bag", "*_npc_velodyne_processed.bag"], ["/anymal/velodyne/points_undistorted"]),
]
MARK_KEYS = {"Hesai": "hesai", "Livox": "livox", "VLP-16": "velodyne"}  # mission-profile keys of the lidars
MOTION = [("SE", ["*_lpc_state_estimator.bag"], "/state_estimator/pose_in_odom"), ("DLIO", ["*_hesai_dlio.bag"], "/dlio/lidar_map_odometry")]
MOMENTS, SHOWN = 24, 2
VIEW_RADIUS, MIN_VIEW_CHANGE = 5.0, 10.0  # m: a 1 rad turn changes the view like 5 m of walking; below 10 m use time
FLOOR_Z = -0.3  # m in base: silhouette points below this are on the floor (not used for pitch)
ANGLES = np.round(np.arange(-2.0, 2.0001, 0.1), 2)  # deg
SHIFTS = np.round(np.arange(-0.1, 0.1001, 0.01), 3)  # s
MIN_RANGE, MAX_RANGE, JUMP, SILHOUETTE_RANGE = 1.0, 60.0, 0.5, 30.0  # m
LIMITS = dict(rotation_deg=(0.3, 0.8), time_ms=(15.0, 40.0), sharpness=0.15, group_spread_deg=0.5, group_spread_ms=25.0,
              lidar_yaw_deg=(0.5, 1.0), lidar_yaw_iqr_deg=0.6, lidar_tilt_deg=(0.5, 1.0), depth_tilt_deg=(1.0, 2.0), depth_tilt_iqr_deg=0.5,
              min_silhouettes=300)  # silhouette points in view over all moments, per graded axis
YAWS = np.round(np.arange(-4.0, 4.0001, 0.1), 2)  # deg, lidar against Hesai
GROUPS = 4  # independent quarters of the moments that must agree
OUT = "inspection/lidar_camera"
DEPTH_CMAP = "plasma_r"  # near = bright yellow


# ------------------------------------------------------------------------------------------------------------- input
def nearest_messages(path, topic, stamps, window=0.35, wide=2.0):
    """{stamp: message} for the message with header stamp nearest to each wanted stamp."""
    found = {}
    with rosbag.Bag(str(path)) as bag:
        for stamp in stamps:
            best = None
            for span in (window, wide):
                for _, message, _ in bag.read_messages(topics=[topic], start_time=rospy.Time.from_sec(stamp - span),
                                                       end_time=rospy.Time.from_sec(stamp + span)):
                    gap = abs(message.header.stamp.to_sec() - stamp)
                    if best is None or gap < best[0]:
                        best = (gap, message)
                if best is not None and best[0] < 0.2:
                    break
            if best is not None and best[0] < 0.2:
                found[stamp] = best[1]
    return found


def first_message(path, topic):
    with rosbag.Bag(str(path)) as bag:
        for _, message, _ in bag.read_messages(topics=[topic]):
            return message
    return None


def topic_span(path, topic):
    with rosbag.Bag(str(path)) as bag:
        info = bag.get_type_and_topic_info().topics
        if topic not in info:
            return None
        return bag.get_start_time(), bag.get_end_time()


TYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def cloud_arrays(message):
    """(N,3) xyz and an (N,) scan-line index (ring / line, else zeros), finite points only, in sensor order."""
    fields = {f.name: f for f in message.fields}
    dtype = np.dtype({"names": [f.name for f in message.fields], "formats": [TYPES[f.datatype] for f in message.fields],
                      "offsets": [f.offset for f in message.fields], "itemsize": message.point_step})
    data = np.frombuffer(message.data, dtype=dtype, count=message.width * message.height)
    xyz = np.column_stack([data["x"], data["y"], data["z"]]).astype(np.float64)
    line = next((data[name].astype(int) for name in ("ring", "line") if name in fields), np.zeros(len(data), int))
    order_key = next((data[name].astype(np.float64) for name in ("timestamp", "time", "t") if name in fields), None)
    keep = np.isfinite(xyz).all(1)
    rng = np.linalg.norm(xyz, axis=1)
    keep &= (rng > MIN_RANGE) & (rng < MAX_RANGE)
    xyz, line = xyz[keep], line[keep]
    order_key = order_key[keep] if order_key is not None else None
    return xyz, line, order_key


def depth_edges(xyz, line, order_key):
    """Weights of foreground depth-discontinuity points (Levinson & Thrun): along each scan line, how much nearer a point
    is than its neighbours."""
    if not len(xyz):
        return np.zeros(0)
    if order_key is None or np.all(line == 0) and order_key is None:
        azimuth = np.arctan2(xyz[:, 1], xyz[:, 0])
        order = np.lexsort((azimuth, line))
    else:
        azimuth = np.arctan2(xyz[:, 1], xyz[:, 0])
        order = np.lexsort((azimuth if np.any(line) and order_key is None else order_key, line))
    rng = np.linalg.norm(xyz, axis=1)[order]
    same = np.r_[False, line[order][1:] == line[order][:-1]]
    previous = np.where(same, np.r_[rng[0], rng[:-1]], rng)
    following = np.where(np.r_[same[1:], False], np.r_[rng[1:], rng[-1]], rng)
    jump = np.maximum(previous - rng, following - rng)
    silhouette = (jump > np.maximum(JUMP, 0.15 * rng)) & (rng < SILHOUETTE_RANGE)
    weights = np.zeros(len(xyz))
    weights[order] = silhouette.astype(float)
    return weights


# -------------------------------------------------------------------------------------------------------- projection
class Camera:
    def __init__(self, name, info, frame, rotated):
        self.name, self.frame, self.rotated = name, frame, rotated
        self.K = np.array(info.K).reshape(3, 3)
        self.D = np.array(info.D, dtype=float)
        self.model = info.distortion_model
        self.size = (info.width, info.height)

    def project(self, points):
        """Pixels (N,2) and a mask of points that land inside the image (points in the optical frame)."""
        z = points[:, 2]
        inside = z > 0.2
        if self.model == "equidistant":
            theta = np.arctan2(np.linalg.norm(points[:, :2], axis=1), z)
            inside &= theta < np.radians(85)
        else:
            inside &= np.linalg.norm(points[:, :2], axis=1) < 1.3 * np.maximum(z, 1e-6)
        pixels = np.full((len(points), 2), -1.0)
        if inside.any():
            chosen = points[inside].reshape(-1, 1, 3).astype(np.float64)
            if self.model == "equidistant":
                result, _ = cv2.fisheye.projectPoints(chosen, np.zeros(3), np.zeros(3), self.K, self.D[:4])
            else:
                result, _ = cv2.projectPoints(chosen, np.zeros(3), np.zeros(3), self.K, self.D)
            pixels[inside] = result.reshape(-1, 2)
        w, h = self.size
        inside &= (pixels[:, 0] >= 0) & (pixels[:, 0] < w - 1) & (pixels[:, 1] >= 0) & (pixels[:, 1] < h - 1)
        return pixels, inside


def depth_points(message, K, step=4, near=0.2, far=5.0):
    """Every step-th pixel of a 16UC1 depth image (mm) as points in its optical frame (valid depths near..far m)."""
    depth = np.frombuffer(message.data, np.uint16).reshape(message.height, message.step // 2)[:, :message.width][::step, ::step] / 1000.0
    v, u = np.mgrid[0:message.height:step, 0:message.width:step]
    ok = (depth > near) & (depth < far)
    d = depth[ok]
    return np.column_stack([(u[ok] - K[0, 2]) / K[0, 0] * d, (v[ok] - K[1, 2]) / K[1, 1] * d, d])


def decode(message, rotated):
    image = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
    return np.ascontiguousarray(image[::-1, ::-1]) if rotated else image


def edge_map(image, scale=0.5):
    """Edge strength minus its neighbourhood average: high only ON an edge, so moving points into a busy region (sky
    line, texture) does not score."""
    small = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    gray = cv2.GaussianBlur(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 1.0)
    magnitude = cv2.magnitude(cv2.Sobel(gray, cv2.CV_32F, 1, 0), cv2.Sobel(gray, cv2.CV_32F, 0, 1))
    magnitude = np.minimum(magnitude / max(np.percentile(magnitude, 99), 1e-6), 1.0)
    fine, coarse = cv2.GaussianBlur(magnitude, (0, 0), 1.5), cv2.GaussianBlur(magnitude, (0, 0), 8.0)
    return fine - coarse, scale


def score(camera, edges, scale, points, weights):
    pixels, inside = camera.project(points)
    if not inside.any():
        return 0.0, 0.0
    u = np.clip((pixels[inside] * scale).astype(int), 0, [edges.shape[1] - 1, edges.shape[0] - 1])
    w = weights[inside]
    return float(np.sum(w * edges[u[:, 1], u[:, 0]])), float(np.sum(w))


# ------------------------------------------------------------------------------------------------------------- analysis
def motion_source(mission):
    for name, patterns, topic in MOTION:
        path = ins.find(mission, *patterns, required=False)
        if path is not None:
            trajectory = ins.read_odometry(path, topic)
            child = trajectory.child or "base"
            return name, trajectory, child
    return None, None, None


def spread_moments(start, end, motion, count):
    """Moments evenly spaced in how much the view changed (distance walked + VIEW_RADIUS * heading change), not in
    time: a standstill (every mission starts and ends with the AP20 static prism check) is one scene, and counting it
    many times lets one scene decide the offsets and makes the first and last quarters agree by construction."""
    if motion is None:
        return np.linspace(start, end, count)
    t = np.arange(start, end, 1.0)  # 1 s steps: pose jitter while standing does not add up
    positions, rotations = motion.at(t)
    heading = np.unwrap(rotations.as_euler("xyz")[:, 2]) if rotations is not None else np.zeros(len(t))
    view = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(positions[:, :2], axis=0), axis=1)
                                            + VIEW_RADIUS * np.abs(np.diff(heading)))])
    if view[-1] < MIN_VIEW_CHANGE:  # the robot hardly moved: time is all there is
        return np.linspace(start, end, count)
    return np.interp(np.linspace(0.0, view[-1], count), view, t)


def load_cameras(mission, names=None, inputs_only=False):
    """The box cameras in the mission (all, or the named ones) as released: frame, lens model, image bag and span.
    inputs_only: from the bags before anonymization, never an *_anon.bag (the anonymization stages, which may write
    those side by side)."""
    frames = ins.release_frames()
    cameras = []
    for name, patterns, image_topic, info_topic in CAMERAS:
        if names is not None and name not in names:
            continue
        if inputs_only:
            patterns = [pattern for pattern in patterns if not pattern.endswith("_anon.bag")]
        path = ins.find(mission, *patterns, required=False)
        if path is None or topic_span(path, image_topic) is None:
            continue
        info = first_message(path, info_topic)
        if info is None:
            continue
        rotated = info.header.frame_id in ZED_FRAMES
        if rotated:  # a native (unrotated) ZED replay: this public camera is the physical opposite side
            swap = {"/left/": "/right/", "/right/": "/left/"}
            side = "/left/" if "/left/" in image_topic else "/right/"
            image_topic, info_topic = image_topic.replace(side, swap[side]), info_topic.replace(side, swap[side])
            info = mounted_camera_info(first_message(path, info_topic))
        frame = info.header.frame_id if rotated else frames.get(image_topic, info.header.frame_id)
        camera = Camera(name, info, frame, rotated)
        camera.path, camera.topic, camera.info = path, image_topic, info
        camera.span = topic_span(path, image_topic)
        cameras.append(camera)
    return cameras


def load_lidars(mission):
    """The deskewed lidar clouds in the mission ([dict(name, path, topic, span)]) and why the others are missing."""
    lidars, skipped = [], {}
    marked = ins.known_gaps(mission)
    for name, patterns, topics in LIDARS:
        path = ins.find(mission, *patterns, required=False)
        topic = next((t for t in topics if path is not None and topic_span(path, t) is not None), None)
        if topic:
            lidars.append(dict(name=name, path=path, topic=topic, span=topic_span(path, topic)))
        elif MARK_KEYS[name] in marked:
            skipped[name] = f"not recorded (marked: {marked[MARK_KEYS[name]]})"
        else:
            skipped[name] = f"no deskewed cloud ({' or '.join(patterns)} with {' or '.join(topics)}): not judged"
    return lidars, skipped


def camera_row(camera, context):
    """One camera against every lidar at the moments: (its result row, its panels {(camera, lidar): shown items}, its
    log line or None)."""
    tree, motion, motion_child = context["tree"], context["motion"], context["motion_child"]
    lidars, moments, shown = context["lidars"], context["moments"], context["shown"]
    panels = {}
    images = nearest_messages(camera.path, camera.topic, moments)
    try:
        camera_from_base = tree.transform(camera.frame, motion_child if motion is not None else "base")
    except KeyError as error:
        return dict(camera=camera.name, frame=camera.frame, error=str(error), verdict="FAIL", lidars={}), {}, None
    row = dict(camera=camera.name, frame=camera.frame, model=camera.model, rotated_for_release=camera.rotated,
               bag=camera.path.name, images=len(images), lidars={})
    if camera.rotated:
        P = np.array(camera.info.P).reshape(3, 4)
        row["camera_info_P3"] = float(P[0, 3])
        row["camera_info"] = ("CHECK" if abs(P[0, 3]) > 1e-6 else "OK")
    if camera.model == "plumb_bob" and len(camera.D) == 5 and max(abs(camera.D[0]), abs(camera.D[1])) > 0.5:
        # |k1|, |k2| this large only occur as numerators of a rational model whose k4..k6 were dropped
        row["distortion"] = "CHECK"
        row["distortion_why"] = (f"plumb_bob D = {np.round(camera.D, 3).tolist()} looks like a rational model cut to 5 terms "
                                 "(lines bend in the overlay)")
    for lidar in lidars:
        sums = dict(rotation=[], time=[])
        used, shown_items = 0, []
        for moment, message in images.items():
            t_image = message.header.stamp.to_sec()
            if not len(lidar["stamps"]):
                continue
            t_cloud = lidar["stamps"][int(np.argmin(np.abs(lidar["stamps"] - t_image)))]
            if abs(t_cloud - t_image) > 0.12:
                continue
            cloud = lidar["clouds"][t_cloud]
            try:
                base_from_lidar = tree.transform(motion_child if motion is not None else "base", cloud["frame"])
            except KeyError as error:
                row["lidars"][lidar["name"]] = dict(error=str(error), verdict="FAIL")
                break
            points = ins.apply(base_from_lidar, cloud["xyz"])
            # Silhouettes on the floor (a floor point next to a far building) trace the horizon: they carry yaw and
            # roll, but match any horizontal image edge after a vertical shift. Pitch uses object outlines only.
            weights = cloud["weights"]
            outlines = weights * (points[:, 2] > FLOOR_Z)
            if motion is not None:
                odom_points = ins.apply(motion.matrices([t_cloud])[0], points)
                at = lambda shift: ins.apply(camera_from_base @ np.linalg.inv(motion.matrices([t_image + shift])[0]), odom_points)
            else:
                at = lambda shift: ins.apply(camera_from_base, points)
            image = decode(message, camera.rotated)
            edges, scale = edge_map(image)
            in_camera = at(0.0)
            rotation = np.zeros((3, len(ANGLES), 2))
            for axis in range(3):
                for k, a in enumerate(ANGLES):
                    rotated = in_camera @ Rotation.from_rotvec(np.radians(a) * np.eye(3)[axis]).as_matrix().T
                    rotation[axis, k] = score(camera, edges, scale, rotated, outlines if axis == 0 else weights)
            sums["rotation"].append(rotation)
            if motion is not None:
                sums["time"].append(np.array([score(camera, edges, scale, at(shift), weights) for shift in SHIFTS]))
            used += 1
            if moment in shown:
                shown_items.append(dict(image=image, points=in_camera, t=t_image, dt=t_cloud - t_image))
        else:
            pair = summarise(sums, used, motion is not None)
            pair["moments"] = used
            row["lidars"][lidar["name"]] = pair
            panels[(camera.name, lidar["name"])] = shown_items
    row["verdict"] = ins.worst([p.get("verdict") for p in row["lidars"].values()] + [row.get("camera_info"), row.get("distortion")])
    line = f"{camera.name:24s} {row['verdict']:5s} " + "  ".join(f"{k}: {v.get('verdict')} {v.get('why', '')}" for k, v in row["lidars"].items())
    return row, panels, line


# The cameras are scored side by side, one process each (forked: they share the clouds read above), at most
# CAMERA_WORKERS at once; each camera's numbers are the same as one after another (same code, same inputs).
CAMERA_WORKERS = max(1, min(8, (os.cpu_count() or 2) // 4))
_CONTEXT = {}


def _camera_job(index):
    return camera_row(_CONTEXT["cameras"][index], _CONTEXT)


def camera_rows(context):
    """camera_row of every camera, in camera order."""
    cameras = context["cameras"]
    workers = min(len(cameras), CAMERA_WORKERS)
    if workers < 2:
        return [camera_row(camera, context) for camera in cameras]
    _CONTEXT.clear()
    _CONTEXT.update(context)
    try:
        with multiprocessing.get_context("fork").Pool(workers) as pool:
            return pool.map(_camera_job, range(len(cameras)), chunksize=1)
    finally:
        _CONTEXT.clear()


def analyse(mission):
    tree = ins.StaticTree([ins.find(mission, "*_tf_minimal.bag"), ins.find(mission, "*_tf_model.bag")])
    motion_name, motion, motion_child = motion_source(mission)
    cameras = load_cameras(mission, inputs_only=True)  # the anonymization may write *_anon.bag beside this check
    spans = [camera.span for camera in cameras]
    lidars, skipped = load_lidars(mission)
    if not cameras or not lidars:
        return dict(skipped=skipped) if skipped else None
    start = max(min(s[0] for s in spans), max(l["span"][0] for l in lidars)) + 5.0
    end = min(max(s[1] for s in spans), min(l["span"][1] for l in lidars)) - 5.0
    if motion is not None:
        start, end = max(start, motion.t[0] + 1.0), min(end, motion.t[-1] - 1.0)
    moments = spread_moments(start, end, motion, MOMENTS)
    shown = [moments[int(round(f * (MOMENTS - 1)))] for f in (0.3, 0.7)]
    # clouds near each moment, per lidar
    for lidar in lidars:
        stamps = []
        for m in moments:
            stamps += [m - 0.1, m - 0.05, m, m + 0.05, m + 0.1]
        lidar["clouds"] = {}
        for message in nearest_messages(lidar["path"], lidar["topic"], stamps).values():
            stamp = message.header.stamp.to_sec()
            if stamp not in lidar["clouds"]:
                xyz, line, key = cloud_arrays(message)
                lidar["clouds"][stamp] = dict(xyz=xyz, weights=depth_edges(xyz, line, key), frame=message.header.frame_id)
        lidar["stamps"] = np.array(sorted(lidar["clouds"]))
    context = dict(tree=tree, motion=motion, motion_child=motion_child, lidars=lidars, moments=moments, shown=shown,
                   cameras=cameras)
    results, panels = [], {}
    for row, camera_panels, line in camera_rows(context):
        results.append(row)
        panels.update(camera_panels)
        if line:
            print(line, flush=True)
    return dict(cameras=cameras, lidars=lidars, results=results, panels=panels, moments=moments, start=start,
                motion=motion_name, motion_trajectory=motion, motion_child=motion_child, tree=tree, t0=min(s[0] for s in spans),
                skipped=skipped)


def peak(curve, offsets):
    """Best offset (parabolic refinement) and how clearly it stands out: the peak's rise over the curve's ends,
    relative to the peak. A peak at the range limit has sharpness 0 (no clear optimum inside the search)."""
    i = int(np.argmax(curve))
    if i < 2 or i > len(curve) - 3 or curve[i] <= 0:
        return float(offsets[i]), 0.0
    a, b, c = curve[i - 1], curve[i], curve[i + 1]
    delta = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0.0
    best = float(offsets[i] + delta * (offsets[1] - offsets[0]))
    return best, float((b - max(curve[0], curve[-1])) / b)


def summarise(sums, used, with_time):
    """Best offsets from the summed score curves; graded only when the peak is inside the search range, independent
    quarters of the moments agree on it and enough silhouettes were in view (else N/A, never a failure)."""
    if used < GROUPS * 2:
        return dict(verdict="N/A", why="too few image/cloud pairs", curves={}, checks={})
    result, checks = dict(curves={}), {}
    rotation = np.asarray(sums["rotation"])  # moments, axis, angle, (num, den)
    groups = [np.arange(g, used, GROUPS) for g in range(GROUPS)]
    result["silhouette_points"] = float(rotation[:, 1, len(ANGLES) // 2, 1].sum())

    def evaluate(label, curves_by_group, total, offsets, unit_scale, limits, spread_limit, support):
        best, sharp = peak(total, offsets)
        bests = [peak(curve, offsets)[0] for curve in curves_by_group]
        spread = float(np.ptp(bests)) * unit_scale
        result["curves"][label] = total.round(6).tolist()
        result[f"{label}_best"], result[f"{label}_sharpness"], result[f"{label}_group_spread"] = best * unit_scale, sharp, spread
        result[f"{label}_support"] = support
        stable = sharp >= LIMITS["sharpness"] and spread <= spread_limit and support >= LIMITS["min_silhouettes"]
        checks[label] = ins.grade(best * unit_scale, *limits) if stable else "N/A"

    ratio = lambda part: part[..., 0].sum(0) / np.maximum(part[..., 1].sum(0), 1e-9)
    for axis, label in enumerate(["pitch", "yaw", "roll"]):  # about the optical x (vertical shift), y (horizontal), z
        evaluate(label, [ratio(rotation[g, axis]) for g in groups], ratio(rotation[:, axis]), ANGLES, 1.0,
                 LIMITS["rotation_deg"], LIMITS["group_spread_deg"], float(rotation[:, axis, len(ANGLES) // 2, 1].sum()))
        result[f"{label}_deg"] = result.pop(f"{label}_best")
    if with_time and len(sums["time"]):
        time = np.asarray(sums["time"])  # moments, shift, (num, den)
        evaluate("time", [ratio(time[g]) for g in groups], ratio(time), SHIFTS, 1e3, LIMITS["time_ms"], LIMITS["group_spread_ms"],
                 result["silhouette_points"])
        result["time_ms"] = result.pop("time_best")
    result["checks"] = checks
    result["verdict"] = ins.worst(checks.values()) if any(v != "N/A" for v in checks.values()) else "N/A"
    off = [f"{k} {result[k + '_deg']:+.1f}°" for k in ("pitch", "yaw", "roll") if checks[k] in ("CHECK", "FAIL")]
    if checks.get("time") in ("CHECK", "FAIL"):
        off.append(f"time {result['time_ms']:+.0f} ms")
    flat = [k for k, v in checks.items() if v == "N/A"]
    result["why"] = ", ".join(off) if off else (("unstable: " + ", ".join(flat)) if flat else "")
    return result


def voxel(points, size=0.1):
    """One point per size-m voxel (keeps dense lidars from dominating and the search fast)."""
    if not len(points):
        return points
    _, index = np.unique(np.floor(points / size).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(index)]


def lidar_against_hesai(data, mission):
    """Yaw of every other lidar against the Hesai from above-ground structures (the ground plane carries no yaw), in base
    at the Hesai's time, plus the tilt between their ground planes. Robust on flat sites where 3D ICP is degenerate."""
    from scipy.spatial import cKDTree
    motion, child = data["motion_trajectory"], data["motion_child"]
    by_name = {l["name"]: l for l in data["lidars"]}
    if "Hesai" not in by_name or motion is None:
        return {}
    tree, reference = data["tree"], by_name["Hesai"]

    def in_base(stamp, cloud, t_ref):
        T = np.linalg.inv(motion.matrices([t_ref])[0]) @ motion.matrices([stamp])[0] @ tree.transform(child, cloud["frame"])
        return ins.apply(T, cloud["xyz"])

    results = {}
    for name, lidar in by_name.items():
        if name == "Hesai" or not len(lidar["stamps"]):
            continue
        curves, bests, tilts, example = [], [], [], None
        one_per_moment = sorted({reference["stamps"][int(np.argmin(np.abs(reference["stamps"] - m)))] for m in data["moments"]})
        for stamp in one_per_moment:
            other = lidar["stamps"][int(np.argmin(np.abs(lidar["stamps"] - stamp)))]
            if abs(other - stamp) > 0.06:
                continue
            h, o = in_base(stamp, reference["clouds"][stamp], stamp), in_base(other, lidar["clouds"][other], stamp)
            structure = lambda p: voxel(p[(p[:, 2] > -0.2) & (p[:, 2] < 3.0) & (np.linalg.norm(p[:, :2], axis=1) > 2)
                                          & (np.linalg.norm(p[:, :2], axis=1) < 25)])
            hs, os_ = structure(h), structure(o)
            if len(hs) < 200 or len(os_) < 100:
                continue
            kd = cKDTree(hs)
            curve = np.array([np.mean(kd.query(os_ @ Rotation.from_euler("z", y, degrees=True).as_matrix().T, distance_upper_bound=0.12,
                                               workers=4)[0] < 0.12) for y in YAWS])
            curves.append(curve)
            bests.append(peak(curve, YAWS)[0])
            tilt = ins.floor_tilt(o, h)  # floor cells both see (plane normals tilt with a curved floor and coverage)
            if tilt is not None:
                tilts.append(tilt)
            if example is None or len(os_) > len(example["other"]):
                example = dict(hesai=hs, other=os_)
        if len(bests) < 4:
            results[name] = dict(verdict="N/A", why="too few overlapping scans")
            continue
        total = np.mean(curves, axis=0)
        best = peak(total, YAWS)[0]
        iqr = float(np.subtract(*np.percentile(bests, [75, 25])))
        row = dict(yaw_deg=best, per_scan_median_deg=float(np.median(bests)), per_scan_iqr_deg=iqr, scans=len(bests),
                   overlap_at_zero=float(total[len(YAWS) // 2]), overlap_at_best=float(total.max()), curve=total.round(4).tolist(),
                   ground_tilt_deg=float("nan"))
        if len(tilts) >= 4:
            roll, pitch, dz = np.median(np.array(tilts), axis=0)
            row.update(ground_roll_deg=float(roll), ground_pitch_deg=float(pitch), ground_dz_m=float(dz),
                       ground_tilt_deg=float(np.hypot(roll, pitch)), ground_scans=len(tilts))
        checks = dict(yaw=ins.grade(best, *LIMITS["lidar_yaw_deg"]) if iqr <= LIMITS["lidar_yaw_iqr_deg"] else "N/A",
                      tilt=ins.grade(row["ground_tilt_deg"], *LIMITS["lidar_tilt_deg"]))
        row.update(checks=checks, verdict=ins.worst(checks.values()), example=example)
        row["why"] = ", ".join(f"{k} {row['yaw_deg' if k == 'yaw' else 'ground_tilt_deg']:+.1f}°" for k, v in checks.items() if v in ("CHECK", "FAIL"))
        results[name] = row
        print(f"{name:7s} vs Hesai: {row['verdict']} yaw {best:+.2f}° (per scan {row['per_scan_median_deg']:+.2f}, IQR {iqr:.2f}), "
              f"ground tilt {row['ground_tilt_deg']:.2f}°", flush=True)
    return results


def depth_against_hesai(data, mission):
    """Floor of every robot depth camera against the Hesai's floor, in base at the Hesai's time: roll, pitch and height.
    A camera whose floor is closer than the Hesai's nearest floor returns (the lower and side cameras) is N/A."""
    motion, child, tree = data["motion_trajectory"], data["motion_child"], data["tree"]
    hesai = next((lidar for lidar in data["lidars"] if lidar["name"] == "Hesai"), None)
    if hesai is None or motion is None:
        return {}
    stamps = np.array(sorted({hesai["stamps"][int(np.argmin(np.abs(hesai["stamps"] - m)))] for m in data["moments"]}))
    frames = ins.release_frames()

    def in_base(stamp, xyz, frame, t_ref):
        return ins.apply(np.linalg.inv(motion.matrices([t_ref])[0]) @ motion.matrices([stamp])[0] @ tree.transform(child, frame), xyz)

    results = {}
    for name, pattern, image_topic, info_topic in DEPTH_CAMERAS:
        path = ins.find(mission, pattern, required=False)
        info = first_message(path, info_topic) if path is not None else None
        if info is None:
            continue
        frame, K = frames.get(image_topic, info.header.frame_id), np.array(info.K).reshape(3, 3)
        tilts = []
        for message in nearest_messages(path, image_topic, stamps).values():
            t_image = message.header.stamp.to_sec()
            t_ref = stamps[int(np.argmin(np.abs(stamps - t_image)))]
            if abs(t_ref - t_image) > 0.05:
                continue
            cloud = hesai["clouds"][t_ref]
            tilt = ins.floor_tilt(in_base(t_image, depth_points(message, K), frame, t_ref), in_base(t_ref, cloud["xyz"], cloud["frame"], t_ref),
                                  cell=0.25, radius=(0.5, 6.0))
            if tilt is not None:
                tilts.append(tilt)
        if len(tilts) < 4:
            results[name] = dict(frame=frame, verdict="N/A", moments=len(tilts),
                                 why="its floor is closer than the Hesai's nearest floor returns (not judged)")
            continue
        per_moment = np.array(tilts)
        (roll, pitch, dz), iqr = np.median(per_moment, axis=0), np.subtract(*np.percentile(per_moment, [75, 25], axis=0))
        row = dict(frame=frame, moments=len(tilts), roll_deg=float(roll), pitch_deg=float(pitch), dz_m=float(dz),
                   tilt_deg=float(np.hypot(roll, pitch)), iqr_roll_deg=float(iqr[0]), iqr_pitch_deg=float(iqr[1]), iqr_dz_m=float(iqr[2]),
                   per_moment=per_moment.round(4).tolist())
        stable = max(iqr[:2]) <= LIMITS["depth_tilt_iqr_deg"]
        row["verdict"] = ins.grade(row["tilt_deg"], *LIMITS["depth_tilt_deg"]) if stable else "N/A"
        row["why"] = (f"floor tilt {row['tilt_deg']:.1f}° (roll {roll:+.1f}°, pitch {pitch:+.1f}°, height {100 * dz:+.1f} cm)"
                      if row["verdict"] in ("CHECK", "FAIL") else "" if stable else "per-moment floor tilts disagree (not judged)")
        results[name] = row
        print(f"{name:18s} vs Hesai floor: {row['verdict']} roll {roll:+.2f}° pitch {pitch:+.2f}° dz {100 * dz:+.1f} cm "
              f"(IQR {iqr[0]:.2f}°, {iqr[1]:.2f}°; {len(tilts)} moments)", flush=True)
    return results


def plot_depth(plt, results, folder, subtitle, verdict):
    if not results:
        return None
    names = list(results)
    fig = plt.figure(figsize=(13.5, 5.0))
    ins.header(fig, "Robot depth cameras against the Hesai floor (robot frame)", subtitle + " · floor cells both see, per moment", verdict)
    ax = fig.add_axes([0.06, 0.2, 0.66, 0.6])
    for i, name in enumerate(names):
        row = results[name]
        if "per_moment" not in row:
            ax.text(i, 0, "not judged:\nfloor too close", ha="center", va="center", fontsize=7.5, color=ins.MUTED)
            continue
        values = np.asarray(row["per_moment"])
        for k, label in enumerate(("roll", "pitch")):
            ax.scatter(i + (k - 0.5) * 0.24 + np.linspace(-0.06, 0.06, len(values)), values[:, k], s=9, color=ins.SERIES[k],
                       linewidths=0, alpha=0.8, label=label if i == names.index(next(n for n in names if "per_moment" in results[n])) else None)
            ax.plot([i + (k - 0.5) * 0.24 - 0.1, i + (k - 0.5) * 0.24 + 0.1], [np.median(values[:, k])] * 2, color=ins.INK, lw=1.4)
    ax.axhline(0, color=ins.AXIS, lw=0.6)
    for limit in LIMITS["depth_tilt_deg"]:
        ax.axhspan(-limit, limit, color=ins.AXIS, alpha=0.08, lw=0)
    ax.set_xticks(range(len(names)))
    ax.set_xticklabels([n.replace("depth_", "").replace("_", " ") for n in names])
    ax.set_ylabel("floor tilt against the Hesai (°)")
    ax.legend(loc="upper left", fontsize=8, markerscale=1.5)
    lines = [f"{n.replace('depth_', '')}: {r['verdict']}" + (f" · tilt {r['tilt_deg']:.2f}°, height {100 * r['dz_m']:+.1f} cm"
                                                           if "tilt_deg" in r else "") for n, r in results.items()]
    fig.text(0.75, 0.8, "\n".join(lines), fontsize=8.2, color=ins.INK_2, va="top", linespacing=1.8)
    fig.text(0.75, 0.2, f"Grades the tilt: OK ≤ {LIMITS['depth_tilt_deg'][0]}°, FAIL > {LIMITS['depth_tilt_deg'][1]}°.\n"
             "Yaw and x/y need structure the depth\ncameras do not share with the lidars.", fontsize=7.5, color=ins.MUTED, va="bottom")
    ins.footer(fig, "lidar_camera_overlay.py")
    return ins.save(fig, folder / "depth_vs_hesai.png")


def plot_lidars(plt, results, folder, subtitle, verdict):
    names = [n for n, r in results.items() if "example" in r]
    if not names:
        return None
    fig = plt.figure(figsize=(13.5, 6.4))
    ins.header(fig, "Lidars against the Hesai (robot frame)", subtitle + " · above-ground structures, yaw searched about the robot's vertical", verdict)
    for i, name in enumerate(names):
        row = results[name]
        ax = fig.add_axes([0.04 + i * 0.33, 0.1, 0.29, 0.72])
        h, o = row["example"]["hesai"], row["example"]["other"]
        ax.scatter(h[:, 0], h[:, 1], s=0.6, color=ins.AXIS, linewidths=0, label="Hesai")
        ax.scatter(o[:, 0], o[:, 1], s=0.9, color=ins.SERIES[0], linewidths=0, label=f"{name} as in TF")
        fixed = o @ Rotation.from_euler("z", row["yaw_deg"], degrees=True).as_matrix().T
        ax.scatter(fixed[:, 0], fixed[:, 1], s=0.9, color=ins.SERIES[1], linewidths=0, label=f"{name} rotated {row['yaw_deg']:+.1f}°")
        ax.set_aspect("equal"); ax.set_xlim(-25, 25); ax.set_ylim(-25, 25)
        ax.set_xlabel("x forward (m)"); ax.set_ylabel("y left (m)")
        ax.set_title(f"{name}: yaw {row['yaw_deg']:+.2f}°", fontsize=10, pad=18)
        ax.text(0, 1.015, f"per scan {row['per_scan_median_deg']:+.1f}° (IQR {row['per_scan_iqr_deg']:.1f}°, {row['scans']} scans) · "
                f"ground tilt {row['ground_tilt_deg']:.2f}°", transform=ax.transAxes, fontsize=7.3, color=ins.MUTED, va="bottom")
        ax.legend(loc="lower left", markerscale=8, fontsize=7.5)
        ins.chip(ax, 1.0, 1.075, row["verdict"], size=7.5, transform=ax.transAxes, va="bottom")
    ax = fig.add_axes([0.7, 0.1, 0.28, 0.72])
    for i, name in enumerate(names):
        curve = np.asarray(results[name]["curve"])
        ax.plot(YAWS, curve, color=ins.SERIES[i], lw=1.4, label=name)
        ax.scatter([results[name]["yaw_deg"]], [curve.max()], s=22, color=ins.SERIES[i], edgecolor=ins.SURFACE, linewidth=1.2, zorder=4)
    ax.axvline(0, color=ins.AXIS, lw=0.6)
    ax.set_xlabel("yaw applied to the lidar (°)"); ax.set_title("Share of structure points within 12 cm of the Hesai's", fontsize=9)
    ax.legend(loc="upper left", fontsize=7.5)
    ins.footer(fig, "lidar_camera_overlay.py")
    return ins.save(fig, folder / "lidars_vs_hesai.png")


# ------------------------------------------------------------------------------------------------------------- figures
def render(image, points, camera, width=None, size=1.0):
    """The image desaturated, lidar points on top coloured by distance (crisp, OpenCV drawing at full resolution)."""
    import matplotlib.cm as cm
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    base = cv2.cvtColor((0.62 * gray + 18).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    canvas = cv2.addWeighted(base, 0.8, image, 0.2, 0)
    pixels, inside = camera.project(points)
    distance = np.linalg.norm(points[inside], axis=1)
    order = np.argsort(-distance)  # near points on top
    colours = (cm.get_cmap(DEPTH_CMAP)(np.clip((np.log(distance) - np.log(1.0)) / (np.log(40.0) - np.log(1.0)), 0, 1))[:, :3] * 255)
    radius = max(1, int(round(size * image.shape[1] / 1000)))
    for (u, v), colour in zip(pixels[inside][order].astype(int), colours[order].astype(int)):
        cv2.circle(canvas, (int(u), int(v)), radius, (int(colour[2]), int(colour[1]), int(colour[0])), -1, lineType=cv2.LINE_AA)
    return canvas


def plot_camera(plt, data, row, folder, subtitle):
    camera = next(c for c in data["cameras"] if c.name == row["camera"])
    lidars = [l["name"] for l in data["lidars"] if l["name"] in row["lidars"]]
    aspect = camera.size[1] / camera.size[0]
    panel_w, gap = 4.4, 0.14
    image_h = (panel_w - gap) * aspect
    width = 0.3 + panel_w * len(lidars) + 0.1
    height = 1.05 + SHOWN * (image_h + 0.08) + 1.9
    fig = plt.figure(figsize=(width, height))
    ins.header(fig, f"{camera.name.replace('_', ' ')} · lidar edges on image edges",
               subtitle + f" · frame {camera.frame}" + (" · rotated 180° as released" if camera.rotated else ""), row["verdict"])
    top = height - 1.0
    for c, name in enumerate(lidars):
        pair = row["lidars"][name]
        x = 0.3 + c * panel_w
        for r, item in enumerate(data["panels"].get((camera.name, name), [])[:SHOWN]):
            y = top - (r + 1) * image_h - r * 0.08
            ax = fig.add_axes([x / width, y / height, (panel_w - gap) / width, image_h / height])
            ax.imshow(cv2.cvtColor(render(item["image"], item["points"], camera, size=1.6), cv2.COLOR_BGR2RGB))
            ax.set_axis_off()
            ax.text(0.012, 0.972, f"{name} · t = {item['t'] - data['t0']:.0f} s · cloud {1e3 * item['dt']:+.0f} ms",
                    transform=ax.transAxes, fontsize=7.5, color="#ffffff", va="top",
                    bbox=dict(boxstyle="round,pad=0.25", facecolor="#0b0b0bcc", edgecolor="none"))
        curves = pair.get("curves", {})
        base_y, plot_h = 0.62, 0.9
        text = (f"{name}:  yaw {pair.get('yaw_deg', np.nan):+.2f}°  pitch {pair.get('pitch_deg', np.nan):+.2f}°  "
                f"roll {pair.get('roll_deg', np.nan):+.2f}°" + (f"  time {pair['time_ms']:+.0f} ms" if "time_ms" in pair else ""))
        fig.text(x / width, (base_y + plot_h + 0.32) / height, text, fontsize=7.6, color=ins.INK, va="bottom")
        ins.chip(fig, (x + panel_w - gap) / width, (base_y + plot_h + 0.3) / height, pair.get("verdict", "N/A"), size=7, ha="right", va="bottom")
        ax = fig.add_axes([(x + 0.05) / width, base_y / height, (panel_w * 0.58 - 0.1) / width, plot_h / height])
        for label, colour in (("yaw", ins.SERIES[0]), ("pitch", ins.SERIES[1]), ("roll", ins.SERIES[2])):
            if label in curves:
                curve = np.asarray(curves[label])
                ax.plot(ANGLES, (curve - curve.min()) / max(np.ptp(curve), 1e-12), color=colour, lw=1.2, label=label)
        ax.axvline(0, color=ins.AXIS, lw=0.6)
        ax.set_yticks([]); ax.tick_params(labelsize=6.5)
        ax.set_xlabel("camera rotation offset (°)", fontsize=7)
        ax.legend(loc="lower center", ncol=3, fontsize=6.5, handlelength=1.1, columnspacing=0.7, borderaxespad=0.1)
        if "time" in curves:
            ax2 = fig.add_axes([(x + panel_w * 0.6 + 0.05) / width, base_y / height, (panel_w * 0.4 - gap - 0.08) / width, plot_h / height])
            curve = np.asarray(curves["time"])
            ax2.plot(SHIFTS * 1e3, (curve - curve.min()) / max(np.ptp(curve), 1e-12), color=ins.INK_2, lw=1.2)
            ax2.axvline(0, color=ins.AXIS, lw=0.6)
            ax2.set_yticks([]); ax2.tick_params(labelsize=6.5)
            ax2.set_xlabel("image time offset (ms)", fontsize=7)
    ins.footer(fig, "lidar_camera_overlay.py · points coloured by distance: 1 m yellow → 40 m purple · curves: edge alignment (higher = better)")
    return ins.save(fig, folder / f"{camera.name}.png")


def plot_summary(plt, data, folder, subtitle, verdict):
    rows = data["results"]
    lidars = [l["name"] for l in data["lidars"]]
    lidar_rows = data.get("lidar_rows", {})
    height = 1.7 + 0.42 * len(rows) + (0.75 if lidar_rows else 0)
    fig = plt.figure(figsize=(13.5, height))
    ins.header(fig, "Lidar into camera: calibration and sync", subtitle, verdict)
    top, step = 1 - 1.35 / height, 0.42 / height
    xs = [0.2 + 0.25 * i for i in range(len(lidars))]
    for x, name in zip(xs, lidars):
        fig.text(x, top + 0.45 / height, name, fontsize=10, fontweight="semibold", color=ins.INK)
        fig.text(x, top + 0.22 / height, "offset yaw · pitch · roll · time  (– = not stable)", fontsize=7, color=ins.MUTED)
    for i, row in enumerate(rows):
        y = top - i * step
        if i % 2 == 0:
            fig.patches.append(plt.Rectangle((0.008, y - step * 0.62), 0.984, step, transform=fig.transFigure, color="#f3f3f0", zorder=0))
        fig.text(0.012, y, row["camera"].replace("_", " "), fontsize=9, color=ins.INK, va="center")
        for x, name in zip(xs, lidars):
            pair = row["lidars"].get(name)
            if not pair:
                fig.text(x, y, "–", fontsize=8, color=ins.MUTED, va="center")
                continue
            if "error" in pair:
                text = pair["error"][:40]
            else:
                checks = pair.get("checks", {})
                shown = lambda key, unit, digits: ("–" if checks.get(key, "N/A") == "N/A" else f"{pair[key + '_' + unit]:+.{digits}f}"
                                                   + ("°" if unit == "deg" else " ms"))
                text = " · ".join([shown("yaw", "deg", 1), shown("pitch", "deg", 1), shown("roll", "deg", 1)]
                                  + ([shown("time", "ms", 0)] if "time_ms" in pair else []))
            ins.chip(fig, x, y, pair.get("verdict", "N/A"), size=7, ha="left", va="center")
            fig.text(x + 0.062, y, text, fontsize=8, color=ins.INK_2, va="center")
        if row.get("distortion") == "CHECK":
            fig.text(0.988, y - 0.13 / height, "distortion: 5 of 8 terms", fontsize=7.5, color=ins.INK, va="center", ha="right")
        if "camera_info" in row:
            fig.text(0.988, y + (0.1 / height if row.get("distortion") == "CHECK" else 0), f"camera_info P[3] {row['camera_info_P3']:+.1f}" + (" (#1181)" if row["camera_info"] != "OK" else ""),
                     fontsize=7.5, color=ins.INK_2 if row["camera_info"] == "OK" else ins.INK, va="center", ha="right")
    if lidar_rows:
        y = top - len(rows) * step - 0.25 / height
        fig.text(0.012, y, "lidar vs Hesai", fontsize=9, fontweight="semibold", color=ins.INK, va="center")
        fig.text(0.012, y - 0.2 / height, "yaw from structures · ground tilt", fontsize=7, color=ins.MUTED, va="center")
        for x, name in zip(xs, lidars):
            row = lidar_rows.get(name)
            if row is None:
                fig.text(x, y, "reference" if name == "Hesai" else "–", fontsize=8, color=ins.MUTED, va="center")
                continue
            ins.chip(fig, x, y, row["verdict"], size=7, ha="left", va="center")
            text = (f"yaw {row['yaw_deg']:+.2f}° · tilt {row['ground_tilt_deg']:.2f}°" if "yaw_deg" in row else row.get("why", ""))
            fig.text(x + 0.062, y, text, fontsize=8, color=ins.INK_2, va="center")
    fig.text(0.012, 0.32 / height, f"N/A = offsets not stable across independent quarters of the moments (too little structure; not a pass). Limits: rotation OK ≤ {LIMITS['rotation_deg'][0]}°, "
             f"FAIL > {LIMITS['rotation_deg'][1]}°; time OK ≤ {LIMITS['time_ms'][0]:g} ms, FAIL > {LIMITS['time_ms'][1]:g} ms. "
             f"Motion between cloud and image from {data['motion'] or 'nothing (static)'}.", fontsize=7.2, color=ins.INK_2)
    ins.footer(fig, "lidar_camera_overlay.py")
    return ins.save(fig, folder / "lidar_camera_summary.png")


def main():
    mission = Path(MISSION_DATA)
    folder = mission / OUT
    folder.mkdir(parents=True, exist_ok=True)
    prefix = ins.mission_prefix(mission)
    data = analyse(mission)
    if data is None or "results" not in data:
        skipped = (data or {}).get("skipped", {})
        ins.write_report(folder, "lidar_camera", dict(check="lidar_camera", mission=ins.mission_name(mission), verdict="N/A",
                                                      why="no cameras or no deskewed lidar clouds", lidars_skipped=skipped))
        print("No cameras or no deskewed lidar clouds: nothing to project.", skipped)
        return 0
    for name, why in data["skipped"].items():
        print(f"{name}: {why}")
    lidar_rows = lidar_against_hesai(data, mission)
    data["lidar_rows"] = lidar_rows
    depth_rows = depth_against_hesai(data, mission)
    verdict = ins.worst([r["verdict"] for r in data["results"]] + [r["verdict"] for r in lidar_rows.values()]
                        + [r["verdict"] for r in depth_rows.values()])
    subtitle = f"{ins.mission_name(mission)} · {prefix}"
    plt = ins.style()
    figures = [plot_summary(plt, data, folder, subtitle + f" · {len(data['results'])} cameras × {len(data['lidars'])} lidars, {MOMENTS} moments", verdict)]
    figure = plot_lidars(plt, lidar_rows, folder, subtitle, ins.worst(r["verdict"] for r in lidar_rows.values()))
    if figure:
        figures.append(figure)
    figure = plot_depth(plt, depth_rows, folder, subtitle, ins.worst(r["verdict"] for r in depth_rows.values()))
    if figure:
        figures.append(figure)
    for row in data["results"]:
        if row.get("lidars"):
            figures.append(plot_camera(plt, data, row, folder, subtitle))
            camera = next(c for c in data["cameras"] if c.name == row["camera"])
            item = (data["panels"].get((camera.name, "Hesai")) or [None])[0]
            if item is not None:
                full = folder / f"{camera.name}_full.jpg"
                cv2.imwrite(str(full), render(item["image"], item["points"], camera, size=1.2), [cv2.IMWRITE_JPEG_QUALITY, 92])
                figures.append(full)
    report = dict(check="lidar_camera", mission=ins.mission_name(mission), prefix=prefix, verdict=verdict, motion=data["motion"], limits=LIMITS,
                  angles_deg=ANGLES.tolist(), shifts_s=SHIFTS.tolist(), cameras=data["results"],
                  lidars_vs_hesai={k: {a: b for a, b in v.items() if a != "example"} for k, v in lidar_rows.items()},
                  depth_vs_hesai=depth_rows, lidars_skipped=data["skipped"], figures=[f.name for f in figures])
    ins.write_report(folder, "lidar_camera", report)
    print(f"Lidar into camera: {verdict}")
    return 1 if verdict == "FAIL" else 0


if __name__ == "__main__":
    sys.exit(main())
