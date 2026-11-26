#!/usr/bin/env python3
"""Anonymization of the cameras that look where the HDR cameras look (Alphasense, ZED): boxes moved over from the three
HDR cameras instead of a detector run of their own; own detection only where the HDR cameras cannot help.

The HDR anonymization stages write the final boxes of every HDR image (detected, carried and followed, each with the
image motion under it: anonymizer --boxes-final). For a target image taken at t, the boxes of the HDR images just before
and after t are moved along that motion to t, put at the distances a face (FACE_M) or a plate (PLATE_M) of their size
has, and projected into the target camera (release TF, lens model): the moved box covers both ends of that distance range
plus MARGIN of its size. Tested on the labelled Jesus College images: moved boxes land within ~3 px of the Alphasense
camera's own detections. The moved boxes get the score MOVED (-3): the anonymizer blurs them on their image only.

The cameras' stamps need not agree to the millisecond (processed dubendorf_1: Alphasense 12.5 ms and ZED 17.5 ms early
against HDR front). The lag of each target camera is measured from the robot's turning, which moves every image sideways
together: the per-image horizontal optical flow over the focal length (turn rate) of the target's first topic is
cross-correlated with HDR front's over LAG_IMAGES HDR images from 30 % into the recording and the target's images of the
same time span (LAG_RANGE, LAG_STEP), and used when the correlation reaches LAG_MIN_CORRELATION; otherwise 0.

A target image is detected on its own (listed for the anonymizer's --detect-only) when one of the HDR cameras that sees
into it has no image within GAP before and after its moment (an HDR recording that starts later or ends earlier, a
dropout). Its own boxes are followed from there by the anonymizer's tracker. Within a span of such images every EVERY-th
is detected, and the span's first and last.

The bottom rows of the Alphasense images (the ground just in front of the robot) lie below the HDR cameras' view and get
no moved boxes; on the labelled Jesus College images no real face lies there.

usage: anonymization_transfer.py <target bag> <moved boxes out.json> <detect-only out.json> --hdr <final boxes.json> ...
                                 [--topics ...] [--mission DIR]
Writes the moved boxes (anonymizer boxes format), the images to detect and <moved stem>_report.json.
"""
import argparse
import bisect
import hashlib
import json
from pathlib import Path
import struct
import sys

import cv2
import numpy as np
import rosbag
import rospy

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "inspection"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import anonymization_geometry as geometry  # noqa: E402
import lidar_camera_overlay as overlay  # noqa: E402

FACE_M, PLATE_M = (0.10, 0.30), (0.25, 0.60)  # real widths of face / plate boxes
MARGIN = 0.15  # of the moved box's size, plus 3 px
GAP = 0.12  # s: an HDR image must lie this close before and after the target image's moment
EVERY = 3  # own detection on every EVERY-th image of an uncovered span
MOVED = -3.0
OVERLAP_SHARE = 0.01  # an HDR camera sees into a target camera when this share of the target's rays lands in it
LAG_IMAGES, LAG_RANGE, LAG_STEP, LAG_MIN_CORRELATION = 1000, 0.1, 0.0025, 0.8  # images, s, s


def rays(camera, pixels):
    """Unit rays in the camera's optical frame through pixels (N x 2, the camera's own upright pixels)."""
    points = np.asarray(pixels, np.float64).reshape(-1, 1, 2)
    if camera.model == "equidistant":
        normal = cv2.fisheye.undistortPoints(points, camera.K, camera.D[:4])
    else:
        normal = cv2.undistortPoints(points, camera.K, camera.D)
    normal = normal.reshape(-1, 2)
    out = np.column_stack([normal, np.ones(len(normal))])
    return out / np.linalg.norm(out, axis=1, keepdims=True)


def project(camera, points):
    """Pixels of points in the camera's optical frame (in front of it, within 85° of its axis); others dropped."""
    z = points[:, 2]
    angle = np.arctan2(np.linalg.norm(points[:, :2], axis=1), z)
    keep = (z > 0.05) & (angle < np.radians(85))
    if not keep.any():
        return np.zeros((0, 2))
    chosen = points[keep].reshape(-1, 1, 3)
    zero = np.zeros(3)
    if camera.model == "equidistant":
        pixels = cv2.fisheye.projectPoints(chosen, zero, zero, camera.K, camera.D[:4])[0]
    else:
        pixels = cv2.projectPoints(chosen, zero, zero, camera.K, camera.D)[0]
    return pixels.reshape(-1, 2)


def project_all(camera, points):
    """(pixels, ok) of points in the camera's optical frame: ok where in front of it within 85° of its axis."""
    z = points[:, 2]
    ok = (z > 0.05) & (np.arctan2(np.linalg.norm(points[:, :2], axis=1), z) < np.radians(85))
    pixels = np.zeros((len(points), 2))
    if ok.any():
        pixels[ok] = project(camera, points[ok])
    return pixels, ok


def native(camera, pixels):
    """Pixels of the camera's upright model in the bag's own pixels (a native ZED replay is rotated by 180°)."""
    if not camera.rotated:
        return pixels
    return np.column_stack([camera.size[0] - 1 - pixels[:, 0], camera.size[1] - 1 - pixels[:, 1]])


def moved_boxes(boxes, source, target, target_from_source):
    """The boxes ([kind, x0, y0, x1, y1, ...] in source camera pixels) in the target camera's native pixels, all at once:
    [x0, y0, x1, y1] per box, or None for a box outside the target camera."""
    if not boxes:
        return []
    corners = np.array([box[1:5] for box in boxes], np.float64)
    if source.rotated:
        w, h = source.size[0] - 1, source.size[1] - 1
        corners = np.column_stack([w - corners[:, 2], h - corners[:, 3], w - corners[:, 0], h - corners[:, 1]])
    width = np.maximum(corners[:, 2] - corners[:, 0], 1.0)
    metres = np.array([FACE_M if box[0] == "face" else PLATE_M for box in boxes])
    near, far = source.K[0, 0] * metres[:, 0] / width, source.K[0, 0] * metres[:, 1] / width
    steps = np.linspace(0.0, 1.0, 3)
    xs = corners[:, [0]] + (corners[:, [2]] - corners[:, [0]]) * steps  # n x 3
    ys = corners[:, [1]] + (corners[:, [3]] - corners[:, [1]]) * steps
    grid = np.stack([np.repeat(xs, 3, axis=1), np.tile(ys, (1, 3))], axis=2)  # n x 9 x 2
    direction = rays(source, grid.reshape(-1, 2)).reshape(len(boxes), 9, 3)
    points = np.concatenate([direction * near[:, None, None], direction * far[:, None, None]], axis=1)  # n x 18 x 3
    pixels, ok = project_all(target, ins.apply(target_from_source, points.reshape(-1, 3)))
    pixels, ok = native(target, pixels).reshape(len(boxes), 18, 2), ok.reshape(len(boxes), 18)
    lo = np.where(ok[..., None], pixels, np.inf).min(axis=1)
    hi = np.where(ok[..., None], pixels, -np.inf).max(axis=1)
    g = MARGIN * np.max(hi - lo, axis=1, initial=0.0) + 3
    w, h = target.size
    out = np.column_stack([np.maximum(0.0, lo[:, 0] - g), np.maximum(0.0, lo[:, 1] - g),
                           np.minimum(float(w), hi[:, 0] + g), np.minimum(float(h), hi[:, 1] + g)])
    good = (ok.sum(axis=1) >= 2) & (out[:, 2] > out[:, 0]) & (out[:, 3] > out[:, 1])
    return [list(row) if keep else None for row, keep in zip(out.tolist(), good)]


def moved_box(box, source, target, target_from_source):
    """One box (source camera pixels, kind) in the target camera's native pixels, or None outside it."""
    return moved_boxes([box], source, target, target_from_source)[0]


def overlaps(source, target, target_from_source):
    """Whether the source camera sees into the target camera (target rays at 3 m landing in the source image)."""
    w, h = target.size
    u, v = np.meshgrid(np.linspace(8, w - 8, 24), np.linspace(8, h - 8, 18))
    pixels = native(target, np.column_stack([u.ravel(), v.ravel()]))  # rays of the upright model: undo the rotation
    points = rays(target, pixels) * 3.0
    seen = project(source, ins.apply(np.linalg.inv(target_from_source), points))
    inside = (seen[:, 0] >= 0) & (seen[:, 0] < source.size[0]) & (seen[:, 1] >= 0) & (seen[:, 1] < source.size[1])
    return inside.sum() >= OVERLAP_SHARE * len(points)


class Source:
    """One HDR camera's final boxes: stamps (s) and per image [[kind, x0, y0, x1, y1, score, origins, motion], ...]."""

    def __init__(self, name, topic, images):
        self.name, self.topic = name, topic
        self.stamps = [stamp / 1e9 for stamp, _ in images]
        self.boxes = [boxes for _, boxes in images]

    def around(self, t):
        """(index before, index after, fraction) of the image pair around t, or None without images within GAP."""
        k = bisect.bisect_right(self.stamps, t) - 1
        if k < 0 or k + 1 >= len(self.stamps):
            if 0 <= k < len(self.stamps) and abs(self.stamps[k] - t) < 1e-4:
                return k, k, 0.0
            return None
        before, after = self.stamps[k], self.stamps[k + 1]
        if t - before > GAP or after - t > GAP:
            return None
        return k, k + 1, (t - before) / (after - before)

    def at(self, pair):
        """The boxes moved to the moment between the pair: forward from the earlier image, backward from the later."""
        k, j, a = pair
        out = []
        for box in self.boxes[k]:
            m = box[7] if len(box) > 7 else [0.0, 0.0, 0.0, 0.0]
            out.append([box[0], box[1] + a * m[2], box[2] + a * m[3], box[3] + a * m[2], box[4] + a * m[3], box[6]])
        if j != k:
            for box in self.boxes[j]:
                m = box[7] if len(box) > 7 else [0.0, 0.0, 0.0, 0.0]
                b = 1 - a
                out.append([box[0], box[1] - b * m[0], box[2] - b * m[1], box[3] - b * m[0], box[4] - b * m[1], box[6]])
        return out


def turn_rate(path, topic, focal, count=LAG_IMAGES, window=None):
    """(times s, turn rates rad/s) from the horizontal optical flow of count images from 30 % into a recording, or of
    every image within window (start s, end s): the target camera is read over the reference camera's window."""
    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_FAST)
    times, rates, previous = [], [], None
    with rosbag.Bag(str(path)) as bag:
        start = bag.get_start_time() + 0.3 * (bag.get_end_time() - bag.get_start_time()) if window is None else window[0] - 1.0
        end = rospy.Time.from_sec(window[1] + 1.0) if window is not None else None
        for number, (_, message, _) in enumerate(bag.read_messages(topics=[topic], start_time=rospy.Time.from_sec(start), end_time=end)):
            if window is None and number > count:
                break
            image = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_4)
            t = message.header.stamp.to_sec()
            if image is not None and previous is not None and image.shape == previous[1].shape and t > previous[0]:
                flow = dis.calc(previous[1], image, None)
                times.append((t + previous[0]) / 2)
                rates.append(float(np.median(flow[..., 0])) * 4 / focal / (t - previous[0]))
            previous = (t, image) if image is not None else previous
    return np.array(times), np.array(rates)


def time_lag(reference, target):
    """(lag s, correlation): target stamp t shows the moment of reference stamp t - lag (0 when they do not correlate).
    reference / target: (times, turn rates); a camera rotated by 180° sees the turn mirrored."""
    (ref_t, ref), (t, rate) = reference, target
    best = (0.0, 0.0)
    if len(ref) < 50 or len(rate) < 50 or np.std(ref) < 1e-3:
        return best
    for lag in np.arange(-LAG_RANGE, LAG_RANGE + LAG_STEP / 2, LAG_STEP):
        x = np.interp(ref_t, t - lag, rate, left=np.nan, right=np.nan)
        ok = ~np.isnan(x)
        if ok.sum() < 50 or np.std(x[ok]) < 1e-9:
            continue
        c = abs(float(np.corrcoef(x[ok], ref[ok])[0, 1]))
        if c > best[1]:
            best = (float(lag), c)
    return best if best[1] >= LAG_MIN_CORRELATION else (0.0, best[1])


def image_stamps(bag_path, topics):
    """{topic: [header stamp (ns) per image in bag order]} (headers read from the serialized messages)."""
    stamps = {topic: [] for topic in topics}
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, raw, _ in bag.read_messages(topics=list(topics), raw=True):
            _, secs, nsecs = struct.unpack_from("<III", raw[1], 0)
            stamps[topic].append(secs * 1_000_000_000 + nsecs)
    return stamps


REFERENCE = "turn_rate_hdr_front"  # cache name of the HDR front turn rate, which every target's lag is measured against
HDR_FRONT = next(topic for name, _, topic, _ in overlay.CAMERAS if name == "hdr_front")


def _name(kind, bag, topics):
    return f"{kind}_{Path(bag).stem}_{hashlib.sha1(chr(10).join(topics).encode()).hexdigest()[:8]}"


def stamps(bag, topics, cache=None):
    """image_stamps, kept in the cache (anonymization_geometry) while the bag is unchanged."""
    return geometry.cached(cache, _name("stamps", bag, topics), [bag], lambda: image_stamps(bag, topics))


def reference(front, cache=None):
    """(times, turn rates) of the HDR front camera (its model front)."""
    return geometry.cached(cache, REFERENCE, [front.path], lambda: turn_rate(front.path, front.topic, front.K[0, 0]))


def target_turn_rate(bag, topic, target, front, cache=None):
    """(times, turn rates) of one target topic (camera model target) over the HDR front reference's time span."""
    ref = reference(front, cache)
    if not len(ref[0]):
        return np.zeros(0), np.zeros(0)
    return geometry.cached(cache, _name("turn_rate", bag, [topic]), [bag, front.path],
                           lambda: turn_rate(bag, topic, target.K[0, 0], window=(ref[0][0], ref[0][-1])))


def read_ahead_items(mission, bag, topics, cache):
    """(cache name, read) of what transfer() reads from the target bag before it needs any HDR box: its image stamps
    and the turn rates for the time lag (camera models and TF: anonymization_geometry.mission_items)."""
    def turn():
        front = geometry.cameras(mission, [HDR_FRONT], cache).get(HDR_FRONT)
        target = geometry.cameras(mission, [topics[0]], cache).get(topics[0])
        if front is not None and target is not None:
            target_turn_rate(bag, topics[0], target, front, cache)
    def front_turn():
        front = geometry.cameras(mission, [HDR_FRONT], cache).get(HDR_FRONT)
        if front is not None:
            reference(front, cache)
    return [(_name("stamps", bag, topics), lambda: stamps(bag, topics, cache)), (REFERENCE, front_turn),
            (_name("turn_rate", bag, [topics[0]]), turn)]


def spans(flags):
    """[(first, last)] of the runs of True."""
    out, start = [], None
    for i, flag in enumerate(list(flags) + [False]):
        if flag and start is None:
            start = i
        elif not flag and start is not None:
            out.append((start, i - 1))
            start = None
    return out


def transfer(target_bag, topics, finals, mission, cache=None):
    """(moved boxes {topic: [[stamp ns, boxes]]}, images to detect {topic: [index]}, report). cache: folder for the
    mission's camera models, TF and HDR front turn rate (anonymization_geometry), shared by the anonymization stages."""
    report = dict(check="anonymization_transfer", limits=dict(face_m=FACE_M, plate_m=PLATE_M, margin=MARGIN, gap_s=GAP,
                  every=EVERY), topics={})
    sources = []
    for path in finals:
        data = json.loads(Path(path).read_text())
        for topic, images in data["topics"].items():
            sources.append(Source(Path(path).name, topic, images))
    by_topic = geometry.cameras(mission, list(topics) + [source.topic for source in sources], cache)
    tree = geometry.tree(mission, cache)
    image_times = stamps(target_bag, topics, cache)
    front = next((by_topic[source.topic] for source in sources if "hdr_front" in source.topic and source.topic in by_topic), None)
    first = by_topic.get(topics[0])
    lag, correlation = 0.0, 0.0
    if front is not None and first is not None:
        ref = reference(front, cache)
        if len(ref[0]):
            lag, correlation = time_lag(ref, target_turn_rate(target_bag, topics[0], first, front, cache))
    report.update(lag_s=round(lag, 4), lag_correlation=round(correlation, 3), lag_from=topics[0])
    moved, detect = {}, {}
    for topic in topics:
        target = by_topic.get(topic)
        n = len(image_times[topic])
        usable = []
        for source in sources:
            camera = by_topic.get(source.topic)
            if target is None or camera is None:
                continue
            target_from_source = tree.transform(target.frame, camera.frame)
            if overlaps(camera, target, target_from_source):
                usable.append((source, camera, target_from_source))
        uncovered = []
        rows = [[stamp, []] for stamp in image_times[topic]]
        pending = {source.topic: [] for source, *_ in usable}  # (image, box at the image's moment) per HDR camera
        for index, stamp in enumerate(image_times[topic]):
            pairs = [(source, source.around(stamp / 1e9 - lag)) for source, *_ in usable]
            uncovered.append(not usable or any(pair is None for _, pair in pairs))
            for source, pair in pairs:
                if pair is not None:
                    pending[source.topic] += [(index, box) for box in source.at(pair)]
        for source, camera, transform in usable:  # all boxes of one camera pair projected at once
            items = pending[source.topic]
            for (index, box), placed in zip(items, moved_boxes([box for _, box in items], camera, target, transform)):
                if placed is not None:
                    rows[index][1].append([box[0], *[round(v, 1) for v in placed], MOVED, [f"{source.topic}:{o}" for o in box[5]]])
        count = sum(len(boxes) for _, boxes in rows)
        chosen = set()
        for first, last in spans(uncovered):
            chosen.update(range(first, last + 1, EVERY))
            chosen.add(last)
        moved[topic] = rows
        detect[topic] = sorted(chosen)
        report["topics"][topic] = dict(camera=target.name if target else None, images=n,
                                       hdr_cameras=[source.topic for source, *_ in usable],
                                       images_without_hdr=int(sum(uncovered)), detected_on_own=len(chosen), moved_boxes=count,
                                       spans_without_hdr=[[round(image_times[topic][a] / 1e9, 3), round(image_times[topic][b] / 1e9, 3)]
                                                          for a, b in spans(uncovered)][:50])
        if target is None:
            report["topics"][topic]["why"] = "no camera model: every image detected on its own"
    return moved, detect, report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("target", type=Path)
    parser.add_argument("moved", type=Path)
    parser.add_argument("detect", type=Path)
    parser.add_argument("--hdr", type=Path, nargs="+", required=True, help="Final boxes of the HDR cameras (--boxes-final)")
    parser.add_argument("--topics", nargs="+", required=True)
    parser.add_argument("--mission", type=Path, default=Path(MISSION_DATA))
    args = parser.parse_args(argv)
    moved, detect, report = transfer(args.target, args.topics, args.hdr, args.mission)
    args.moved.write_text(json.dumps(dict(settings=dict(moved_from=[p.name for p in args.hdr]), topics=moved)))
    args.detect.write_text(json.dumps(detect))
    args.moved.with_name(args.moved.stem + "_report.json").write_text(json.dumps(report, indent=1))
    print("Transfer:", {topic: {k: v for k, v in t.items() if k != "spans_without_hdr"} for topic, t in report["topics"].items()})
    return 0


if __name__ == "__main__":
    sys.exit(main())
