#!/usr/bin/env python3
"""Anonymization: drop detector boxes that the lidar shows are not a face or a plate.

Runs between the anonymizer's detection pass (--boxes-out) and its writing pass (--boxes-in). For every image with a
detected box, the deskewed Hesai and Livox clouds nearest in time (at most CLOUD_GAP away) are moved to the image time
with the robot's pose (state estimator, else DLIO) and projected into the camera (release TF, lens model). The points in
the middle of a box (INNER of its width and height) give its distance: a low percentile of their range, so that a face
in front of a wall gets the face's distance, not the wall's. Real width = box width in px x distance / focal length.
A face wider than FACE_MAX_M (a bench, a window) or a plate wider than PLATE_MAX_M (a barrier, a drain cover) is not
one: the detection is dropped, and with it every box carried from it to other images. A box with fewer than MIN_POINTS
lidar points in it cannot be judged and stays. Without clouds or a pose the boxes pass unchanged.

usage: anonymization_lidar_filter.py <boxes.json> <out.json> [--mission <folder>]
Writes the kept boxes (same format) and <out stem>_report.json (counts, every dropped detection with distance and width).
"""
import argparse
import bisect
import json
from pathlib import Path
import sys

import numpy as np
import rosbag

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "inspection"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import anonymization_geometry as geometry  # noqa: E402
import lidar_camera_overlay as overlay  # noqa: E402
from lidar_on_camera import read_cloud  # noqa: E402

FACE_MAX_M, PLATE_MAX_M = 0.5, 1.0  # real face boxes measured 0.12-0.35 m wide, real plates 0.18-0.52 m
INNER = 0.6  # the box's middle: fraction of width and height
NEAR_PERCENTILE = 15
MIN_POINTS = 3
CLOUD_GAP = 0.06  # s


def judge(box, pixels, ranges, focal):
    """(distance m, width m) of a box from the projected points (pixels N x 2, ranges N), or None with too few points."""
    x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    mx, my = (1 - INNER) / 2 * w, (1 - INNER) / 2 * h
    inside = (pixels[:, 0] >= x0 + mx) & (pixels[:, 0] <= x1 - mx) & (pixels[:, 1] >= y0 + my) & (pixels[:, 1] <= y1 - my)
    if inside.sum() < MIN_POINTS:
        return None
    distance = float(np.percentile(ranges[inside], NEAR_PERCENTILE))
    return distance, w * distance / focal


def too_big(kind, width_m):
    return width_m > (FACE_MAX_M if kind == "face" else PLATE_MAX_M)


class Clouds:
    """The deskewed clouds of one lidar in time order, read once (streaming): nearest(t) for increasing t."""

    def __init__(self, lidar):
        self.lidar, self.bag = lidar, rosbag.Bag(str(lidar["path"]))
        self.messages = self.bag.read_messages(topics=[lidar["topic"]])
        self.window = []  # (stamp, cloud) around the current time

    def nearest(self, t):
        while not self.window or self.window[-1][0] < t + CLOUD_GAP:
            message = next(self.messages, None)
            if message is None:
                break
            cloud = message[1]
            self.window.append((cloud.header.stamp.to_sec(), cloud))
        self.window = [item for item in self.window if item[0] >= t - CLOUD_GAP] or self.window[-1:]
        best = min(self.window, key=lambda item: abs(item[0] - t), default=None)
        return None if best is None or abs(best[0] - t) > CLOUD_GAP else read_cloud(best[1])

    def close(self):
        self.bag.close()


def filter_boxes(data, mission, cache=None):
    """The kept boxes (same structure as data["topics"]) and the report. cache: folder for the mission's camera models,
    TF and poses (anonymization_geometry), shared by the anonymization stages."""
    report = dict(check="anonymization_lidar_filter", limits=dict(face_max_m=FACE_MAX_M, plate_max_m=PLATE_MAX_M,
                  inner=INNER, near_percentile=NEAR_PERCENTILE, min_points=MIN_POINTS, cloud_gap_s=CLOUD_GAP), topics={}, dropped=[])
    topics = data["topics"]
    if not any(box[5] >= 0 for images in topics.values() for _, boxes in images for box in boxes):
        report["why"] = "no detection"
        return topics, report
    # by the topic each camera model really reads: a native ZED replay's public left camera is the bag's right topic
    by_topic = geometry.cameras(mission, list(topics), cache)
    names = {topic: by_topic[topic].name if topic in by_topic else None for topic in topics}
    cameras = {by_topic[topic].name: by_topic[topic] for topic in topics if topic in by_topic}
    lidars, skipped = geometry.lidars(mission, cache)
    motion_name, motion, child = geometry.motion(mission, cache)
    report.update(lidars=[lidar["name"] for lidar in lidars], lidars_skipped=skipped, motion=motion_name)
    if not lidars or motion is None or not cameras:
        report["why"] = "no deskewed cloud" if not lidars else "no robot pose" if motion is None else "no camera model"
        return topics, report
    tree = geometry.tree(mission, cache)
    # every detected box (score >= 0) of every image, in time order
    work = sorted((stamp / 1e9, topic, index) for topic, images in topics.items() if names[topic] in cameras
                  for index, (stamp, boxes) in enumerate(images) if stamp is not None and any(b[5] >= 0 for b in boxes))
    rejected = {topic: set() for topic in topics}
    for topic in topics:
        report["topics"][topic] = dict(camera=names[topic], detections=0, judged=0, dropped_faces=0, dropped_plates=0)
    readers = [Clouds(lidar) for lidar in lidars]
    try:
        for t_image, topic, index in work:
            camera = cameras[names[topic]]
            camera_from_base = tree.transform(camera.frame, child)
            projected = []
            for reader in readers:
                cloud = reader.nearest(t_image)
                if cloud is None:
                    continue
                move = np.linalg.inv(motion.matrices([t_image])[0]) @ motion.matrices([cloud["stamp"]])[0]
                points = ins.apply(camera_from_base @ move @ tree.transform(child, cloud["frame"]), cloud["xyz"])
                pixels, inside = camera.project(points)
                if camera.rotated:  # boxes are in the bag's native (unrotated) pixels
                    pixels = np.column_stack([camera.size[0] - 1 - pixels[:, 0], camera.size[1] - 1 - pixels[:, 1]])
                projected.append((pixels[inside], np.linalg.norm(points[inside], axis=1)))
            if not projected:
                continue
            pixels = np.concatenate([p for p, _ in projected])
            ranges = np.concatenate([r for _, r in projected])
            stats = report["topics"][topic]
            for box in topics[topic][index][1]:
                kind, coords, score, origins = box[0], box[1:5], box[5], box[6] if len(box) > 6 else []
                if score < 0:
                    continue
                stats["detections"] += 1
                measured = judge(coords, pixels, ranges, camera.K[0, 0])
                if measured is None:
                    continue
                stats["judged"] += 1
                if too_big(kind, measured[1]):
                    rejected[topic].update(origins)
                    stats["dropped_faces" if kind == "face" else "dropped_plates"] += 1
                    report["dropped"].append(dict(topic=topic, index=index, stamp=topics[topic][index][0], kind=kind, box=coords,
                                                  score=score, distance_m=round(measured[0], 2), width_m=round(measured[1], 2)))
    finally:
        for reader in readers:
            reader.close()
    kept = {topic: [[stamp, [b for b in boxes if not (len(b) > 6 and b[6] and set(b[6]) <= rejected[topic])]]
                    for stamp, boxes in images] for topic, images in topics.items()}
    for topic, images in topics.items():
        report["topics"][topic]["boxes_removed"] = sum(len(boxes) for _, boxes in images) - sum(len(boxes) for _, boxes in kept[topic])
    return kept, report


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("boxes", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--mission", type=Path, default=Path(MISSION_DATA))
    args = parser.parse_args()
    data = json.loads(args.boxes.read_text())
    kept, report = filter_boxes(data, args.mission)
    args.out.write_text(json.dumps(dict(data, topics=kept, lidar_filter=dict(dropped=len(report["dropped"])))))
    args.out.with_name(args.out.stem + "_report.json").write_text(json.dumps(report, indent=1))
    totals = {key: sum(t.get(key, 0) for t in report["topics"].values()) for key in ("detections", "judged", "dropped_faces",
                                                                                      "dropped_plates", "boxes_removed")}
    print("Lidar filter:", report.get("why") or f"{totals} (lidars {report['lidars']}, pose {report['motion']})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
