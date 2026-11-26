"""Faces and plates followed through the images of one stream from the boxes the detector found (seeds).

Every seed is followed forward and backward, up to REACH images each way: a step predicts the box with the optical flow
under it (DIS, as in box_carry) and finds it again by its appearance (normalised cross-correlation of the last matched
patch, in a window around the prediction). A track ends when the match is weaker than MIN_MATCH (the object is hidden,
turned away or left the image), when it reaches a seed of the same kind on the same object, or after REACH images. It
covers a face on images where the detector, run on every Nth image, did not find it: between detected images and on a
detected image where the detector missed it.

Only images within REACH of a seed (and those next to an image listed in ``also``) are decoded. Streaming: images go
in by index (add), the boxes of an image are final once REACH (at least 1) later images went in (or at finish). A followed box is
[x0, y0, x1, y1, kind, origin]. Each final image also comes with the optical flow from the image before it and to the
image after it (None where not computed), so that the image motion under any box can be measured (motion()).
"""
from collections import deque
from typing import Dict, List, Sequence

import cv2
import numpy as np

import box_carry

REACH = 9  # images followed each way from a seed
MIN_MATCH = 0.5  # normalised cross-correlation
SEARCH = 0.5  # search window around the prediction, of the box size
GROW = box_carry.GROW  # per followed image


def _iou(a: Sequence[float], b: Sequence[float]) -> float:
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    inter = w * h
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)


def _motion(box: Sequence[float], field) -> np.ndarray:
    """Median image motion under a box (field: box_carry pixels per CELL)."""
    if field is None:
        return np.zeros(2)
    h, w = field.shape[:2]
    c = box_carry.CELL
    x0, y0 = int(np.clip(box[0] // c, 0, w - 1)), int(np.clip(box[1] // c, 0, h - 1))
    x1, y1 = int(np.clip(box[2] // c, 0, w - 1)), int(np.clip(box[3] // c, 0, h - 1))
    return np.median(field[y0:y1 + 1, x0:x1 + 1].reshape(-1, 2).astype(np.float32), axis=0)


def _patch(image: np.ndarray, box: Sequence[float]):
    x0, y0, x1, y1 = (int(round(v)) for v in box[:4])
    h, w = image.shape[:2]
    if x0 < 0 or y0 < 0 or x1 > w or y1 > h or x1 - x0 < 4 or y1 - y0 < 4:
        return None
    return image[y0:y1, x0:x1]


def _find(image: np.ndarray, template: np.ndarray, predicted: Sequence[float]):
    """(box, score) of the template's best match around the predicted box, or None."""
    th, tw = template.shape[:2]
    r = max(6.0, SEARCH * max(tw, th))
    h, w = image.shape[:2]
    x0, y0 = int(max(0, predicted[0] - r)), int(max(0, predicted[1] - r))
    x1, y1 = int(min(w, predicted[0] + tw + r)), int(min(h, predicted[1] + th + r))
    if x1 - x0 < tw or y1 - y0 < th:
        return None
    window = image[y0:y1, x0:x1]
    if float(window.std()) < 1.0 or float(template.std()) < 1.0:
        return None
    result = cv2.matchTemplate(window, template, cv2.TM_CCOEFF_NORMED)
    _, score, _, (lx, ly) = cv2.minMaxLoc(result)
    return [x0 + lx, y0 + ly, x0 + lx + tw, y0 + ly + th], float(score)


def motion(box: Sequence[float], field) -> List[float]:
    """Image motion (dx, dy) under a box from a flow field of add()/finish() (0, 0 without one)."""
    return [float(v) for v in _motion(box, field)]


class Tracker:
    """Seeds: {image index: [[x0, y0, x1, y1, kind, origin], ...]} (detected boxes); also: indices of further images
    whose flow is wanted (e.g. with carried boxes). Images in order with add(index, gray) — only those needed() — then
    finish(); both return [(index, [followed box, ...], flow from the image before, flow to the image after)] of the
    images that became final."""

    def __init__(self, seeds: Dict[int, List[list]], count: int, reach: int = REACH, also: Sequence[int] = ()):
        self.seeds, self.count, self.reach = seeds, count, reach
        wanted = np.zeros(count + 1, np.int32)
        for index, before, after in [(i, reach, reach) for i in seeds] + [(i, 1, 1) for i in also]:
            wanted[max(0, index - before)] += 1
            wanted[min(count, index + after + 1)] -= 1
        self.wanted = np.cumsum(wanted)[:count] > 0
        self.fields: Dict[int, np.ndarray] = {}
        self.dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_FAST)
        self.frames = deque()  # (index, gray, field from index - 1 or None)
        self.small = None
        self.forward = []  # [box, kind, origin, template, left]
        self.found: Dict[int, List[list]] = {}
        self.emitted = -1
        self.steps = 0

    def needed(self, index: int) -> bool:
        return bool(self.wanted[index])

    def _flow(self, index, gray):
        small = cv2.resize(gray, (gray.shape[1] // 4, gray.shape[0] // 4), interpolation=cv2.INTER_AREA)
        field = None
        if self.small is not None and self.frames and self.frames[-1][0] == index - 1 and small.shape == self.small.shape:
            flow = self.dis.calc(self.small, small, None)
            p = box_carry.POOL
            h, w = flow.shape[0] // p * p, flow.shape[1] // p * p
            field = flow[:h, :w].reshape(h // p, p, w // p, p, 2).mean(axis=(1, 3)) * 4
        self.small = small
        return field

    def _seeded(self, index, box, kind):
        return any(s[4] == kind and _iou(s, box) > 0.3 for s in self.seeds.get(index, []))

    def _keep(self, index, box, kind, origin):
        self.found.setdefault(index, []).append([*[float(v) for v in box[:4]], kind, origin])

    def add(self, index: int, gray: np.ndarray):
        field = self._flow(index, gray)
        if field is not None:
            self.fields[index] = field
        previous = self.frames[-1] if self.frames and self.frames[-1][0] == index - 1 else None
        self.frames.append((index, gray, field))
        while self.frames and self.frames[0][0] < index - self.reach:
            self.frames.popleft()
        alive = []
        for box, kind, origin, template, left in (self.forward if previous is not None else []):
            motion = _motion(box, field)
            match = _find(gray, template, [box[0] + motion[0], box[1] + motion[1]])
            self.steps += 1
            if match is None or match[1] < MIN_MATCH or self._seeded(index, match[0], kind):
                continue
            g = GROW * max(box[2] - box[0], box[3] - box[1]) * (self.reach - left + 1)
            found = match[0]
            self._keep(index, [found[0] - g, found[1] - g, found[2] + g, found[3] + g], kind, origin)
            patch = _patch(gray, found)
            if left > 1 and patch is not None:
                alive.append([found, kind, origin, patch.copy(), left - 1])
        self.forward = alive
        for seed in self.seeds.get(index, []):
            box, kind, origin = seed[:4], seed[4], seed[5]
            template = _patch(gray, box)
            if template is None:
                continue
            if self.reach > 0:
                self.forward.append([list(box), kind, origin, template.copy(), self.reach])
                self._backward(box, kind, origin, template)
        return self._emit(index - max(self.reach, 1))  # an image is final with the flow to the next one

    def _backward(self, box, kind, origin, template):
        frames = list(self.frames)
        for step, k in enumerate(range(len(frames) - 2, -1, -1), 1):
            later, earlier = frames[k + 1], frames[k]
            if later[0] != earlier[0] + 1 or later[2] is None:
                return
            motion = _motion(box, later[2])
            match = _find(earlier[1], template, [box[0] - motion[0], box[1] - motion[1]])
            self.steps += 1
            if match is None or match[1] < MIN_MATCH or self._seeded(earlier[0], match[0], kind):
                return
            found = match[0]
            g = GROW * max(box[2] - box[0], box[3] - box[1]) * step
            self._keep(earlier[0], [found[0] - g, found[1] - g, found[2] + g, found[3] + g], kind, origin)
            template = _patch(earlier[1], found)
            box = found
            if template is None:
                return

    def _emit(self, until: int):
        out = []
        while self.emitted < min(until, self.count - 1):
            self.emitted += 1
            e = self.emitted
            out.append((e, self.found.pop(e, []), self.fields.pop(e, None), self.fields.get(e + 1)))
        return out

    def finish(self):
        return self._emit(self.count - 1)


def track(seeds: Dict[int, List[list]], images, count: int, reach: int = REACH):
    """The followed boxes {index: [box, ...]} from seeds and (index, gray) pairs of at least the needed images, in order."""
    tracker = Tracker(seeds, count, reach)
    result = {}
    for index, gray in images:
        if tracker.needed(index):
            result.update({i: boxes for i, boxes, *_ in tracker.add(index, gray)})
    result.update({i: boxes for i, boxes, *_ in tracker.finish()})
    return {index: boxes for index, boxes in result.items() if boxes}
