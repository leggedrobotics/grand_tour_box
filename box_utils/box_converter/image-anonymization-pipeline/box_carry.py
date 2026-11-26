"""Boxes for the images between detected ones (detection on every Nth image of a stream).

Optical flow (DIS, on the image decoded at 1/4 size) is kept at 1/16 of the image size per image pair. A detected box is
carried forward from its image and backward from the next detected one with the median flow under it; it is also moved
with its own speed (measured against the previous / next detected image) and interpolated between two detected images
where the same object is found in both. Carried boxes grow with every image (GROW of their size, plus a quarter of their
speed), so a box that lags behind a moving face still covers it. ``hold`` then adds the boxes of the neighbouring images
(today's one-image fill is hold=1).

A box is [x0, y0, x1, y1, *origin]: whatever follows the four coordinates (e.g. the id of the detection) travels with the
box; an interpolated box carries the origins of both detections. A later filter can so drop everything that came from
a detection it rejects.
"""
from concurrent.futures import ThreadPoolExecutor
import threading
from typing import List, Sequence

import cv2
import numpy as np

GROW = 0.03  # of the box size per carried image
FLOW_DECODE = cv2.IMREAD_REDUCED_GRAYSCALE_4
POOL = 4  # flow cells of 4 x 4 decoded pixels: 1/16 of the image
CELL = 4 * POOL  # image pixels per flow cell

Box = List[float]


_POOL: List[ThreadPoolExecutor] = []
_LOCAL = threading.local()


def _pool() -> ThreadPoolExecutor:
    if not _POOL:
        _POOL.append(ThreadPoolExecutor(THREADS, thread_name_prefix="flow"))
    return _POOL[0]


THREADS = 8  # decoding and DIS release the GIL: 3,606 HDR images in 3.9 s instead of 26.6 s in one thread
WINDOW = 64  # image pairs in flight per stream: memory stays flat on long recordings


def _dis():
    if not hasattr(_LOCAL, "dis"):  # one DIS per thread (not thread-safe)
        _LOCAL.dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_FAST)
    return _LOCAL.dis


def _decode(data: bytes) -> np.ndarray:
    image = cv2.imdecode(np.frombuffer(data, np.uint8), FLOW_DECODE)
    if image is None:
        raise ValueError("Image could not be decoded for the optical flow")
    return image


def _small(image: np.ndarray) -> np.ndarray:
    if image.ndim == 3:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if image.dtype != np.uint8:
        image = cv2.convertScaleAbs(image, alpha=255.0 / max(1.0, float(image.max())))
    return cv2.resize(image, (image.shape[1] // 4, image.shape[0] // 4), interpolation=cv2.INTER_AREA)


def _pair(first, second) -> np.ndarray:
    a, b = first.result(), second.result()
    if a.shape != b.shape:
        field = np.zeros((1, 1, 2), np.float32)
    else:
        field = _dis().calc(a, b, None)
        h, w = field.shape[0] // POOL * POOL, field.shape[1] // POOL * POOL
        field = field[:h, :w].reshape(h // POOL, POOL, w // POOL, POOL, 2).mean(axis=(1, 3))
    return (field * 4).astype(np.float16)


class Flow:
    """Flow between consecutive images of one stream, from their compressed (JPEG/PNG) bytes in order. Decoding and
    DIS run on a shared thread pool while the caller goes on; fields (read when done) waits for the rest."""

    def __init__(self):
        self.previous = None  # future of the last image (1/4 size, gray)
        self.pending = []  # futures of fields, in order
        self._fields: List[np.ndarray] = []  # fields[i]: image i -> i + 1, in image pixels per cell, float16

    def add(self, data: bytes) -> None:
        """The next image as compressed bytes."""
        self._add(_pool().submit(_decode, bytes(data)))

    def add_image(self, image: np.ndarray) -> None:
        """The next image as decoded pixels (BGR or gray, any depth)."""
        self._add(_pool().submit(_small, image))

    def _add(self, image) -> None:
        if self.previous is not None:
            self.pending.append(_pool().submit(_pair, self.previous, image))
        self.previous = image
        while len(self.pending) > WINDOW:
            self._fields.append(self.pending.pop(0).result())

    @property
    def fields(self) -> List[np.ndarray]:
        while self.pending:
            self._fields.append(self.pending.pop(0).result())
        return self._fields


def _centre(box: Sequence[float]) -> np.ndarray:
    return np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])


def _grown(box: Sequence[float], extra: float = 0.0) -> Box:
    g = GROW * max(box[2] - box[0], box[3] - box[1]) + 1 + extra
    return [box[0] - g, box[1] - g, box[2] + g, box[3] + g, *box[4:]]


def _shift(box: Box, field: np.ndarray, sign: int) -> Box:
    h, w = field.shape[:2]
    x0, y0 = int(np.clip(box[0] // CELL, 0, w - 1)), int(np.clip(box[1] // CELL, 0, h - 1))
    x1, y1 = int(np.clip(box[2] // CELL, 0, w - 1)), int(np.clip(box[3] // CELL, 0, h - 1))
    patch = field[y0:y1 + 1, x0:x1 + 1].reshape(-1, 2).astype(np.float32)
    dx, dy = np.median(patch, axis=0) * sign
    return _grown([box[0] + dx, box[1] + dy, box[2] + dx, box[3] + dy, *box[4:]])


def _match(earlier: Sequence[Box], later: Sequence[Box], gap: int):
    """Pairs (earlier box, later box) of the same object in two detected images gap images apart."""
    pairs, used = [], set()
    for box in later:
        reach = 1.5 * max(box[2] - box[0], box[3] - box[1], 30) * (1 + 0.2 * gap)
        best = min(((np.abs(_centre(p) - _centre(box)).max(), k) for k, p in enumerate(earlier) if k not in used), default=None)
        if best is not None and best[0] < reach:
            used.add(best[1])
            pairs.append((earlier[best[1]], box))
    return pairs


def _moved(box: Box, speed: np.ndarray, steps: int) -> Box:
    g = (GROW * max(box[2] - box[0], box[3] - box[1]) + 1 + 0.25 * float(np.abs(speed).max())) * steps
    d = speed * steps
    return [box[0] + d[0] - g, box[1] + d[1] - g, box[2] + d[0] + g, box[3] + d[1] + g, *box[4:]]


def carry(detected: Sequence[Sequence[Box]], step: int, fields: Sequence[np.ndarray]) -> List[List[Box]]:
    """Boxes of every image from the detections of every step-th image (image 0, step, 2 step, ...).

    ``detected[i]`` is used only where i % step == 0; ``fields[i]`` is the flow from image i to i + 1.
    """
    n = len(detected)
    result = [list(detected[i]) if i % step == 0 else [] for i in range(n)]
    if step == 1:
        return result
    keys = list(range(0, n, step))
    for j, a in enumerate(keys):
        b = keys[j + 1] if j + 1 < len(keys) else n
        forward = list(detected[a])
        for i in range(a + 1, b):
            forward = [_shift(box, fields[i - 1], 1) for box in forward]
            result[i] += forward
        if j + 1 < len(keys):
            backward = list(detected[b])
            for i in range(b - 1, a, -1):
                backward = [_shift(box, fields[i], -1) for box in backward]
                result[i] += backward
            for first, second in _match(detected[a], detected[b], b - a):
                for i in range(a + 1, b):
                    t = (i - a) / (b - a)
                    result[i].append(_grown([first[k] + (second[k] - first[k]) * t for k in range(4)] + [*first[4:], *second[4:]]))
        if b - a > 1 and j > 0:
            p = keys[j - 1]
            for before, box in _match(detected[p], detected[a], a - p):
                speed = (_centre(box) - _centre(before)) / (a - p)
                result[a + 1:b] = [boxes + [_moved(box, speed, i - a)] for i, boxes in enumerate(result[a + 1:b], a + 1)]
        if b - a > 1 and j + 2 < len(keys):
            q = keys[j + 2]
            for after, box in _match(detected[q], detected[b], q - b):
                speed = (_centre(after) - _centre(box)) / (q - b)
                result[a + 1:b] = [boxes + [_moved(box, -speed, b - i)] for i, boxes in enumerate(result[a + 1:b], a + 1)]
    return result


def hold(boxes: Sequence[Sequence[Box]], reach: int) -> List[List[Box]]:
    """Every image also gets the boxes of the ``reach`` images before and after it."""
    n = len(boxes)
    return [[box for j in range(max(0, i - reach), min(n, i + reach + 1)) for box in boxes[j]] for i in range(n)]
