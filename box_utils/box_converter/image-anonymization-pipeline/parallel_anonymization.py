"""Parallel, lossless anonymization of selected image topics in one ROS bag, in two passes.

Pass 1 (GPU): worker processes, each holding both detectors, find faces and plates in every selected image (fp16
autocast unless disabled). Pass 2 (CPU): images are written in bag order. An image whose own detections and those of
its previous and next image on the same topic are all empty is copied byte for byte. Otherwise the union of those
boxes is pixelated (a face the detector misses for one frame stays covered) and only the JPEG blocks under them are
replaced (image_codec.redact_jpeg_lossless); every other block keeps its original data. Each image keeps a
<topic>/n_detections count of its own detections, as before.

<output stem>_review.json lists, per topic, images blurred only through a neighbouring frame and, for the ZED, left/right
images of the same stamp where only one side had a detection; previews of those go to <preview dir>/flagged.

Faster settings (all off by default): a smaller detector input (scale), faces / plates detected only on every Nth image
of a topic with the boxes carried to the images between by the optical flow (box_carry), boxes held over more
neighbouring images (hold), faces and plates too small to recognise dropped (min_face_px, min_plate_px) and plate boxes
too wide to be a plate dropped (max_plate_px). boxes_out / boxes_in split the run so that the boxes can be filtered in
between (lidar distance and size: box_auto anonymization_lidar_filter.py).

More: faces found by RetinaFace instead of EgoBlur (face_model, retinaface.py: faster, finds blurred faces); networks run
as TensorRT engines where one is built for this GPU (retinaface.py, egoblur_tensorrt.py; tensorrt=False: PyTorch); detection
only on listed images (only); every detected box followed through up to ``track`` images each way by its appearance
(box_track, pass 1b) and boxes_final: the boxes of every image with the image motion under them, from which other
cameras get their boxes (box_auto anonymization_transfer.py). Boxes given with a score of -3 or lower (moved over from
another camera) are not held over neighbouring images: they are placed at the image's own moment already.
"""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import io
import json
import multiprocessing
import os
from pathlib import Path
import struct
import tempfile
import time

import cv2
import numpy as np
import rosbag
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Int32
import tqdm

import anonimization_standalone_chat as anon
import box_carry
import box_track
from image_codec import _compressed_codec_from_format, _encode_raw_image_msg, _reencode_compressed_image, \
    decode_image_message, redact_jpeg_lossless

MESSAGE_TYPES = {"sensor_msgs/CompressedImage": CompressedImage, "sensor_msgs/Image": Image}
PREVIEW_EVERY = 100
FLAGGED_PREVIEWS = 100
STAMP_LIST = 1000
TRACKED, MOVED = -2.0, -3.0  # scores of boxes followed by box_track / moved over from another camera
_WORKER = {}


def _message(datatype, data):
    message = MESSAGE_TYPES[datatype]()
    message.deserialize(data)
    return message


def _image_messages(path, selected, head):
    """(topic, per-topic index, datatype, serialized data, bag time) of the selected images among the first head messages."""
    counters = {}
    with rosbag.Bag(str(path), "r") as bag:
        for number, (topic, raw, stamp) in enumerate(bag.read_messages(raw=True)):
            if head is not None and number >= head:
                return
            if topic in selected:
                counters[topic] = counters.get(topic, -1) + 1
                yield topic, counters[topic], raw[0], raw[1], stamp


def _stamp(datatype, data):
    """Header stamp (ns) of a serialized image message: its header comes first (seq, secs, nsecs)."""
    _, secs, nsecs = struct.unpack_from("<III", data, 0)
    return secs * 1_000_000_000 + nsecs


def _init_detector(models, variant, face_threshold, plate_threshold, flip, fp16, scale=1.0, face_model="egoblur", face_grow=0.0,
                   tensorrt=True):
    import torch
    anon.MODELS_PATH = Path(models)
    detectors = anon.load_detectors(variant, face=face_model != "retinaface")
    if tensorrt and fp16 and variant == "gen1":  # backbones as TensorRT engines where built for this GPU (same detections)
        import egoblur_tensorrt
        detectors = detectors._replace(lp_detector=egoblur_tensorrt.load(detectors.lp_detector, models, "ego_blur_lp_gen1"))
        if detectors.face_detector is not None:
            detectors = detectors._replace(face_detector=egoblur_tensorrt.load(detectors.face_detector, models, "ego_blur_face_gen1"))
    retina = None
    if face_model == "retinaface":
        import retinaface
        retina = retinaface.Detector(models, fp16=fp16, tensorrt=tensorrt)
    _WORKER.update(torch=torch, flip=flip, fp16=fp16, scale=scale, retina=retina, face_grow=face_grow,
                   detectors=detectors._replace(face_threshold=face_threshold, lp_threshold=plate_threshold))


def _detect(item):
    """Detections of the kinds asked for (default both) in one image, in its native pixels."""
    topic, index, datatype, data, _ = item[:5]
    kinds = item[5] if len(item) > 5 else ("face", "lp")
    torch, detectors, scale = _WORKER["torch"], _WORKER["detectors"], _WORKER.get("scale", 1.0)
    message = _message(datatype, data)
    image = decode_image_message(message, datatype)[0]
    height, width = image.shape[:2]
    work = cv2.rotate(image, cv2.ROTATE_180) if _WORKER["flip"] else image
    if scale != 1.0:  # smaller detector input: faster, misses only small (far) faces and plates
        work = cv2.resize(work, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    detections = []
    retina = _WORKER.get("retina")
    if retina is not None and "face" in kinds:  # its boxes hold the face only: grown by face_grow of their size each side
        g = _WORKER.get("face_grow", 0.0)
        detections = [anon.Detection(kind="face", box=(x0 - g * (x1 - x0), y0 - g * (y1 - y0), x1 + g * (x1 - x0), y1 + g * (y1 - y0)),
                                     score=score, threshold=detectors.face_threshold)
                      for x0, y0, x1, y1, score in retina.detect(work, detectors.face_threshold)]
        kinds = tuple(kind for kind in kinds if kind != "face")
    if kinds:
        tensor, shape = anon._prepare_inference_input(work, detectors)
        models = {"face": (detectors.face_detector, detectors.face_threshold), "lp": (detectors.lp_detector, detectors.lp_threshold)}
        with torch.autocast("cuda", dtype=torch.float16, enabled=_WORKER["fp16"]):
            detections += [detection for kind in kinds
                           for detection in anon.get_detections(models[kind][0], kind, tensor, shape, models[kind][1],
                                                                detectors.model_variant, nms_iou_threshold=anon.NMS_IOU_THRESHOLD)]
    if scale != 1.0:
        detections = [d._replace(box=tuple(v / scale for v in d.box)) for d in detections]
    if _WORKER["flip"]:  # boxes found upright, back to the native (rotated) pixels
        detections = [d._replace(box=(width - d.box[2], height - d.box[3], width - d.box[0], height - d.box[1])) for d in detections]
    return (topic, index), message.header.stamp.to_nsec(), detections


def _init_writer(preview_dir):
    _WORKER["preview"] = anon.VisualizationState(anon.VisualizationMode.SAVE, Path(preview_dir)) if preview_dir else None


def _redact(item):
    (topic, index, datatype, data, _), boxes, own, preview = item
    if not boxes:
        return (topic, index), data, "copied"
    message = _message(datatype, data)
    image, grayscale, compressed = decode_image_message(message, datatype)
    height, width = image.shape[:2]  # boxes carried along with the motion can reach past the image edge
    boxes = [d._replace(box=(max(0.0, d.box[0]), max(0.0, d.box[1]), min(float(width), d.box[2]), min(float(height), d.box[3])))
             for d in boxes if min(float(width), d.box[2]) > max(0.0, d.box[0]) and min(float(height), d.box[3]) > max(0.0, d.box[1])]
    if not boxes:
        return (topic, index), data, "copied"
    redacted, annotated = anon.blur_and_annotated_image_given_detections(image, boxes, return_annotated=bool(preview))
    if compressed and _compressed_codec_from_format(message.format) == "jpeg":
        pixels, _ = redact_jpeg_lossless(bytes(message.data), redacted, [d.box for d in boxes], grayscale)
        updated, mode = CompressedImage(header=message.header, format=message.format, data=pixels), "jpeg_blocks"
    elif compressed:  # PNG is lossless
        updated = CompressedImage(header=message.header, format=message.format,
                                  data=_reencode_compressed_image(redacted, grayscale, message.format, original_msg=message))
        mode = "png"
    else:
        updated, mode = _encode_raw_image_msg(redacted, message), "raw"
    if preview and _WORKER.get("preview"):
        state = _WORKER["preview"]
        if preview != "regular":
            state = state._replace(output_dir=state.output_dir / "flagged" / preview)
            state.output_dir.mkdir(parents=True, exist_ok=True)
        anon.visualize_before_after(before_bgr=image, after_bgr=redacted, annotated_bgr=annotated, topic=topic,
                                    timestamp=message.header.stamp.to_nsec(), detections_count=own, frame_index=index,
                                    state=state)
    buffer = io.BytesIO()
    updated.serialize(buffer)
    return (topic, index), buffer.getvalue(), mode


def zed_mismatches(stamps, counts):
    """Stamps where the ZED left and right images disagree: one side has detections, the other none."""
    sides = {}
    for (topic, index), stamp in stamps.items():
        if topic.startswith("/boxi/zed2i/") and ("/left/" in topic or "/right/" in topic):
            sides.setdefault(stamp, {})["left" if "/left/" in topic else "right"] = (topic, index)
    return {stamp: pair for stamp, pair in sorted(sides.items())
            if len(pair) == 2 and (counts[pair["left"]] > 0) != (counts[pair["right"]] > 0)}


def _kept(detection, min_face_px, min_plate_px, max_plate_px, big_face=None):
    """Faces and plates too small to recognise (far away) and plate boxes too wide to be a plate are dropped; so is a
    face box wider than big_face[0] px scoring below big_face[1] (RetinaFace sees large faces in walls and van doors at
    0.5-0.9; real faces of 100-150 px score >= 0.97)."""
    width, height = detection.box[2] - detection.box[0], detection.box[3] - detection.box[1]
    if detection.kind == "face":
        if big_face is not None and width > big_face[0] and detection.score < big_face[1]:
            return False
        return min(width, height) >= min_face_px
    return width >= min_plate_px and (max_plate_px is None or width <= max_plate_px)


def detect_boxes(input_path, selected, *, models, variant, face_threshold, plate_threshold, flip, gpu_workers, fp16, head,
                 total=None, scale=1.0, face_every=1, plate_every=1, min_face_px=0, min_plate_px=0, max_plate_px=None,
                 face_model="egoblur", only=None, big_face=None, face_grow=0.0, tensorrt=True):
    """Pass 1: {topic: [(stamp, [(Detection, origins)])] per image} and the seconds spent. Faces are detected on every
    face_every-th image of a topic and plates on every plate_every-th; the images between get the detected boxes carried
    along (box_carry) by the optical flow, which the main process computes while the GPU workers detect. origins: the ids
    ("<kind><image>.<k>") of the detections a box comes from; a detected box has its own id and its score, a carried
    one the score -1. only ({topic: image indices}): detect both kinds on exactly these images, nothing carried."""
    every = {"face": face_every, "lp": plate_every}
    carrying = max(every.values()) > 1 and only is None
    flows = {topic: box_carry.Flow() for topic in selected}
    stamps, found = {topic: [] for topic in selected}, {}

    def items():
        for item in _image_messages(input_path, selected, head):
            topic, index, datatype, data = item[:4]
            if carrying:
                message = _message(datatype, data)
                stamps[topic].append(message.header.stamp.to_nsec())
                if datatype == "sensor_msgs/CompressedImage":
                    flows[topic].add(bytes(message.data))
                else:
                    flows[topic].add_image(decode_image_message(message, datatype)[0])
            else:
                stamps[topic].append(_stamp(datatype, data))
            if only is not None:
                kinds = ("face", "lp") if index in only.get(topic, ()) else ()
            else:
                kinds = tuple(kind for kind in ("face", "lp") if index % every[kind] == 0)
            if kinds:
                yield (*item, kinds)

    started = time.monotonic()
    gpu = multiprocessing.get_context("spawn")
    with gpu.Pool(gpu_workers, _init_detector, (str(models), variant, face_threshold, plate_threshold, flip, fp16, scale,
                                                face_model, face_grow, tensorrt)) as pool:
        for key, stamp, detections in tqdm.tqdm(pool.imap(_detect, items(), chunksize=2), total=total,
                                                desc=f"detect {Path(input_path).name} ({gpu_workers} GPU workers)"):
            found[key] = [d for d in detections if _kept(d, min_face_px, min_plate_px, max_plate_px, big_face)]
            stamps[key[0]][key[1]] = stamp
    result = {}
    for topic in selected:
        n = len(stamps[topic])
        boxes = [[] for _ in range(n)]
        for kind in ("face", "lp"):
            own = [[d for d in found.get((topic, i), []) if d.kind == kind] for i in range(n)]
            scores = {f"{kind}{i}.{k}": d.score for i in range(n) for k, d in enumerate(own[i])}
            detected = [[[*d.box, f"{kind}{i}.{k}"] for k, d in enumerate(own[i])] for i in range(n)]
            threshold = face_threshold if kind == "face" else plate_threshold
            step = every[kind] if carrying else 1
            for i, carried in enumerate(box_carry.carry(detected, step, flows[topic].fields)):
                for box in carried:
                    origins = list(box[4:])
                    score = scores[origins[0]] if origins == [f"{kind}{i}.{origins[0].split('.')[-1]}"] else -1.0
                    boxes[i].append((anon.Detection(kind=kind, box=tuple(box[:4]), score=score, threshold=threshold), origins))
        result[topic] = list(zip(stamps[topic], boxes))
    return result, round(time.monotonic() - started, 1)


def _gray(item):
    """(topic, index, the image as 8-bit gray) of an image message, for the tracker."""
    topic, index, datatype, data = item
    message = _message(datatype, data)
    if datatype == "sensor_msgs/CompressedImage":
        gray = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_GRAYSCALE)
    else:
        gray = cv2.cvtColor(decode_image_message(message, datatype)[0], cv2.COLOR_BGR2GRAY)
    if gray.dtype != np.uint8:
        gray = cv2.convertScaleAbs(gray, alpha=255.0 / max(1.0, float(gray.max())))
    return topic, index, gray


def track_boxes(input_path, selected, boxes, reach, head=None, threads=4, motion=True):
    """Pass 1b (CPU): every detected box (score >= 0) followed through up to reach images each way by its appearance
    (box_track); the followed boxes join their images with the score TRACKED and the detection's id. Only images near
    a box are decoded (with motion, also every image with a box and its neighbours). Returns the image motion of every
    box of every image (motion=True; else only of those near a detection) ({(topic, index): [[dx from the image
    before, dy, dx to the image after, dy] per box]}: from its own track, i.e. the box of the same detection on the
    neighbouring image, else the optical flow under it) and the seconds spent."""
    started = time.monotonic()
    trackers = {}
    for topic in selected:
        seeds = {}
        for i, (_, found) in enumerate(boxes[topic]):
            own = [[*d.box, d.kind, origins[0] if origins else f"{d.kind}{i}"] for d, origins in found if d.score >= 0]
            if own:
                seeds[i] = own
        also = [i for i, (_, f) in enumerate(boxes[topic]) if f] if motion else []  # flow under every box only for boxes_final
        trackers[topic] = box_track.Tracker(seeds, len(boxes[topic]), reach, also=also)
    motions = {}

    def take(topic, finished):
        for index, followed, before, after in finished:
            found = boxes[topic][index][1]
            for box in followed:
                found.append((anon.Detection(kind=box[4], box=tuple(box[:4]), score=TRACKED,
                                             threshold=found[0][0].threshold if found else 0.0), [box[5]]))
            if found:
                motions[(topic, index)] = [box_track.motion(d.box, before) + box_track.motion(d.box, after) for d, _ in found]

    def wanted():
        for topic, index, datatype, data, _ in _image_messages(input_path, selected, head):
            if trackers[topic].needed(index):
                yield topic, index, datatype, data

    with ThreadPoolExecutor(threads) as pool:
        pending = deque()

        def ready():
            topic, index, gray = pending.popleft().result()
            take(topic, trackers[topic].add(index, gray))

        for item in wanted():
            pending.append(pool.submit(_gray, item))
            if len(pending) >= 2 * threads:
                ready()
        while pending:
            ready()
    for topic, tracker in trackers.items():
        take(topic, tracker.finish())
    for topic in selected:  # a box's own track beats the flow under it (a face crossing a still background)
        images = boxes[topic]
        for index in range(len(images)):
            if (topic, index) not in motions:
                continue
            for k, (d, origins) in enumerate(images[index][1]):
                for side, other in ((0, index - 1), (2, index + 1)):
                    same = [e.box for e, o in images[other][1] if e.kind == d.kind and o == origins] if 0 <= other < len(images) else []
                    if same:
                        here = np.array([(d.box[0] + d.box[2]) / 2, (d.box[1] + d.box[3]) / 2])
                        there = min((np.array([(b[0] + b[2]) / 2, (b[1] + b[3]) / 2]) for b in same), key=lambda c: np.abs(c - here).sum())
                        motions[(topic, index)][k][side:side + 2] = [float(v) for v in (here - there if side == 0 else there - here)]
    return motions, round(time.monotonic() - started, 1)


def write_boxes(path, boxes, settings, motions=None):
    """The boxes of every image ({topic: [(stamp, [(Detection, origins)])]}) as JSON, e.g. for the lidar filter:
    {settings, topics: {topic: [[stamp, [[kind, x0, y0, x1, y1, score, [origin ids]], ...]], ...]}}; with motions
    ({(topic, index): [[dx, dy, dx, dy] per box]}) each box also gets the image motion under it from the image before
    and to the image after (boxes_final)."""
    def row(topic, index, k, d, origins):
        extra = [[round(v, 1) for v in motions[(topic, index)][k]]] if motions is not None and (topic, index) in motions else []
        return [d.kind, *[round(float(v), 1) for v in d.box], round(float(d.score), 4), list(origins), *extra]
    data = dict(settings=settings, topics={topic: [[stamp, [row(topic, index, k, d, origins) for k, (d, origins) in enumerate(found)]]
                                                   for index, (stamp, found) in enumerate(images)]
                                           for topic, images in boxes.items()})
    Path(path).write_text(json.dumps(data))


def read_boxes(path, face_threshold, plate_threshold):
    data = json.loads(Path(path).read_text())
    return {topic: [(stamp, [(anon.Detection(kind=b[0], box=tuple(b[1:5]), score=b[5],
                                             threshold=face_threshold if b[0] == "face" else plate_threshold), b[6] if len(b) > 6 else [])
                             for b in found]) for stamp, found in images] for topic, images in data["topics"].items()}


def anonymize_bag(input_path, output_path, *, image_topics, models, variant, face_threshold, plate_threshold, flip,
                  gpu_workers, cpu_workers, fp16=True, preview_dir=None, head=None, scale=1.0, face_every=1, plate_every=1,
                  hold=1, min_face_px=0, min_plate_px=0, max_plate_px=None, boxes_out=None, boxes_in=None,
                  face_model="egoblur", only=None, track=0, boxes_final=None, big_face=None, face_grow=0.0, tensorrt=True):
    """Defaults reproduce the original pass 1: both detectors on every image at full size, one image of fill.
    boxes_out: stop after pass 1 and write the boxes (no bag); boxes_in: skip pass 1 and blur these boxes.
    track: follow every detected box through this many images each way (pass 1b); boxes_final: write the boxes of every
    image with the image motion under them (before the hold)."""
    input_path, output_path = Path(input_path), Path(output_path)
    selected = set(image_topics)
    if boxes_out is None and os.path.lexists(output_path):
        raise FileExistsError(f"Output bag already exists: {output_path}")
    with rosbag.Bag(str(input_path), "r") as source:
        topics = source.get_type_and_topic_info().topics
    missing = selected - set(topics)
    if not selected or missing:
        raise ValueError(f"Selected image topics are missing: {sorted(missing)}")
    invalid = {topic: topics[topic].msg_type for topic in selected if topics[topic].msg_type not in MESSAGE_TYPES}
    if invalid:
        raise ValueError(f"Selected topics are not image messages: {invalid}")
    detected_images = None if head else sum(len(only.get(topic, ())) for topic in selected) if only is not None else sum(
        sum(1 for i in range(topics[topic].message_count) if i % face_every == 0 or i % plate_every == 0) for topic in selected)
    timing = {}

    settings = dict(model=variant, face_model=face_model, fp16=fp16, scale=scale, face_every=face_every, plate_every=plate_every,
                    thresholds=dict(face=face_threshold, plate=plate_threshold), min_face_px=min_face_px,
                    min_plate_px=min_plate_px, max_plate_px=max_plate_px, big_face=big_face, face_grow=face_grow, tensorrt=tensorrt,
                    **({"detected_only": {t: len(v) for t, v in only.items()}} if only is not None else {}))
    if boxes_in is not None:
        boxes_by_topic = read_boxes(boxes_in, face_threshold, plate_threshold)
        settings = dict(json.loads(Path(boxes_in).read_text()).get("settings", {}), boxes_in=Path(boxes_in).name)
        if set(boxes_by_topic) != selected:
            raise ValueError(f"{boxes_in} holds the boxes of {sorted(boxes_by_topic)}, not of {sorted(selected)}")
    else:
        boxes_by_topic, timing["detect_s"] = detect_boxes(
            input_path, selected, models=models, variant=variant, face_threshold=face_threshold,
            plate_threshold=plate_threshold, flip=flip, gpu_workers=gpu_workers, fp16=fp16, head=head,
            total=detected_images, scale=scale,
            face_every=face_every, plate_every=plate_every, min_face_px=min_face_px, min_plate_px=min_plate_px,
            max_plate_px=max_plate_px, face_model=face_model, only=only, big_face=big_face, face_grow=face_grow, tensorrt=tensorrt)
    if boxes_out is not None:
        write_boxes(boxes_out, boxes_by_topic, settings)
        return dict(boxes=str(boxes_out), seconds=timing, settings=settings,
                    images={topic: len(images) for topic, images in boxes_by_topic.items()})
    motions = None
    if track or boxes_final is not None:
        motions, timing["track_s"] = track_boxes(input_path, selected, boxes_by_topic, track, head, motion=boxes_final is not None)
        settings = dict(settings, track=track)
    if boxes_final is not None:
        write_boxes(boxes_final, boxes_by_topic, settings, motions)

    detections = {(topic, index): [d for d, *_ in found] for topic, images in boxes_by_topic.items()
                  for index, (_, found) in enumerate(images)}
    stamps = {(topic, index): stamp for topic, images in boxes_by_topic.items() for index, (stamp, _) in enumerate(images)}
    counts = {key: anon.count_number_of_detections(found) for key, found in detections.items()}
    union = {(topic, index): [box for other in range(index - hold, index + hold + 1)
                              for box in detections.get((topic, other), []) if other == index or box.score > MOVED]
             for (topic, index) in detections}
    gaps = {key for key, boxes in union.items() if boxes and not detections[key]}
    mismatched = zed_mismatches(stamps, counts)
    flagged = {}
    for key in sorted(gaps)[:FLAGGED_PREVIEWS]:
        flagged[key] = "neighbour_only"
    for pair in list(mismatched.values())[:FLAGGED_PREVIEWS // 2]:
        flagged.update({pair["left"]: "zed_left_right", pair["right"]: "zed_left_right"})

    def tasks():
        for item in _image_messages(input_path, selected, head):
            key = item[:2]
            preview = flagged.get(key) or ("regular" if preview_dir and key[1] % PREVIEW_EVERY == 0 else None)
            yield item, union[key], counts[key], preview

    started = time.monotonic()
    written = {}
    processed = {topic: 0 for topic in selected}
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".anonymizing-", dir=output_path.parent) as temporary:
        staged = Path(temporary) / "output.bag"
        cpu = multiprocessing.get_context("fork")
        with cpu.Pool(cpu_workers, _init_writer, (str(preview_dir) if preview_dir else None,)) as pool, \
                rosbag.Bag(str(input_path), "r") as source, rosbag.Bag(str(staged), "w", compression="lz4") as destination:
            results, ready, counters = pool.imap(_redact, tasks(), chunksize=4), {}, {}
            for number, (topic, raw, stamp) in enumerate(tqdm.tqdm(source.read_messages(raw=True), total=source.get_message_count(),
                                                                   desc=f"write {output_path.name} ({cpu_workers} CPU workers)")):
                if head is not None and number >= head:
                    break
                if topic not in selected:
                    destination.write(topic, raw, stamp, raw=True)
                    continue
                counters[topic] = counters.get(topic, -1) + 1
                key = (topic, counters[topic])
                while key not in ready:
                    done, data, mode = next(results)
                    ready[done] = (data, mode)
                data, mode = ready.pop(key)
                destination.write(topic, (raw[0], data, raw[2], None, raw[4]), stamp, raw=True)
                destination.write(f"{topic}/n_detections", Int32(data=int(counts[key])), stamp)
                written[mode] = written.get(mode, 0) + 1
                processed[topic] += 1
        if not sum(processed.values()) or any(count == 0 for count in processed.values()):
            raise ValueError("Not every selected topic had a processed image; output was not published")
        if head is None and any(processed[topic] != topics[topic].message_count for topic in selected):
            raise ValueError("Processed image counts differ from the source; output was not published")
        os.link(staged, output_path)
    timing["write_s"] = round(time.monotonic() - started, 1)

    per_topic = lambda keys: {topic: sum(1 for key in keys if key[0] == topic) for topic in sorted(selected)}
    review = dict(
        input=input_path.name, output=output_path.name, fp16=fp16, gpu_workers=gpu_workers, cpu_workers=cpu_workers,
        thresholds=dict(face=face_threshold, plate=plate_threshold), settings=dict(settings, hold=hold), seconds=timing,
        images=per_topic(detections), with_detections=per_topic([k for k, c in counts.items() if c]),
        blurred_from_neighbour_only=per_topic(gaps), written=written,
        neighbour_only_stamps={topic: [stamps[k] for k in sorted(gaps) if k[0] == topic][:STAMP_LIST] for topic in sorted(selected)},
        zed_left_right_mismatch=dict(count=len(mismatched), stamps=list(mismatched)[:STAMP_LIST]),
    )
    output_path.with_name(output_path.stem + "_review.json").write_text(json.dumps(review, indent=1) + "\n")
    return review
