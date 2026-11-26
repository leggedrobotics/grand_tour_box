#!/usr/bin/env python3
"""Anonymization stage, fast: faces and plates found only on the three HDR cameras, every other camera gets the boxes
moved over from them.

HDR cameras (hdr_front, hdr_left, hdr_right):
1. The anonymizer finds faces (RetinaFace) on every FACE_EVERY-th image and plates (EgoBlur) on every PLATE_EVERY-th,
   and carries the boxes to the images between with the optical flow (--boxes-out, GPU).
2. anonymization_lidar_filter.py drops detections whose real size (lidar distance) is not a face's or a plate's, with
   every box carried from them (CPU).
3. The anonymizer follows every kept detection through up to TRACK images each way by its appearance (box_track), blurs
   all boxes, each also on HOLD images before and after (lossless JPEG blocks), and writes every image's final boxes
   with the image motion under them (--boxes-final, CPU).

The HDR stages run as two ledger stages each (--step): "detect" (step 1, GPU) needs only the camera's own bag, so it
starts as soon as the calibration has rewritten that bag; "finish" (steps 2-3, CPU) needs the lidars, poses and TF
of the mission and so waits for the lidar chain (deskewing, DLIO). Without --step one run does both, with the same
result.
Early blur: step 2 only drops boxes, and in practice almost never any (none in dubendorf_1-3). So the detect stage
also runs step 3 right away, at a lower CPU priority, on the boxes as if the lidar check kept them all, into
anonymization_boxes/.early_blur/<camera>/ under the same file names. The finish stage runs the lidar check as always and
takes those files only when the boxes it keeps are byte for byte the boxes the early blur used (and the camera bag is
unchanged); otherwise it blurs as before. Either way the outputs are those of step 3 on the kept boxes.

Other cameras (alphasense, zed2i), after the HDR stages:
1. anonymization_transfer.py moves the HDR cameras' final boxes to each image's moment and into the camera, and lists
   the images no HDR image covers (HDR recording shorter, dropouts).
2. Only those images are detected (--detect-only), lidar-filtered and joined with the moved boxes.
3. The anonymizer follows its own detections (TRACK) and blurs; moved boxes are blurred on their own image only.

Every stage first starts reading the mission data the lidar filter and the transfer need (TF, poses, lidars, camera
models, the Alphasense / ZED image stamps and turn rates; anonymization_geometry.read_ahead) in the background while
its GPU detects; stages run side by side share that work through the cache in anonymization_boxes/cache.

Faces smaller than MIN_FACE_PX (short side) and plates narrower than MIN_PLATE_PX are too far away to recognise; plate
boxes wider than MAX_PLATE_PX are not plates, nor are face boxes wider than BIG_FACE_PX below BIG_FACE_SCORE (walls,
van doors). Boxes, filter and transfer reports stay in anonymization_boxes/.

usage: anonymize_fast.py <anonymizer python> <anonymizer dir> <camera> <input bag> <output bag> [--preview-dir DIR]
                         [--mission DIR]  (lidar, poses, TF, camera models; default: the output bag's folder)
                         [--step detect|finish]  (HDR cameras only; default both)
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import threading

sys.path.insert(0, str(Path(__file__).resolve().parent))
import anonymization_geometry as geometry  # noqa: E402
import anonymization_lidar_filter as lidar_filter  # noqa: E402
import anonymization_transfer as transfer  # noqa: E402

# Chosen on the labelled Oxford images (Jesus College, recognisable faces >= 32 px on the three HDR cameras: 102 + 2209 +
# 456): RetinaFace on every 3rd image, boxes grown 10 % each side (it boxes the face only, without hair and ears),
# followed by their appearance and held 2 images, covers every one of them, the boy in a fast pan that EgoBlur never
# finds on those images included; it takes 30 instead of EgoBlur's 80 ms per HDR image.
SETTINGS = dict(model="gen1", face_model="retinaface", face_threshold=0.5, face_grow=0.1, plate_threshold=0.85, face_every=3,
                plate_every=12, track=9, hold=2, min_face_px=20, min_plate_px=30, max_plate_px=300, big_face_px=150,
                big_face_score=0.95)
HDR = ("hdr_front", "hdr_left", "hdr_right")
MOVED_TO = {  # cameras that get the HDR boxes: their image topics (the anonymizer's camera presets)
    "alphasense": [f"/gt_box/alphasense_driver_node/cam{n}/color_corrected/image/compressed" for n in range(1, 6)],
    "zed2i": ["/boxi/zed2i/left/image_raw/compressed", "/boxi/zed2i/right/image_raw/compressed"],
}
MOVED_INPUTS = {"alphasense": "*_nuc_alphasense_color.bag", "zed2i": "*_jetson_zed2i_images.bag"}  # as mission_ledger runs them


def anonymizer(python, folder, camera, source, *extra, topics=None, nice=0):
    s = SETTINGS
    command = [python, str(Path(folder) / "anonimization_standalone_chat.py"), str(source), "--camera", camera,
               *(["--topics", *topics] if topics else []), "--model", s["model"], "--models", str(Path(folder) / "models"),
               "--face-model", s["face_model"], "--face-threshold", str(s["face_threshold"]), "--face-grow", str(s["face_grow"]),
               "--plate-threshold", str(s["plate_threshold"]), *extra]
    print("+", " ".join(command), flush=True)
    subprocess.run(command, check=True, preexec_fn=(lambda: os.nice(nice)) if nice else None)


def detect_options():
    s = SETTINGS
    return ["--min-face-px", str(s["min_face_px"]), "--min-plate-px", str(s["min_plate_px"]), "--max-plate-px", str(s["max_plate_px"]),
            "--big-face-px", str(s["big_face_px"]), "--big-face-score", str(s["big_face_score"])]


def kept_text(data, topics, dropped):
    """The kept-boxes file as the blur reads it (one serialisation for the lidar check and the early blur)."""
    return json.dumps(dict(data, topics=topics, lidar_filter=dict(dropped=dropped)))


def filtered(path, out, mission, cache):
    data = json.loads(path.read_text())
    topics, report = lidar_filter.filter_boxes(data, mission, cache)
    out.write_text(kept_text(data, topics, len(report["dropped"])))
    out.with_name(out.stem + "_report.json").write_text(json.dumps(report, indent=1))
    print("Lidar filter:", report.get("why") or {topic: {k: v for k, v in t.items() if k != "camera"} for topic, t in report["topics"].items()},
          flush=True)
    return dict(data, topics=topics)


EARLY = ".early_blur"  # hidden: the stage wrapper's output listing skips it; the finish stage moves its files into place
EARLY_NICE = 10  # DLIO plays its bag in real time beside it


def early_folder(boxes_dir, camera):
    """boxes_dir/.early_blur_<camera>: one folder per camera, no shared parent left behind or raced over."""
    return Path(boxes_dir) / f"{EARLY}_{camera}"


def source_state(path):
    state = Path(path).stat()
    return dict(name=Path(path).name, bytes=state.st_size, mtime_ns=state.st_mtime_ns)


def early_blur(args, camera, detected, boxes_dir, blur_args):
    """Step 3 on every detected box (as if the lidar check dropped none), into boxes_dir/.early_blur_<camera>/ under the
    names the finish stage writes. Only a head start: a failure here leaves the finish stage to blur as usual."""
    import shutil
    folder = early_folder(boxes_dir, camera)
    shutil.rmtree(folder, ignore_errors=True)  # an earlier attempt's, never taken over
    folder.mkdir(parents=True)
    data = json.loads(detected.read_text())
    boxes_in = folder / f"{camera}_boxes_lidar.json"
    boxes_in.write_text(kept_text(data, data["topics"], 0))
    preview = ["--preview-dir", str(folder / "previews")] if args.preview_dir else []
    try:
        anonymizer(args.python, args.folder, camera, args.source, "--boxes-in", str(boxes_in), "--boxes-final",
                   str(folder / f"{camera}_final.json"), *blur_args, "--output", str(folder / args.output.name), *preview,
                   topics=args.topics, nice=EARLY_NICE)
    except Exception as problem:  # the finish stage blurs instead
        print(f"Early blur not made ({type(problem).__name__}: {problem}); the finish stage blurs", flush=True)
        shutil.rmtree(folder, ignore_errors=True)
        return
    (folder / "complete.json").write_text(json.dumps(dict(source=source_state(args.source))))
    print(f"Early blur ready in {folder} (taken by the finish stage if the lidar check keeps every box)", flush=True)


def take_early_blur(args, camera, kept, final, boxes_dir):
    """Move the early blur's files into place when it blurred exactly the kept boxes of the unchanged camera bag;
    True when taken. Otherwise it is discarded and the caller blurs."""
    import shutil
    folder = early_folder(boxes_dir, camera)
    marker = folder / "complete.json"
    if not marker.is_file():
        print("No early blur: blurring now", flush=True)
        shutil.rmtree(folder, ignore_errors=True)
        return False
    used = folder / kept.name
    review = folder / (args.output.stem + "_review.json")
    files = [used, folder / final.name, folder / args.output.name, review]
    if any(not path.is_file() for path in files):
        why = "files missing"
    elif used.read_bytes() != kept.read_bytes():
        why = "the lidar check dropped boxes"
    elif json.loads(marker.read_text()).get("source") != source_state(args.source):
        why = "the camera bag changed since"
    else:
        why = None
    if why:
        print(f"Early blur not taken ({why}): blurring now", flush=True)
        shutil.rmtree(folder, ignore_errors=True)
        return False
    previews = folder / "previews"
    if args.preview_dir and previews.is_dir():
        for path in sorted(previews.rglob("*")):
            if path.is_file():
                target = args.preview_dir / path.relative_to(previews)
                target.parent.mkdir(parents=True, exist_ok=True)
                os.replace(path, target)
    os.replace(folder / final.name, final)
    os.replace(review, args.output.with_name(review.name))
    os.replace(folder / args.output.name, args.output)  # the bag last: present only with everything else in place
    shutil.rmtree(folder, ignore_errors=True)
    print("Early blur taken: the lidar check kept every box it blurred", flush=True)
    return True


def mission_data(mission, cache):
    """(cache name, read) of everything the anonymization stages read from the mission besides the images they detect
    on and blur, once each."""
    items = geometry.mission_items(mission, cache)
    for camera, pattern in MOVED_INPUTS.items():
        bags = sorted(Path(mission).glob(pattern))
        if len(bags) == 1:
            items += transfer.read_ahead_items(mission, bags[0], MOVED_TO[camera], cache)
    names = [name for name, _ in items]
    return [item for k, item in enumerate(items) if item[0] not in names[:k]]  # the HDR front turn rate is listed twice


def read_ahead(camera, mission, cache):
    """The thread reading the mission data in the background; the three HDR stages begin at different thirds of it."""
    items = mission_data(mission, cache)
    start = HDR.index(camera) * len(items) // len(HDR) if camera in HDR else 0
    report = {}
    thread = threading.Thread(target=lambda: report.update(geometry.read_ahead(cache, items, start)), daemon=True)
    thread.report = report
    thread.start()
    return thread


def joined(own, moved):
    """Own and moved boxes of every image (same images, bag order)."""
    topics = {}
    for topic, images in moved["topics"].items():
        mine = own["topics"].get(topic) if own else None
        if mine is not None and len(mine) != len(images):
            raise ValueError(f"{topic}: {len(mine)} images detected, {len(images)} moved")
        topics[topic] = [[stamp, (mine[i][1] if mine else []) + boxes] for i, (stamp, boxes) in enumerate(images)]
    return dict(settings=dict((own or {}).get("settings", {}), moved_from=moved["settings"]["moved_from"]), topics=topics)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("python")
    parser.add_argument("folder")
    parser.add_argument("camera")
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--preview-dir", type=Path)
    parser.add_argument("--mission", type=Path, help="Folder with the lidar clouds, poses, TF and camera models (default: the output's)")
    parser.add_argument("--topics", nargs="+", help="Image topics (default: the camera's)")
    parser.add_argument("--step", choices=("detect", "finish"), help="HDR cameras: only the detection (GPU, needs only the "
                        "camera bag) or only the lidar check and blur after it (default: both)")
    args = parser.parse_args(argv)
    mission = args.mission or args.output.parent
    boxes_dir = args.output.parent / "anonymization_boxes"
    boxes_dir.mkdir(exist_ok=True)
    cache = boxes_dir / "cache"  # the mission data, read once for all anonymization stages (anonymization_geometry)
    s, c = SETTINGS, args.camera
    if args.step and c in MOVED_TO:
        parser.error(f"--step is for the HDR cameras; {c} gets the HDR boxes moved over in one stage")
    detected = boxes_dir / f"{c}_boxes.json"
    # the mission data is read in the background while the GPU detects; the detect step alone reads none of it
    reader = read_ahead(c, mission, cache) if args.step != "detect" else None
    if c not in MOVED_TO and args.step != "finish":
        partial = detected.with_name("." + detected.name + ".partial")  # complete or absent: never a half-written box file
        try:
            anonymizer(args.python, args.folder, c, args.source, "--face-every", str(s["face_every"]), "--plate-every", str(s["plate_every"]),
                       *detect_options(), "--boxes-out", str(partial), topics=args.topics)
        except BaseException:
            partial.unlink(missing_ok=True)
            raise
        os.replace(partial, detected)
        if args.step == "detect":
            early_blur(args, c, detected, boxes_dir, ["--track", str(s["track"]), "--hold", str(s["hold"])])
            return 0
    if c not in MOVED_TO and not detected.is_file():
        raise SystemExit(f"No detections of {c} ({detected.name}): its detect step has not run")
    preview = ["--preview-dir", str(args.preview_dir)] if args.preview_dir else []
    blur = ["--track", str(s["track"]), "--hold", str(s["hold"]), "--output", str(args.output), *preview]
    if c not in MOVED_TO:
        kept, final = boxes_dir / f"{c}_boxes_lidar.json", boxes_dir / f"{c}_final.json"
        filtered(detected, kept, mission, cache)
        if args.step == "finish" and take_early_blur(args, c, kept, final, boxes_dir):
            return finished(reader)
        anonymizer(args.python, args.folder, c, args.source, "--boxes-in", str(kept), "--boxes-final", str(final), *blur, topics=args.topics)
        return finished(reader)
    topics = args.topics or MOVED_TO[c]
    finals = [boxes_dir / f"{h}_final.json" for h in HDR if (boxes_dir / f"{h}_final.json").exists()]
    moved_path, detect_path = boxes_dir / f"{c}_moved.json", boxes_dir / f"{c}_detect_only.json"
    moved, detect, report = transfer.transfer(args.source, topics, finals, mission, cache)
    moved_path.write_text(json.dumps(dict(settings=dict(moved_from=[p.name for p in finals]), topics=moved)))
    moved_path.with_name(moved_path.stem + "_report.json").write_text(json.dumps(report, indent=1))
    detect_path.write_text(json.dumps(detect))
    print("Transfer:", {k: v for k, v in report.items() if k != "topics"},
          {topic: {k: v for k, v in t.items() if k != "spans_without_hdr"} for topic, t in report["topics"].items()}, flush=True)
    own = None
    if any(detect.values()):
        detected, kept = boxes_dir / f"{c}_boxes.json", boxes_dir / f"{c}_boxes_lidar.json"
        anonymizer(args.python, args.folder, c, args.source, "--detect-only", str(detect_path), *detect_options(),
                   "--boxes-out", str(detected), topics=topics)
        own = filtered(detected, kept, mission, cache)
    merged = boxes_dir / f"{c}_boxes_merged.json"
    merged.write_text(json.dumps(joined(own, json.loads(moved_path.read_text()))))
    anonymizer(args.python, args.folder, c, args.source, "--boxes-in", str(merged), *blur, topics=topics)
    return finished(reader)


def finished(reader):
    reader.join()
    print("Mission data read ahead (s, or why not):", reader.report, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
