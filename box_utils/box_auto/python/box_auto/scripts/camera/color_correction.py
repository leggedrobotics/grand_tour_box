"""Alphasense colour processing: <prefix>_nuc_alphasense.bag -> <prefix>_nuc_alphasense_color.bag.

The colour cameras (cam1 front centre, cam4 left, cam5 right) are white-balanced from the HDR cameras that look the same
way (--white-balance hdr, the default; box_auto.utils.hdr_white_balance): the processed HDR bags
(*_jetson_hdr_<camera>_encoding.bag, made by the HDR processing stage, which therefore runs first) and the recorded
TF give per-camera R/B gains, smoothed over 30 s, applied to every frame. --white-balance ccc is the 2024 method
(raw_image_pipeline: learned colour constancy, saturation x1.5). The mono cameras (cam2, cam3) keep their recorded JPEG
bytes. Besides the bag: <bag>_random_collage.png, <bag>_white_balance.json (gains, their source and the colour distance
to the HDR before/after) and <bag>_white_balance.png (gains over time, raw / corrected / HDR at mid-mission).
"""
import argparse
import json
import os
import yaml
import cv2
import numpy as np
import rosbag
import rospy

from pathlib import Path
from tqdm import tqdm
from typing import Optional
from concurrent.futures import ProcessPoolExecutor, as_completed
from sensor_msgs.msg import CompressedImage

from box_auto.utils import get_bag, upload_bag, WS
from box_auto.utils import hdr_white_balance as wb

# Library versions: Python 3.8.10, cv2 4.13.0, numpy 1.24.4
# IT MIGHT THROW A GRAY IMAGE IF THE VERSIONING IS NOT PERFECT.

ENABLE_LIVE_VIZ = False

PIPELINES = None


def dumpCameraInfo(camera_info_msg, filename: str):
    camera_info = {
        "image_width": camera_info_msg.width,
        "image_height": camera_info_msg.height,
        "camera_name": "alphasense_cam1",
        "camera_matrix": {"rows": 3, "cols": 3, "data": camera_info_msg.K},
        "distortion_model": camera_info_msg.distortion_model,
        "distortion_coefficients": {"rows": 1, "cols": len(camera_info_msg.D), "data": camera_info_msg.D},
        "rectification_matrix": {"rows": 3, "cols": 3, "data": camera_info_msg.R},
        "projection_matrix": {"rows": 3, "cols": 4, "data": camera_info_msg.P},
    }
    with open(filename, "w") as file:
        yaml.dump(camera_info, file, default_flow_style=False)


def canShowWindows() -> bool:
    if not os.environ.get("DISPLAY") and os.name != "nt":
        return False
    try:
        bi = cv2.getBuildInformation()
        return any(k in bi for k in ("GTK", "Qt", "COCOA", "Win32 UI", "WIN32UI"))
    except Exception:
        return False


def maybeShowImage(win_name: str, img) -> bool:
    if not ENABLE_LIVE_VIZ:
        return False
    if not canShowWindows():
        return False
    try:
        cv2.imshow(win_name, img)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            return True
    except cv2.error:
        return False
    return False


def timeFromHeader(msg):
    header = getattr(msg, "header", None)
    if header is None:
        raise RuntimeError("Message has no header")

    stamp = getattr(header, "stamp", None)
    if stamp is None:
        raise RuntimeError("Message header has no stamp")

    secs = getattr(stamp, "secs", None)
    nsecs = getattr(stamp, "nsecs", None)
    if secs is None or nsecs is None:
        raise RuntimeError("Message header stamp has no secs/nsecs")

    if secs == 0 and nsecs == 0:
        raise RuntimeError("Message header stamp is zero")

    return stamp


def initWorker(config_file: str, calib_by_caminfo_topic: dict, use_gpu: bool):
    try:
        cv2.setNumThreads(1)
    except Exception:
        pass

    from py_raw_image_pipeline import RawImagePipeline  # only the 2024 (ccc) method needs it

    global PIPELINES
    PIPELINES = {
        caminfo_topic: RawImagePipeline(use_gpu, config_file, calib_file)
        for caminfo_topic, calib_file in calib_by_caminfo_topic.items()
    }


def processOneCompressed(caminfo_topic: str, jpeg_bytes: bytes, pipeline_encoding: str, jpeg_quality: int) -> bytes:
    global PIPELINES
    if PIPELINES is None:
        raise RuntimeError("Worker pipelines not initialized")

    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError("cv2.imdecode failed")

    out = PIPELINES[caminfo_topic].process(img, pipeline_encoding)

    ok, enc = cv2.imencode(".jpg", out, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
    if not ok:
        raise RuntimeError("cv2.imencode failed")

    return enc.tobytes()


def balanceOneCompressed(jpeg_bytes: bytes, gains, jpeg_quality: int) -> bytes:
    img = cv2.imdecode(np.frombuffer(jpeg_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError("cv2.imdecode failed")
    ok, enc = cv2.imencode(".jpg", wb.apply(img, gains), [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
    if not ok:
        raise RuntimeError("cv2.imencode failed")
    return enc.tobytes()


def processRosbagParallel(
    input_bag: str,
    output_bag_path: str,
    image_topics: list,
    camera_info_topics: list,
    config_file: str,
    use_gpu: bool = False,
    jpeg_quality: int = 90,
    max_workers: Optional[int] = None,
    max_inflight: Optional[int] = None,
    gains: Optional[dict] = None,
):
    """gains: {camera_info topic: hdr_white_balance gain track} selects the HDR-anchored white balance; None the
    raw_image_pipeline (2024) method configured by config_file."""
    cv2.setNumThreads(1)

    img_to_caminfo = dict(zip(image_topics, camera_info_topics))
    topics_to_read = list(set(image_topics) | set(camera_info_topics))

    bag = rosbag.Bag(input_bag, "r")

    calib_dir = Path(output_bag_path).parent / "calib_tmp"
    calib_dir.mkdir(parents=True, exist_ok=True)

    calib_by_caminfo_topic = {}
    first_caminfo_msgs = {}
    remaining = set(camera_info_topics)

    for topic, msg, _ in bag.read_messages(topics=camera_info_topics):
        if topic in remaining:
            first_caminfo_msgs[topic] = msg
            remaining.remove(topic)
            if len(remaining) == 0:
                break

    if len(remaining) != 0:
        missing = sorted(list(remaining))
        bag.close()
        raise RuntimeError("Missing camera_info topics in bag: {}".format(missing))

    for caminfo_topic, msg in first_caminfo_msgs.items():
        calib_file = calib_dir / (caminfo_topic.replace("/", "_") + ".yaml")
        dumpCameraInfo(msg, str(calib_file))
        calib_by_caminfo_topic[caminfo_topic] = str(calib_file)

    total_messages = bag.get_message_count(topic_filters=topics_to_read)

    out_bag = rosbag.Bag(output_bag_path, "w", compression="lz4")

    if max_workers is None:
        cpu = os.cpu_count()
        if cpu is None:
            cpu = 1
        max_workers = max(1, cpu - 1)

    if max_inflight is None:
        max_inflight = max_workers * 4

    futures = {}

    if ENABLE_LIVE_VIZ:
        initWorker(config_file, calib_by_caminfo_topic, use_gpu)
        for topic, msg, _ in bag.read_messages(topics=image_topics):
            caminfo_topic = img_to_caminfo[topic]
            out_topic = topic.replace("color", "color_corrected")
            raw_bytes = bytes(msg.data)

            raw_arr = np.frombuffer(raw_bytes, dtype=np.uint8)
            raw_img = cv2.imdecode(raw_arr, cv2.IMREAD_COLOR)

            proc_bytes = processOneCompressed(caminfo_topic, raw_bytes, "bgr8", int(jpeg_quality))
            proc_arr = np.frombuffer(proc_bytes, dtype=np.uint8)
            proc_img = cv2.imdecode(proc_arr, cv2.IMREAD_COLOR)

            side_by_side = np.concatenate([raw_img, proc_img], axis=1)
            cv2.imshow(out_topic, side_by_side)
            cv2.waitKey(0)

            h, w = raw_img.shape[:2]
            n_ch = raw_img.shape[2] if raw_img.ndim == 3 else 1
            print("[{}]  shape={}  size={}x{}  channels={}  dtype={}".format(
                topic, raw_img.shape, w, h, n_ch, raw_img.dtype))
            return

    try:
        with ProcessPoolExecutor(
            max_workers=max_workers,
            initializer=initWorker if gains is None else None,
            initargs=(config_file, calib_by_caminfo_topic, use_gpu) if gains is None else (),
        ) as ex:
            for topic, msg, _ in tqdm(
                bag.read_messages(topics=topics_to_read),
                total=total_messages,
                desc="Processing Messages",
            ):
                if topic in camera_info_topics:
                    write_t = timeFromHeader(msg)
                    out_bag.write(topic, msg, write_t)
                    continue

                if topic in image_topics:
                    msg_type_str = getattr(type(msg), "_type", "")
                    if msg_type_str.find("CompressedImage") == -1:
                        raise RuntimeError("Expected CompressedImage on {}, got {}".format(topic, msg_type_str))

                    write_t = timeFromHeader(msg)

                    caminfo_topic = img_to_caminfo[topic]
                    out_topic = topic.replace("color", "color_corrected")

                    if msg.format.startswith("mono"):
                        # Mono sensors (front left/right): white balance and saturation would only invent a colour
                        # cast. Keep the recorded JPEG bytes and format unchanged.
                        out_bag.write(out_topic, msg, write_t)
                        continue

                    if len(futures) >= max_inflight:
                        done = next(as_completed(futures))
                        out_bytes = done.result()
                        out_topic_d, header_d, stamp_d = futures.pop(done)

                        out_msg = CompressedImage()
                        out_msg.header = header_d
                        out_msg.format = "jpeg"
                        out_msg.data = out_bytes
                        out_bag.write(out_topic_d, out_msg, stamp_d)

                    if gains is not None:
                        fut = ex.submit(balanceOneCompressed, bytes(msg.data),
                                        wb.gains_at(gains[caminfo_topic], write_t.to_sec()), int(jpeg_quality))
                    else:
                        fut = ex.submit(
                            processOneCompressed,
                            caminfo_topic,
                            bytes(msg.data),
                            "bgr8",
                            int(jpeg_quality),
                        )
                    futures[fut] = (out_topic, msg.header, write_t)
                    continue

            for done in as_completed(list(futures.keys())):
                out_bytes = done.result()
                out_topic_d, header_d, stamp_d = futures.pop(done)

                out_msg = CompressedImage()
                out_msg.header = header_d
                out_msg.format = "jpeg"
                out_msg.data = out_bytes
                out_bag.write(out_topic_d, out_msg, stamp_d)

    finally:
        bag.close()
        out_bag.close()
        if ENABLE_LIVE_VIZ:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass

        import shutil
        shutil.rmtree(calib_dir, ignore_errors=True)

def createRandomCollageFromBag(output_bag_path: str, image_topics: list, output_png_path: str, dpi: int = 800):
    import random

    corrected_topics = [t.replace("color", "color_corrected") for t in image_topics]
    n_cams = len(corrected_topics)
    if n_cams != 5:
        raise RuntimeError("Expected 5 camera topics, got {}".format(n_cams))

    def camIdFromTopic(t: str) -> int:
        try:
            after = t.split("/cam", 1)[1]
            num = after.split("/", 1)[0]
            return int(num)
        except Exception:
            raise RuntimeError("Could not parse cam id from topic {}".format(t))

    cam_pose = {
        1: "front_center",
        2: "front_right",
        3: "front_left",
        4: "left",
        5: "right",
    }

    cam_topic_by_id = {camIdFromTopic(t): t for t in corrected_topics}
    desired_ids = [3, 1, 2, 4, 5]
    desired_topics = [cam_topic_by_id[i] for i in desired_ids]

    def overlayLabel(img, text: str):
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = max(0.6, min(img.shape[0], img.shape[1]) / 800.0)
        thickness = max(1, int(round(scale * 2)))
        pad = max(4, int(round(scale * 8)))
        (tw, th), baseline = cv2.getTextSize(text, font, scale, thickness)
        x, y = pad, pad + th
        cv2.rectangle(img, (0, 0), (tw + 2 * pad, th + 2 * pad), (0, 0, 0), -1)
        cv2.putText(img, text, (x, y), font, scale, (255, 255, 255), thickness, cv2.LINE_AA)

    bag = rosbag.Bag(output_bag_path, "r")

    buffer = {}
    selected = None
    num_candidates = 0

    try:
        for topic, msg, _ in bag.read_messages(topics=corrected_topics):
            msg_type_str = getattr(type(msg), "_type", "")
            if msg_type_str.find("CompressedImage") == -1:
                raise RuntimeError("Expected CompressedImage on {}, got {}".format(topic, msg_type_str))

            stamp = timeFromHeader(msg)
            key = (int(stamp.secs), int(stamp.nsecs))

            d = buffer.get(key)
            if d is None:
                d = {}
                buffer[key] = d

            d[topic] = bytes(msg.data)

            if len(d) == n_cams:
                num_candidates += 1
                if random.randint(1, num_candidates) == 1:
                    selected = d.copy()
                buffer.pop(key, None)

    finally:
        bag.close()

    if selected is None:
        raise RuntimeError("No timestamp found with all 5 camera images present")

    imgs_by_topic = {}
    for t in corrected_topics:
        jpeg_bytes = selected.get(t, None)
        if jpeg_bytes is None:
            raise RuntimeError("Missing image for topic {}".format(t))
        arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)  # as written: the mono cameras show grey, a colour cast would show
        if img is None:
            raise RuntimeError("cv2.imdecode failed for topic {}".format(t))

        imgs_by_topic[t] = img

    imgs_for_size = [imgs_by_topic[t] for t in desired_topics]
    hs = [im.shape[0] for im in imgs_for_size]
    ws = [im.shape[1] for im in imgs_for_size]
    H = int(min(hs))
    W = int(min(ws))
    if H <= 0 or W <= 0:
        raise RuntimeError("Invalid image sizes for collage")

    resized_by_topic = {}
    for t, im in imgs_by_topic.items():
        if im.shape[0] != H or im.shape[1] != W:
            rim = cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA)
        else:
            rim = im
        cam_id = camIdFromTopic(t)
        label = "cam{}: {}".format(cam_id, cam_pose.get(cam_id, "unknown"))
        overlayLabel(rim, label)
        resized_by_topic[t] = rim

    collage = np.zeros((2 * H, 3 * W, 3), dtype=np.uint8)

    # Layout (mount orientation):
    # top row: front_left (cam3) | front_center (cam1) | front_right (cam2)
    # bottom row: left (cam4) | (empty) | right (cam5)
    collage[0:H, 0:W] = resized_by_topic[cam_topic_by_id[3]]
    collage[0:H, W : 2 * W] = resized_by_topic[cam_topic_by_id[1]]
    collage[0:H, 2 * W : 3 * W] = resized_by_topic[cam_topic_by_id[2]]
    collage[H : 2 * H, 0:W] = resized_by_topic[cam_topic_by_id[4]]
    collage[H : 2 * H, 2 * W : 3 * W] = resized_by_topic[cam_topic_by_id[5]]

    try:
        from PIL import Image
    except Exception as e:
        raise RuntimeError("PIL is required to save PNG with DPI metadata: {}".format(e))

    rgb = cv2.cvtColor(collage, cv2.COLOR_BGR2RGB)
    im = Image.fromarray(rgb)
    im.save(output_png_path, format="PNG", dpi=(int(dpi), int(dpi)))


def hdrWhiteBalance(input_bag: str, mission: Path):
    """The gain tracks (by camera_info topic) and the report of the HDR-anchored white balance for this recording."""
    def one(pattern):
        found = sorted(mission.glob(pattern))
        return found[0] if len(found) == 1 else None

    hdr_bags = {side: one(f"*_jetson_hdr_{side}_encoding.bag") for side in ("front", "left", "right")}
    gaps = mission / "known_gaps.json"
    marked = json.loads(gaps.read_text()).get("marked", {}) if gaps.is_file() else {}
    skip = {side for side in hdr_bags if "hdr_" + side in marked}  # e.g. the Chiyun tunnels' blank front HDR
    # the HDR stage ran before (its encoding bags) and TF is recorded: one missing (or two, e.g. a leftover copy) would
    # silently give a worse white balance, so it is an error unless the registry marks that camera
    missing = [f"*_jetson_hdr_{side}_encoding.bag" for side, path in hdr_bags.items() if path is None and side not in skip]
    if one("*_nuc_tf.bag") is None:
        missing.append("*_nuc_tf.bag")
    if missing:
        raise SystemExit("Error: not exactly one " + ", ".join(missing) + " in the working copy (the white balance reads them)")
    tracks, sources, report = wb.estimate_from_bags(input_bag, hdr_bags, one("*_nuc_tf.bag"), skip=skip)
    for n, source in sources.items():
        print(f"cam{n}: {source}; " + json.dumps({k: v for k, v in report[f"cam{n}"].items() if k not in ("hdr", "source")}))
        if "other cameras" in source or "grey world" in source:
            print(f"[NOTE] Alphasense cam{n} white balance: {source}", flush=True)
    return {f"/gt_box/alphasense_driver_node/cam{n}/color/camera_info": track for n, track in tracks.items()}, tracks, report


def writeWhiteBalanceReport(output_bag_path: str, input_bag: str, mission: Path, tracks: dict, report: dict):
    """<bag>_white_balance.json and .png: gains over time per camera, and raw / corrected / HDR at mid-mission."""
    from box_auto.utils import inspection as ins

    stem = str(Path(output_bag_path).with_suffix(""))
    Path(stem + "_white_balance.json").write_text(json.dumps(dict(method="hdr", cameras=report), indent=1) + "\n")
    plt = ins.style()
    fig = plt.figure(figsize=(13.5, 13.5))
    ins.header(fig, "Alphasense white balance from the HDR cameras", f"{ins.mission_name(mission)} · {ins.mission_prefix(mission)}"
               " · R and B gains (G = 1) per colour camera, smoothed over 30 s")
    ax = fig.add_axes([0.06, 0.72, 0.62, 0.19])
    start = min(times[0] for times, _ in tracks.values())
    for k, (n, (times, log_gains)) in enumerate(sorted(tracks.items())):
        ax.plot(times - start, np.exp(log_gains[:, 0]), color=ins.SERIES[k], label=f"cam{n} R")
        ax.plot(times - start, np.exp(log_gains[:, 1]), color=ins.SERIES[k], ls="--", label=f"cam{n} B")
    ax.set_xlabel("time since start (s)")
    ax.set_ylabel("gain")
    ax.legend(loc="upper right", ncol=3)
    lines = []
    for n in sorted(tracks):
        entry = report[f"cam{n}"]
        lines.append(f"cam{n}: {entry['source']}")
        if "distance_to_hdr_before_pct" in entry:
            lines.append(f"   colour distance to HDR {entry['distance_to_hdr_before_pct']} % → {entry['distance_to_hdr_after_pct']} %")
    fig.text(0.71, 0.90, "\n".join(lines), fontsize=8.5, color=ins.INK_2, va="top", linespacing=1.6)
    # As recorded | white-balanced | HDR reference at mid-mission: one mosaic of equal tiles at the images' proportions.
    middle = start + 0.5 * (max(times[-1] for times, _ in tracks.values()) - start)
    tile = (640, 480)

    def fit(picture, label=""):
        canvas = np.full((tile[1], tile[0], 3), 252, np.uint8)
        if picture is None:
            return canvas
        scale = min(tile[0] / picture.shape[1], tile[1] / picture.shape[0])
        small = cv2.resize(picture, (int(picture.shape[1] * scale), int(picture.shape[0] * scale)), interpolation=cv2.INTER_AREA)
        top, left = (tile[1] - small.shape[0]) // 2, (tile[0] - small.shape[1]) // 2
        canvas[top:top + small.shape[0], left:left + small.shape[1]] = small
        if label:  # inside the picture, not in the margin
            cv2.putText(canvas, label, (left + 12, top + 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2, cv2.LINE_AA)
        return canvas

    rows = []
    with rosbag.Bag(input_bag) as bag:
        for n in sorted(tracks):
            topic = f"/gt_box/alphasense_driver_node/cam{n}/color/image/compressed"
            _, message, _ = next(bag.read_messages(topics=[topic], start_time=rospy.Time.from_sec(middle)))
            t, raw = message.header.stamp.to_sec(), cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
            side, hdr = wb.PAIRS[n][1], None
            found = sorted(mission.glob(f"*_jetson_hdr_{side}_encoding.bag"))
            if found:
                with rosbag.Bag(str(found[0])) as reference:
                    for _, frame, _ in reference.read_messages(topics=[f"/gt_box/hdr_{side}/image_raw/compressed"],
                                                               start_time=rospy.Time.from_sec(t - 0.1)):
                        hdr = cv2.imdecode(np.frombuffer(frame.data, np.uint8), cv2.IMREAD_COLOR)
                        break
            rows.append(np.hstack([fit(raw, f"cam{n}"), fit(wb.apply(raw, wb.gains_at(tracks[n], t))), fit(hdr, f"HDR {side}")]))
    mosaic = fig.add_axes([0.03, 0.03, 0.94, 0.62])
    mosaic.imshow(cv2.cvtColor(np.vstack(rows), cv2.COLOR_BGR2RGB))
    mosaic.axis("off")
    for column, title in enumerate(("as recorded", "white-balanced", "HDR camera (reference)")):
        mosaic.text((column + 0.5) / 3, 1.01, title, transform=mosaic.transAxes, ha="center", va="bottom", fontsize=10,
                    fontweight="semibold")
    ins.footer(fig, "color_correction.py")
    ins.save(fig, Path(stem + "_white_balance.png"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Alphasense colour processing")
    parser.add_argument("--white-balance", choices=("hdr", "ccc"), default="hdr",
                        help="hdr: gains from the HDR cameras (needs the HDR processing stage first); ccc: the 2024 method")
    args = parser.parse_args()
    INPUT_PATTERN = "_nuc_alphasense.bag"
    config_file = str(Path(WS) / "src/grand_tour_box/box_utils/box_auto/cfg/color_calib_file.yaml")

    camera_info_topics = ["/gt_box/alphasense_driver_node/cam{}/color/camera_info".format(n) for n in [1, 2, 3, 4, 5]]
    image_topics = ["/gt_box/alphasense_driver_node/cam{}/color/image/compressed".format(n) for n in [1, 2, 3, 4, 5]]

    input_bag = get_bag("*{}".format(INPUT_PATTERN))
    output_bag_path = input_bag.replace(INPUT_PATTERN, "_nuc_alphasense_color.bag")
    mission = Path(input_bag).parent
    gains = tracks = report = None
    if args.white_balance == "hdr":
        gains, tracks, report = hdrWhiteBalance(input_bag, mission)

    processRosbagParallel(
        input_bag=input_bag,
        output_bag_path=output_bag_path,
        image_topics=image_topics,
        camera_info_topics=camera_info_topics,
        config_file=config_file,
        use_gpu=False,
        jpeg_quality=95,
        max_workers=None,
        max_inflight=None,
        gains=gains,
    )

    if ENABLE_LIVE_VIZ:
        raise SystemExit(0)

    # the colour bag is complete: its previews (collage, white-balance report) are for review only
    collage_path = str(Path(output_bag_path).with_suffix("")) + "_random_collage.png"
    try:
        createRandomCollageFromBag(output_bag_path, image_topics, collage_path, dpi=800)
    except Exception as problem:
        print(f"[NOTE] Alphasense collage not made ({type(problem).__name__}: {problem})", flush=True)
    if tracks is not None:
        try:
            writeWhiteBalanceReport(output_bag_path, input_bag, mission, tracks, report)
        except Exception as problem:
            print(f"[NOTE] White-balance report not made ({type(problem).__name__}: {problem})", flush=True)

    upload_bag(output_bag_path)
    raise SystemExit(0)
