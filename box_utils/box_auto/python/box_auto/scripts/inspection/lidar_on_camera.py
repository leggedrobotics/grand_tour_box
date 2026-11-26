#!/usr/bin/env python3
"""Inspection: lidar on camera examples, to judge the calibration and the deskewing by eye.

The deskewed clouds of the Hesai and the Livox (undistortion stage) and of the robot's VLP-16 are moved to each image's
own time with the robot's state-estimator pose (else DLIO) and projected through the release TF and the camera's lens
model onto the colour images of the HDR cameras and the front Alphasense cameras, at full resolution. The undistortion
stage deskews the Hesai and the Livox to the front Alphasense image times, so there the clouds are used as they are; the
HDR images are taken ~16 ms earlier and the clouds are moved to their time (the same as deskewing to it: one trajectory).

Per camera three moments, from the robot's motion: standing (the calibration alone), walking, and the fastest turn
(deskewing and time sync add up: a wrong one shows here first). Within each, the moment with the most nearby structure in
the camera's view (lidar depth edges at 1.5-25 m). Each example states how far the move to the image time and the
deskewing moved the points in the image: edges that line up in a turn with a large deskew confirm the deskew. Where a
spinning lidar's sweep starts and ends inside the view (the Hesai's lies in the front cameras), neighbouring points were
captured ~100 ms apart and only the deskewing joins them: the seam is marked, and a step across it in a turn is a deskew
error. A second picture of the points, coloured by when in the sweep each was captured (start cyan, end magenta), shows
which side of the seam a point belongs to: an object drawn twice there, once in each colour, is that step.

For eyes only (verdict N/A); lidar_camera_overlay.py measures the offsets. Outputs (inspection/lidar_on_camera/):
<camera>.png (motions × lidars), frames/<camera>_<motion>.jpg (the original image), frames/<camera>_<motion>_<lidar>.png
(the points alone, coloured by distance, transparent, same size: the explorer's Lidar on camera view lays them over the
image), frames/<camera>_<motion>_<lidar>_time.png (the same points coloured by capture time in the sweep) and
lidar_on_camera.json (index and numbers).
"""
import argparse
from pathlib import Path
import sys

import cv2
import numpy as np
from scipy.ndimage import maximum_filter1d

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lidar_camera_overlay as overlay  # noqa: E402

CAMERAS = ["hdr_front", "hdr_left", "hdr_right", "alphasense_front_left", "alphasense_front_center", "alphasense_front_right"]
MOTIONS = {  # name: title, what an aligned example confirms
    "standing": ("Standing", "the calibration alone"),
    "walking": ("Walking", "calibration and deskewing of the walk"),
    "turning": ("Turning", "calibration, deskewing and time sync (errors show here first)"),
}
STANDING = dict(speed=0.05, rate=2.0, window=2.0)  # m/s, deg/s: below both for the whole window (s)
WALKING = dict(speed=0.3, rate=5.0, window=1.0)  # at least speed, below rate
TURNING = dict(rate=15.0, window=0.4)  # deg/s: slower turns move the points by less than an edge's width
STEP, HALF = 0.1, 0.25  # s: motion grid and the half-width of its differences
CANDIDATES, SPACING = 12, 5.0  # moments tried per motion, at least SPACING s apart
NEAR, FAR = 1.5, 25.0  # m: depth edges counted as structure when choosing a moment
COLOUR_RANGE = (1.0, 50.0)  # m: log-distance colour scale, near red -> far blue (turbo)
SWEEP_COLOURS = ((0, 255, 255), (255, 0, 255))  # RGB: captured at the start of the cloud's sweep (cyan) -> at its end (magenta)
CLOUD_GAP = 0.12  # s: the cloud used for an image is at most this far from it
DESKEWED_HERE = ("Hesai", "Livox")  # deskewed by the undistortion stage to their stamp (the VLP-16 on the robot)
SPINNING = ("Hesai", "VLP-16")  # one sweep per cloud: where it starts and ends, neighbours were captured a sweep apart
OUT = "inspection/lidar_on_camera"


def title(camera):
    return camera.replace("alphasense_", "Alphasense ").replace("hdr_", "HDR ").replace("_", " ")


def slug(lidar):
    return lidar.lower().replace("-", "")


# --------------------------------------------------------------------------------------------------------- moments
def motion_profile(motion, start, end):
    """Horizontal speed (m/s) and yaw rate (deg/s, about the robot's own vertical) every STEP s."""
    t = np.arange(start, end, STEP)
    p0, r0 = motion.at(t - HALF)
    p1, r1 = motion.at(t + HALF)
    speed = np.linalg.norm((p1 - p0)[:, :2], axis=1) / (2 * HALF)
    rate = np.degrees((r0.inv() * r1).as_rotvec()[:, 2]) / (2 * HALF)
    return t, speed, rate


def peak(values, seconds):
    return maximum_filter1d(values, size=max(1, int(round(seconds / STEP))) | 1, mode="nearest")


def pick(times, priority, count=CANDIDATES, spacing=SPACING):
    """Up to count times, highest priority first, spacing s apart."""
    chosen = []
    for i in np.argsort(-np.asarray(priority), kind="stable"):
        if all(abs(times[i] - c) >= spacing for c in chosen):
            chosen.append(float(times[i]))
            if len(chosen) == count:
                break
    return sorted(chosen)


def candidate_moments(t, speed, rate):
    """{motion: [times]}: standing spread over the mission, walking fastest first, turning fastest first."""
    if not len(t):
        return {name: [] for name in MOTIONS}
    turn = np.abs(rate)
    masks = dict(
        standing=(peak(speed, STANDING["window"]) < STANDING["speed"]) & (peak(turn, STANDING["window"]) < STANDING["rate"]),
        walking=(-peak(-speed, WALKING["window"]) >= WALKING["speed"]) & (peak(turn, WALKING["window"]) < WALKING["rate"]),
        turning=-peak(-turn, TURNING["window"]) >= TURNING["rate"],
    )
    spread = np.zeros(len(t))  # standing: evenly over the standstills (structure decides, not stillness)
    if masks["standing"].any():
        index = np.flatnonzero(masks["standing"])
        spread[index[np.linspace(0, len(index) - 1, min(len(index), 4 * CANDIDATES)).astype(int)]] = 1.0
    priorities = dict(standing=spread, walking=speed, turning=turn)
    return {name: pick(t[mask], priorities[name][mask]) for name, mask in masks.items()}


# ----------------------------------------------------------------------------------------------------------- clouds
def read_cloud(message):
    """Points (finite, inside the overlay's range limits), depth-edge weights and per-point capture times (s, None when
    the cloud has none). Time fields: absolute s (Hesai), absolute ns (Livox) or s after the stamp (VLP-16)."""
    xyz, line, key = overlay.cloud_arrays(message)
    stamp = message.header.stamp.to_sec()
    times = None
    if key is not None and len(key):
        top = float(np.max(key))
        times = key / 1e9 if top > 1e15 else key if top > 1e8 else stamp + key
    return dict(xyz=xyz, line=line, weights=overlay.depth_edges(xyz, line, key), times=times, frame=message.header.frame_id,
                stamp=stamp)


def structure(camera, camera_from_lidar, cloud):
    """Depth-edge points at NEAR..FAR m in the camera's view (+ a little for any near point, to break ties)."""
    _, inside = camera.project(ins.apply(camera_from_lidar, cloud["xyz"]))
    distance = np.linalg.norm(cloud["xyz"], axis=1)
    near = inside & (distance > NEAR) & (distance < FAR)
    return float(np.sum(cloud["weights"][near])) + 0.01 * float(np.sum(near))


def spread_px(values):
    return dict(median=round(float(np.median(values)), 1), max=round(float(np.max(values)), 1)) if len(values) else None


def sweep_seam(pixels, inside, cloud):
    """Where a spinning lidar's sweep starts and ends in the view: midpoints of ring neighbours (in image order, at most
    30 px apart) captured more than half a sweep apart. The deskewing alone joins the two sides: a step there in a turn
    is a deskew error. Returns ([[u, v]] top to bottom, median time apart in ms) or (None, None)."""
    u, v, line, t = pixels[inside, 0], pixels[inside, 1], cloud["line"][inside], cloud["times"][inside]
    found, apart = [], []
    for ring in np.unique(line):
        order = np.flatnonzero(line == ring)
        order = order[np.argsort(u[order])]
        gaps = np.abs(np.diff(t[order]))
        for k in np.flatnonzero(gaps > 0.05):
            a, b = order[k], order[k + 1]
            if abs(u[b] - u[a]) < 30:
                found.append([round(float(u[a] + u[b]) / 2, 1), round(float(v[a] + v[b]) / 2, 1)])
                apart.append(gaps[k])
    if len(found) < 3:
        return None, None
    found = sorted(found, key=lambda point: point[1])  # top to bottom; at most 60 (a turn overlaps the sweep's ends)
    return found[::-(-len(found) // 60)], round(1e3 * float(np.median(apart)), 1)


def project_example(camera, camera_from_base, base_from_lidar, cloud, t_image, motion, deskewed_here, spinning):
    """The cloud at the image's time in the camera: pixels, distances and capture times (s after the cloud's stamp, None
    without point times) of the points in view, and how far the move to the image time and the deskewing moved them in
    the image."""
    t_cloud = cloud["stamp"]
    move = np.eye(4) if motion is None else np.linalg.inv(motion.matrices([t_image])[0]) @ motion.matrices([t_cloud])[0]
    points = ins.apply(camera_from_base @ move @ base_from_lidar, cloud["xyz"])
    pixels, inside = camera.project(points)
    still, still_inside = camera.project(ins.apply(camera_from_base @ base_from_lidar, cloud["xyz"]))
    both = inside & still_inside
    numbers = dict(points=int(inside.sum()), edges=int(np.count_nonzero(cloud["weights"][inside])),
                   cloud_dt_ms=round(1e3 * (t_cloud - t_image), 1),
                   time_move_px=spread_px(np.linalg.norm(pixels[both] - still[both], axis=1)))
    if deskewed_here and motion is not None and cloud["times"] is not None and inside.any():
        # Where each point was before deskewing (in the lidar at its own capture time), seen the same way.
        reference, lidar_from_base = motion.matrices([t_cloud])[0], np.linalg.inv(base_from_lidar)
        bins = np.round((cloud["times"] - t_cloud) / 0.002).astype(int)
        raw = np.empty_like(cloud["xyz"])
        for b in np.unique(bins[inside]):
            chosen = inside & (bins == b)
            at = motion.matrices([t_cloud + 0.002 * b])[0]
            raw[chosen] = ins.apply(lidar_from_base @ np.linalg.inv(at) @ reference @ base_from_lidar, cloud["xyz"][chosen])
        raw_pixels, raw_inside = camera.project(ins.apply(camera_from_base @ move @ base_from_lidar, np.where(inside[:, None], raw, 0.0)))
        both = inside & raw_inside
        captured = cloud["times"][inside] - t_cloud
        numbers.update(deskew_px=spread_px(np.linalg.norm(pixels[both] - raw_pixels[both], axis=1)),
                       captured_ms=[round(1e3 * float(captured.min()), 1), round(1e3 * float(captured.max()), 1)])
    if spinning and cloud["times"] is not None:
        seam, apart = sweep_seam(pixels, inside, cloud)
        if seam:
            numbers.update(seam_px=seam, seam_ms=apart)
    captured = None
    if cloud["times"] is not None and len(cloud["times"]):  # the whole cloud's sweep: the scale of the capture-time colours
        captured = cloud["times"][inside] - t_cloud
        numbers.update(sweep_ms=[round(1e3 * float(cloud["times"].min() - t_cloud), 1), round(1e3 * float(cloud["times"].max() - t_cloud), 1)])
    return numbers, pixels[inside], np.linalg.norm(points[inside], axis=1), captured


# ---------------------------------------------------------------------------------------------------------- drawing
def colours(distance):
    """RGB (0-255) by log distance: near red, far blue."""
    import matplotlib
    low, high = np.log(COLOUR_RANGE[0]), np.log(COLOUR_RANGE[1])
    x = (np.log(np.clip(distance, *COLOUR_RANGE)) - low) / (high - low)
    return (matplotlib.colormaps["turbo"](0.1 + 0.83 * (1.0 - x))[:, :3] * 255).round().astype(np.uint8)


def sweep_colours(captured, sweep_ms):
    """RGB (0-255) by when in the cloud's sweep (sweep_ms: its first and last capture, ms after the stamp) a point was
    captured (s after the stamp): start cyan, end magenta, a straight blend between."""
    x = np.clip((1e3 * np.asarray(captured, float) - sweep_ms[0]) / max(sweep_ms[1] - sweep_ms[0], 1e-6), 0.0, 1.0)[:, None]
    start, end = np.array(SWEEP_COLOURS, float)
    return (start + x * (end - start)).round().astype(np.uint8)  # app.css .ov-scale.time


def draw(canvas, pixels, distance, radius, scale=1.0, rgb=None):
    """Points far to near (near on top), at quarter-pixel precision, coloured by distance or with the given colours;
    canvas BGR or BGRA (then opaque points)."""
    order = np.argsort(-distance)
    rgb = colours(distance[order]) if rgb is None else rgb[order]
    centres = np.round(pixels[order] * scale * 4).astype(int)
    size = max(1, int(round(radius * 4)))
    alpha = canvas.shape[2] == 4
    for (u, v), (red, green, blue) in zip(centres, rgb):
        colour = (int(blue), int(green), int(red), 255) if alpha else (int(blue), int(green), int(red))
        cv2.circle(canvas, (int(u), int(v)), size, colour, -1, cv2.LINE_AA, 2)
    return canvas


def describe(example):
    parts = [f"t = {example['t']:.0f} s"]
    if example.get("speed_mps") is not None:
        parts += [f"{example['speed_mps']:.2f} m/s", f"turning {abs(example['yaw_rate_dps']):.0f}°/s"]
    return " · ".join(parts)


def panel_label(name, numbers):
    text = f"{name} · {numbers['points']} points"
    if numbers.get("time_move_px") and abs(numbers["cloud_dt_ms"]) >= 0.5:
        text += f" · moved {-numbers['cloud_dt_ms']:+.0f} ms to the image ({numbers['time_move_px']['max']:.0f} px)"
    if numbers.get("deskew_px"):
        text += f" · deskew ≤ {numbers['deskew_px']['max']:.0f} px"
    return text


def plot_sheet(plt, camera, rows, lidars, folder, subtitle):
    """One camera: a row per motion, a column per lidar, the points drawn on the downscaled colour image."""
    aspect = camera.size[1] / camera.size[0]
    panel_w, gap, label_h, margin = 4.4, 0.1, 0.42, 0.25
    image_h = (panel_w - gap) * aspect
    width = margin + panel_w * len(lidars)
    height = 0.85 + len(rows) * (label_h + image_h + 0.08) + 0.7
    fig = plt.figure(figsize=(width, height))
    ins.header(fig, f"{title(camera.name)} · lidar on camera", subtitle)
    pixels_w = int(round((panel_w - gap) * ins.DPI))
    scale = pixels_w / camera.size[0]
    y = height - 0.85
    for example, image, per_lidar in rows:
        y -= label_h
        name, shows = MOTIONS[example["motion"]]
        fig.text(margin / width, (y + 0.2) / height, f"{name}", fontsize=10, fontweight="semibold", color=ins.INK, va="bottom")
        fig.text((margin + 0.95) / width, (y + 0.2) / height, describe(example) + f"  ·  aligned edges confirm {shows}",
                 fontsize=8, color=ins.INK_2, va="bottom")
        y -= image_h
        small = cv2.resize(image, (pixels_w, int(round(pixels_w * aspect))), interpolation=cv2.INTER_AREA)
        for c, lidar in enumerate(lidars):
            ax = fig.add_axes([(margin + c * panel_w) / width, y / height, (panel_w - gap) / width, image_h / height])
            canvas = small.copy()
            item = per_lidar.get(lidar)
            if item is not None:
                draw(canvas, item[1], item[2], 0.85, scale)
                for u, v in (item[0].get("seam_px") or []):  # the sweep seam: white rings
                    cv2.circle(canvas, (int(round(u * scale * 4)), int(round(v * scale * 4))), 10, (255, 255, 255), 1, cv2.LINE_AA, 2)
            ax.imshow(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB), interpolation="none")
            ax.set_axis_off()
            ax.text(0.012, 0.972, panel_label(lidar, item[0]) if item is not None else f"{lidar} · not in view or no cloud",
                    transform=ax.transAxes, fontsize=7, color="#ffffff", va="top",
                    bbox=dict(boxstyle="round,pad=0.25", facecolor="#0b0b0bcc", edgecolor="none"))
        y -= 0.08
    bar = fig.add_axes([(width - 3.3) / width, 0.3 / height, 3.0 / width, 0.11 / height])
    ticks = [1, 2, 5, 10, 20, 50]
    gradient = colours(np.exp(np.linspace(np.log(COLOUR_RANGE[0]), np.log(COLOUR_RANGE[1]), 256)))[None]
    bar.imshow(gradient, aspect="auto", interpolation="bilinear", extent=(np.log(COLOUR_RANGE[0]), np.log(COLOUR_RANGE[1]), 0, 1))
    bar.set_yticks([]); bar.grid(False)
    bar.set_xticks(np.log(ticks)); bar.set_xticklabels([f"{t} m" for t in ticks], fontsize=7)
    fig.text(margin / width, 0.3 / height, "Points: the deskewed cloud at this image's own time, coloured by distance. "
             "Depth edges (a colour step) must sit on the image's edges.\nWhite rings: the lidar's sweep seam (either side "
             "captured ~100 ms apart, joined only by the deskewing): a step across it in a turn is a deskew error.",
             fontsize=7.5, color=ins.INK_2, va="bottom", linespacing=1.6)
    ins.footer(fig, "lidar_on_camera.py · full resolution in the explorer's Lidar on camera view")
    return ins.save(fig, folder / f"{camera.name}.png")


# -------------------------------------------------------------------------------------------------------------- main
def write_image(path, message, image, rotated):
    """The original compressed image when it is a JPEG (no re-encoding), else a high-quality JPEG of the decoded one."""
    if not rotated and any(word in message.format.lower() for word in ("jpeg", "jpg")):
        path.write_bytes(bytes(message.data))
    else:
        cv2.imwrite(str(path), image, [cv2.IMWRITE_JPEG_QUALITY, 95])


def write_layer(path, camera, pixels, distance, rgb=None):
    """The points alone on a transparent picture of the camera's size."""
    layer = np.zeros((camera.size[1], camera.size[0], 4), np.uint8)
    draw(layer, pixels, distance, max(1.3, camera.size[0] / 1100), rgb=rgb)
    cv2.imwrite(str(path), layer, [cv2.IMWRITE_PNG_COMPRESSION, 6])


def main(out=None):
    mission = Path(MISSION_DATA)
    folder = Path(out) if out else mission / OUT
    (folder / "frames").mkdir(parents=True, exist_ok=True)
    report = dict(check="lidar_on_camera", mission=ins.mission_name(mission), prefix=ins.mission_prefix(mission), verdict="N/A",
                  colour_range_m=list(COLOUR_RANGE), examples=[], notes=[], figures=[])
    cameras = overlay.load_cameras(mission, CAMERAS, inputs_only=True)  # the anonymization may run beside
    lidars, skipped = overlay.load_lidars(mission)
    report["lidars_skipped"] = skipped
    motion_name, motion, child = overlay.motion_source(mission)
    if not cameras or not lidars or motion is None:
        report["why"] = ("no colour camera" if not cameras else "no deskewed lidar cloud" if not lidars
                         else "no robot pose (state estimator or DLIO) to choose moments and move clouds to the image time")
        ins.write_report(folder, "lidar_on_camera", report)
        print("Lidar on camera: nothing to draw:", report["why"])
        return 0
    tree = ins.StaticTree([ins.find(mission, "*_tf_minimal.bag"), ins.find(mission, "*_tf_model.bag")])
    t0 = min(camera.span[0] for camera in cameras)
    start = max(min(c.span[0] for c in cameras), max(l["span"][0] for l in lidars), motion.t[0] + 1.0) + 5.0
    end = min(max(c.span[1] for c in cameras), min(l["span"][1] for l in lidars), motion.t[-1] - 1.0) - 5.0
    t, speed, rate = motion_profile(motion, start, end)
    moments = candidate_moments(t, speed, rate)
    for name, times in moments.items():
        print(f"{name}: {len(times)} candidate moments", flush=True)
        if not times:
            report["notes"].append(f"no {name} moment (" + dict(
                standing=f"never still for {STANDING['window']:.0f} s",
                walking=f"never ≥ {WALKING['speed']} m/s straight for {WALKING['window']:.0f} s",
                turning=f"never turned faster than {TURNING['rate']:.0f}°/s")[name] + ")")
    reference = next((lidar for lidar in lidars if lidar["name"] == "Hesai"), lidars[0])
    wanted = sorted({x for times in moments.values() for x in times})
    candidates = {x: read_cloud(message) for x, message in overlay.nearest_messages(reference["path"], reference["topic"], wanted).items()}

    chosen = {}  # camera name -> [(motion, image message)]
    for camera in cameras:
        camera_from_base = tree.transform(camera.frame, child)
        best = {}
        for name, times in moments.items():
            scored = [(structure(camera, camera_from_base @ tree.transform(child, candidates[x]["frame"]), candidates[x]), x)
                      for x in times if x in candidates]
            if scored:
                best[name] = max(scored)[1]
        images = overlay.nearest_messages(camera.path, camera.topic, list(best.values()))
        chosen[camera.name] = [(name, images[x]) for name, x in best.items() if x in images]
    clouds = {}  # (lidar, image stamp) -> cloud
    for lidar in lidars:
        stamps = sorted({message.header.stamp.to_sec() for items in chosen.values() for _, message in items})
        for stamp, message in overlay.nearest_messages(lidar["path"], lidar["topic"], stamps).items():
            if abs(message.header.stamp.to_sec() - stamp) <= CLOUD_GAP:
                clouds[(lidar["name"], stamp)] = read_cloud(message)

    plt = ins.style()
    subtitle = f"{report['mission']} · {report['prefix']} · motion from {motion_name}"
    for camera in cameras:
        camera_from_base = tree.transform(camera.frame, child)
        rows, shown = [], set()
        for name, message in chosen[camera.name]:
            t_image = message.header.stamp.to_sec()
            image = overlay.decode(message, camera.rotated)
            base = f"{camera.name}_{name}"
            write_image(folder / "frames" / f"{base}.jpg", message, image, camera.rotated)
            example = dict(camera=camera.name, title=title(camera.name), motion=name, motion_title=MOTIONS[name][0],
                           confirms=MOTIONS[name][1], image=f"frames/{base}.jpg", width=camera.size[0], height=camera.size[1],
                           stamp=t_image, t=round(t_image - t0, 2), speed_mps=round(float(np.interp(t_image, t, speed)), 3),
                           yaw_rate_dps=round(float(np.interp(t_image, t, rate)), 2), model=camera.model, frame=camera.frame,
                           lidars={})
            per_lidar = {}
            for lidar in lidars:
                cloud = clouds.get((lidar["name"], t_image))
                if cloud is None:
                    continue
                numbers, pixels, distance, captured = project_example(
                    camera, camera_from_base, tree.transform(child, cloud["frame"]), cloud, t_image, motion,
                    lidar["name"] in DESKEWED_HERE, lidar["name"] in SPINNING)
                if not len(pixels):
                    continue
                layer = f"frames/{base}_{slug(lidar['name'])}"
                write_layer(folder / f"{layer}.png", camera, pixels, distance)
                example["lidars"][lidar["name"]] = dict(layer=f"{layer}.png", frame=cloud["frame"], **numbers)
                if captured is not None:
                    write_layer(folder / f"{layer}_time.png", camera, pixels, distance, sweep_colours(captured, numbers["sweep_ms"]))
                    example["lidars"][lidar["name"]]["layer_time"] = f"{layer}_time.png"
                per_lidar[lidar["name"]] = (numbers, pixels, distance)
                shown.add(lidar["name"])
            report["examples"].append(example)
            rows.append((example, image, per_lidar))
            print(f"{camera.name:24s} {name:9s} {describe(example)} · " + ", ".join(
                f"{k}: {v['points']} pts, deskew ≤ {(v.get('deskew_px') or {}).get('max', 0):.0f} px" for k, v in example["lidars"].items()), flush=True)
        if rows and shown:
            report["figures"].append(plot_sheet(plt, camera, rows, [l["name"] for l in lidars if l["name"] in shown], folder, subtitle).name)
    report.update(motion=motion_name, cameras=[c.name for c in cameras], lidars=[l["name"] for l in lidars],
                  motions=[name for name in MOTIONS if moments[name]])
    ins.write_report(folder, "lidar_on_camera", report)
    print(f"Lidar on camera: {len(report['examples'])} examples, {len(report['figures'])} sheets")
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, help="Write here instead of the mission's inspection/lidar_on_camera (development)")
    sys.exit(main(parser.parse_args().out))
