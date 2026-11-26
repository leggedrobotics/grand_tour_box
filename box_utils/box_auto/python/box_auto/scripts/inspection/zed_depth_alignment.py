#!/usr/bin/env python3
"""Inspection: does the ZED depth line up with the ZED RGB image it belongs to, using the published CameraInfo?

The SDK computes depth in the rectified geometry of the physical left camera (public zed2i_right after the mounted
replay). Users get raw RGB with its CameraInfo and the depth with its own. This rectifies the RGB into the depth's
pinhole geometry with exactly those CameraInfo values and measures how far depth discontinuities sit from image
edges: one global shift over all frames, and a field of per-tile shifts (a radial pattern = wrong intrinsics or
distortion model, a uniform shift = rotation or association). Released GrandTour 2024 data fails this by ~30 px:
its depth was rotated with the image but its CameraInfo principal point was not; the offline 2024 RGB intrinsics
instead of the SDK ones add only ~2 px.

Figure inspection/zed_depth/zed_depth_alignment.png; numbers in zed_depth_alignment.json. Exits 1 on FAIL.
"""
from pathlib import Path
import sys

import cv2
import numpy as np
import rosbag

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins
from box_auto.utils.release_camera import ZED_FRAMES, mounted_camera_info

FRAMES = 40
SEARCH = 12  # px
TILES = (8, 5)
LIMITS = dict(global_px=(2.5, 6.0), tile_median_px=(3.0, 8.0))  # sampling noise ~1-2 px; the 2024 release was off by 30 px
MAX_DEPTH_MARGIN = 0.5  # m below the depth clip, where the valid area ends (not a real edge)
OUT = "inspection/zed_depth"


def first(bag, topic):
    for _, message, _ in bag.read_messages(topics=[topic]):
        return message
    return None


def depth_edges(depth_mm):
    z = depth_mm.astype(np.float32) / 1000.0
    valid = z > 0
    clip = z[valid].max() if valid.any() else 0
    z[~valid] = np.nan
    with np.errstate(invalid="ignore", all="ignore"):
        dx = np.abs(np.diff(z, axis=1, prepend=np.nan))
        dy = np.abs(np.diff(z, axis=0, prepend=np.nan))
        grad = np.fmax(dx, dy)
        edge = (grad > 0.15) & (grad > 0.05 * z) & (z < clip - MAX_DEPTH_MARGIN)
    return cv2.GaussianBlur(np.nan_to_num(edge).astype(np.float32), (0, 0), 1.5)


def rgb_edges(image):
    gray = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 1.0)
    magnitude = cv2.magnitude(cv2.Sobel(gray, cv2.CV_32F, 1, 0), cv2.Sobel(gray, cv2.CV_32F, 0, 1))
    magnitude = np.minimum(magnitude / max(np.percentile(magnitude, 99), 1e-6), 1.0)
    return cv2.GaussianBlur(magnitude, (0, 0), 1.5)


def correlations(d, r, y0, y1, x0, x1):
    """Correlation of the depth-edge tile with the RGB-edge map shifted by (dx, dy) in [-SEARCH, SEARCH]^2."""
    size = 2 * SEARCH + 1
    out = np.zeros((size, size))
    tile = d[y0:y1, x0:x1]
    H, W = r.shape
    for iy, dy in enumerate(range(-SEARCH, SEARCH + 1)):
        for ix, dx in enumerate(range(-SEARCH, SEARCH + 1)):
            if y0 + dy < 0 or y1 + dy > H or x0 + dx < 0 or x1 + dx > W:
                continue
            out[iy, ix] = float((tile * r[y0 + dy:y1 + dy, x0 + dx:x1 + dx]).sum())
    return out


def subpixel(surface):
    iy, ix = np.unravel_index(int(np.argmax(surface)), surface.shape)
    def refine(a, b, c):
        return 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0.0
    dy = refine(*surface[iy - 1:iy + 2, ix]) if 0 < iy < surface.shape[0] - 1 else 0.0
    dx = refine(*surface[iy, ix - 1:ix + 2]) if 0 < ix < surface.shape[1] - 1 else 0.0
    return ix - SEARCH + dx, iy - SEARCH + dy, bool(0 < iy < surface.shape[0] - 1 and 0 < ix < surface.shape[1] - 1)


def analyse(mission):
    images_bag = ins.find(mission, "*_jetson_zed2i_images.bag", required=False)  # before anonymization, which may run beside
    depth_bag = ins.find(mission, "*_jetson_zed2i_depth.bag", required=False)
    if images_bag is None or depth_bag is None:
        return None
    with rosbag.Bag(str(depth_bag)) as bag:
        depth_info = first(bag, "/boxi/zed2i/depth/camera_info")
    native = depth_info.header.frame_id in ZED_FRAMES  # an old, unrotated replay: rotate everything for the check
    side = "left" if native else "right"  # the depth's camera: native left = public right
    with rosbag.Bag(str(images_bag)) as bag:
        rgb_info = first(bag, f"/boxi/zed2i/{side}/camera_info")
    if native:
        depth_info, rgb_info = mounted_camera_info(depth_info), mounted_camera_info(rgb_info)
    K_rgb, K_depth = np.array(rgb_info.K).reshape(3, 3), np.array(depth_info.K).reshape(3, 3)
    D = np.array(rgb_info.D, dtype=float)
    size = (depth_info.width, depth_info.height)
    if rgb_info.distortion_model == "equidistant":
        mx, my = cv2.fisheye.initUndistortRectifyMap(K_rgb, D[:4], np.eye(3), K_depth, size, cv2.CV_32FC1)
    else:
        mx, my = cv2.initUndistortRectifyMap(K_rgb, D, np.eye(3), K_depth, size, cv2.CV_32FC1)
    with rosbag.Bag(str(depth_bag)) as bag:
        depths = [m for _, m, _ in bag.read_messages(topics=["/boxi/zed2i/depth/image_raw/compressed"])]
    picked = {m.header.stamp.to_nsec(): m for m in depths[len(depths) // (FRAMES + 1)::max(1, len(depths) // (FRAMES + 1))][:FRAMES]}
    images = {}
    with rosbag.Bag(str(images_bag)) as bag:
        for _, m, _ in bag.read_messages(topics=[f"/boxi/zed2i/{side}/image_raw/compressed"]):
            if m.header.stamp.to_nsec() in picked:
                images[m.header.stamp.to_nsec()] = m
    total = np.zeros((2 * SEARCH + 1, 2 * SEARCH + 1))
    surfaces, masses, example = {}, {}, None  # per tile, summed over frames
    W, H = size
    for stamp, depth_message in picked.items():
        if stamp not in images:
            continue
        depth = cv2.imdecode(np.frombuffer(depth_message.data, np.uint8), cv2.IMREAD_UNCHANGED)
        rgb = cv2.imdecode(np.frombuffer(images[stamp].data, np.uint8), cv2.IMREAD_COLOR)
        if native:
            depth, rgb = depth[::-1, ::-1], rgb[::-1, ::-1]
        rect = cv2.remap(np.ascontiguousarray(rgb), mx, my, cv2.INTER_LINEAR)
        d, r = depth_edges(np.ascontiguousarray(depth)), rgb_edges(rect)
        for ty in range(TILES[1]):
            for tx in range(TILES[0]):
                y0, y1, x0, x1 = ty * H // TILES[1], (ty + 1) * H // TILES[1], tx * W // TILES[0], (tx + 1) * W // TILES[0]
                y0, y1, x0, x1 = max(y0, SEARCH), min(y1, H - SEARCH), max(x0, SEARCH), min(x1, W - SEARCH)
                mass = float(d[y0:y1, x0:x1].sum())
                if mass < 60:
                    continue
                surface = correlations(d, r, y0, y1, x0, x1)
                total += surface
                key = ((x0 + x1) / 2, (y0 + y1) / 2)
                surfaces[key] = surfaces.get(key, 0) + surface
                masses[key] = masses.get(key, 0) + mass
        if example is None or d.sum() > example[2].sum():
            example = (rect, depth, d, stamp)
    tiles = []
    for key, surface in surfaces.items():
        dx, dy, interior = subpixel(surface)
        if interior:
            tiles.append((*key, dx, dy, masses[key]))
    if not tiles:
        return dict(verdict="N/A", why="no depth edges in view")
    gx, gy, interior = subpixel(total)
    t = np.array(tiles)
    magnitude = np.hypot(t[:, 2], t[:, 3])
    order = np.argsort(magnitude)
    weights = t[order, 4] / t[:, 4].sum()
    tile_median = float(magnitude[order][np.searchsorted(np.cumsum(weights), 0.5)])
    result = dict(images_bag=images_bag.name, depth_bag=depth_bag.name, native_replay=native, frames=len(picked),
                  tiles=len(t), global_shift_px=[round(gx, 2), round(gy, 2)], global_shift_interior=interior,
                  tile_median_px=round(tile_median, 2), rgb_model=rgb_info.distortion_model, rgb_D=list(np.round(D, 5)),
                  rgb_frame=rgb_info.header.frame_id, depth_frame=depth_info.header.frame_id,
                  K_rgb=[round(v, 3) for v in K_rgb[[0, 1, 0, 1], [0, 1, 2, 2]]], K_depth=[round(v, 3) for v in K_depth[[0, 1, 0, 1], [0, 1, 2, 2]]])
    checks = dict(global_shift=ins.grade(np.hypot(gx, gy), *LIMITS["global_px"]) if interior else "FAIL",
                  tile_shifts=ins.grade(tile_median, *LIMITS["tile_median_px"]),
                  same_frame="OK" if rgb_info.header.frame_id == depth_info.header.frame_id else "FAIL")
    result.update(checks=checks, verdict=ins.worst(checks.values()), tile_field=t.round(2).tolist())
    return result, example


def plot(plt, result, example, mission, folder):
    rect, depth, d, _ = example
    fig = plt.figure(figsize=(13.5, 9.6))
    ins.header(fig, "ZED depth on its RGB image (published CameraInfo)",
               f"{ins.mission_name(mission)} · {ins.mission_prefix(mission)} · RGB {result['rgb_frame']} ({result['rgb_model']}, "
               f"{len(result['rgb_D'])} terms) rectified into the depth geometry · {result['frames']} frames", result["verdict"])
    ax = fig.add_axes([0.02, 0.36, 0.62, 0.55])
    view = cv2.cvtColor(cv2.cvtColor(rect, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2RGB)
    mask = d > 0.25
    view[mask] = (np.array([235, 70, 52]) * 0.85 + view[mask] * 0.15).astype(np.uint8)
    ax.imshow(view)
    ax.set_axis_off()
    ax.set_title("depth discontinuities (red) on the rectified RGB", fontsize=9.5)
    ys, xs = np.nonzero(mask)
    if len(xs):  # zoom where the depth edges are densest
        cx, cy = int(np.median(xs)), int(np.median(ys))
        x0, y0 = int(np.clip(cx - 240, 0, view.shape[1] - 480)), int(np.clip(cy - 150, 0, view.shape[0] - 300))
        zoom = fig.add_axes([0.66, 0.53, 0.32, 0.38])
        zoom.imshow(cv2.resize(view[y0:y0 + 300, x0:x0 + 480], None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
        zoom.set_axis_off()
        zoom.set_title("zoom (2x, nearest neighbour)", fontsize=9.5)
        ax.add_patch(plt.Rectangle((x0, y0), 480, 300, fill=False, edgecolor=ins.SERIES[0], lw=1.2))
    field = fig.add_axes([0.06, 0.07, 0.5, 0.24])
    t = np.array(result["tile_field"])
    arrows = field.quiver(t[:, 0], t[:, 1], t[:, 2], t[:, 3], angles="xy", scale_units="xy", scale=1 / 25,
                          color=ins.SERIES[0], width=0.004)
    field.quiverkey(arrows, 0.9, -0.08, 2, "2 px", labelpos="E", fontproperties=dict(size=7.5))
    field.set_xticks(np.linspace(0, rect.shape[1], TILES[0] + 1)); field.set_yticks(np.linspace(0, rect.shape[0], TILES[1] + 1))
    field.set_xticklabels([]); field.set_yticklabels([]); field.tick_params(length=0)
    field.set_xlim(0, rect.shape[1]); field.set_ylim(rect.shape[0], 0); field.set_aspect("equal")
    field.set_title("shift RGB→depth edges per tile, all frames (arrows ×25)", fontsize=9.5, loc="left")
    field.tick_params(labelsize=7)
    text = (f"global shift: {result['global_shift_px'][0]:+.2f}, {result['global_shift_px'][1]:+.2f} px\n"
            f"tile median |shift|: {result['tile_median_px']:.2f} px ({result['tiles']} tiles)\n"
            f"RGB K fx,fy,cx,cy: {result['K_rgb']}\ndepth K: {result['K_depth']}\n"
            f"frames: RGB {result['rgb_frame']}, depth {result['depth_frame']}")
    fig.text(0.62, 0.3, text, fontsize=8.5, color=ins.INK_2, va="top", linespacing=1.5)
    y = 0.08
    for key, value in result["checks"].items():
        ins.chip(fig, 0.62, y + 0.06 * list(result["checks"]).index(key), value, text=f"{key} {value}", size=7.5, ha="left", va="bottom")
    ins.footer(fig, "zed_depth_alignment.py")
    return ins.save(fig, folder / "zed_depth_alignment.png")


def main():
    mission = Path(MISSION_DATA)
    folder = mission / OUT
    folder.mkdir(parents=True, exist_ok=True)
    analysed = analyse(mission)
    if analysed is None or isinstance(analysed, dict):
        report = dict(check="zed_depth_alignment", mission=ins.mission_name(mission), verdict="N/A",
                      why=(analysed or {}).get("why", "no ZED images/depth"), figures=[])
        ins.write_report(folder, "zed_depth_alignment", report)
        print("ZED depth alignment: N/A")
        return 0
    result, example = analysed
    plt = ins.style()
    figure = plot(plt, result, example, mission, folder)
    report = dict(check="zed_depth_alignment", mission=ins.mission_name(mission), prefix=ins.mission_prefix(mission),
                  limits=LIMITS, figures=[figure.name], **result)
    ins.write_report(folder, "zed_depth_alignment", report)
    print(f"ZED depth alignment: {result['verdict']} global {result['global_shift_px']} px, tile median {result['tile_median_px']} px")
    return 1 if result["verdict"] == "FAIL" else 0


if __name__ == "__main__":
    sys.exit(main())
