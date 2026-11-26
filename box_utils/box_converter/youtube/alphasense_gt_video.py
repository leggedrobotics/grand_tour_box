#!/usr/bin/env python3
"""Overview video: the five anonymized Alphasense cameras side by side with the ground-truth trajectory.

Cameras in their mounting layout (top: front left, front centre, front right; bottom: left, right) and, between the
bottom two, the ground truth from above: the Inertial Explorer tightly coupled solution (GNSS-INS), else the AP20 prism
in the total station's frame. The whole path in grey, the part walked so far in colour, the box's position and heading
now. One frame every --step seconds of the mission; the interval is the mission registry's cut, else the inputs'
overlap. Writes <mission>/overview/<prefix>_alphasense_gt.mp4 and a poster PNG unless --output names another mp4.
"""
import argparse
from pathlib import Path

import numpy as np

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins
from box_auto.utils.overview_video import HELD_BACK, PartOut, Stream, VideoOut, held_messages, part_frames, decode, figure_rgb, interval

ALPHASENSE = "*_nuc_alphasense_anon.bag"
TOPIC = "/gt_box/alphasense_driver_node/cam{}/color_corrected/image/compressed"
# (camera, label, axes [left, bottom, width, height] in figure fractions of 1920 x 1080)
LAYOUT = ((3, "front left", (0 / 3, 0.5, 1 / 3, 4 / 9)), (1, "front centre", (1 / 3, 0.5, 1 / 3, 4 / 9)),
          (2, "front right", (2 / 3, 0.5, 1 / 3, 4 / 9)), (4, "left", (0 / 3, 1 / 18, 1 / 3, 4 / 9)),
          (5, "right", (2 / 3, 1 / 18, 1 / 3, 4 / 9)))
IE_TC = (("*_cpt7_ie_tc.bag", "*_cpt7_ie_tc_stepfixed.bag"), "/boxi/inertial_explorer/tc/odometry")
AP20 = ("*_jetson_ap20_synced.bag", "/gt_box/ap20/prism_position")


def ground_truth(mission):
    """(trajectory, title) of the best ground truth in the working copy, or (None, why)."""
    bag = ins.find(mission, *IE_TC[0], required=False)
    if bag is not None:
        return ins.read_odometry(bag, IE_TC[1], with_sigma=True), "Ground truth · IE tightly coupled (GNSS-INS)"
    bag = ins.find(mission, AP20[0], required=False)
    prism = ins.read_points(bag, AP20[1]) if bag is not None else None
    if prism is not None:
        return prism, "Ground truth · AP20 prism (total station frame)"
    return None, "no ground truth in this recording (no IE TC solution, no AP20)"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--mission-data", type=Path, default=Path(MISSION_DATA))
    parser.add_argument("--alphasense-bag", type=Path, help=f"anonymized Alphasense bag (default the mission's {ALPHASENSE})")
    parser.add_argument("--output", type=Path, help="mp4 path (default <mission>/overview/<prefix>_alphasense_gt.mp4)")
    parser.add_argument("--step", type=float, default=0.5, help="mission seconds between frames")
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--part", type=int, help="draw only this part of the frames (0-based) into --output, lossless "
                        "(overview_video.render_in_parts joins the parts)")
    parser.add_argument("--parts", type=int, default=1)
    args = parser.parse_args(argv)
    mission = args.mission_data
    prefix = ins.mission_prefix(mission)
    output = args.output or mission / "overview" / f"{prefix}_alphasense_gt.mp4"
    images_bag = args.alphasense_bag or ins.find(mission, ALPHASENSE)  # never the un-anonymized images

    truth, title = ground_truth(mission)
    start, stop, source = interval(mission, [images_bag])
    if truth is not None:
        start, stop = max(start, truth.t[0]), min(stop, truth.t[-1])
    times = np.arange(start, stop, args.step)
    frames = part_frames(len(times), args.part, args.parts) if args.part is not None else range(len(times))
    begin = times[max(0, frames.start - HELD_BACK)] if len(frames) else start  # a part reads from its look-back on
    print(f"Alphasense + ground truth {output.name}: {len(times)} frames, {stop - start:.0f} s ({source})")

    plt = ins.style()
    fig = plt.figure(figsize=(19.2, 10.8), dpi=100)
    title_text = fig.text(0.008, 0.972, "Alphasense cameras and the ground truth", fontsize=16, fontweight="semibold", va="center")
    fig.canvas.draw()  # the subtitle starts after the title's measured width
    title_end = title_text.get_window_extent().transformed(fig.transFigure.inverted()).x1
    fig.text(title_end + 0.012, 0.972, f"{ins.mission_name(mission)} · {prefix} · anonymized; colour from the HDR cameras "
             "(front left/right are mono, as recorded)", fontsize=11, color=ins.INK_2, va="center")
    clock = fig.text(0.992, 0.972, "", fontsize=16, ha="right", va="center", color=ins.INK)
    fig.text(0.008, 0.025, f"one frame every {args.step:g} s of the mission, played at {args.fps:g} fps "
             f"({args.step * args.fps:g}× real time)", fontsize=10, color=ins.MUTED, va="center")
    streams, images = [], []
    for camera, label, box in LAYOUT:
        ax = fig.add_axes(box)
        ax.axis("off")
        images.append(ax.imshow(np.full((540, 720, 3), 235, np.uint8), aspect="auto"))
        ax.text(0.012, 0.975, f"cam{camera} · {label}", transform=ax.transAxes, va="top", fontsize=11, color="white",
                bbox=dict(boxstyle="square,pad=0.3", facecolor="black", edgecolor="none", alpha=0.65))
        streams.append(Stream(images_bag, TOPIC.format(camera), begin))

    ax = fig.add_axes([1 / 3 + 0.04, 1 / 18 + 0.06, 1 / 3 - 0.06, 4 / 9 - 0.10])
    ax.set_title(title, fontsize=11)
    if truth is not None:
        origin = truth.p[0]
        path = truth.p - origin
        ax.plot(path[:, 0], path[:, 1], color=ins.AXIS, lw=1.2)
        walked, = ax.plot([], [], color=ins.SERIES[0], lw=2.0)
        here, = ax.plot([], [], "o", color=ins.SERIES[1], ms=9, mec="white", mew=1.5, zorder=4)
        heading = ax.quiver([0], [0], [0], [0], color=ins.SERIES[1], angles="xy", scale_units="xy", scale=1, width=0.012,
                            zorder=5)
        ax.set_aspect("equal", adjustable="datalim")
        span = max(np.ptp(path[:, 0]), np.ptp(path[:, 1]), 5.0)
        ax.set_xlabel("east (m)" if truth.r is not None else "x (m)")
        ax.set_ylabel("north (m)" if truth.r is not None else "y (m)")
        positions, rotations = truth.at(times)
        positions = positions - origin
    else:
        ax.axis("off")
        ax.text(0.5, 0.5, title, transform=ax.transAxes, ha="center", va="center", color=ins.MUTED, wrap=True)
    note = fig.text(2 / 3 - 0.02, 1 / 18 + 0.075, "", fontsize=9, ha="right", color=ins.INK_2)

    if len(frames) and frames.start:  # the images a run from the first frame would hold here
        for image, message in zip(images, held_messages(streams, times, frames.start)):
            picture = decode(message, reduce=2) if message is not None else None
            if picture is not None:
                image.set_data(picture)
    video = PartOut(output, args.fps, (1920, 1080)) if args.part is not None else VideoOut(output, args.fps, (1920, 1080), len(times))
    try:
        for i in frames:
            t = times[i]
            for image, stream in zip(images, streams):
                message = stream.at(t)
                picture = decode(message, reduce=2) if message is not None else None
                if picture is not None:
                    image.set_data(picture)
            if truth is not None:
                walked.set_data(*positions[: i + 1, :2].T)
                here.set_data([positions[i, 0]], [positions[i, 1]])
                if rotations is not None:
                    direction = rotations[i].apply([1.0, 0.0, 0.0])[:2]
                    heading.set_offsets([positions[i, :2]])
                    heading.set_UVC(*(0.08 * span * direction / max(np.linalg.norm(direction), 1e-9)))
                    if truth.sigma is not None:
                        sigma = np.linalg.norm([np.interp(t, truth.t, truth.sigma[:, k]) for k in range(3)])
                        note.set_text(f"position σ {100 * sigma:.1f} cm")
            clock.set_text(f"{t - start:7.1f} s")
            video.write(figure_rgb(fig))
            if i % 100 == 0:
                print(f"{i}/{len(times)}", flush=True)
    finally:
        for stream in streams:
            stream.close()
    path_out, poster = video.close()
    print(f"Wrote {path_out} ({video.codec}, {video.count} frames)" + (f" and {poster.name}" if poster else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
