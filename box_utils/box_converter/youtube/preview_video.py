#!/usr/bin/env python3
"""Mission preview video (the GrandTour YouTube preview): the three anonymized HDR cameras on top, the leg odometry
path and the Livox and Hesai clouds (top view, coloured by height) below, one frame every --step seconds of the mission.

The interval is the mission's cut in the mission registry (box_auto/cfg/missions.yaml), else the inputs' overlap;
nothing is read from the Google sheet. Writes <mission>/overview/<prefix>_preview_video.mp4 and a poster PNG (four
moments of the video) unless --output names another mp4.
"""
import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.gridspec as gridspec  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import Normalize  # noqa: E402
import numpy as np  # noqa: E402

from box_auto.utils import MISSION_DATA  # noqa: E402
from box_auto.utils import inspection as ins  # noqa: E402
from box_auto.utils.overview_video import HELD_BACK, PartOut, Stream, VideoOut, held_messages, part_frames, cloud_xyz, decode, figure_rgb, interval  # noqa: E402

CAMERAS = (("Left", "*_jetson_hdr_left_anon.bag", "/gt_box/hdr_left/image_raw/compressed"),
           ("Front", "*_jetson_hdr_front_anon.bag", "/gt_box/hdr_front/image_raw/compressed"),
           ("Right", "*_jetson_hdr_right_anon.bag", "/gt_box/hdr_right/image_raw/compressed"))
LIVOX = ("*_nuc_livox_ready.bag", "/gt_box/livox/lidar")
HESAI = ("*_nuc_hesai_ready.bag", "/gt_box/hesai/points")
LEG_ODOMETRY = ("*_lpc_state_estimator.bag", "/state_estimator/pose_in_odom")
PANEL, WHITE, TEXT = "#dde9eb", "white", "#757575"
RANGE, HEIGHTS = 40, (-5, 5)  # m around the Hesai; colour scale of the heights


def panel(ax, title, limits=None):
    ax.set_title(title, fontsize=18, color="#5e5e5e")
    ax.set_facecolor(PANEL)
    ax.grid(True, linestyle="-", color=WHITE, alpha=1.0)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_visible(False)
    if limits:
        ax.set_xlim(*limits[0])
        ax.set_ylim(*limits[1])
    ax.set_xlabel("X (m)", color=TEXT)
    ax.set_ylabel("Y (m)", color=TEXT)
    ax.tick_params(colors=TEXT)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--mission-data", type=Path, default=Path(MISSION_DATA))
    parser.add_argument("--output", type=Path, help="mp4 path (default <mission>/overview/<prefix>_preview_video.mp4)")
    parser.add_argument("--step", type=float, default=0.5, help="mission seconds between frames")
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--part", type=int, help="draw only this part of the frames (0-based) into --output, lossless "
                        "(overview_video.render_in_parts joins the parts)")
    parser.add_argument("--parts", type=int, default=1)
    args = parser.parse_args(argv)
    mission = args.mission_data
    output = args.output or mission / "overview" / f"{ins.mission_prefix(mission)}_preview_video.mp4"

    cameras = [(title, ins.find(mission, pattern, required=False), topic) for title, pattern, topic in CAMERAS]
    livox, hesai = ins.find(mission, LIVOX[0], required=False), ins.find(mission, HESAI[0], required=False)
    legs = ins.find(mission, LEG_ODOMETRY[0], required=False)
    inputs = [path for path in [bag for _, bag, _ in cameras] + [livox, hesai] if path]
    if not inputs:
        raise SystemExit("No HDR or lidar inputs for the preview")
    start, stop, source = interval(mission, inputs)
    times = np.arange(start, stop, args.step)
    print(f"Preview {output.name}: {len(times)} frames, {stop - start:.0f} s of the mission ({source})")

    odometry = ins.read_odometry(legs, LEG_ODOMETRY[1]) if legs else None
    if odometry is not None:
        path, _ = odometry.at(times)
        path = path - path[0]
        middle = (path[:, :2].min(0) + path[:, :2].max(0)) / 2
        half = 0.55 * max(np.ptp(path[:, 0]), np.ptp(path[:, 1]), 5.0)  # square, 10 % margin
        path_limits = tuple((m - half, m + half) for m in middle)
    tf_bags = [path for path in (ins.find(mission, "*_tf_minimal.bag", required=False),
                                 ins.find(mission, "*_tf_model.bag", required=False)) if path]
    livox_in_hesai = ins.StaticTree(tf_bags).transform("hesai_lidar", "livox_lidar") if livox and hesai and tf_bags else None

    frames = part_frames(len(times), args.part, args.parts) if args.part is not None else range(len(times))
    begin = times[max(0, frames.start - HELD_BACK)] if len(frames) else start  # a part reads from its look-back on
    streams = [Stream(bag, topic, begin) for _, bag, topic in cameras]
    clouds = [Stream(livox, LIVOX[1], begin), Stream(hesai, HESAI[1], begin)]

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 12, "text.color": TEXT, "figure.facecolor": "white"})
    fig = plt.figure(figsize=(19.2, 10.8), dpi=100)
    grid = gridspec.GridSpec(3, 3, height_ratios=[1, 0.8, 0.2], wspace=0.02, hspace=0.1, left=0.03, right=0.97, top=0.97,
                             bottom=0.03)
    images = []
    for column, (title, bag, _) in enumerate(cameras):
        ax = fig.add_subplot(grid[0, column])
        ax.set_title(title + " Image", fontsize=18, color="#5e5e5e")
        ax.axis("off")
        images.append(ax.imshow(np.full((640, 960, 3), 235, np.uint8)))
        if bag is None:
            ax.text(0.5, 0.5, "not recorded", transform=ax.transAxes, ha="center", va="center", fontsize=16, color=TEXT)
    bottom = gridspec.GridSpecFromSubplotSpec(1, 3, subplot_spec=grid[1, :], wspace=0.25)
    ax_path, ax_livox, ax_hesai = (fig.add_subplot(bottom[k]) for k in range(3))
    norm = Normalize(*HEIGHTS)
    panel(ax_path, "Leg Odometry", path_limits if odometry is not None else None)
    ax_path.set_aspect("equal", adjustable="box")
    trail = ax_path.scatter([], [], c=[], cmap="plasma", norm=norm, s=20.0, zorder=3)
    if odometry is None:
        ax_path.text(0.5, 0.5, "no leg odometry\n(box-only recording)", transform=ax_path.transAxes, ha="center", va="center")
    scatters = []
    for ax, title in ((ax_livox, "Livox Pointcloud"), (ax_hesai, "Hesai Pointcloud")):
        panel(ax, title, ((-RANGE, RANGE), (-RANGE, RANGE)))
        ax.set_xticks(np.arange(-RANGE, RANGE + 1, 10))
        ax.set_yticks(np.arange(-RANGE, RANGE + 1, 10))
        scatters.append(ax.scatter([], [], c=[], cmap="plasma", norm=norm, s=0.3, zorder=3))
    bar = fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap="plasma"), cax=fig.add_axes([0.2, 0.06, 0.6, 0.006]),
                       orientation="horizontal")
    bar.outline.set_visible(False)
    bar.set_label("Heights (m)", fontsize=10)
    clock = fig.text(0.96, 0.05, "", ha="right", va="bottom", fontsize=16, color="#4a4a4a",
                     bbox=dict(boxstyle="round,pad=0.6", edgecolor="none", facecolor=PANEL, alpha=0.7))

    def show(image, picture):
        image.set_data(picture)
        image.set_extent((-0.5, picture.shape[1] - 0.5, picture.shape[0] - 0.5, -0.5))

    if len(frames) and frames.start:  # the images a run from the first frame would hold here
        for image, message in zip(images, held_messages(streams, times, frames.start)):
            picture = decode(message, reduce=2) if message is not None else None
            if picture is not None:
                show(image, picture)
    video = PartOut(output, args.fps, (1920, 1080)) if args.part is not None else VideoOut(output, args.fps, (1920, 1080), len(times))
    try:
        for i in frames:
            t = times[i]
            for image, stream in zip(images, streams):
                message = stream.at(t)
                if message is not None:
                    picture = decode(message, reduce=2)
                    if picture is not None:
                        show(image, picture)
            for k, (scatter, stream) in enumerate(zip(scatters, clouds)):
                message = stream.at(t)
                if message is None:
                    scatter.set_offsets(np.empty((0, 2)))
                    continue
                points = cloud_xyz(message)
                if k == 0 and livox_in_hesai is not None:
                    points = ins.apply(livox_in_hesai, points)
                scatter.set_offsets(points[:, :2])
                scatter.set_array(points[:, 2])
            if odometry is not None:
                trail.set_offsets(path[: i + 1, :2])
                trail.set_array(path[: i + 1, 2])
            clock.set_text(f"{t - start:.2f} s")
            video.write(figure_rgb(fig))
            if i % 100 == 0:
                print(f"{i}/{len(times)}", flush=True)
    finally:
        for stream in streams + clouds:
            stream.close()
    path_out, poster = video.close()
    print(f"Wrote {path_out} ({video.codec}, {video.count} frames)" + (f" and {poster.name}" if poster else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
