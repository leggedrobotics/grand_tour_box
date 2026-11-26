#!/usr/bin/env python3
"""Ledger stage "overview": result visualizations of the finished working copy, written to <mission>/overview/.

  GNSS map        <prefix>_gps_map_tc.html (folium; map tiles load when it is opened) and <prefix>_tc.gpx, from the IE
                  TC solution (cpt7/gpx_converter_automated.py, offline: no sheet, no geocoding)
  preview video   <prefix>_preview_video.mp4 + poster PNG: HDR cameras, leg odometry, Livox and Hesai
                  (box_converter/youtube/preview_video.py, the GrandTour YouTube preview)
  Alphasense + GT <prefix>_alphasense_gt.mp4 + poster PNG: the five Alphasense cameras and the ground-truth path
                  (box_converter/youtube/alphasense_gt_video.py)

Videos cover the mission registry's cut (box_auto/cfg/missions.yaml), else the whole recording. Missing inputs leave
an item out with the reason; a failing item makes the stage WARNING. Nothing here blocks processing.

The items run side by side, each in its own process (each video is a serial matplotlib frame loop on one core); every
item writes only its own files (own staging folder, own .partial.mp4), so the outputs are those of a run one after
another. Their log lines carry the item's name. dubendorf_1 (2026-11-11, same machine and load): 745 s one after
another, 348 s side by side; the videos, posters, GPX and overview.json byte-identical, the map HTML apart from folium's
random element ids.
Each video is also drawn in VIDEO_PARTS parts side by side (box_auto/utils/overview_video.render_in_parts: contiguous
runs of frames into lossless files, joined in order through the same encoder, so the same frames and poster): its
matplotlib frame loop was the whole stage's length (dubendorf_3: preview 703 s, Alphasense 570 s).
"""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins
from box_auto.utils.stage_status import run_stage

BOX_UTILS = Path(__file__).resolve().parents[5]
YOUTUBE = BOX_UTILS / "box_converter/youtube"
GNSS = Path(__file__).resolve().parents[1] / "cpt7/gpx_converter_automated.py"
OUT = "overview"
VIDEO_PARTS = max(1, min(8, (os.cpu_count() or 2) // 4))
FPS = "10"  # the video scripts' default


def in_parts(script, mission, output):
    """The command drawing one video script's frames in parts side by side and joining them into output."""
    return [sys.executable, "-m", "box_auto.utils.overview_video", "--parts", str(VIDEO_PARTS), "--fps", FPS,
            "--output", str(output), "--", sys.executable, str(script), "--mission-data", str(mission), "--fps", FPS]


def items(mission):
    """(name, title, needs, command, outputs) per visualization; needs: patterns that must each match one file."""
    prefix = ins.mission_prefix(mission)
    folder = mission / OUT
    return [
        ("gnss_map", "GNSS map (IE TC)", [("*_cpt7_ie_tc.bag", "*_cpt7_ie_tc_stepfixed.bag")],
         [sys.executable, str(GNSS), "--mission-data", str(mission), "--output-dir", "{staging}"],
         [f"{prefix}_gps_map_tc.html", f"{prefix}_tc.gpx"]),
        ("preview_video", "Preview video (HDR, leg odometry, lidars)", [("*_jetson_hdr_front_anon.bag", "*_jetson_hdr_left_anon.bag",
                                                                         "*_nuc_hesai_ready.bag")],
         in_parts(YOUTUBE / "preview_video.py", mission, folder / f"{prefix}_preview_video.mp4"),
         [f"{prefix}_preview_video.mp4", f"{prefix}_preview_video.png"]),
        ("alphasense_gt", "Alphasense cameras and the ground truth", [("*_nuc_alphasense_anon.bag",)],
         in_parts(YOUTUBE / "alphasense_gt_video.py", mission, folder / f"{prefix}_alphasense_gt.mp4"),
         [f"{prefix}_alphasense_gt.mp4", f"{prefix}_alphasense_gt.png"]),
    ]


def prefix_lines(name, stream):
    """Copy an item's output into the stage log line by line, each line marked with the item's name."""
    for line in iter(stream.readline, b""):
        sys.stdout.write(f"[{name}] " + line.decode(errors="replace").rstrip("\r\n") + "\n")
        sys.stdout.flush()
    stream.close()


def main():
    mission = Path(MISSION_DATA)
    folder = mission / OUT

    def operation(report):
        folder.mkdir(exist_ok=True)
        results, running = {}, []
        planned = items(mission)
        for name, title, needs, command, outputs in planned:
            try:
                missing = [patterns[0] for patterns in needs if not any(ins.find(mission, p, required=False) for p in patterns)]
            except SystemExit as ambiguous:  # e.g. two files for one input: this item is not made, the others are
                results[name] = dict(item=name, title=title, status="FAIL", why=str(ambiguous), outputs=[])
                report.warning(f"{name} not made: {ambiguous}")
                continue
            if missing:
                results[name] = dict(item=name, title=title, status="N/A", why="no " + ", ".join(missing), outputs=[])
                report.info(f"{name}: not made (no {', '.join(missing)})")
                continue
            # The GNSS map refuses to overwrite: it writes into a fresh staging folder, published after it succeeds.
            staging = folder / f".{name}.staging"
            shutil.rmtree(staging, ignore_errors=True)
            staging.mkdir()
            report.info(f"Running {name}")
            process = subprocess.Popen([part.replace("{staging}", str(staging)) for part in command], env=dict(os.environ),
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            relay = threading.Thread(target=prefix_lines, args=(name, process.stdout), daemon=True)
            relay.start()
            running.append((name, process, relay, staging))
        try:
            codes = {}
            for name, process, relay, staging in running:
                codes[name] = process.wait()
                relay.join()
        finally:
            for _, process, _, _ in running:  # stopped stage: stop the items too
                if process.poll() is None:
                    process.kill()
                    process.wait()
        for name, title, needs, command, outputs in planned:
            if name in results:
                continue
            staging = folder / f".{name}.staging"
            code = codes[name]
            for path in staging.iterdir():
                os.replace(path, folder / path.name)
            staging.rmdir()
            written = [folder / output for output in outputs if (folder / output).is_file()]
            status = "OK" if code == 0 and len(written) == len(outputs) else "FAIL"
            results[name] = dict(item=name, title=title, status=status, outputs=[p.name for p in written],
                                 why="" if status == "OK" else f"exit {code}; wrote {len(written)} of {len(outputs)} files")
            for path in written:
                report.output(path)
            if status == "FAIL":
                report.warning(f"{name} failed: {results[name]['why']} (see the stage log)")
        path = folder / "overview.json"
        path.write_text(json.dumps(dict(mission=ins.mission_name(mission), prefix=ins.mission_prefix(mission),
                                        items=[results[name] for name, *_ in planned]), indent=1) + "\n")
        report.output(path)

    return run_stage("overview", operation)


if __name__ == "__main__":
    sys.exit(main())
