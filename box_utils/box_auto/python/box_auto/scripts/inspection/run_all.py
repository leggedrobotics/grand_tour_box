#!/usr/bin/env python3
"""Ledger stage "inspection": run every multi-modal check on the working copy and write an overview.

  imu_agreement.py         every IMU in the robot frame against the CPT7 (axes, scale, gravity, time lag)
  trajectory_agreement.py  IE TC against DLIO, the state estimator and the AP20 at the prism; static prism station check
  lidar_camera_overlay.py  Hesai, Livox and VLP-16 into every box camera (rotation and time offsets); lidars vs Hesai;
                           the robot's depth cameras on the Hesai's floor (roll, pitch, height)
  lidar_on_camera.py       examples for eyes: deskewed clouds at each image's own time on the HDR and front Alphasense
                           colour images (standing, walking, turning), full size in the explorer's Lidar on camera view
  zed_depth_alignment.py   ZED depth on its RGB image with the published CameraInfo (intrinsics, rotation, association)
  ins_quality.py           averages of the IE TC solution's own uncertainty and of the IE quality statistics
  radar_check.py           radar Doppler against the IE TC motion (time, rotation, scale); only with radar enabled

All checks run, except the radar check: it runs only when the working copy's postprocessing.yaml enables radar (the
explorer's opt-in Radar tick). A check that FAILs makes the stage WARNING (the mission needs review; processing outputs are
complete), a check that crashes is reported as a warning too. Figures: inspection/<check>/ and
inspection/inspection_overview.png; numbers: inspection/inspection.json.
The checks run side by side, each in its own process (each reads only the working copy and writes only its own folder,
none reads another's results), so the stage takes as long as its longest check instead of their sum; their log lines
carry the check's name. The overview and inspection.json list them in the order above, as before.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import traceback

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins
from box_auto.utils.dataset_settings import load_dataset_settings, resolve_dataset_config
from box_auto.utils.stage_status import run_stage

sys.path.insert(0, str(Path(__file__).resolve().parent))
import imu_agreement  # noqa: E402
import ins_quality  # noqa: E402
import lidar_camera_overlay  # noqa: E402
import lidar_on_camera  # noqa: E402
import radar_check  # noqa: E402
import trajectory_agreement  # noqa: E402
import zed_depth_alignment  # noqa: E402

CHECKS = [  # name, title, module, report (relative to the mission)
    ("imus", "IMUs in the robot frame", imu_agreement, "inspection/imus/imu_agreement.json"),
    ("trajectories", "IE TC against DLIO, SE and AP20", trajectory_agreement, "inspection/trajectories/trajectory_agreement.json"),
    ("lidar_camera", "Lidars, cameras and depth cameras", lidar_camera_overlay, "inspection/lidar_camera/lidar_camera.json"),
    ("lidar_on_camera", "Lidar on camera examples (for eyes)", lidar_on_camera, "inspection/lidar_on_camera/lidar_on_camera.json"),
    ("zed_depth", "ZED depth on its RGB image", zed_depth_alignment, "inspection/zed_depth/zed_depth_alignment.json"),
    ("ins", "INS quality (IE TC)", ins_quality, "inspection/ins/ins_quality.json"),
]
RADAR = ("radar", "Radar Doppler against the motion", radar_check, "inspection/radar/radar_check.json")


HERE = Path(__file__).resolve().parent


class CheckCrashed(Exception):
    """A check's process ended with this exception (its traceback is in the log)."""

    def __init__(self, kind, message):
        super().__init__(message)
        self.kind = kind
# One check in its own process: its own argv (the checks parse none of run_all's), any exception (a missing input it
# exits on included) written to the crash file instead of being raised, as when run_all called it in-process.
CHECK_PROCESS = """
import json, sys, traceback
from pathlib import Path
sys.path.insert(0, sys.argv[1])
module, crash = sys.argv[2], Path(sys.argv[3])
sys.argv = [module + ".py"]
try:
    __import__(module).main()
except BaseException as error:
    if isinstance(error, KeyboardInterrupt):
        raise
    traceback.print_exc()
    crash.write_text(json.dumps(dict(type=type(error).__name__, message=str(error))))
    sys.exit(3)
"""


def prefix_lines(name, stream):
    """Copy a check's output into the stage log line by line, each line marked with the check's name."""
    for line in iter(stream.readline, b""):
        sys.stdout.write(f"[{name}] " + line.decode(errors="replace").rstrip("\r\n") + "\n")
        sys.stdout.flush()
    stream.close()


def run_checks(checks, folder):
    """Run every check in its own process at once; {name: None, or (type, message) of the exception it ended with}."""
    folder.mkdir(parents=True, exist_ok=True)
    running = []
    try:
        for name, _, module, _ in checks:
            crash = folder / f".{name}.crash.json"
            crash.unlink(missing_ok=True)
            process = subprocess.Popen([sys.executable, "-c", CHECK_PROCESS, str(HERE), module.__name__, str(crash)],
                                       env=dict(os.environ), stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            relay = threading.Thread(target=prefix_lines, args=(name, process.stdout), daemon=True)
            relay.start()
            running.append((name, process, relay, crash))
        outcome = {}
        for name, process, relay, crash in running:
            code = process.wait()
            relay.join()
            if crash.is_file():
                error = json.loads(crash.read_text())
                crash.unlink()
                outcome[name] = (error["type"], error["message"])
            else:
                outcome[name] = None if code in (0, 1) else ("ExitCode", f"ended with exit {code}")  # 1: its FAIL verdict
        return outcome
    finally:
        for _, process, _, _ in running:  # stopped stage: stop the checks too
            if process.poll() is None:
                process.kill()
                process.wait()


def findings(name, report):
    """Plain lines for the overview: what needs a look, per check."""
    if name == "imus":
        return [f"{r['imu']}: {r['why']}" for r in report.get("imus", []) if r["verdict"] in ("CHECK", "FAIL")]
    if name == "zed_depth":
        if report.get("verdict") in ("CHECK", "FAIL"):
            return [f"depth vs RGB edges: global shift {report.get('global_shift_px')} px, tile median {report.get('tile_median_px')} px "
                    f"(RGB {report.get('rgb_frame')}, depth {report.get('depth_frame')})"]
        return [report["why"]] if report.get("why") else []
    if name == "ins" and report.get("verdict") in ("CHECK", "FAIL"):
        return [f"3D position std mean {100 * report['position_mean_m']:.1f} cm, heading std p95 {report['heading_p95_deg']:.2f}°"
                + (f", Q1+Q2 {report['q12_pct']:.0f} %, forward/reverse {100 * report['fwd_rev_rms_m']:.1f} cm" if "q12_pct" in report else "")]
    if name == "radar" and report.get("verdict") in ("CHECK", "FAIL"):
        late = -report["time_offset_ms"]
        return [f"radar stamps {abs(late):.0f} ms {'after' if late > 0 else 'before'} the motion they measure (after the "
                "radar_time correction)"]
    if name in ("ins", "radar"):
        return [report["why"]] if report.get("why") else []
    if name == "lidar_on_camera":
        if report.get("why"):
            return [report["why"]]
        cameras = sorted({example["camera"] for example in report.get("examples", [])})
        return [f"for eyes: {len(report.get('examples', []))} examples on {len(cameras)} cameras ({', '.join(report.get('motions', []))}), "
                "full size in the explorer's Lidar on camera view"] + report.get("notes", [])
    if name == "trajectories":
        return [line for line in report.get("why", []) if line != "all sources agree"] + report.get("notes", [])
    lines, offsets = [], {}
    for row in report.get("cameras", []):
        for lidar, pair in row.get("lidars", {}).items():
            if "error" in pair:
                lines.append(f"{row['camera']} · {lidar}: {pair['error']}")
            for key, verdict in pair.get("checks", {}).items():
                if verdict in ("CHECK", "FAIL"):
                    value = pair[key + ("_ms" if key == "time" else "_deg")]
                    offsets.setdefault((lidar, key), []).append((row["camera"], value, verdict))
    for (lidar, key), items in sorted(offsets.items()):
        values = [v for _, v, _ in items]
        unit = " ms" if key == "time" else "°"
        span = f"{min(values):+.1f}{unit}" if len(values) == 1 else f"{min(values):+.1f} … {max(values):+.1f}{unit}"
        cameras = ", ".join(c.replace("alphasense_", "as_") for c, _, _ in items)
        lines.append(f"{lidar} {key} {span} in {len(items)} camera{'s' * (len(items) > 1)} ({cameras})")
    for row in report.get("cameras", []):
        if row.get("distortion") == "CHECK":
            lines.append(f"{row['camera']}: {row['distortion_why']}")
        if row.get("camera_info") == "CHECK":
            lines.append(f"{row['camera']}: camera_info P[3] = {row['camera_info_P3']:+.1f} with its own frame (box #1181)")
    for lidar, row in report.get("lidars_vs_hesai", {}).items():
        if row.get("verdict") in ("CHECK", "FAIL"):
            lines.append(f"{lidar} vs Hesai: {row.get('why')}")
    for camera, row in report.get("depth_vs_hesai", {}).items():
        if row.get("verdict") in ("CHECK", "FAIL"):
            lines.append(f"{camera} vs Hesai floor: {row.get('why')}")
    lines += [f"{lidar}: {why}" for lidar, why in report.get("lidars_skipped", {}).items()]
    return lines


def overview(results, mission, folder):
    plt = ins.style()
    shown = [r["lines"][:8] or (["nothing to review"] if r["verdict"] in ("OK", "N/A") else []) for r in results]
    height = 1.45 + sum(0.52 + 0.24 * (len(lines) + (len(r["lines"]) > 8)) for r, lines in zip(results, shown))
    fig = plt.figure(figsize=(13.5, height))
    verdict = ins.worst(r["verdict"] for r in results)
    ins.header(fig, "Inspection overview", f"{ins.mission_name(mission)} · {ins.mission_prefix(mission)} · multi-modal checks of the working copy", verdict)
    y = height - 0.95
    for result, lines in zip(results, shown):
        fig.text(0.012, y / height, result["title"], fontsize=11, fontweight="semibold", color=ins.INK, va="center")
        ins.chip(fig, 0.988, y / height, result["verdict"], size=8, ha="right", va="center")
        fig.text(0.42, y / height, "  ·  ".join(result["figures"][:4]) + (" …" if len(result["figures"]) > 4 else ""), fontsize=7,
                 color=ins.MUTED, va="center")
        y -= 0.3
        for line in lines:
            fig.text(0.025, y / height, "•  " + line, fontsize=8.2, color=ins.INK_2, va="center")
            y -= 0.24
        if len(result["lines"]) > 8:
            fig.text(0.025, y / height, f"   … {len(result['lines']) - 8} more in {result['report']}", fontsize=7.5, color=ins.MUTED, va="center")
            y -= 0.24
        y -= 0.22
    ins.footer(fig, "run_all.py")
    return ins.save(fig, folder / "inspection_overview.png")


def main():
    mission = Path(MISSION_DATA)
    folder = mission / "inspection"
    radar = load_dataset_settings(resolve_dataset_config(mission)).radar

    def operation(report):
        results = []
        report.info("Radar check " + ("included (postprocessing.yaml radar: true)" if radar else "excluded (radar not enabled)"))
        checks = CHECKS + [RADAR] * radar
        report.info("Running " + ", ".join(name for name, *_ in checks) + " side by side")
        outcome = run_checks(checks, folder)
        for name, title, module, relative in checks:
            try:
                if outcome[name] is not None:
                    raise RuntimeError(outcome[name][1]) if outcome[name][0] == "ExitCode" else CheckCrashed(*outcome[name])
                data = json.loads((mission / relative).read_text())
                figures = data.get("figures", [])
                result = dict(check=name, title=title, verdict=data.get("verdict", "N/A"), lines=findings(name, data),
                              figures=figures, report=relative)
                for figure in figures:
                    report.output(mission / Path(relative).parent / figure)
                report.output(mission / relative)
            except (Exception, SystemExit) as error:  # one broken check (or a missing input it exits on) must not hide the others
                kind = error.kind if isinstance(error, CheckCrashed) else type(error).__name__
                if not isinstance(error, CheckCrashed):
                    traceback.print_exc()
                result = dict(check=name, title=title, verdict="N/A", lines=[f"the check could not run: {kind}: {error}"],
                              figures=[], report=relative, crashed=True)
            results.append(result)
            if result.get("crashed"):  # no answer, not a finding
                report.warning(f"{name} could not run: " + result["lines"][0][len("the check could not run: "):])
            elif result["verdict"] == "FAIL":
                report.warning(f"{name} needs review: " + ("; ".join(result["lines"][:3]) or "see its figures"))
        report.output(overview(results, mission, folder))
        path = folder / "inspection.json"
        path.write_text(json.dumps(dict(mission=ins.mission_name(mission), prefix=ins.mission_prefix(mission), radar=radar,
                                        verdict=ins.worst(r["verdict"] for r in results), checks=results), indent=1) + "\n")
        report.output(path)

    return run_stage("inspection", operation)


if __name__ == "__main__":
    sys.exit(main())
