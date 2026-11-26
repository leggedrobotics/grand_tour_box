#!/usr/bin/env python3
"""Inspection: how good is the INS (Inertial Explorer tightly coupled CPT7) solution, in a few averages.

From the IE TC odometry (*_cpt7_ie_tc.bag, its per-epoch covariance): mean and 95th percentile of the 3D position
standard deviation and of the heading standard deviation, and the share of epochs worse than 10 cm. From the IE
statistics (*_cpt7_ie_tc_statistics.json, when the IE run wrote one): the share of Q1/Q2 epochs and the forward/reverse
separation RMS. Figure inspection/ins/ins_quality.png; numbers in ins_quality.json.
"""
from pathlib import Path
import json
import re
import sys

import numpy as np
import rosbag

from box_auto.utils import MISSION_DATA
from box_auto.utils import inspection as ins

TOPIC = "/boxi/inertial_explorer/tc/odometry"
LIMITS = dict(position_mean_m=(0.05, 0.30), heading_p95_deg=(0.5, 2.0), q12_pct=(90.0, 50.0), fwd_rev_rms_m=(0.05, 0.20))
OUT = "inspection/ins"


def number(text):
    match = re.search(r"[-+]?\d+(\.\d+)?", text or "")
    return float(match.group()) if match else float("nan")


def analyse(mission):
    bag = ins.find(mission, "*_cpt7_ie_tc.bag", "*_cpt7_ie_tc_stepfixed.bag", required=False)
    if bag is None:
        return dict(verdict="N/A", why="no IE TC solution (*_cpt7_ie_tc.bag)")
    t, position, attitude = [], [], []
    with rosbag.Bag(str(bag)) as source:
        for _, m, _ in source.read_messages(topics=[TOPIC]):
            c = np.asarray(m.pose.covariance)
            t.append(m.header.stamp.to_sec())
            position.append(np.sqrt(np.maximum(c[[0, 7, 14]], 0)))
            attitude.append(np.degrees(np.sqrt(np.maximum(c[[21, 28, 35]], 0))))
    if not t:
        return dict(verdict="N/A", why=f"{bag.name} holds no {TOPIC}")
    t, position, attitude = np.array(t), np.array(position), np.array(attitude)
    position_3d = np.linalg.norm(position, axis=1)
    result = dict(bag=bag.name, epochs=len(t), position_mean_m=float(position_3d.mean()), position_p95_m=float(np.percentile(position_3d, 95)),
                  position_over_10cm_pct=float(100 * np.mean(position_3d > 0.10)), heading_mean_deg=float(attitude[:, 2].mean()),
                  heading_p95_deg=float(np.percentile(attitude[:, 2], 95)), roll_pitch_mean_deg=float(attitude[:, :2].mean()))
    checks = dict(position=ins.grade(result["position_mean_m"], *LIMITS["position_mean_m"]),
                  heading=ins.grade(result["heading_p95_deg"], *LIMITS["heading_p95_deg"]))
    statistics = ins.find(mission, "*_cpt7_ie_tc_statistics.json", "*cpt7_ie_tc_statistics.json", required=False)
    if statistics is not None:
        stats = json.loads(statistics.read_text())
        q12 = number(stats.get("Q 1")) + number(stats.get("Q 2"))
        fwd_rev = max(number(stats.get(axis)) for axis in ("East", "North", "Height"))
        result.update(statistics=statistics.name, q12_pct=q12, fwd_rev_rms_m=fwd_rev)
        checks["Q1+Q2"] = "OK" if q12 >= LIMITS["q12_pct"][0] else "CHECK" if q12 >= LIMITS["q12_pct"][1] else "FAIL"
        checks["fwd/rev"] = ins.grade(fwd_rev, *LIMITS["fwd_rev_rms_m"])
    result.update(checks=checks, verdict=ins.worst(checks.values()), limits=LIMITS,
                  why="; ".join(f"{k} {v}" for k, v in checks.items() if v in ("CHECK", "FAIL")))
    return result, (t - t[0], position, attitude)


def plot(result, series, mission, folder):
    plt = ins.style()
    t, position, attitude = series
    fig = plt.figure(figsize=(13.5, 6.4))
    ins.header(fig, "INS quality (IE tightly coupled)", f"{ins.mission_name(mission)} · {ins.mission_prefix(mission)} · "
               f"{result['epochs']} epochs · own uncertainty of the solution", result["verdict"])
    for row, (values, labels, unit, title) in enumerate(((position * 100, ("east", "north", "up"), "cm", "position standard deviation"),
                                                         (attitude, ("roll", "pitch", "heading"), "°", "attitude standard deviation"))):
        ax = fig.add_axes([0.06, 0.52 - 0.42 * row, 0.62, 0.32])
        for k in range(3):
            ax.plot(t, values[:, k], color=ins.SERIES[k], label=labels[k])
        ax.set_title(title)
        ax.set_ylabel(unit)
        ax.legend(loc="upper right", ncol=3)
        if row == 1:
            ax.set_xlabel("time since start (s)")
    lines = [f"3D position std: mean {100 * result['position_mean_m']:.1f} cm, p95 {100 * result['position_p95_m']:.1f} cm",
             f"epochs worse than 10 cm: {result['position_over_10cm_pct']:.1f} %",
             f"heading std: mean {result['heading_mean_deg']:.3f}°, p95 {result['heading_p95_deg']:.3f}°",
             f"roll/pitch std: mean {result['roll_pitch_mean_deg']:.3f}°"]
    if "q12_pct" in result:
        lines += [f"IE quality Q1+Q2: {result['q12_pct']:.1f} %", f"forward/reverse RMS: {100 * result['fwd_rev_rms_m']:.1f} cm (max axis)"]
    fig.text(0.72, 0.84, "\n".join(lines), fontsize=9, color=ins.INK_2, va="top", linespacing=1.7)
    for k, (key, value) in enumerate(result["checks"].items()):
        ins.chip(fig, 0.72, 0.36 - 0.06 * k, value, text=f"{key} {value}", size=8, ha="left", va="bottom")
    ins.footer(fig, "ins_quality.py")
    return ins.save(fig, folder / "ins_quality.png")


def main():
    mission = Path(MISSION_DATA)
    folder = mission / OUT
    folder.mkdir(parents=True, exist_ok=True)
    data = analyse(mission)
    if isinstance(data, dict):
        ins.write_report(folder, "ins_quality", dict(check="ins_quality", mission=ins.mission_name(mission), **data, figures=[]))
        print(f"INS quality: {data['verdict']} ({data['why']})")
        return 0
    result, series = data
    figure = plot(result, series, mission, folder)
    ins.write_report(folder, "ins_quality", dict(check="ins_quality", mission=ins.mission_name(mission), **result, figures=[figure.name]))
    print(f"INS quality: {result['verdict']} position mean {100 * result['position_mean_m']:.1f} cm, heading p95 {result['heading_p95_deg']:.2f}°"
          + (f", Q1+Q2 {result['q12_pct']:.0f} %" if "q12_pct" in result else ""))
    return 1 if result["verdict"] == "FAIL" else 0


if __name__ == "__main__":
    sys.exit(main())
