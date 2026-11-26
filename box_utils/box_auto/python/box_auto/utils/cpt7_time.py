"""Resolve CPT7 receiver time against the *recorded* mission clock.

PTP clock synchronization, GPS/UTC conversion, and message delivery latency are
different quantities. Never fit a millisecond IMU motion lag into this mapping.
TIME validity and its UTC calendar establish the outdoor convention. For older
indoor recordings, allow only the observed whole-second SETAPPROXTIME sign error
(+36 s relative to GPS-18), corroborated by both TIME and CORRIMU live headers.
That restores the mission timeline; it cannot establish absolute indoor UTC.

https://docs.novatel.com/OEM7/Content/Logs/TIME.htm
https://docs.novatel.com/OEM7/Content/Commands/SETAPPROXTIME.htm
"""

from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re

import numpy as np
import rosbag

from box_auto.utils.atomic_file import atomic_output

GPS_EPOCH = 315964800
DEFAULT_GPS_TO_UTC = -18
TIME_TOPIC = "/gt_box/cpt7/time"
CORRIMU_TOPIC = "/gt_box/cpt7/corrimu"
RAW_IMU_TOPIC = "/gt_box/cpt7/imu/data_raw"
# Bounds on publication minus acquisition/reference time, NOT a correction to
# apply. TIME/CORRIMU can arrive ~250 ms late indoors. More ambiguous recordings
# need review instead of rounding an arbitrary delivery delay to a clock offset.
MIN_DELAY = -0.005
MAX_DELAY = 0.450


@dataclass(frozen=True)
class CPT7TimeConvention:
    gps_to_mission_seconds: float
    source: str
    absolute_utc_verified: bool
    evidence: dict

    def write_report(self, path):
        with atomic_output(path) as temporary:
            temporary.write_text(json.dumps(asdict(self), indent=2, allow_nan=False) + "\n")


def find_reference_bags(root):
    """Select one original merged bag OR its original splits, never derivatives."""
    pattern = re.compile(r"(.+)_nuc_cpt7(?:_(\d+))?\.bag$")
    matches = [(p, pattern.fullmatch(p.name)) for p in sorted(Path(root).glob("*.bag"))]
    matches = [(p, m) for p, m in matches if m]
    if not matches:
        raise ValueError(
            "No original *_nuc_cpt7[_{part}].bag clock reference; supply --reference-bag "
            "or an independently verified --utc-offset"
        )
    if len({m[1] for _, m in matches}) != 1 or (len(matches) > 1 and any(m[2] is None for _, m in matches)):
        raise ValueError("Ambiguous CPT7 references: select one mission's merged bag or its splits")
    return [p for p, _ in matches]


def receiver_seconds(header):
    week, milliseconds = header.gps_week_number, header.gps_week_milliseconds
    if not 0 <= week <= 9999 or not 0 <= milliseconds < 604800000:
        raise ValueError("Invalid recorded CPT7 GPS week/milliseconds")
    return GPS_EPOCH + week * 604800 + milliseconds / 1000.0


def _check_delays(values, correction, label):
    delays = np.asarray(values, dtype=float) - correction
    if not np.isfinite(delays).all() or np.any(delays < MIN_DELAY) or np.any(delays > MAX_DELAY):
        raise ValueError(
            f"{label}: receiver/host clock relation is inconsistent or delivery is ambiguous; "
            "a single automatic CPT7 offset is unsafe (clock transitions require review)"
        )
    return {
        "count": len(delays),
        "min_s": float(delays.min()),
        "median_s": float(np.median(delays)),
        "max_s": float(delays.max()),
    }


def resolve_time_convention(bags=(), *, utc_offset=None):
    """Resolve once per mission; reject missing, conflicting or changing evidence.

    An explicit offset is an expert override, not an assertion of valid UTC.
    Automatic decisions use every recorded TIME/CORRIMU message. In particular,
    UTC INVALID does not by itself imply +36: correctly initialized indoor
    recordings continue to use GPS-18, just like outdoor recordings.

    A TIME message whose receiver clock model is not (yet) valid, while the
    receiver converges after start-up or briefly loses lock, does not decide the
    convention: the valid messages do, and they must agree. Without any valid
    message (a receiver that never locks) the same host alignment as indoors
    applies. Every message, valid or not, must still fit the chosen offset within
    the delivery bounds. Recordings whose clock is valid throughout, and indoor
    recordings, resolve exactly as before.
    """
    if utc_offset is not None:
        value = float(utc_offset)
        if not math.isfinite(value) or not -86400 < value < 86400:
            raise ValueError("UTC offset must be finite and within one day")
        return CPT7TimeConvention(value, "explicit_override", False, {})
    bags = [Path(p) for p in bags]
    if not bags or len(set(p.resolve() for p in bags)) != len(bags):
        raise ValueError("Automatic CPT7 conversion requires distinct original reference bags")
    times, corr, valid_offsets, gps_stamps, unlocked = [], [], [], [], []
    statuses = {}
    for path in bags:
        with rosbag.Bag(str(path)) as bag:
            for topic, message, _ in bag.read_messages(topics=[TIME_TOPIC, CORRIMU_TOPIC]):
                gps = receiver_seconds(message.nov_header)
                host = message.header.stamp.to_sec()
                if not math.isfinite(host) or host <= GPS_EPOCH:
                    raise ValueError("CPT7 reference has an invalid live ROS timestamp")
                if topic == CORRIMU_TOPIC:
                    corr.append(host - gps)
                    continue
                gps_stamps.append(gps)
                times.append(host - gps)
                key = f"utc={message.utc_status},gps={message.nov_header.time_status}"
                statuses[key] = statuses.get(key, 0) + 1
                if message.utc_status == 1:
                    # TIME: UTC = GPS reference - receiver offset + UTC offset.
                    # Do not use invalid calendar fields or a receiver in the
                    # middle of a leap second as ordinary POSIX time.
                    if message.utc_msec >= 60000:
                        raise ValueError("CPT7 TIME clock model invalid or leap second in progress")
                    if message.clock_status != 0:
                        # Clock model not (yet) valid: its offset fields do not decide the convention, but the
                        # message stays in the host relation checked below.
                        unlocked.append(gps)
                        continue
                    correction = message.utc_offset - message.offset
                    if not math.isfinite(correction) or abs(correction - round(correction)) > 0.001:
                        raise ValueError("CPT7 TIME requires a non-integral clock model; review before export")
                    calendar = datetime(
                        message.utc_year,
                        message.utc_month,
                        message.utc_day,
                        message.utc_hour,
                        message.utc_min,
                        tzinfo=timezone.utc,
                    ).timestamp()
                    calendar += message.utc_msec / 1000.0
                    if abs(gps + correction - calendar) > 0.002:
                        raise ValueError("CPT7 TIME UTC calendar disagrees with its GPS/UTC fields")
                    valid_offsets.append(round(correction))
                elif message.utc_status != 0 or message.nov_header.time_status != 60:
                    raise ValueError("CPT7 TIME is neither valid UTC nor the supported APPROXIMATE indoor state")
    if len(times) < 10 or len(corr) < 100 or max(gps_stamps, default=0) - min(gps_stamps, default=0) < 5:
        raise ValueError("Insufficient recorded TIME/CORRIMU evidence for automatic CPT7 conversion")
    if valid_offsets:
        if len(set(valid_offsets)) != 1:
            raise ValueError("GPS/UTC convention changes within this recording")
        correction = valid_offsets[0]
        source = "receiver_valid_utc_after_convergence" if unlocked else "receiver_valid_utc"
    else:
        # Correct only this diagnosed historical whole-second error. Rounding
        # arbitrary offsets (especially +/-37 s) could conceal PTP time-scale
        # mistakes or transport delays. No subsecond latency is subtracted.
        candidates = [
            c
            for c in (DEFAULT_GPS_TO_UTC, DEFAULT_GPS_TO_UTC + 36)
            if MIN_DELAY <= np.median(times) - c <= MAX_DELAY and MIN_DELAY <= np.median(corr) - c <= MAX_DELAY
        ]
        if len(candidates) != 1:
            raise ValueError("Unsupported/ambiguous indoor CPT7 clock relation; verify --utc-offset explicitly")
        correction = candidates[0]
        # A receiver that knows UTC but never locks its clock model is aligned like an indoor one.
        source = "unlocked_receiver_aligned_to_recorded_host" if unlocked else "approximate_receiver_aligned_to_recorded_host"
    evidence = {
        "reference_bags": [str(p.resolve()) for p in bags],
        "time_status_counts": statuses,
        "gps_reference_unix_range": [min(gps_stamps), max(gps_stamps)],
        "time_publication_delay": _check_delays(times, correction, "TIME"),
        "corrimu_publication_delay": _check_delays(corr, correction, "CORRIMU"),
        "additional_seconds_vs_gps_minus18": correction - DEFAULT_GPS_TO_UTC,
        "note": "Whole-second convention only; hardware/transport/filter latency is retained. "
        "Indoor alignment to recorded host time does not establish absolute UTC.",
    }
    if unlocked:
        evidence["time_messages_with_unlocked_clock"] = {
            "count": len(unlocked),
            "of": len(times),
            "gps_range": [min(unlocked), max(unlocked)],
            "note": "Receiver clock model not valid (converging, iterating or briefly lost); not used to decide the "
            "convention, but checked against it.",
        }
    return CPT7TimeConvention(float(correction), source, len(valid_offsets) == len(times), evidence)


def validate_raw_imu_reference(parser, bags):
    """Prove that the ASCII belongs to these bags using identical six-axis samples.

    This also checks the chosen offset independently of TIME log delivery. Never
    shift an unrelated ASCII merely because it was placed in the same directory.
    Ambiguous duplicate payloads are excluded instead of picking an occurrence.
    """
    samples = np.column_stack(
        (parser.x_gyro, -parser.minusy_gyro, parser.z_gyro, parser.x_accel, -parser.minusy_accel, parser.z_accel)
    )
    index = {}
    for i, row in enumerate(samples):
        key = tuple(row)
        index[key] = i if key not in index else None
    matched = {}
    for path in bags:
        with rosbag.Bag(str(path)) as bag:
            for _, msg, _ in bag.read_messages(topics=[RAW_IMU_TOPIC]):
                w, a = msg.angular_velocity, msg.linear_acceleration
                i = index.get((w.x, w.y, w.z, a.x, a.y, a.z))
                if i is not None:
                    if i in matched:
                        raise ValueError("Duplicate live RAWIMU sample in CPT7 references")
                    matched[i] = msg.header.stamp.to_sec() - parser.ros_times[i].to_sec()
    if len(matched) < 100 or len(matched) < 0.9 * len(samples):
        raise ValueError("ASCII/reference bags need 100 unique identical CPT7 IMU samples and 90% coverage")
    first, last = min(matched), max(matched)
    if (parser.ros_times[first] - parser.ros_times[0]).to_sec() > 5 or (
        parser.ros_times[-1] - parser.ros_times[last]
    ).to_sec() > 5:
        raise ValueError("CPT7 references do not cover the ASCII recording; split or select matching inputs")
    delays = _check_delays(list(matched.values()), 0, "Identical RAWIMUSX/live samples")
    return {
        "identical_six_axis_samples": len(matched),
        "ascii_samples": len(samples),
        "publication_minus_acquisition": delays,
    }
