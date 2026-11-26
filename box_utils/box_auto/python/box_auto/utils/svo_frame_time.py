"""ZED SVO2 frame times against the SDK time of the IMU sample attached to each frame (used by the ZED replay stage and
the RAW checks): a healthy file keeps their difference constant; a few SDK 5.0.5 files wrote frames at a wrong rate."""
import base64
from importlib.util import find_spec
import json
from pathlib import Path
import struct


BROKEN_SPREAD_NS = 100_000_000
BROKEN_DRIFT_NS = 1_000_000  # per frame; the broken files drift ~3 ms per frame (71 ms frame times, ~68 ms capture)


DRIFT_SPAN = 50  # frames: longer than the attached IMU sample's 2.5 ms quantisation can bias
SVO_IMU_HZ = 350  # The SDK records its IMU at ~400 Hz into the SVO2; some ETNA files hold far less.


def frame_drift(rows):
    """Per-frame change of (frame time - attached IMU time), the median over DRIFT_SPAN-frame spans: ~0 in a healthy
    file (jitter, an occasional step where the SDK re-mapped its IMU clock affects only the spans across it), a
    steady few ms where the frame times run at a wrong rate."""
    lead = [frame - imu for frame, imu in rows]
    span = min(DRIFT_SPAN, len(lead) - 1)
    steps = sorted((lead[k + span] - lead[k]) / span for k in range(len(lead) - span))
    return steps[len(steps) // 2]


def frame_time_consistency(path):
    """SVO2 frame times (MCAP log time: what an SDK replay stamps its images with) against the SDK time of the IMU
    sample attached to each frame (integrated_sensors record, uint64 at byte 16 of its decoded data). Their
    difference is a constant in a healthy file. A few SDK 5.0.5 files wrote frames 71 ms apart, trailing the
    capture by a growing amount; there a replay must take each frame's attached IMU time."""
    if find_spec('mcap') is None:
        return dict(status='WARN', message='mcap is unavailable in this runtime; SVO2 frame times unverified')
    from mcap.reader import make_reader

    rows, imu_records = [], 0
    try:
        with Path(path).open('rb') as stream:
            for _, channel, message in make_reader(stream).iter_messages():
                if channel.topic.endswith('/integrated_sensors'):
                    data = base64.b64decode(json.loads(message.data)['data'])
                    rows.append((message.log_time, struct.unpack_from('<Q', data, 16)[0]))
                elif channel.topic.endswith('/sensors'):
                    imu_records += 1
    except Exception as error:  # an unreadable file is reported, not a crash of the whole check
        return dict(status='WARN', message=f'SVO2 frame times unverified: the file cannot be read as MCAP ({type(error).__name__})')
    if len(rows) < 10:
        return dict(status='INFO', message='No per-frame IMU records in the SVO2; frame times not compared', imu_records=imu_records)
    rows.sort()
    lead = sorted(frame - imu for frame, imu in rows)
    median = lead[len(lead) // 2]
    spread = sorted(abs(value - median) for value in lead)[int(0.99 * (len(lead) - 1))]
    intervals = sorted(b[0] - a[0] for a, b in zip(rows, rows[1:]))
    drift = frame_drift(rows)
    imu_span = (max(imu for _, imu in rows) - min(imu for _, imu in rows)) / 1e9
    evidence = dict(frames=len(rows), frame_interval_ms=intervals[len(intervals) // 2] / 1e6, drift_per_frame_ms=drift / 1e6,
                    frame_minus_imu_s=median / 1e9, spread_p99_ms=spread / 1e6, growth_s=(lead[-1] - lead[0]) / 1e9,
                    imu_records=imu_records, imu_rate_hz=imu_records / imu_span if imu_span > 0 else None)
    if spread >= BROKEN_SPREAD_NS and abs(drift) < BROKEN_DRIFT_NS:
        return dict(status='WARN', message=(
            f'{len(rows):,} frames; frame time minus attached IMU time steps by up to {evidence["growth_s"]:.2f} s without a '
            f'steady drift: the SDK re-mapped its IMU clock, the frames themselves are consistent'), **evidence)
    if spread >= BROKEN_SPREAD_NS:
        return dict(status='FAIL', message=(
            f'frame times are not the capture times: they trail it by a growing amount ({evidence["growth_s"]:.1f} s over the '
            f'recording; frames {evidence["frame_interval_ms"]:.1f} ms apart). A replay must place each frame at its attached '
            f'IMU time (zed2i.py --video-time)'), **evidence)
    return dict(status='PASS', message=(f'{len(rows):,} frames; frame time minus attached IMU time is constant '
                                        f'({evidence["frame_minus_imu_s"]:+.3f} s, p99 spread {evidence["spread_p99_ms"]:.1f} ms)'),
                **evidence)
