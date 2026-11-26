"""Constant time offset of an IMU's stamps against a reference IMU (the CPT7 from its receiver log), from the gyro.

Same method as the inspection's IMU check (imu_frames.lag_seconds: magnitude first, then the fitted axes), on a 1 kHz
grid, after a zero-phase 0.2-25 Hz band-pass of both gyros (a zero-phase filter shifts no lag). The band limit is
needed: the STIM and ADIS carry vibration above the CPT7's 50 Hz Nyquist that its 100 Hz samples cannot represent, and
in a broadband correlation it pulls the peak (dubendorf_1: ADIS vs CPT7 -1.06 ms broadband, -1.27..-1.36 ms in every
band below 40 Hz). 100 Hz itself resolves far below a sample: the 201 Hz ADIS cut to 100 Hz moves the STIM-ADIS lag by
<= 0.06 ms. The value is the whole-recording estimate; sub-bands must agree with each other (frequency-dependent delay)
and 30 s windows with motion must agree with it (a slip or drift inside the recording shows there). Used to build the
STIM time table for recorded missions (scripts/calibration/stim_time_offset.py) and, for a recording the table does
not list, by update_imu_intrinsics.py on the working copy.
"""
import numpy as np
from scipy.signal import butter, sosfiltfilt

from box_auto.utils.imu_frames import fit_rotation, lag_seconds, resample

RATE, WINDOW, STEP = 1000.0, 30.0, 15.0  # Hz, s, s
MOVING = 0.03  # rad/s: std of the reference gyro below this is standing still (no lag information)
BAND, SUB_BANDS = (0.2, 25.0), ((0.2, 3.0), (3.0, 10.0), (10.0, 25.0))  # Hz; 25 Hz < Nyquist of a 100 Hz reference
LIMITS = dict(windows=6, spread_ms=0.5, correlation=0.8, whole_vs_median_ms=0.3, bands_ms=0.15)


# STIM slips before a recording started leave every stamp 2 ms early per slip. Against the ADIS (also our driver, also
# on the Jetson) the STIM sits at STIM_ADIS_BASE_MS + 2 ms * slips: -1.353 ms with sd 0.004 ms over 56 recordings. The
# base is the two IMUs' own delays (STIM gyro 2.2 ms at its 262 Hz filter, TS1665; ADIS ~3.3 ms from DEC_RATE 9,
# ADIS16475 datasheet), not an error, and stays in the data; only the slips are removed.
STIM_ADIS_BASE_MS, SAMPLE_MS, SLIP_TOLERANCE_MS = -1.353, 2.0, 0.3


def slips_before_start(adis_t, adis_gyro, stim_t, stim_gyro):
    """{slips, residual_ms, stim_vs_adis, ok, why}: whole sample periods the STIM stamps are early from slips before the
    recording started, from the STIM-ADIS lag (after the slips during the recording are undone)."""
    result = measure(adis_t, adis_gyro, stim_t, stim_gyro)
    if not result["ok"]:
        return dict(ok=False, why=result["why"], stim_vs_adis=result)
    slips = int(round((STIM_ADIS_BASE_MS - result["lag_ms"]) / SAMPLE_MS))
    residual = result["lag_ms"] - (STIM_ADIS_BASE_MS - SAMPLE_MS * slips)
    ok = slips >= 0 and abs(residual) <= SLIP_TOLERANCE_MS
    return dict(ok=ok, slips=slips, residual_ms=round(residual, 3), stim_vs_adis=result,
                why="" if ok else f"STIM-ADIS {result['lag_ms']:+.3f} ms is not -1.353 ms + 2 ms per slip (residual {residual:+.3f} ms)")


def band(values, low, high):
    return sosfiltfilt(butter(4, (low, high), btype="bandpass", fs=RATE, output="sos"), values, axis=0)


def measure(ref_t, ref_gyro, t, gyro):
    """{lag_ms, windows_median_ms, spread_ms, windows, correlation, ok, why}: lag of the second IMU's stamps over the
    whole recording (positive = late; add -lag to correct them), and the median and p10-p90 spread of the windows."""
    start, end = max(ref_t[0], t[0]) + 1.0, min(ref_t[-1], t[-1]) - 1.0
    if end - start < 2 * WINDOW:
        return dict(ok=False, why=f"only {max(end - start, 0):.0f} s of overlap")
    grid = np.arange(start, end, 1.0 / RATE)
    ref, own = resample(ref_t, ref_gyro, grid), resample(t, gyro, grid)
    magnitude = lambda values: np.linalg.norm(values, axis=1)[:, None]
    lag, _ = lag_seconds(magnitude(ref), magnitude(own), rate=RATE)  # rotation-free first guess
    rotation = fit_rotation(ref, resample(t, gyro, grid + lag))
    raw_ref, raw_aligned = ref, own @ rotation
    ref, aligned = band(raw_ref, *BAND), band(raw_aligned, *BAND)
    whole, correlation = lag_seconds(ref, aligned, rate=RATE)
    bands = [1e3 * lag_seconds(band(raw_ref, *b), band(raw_aligned, *b), rate=RATE)[0] for b in SUB_BANDS]
    windows = []
    for w0 in np.arange(grid[0], grid[-1] - WINDOW, STEP):
        part = (grid >= w0) & (grid < w0 + WINDOW)
        if np.linalg.norm(ref[part].std(0)) < MOVING:
            continue
        w_lag, w_corr = lag_seconds(ref[part], aligned[part], max_lag=0.05, rate=RATE)
        if w_corr > LIMITS["correlation"]:
            windows.append(1e3 * w_lag)
    result = dict(lag_ms=round(1e3 * whole, 3), correlation=round(correlation, 4), windows=len(windows),
                  bands_ms=[round(b, 3) for b in bands])
    if len(windows) < LIMITS["windows"]:
        return dict(result, ok=False, why=f"{len(windows)} windows with motion and correlation > {LIMITS['correlation']}")
    p10, median, p90 = np.percentile(windows, [10, 50, 90])
    result.update(windows_median_ms=round(float(median), 3), spread_ms=round(float(p90 - p10), 3))
    problems = []
    if result["spread_ms"] > LIMITS["spread_ms"]:
        problems.append(f"windows spread {result['spread_ms']:.2f} ms (a slip or drift inside the recording?)")
    if abs(result["windows_median_ms"] - result["lag_ms"]) > LIMITS["whole_vs_median_ms"]:
        problems.append(f"whole recording {result['lag_ms']:+.2f} ms vs window median {result['windows_median_ms']:+.2f} ms")
    if correlation < LIMITS["correlation"]:
        problems.append(f"correlation {correlation:.2f}")
    if np.ptp(bands) > LIMITS["bands_ms"]:
        problems.append(f"lag depends on frequency: {', '.join(f'{b:+.2f}' for b in bands)} ms in {SUB_BANDS} Hz")
    return dict(result, ok=not problems, why="; ".join(problems))
