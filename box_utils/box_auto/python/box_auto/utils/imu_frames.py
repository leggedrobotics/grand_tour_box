"""Which frame an IMU's data is in, from the data itself: its gyro fitted to a reference IMU through the static TF.

Shared by the IMU intrinsics stage (to express the ZED IMU in its release frame whatever SDK coordinate system the
recorder used) and the IMU inspection. Gyro vectors are resampled on a common grid; the time lag comes first from the
gyro magnitude (independent of any rotation), then the rotation by Kabsch, then the lag again on the fitted axes.
"""
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

from box_auto.utils import inspection as ins
from box_auto.utils.release_camera import ZED_FRAMES

RATE = 200.0  # Hz
MATCH_DEG = 2.0  # data axes within this of a TF frame: the data is in that frame


def read_imu(path, topic):
    t, gyro, acc, frame = [], [], [], ""
    with rosbag.Bag(str(path)) as bag:
        for _, m, _ in bag.read_messages(topics=[topic]):
            t.append(m.header.stamp.to_sec())
            gyro.append([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
            acc.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
            frame = m.header.frame_id
    t, gyro, acc = np.array(t), np.array(gyro).reshape(-1, 3), np.array(acc).reshape(-1, 3)
    order = np.argsort(t, kind="stable")
    t, gyro, acc = t[order], gyro[order], acc[order]
    keep = np.concatenate([[True], np.diff(t) > 0]) if len(t) else np.zeros(0, bool)
    return t[keep], gyro[keep], acc[keep], frame


def resample(t, values, grid):
    return np.column_stack([np.interp(grid, t, values[:, k]) for k in range(values.shape[1])])


def lag_seconds(reference, signal, max_lag=0.25, rate=RATE):
    """Shift L (s) with signal(t) = reference(t - L): positive = these stamps are late. Returns (L, correlation)."""
    reference, signal = reference - reference.mean(0), signal - signal.mean(0)
    n, m = len(reference), int(max_lag * rate)
    size = 1 << int(np.ceil(np.log2(2 * n)))
    total = sum(np.fft.irfft(np.fft.rfft(signal[:, k], size) * np.conj(np.fft.rfft(reference[:, k], size)), size)
                for k in range(reference.shape[1]))
    values = np.r_[total[-m:], total[:m + 1]]
    i = int(np.argmax(values))
    delta = 0.0
    if 0 < i < len(values) - 1:
        a, b, c = values[i - 1], values[i], values[i + 1]
        delta = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0.0
    norm = np.sqrt(np.sum(signal ** 2) * np.sum(reference ** 2))
    return (i - m + delta) / rate, float(values[i] / norm) if norm else 0.0


def fit_rotation(reference, signal):
    """Rotation R (signal frame <- reference frame) with signal ~ R reference (Kabsch)."""
    U, _, Vt = np.linalg.svd(signal.T @ reference)
    return U @ np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))]) @ Vt


def angle(a, b):
    return float(np.degrees(Rotation.from_matrix(a.T @ b).magnitude()))


def tree_with_zed_aliases(paths):
    """The static TF of the given bags plus the release's Rz(pi) aliases of the native ZED optical frames."""
    tree = ins.StaticTree(paths)
    for native, public in ZED_FRAMES.items():
        if public in tree and native not in tree:
            tree.add(native, public, np.diag([-1.0, -1.0, 1.0, 1.0]))
    return tree


def fit_axes(t, gyro, t_ref, gyro_ref_base):
    """Data axes of an IMU against reference gyro expressed in base: (R data<-base, lag s, correlation, grid mask)."""
    lo, hi = max(t[0], t_ref[0]) + 1.0, min(t[-1], t_ref[-1]) - 1.0
    if hi - lo < 30:
        raise ValueError("Less than 30 s of overlap with the reference IMU")
    grid = np.arange(lo, hi, 1.0 / RATE)
    reference = resample(t_ref, gyro_ref_base, grid)
    own = resample(t, gyro, grid)
    magnitude = lambda values: np.linalg.norm(values, axis=1)[:, None]
    lag, _ = lag_seconds(magnitude(reference), magnitude(own))
    fitted = fit_rotation(reference, resample(t, gyro, grid + lag))
    lag, correlation = lag_seconds(reference, own @ fitted)
    return fitted, lag, correlation


def matching_frame(tree, fitted, candidates=None):
    """(frame, angle deg) of the TF frame whose orientation (frame <- base) is nearest to the fitted data axes."""
    best = (None, 180.0)
    for frame in sorted(candidates or tree.frames):
        try:
            value = angle(tree.transform(frame, "base")[:3, :3], fitted)
        except KeyError:
            continue
        if value < best[1]:
            best = (frame, value)
    return best
