"""White balance of the Alphasense colour cameras, taken from the HDR cameras that look the same way.

The Alphasense driver delivers debayered frames without white balance (a green cast). The HDR cameras run their own
colour pipeline and see nearly the same view: front centre / front, left / left and right / right have optical axes
10-14 deg apart and 3-4 cm between them. Fixed pixel correspondences come from a rotation-only mapping between the two
fisheye (equidistant) models; parallax is negligible beyond about 1 m. Every few seconds a frame pair (nearest stamps)
is compared: per corresponding point the chromaticity log(R/G), log(B/G) in both cameras, and the median difference
over points that are well exposed in both is that moment's log gain for R and B. G keeps gain 1, so the Alphasense
exposure and brightness stay as recorded. The gains are smoothed with a running median (they follow a change of light,
into a tunnel or a building, but never jump between frames) and applied to every frame.

A camera without a usable HDR partner at some time takes the other cameras' gains then (one illuminant, same sensor
model), else its own mission median, else grey world over the mission.
"""
import cv2
import numpy as np

# Alphasense colour camera -> (its frame, the HDR camera looking the same way)
PAIRS = {1: ("alphasense_front_center", "front"), 4: ("alphasense_left", "left"), 5: ("alphasense_right", "right")}
WELL_EXPOSED = (12, 243)  # 8-bit range in which no channel is clipped or lost in noise
MAX_LOG_GAIN = np.log(3.0)  # a frame pair asking for more than x3 on a channel saw no common scene (e.g. a blank frame)
MIN_POINTS = 150  # usable correspondences for one frame pair
SCALE = 4  # sample from images reduced 4x (area average): noise and small misalignment average out


class Camera:
    """Equidistant camera model of a sensor_msgs/CameraInfo (K, D, size)."""

    def __init__(self, info):
        self.K = np.array(info.K, dtype=float).reshape(3, 3)
        self.D = np.array(info.D[:4], dtype=float).reshape(4, 1)
        self.size = (info.width, info.height)
        if info.distortion_model != "equidistant":
            raise ValueError(f"Expected an equidistant camera model, got {info.distortion_model}")


def correspondences(alphasense, hdr, rotation, step=16):
    """(hdr pixels, alphasense pixels) N x 2 seeing the same direction; rotation maps HDR coordinates into Alphasense."""
    width, height = hdr.size
    u, v = np.meshgrid(np.arange(step / 2, width, step), np.arange(step / 2, height, step))
    pixels = np.column_stack([u.ravel(), v.ravel()]).astype(np.float64)
    rays = cv2.fisheye.undistortPoints(pixels.reshape(-1, 1, 2), hdr.K, hdr.D).reshape(-1, 2)
    rays = np.column_stack([rays, np.ones(len(rays))]) @ np.asarray(rotation, dtype=float).T
    front = rays[:, 2] > 0.2
    projected, _ = cv2.fisheye.projectPoints(rays[front].reshape(-1, 1, 3), np.zeros(3), np.zeros(3), alphasense.K, alphasense.D)
    projected = projected.reshape(-1, 2)
    inside = (projected[:, 0] >= 0) & (projected[:, 0] < alphasense.size[0] - 1) & \
             (projected[:, 1] >= 0) & (projected[:, 1] < alphasense.size[1] - 1)
    return pixels[front][inside], projected[inside]


def sample(image, pixels):
    """Colours (BGR, float) of the image reduced SCALE times, at full-resolution pixel positions."""
    small = cv2.resize(image, (image.shape[1] // SCALE, image.shape[0] // SCALE), interpolation=cv2.INTER_AREA)
    index = np.clip((pixels / SCALE).astype(int), 0, [small.shape[1] - 1, small.shape[0] - 1])
    return small[index[:, 1], index[:, 0]].astype(float)


def chroma(colours):
    """log(R/G), log(B/G) per BGR colour."""
    return np.column_stack([np.log(colours[:, 2] / colours[:, 1]), np.log(colours[:, 0] / colours[:, 1])])


def pair_log_gains(alphasense_image, hdr_image, hdr_pixels, alphasense_pixels):
    """(log gain R, log gain B, points used) that bring the Alphasense chromaticity onto the HDR's, or None."""
    ours, theirs = sample(alphasense_image, alphasense_pixels), sample(hdr_image, hdr_pixels)
    low, high = WELL_EXPOSED
    usable = ((ours > low) & (ours < high)).all(1) & ((theirs > low) & (theirs < high)).all(1)
    if usable.sum() < MIN_POINTS:
        return None
    difference = np.median(chroma(theirs[usable]) - chroma(ours[usable]), axis=0)
    if np.abs(difference).max() > MAX_LOG_GAIN:
        return None
    return float(difference[0]), float(difference[1]), int(usable.sum())


def chroma_error(alphasense_image, hdr_image, hdr_pixels, alphasense_pixels):
    """Median chromaticity distance (log units, ~fraction) between the two cameras over well-exposed points, or None."""
    ours, theirs = sample(alphasense_image, alphasense_pixels), sample(hdr_image, hdr_pixels)
    low, high = WELL_EXPOSED
    usable = ((ours > low) & (ours < high)).all(1) & ((theirs > low) & (theirs < high)).all(1)
    if usable.sum() < MIN_POINTS:
        return None
    return float(np.median(np.linalg.norm(chroma(theirs[usable]) - chroma(ours[usable]), axis=1)))


def running_median(times, values, window):
    """values (N x k) smoothed with a running median of +-window/2 seconds."""
    times, values = np.asarray(times, dtype=float), np.asarray(values, dtype=float)
    out = np.empty_like(values)
    for i, t in enumerate(times):
        near = np.abs(times - t) <= window / 2
        out[i] = np.median(values[near], axis=0)
    return out


def gain_tracks(measurements, window=30.0):
    """{camera: (times, log gains N x 2)} from {camera: [(t, lgR, lgB, n)]}: each smoothed, gaps filled from the other
    cameras at the same times, an empty camera from the others' median. Returns also how each camera was filled."""
    tracks, sources = {}, {}
    for camera, rows in measurements.items():
        if len(rows) >= 3:
            rows = np.array(rows, dtype=float)
            tracks[camera] = (rows[:, 0], running_median(rows[:, 0], rows[:, 1:3], window))
            sources[camera] = f"HDR {PAIRS[camera][1]} ({len(rows)} frame pairs)"
    for camera in measurements:
        if camera not in tracks and tracks:
            times = np.unique(np.concatenate([t for t, _ in tracks.values()]))
            others = np.median([np.column_stack([np.interp(times, t, g[:, k]) for k in range(2)]) for t, g in tracks.values()], axis=0)
            tracks[camera] = (times, others)
            sources[camera] = "the other cameras' gains (its HDR partner gave no usable frames)"
    return tracks, sources


def gains_at(track, t):
    """BGR multipliers at time t (G = 1)."""
    times, log_gains = track
    lg_r, lg_b = np.interp(t, times, log_gains[:, 0]), np.interp(t, times, log_gains[:, 1])
    return np.array([np.exp(lg_b), 1.0, np.exp(lg_r)])


def grey_world_log_gains(images):
    """Fallback without any HDR reference: grey world over well-exposed pixels of the given frames."""
    total = np.zeros(3)
    for image in images:
        small = cv2.resize(image, (image.shape[1] // SCALE, image.shape[0] // SCALE), interpolation=cv2.INTER_AREA).reshape(-1, 3)
        low, high = WELL_EXPOSED
        total += small[((small > low) & (small < high)).all(1)].sum(0)
    return float(np.log(total[1] / total[2])), float(np.log(total[1] / total[0]))


def apply(image, gains):
    """The BGR image with per-channel gains (lookup tables; clipped at 255)."""
    channels = cv2.split(image)
    ramp = np.arange(256, dtype=float)
    return cv2.merge([cv2.LUT(channel, np.clip(ramp * gain + 0.5, 0, 255).astype(np.uint8)) for channel, gain in zip(channels, gains)])


ALPHASENSE_TOPIC = "/gt_box/alphasense_driver_node/cam{}/color/{}"
HDR_TOPIC = "/gt_box/hdr_{}/{}"


def estimate_from_bags(alphasense_bag, hdr_bags, tf_bag, every=2.0, skip=()):
    """Gain tracks for the colour cameras of one recording: alphasense_bag holds the driver's frames, hdr_bags maps
    front/left/right to the processed HDR bags (*_jetson_hdr_<camera>_encoding.bag), tf_bag the recorded /tf_static.
    skip: HDR cameras not to use (marked unusable). Returns (tracks, sources, report); the report has, per camera, the
    median colour distance to its HDR partner before and after (every 4th usable frame pair)."""
    import rosbag
    from box_auto.utils.inspection import StaticTree

    def decode(data):
        return cv2.imdecode(np.frombuffer(bytes(data), np.uint8), cv2.IMREAD_COLOR)

    frames, report = {n: [] for n in PAIRS}, {}
    with rosbag.Bag(str(alphasense_bag)) as bag:
        cameras = {n: Camera(next(bag.read_messages(topics=[ALPHASENSE_TOPIC.format(n, "camera_info")]))[1]) for n in PAIRS}
        topics = {ALPHASENSE_TOPIC.format(n, "image/compressed"): n for n in PAIRS}
        last = {n: -np.inf for n in PAIRS}
        for topic, message, _ in bag.read_messages(topics=list(topics)):
            n, t = topics[topic], message.header.stamp.to_sec()
            if t - last[n] >= every:
                frames[n].append((t, message.data))
                last[n] = t
    tree = StaticTree([tf_bag]) if tf_bag else None
    measurements, checks = {n: [] for n in PAIRS}, {}
    for n, (frame, side) in PAIRS.items():
        path = hdr_bags.get(side)
        if path is None or side in skip or tree is None:
            why = f"HDR {side} marked unusable" if side in skip else f"no HDR {side} bag" if path is None else "no recorded TF"
            report[f"cam{n}"] = dict(hdr=side, used=False, why=why)
            continue
        with rosbag.Bag(str(path)) as bag:
            hdr = Camera(next(bag.read_messages(topics=[HDR_TOPIC.format(side, "camera_info")]))[1])
            stamps, payloads = [], []
            for _, message, _ in bag.read_messages(topics=[HDR_TOPIC.format(side, "image_raw/compressed")]):
                stamps.append(message.header.stamp.to_sec())
                payloads.append(message.data)
        pixels = correspondences(cameras[n], hdr, tree.transform(frame, "hdr_" + side)[:3, :3])
        stamps, kept = np.array(stamps), []
        for t, data in frames[n]:
            k = int(np.argmin(np.abs(stamps - t))) if len(stamps) else -1
            if k < 0 or abs(stamps[k] - t) > 0.1:
                continue
            ours, theirs = decode(data), decode(payloads[k])
            result = pair_log_gains(ours, theirs, *pixels)
            if result:
                measurements[n].append((t,) + result)
                kept.append((t, ours, theirs))
        checks[n] = (pixels, kept[::4])
        report[f"cam{n}"] = dict(hdr=side, used=True, frame_pairs=len(frames[n]), usable_pairs=len(measurements[n]),
                                 correspondences=len(pixels[0]))
    tracks, sources = gain_tracks(measurements)
    if not tracks:  # no HDR reference at all: one grey-world gain per camera over the mission
        for n in PAIRS:
            log_gains = grey_world_log_gains([decode(data) for _, data in frames[n][:: max(1, len(frames[n]) // 60)]])
            times = np.array([frames[n][0][0], frames[n][-1][0]]) if frames[n] else np.array([0.0, 1.0])
            tracks[n] = (times, np.array([log_gains, log_gains]))
            sources[n] = "grey world over the mission (no usable HDR camera)"
    for n, (_, side) in PAIRS.items():
        entry = report.setdefault(f"cam{n}", dict(hdr=side, used=False))
        log_gains = tracks[n][1]
        entry.update(source=sources[n], gain_r_p5_p50_p95=np.round(np.exp(np.percentile(log_gains[:, 0], [5, 50, 95])), 3).tolist(),
                     gain_b_p5_p50_p95=np.round(np.exp(np.percentile(log_gains[:, 1], [5, 50, 95])), 3).tolist())
        pixels, kept = checks.get(n, (None, []))
        before = [chroma_error(ours, theirs, *pixels) for _, ours, theirs in kept]
        after = [chroma_error(apply(ours, gains_at(tracks[n], t)), theirs, *pixels) for t, ours, theirs in kept]
        if kept:
            entry.update(distance_to_hdr_before_pct=round(100 * float(np.median([e for e in before if e is not None])), 1),
                         distance_to_hdr_after_pct=round(100 * float(np.median([e for e in after if e is not None])), 1))
    return tracks, sources, report
