"""Shared pieces of the overview videos (box_converter/youtube): the mission interval, time-ordered bag streams,
point clouds and an mp4 writer that also keeps a poster (four moments of the video in one PNG for the explorer).

The interval is the mission registry's cut (box_auto/cfg/missions.yaml), else the given bags' common span. Frames are
taken every `step` seconds of the mission and played at `fps`, so step 0.5 s at 10 fps runs five times real time.
"""
from pathlib import Path

import cv2
import numpy as np
import rosbag
import rospy

from box_auto.utils import mission_registry

POINT_TYPES = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16, 5: np.int32, 6: np.uint32, 7: np.float32, 8: np.float64}


def interval(mission, bags):
    """(start, stop, source) in UNIX seconds: the registry cut where set, else the bags' overlap."""
    starts, stops = [], []
    for path in bags:
        with rosbag.Bag(str(path)) as bag:
            if bag.get_message_count():
                starts.append(bag.get_start_time())
                stops.append(bag.get_end_time())
    if not starts:
        raise SystemExit("No messages in " + ", ".join(Path(p).name for p in bags))
    key, entry = mission_registry.entry_for(mission)
    cut_start, cut_stop = mission_registry.cut(entry)
    start = cut_start if cut_start is not None else max(starts)
    stop = cut_stop if cut_stop is not None else min(stops)
    source = f"registry cut ({key})" if (cut_start, cut_stop) != (None, None) else "recording (registry cut not set)"
    if stop <= start:
        raise SystemExit(f"Empty interval {start:.1f}..{stop:.1f} ({source})")
    return start, stop, source


class Stream:
    """One topic of one bag, read once in time order; at(t) gives the message whose header stamp is nearest to t
    (within max_dt), for t increasing from call to call."""

    def __init__(self, path, topic, start=None, max_dt=0.15):
        self.path, self.topic, self.max_dt = path, topic, max_dt
        self.bag = rosbag.Bag(str(path)) if path else None
        start = None if start is None else rospy.Time.from_sec(max(0.0, start - 2.0))
        self.messages = self.bag.read_messages(topics=[topic], start_time=start) if self.bag else iter(())
        self.previous = self.next = None
        self._advance()

    def _advance(self):
        self.previous = self.next
        try:
            _, message, _ = next(self.messages)
            self.next = (message.header.stamp.to_sec(), message)
        except StopIteration:
            self.next = None

    def at(self, t):
        while self.next is not None and self.next[0] <= t:
            self._advance()
        best = min((item for item in (self.previous, self.next) if item is not None), key=lambda item: abs(item[0] - t),
                   default=None)
        return best[1] if best is not None and abs(best[0] - t) <= self.max_dt else None

    def close(self):
        if self.bag:
            self.bag.close()


def cloud_xyz(message):
    """N x 3 float points of a PointCloud2 (finite, not at the origin)."""
    fields = [f for f in message.fields if f.name in ("x", "y", "z")]
    dtype = np.dtype({"names": [f.name for f in fields], "formats": [POINT_TYPES[f.datatype] for f in fields],
                      "offsets": [f.offset for f in fields], "itemsize": message.point_step})
    data = np.frombuffer(message.data, dtype=dtype, count=message.width * message.height)
    points = np.column_stack([data["x"], data["y"], data["z"]]).astype(float)
    return points[np.isfinite(points).all(1) & (np.abs(points).sum(1) > 0)]


def decode(message, reduce=1):
    """RGB image of a CompressedImage; reduce 2 or 4 decodes at half or quarter size (faster)."""
    flag = {1: cv2.IMREAD_COLOR, 2: cv2.IMREAD_REDUCED_COLOR_2, 4: cv2.IMREAD_REDUCED_COLOR_4}[reduce]
    image = cv2.imdecode(np.frombuffer(message.data, np.uint8), flag)
    return None if image is None else cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


class VideoOut:
    """mp4 writer (H.264 where OpenCV's FFmpeg has it, else MPEG-4 part 2) that keeps four evenly spaced frames and
    writes them as one poster PNG next to the video."""

    def __init__(self, path, fps, size, frames):
        self.path, self.size = Path(path), size
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.partial = self.path.with_name("." + self.path.name + ".partial.mp4")
        for codec in ("avc1", "mp4v"):
            self.writer = cv2.VideoWriter(str(self.partial), cv2.VideoWriter_fourcc(*codec), fps, size)
            if self.writer.isOpened():
                self.codec = codec
                break
        else:
            raise RuntimeError("OpenCV cannot write mp4 here")
        self.keep = {int(round(k * (frames - 1) / 3)) for k in range(4)} if frames > 1 else {0}
        self.posters, self.count = [], 0

    def write(self, rgb):
        if rgb.shape[1::-1] != self.size:
            rgb = cv2.resize(rgb, self.size, interpolation=cv2.INTER_AREA)
        self.writer.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        if self.count in self.keep:
            self.posters.append(cv2.resize(rgb, (self.size[0] // 2, self.size[1] // 2), interpolation=cv2.INTER_AREA))
        self.count += 1

    def close(self):
        """Publish the video and its poster; returns (video, poster)."""
        self.writer.release()
        if not self.count:
            self.partial.unlink()
            raise SystemExit("No frames written")
        self.partial.replace(self.path)
        tiles = self.posters + [np.full_like(self.posters[0], 255)] * (4 - len(self.posters))
        poster = self.path.with_suffix(".png")
        cv2.imwrite(str(poster), cv2.cvtColor(np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:4])]), cv2.COLOR_RGB2BGR))
        return self.path, poster


def figure_rgb(fig):
    """The figure's current pixels as an RGB array (Agg canvas)."""
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()


# ------------------------------------------------------------------------------------------------ rendering in parts
# A video's frames are independent of each other except for the camera images a frame keeps from an earlier one (a
# stream with no image near a frame shows its last image). So a video can be drawn in parts side by side, each part a
# contiguous run of frames into a lossless file (FFV1), then joined in order through VideoOut: the same frames, the same
# encoder and the same poster as drawn one after another. Each part first looks back HELD_BACK frames to know the image
# each stream holds at its first frame (a stream silent for longer than that would start the part on its placeholder).
LOSSLESS = ("FFV1", ".mkv")
HELD_BACK = 60  # frames (30 s at the default 0.5 s step)


def part_frames(count, part, parts):
    """The frame indices of part `part` (0-based) of `parts`: contiguous, every frame in exactly one part."""
    if not 0 <= part < parts:
        raise ValueError(f"part {part} of {parts}")
    edges = np.linspace(0, count, parts + 1).round().astype(int)
    return range(edges[part], edges[part + 1])


def held_messages(streams, times, first):
    """Per stream, the message a run from frame 0 would hold at frame `first`: the last one found at the HELD_BACK frames
    before it (Stream.at), else None. The streams must start at or before times[first - HELD_BACK]."""
    held = [None] * len(streams)
    for t in times[max(0, first - HELD_BACK):first]:
        for k, stream in enumerate(streams):
            message = stream.at(t)
            if message is not None:
                held[k] = message
    return held


class PartOut:
    """Lossless writer of one part's frames (no poster)."""

    def __init__(self, path, fps, size):
        self.path, self.size, self.count, self.codec = Path(path), size, 0, LOSSLESS[0]
        self.writer = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*LOSSLESS[0]), fps, size)
        if not self.writer.isOpened():
            raise RuntimeError(f"OpenCV cannot write {LOSSLESS[0]} here")

    def write(self, rgb):
        if rgb.shape[1::-1] != self.size:
            rgb = cv2.resize(rgb, self.size, interpolation=cv2.INTER_AREA)
        self.writer.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        self.count += 1

    def close(self):
        """Finish the part; its frame count goes beside it (<part>.frames) for the join to check."""
        self.writer.release()  # a part may hold no frame (more parts than frames): the join reads none from it
        self.path.with_suffix(".frames").write_text(str(self.count))
        return self.path, None


def join_parts(output, fps, size, part_paths, counts):
    """Write the parts' frames, in order, through VideoOut into output (video + poster); returns VideoOut's result.
    counts: the frames each part wrote (checked against what is read back)."""
    video = VideoOut(output, fps, size, sum(counts))
    for path, expected in zip(part_paths, counts):
        if not expected:
            continue
        capture, read = cv2.VideoCapture(str(path)), 0
        try:
            while True:
                ok, bgr = capture.read()
                if not ok:
                    break
                video.write(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
                read += 1
        finally:
            capture.release()
        if read != expected:
            video.writer.release()
            video.partial.unlink(missing_ok=True)
            raise RuntimeError(f"{Path(path).name}: {read} frames read back, {expected} written")
    return video, video.close()


def render_in_parts(command, output, parts, fps=None):
    """Run command (a video script taking --output, --part, --parts) as `parts` processes side by side, each writing
    its part next to output, then join them into output. The parts' log lines are prefixed with their number. Returns
    0, or the first failing part's exit code."""
    import subprocess
    import sys
    import threading
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    paths = [output.with_name(f".{output.stem}.part{k}{LOSSLESS[1]}") for k in range(parts)]
    for path in paths:
        path.unlink(missing_ok=True)

    def relay(k, stream):
        for line in iter(stream.readline, b""):
            sys.stdout.write(f"(part {k + 1}/{parts}) " + line.decode(errors="replace").rstrip("\r\n") + "\n")
            sys.stdout.flush()
        stream.close()

    running = []
    try:
        for k, path in enumerate(paths):
            process = subprocess.Popen([*command, "--output", str(path), "--part", str(k), "--parts", str(parts)],
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            thread = threading.Thread(target=relay, args=(k, process.stdout), daemon=True)
            thread.start()
            running.append((process, thread))
        codes = []
        for process, thread in running:
            codes.append(process.wait())
            thread.join()
        failed = next((code for code in codes if code), 0)
        if failed:
            return failed
        counts = [int(path.with_suffix(".frames").read_text()) for path in paths]  # what each part wrote
        capture = cv2.VideoCapture(str(paths[counts.index(max(counts))]))
        size = (int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)), int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        rate = capture.get(cv2.CAP_PROP_FPS)
        capture.release()
        video, (path_out, poster) = join_parts(output, fps or rate, size, paths, counts)
        print(f"Wrote {path_out} ({video.codec}, {video.count} frames from {parts} parts) and {poster.name}", flush=True)
        return 0
    finally:
        for process, _ in running:  # stopped: stop the parts too
            if process.poll() is None:
                process.kill()
                process.wait()
        for path in paths:
            path.unlink(missing_ok=True)
            path.with_suffix(".frames").unlink(missing_ok=True)


def main(argv=None):
    """python3 -m box_auto.utils.overview_video --parts N --fps F --output OUT.mp4 -- <video script command ...>"""
    import argparse
    parser = argparse.ArgumentParser(description="Draw an overview video in parts side by side and join them")
    parser.add_argument("--parts", type=int, required=True)
    parser.add_argument("--fps", type=float, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not command:
        parser.error("no video command after --")
    return render_in_parts(command, args.output, max(1, args.parts), args.fps)


if __name__ == "__main__":
    raise SystemExit(main())
