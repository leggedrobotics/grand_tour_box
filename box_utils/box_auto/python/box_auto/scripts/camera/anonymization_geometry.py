"""Camera models, static TF, robot poses and lidars of a mission for the anonymization stages, read once per mission.

Every anonymization stage (three HDR cameras, Alphasense, ZED) needs them for the lidar filter and the box transfer;
on dubendorf_1 they take poses 9.6 s, TF 4.5 s, lidars 1.7 s and 0.9-2.5 s per camera model. With a cache folder, the
first stage keeps each as a pickle there, keyed by the files it came from (path, size, modification time); later stages
read the pickle, and a changed file is read again. Stages run side by side read each value once: the first holds
cache/<name>.lock while it reads, the others wait for it. Camera models come from the stages' input bags, never from an
*_anon.bag another stage may be writing.

read_ahead reads a list of them in the background while the stage's GPU detects (anonymize_fast).
"""
import fcntl
import os
from pathlib import Path
import pickle
import sys
import tempfile
import time

from box_auto.utils import inspection as ins

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "inspection"))
import lidar_camera_overlay as overlay  # noqa: E402

ZED_PREFIX = "/boxi/zed2i/"


def cached(cache, name, sources, build):
    """build(), or its value kept in cache/<name>.pkl while the source files are unchanged."""
    if cache is None:
        return build()
    key = [(str(p), p.stat().st_size, p.stat().st_mtime_ns) for p in sorted(Path(s) for s in sources if s is not None)]
    path = Path(cache) / f"{name}.pkl"
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path.with_suffix(".lock"), "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)  # another stage reading the same value: wait for it, then use its file
        if path.exists():
            try:
                stored, value = pickle.loads(path.read_bytes())
                if stored == key:
                    return value
            except Exception:  # an unreadable or old cache is rebuilt
                pass
        value = build()
        handle, partial = tempfile.mkstemp(dir=path.parent, prefix=f".{name}.", suffix=".partial")  # hidden from stage reports
        with os.fdopen(handle, "wb") as out:
            out.write(pickle.dumps((key, value)))
        os.replace(partial, path)
        return value


def busy(cache, name):
    """Whether another stage is reading cache/<name> right now."""
    lock_path = Path(cache) / f"{name}.lock"
    if not lock_path.exists():
        return False
    with open(lock_path, "a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


def read_ahead(cache, items, start=0):
    """Reads every (cache name, read) of items, beginning at items[start] (stages side by side begin at different
    ones); an item another stage is reading is left for later, then waited for. A failing read is only reported: the
    stage's own read of it fails the stage. Returns {name: seconds, or the error}."""
    start = start % len(items) if items else 0
    later, report = [], {}
    for round_items in (items[start:] + items[:start], later):
        for name, read in round_items:
            if round_items is not later and busy(cache, name):
                later.append((name, read))
                continue
            began = time.monotonic()
            try:
                read()
                report[name] = round(time.monotonic() - began, 1)
            except BaseException as error:  # ins.find raises SystemExit
                report[name] = f"{type(error).__name__}: {error}"[:200]
    return report


def camera_names(topics):
    """The overlay cameras that may read these image topics (a native ZED replay swaps left and right)."""
    names = {name for name, _, topic, _ in overlay.CAMERAS if topic in topics}
    if any(topic.startswith(ZED_PREFIX) for topic in topics):
        names |= {name for name, *_ in overlay.CAMERAS if name.startswith("zed2i_")}
    return sorted(names)


def _without_message(camera):
    camera.info = None  # the CameraInfo read from a bag has a class rosbag made up on the fly: it cannot be unpickled
    return camera


def camera(mission, name, cache=None):
    """[the camera model] of one overlay camera from its input bag ([] when the mission has none); .info not kept."""
    patterns = next(patterns for other, patterns, *_ in overlay.CAMERAS if other == name)
    source = ins.find(mission, *[p for p in patterns if not p.endswith("_anon.bag")], required=False)
    return cached(cache, "camera_" + name, [source],
                  lambda: [_without_message(c) for c in overlay.load_cameras(mission, [name], inputs_only=True)])


def cameras(mission, topics, cache=None):
    """{image topic: camera model} for the cameras that read these topics (by the topic each model really reads)."""
    found = [model for name in camera_names(topics) for model in camera(mission, name, cache)]
    return {model.topic: model for model in found if model.topic in topics}


def tree(mission, cache=None):
    paths = [path for path in (ins.find(mission, "*_tf_minimal.bag", required=False), ins.find(mission, "*_tf_model.bag"))
             if path is not None]
    return cached(cache, "tf", paths, lambda: ins.StaticTree(paths))


def motion(mission, cache=None):
    """(name, trajectory, child frame) of the robot's pose source, or (None, None, None)."""
    sources = [ins.find(mission, *patterns, required=False) for _, patterns, _ in overlay.MOTION]
    return cached(cache, "motion", sources, lambda: overlay.motion_source(mission))


def lidars(mission, cache=None):
    """(deskewed lidar clouds, why the others are not judged), as overlay.load_lidars."""
    gaps = Path(mission) / "known_gaps.json"
    sources = [ins.find(mission, *patterns, required=False) for _, patterns, _ in overlay.LIDARS]
    return cached(cache, "lidars", sources + [gaps if gaps.exists() else None], lambda: overlay.load_lidars(mission))


def mission_items(mission, cache):
    """(cache name, read) of the lidar filter's inputs: TF, poses, lidars and every camera model."""
    return [("tf", lambda: tree(mission, cache)), ("motion", lambda: motion(mission, cache)),
            ("lidars", lambda: lidars(mission, cache))] + \
        [("camera_" + name, lambda name=name: camera(mission, name, cache)) for name, *_ in overlay.CAMERAS]
