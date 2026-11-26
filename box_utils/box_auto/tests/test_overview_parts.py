"""Overview videos drawn in parts (box_auto/utils/overview_video.render_in_parts): the parts cover every frame once, the
joined video holds the frames of a serial run in order, with the same poster, and a part holding an image from before
its first frame (a stream with gaps) shows what a serial run shows."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import textwrap
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from box_auto.utils import overview_video as ov  # noqa: E402

# A stand-in video script: frame i shows the newest "image" at or before it (images only every 7th frame, so most frames
# hold an earlier one), drawn like the real scripts with --part/--parts/--output.
SCRIPT = textwrap.dedent('''
    import argparse, sys
    import numpy as np
    sys.path.insert(0, sys.argv.pop(1))
    from box_auto.utils.overview_video import HELD_BACK, PartOut, VideoOut, part_frames
    parser = argparse.ArgumentParser()
    parser.add_argument("--output"); parser.add_argument("--part", type=int); parser.add_argument("--parts", type=int, default=1)
    parser.add_argument("--fps", type=float, default=10.0)
    args = parser.parse_args()
    count = 95
    frames = part_frames(count, args.part, args.parts) if args.part is not None else range(count)
    held = None
    for i in range(max(0, frames.start - HELD_BACK), frames.start):  # the look-back
        if i % 7 == 0:
            held = i
    video = PartOut(args.output, args.fps, (64, 48)) if args.part is not None else VideoOut(args.output, args.fps, (64, 48), count)
    for i in frames:
        if i % 7 == 0:
            held = i
        rgb = np.zeros((48, 64, 3), np.uint8)
        rgb[:, :, 0] = (held or 0) * 2
        rgb[:, :, 1] = i * 2
        rgb[: i % 48, :, 2] = 200
        video.write(rgb)
    video.close()
''')


def frames(path):
    capture, out = cv2.VideoCapture(str(path)), []
    while True:
        ok, bgr = capture.read()
        if not ok:
            return out
        out.append(bgr)


class PartTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        (self.folder / "script.py").write_text(SCRIPT)
        self.command = [sys.executable, str(self.folder / "script.py"), str(Path(ov.__file__).resolve().parents[2])]

    def test_parts_cover_every_frame_once(self):
        for count, parts in [(95, 8), (7, 8), (846, 6), (1, 1)]:
            covered = [i for part in range(parts) for i in ov.part_frames(count, part, parts)]
            self.assertEqual(covered, list(range(count)))

    def test_joined_parts_are_the_serial_video(self):
        serial = self.folder / "serial.mp4"
        subprocess.run([*self.command, "--output", str(serial)], check=True, capture_output=True)
        joined = self.folder / "joined.mp4"
        self.assertEqual(ov.render_in_parts(self.command, joined, 8, 10.0), 0)
        a, b = frames(serial), frames(joined)
        self.assertEqual(len(a), 95)
        self.assertEqual(len(a), len(b))
        self.assertTrue(all(np.array_equal(x, y) for x, y in zip(a, b)))  # the same frames through the same encoder
        self.assertEqual(serial.read_bytes(), joined.read_bytes())
        self.assertEqual(serial.with_suffix(".png").read_bytes(), joined.with_suffix(".png").read_bytes())
        self.assertEqual(sorted(p.name for p in self.folder.iterdir()),  # the parts are gone
                         ["joined.mp4", "joined.png", "script.py", "serial.mp4", "serial.png"])

    def test_a_failing_part_fails_and_leaves_no_video(self):
        broken = self.folder / "broken.py"
        broken.write_text(SCRIPT.replace("video.close()", "video.close()\nif args.part == 2: sys.exit(5)"))
        out = self.folder / "out.mp4"
        self.assertEqual(ov.render_in_parts([sys.executable, str(broken), self.command[2]], out, 4, 10.0), 5)
        self.assertEqual(sorted(p.name for p in self.folder.iterdir()), ["broken.py", "script.py"])


if __name__ == "__main__":
    unittest.main()
