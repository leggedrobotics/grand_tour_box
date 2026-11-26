"""Alphasense white balance from the HDR cameras: correspondences, per-pair gains, smoothing, fallbacks."""
import types
import unittest

import cv2
import numpy as np

from box_auto.utils import hdr_white_balance as wb


def info(width, height, f):
    return types.SimpleNamespace(K=[f, 0, width / 2, 0, f, height / 2, 0, 0, 1], D=[0.0, 0.0, 0.0, 0.0], width=width,
                                 height=height, distortion_model="equidistant")


def scene(width, height, seed=0):
    """A textured, well-exposed BGR scene of grey and coloured patches."""
    rng = np.random.default_rng(seed)
    small = rng.integers(40, 220, size=(height // 40, width // 40, 3)).astype(np.uint8)
    return cv2.resize(small, (width, height), interpolation=cv2.INTER_NEAREST)


class WhiteBalanceTests(unittest.TestCase):
    def setUp(self):
        self.alphasense, self.hdr = wb.Camera(info(1440, 1080, 700)), wb.Camera(info(1440, 1080, 700))

    def test_identical_cameras_map_pixels_onto_themselves(self):
        hdr_pixels, alphasense_pixels = wb.correspondences(self.alphasense, self.hdr, np.eye(3))
        self.assertGreater(len(hdr_pixels), 1000)
        np.testing.assert_allclose(hdr_pixels, alphasense_pixels, atol=1e-3)
        turned = wb.correspondences(self.alphasense, self.hdr, cv2.Rodrigues(np.array([0, np.radians(12), 0]))[0])[0]
        self.assertLess(len(turned), len(hdr_pixels))  # 12 deg apart: part of the view is not shared

    def test_a_green_cast_is_measured_and_undone(self):
        reference = scene(1440, 1080)
        cast = wb.apply(reference, [1 / 1.5, 1.0, 1 / 1.4])  # B, G, R: the driver's green cast
        pixels = wb.correspondences(self.alphasense, self.hdr, np.eye(3))
        lg_r, lg_b, used = wb.pair_log_gains(cast, reference, *pixels)
        self.assertAlmostEqual(np.exp(lg_r), 1.4, delta=0.03)
        self.assertAlmostEqual(np.exp(lg_b), 1.5, delta=0.03)
        self.assertGreater(used, wb.MIN_POINTS)
        balanced = wb.apply(cast, [np.exp(lg_b), 1.0, np.exp(lg_r)])
        self.assertLess(wb.chroma_error(balanced, reference, *pixels), 0.03)
        self.assertGreater(wb.chroma_error(cast, reference, *pixels), 0.3)

    def test_blank_or_dark_reference_frames_are_ignored(self):
        pixels = wb.correspondences(self.alphasense, self.hdr, np.eye(3))
        blank_green = np.zeros((1080, 1440, 3), np.uint8)
        blank_green[..., 1] = 200
        blank_green[..., 0] = blank_green[..., 2] = 15
        self.assertIsNone(wb.pair_log_gains(scene(1440, 1080), blank_green, *pixels))  # would ask for > x3
        self.assertIsNone(wb.pair_log_gains(scene(1440, 1080), np.full((1080, 1440, 3), 5, np.uint8), *pixels))

    def test_gains_are_smoothed_and_a_camera_without_reference_takes_the_others(self):
        t = np.arange(0, 120, 2.0)
        rows = [(time, np.log(1.4) + (0.5 if k == 10 else 0.0), np.log(1.5), 500) for k, time in enumerate(t)]  # one outlier
        tracks, sources = wb.gain_tracks({1: rows, 4: rows, 5: []})
        self.assertAlmostEqual(wb.gains_at(tracks[1], 20.0)[2], 1.4, places=6)  # the outlier is gone
        self.assertIn("other cameras", sources[5])
        np.testing.assert_allclose(wb.gains_at(tracks[5], 50.0), wb.gains_at(tracks[1], 50.0))

    def test_grey_world_fallback_and_lookup_tables(self):
        grey = np.full((108, 144, 3), 120, np.uint8)
        cast = wb.apply(grey, [0.8, 1.0, 0.7])
        lg_r, lg_b = wb.grey_world_log_gains([cast])
        restored = wb.apply(cast, [np.exp(lg_b), 1.0, np.exp(lg_r)])
        self.assertLessEqual(np.abs(restored.astype(int) - 120).max(), 2)
        self.assertEqual(wb.apply(np.full((2, 2, 3), 250, np.uint8), [2.0, 1.0, 2.0])[0, 0].tolist(), [255, 250, 255])


if __name__ == "__main__":
    unittest.main()
