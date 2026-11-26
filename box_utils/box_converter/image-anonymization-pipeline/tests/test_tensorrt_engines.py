"""Where a TensorRT engine is built for this GPU, it gives the same output as the PyTorch / TorchScript network.
Skipped without CUDA or without the engines (python retinaface.py models; python egoblur_tensorrt.py models).

Run with: conda run -n christian_grandtour python -m unittest discover -s tests -v
"""
from pathlib import Path
import sys
import unittest

import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
MODELS = ROOT / "models"

import retinaface  # noqa: E402


def engine(builder, *name):
    if not torch.cuda.is_available():
        return None
    trt = retinaface._tensorrt(MODELS)
    if trt is None:
        return None
    path = builder(MODELS, *name, trt)
    return path if path.exists() else None


@unittest.skipUnless(engine(retinaface.engine_path), "no RetinaFace TensorRT engine for this GPU")
class RetinaFaceEngineTests(unittest.TestCase):
    def test_same_face_scores_as_pytorch(self):
        fast, slow = retinaface.Detector(MODELS), retinaface.Detector(MODELS, tensorrt=False)
        self.assertEqual(fast.backend, "tensorrt")
        x = torch.randn(1, 3, 1280, 1920, device="cuda", generator=torch.Generator("cuda").manual_seed(0))
        with torch.no_grad():
            (_, a), (_, b) = fast.network(x), slow.network(x)
        a, b = torch.softmax(a.float(), -1)[..., 1], torch.softmax(b.float(), -1)[..., 1]
        self.assertLess(float((a - b).abs().max()), 0.02)


class EgoBlurEngineTests(unittest.TestCase):
    @unittest.skipUnless(torch.cuda.is_available() and (MODELS / "ego_blur_lp_gen1.jit").exists(), "no CUDA or no EgoBlur model")
    def test_same_plates_as_torchscript(self):
        import egoblur_tensorrt
        if engine(egoblur_tensorrt.engine_path, "ego_blur_lp_gen1") is None:
            self.skipTest("no EgoBlur plate TensorRT engine for this GPU")
        import torchvision  # noqa: F401  (registers the detector's ops)
        scripted = torch.jit.load(str(MODELS / "ego_blur_lp_gen1.jit"), map_location="cpu").to("cuda").eval()
        fast = egoblur_tensorrt.load(scripted, MODELS, "ego_blur_lp_gen1")
        self.assertIsNot(fast, scripted)
        image = torch.randint(0, 255, (3, 1080, 1440), dtype=torch.uint8, device="cuda")  # Alphasense size, padded inside
        with torch.no_grad(), torch.autocast("cuda", dtype=torch.float16):
            a, b = scripted(image), fast(image)
        self.assertEqual(a[3].tolist(), b[3].tolist())
        strong_a, strong_b = a[2][a[2] >= 0.5], b[2][b[2] >= 0.5]
        self.assertEqual(len(strong_a), len(strong_b))


if __name__ == "__main__":
    unittest.main()
