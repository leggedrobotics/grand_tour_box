"""RetinaFace-ResNet50 face detector (Deng et al. 2019; layer layout of biubug6/Pytorch_Retinaface, MIT), written here;
the trained weights are loaded as tensors only (weights_only). Full-size images, fp16, GPU.

Faster than the EgoBlur face model and it finds faces EgoBlur misses in motion blur (Jesus College, fast pan). Network
time per 1920 x 1280 image on an RTX 3090: TensorRT fp16 engine 7.3 ms; PyTorch fp16 with channels-last 18 ms (the
fallback without an engine); EgoBlur 80 ms. The engine (same network and weights; face scores within 0.002) is built once
per GPU and TensorRT version (python retinaface.py <models dir>: ONNX export, then the engine) and kept in the models
folder; the TensorRT runtime lives in <models>/python (pip --target), outside the conda environment.
Detector(models).detect(bgr, threshold) -> [(x0, y0, x1, y1, score)].
"""
from pathlib import Path
import sys

import numpy as np
import torch
import torch.nn.functional as F
import torchvision
from torch import nn
from torchvision.models._utils import IntermediateLayerGetter

WEIGHTS = "retinaface_resnet50.pth"  # in the models folder: biubug6 layout, trained weights from ternaus/retinaface (MIT)
ONNX = "retinaface_resnet50.onnx"
SHAPES = ((1, 3, 480, 640), (1, 3, 1280, 1920), (1, 3, 1536, 2304))  # engine input range: min, optimal (HDR), max
MIN_SIZES, STEPS, VARIANCE = [[16, 32], [64, 128], [256, 512]], [8, 16, 32], (0.1, 0.2)


def conv_bn(i, o, relu=True, k=3):
    layers = [nn.Conv2d(i, o, k, 1, k // 2, bias=False), nn.BatchNorm2d(o)]
    return nn.Sequential(*layers, *([nn.LeakyReLU(0.0, inplace=True)] if relu else []))


class SSH(nn.Module):
    def __init__(self, c):
        super().__init__()
        self.conv3X3 = conv_bn(c, c // 2, relu=False)
        self.conv5X5_1 = conv_bn(c, c // 4)
        self.conv5X5_2 = conv_bn(c // 4, c // 4, relu=False)
        self.conv7X7_2 = conv_bn(c // 4, c // 4)
        self.conv7x7_3 = conv_bn(c // 4, c // 4, relu=False)

    def forward(self, x):
        a = self.conv5X5_1(x)
        return F.relu(torch.cat([self.conv3X3(x), self.conv5X5_2(a), self.conv7x7_3(self.conv7X7_2(a))], 1))


class FPN(nn.Module):
    def __init__(self, ins, c):
        super().__init__()
        self.output1, self.output2, self.output3 = (conv_bn(i, c, k=1) for i in ins)
        self.merge1, self.merge2 = conv_bn(c, c), conv_bn(c, c)

    def forward(self, x):
        y = list(x.values())
        o1, o2, o3 = self.output1(y[0]), self.output2(y[1]), self.output3(y[2])
        o2 = self.merge2(o2 + F.interpolate(o3, size=o2.shape[2:], mode="nearest"))
        o1 = self.merge1(o1 + F.interpolate(o2, size=o1.shape[2:], mode="nearest"))
        return [o1, o2, o3]


class Head(nn.Module):
    def __init__(self, c, n):
        super().__init__()
        self.conv1x1 = nn.Conv2d(c, 2 * n, 1)
        self.n = n

    def forward(self, x):
        return self.conv1x1(x).permute(0, 2, 3, 1).reshape(x.shape[0], -1, self.n)


class RetinaFace(nn.Module):
    def __init__(self):
        super().__init__()
        self.body = IntermediateLayerGetter(torchvision.models.resnet50(weights=None), {"layer2": 1, "layer3": 2, "layer4": 3})
        self.fpn = FPN([512, 1024, 2048], 256)
        self.ssh1, self.ssh2, self.ssh3 = SSH(256), SSH(256), SSH(256)
        self.ClassHead = nn.ModuleList(Head(256, 2) for _ in range(3))
        self.BboxHead = nn.ModuleList(Head(256, 4) for _ in range(3))
        self.LandmarkHead = nn.ModuleList(Head(256, 10) for _ in range(3))

    def forward(self, x):
        f = self.fpn(self.body(x))
        f = [self.ssh1(f[0]), self.ssh2(f[1]), self.ssh3(f[2])]
        return torch.cat([self.BboxHead[i](v) for i, v in enumerate(f)], 1), torch.cat([self.ClassHead[i](v) for i, v in enumerate(f)], 1)


def priors(h, w, device):
    out = []
    for sizes, step in zip(MIN_SIZES, STEPS):
        fh, fw = -(-h // step), -(-w // step)
        cy, cx = torch.meshgrid((torch.arange(fh) + 0.5) * step, (torch.arange(fw) + 0.5) * step, indexing="ij")
        per = [torch.stack([cx, cy, torch.full_like(cx, s), torch.full_like(cx, s)], -1) for s in sizes]
        out.append(torch.stack(per, 2).reshape(-1, 4))
    return torch.cat(out).to(device)


def _tensorrt(models):
    """The TensorRT module from <models>/python (after the environment's own packages), or None."""
    folder = Path(models) / "python"
    if folder.is_dir() and str(folder) not in sys.path:
        sys.path.append(str(folder))
    try:
        import tensorrt
        return tensorrt
    except Exception:
        return None


_LOGGER = []


def logger(trt):
    """One TensorRT logger per process (TensorRT warns when runtimes get different ones)."""
    if not _LOGGER:
        _LOGGER.append(trt.Logger(trt.Logger.WARNING))
    return _LOGGER[0]


def engine_path(models, trt):
    gpu = "".join(c if c.isalnum() else "_" for c in torch.cuda.get_device_name()).strip("_")
    return Path(models) / f"retinaface_resnet50_fp16_{gpu}_trt{trt.__version__}.engine"


class Engine:
    """The network as a TensorRT engine: (loc, conf) = engine(x) for a normalised 1 x 3 x H x W float tensor on the GPU."""

    def __init__(self, path, trt):
        self.trt = trt
        self.engine = trt.Runtime(logger(trt)).deserialize_cuda_engine(Path(path).read_bytes())
        if self.engine is None:
            raise RuntimeError(f"TensorRT could not load {path}")
        self.context = self.engine.create_execution_context()
        self.stream = torch.cuda.Stream()

    def __call__(self, x):
        x = x.contiguous()
        self.context.set_input_shape("image", tuple(x.shape))
        out = {name: torch.empty(tuple(self.context.get_tensor_shape(name)), dtype=torch.float32, device=x.device)
               for name in ("loc", "conf")}
        self.context.set_tensor_address("image", x.data_ptr())
        for name, tensor in out.items():
            self.context.set_tensor_address(name, tensor.data_ptr())
        self.stream.wait_stream(torch.cuda.current_stream())
        if not self.context.execute_async_v3(self.stream.cuda_stream):
            raise RuntimeError("TensorRT inference failed")
        torch.cuda.current_stream().wait_stream(self.stream)
        return out["loc"], out["conf"]


class Detector:
    def __init__(self, models, device="cuda", fp16=True, tensorrt=True):
        self.device, self.fp16, self.cache = device, fp16, {}
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=device).view(1, 3, 1, 1) * 255
        self.std = torch.tensor([0.229, 0.224, 0.225], device=device).view(1, 3, 1, 1) * 255
        self.models, self.engine, self.model, self.backend = models, None, None, "pytorch"
        trt = _tensorrt(models) if tensorrt and fp16 else None
        if trt is not None and engine_path(models, trt).exists():
            try:
                self.engine, self.backend = Engine(engine_path(models, trt), trt), "tensorrt"
            except Exception as error:  # an engine of another TensorRT build: PyTorch instead
                print(f"RetinaFace: TensorRT engine not usable ({error}); PyTorch instead", flush=True)
        if self.engine is None:
            self._load()

    def _load(self):
        model = RetinaFace()
        model.load_state_dict(torch.load(Path(self.models) / WEIGHTS, map_location="cpu", weights_only=True))
        self.model = model.to(self.device).eval()
        if self.fp16:
            self.model = self.model.half().to(memory_format=torch.channels_last)

    def network(self, x):
        """(loc, conf) for a normalised 1 x 3 x H x W float tensor."""
        h, w = x.shape[2:]
        if self.engine is not None and SHAPES[0][2] <= h <= SHAPES[2][2] and SHAPES[0][3] <= w <= SHAPES[2][3]:
            return self.engine(x)
        if self.model is None:  # an image outside the engine's range
            self._load()
        with torch.no_grad():
            if self.fp16:
                return self.model(x.half().contiguous(memory_format=torch.channels_last))
            return self.model(x)

    def detect(self, bgr, threshold=0.3, nms=0.4):
        h, w = bgr.shape[:2]
        if (h, w) not in self.cache:
            self.cache[(h, w)] = priors(h, w, self.device)
        p = self.cache[(h, w)]
        if bgr.dtype == np.uint16:
            bgr = np.rint(bgr.astype(np.float32) * (255.0 / 65535.0)).astype(np.uint8)
        # uploaded as is (8 bit); colour order, float and normalisation on the GPU
        x = torch.from_numpy(np.ascontiguousarray(bgr)).to(self.device).permute(2, 0, 1)[[2, 1, 0]].unsqueeze(0).float()
        x = (x - self.mean) / self.std
        with torch.no_grad():
            loc, conf = self.network(x)
        score = torch.softmax(conf[0].float(), -1)[:, 1]
        keep = score > threshold
        loc, pk, score = loc[0].float()[keep], p[keep], score[keep]
        centre = pk[:, :2] + loc[:, :2] * VARIANCE[0] * pk[:, 2:]
        size = pk[:, 2:] * torch.exp(loc[:, 2:] * VARIANCE[1])
        boxes = torch.cat([centre - size / 2, centre + size / 2], 1)
        k = torchvision.ops.nms(boxes, score, nms)
        return [(*b, s) for b, s in zip(boxes[k].tolist(), score[k].tolist())]


def build_engine(models):
    """ONNX export of the network (fp32) and the fp16 TensorRT engine for this GPU, both into the models folder."""
    trt = _tensorrt(models)
    if trt is None:
        raise SystemExit(f"No TensorRT in {Path(models) / 'python'} (pip install --no-deps --target ... tensorrt-cu12)")
    onnx = Path(models) / ONNX
    if not onnx.exists():
        model = RetinaFace()
        model.load_state_dict(torch.load(Path(models) / WEIGHTS, map_location="cpu", weights_only=True))
        torch.onnx.export(model.eval().cuda(), torch.zeros(SHAPES[1], device="cuda"), str(onnx), input_names=["image"],
                          output_names=["loc", "conf"], opset_version=17, dynamo=False,
                          dynamic_axes={"image": {2: "h", 3: "w"}, "loc": {1: "n"}, "conf": {1: "n"}})
    builder = trt.Builder(logger(trt))
    network = builder.create_network(0)
    parser = trt.OnnxParser(network, logger(trt))
    if not parser.parse(onnx.read_bytes()):
        raise SystemExit([str(parser.get_error(i)) for i in range(parser.num_errors)])
    config = builder.create_builder_config()
    config.set_flag(trt.BuilderFlag.FP16)
    profile = builder.create_optimization_profile()
    profile.set_shape("image", *SHAPES)
    config.add_optimization_profile(profile)
    engine = builder.build_serialized_network(network, config)
    out = engine_path(models, trt)
    out.write_bytes(bytes(engine))
    return out


if __name__ == "__main__":
    print("Engine:", build_engine(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parent / "models"))
