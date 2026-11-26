"""EgoBlur Gen1 with its backbone as a TensorRT fp16 engine; the proposal and box heads stay the TorchScript ones.

The backbone (ResNeXt-101 FPN) takes 64 of the 74 ms the plate model needs per 1920 x 1280 image on an RTX 3090; with
the engine the whole model takes 34 ms. Detector(scripted, engine) is a drop-in for the TorchScript module:
detector(image) -> (boxes, classes, scores, image size) for an 8-bit 3 x H x W image on the GPU, like the original
(normalised, padded to a multiple of 32, backbone, proposals, boxes). The engine is built once per GPU and TensorRT
version (python egoblur_tensorrt.py <models dir> [model name]) from an ONNX export of the backbone, kept in the models
folder; the TensorRT runtime comes from <models>/python (retinaface._tensorrt).
"""
from pathlib import Path
import sys

import torch
import torch.nn.functional as F

import retinaface

SHAPES = ((1, 3, 480, 640), (1, 3, 1280, 1920), (1, 3, 1536, 2304))  # padded input range: min, optimal (HDR), max
LEVELS = ("p2", "p3", "p4", "p5", "p6")


def engine_path(models, name, trt):
    gpu = "".join(c if c.isalnum() else "_" for c in torch.cuda.get_device_name()).strip("_")
    return Path(models) / f"{name}_backbone_fp16_{gpu}_trt{trt.__version__}.engine"


class Detector:
    def __init__(self, scripted, engine, trt):
        self.scripted, self.inner = scripted, scripted.model.model
        self.engine = trt.Runtime(retinaface.logger(trt)).deserialize_cuda_engine(Path(engine).read_bytes())
        if self.engine is None:
            raise RuntimeError(f"TensorRT could not load {engine}")
        self.context = self.engine.create_execution_context()
        self.stream = torch.cuda.Stream()

    def _backbone(self, x):
        self.context.set_input_shape("image", tuple(x.shape))
        out = [torch.empty(tuple(self.context.get_tensor_shape(n)), dtype=torch.float32, device=x.device) for n in LEVELS]
        self.context.set_tensor_address("image", x.data_ptr())
        for name, tensor in zip(LEVELS, out):
            self.context.set_tensor_address(name, tensor.data_ptr())
        self.stream.wait_stream(torch.cuda.current_stream())
        if not self.context.execute_async_v3(self.stream.cuda_stream):
            raise RuntimeError("TensorRT inference failed")
        torch.cuda.current_stream().wait_stream(self.stream)
        return out

    def __call__(self, image):
        inner = self.inner
        t = (image.float() - inner.pixel_mean) / inner.pixel_std
        h, w = t.shape[1:]
        padded_h, padded_w = -(-h // 32) * 32, -(-w // 32) * 32
        if not (SHAPES[0][2] <= padded_h <= SHAPES[2][2] and SHAPES[0][3] <= padded_w <= SHAPES[2][3]):
            return self.scripted(image)  # outside the engine's range
        x = F.pad(t, [0, padded_w - w, 0, padded_h - h]).unsqueeze(0).contiguous()
        size = torch.tensor([h, w], device=image.device)
        p2, p3, p4, p5, p6 = self._backbone(x)
        proposals = inner.proposal_generator(p2, p3, p4, p5, p6, size)
        boxes, classes, scores = inner.roi_heads(p2, proposals, p3, p4, p5, size)
        return boxes, classes, scores, size


def load(scripted, models, name):
    """The detector with its backbone on TensorRT when an engine for this GPU exists, else the TorchScript module."""
    trt = retinaface._tensorrt(models)
    if trt is None or not engine_path(models, name, trt).exists():
        return scripted
    try:
        return Detector(scripted, engine_path(models, name, trt), trt)
    except Exception as error:
        print(f"EgoBlur: TensorRT engine not usable ({error}); TorchScript instead", flush=True)
        return scripted


def build_engine(models, name="ego_blur_lp_gen1"):
    trt = retinaface._tensorrt(models)
    if trt is None:
        raise SystemExit(f"No TensorRT in {Path(models) / 'python'}")
    onnx = Path(models) / f"{name}_backbone.onnx"
    if not onnx.exists():
        scripted = torch.jit.load(str(Path(models) / f"{name}.jit"), map_location="cpu").to("cuda").eval()
        torch.onnx.export(scripted.model.model.backbone, torch.zeros(SHAPES[1], device="cuda"), str(onnx), input_names=["image"],
                          output_names=list(LEVELS), opset_version=17, dynamo=False,
                          dynamic_axes={"image": {2: "h", 3: "w"}, **{n: {2: f"{n}h", 3: f"{n}w"} for n in LEVELS}})
    builder = trt.Builder(retinaface.logger(trt))
    network = builder.create_network(0)
    parser = trt.OnnxParser(network, retinaface.logger(trt))
    if not parser.parse(onnx.read_bytes()):
        raise SystemExit([str(parser.get_error(i)) for i in range(parser.num_errors)])
    config = builder.create_builder_config()
    config.set_flag(trt.BuilderFlag.FP16)
    profile = builder.create_optimization_profile()
    profile.set_shape("image", *SHAPES)
    config.add_optimization_profile(profile)
    out = engine_path(models, name, trt)
    out.write_bytes(bytes(builder.build_serialized_network(network, config)))
    return out


if __name__ == "__main__":
    folder = sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parent / "models"
    print("Engine:", build_engine(folder, *sys.argv[2:3]))
