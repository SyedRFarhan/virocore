"""Export Depth-Anything-V2-Metric-Hypersim-Small to CoreML, matching the
I/O contract of the model ViroKit already loads (REP-947):

  input  "image"  Image RGB 518x518, scale 1/255, ImageNet mean/std in-graph
  output "depth"  Float32 [1, 518, 518], meters (sigmoid head x max_depth 20)
  fp16 weights, iOS 15 deployment target, ML program.
"""
import sys, torch, torch.nn as nn, torch.nn.functional as F, numpy as np, coremltools as ct
sys.path.insert(0, "repo/metric_depth")
from depth_anything_v2.dpt import DepthAnythingV2

MAX_DEPTH = 20.0
SIZE = 518
cfg = {"encoder": "vits", "features": 64, "out_channels": [48, 96, 192, 384], "max_depth": MAX_DEPTH}
model = DepthAnythingV2(**cfg)
sd = torch.load("depth_anything_v2_metric_hypersim_vits.pth", map_location="cpu")
missing, unexpected = model.load_state_dict(sd, strict=True), None
model.eval()

class Wrapped(nn.Module):
    """ImageNet normalization baked in, like the shipped model (Sub + Mul at
    the head of its MIL program). Input arrives as 0..1 after the ImageType
    scale below."""
    def __init__(self, m):
        super().__init__()
        self.m = m
        self.register_buffer("mean", torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1))
    def forward(self, image):
        x = (image - self.mean) / self.std
        # DepthAnythingV2.forward derives patch_h/w from x.shape, which the
        # tracer records as tensor ops that coremltools cannot fold into the
        # int() casts downstream. Fixed 518 input => 37x37 patches, so pass
        # Python ints; the math is identical.
        m = self.m
        features = m.pretrained.get_intermediate_layers(
            x, m.intermediate_layer_idx[m.encoder], return_class_token=True)
        depth = head_forward(m.depth_head, features, SIZE // 14, SIZE // 14) * m.max_depth
        return depth.squeeze(1)

def head_forward(head, out_features, patch_h, patch_w):
    """DPTHead.forward with the fusion sizes as Python constants. The original
    passes `layer_N_rn.shape[2:]`, which the tracer records as size ops that
    coremltools' int() lowering rejects. Same arithmetic: the resize layers
    give 4x, 2x, 1x, 0.5x of the patch grid (37 -> 148, 74, 37, 19)."""
    out = []
    for i, x in enumerate(out_features):
        x = x[0]
        x = x.permute(0, 2, 1).reshape((1, x.shape[-1], patch_h, patch_w))
        x = head.projects[i](x)
        x = head.resize_layers[i](x)
        out.append(x)
    layer_1, layer_2, layer_3, layer_4 = out
    layer_1_rn = head.scratch.layer1_rn(layer_1)
    layer_2_rn = head.scratch.layer2_rn(layer_2)
    layer_3_rn = head.scratch.layer3_rn(layer_3)
    layer_4_rn = head.scratch.layer4_rn(layer_4)
    s1 = (patch_h * 4, patch_w * 4)
    s2 = (patch_h * 2, patch_w * 2)
    s3 = (patch_h, patch_w)
    path_4 = head.scratch.refinenet4(layer_4_rn, size=s3)
    path_3 = head.scratch.refinenet3(path_4, layer_3_rn, size=s2)
    path_2 = head.scratch.refinenet2(path_3, layer_2_rn, size=s1)
    path_1 = head.scratch.refinenet1(path_2, layer_1_rn)
    out = head.scratch.output_conv1(path_1)
    out = F.interpolate(out, (patch_h * 14, patch_w * 14), mode="bilinear", align_corners=True)
    out = head.scratch.output_conv2(out)
    return out

# DINOv2.interpolate_pos_encoding compares traced shapes ("npatch == N and
# w == h") before its early return; the tracer records that compare as
# tensor ops coremltools cannot lower. At a fixed 518x518 input the patch
# grid (37x37) equals the pretrained pos_embed grid, so the early return is
# the only branch ever taken: pin it.
assert model.pretrained.pos_embed.shape[1] - 1 == (SIZE // 14) ** 2, model.pretrained.pos_embed.shape
model.pretrained.interpolate_pos_encoding = lambda x, w, h: model.pretrained.pos_embed

wrapped = Wrapped(model).eval()
example = torch.rand(1, 3, SIZE, SIZE)
with torch.no_grad():
    traced = torch.jit.trace(wrapped, example)
    ref = wrapped(example)
    orig = model((example - wrapped.mean) / wrapped.std)
print("torch output shape", tuple(ref.shape), "range", float(ref.min()), float(ref.max()),
      "| max |wrapped - original| =", float((ref - orig).abs().max()))

mlmodel = ct.convert(
    traced,
    inputs=[ct.ImageType(name="image", shape=(1, 3, SIZE, SIZE), scale=1.0 / 255.0, color_layout=ct.colorlayout.RGB)],
    outputs=[ct.TensorType(name="depth", dtype=np.float32)],
    convert_to="mlprogram",
    compute_precision=ct.precision.FLOAT16,
    minimum_deployment_target=ct.target.iOS15,
)
mlmodel.short_description = "Depth Anything V2 vits, METRIC (Hypersim indoor, max_depth 20 m), ImageNet normalization in-graph. Output: depth in meters [1,518,518]."
mlmodel.author = "TikTok / Depth Anything Team (metric fine-tune); CoreML export for ViroKit REP-947"
mlmodel.version = "2.0-metric-hypersim"
mlmodel.save("DepthAnythingV2_metric_indoor.mlpackage")
print("saved DepthAnythingV2_metric_indoor.mlpackage")
