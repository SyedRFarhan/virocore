# Bundled monocular depth model

`ios/ViroKit/DepthAnythingV2_metric_indoor.mlmodelc` is Depth Anything V2
ViT-Small, **metric** (Hypersim indoor fine-tune, sigmoid head × 20 m), exported
with `export_depth_anything_v2_metric.py`. Output is depth in meters, so the
estimator's default scale factor of 1.0 is correct.

History: until Sep 2026 the bundle carried `DepthPro.mlmodelc`, which was the
**relative** Depth Anything V2 ViT-S despite the name (no sigmoid head; inverse
depth, larger = closer, arbitrary scale). The session read it as meters. See
reportcam REP-947.

## Reproduce

```
uv venv --python 3.11 .venv
uv pip install --python .venv/bin/python "torch==2.7.0" "torchvision==0.22.0" \
  "coremltools==9.0" "numpy<2.3" pillow huggingface_hub opencv-python-headless
git clone --depth 1 https://github.com/DepthAnything/Depth-Anything-V2.git repo
curl -L -o depth_anything_v2_metric_hypersim_vits.pth \
  https://huggingface.co/depth-anything/Depth-Anything-V2-Metric-Hypersim-Small/resolve/main/depth_anything_v2_metric_hypersim_vits.pth
.venv/bin/python export_depth_anything_v2_metric.py      # -> .mlpackage
xcrun coremlcompiler compile DepthAnythingV2_metric_indoor.mlpackage out/
```

Pins matter: torch 2.13 traces shape casts coremltools 9 cannot lower, and
numpy ≥ 2.3 refuses the 1-element-array-to-scalar cast the converter relies on.

## Check

`verify_depth_range.py <model> <images...>` prints min / median / max in meters
(expect ~1–7 m indoors, larger = farther). `parity_torch_vs_coreml.py` compares
against the fp32 PyTorch reference (fp16 export lands within ~2 %).
