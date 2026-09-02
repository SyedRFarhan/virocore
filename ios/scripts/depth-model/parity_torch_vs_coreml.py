"""Torch (fp32) vs CoreML (fp16 weights) on a real room frame."""
import sys, torch, numpy as np, coremltools as ct
from PIL import Image
sys.path.insert(0, "repo/metric_depth")
from depth_anything_v2.dpt import DepthAnythingV2
m = DepthAnythingV2(encoder="vits", features=64, out_channels=[48, 96, 192, 384], max_depth=20.0)
m.load_state_dict(torch.load("depth_anything_v2_metric_hypersim_vits.pth", map_location="cpu")); m.eval()
ml = ct.models.MLModel("DepthAnythingV2_metric_indoor.mlpackage")
mean = torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1); std = torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)
for path in sys.argv[1:]:
    img = Image.open(path).convert("RGB").resize((518, 518), Image.BILINEAR)
    x = torch.from_numpy(np.asarray(img, dtype=np.float32) / 255.0).permute(2, 0, 1).unsqueeze(0)
    with torch.no_grad():
        ref = m((x - mean) / std)[0].numpy()
    out = np.asarray(ml.predict({"image": img})["depth"], dtype=np.float32).reshape(518, 518)
    err = np.abs(out - ref)
    print(f"{path.split('/')[-1]:>12}  torch p50={np.median(ref):5.2f}m  coreml p50={np.median(out):5.2f}m  "
          f"maxAbsErr={err.max():.3f}m  meanAbsErr={err.mean():.4f}m  relErr={ (err/np.maximum(ref,1e-3)).mean()*100:.2f}%")
