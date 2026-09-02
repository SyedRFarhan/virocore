"""Run a CoreML depth model on images and print the output range.
Usage: verify.py <model.mlpackage|model.mlmodelc> <image...>"""
import sys, numpy as np, coremltools as ct
from PIL import Image
path = sys.argv[1]
m = ct.models.CompiledMLModel(path) if path.endswith(".mlmodelc") else ct.models.MLModel(path)
for img_path in sys.argv[2:]:
    img = Image.open(img_path).convert("RGB").resize((518, 518), Image.BILINEAR)
    out = m.predict({"image": img})
    d = np.asarray(next(iter(out.values())), dtype=np.float32).reshape(518, 518)
    top, bottom = d[:100].mean(), d[-100:].mean()   # ceiling/far vs floor/near in a room photo
    print(f"{img_path.split('/')[-1]:>24}  min={d.min():6.2f}  p50={np.median(d):6.2f}  max={d.max():6.2f}  "
          f"top100={top:6.2f} bottom100={bottom:6.2f}  center={d[259,259]:6.2f}")
