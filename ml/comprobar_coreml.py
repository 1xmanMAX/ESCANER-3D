"""Ejecuta los modelos Core ML en un Mac y los compara con los originales de PyTorch.
La conversión se comprueba en Linux, pero Core ML solo se ejecuta en macOS/iOS.
  python comprobar_coreml.py --work .work --models ../ios/Models"""
import argparse
import sys
import time
from pathlib import Path

import coremltools as ct
import numpy as np
import torch
from PIL import Image

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("--work", required=True); ap.add_argument("--models", required=True)
a = ap.parse_args()
W, M = Path(a.work), Path(a.models)
sys.path[:0] = [str(Path(__file__).parent / "escdepth"), str(W / "PromptDA"), str(W / "MobileSAM")]
UNITS = {"CPU": ct.ComputeUnit.CPU_ONLY, "CPU+Neural Engine": ct.ComputeUnit.CPU_AND_NE, "todo": ct.ComputeUnit.ALL}
bad = 0


def run(path, inputs):
    """(unidad, salidas, segundos por predicción ya caliente)"""
    for name, u in UNITS.items():
        t = time.time()
        m = ct.models.MLModel(str(path), compute_units=u)
        m.predict(inputs)
        load = time.time() - t
        t = time.time()
        for _ in range(3):
            out = m.predict(inputs)
        print(f"  {name}: carga y primera {load:.1f} s, después {(time.time() - t) / 3 * 1000:.0f} ms")
        yield name, out


print("PromptDA")
from data import ProceduralRooms
from model import fill_holes
from promptda.promptda import PromptDA
b = ProceduralRooms(3, 756, 1008, seed=5, train=False)[0]
rgb = Image.fromarray((b["image"].permute(1, 2, 0).numpy() * 255).round().astype(np.uint8))
exact = torch.from_numpy(np.asarray(rgb).copy()).permute(2, 0, 1)[None].float() / 255
lidar = fill_holes(b["lidar"][None], b["lidar"][None] > 0)
lo, hi = float(lidar.min()), float(lidar.max())
prompt = ((lidar - lo) / (hi - lo)).numpy().astype(np.float32)
for ckpt, package in (("vits", "PromptDA_S"), ("vits-transparent", "PromptDA_Objetos")):
    print(package)
    with torch.no_grad():
        ref = PromptDA("vits", str(W / f"prompt-depth-anything-{ckpt}.ckpt")).eval()(exact, lidar)[0, 0].numpy()
    for name, out in run(M / f"{package}_756x1008.mlpackage", {"image": rgb, "prompt": prompt}):
        e = np.abs(out["depth"][0, 0] * (hi - lo) + lo - ref) * 1000
        print(f"    diferencia con PyTorch: media {e.mean():.2f} mm, p99 {np.percentile(e, 99):.2f} mm")
        bad += not e.mean() < 3

print("MobileSAM")
from mobile_sam import SamPredictor, sam_model_registry
img = Image.open(W / "MobileSAM/app/assets/picture1.jpg").convert("RGB")
w, h = img.size
s = 1024 / max(w, h)
p = np.array([[w * .5, h * .5], [w * .25, h * .2], [w * .75, h * .8]])
pred = SamPredictor(sam_model_registry["vit_t"](checkpoint=str(W / "MobileSAM/weights/mobile_sam.pt")).eval())
pred.set_image(np.asarray(img))
_, _, low = pred.predict(point_coords=p[:1], point_labels=np.array([1]), box=p[1:].reshape(4), multimask_output=False)
canvas = Image.new("RGB", (1024, 1024))
canvas.paste(img.resize((round(w * s), round(h * s)), Image.BILINEAR), (0, 0))
region = slice(0, int(256 * h / max(h, w))), slice(0, int(256 * w / max(h, w)))
for name, out in run(M / "MobileSAM_PuntoCaja.mlpackage", {"image": canvas, "coords": np.vstack([p * s, [0, 0]]).astype(np.float32)[None], "use": np.array([[1, 1, 1, 0]], np.float32)}):
    x, y = out["mask"][0, 0][region] > 0, low[0][region] > 0
    iou = (x & y).sum() / max((x | y).sum(), 1)
    print(f"    IoU con el original: {iou:.4f}")
    bad += not iou > 0.95
sys.exit(f"{bad} comprobaciones fallidas" if bad else 0)
