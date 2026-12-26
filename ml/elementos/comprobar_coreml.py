"""Ejecuta Elementos.mlpackage en un Mac y lo compara con el original de PyTorch: mismos objetos y mismas máscaras.
  python comprobar_coreml.py --modelo ../../ios/Models/Elementos.mlpackage --fotos carpeta"""
import argparse
import sys
import time
from pathlib import Path

import coremltools as ct
import numpy as np
import torch
from PIL import Image

sys.path.insert(0, str(Path(__file__).parent))
from convert_coreml import Elementos

ap = argparse.ArgumentParser(description=__doc__); ap.add_argument("--modelo", required=True); ap.add_argument("--fotos", required=True); a = ap.parse_args()
import rfdetr

m = rfdetr.RFDETRSegMedium(); lado = m.model.resolution; red = m.model.model.cpu().eval().float(); red.export(); ref = Elementos(red, 30).eval()
fotos = sorted(p for p in Path(a.fotos).iterdir() if p.suffix.lower() in (".jpg", ".png"))[:4]; mal = 0; assert fotos
for nombre, u in {"CPU": ct.ComputeUnit.CPU_ONLY, "CPU+Neural Engine": ct.ComputeUnit.CPU_AND_NE, "todo": ct.ComputeUnit.ALL}.items():
    t = time.time(); ml = ct.models.MLModel(a.modelo, compute_units=u); vistos = bien = 0; iou = []
    for k, f in enumerate(fotos):
        im = Image.open(f).convert("RGB").resize((lado, lado), Image.BILINEAR); o = ml.predict({"image": im})
        if k == 0: print(f"{nombre}: carga y primera {time.time() - t:.1f} s"); t = time.time()
        with torch.no_grad(): s, c, g = (x.numpy() for x in ref(torch.from_numpy(np.asarray(im).copy()).permute(2, 0, 1)[None].float() / 255))
        for i in np.where(s > 0.5)[0]:
            vistos += 1; x = g[i] > 0
            j = max((q for q in range(len(o["scores"])) if o["labels"][q] == c[i] and o["scores"][q] > 0.3), key=lambda q: (x & (o["masks"][q] > 0)).sum() / max((x | (o["masks"][q] > 0)).sum(), 1), default=None)
            if j is not None: v = (x & (o["masks"][j] > 0)).sum() / max((x | (o["masks"][j] > 0)).sum(), 1); iou.append(v); bien += v > 0.8
    t = time.time(); [ml.predict({"image": im}) for _ in range(3)]
    print(f"  {bien} de {vistos} objetos iguales, IoU medio {np.mean(iou) if iou else 0:.3f}, {(time.time() - t) / 3 * 1000:.0f} ms por foto"); mal += not (vistos and bien >= 0.85 * vistos)
sys.exit(f"{mal} comprobaciones fallidas" if mal else 0)
