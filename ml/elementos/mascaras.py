"""Pasa RF-DETR-Seg por unas fotos y guarda lo que ve, para probar core/src/elementos.rs sin un iPhone.
  (rfdetr deja los pesos en la carpeta desde la que se ejecuta: hacedlo fuera del repositorio)
  python mascaras.py <carpeta con foto_NNN.png> [--umbral 0.2]  → <carpeta>/elementos.npz: foto, clase, nota y máscara (N, 108, 108, logits)"""
import argparse
import warnings
from collections import defaultdict
from pathlib import Path

import numpy as np
import torch
from PIL import Image

from convert_coreml import Elementos

NOMBRES = {44: "botella", 46: "copa", 47: "taza", 51: "cuenco", 62: "silla", 63: "sofá", 65: "cama", 67: "mesa", 72: "pantalla", 73: "portátil", 74: "ratón", 75: "mando", 76: "teclado", 77: "móvil", 84: "libro", 86: "jarrón", 88: "peluche"}

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("carpetas", nargs="+"); ap.add_argument("--umbral", type=float, default=0.2)
a = ap.parse_args(); warnings.filterwarnings("ignore")
import rfdetr
m = rfdetr.RFDETRSegMedium(); red = m.model.model.cpu().eval().float(); red.export(); e = Elementos(red, 30).eval(); n = m.model.resolution
for d in a.carpetas:
    out, ve = [], defaultdict(list)
    for i, f in enumerate(sorted(Path(d).glob("foto_*.png"))):
        x = torch.from_numpy(np.asarray(Image.open(f).convert("RGB").resize((n, n), Image.BILINEAR)).copy()).permute(2, 0, 1)[None].contiguous() / 255
        with torch.no_grad(): s, c, k = e(x)
        for s, c, k in zip(s.numpy(), c.numpy(), k.numpy()):
            if s >= a.umbral: out.append((i, c, s, k)); ve[NOMBRES.get(int(c), int(c))].append(s)
    np.savez_compressed(Path(d) / "elementos.npz", foto=np.array([o[0] for o in out]), clase=np.array([o[1] for o in out]), nota=np.array([o[2] for o in out], np.float32), mascara=np.array([o[3] for o in out], np.float16))
    print(Path(d).name, {k: (len(v), round(float(np.mean(v)), 2)) for k, v in sorted(ve.items(), key=lambda t: -len(t[1]))}, flush=True)
