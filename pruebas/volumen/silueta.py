"""Cuánto sobresale la malla de la silueta real, en mm (con lo que escribe examples/bordes_real.rs).
  python silueta.py <salida de bordes_real> <máscaras> <mm por píxel>"""
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt as edt

S, M, k = Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]); f, n = [], 0
for s in sorted(S.glob("s*.pgm")):
    a = np.asarray(Image.open(s)) > 0; m = np.asarray(Image.open(M / f"{int(s.stem[1:]):05}.pgm")) > 0
    if not m.any(): continue
    d = edt(~m); f.append(d[a & ~m]); n += (m & (edt(m) <= 1)).sum()
f = np.concatenate(f) * k
print(f"grosor medio del sobrante {len(f) * k / n:.2f} mm de contorno · distancia p50 {np.percentile(f, 50):.2f}, p95 {np.percentile(f, 95):.2f} mm · a más de 2 mm, {100 * (f > 2).mean():.0f} % del sobrante")
