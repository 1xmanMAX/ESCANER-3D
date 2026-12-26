"""PSNR, SSIM y LPIPS (AlexNet) de las vistas apartadas que guarda `cargo run --release --example volumen`.
  python aspecto.py <salida> [<salida>…]      fNNN.ppm = foto, vNNN.ppm = volumen, mNNN.ppm = malla con textura, bNNN.ppm = partida con textura
Magenta en m/b = sin superficie. Solo cuentan los píxeles de la zona (zNNN.pgm si existe); donde el método no tiene nada, cuenta como gris."""
import sys
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from scipy.ndimage import uniform_filter

torch.set_num_threads(2)
try:
    import lpips
    red = lpips.LPIPS(net="alex", spatial=True, verbose=False)
except Exception as e:
    red = None; print("sin LPIPS:", e)


def ssim(a, b):
    f = lambda x: uniform_filter(x, (7, 7, 0)); ma, mb = f(a), f(b); va, vb, c = f(a * a) - ma**2, f(b * b) - mb**2, f(a * b) - ma * mb
    return ((2 * ma * mb + 1e-4) * (2 * c + 9e-4) / ((ma**2 + mb**2 + 1e-4) * (va + vb + 9e-4))).mean(2)


for d in map(Path, sys.argv[1:]):
    for q, n in (("b", "partida con textura"), ("m", "malla con textura"), ("v", "volumen")):
        r = []
        for f in sorted(d.glob("f*.ppm")):
            p = d / f.name.replace("f", q, 1)
            if not p.exists(): continue
            a, b = (np.asarray(Image.open(x).convert("RGB"), np.float32) / 255 for x in (f, p)); z = d / f.name.replace("f", "z", 1).replace("ppm", "pgm")
            m = np.asarray(Image.open(z)) > 0 if z.exists() else np.ones(a.shape[:2], bool); b = np.where((b == [1, 0, 1]).all(2, keepdims=True), 0.5, b)
            b = np.where(m[..., None], b * ((a * b)[m].sum(0) / (b * b)[m].sum(0)), a).clip(0, 1).astype(np.float32); x = [10 * np.log10(1 / ((a - b)[m] ** 2).mean()), ssim(a, b)[m].mean(), np.nan]
            if red:
                t = lambda i: torch.from_numpy(i).permute(2, 0, 1)[None] * 2 - 1
                with torch.no_grad(): x[2] = red(t(a), t(b))[0, 0].numpy()[m].mean()
            r.append(x)
        if r: print(f"{d.name:10s} {n:20s} PSNR {np.mean(r, 0)[0]:5.2f}  SSIM {np.mean(r, 0)[1]:.3f}  LPIPS {np.mean(r, 0)[2]:.3f}")
