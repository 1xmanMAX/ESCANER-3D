"""PSNR, SSIM, LPIPS (AlexNet) y nitidez de las vistas apartadas que guarda `cargo run --release --example volumen`.
  python aspecto.py <salida> [<salida>…]      fNNN.ppm = foto, vNNN.ppm = volumen, mNNN.ppm = malla con textura, bNNN.ppm = partida con textura
Magenta en m/b = sin superficie. `--centra`: corre antes cada vista hasta 16 px para que case con la foto.
Solo cuentan los píxeles de la zona (zNNN.pgm si existe); donde el método no tiene nada, cuenta como gris."""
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


def nitidez(a, b, m, hueco):
    """Energía del gradiente del modelo entre la de la foto, lejos de huecos. Más de 1: más nítido que la foto apartada, que puede estar movida."""
    m = m & (uniform_filter(hueco.astype(np.float32), 9) < 1e-6); m = m & (uniform_filter(m.astype(np.float32), 5) > 0.999); g = lambda x: sum(np.diff(x.mean(2), axis=k, append=0 if k else 0) ** 2 for k in (0, 1)); return g(b)[m].sum() / g(a)[m].sum()


def centra(a, b, m, r=16):
    """Corre `b` lo que mejor la hace casar con `a`: un desplazamiento uniforme no se ve, y PSNR lo castiga."""
    ga, gb = a.mean(2)[::2, ::2], b.mean(2)[::2, ::2]; h, w = ga.shape; c = np.fft.irfft2(np.fft.rfft2(ga - ga.mean()) * np.conj(np.fft.rfft2(gb - gb.mean())), (h, w)); k = r // 2; v = np.roll(c, (k, k), (0, 1))[: 2 * k + 1, : 2 * k + 1]; y, x = np.unravel_index(v.argmax(), v.shape); dy, dx = 2 * (y - k), 2 * (x - k)
    b, m2 = np.roll(b, (dy, dx), (0, 1)), m.copy(); m2[: max(dy, 0)] = m2[:, : max(dx, 0)] = False
    if dy < 0: m2[dy:] = False
    if dx < 0: m2[:, dx:] = False
    return b, m2


CENTRA = "--centra" in sys.argv
for d in map(Path, [x for x in sys.argv[1:] if x[0] != "-"]):
    for q, n in (("b", "partida con textura"), ("m", "malla con textura"), ("v", "volumen")):
        r = []
        for f in sorted(d.glob("f*.ppm")):
            p = d / f.name.replace("f", q, 1)
            if not p.exists(): continue
            a, b = (np.asarray(Image.open(x).convert("RGB"), np.float32) / 255 for x in (f, p)); z = d / f.name.replace("f", "z", 1).replace("ppm", "pgm")
            m = np.asarray(Image.open(z)) > 0 if z.exists() else np.ones(a.shape[:2], bool); b, m = centra(a, b, m) if CENTRA else (b, m); h = (b == [1, 0, 1]).all(2); b = np.where(h[..., None], 0.5, b)
            b = np.where(m[..., None], b * ((a * b)[m].sum(0) / (b * b)[m].sum(0)), a).clip(0, 1).astype(np.float32); x = [10 * np.log10(1 / ((a - b)[m] ** 2).mean()), ssim(a, b)[m].mean(), np.nan, nitidez(a, b, m, h), 100 * h[m].mean()]
            if red:
                t = lambda i: torch.from_numpy(i).permute(2, 0, 1)[None] * 2 - 1
                with torch.no_grad(): x[2] = red(t(a), t(b))[0, 0].numpy()[m].mean()
            r.append(x)
        if r: print(f"{d.parent.name}/{d.name:10s} {n:20s} PSNR {np.mean(r, 0)[0]:5.2f}  SSIM {np.mean(r, 0)[1]:.3f}  LPIPS {np.mean(r, 0)[2]:.3f}  nitidez {np.mean(r, 0)[3]:.2f}  huecos {np.mean(r, 0)[4]:.1f} %")
