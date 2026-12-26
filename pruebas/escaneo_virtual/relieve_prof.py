"""Error de las profundidades de relieve (relieve.bin, con guarda=1) solo en el objeto y foto a foto: lo que miden las fotos y lo que queda de la guía.
  python relieve_prof.py <captura> <prof.bin> [--dibuja 3 salida.png]"""
import argparse
from pathlib import Path
import numpy as np
from PIL import Image

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("bin"); ap.add_argument("--dibuja", nargs=2); a = ap.parse_args(); D = Path(a.captura)
b = Path(a.bin).read_bytes(); c = np.load(D / "camaras.npz"); k, P = c["k"], c["cam_a_mundo"]; g = np.load(D / "verdad.npz")["triangulos"].reshape(-1, 3); lo, hi = g.min(0), g.max(0)
i = n = 0; E, G, C = [], [], []
while i < len(b):
    w, h = np.frombuffer(b, np.uint32, 2, i); i += 8; z = np.frombuffer(b, np.float32, w * h, i).reshape(h, w); i += 4 * w * h; q = np.frombuffer(b, np.uint8, w * h, i).reshape(h, w); i += w * h; m = np.where(q < 2, z, 0); z = np.where(q == 2, z, 0)
    d = np.load(D / f"prof_{n:03}.npy"); s = d.shape[1] / w; y, x = np.mgrid[0:h, 0:w]; yy, xx = ((y + .5) * s).astype(int), ((x + .5) * s).astype(int); t = d[yy, xx]
    X = np.stack([(xx + .5 - k[2]) / k[0], (yy + .5 - k[3]) / k[1], np.ones_like(t)], -1) * t[..., None] @ P[n][:3, :3].T + P[n][:3, 3]
    ob = ((X > lo - .005) & (X < hi + .005)).all(-1) & (X[..., 1] > lo[1] + .012) & (t > 0)
    e, f = np.abs(z - t) * 1000, np.abs(np.where(np.isfinite(m), m, 9) - t) * 1000; E.append(np.where(z > 0, e, np.nan)[ob]); G.append(f[ob])
    if a.dibuja and int(a.dibuja[0]) == n:
        im = np.asarray(Image.open(D / f"foto_{n:03}.png").convert("RGB").resize((w, h)))
        col = lambda e, ok: np.where((ok & ob)[..., None], np.stack([np.clip(e / 5, 0, 1), np.clip(1 - np.abs(e / 5 - .5) * 2, 0, 1), np.clip(1 - e / 5, 0, 1)], -1) * 255, 40).astype(np.uint8)
        Q = np.concatenate([im, col(f, np.isfinite(m)), col(e, z > 0)], 1); j = np.where(ob); y0, y1, x0, x1 = max(j[0].min() - 8, 0), j[0].max() + 8, max(j[1].min() - 8, 0), j[1].max() + 8
        Image.fromarray(np.concatenate([Q[y0:y1, x0 + q * w:x1 + q * w] for q in range(3)], 1)).resize(((x1 - x0) * 9, (y1 - y0) * 3), 0).save(a.dibuja[1])
    n += 1
E, G = np.concatenate(E), np.concatenate(G); v = ~np.isnan(E); r = lambda e: f"mediana {np.median(e):5.2f}  p90 {np.percentile(e, 90):6.1f} mm  <2 mm {100 * (e < 2).mean():4.1f} %  >1 cm {100 * (e > 10).mean():4.1f} %"
print(f"{D.name:13s} fotos: {r(E[v])}  miden {100 * v.mean():.1f} %\n{'':13s} guía en lo demás: {r(G[~v])}")
