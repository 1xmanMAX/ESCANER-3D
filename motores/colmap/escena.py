"""Mesa con dibujo y dos cajas, fotografiadas alrededor, con cámaras conocidas: para probar el puente sin datos de nadie.
  python escena.py CARPETA              escribe images/ (24 fotos de 1200×900) y verdad.npz
  python escena.py CARPETA --comprueba  compara sparse/0 con la verdad (hasta 2 mm a 1 m y 0,2 % de la focal; en Linux salen 0,3 mm y 0,0 %); falla si no cumple"""
import sys
from pathlib import Path
import numpy as np

D, W, H, F, N = Path(sys.argv[1]), 1200, 900, 1000.0, 24


def ruido(a, b, s):
    g = np.random.default_rng(s).random((256, 256)); i, j = np.floor(a).astype(int), np.floor(b).astype(int); u, v = a - i, b - j; q = lambda x, y: g[x % 256, y % 256]
    return (q(i, j) * (1 - u) + q(i + 1, j) * u) * (1 - v) + (q(i, j + 1) * (1 - u) + q(i + 1, j + 1) * u) * v


def pinta(o, d):
    z, c = np.full(d.shape[:-1], np.inf), np.zeros(d.shape[:-1])
    def plano(e, k, dentro, s):
        nonlocal z, c
        with np.errstate(divide="ignore", invalid="ignore"): t = (k - o[e]) / d[..., e]
        t = np.where(np.isfinite(t), t, -1); p = o + d * t[..., None]; a, b = p[..., (e + 1) % 3], p[..., (e + 2) % 3]; ok = (t > 1e-6) & (t < z) & dentro(a, b)
        a, b = a[ok], b[ok]; c[ok] = .4 * ruido(a * 30, b * 30, s) + .6 * ruido(a * 110, b * 110, s + 50); z = np.where(ok, t, z)
    plano(1, 0.0, lambda a, b: np.ones(a.shape, bool), 1)
    for k, (m, h) in enumerate([((-.15, .1, 0), (.08, .1, .12)), ((.18, .06, .08), (.1, .06, .07))]):
        for e in range(3):
            for g in (-1, 1): x, y = (e + 1) % 3, (e + 2) % 3; plano(e, m[e] + g * h[e], lambda a, b: (abs(a - m[x]) <= h[x]) & (abs(b - m[y]) <= h[y]), 10 * k + 2 * e + (g > 0) + 3)
    return c


def camaras():
    for i in range(N):
        a = 2 * np.pi * i / N; o = np.array([.9 * np.sin(a), .5 + .15 * np.sin(3 * a), .9 * np.cos(a)]); z = np.array([0, .05, 0]) - o; z /= np.linalg.norm(z); x = np.cross(z, [0, 1, 0]); x /= np.linalg.norm(x); yield o, np.stack([x, np.cross(z, x), z])


if "--comprueba" in sys.argv:
    g = np.array([o for o, _ in camaras()]); c = {}
    for l in (D / "sparse/0/images.txt").read_text().splitlines():
        q = l.split()
        if len(q) == 10 and q[0] != "#": w, x, y, z = map(float, q[1:5]); R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]); c[int(q[9][:5])] = -R.T @ np.array(q[5:8], float)
    k = sorted(c); a, b = np.array([c[i] for i in k]), g[k]; A, B = a - a.mean(0), b - b.mean(0); U, S, V = np.linalg.svd(A.T @ B); s = np.array([1, 1, np.sign(np.linalg.det(U @ V))]); R = (U * s) @ V; e = np.linalg.norm((S * s).sum() / (A**2).sum() * A @ R - B, axis=1).max(); f = float((D / "sparse/0/cameras.txt").read_text().split()[4])
    print(f"{len(k)} de {N} fotos, peor cámara a {1000 * e:.2f} mm de su sitio (a ~1 m), focal {f:.1f} (es {F:.0f})"); sys.exit(0 if len(k) == N and e < .002 and abs(f / F - 1) < .002 else 1)

from PIL import Image
HUELLA = [[128.13, 7.49], [127.63, 6.49], [127.31, 6.47], [127.12, 6.66], [127.66, 7.74], [117.51, 7.6], [110.28, 6.56], [117.59, 7.62], [127.61, 7.7], [128.31, 6.64], [128.18, 6.44], [128.01, 6.49], [127.55, 7.49], [118.61, 7.49], [111.71, 6.85], [118.11, 7.72], [127.63, 7.66], [127.35, 6.44], [127.31, 6.15], [127.6, 6.47], [127.65, 7.71], [118.32, 7.74], [111.73, 6.89], [118.48, 7.5]]
(D / "images").mkdir(parents=True, exist_ok=True); u, v = np.meshgrid((np.arange(W) + .5 - W / 2) / F, (np.arange(H) + .5 - H / 2) / F)
s = []
for i, (o, R) in enumerate(camaras()): c = 255 * pinta(o, np.stack([u, v, np.ones_like(u)], -1) @ R); s.append([c.mean(), np.abs(np.diff(c)).mean()]); Image.fromarray(c.astype(np.uint8)).convert("RGB").save(D / f"images/{i:05}.jpg", quality=95)
# Si el ordenador no pinta lo mismo (brillo y dibujo medios de cada foto, como salen en Linux), el fallo no es de COLMAP.
q = np.max(np.abs(np.array(s) - HUELLA), axis=1) if len(HUELLA) else [0]; print("escena:", np.round(s, 2).tolist() if max(q) > .02 else "la de siempre"); sys.exit(4 if max(q) > .02 else 0)
