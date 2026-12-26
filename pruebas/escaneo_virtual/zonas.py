"""Pantallas onduladas, altura de la tableta y cables de la escena «escritorio».  python zonas.py <captura> LiDAR,LiDAR+afinar,relieve+afinar"""
import sys

import numpy as np
from scipy.spatial import cKDTree

D = sys.argv[1]; P = np.load(D + "/pantallas.npy").astype(float); T = np.load(D + "/verdad.npz")["triangulos"].astype(float)
# Cables: triángulos pequeños a menos de 7 mm de la mesa y lejos de portátil, tableta y pie.
c = T.mean(1); area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
fino = (c[:, 1] > 0.002) & (T[:, :, 1].max(1) < 0.0065) & (area < 2e-5); f = c[fino]
for m in sys.argv[2].split(","):
    v = np.load(f"{D}/malla_{m}.npz")["v"].astype(float); o = []
    for (c, u, w), n in zip(P, ("portátil", "monitor", "tableta")):
        a, b = np.linalg.norm(u), np.linalg.norm(w); k = np.cross(u, w) / (a * b); d = v - c; p, q = np.abs(d @ u / a), np.abs(d @ w / b); x = d[(p < a * .85) & (q < b * .85) & (np.abs(d @ k) < .015)]
        A = np.c_[x @ u / a, x @ w / b, np.ones(len(x))]; r = x @ k; e = 1000 * (r - A @ np.linalg.lstsq(A, r, rcond=None)[0]); o.append(f"{n} {e.std():.1f} (p95 {np.percentile(np.abs(e), 95):.1f})")
    z = np.abs(d[:, 1]) < .05; y = v[:, 1] * 1000; den, fue = z & (p < a * .8) & (q < b * .8), z & ((p > a + .025) | (q > b + .025)) & (p < a + .06) & (q < b + .06)
    alto = np.median(y[den]) - np.median(y[fue]); mesa = np.median(v[fue, 1]); g = f + [0, mesa, 0]; dist = cKDTree(v[v[:, 1] > mesa + 0.0015]).query(g)[0] if len(g) else np.array([np.nan])
    print(f"{m:18s} ondas en mm: {' · '.join(o)} | tableta {alto:.1f} mm de alto (real {c[1] * 1000:.1f}) | cables con relieve {100 * (dist < .003).mean():.0f} %")
