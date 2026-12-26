"""Giro, sitio y cobertura de cada pantalla de «escritorio».  python pantalla.py <captura> LiDAR,actual   (lee malla_<nombre>.npz)
Cubierto: parte del cristal con malla a menos de 3 y de 5 mm de él. Giro y sitio: del plano que mejor encaja con lo que hay a menos de 2,5 cm, frente al exacto."""
import sys

import numpy as np
from scipy.spatial import cKDTree

D = sys.argv[1]; P = np.load(D + "/pantallas.npy").astype(float); s = np.linspace(-.92, .92, 120); rng = np.random.default_rng(0)
cam = np.array([0, 0.5, 1.0])  # delante de las pantallas y por encima de la mesa
for m in sys.argv[2].split(","):
    z = np.load(f"{D}/malla_{m}.npz"); v, t = z["v"].astype(float), z["t"].astype(int); o = []
    for (c, u, w), n in zip(P, ("portátil", "monitor", "tableta")):
        a, b = np.linalg.norm(u), np.linalg.norm(w); k = np.cross(u, w) / (a * b); q = v[t]; k = k if k @ cam > c @ k else -k; d = q.mean(1) - c
        T = q[(np.abs(d @ u / a) < 1.1 * a) & (np.abs(d @ w / b) < 1.1 * b) & (np.abs(d @ k) < .04) & (np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]) @ k > 0)]  # solo la cara de delante
        area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1); i = rng.choice(len(T), 150000, p=area / area.sum()); x, y = rng.random((2, len(i), 1)); g = x + y > 1; x, y = np.where(g, 1 - x, x), np.where(g, 1 - y, y)
        p = T[i, 0] + x * (T[i, 1] - T[i, 0]) + y * (T[i, 2] - T[i, 0]); r = (c + s[:, None, None] * u + s[None, :, None] * w).reshape(-1, 3); dist = cKDTree(p).query(r)[0]
        d = p - c; X, Y, H = d @ u / a, d @ w / b, d @ k; e = (np.abs(X) < .85 * a) & (np.abs(Y) < .85 * b) & (np.abs(H) < .025); A = np.c_[X, Y, np.ones(len(X))][e]; H = H[e]; ok = np.ones(len(H), bool)
        for _ in range(6): q = np.linalg.lstsq(A[ok], H[ok], rcond=None)[0]; h = H - A @ q; ok = np.abs(h) < max(2.5 * np.median(np.abs(h)), .001)
        o.append(f"{n}: giro {np.degrees(np.arctan(np.hypot(*q[:2]))):.1f}°, sitio {1000 * q[2]:+.1f} mm, cubierto {100 * (dist < .003).mean():.0f} / {100 * (dist < .005).mean():.0f} %")
    print(f"{m:10s} " + " | ".join(o))
