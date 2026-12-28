"""La malla escaneada vive en los ejes de la deriva: aquí se lleva la verdad a ellos, encajándola en lo que rodea al portátil.
  python encaja.py <salida de portatil.py> <malla escaneada.ply> <salida: carpeta con exactas.txt, vistas.txt y pieza.ply en los ejes de la malla>"""
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent)); from portatil import E, P0, ply
S, M, O = map(Path, sys.argv[1:4]); O.mkdir(parents=True, exist_ok=True); b = M.read_bytes(); i = b.index(b"end_header\n") + 11; n = int(b[:i].split(b"element vertex ")[1].split()[0])
v = np.frombuffer(b, np.dtype([("p", "<f4", 3), ("r", "u1", 15)]), n, i)["p"].astype(float); rng = np.random.default_rng(0); X, N = [], []
for c, m, r, _, _ in E:
    for e in range(3):
        for s in (-1, 1): q = rng.uniform(-1, 1, (int(min(4e5, 4e6 * m[(e + 1) % 3] * m[(e + 2) % 3])) + 50, 3)) * m; q[:, e] = s * m[e]; X.append(q @ r.T + c); N.append(np.tile(r[:, e] * s, (len(q), 1)))
X, N = np.vstack(X), np.vstack(N); k = np.linalg.norm(X - P0 - [0, .1, 0], axis=1) < 1.2; X, N = X[k], N[k]; A = cKDTree(X); G = np.eye(4)  # G: malla → verdad
for vuelta in range(40):
    p = v @ G[:3, :3].T + G[:3, 3]; p = p[np.linalg.norm(p - P0 - [0, .1, 0], axis=1) < .9]; d, j = A.query(p, distance_upper_bound=.05); q = np.isfinite(d); p, d, j = p[q], d[q], j[q]
    w = 1 / (1 + (d / .004) ** 2); r = ((p - X[j]) * N[j]).sum(1); J = np.hstack([np.cross(p, N[j]), N[j]]); x = -np.linalg.solve((J * w[:, None]).T @ J + 1e-6 * np.eye(6), (J * w[:, None]).T @ r)
    a = np.linalg.norm(x[:3]); K = np.array([[0, -x[2], x[1]], [x[2], 0, -x[0]], [-x[1], x[0], 0]]); R = np.eye(3) + (np.sin(a) / a * K + (1 - np.cos(a)) / a**2 * K @ K if a > 1e-12 else 0); D = np.eye(4); D[:3, :3] = R; D[:3, 3] = x[3:]; G = D @ G
I = np.linalg.inv(G); print("encaje: distancia mediana al exacto", round(1000 * np.median(np.abs(r)), 2), "mm")
esc = lambda f, T: (O / f).write_text("\n".join(" ".join(map(str, (I @ t).T.ravel())) for t in T)); esc("exactas.txt", np.load(S / "exactas.npy")); esc("vistas.txt", [np.array(l.split(), float).reshape(4, 4).T for l in open(S / "vistas/vistas.txt")])
b = (S / "pieza.ply").read_bytes(); i = b.index(b"end_header\n") + 11; n = int(b[:i].split(b"element vertex ")[1].split()[0]); f = int(b[:i].split(b"element face ")[1].split()[0]); q = np.frombuffer(b, np.dtype([("p", "<f4", 3), ("r", "u1", 15)]), n, i)["p"]; t = np.frombuffer(b, np.dtype([("n", "u1"), ("i", "<u4", 3)]), f, i + 27 * n)["i"]; ply(O / "pieza.ply", q @ I[:3, :3].T + I[:3, 3], t)
