"""¿Por qué la verdad proyectada de MobileBrick no cae sobre la foto? Semejanza por foto del contorno de su máscara al contorno real (contorno.py).
  python corrimiento.py <caso>…      caso: images, z (máscaras), c (contornos corregidos), sparse/0/cameras.txt
Un contorno inflado es igual en todo el borde; una escala crece con la distancia al centro del objeto: se separan ajustando los dos a la vez.
Focal: el centro del objeto se aleja del centro de la imagen en proporción a su distancia. Tamaño o distancia: escala distinta de 1 sin moverse. Pose: lo demás."""
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree

for C in map(Path, sys.argv[1:]):
    K = {int(l.split()[0]) - 1: list(map(float, l.split()[4:8])) for l in open(C / "sparse/0/cameras.txt") if l[0] != "#"}; R, I_ = [], []
    for f in sorted((C / "c").glob("*.pgm")):
        a, b = (cv2.imread(str(C / d / f.name), 0) for d in "zc"); h, w = a.shape; p = lambda m: np.vstack([q[:, 0] for q in cv2.findContours((m > 0).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0] if len(q) > 200]).astype(float)
        if (a > 0).sum() < 2000 or (b > 0).sum() < 2000: continue
        A, B = p(a), p(b); en = lambda q: q[((q > 4) & (q < [w - 5, h - 5])).all(1)]
        if len(en(A)) < .98 * len(A): continue  # objeto cortado por el borde de la foto
        c = A.mean(0); X = A.copy(); s, t, g = 1.0, np.zeros(2), 0.0; tree = cKDTree(B); antes = np.median(tree.query(A)[0])
        for _ in range(60):
            d, i = tree.query(X); u = d < max(np.percentile(d, 75), 1); P, Q = A[u] - c, B[i[u]] - c; Pm, Qm = P.mean(0), Q.mean(0); z = ((P - Pm) @ [1, 1j]).conj() @ ((Q - Qm) @ [1, 1j]) / ((P - Pm) ** 2).sum()
            s, g = abs(z), np.angle(z); M = s * np.array([[np.cos(g), -np.sin(g)], [np.sin(g), np.cos(g)]]); t = Qm - M @ Pm; X = (A - c) @ M.T + t + c
        # Desvío hacia fuera en cada punto del borde = inflado + (escala − 1) · (posición · normal), con desplazamiento y giro libres.
        dt = cv2.distanceTransform((a == 0).astype(np.uint8), 2, 5) - cv2.distanceTransform((a > 0).astype(np.uint8), 2, 5); dt = cv2.GaussianBlur(dt, (0, 0), 4); gy, gx = np.gradient(dt); q = A[::3]; i = q.astype(int); n = np.stack([gx[i[:, 1], i[:, 0]], gy[i[:, 1], i[:, 0]]], 1); ln = np.linalg.norm(n, axis=1); si = ln > .7; q, n = q[si], n[si] / ln[si, None]
        db = cv2.distanceTransform((b == 0).astype(np.uint8), 2, 5) - cv2.distanceTransform((b > 0).astype(np.uint8), 2, 5); j = q.astype(int); y_ = -db[j[:, 1], j[:, 0]]; r_ = q - c; F = np.stack([np.ones(len(q)), (r_ * n).sum(1), n[:, 0], n[:, 1], r_[:, 0] * n[:, 1] - r_[:, 1] * n[:, 0]], 1); wt = np.ones(len(q))
        for _ in range(30): sol = np.linalg.lstsq(F * wt[:, None], y_ * wt, rcond=None)[0]; e_ = abs(y_ - F @ sol); wt = 1 / np.sqrt(np.maximum(e_ / 1.5, 1)) * (e_ < 12)
        I_.append(sol[:2])
        k = K[int(f.stem)]; R.append([s, *t, *(c - [k[2], k[3]]), np.degrees(g), antes, np.median(tree.query(X)[0])])
    R = np.array(R); s, t, o = R[:, 0], R[:, 1:3], R[:, 3:5]; e = 100 * (np.median(s) - 1); ee = 100 * 1.25 * np.median(abs(s - np.median(s))) * 1.48 / np.sqrt(len(s))
    x, y = np.hstack([o - np.median(o, 0)]).ravel(), (t - np.median(t, 0)).ravel(); wg = np.ones(len(x))
    for _ in range(30): f = (wg * x * y).sum() / (wg * x * x).sum(); r = y - f * x; m = 1.48 * np.median(abs(r)); wg = 1 / np.maximum(abs(r) / m, 1)
    ef = 1.25 * m / np.sqrt((x**2).sum())
    I2 = np.array(I_); m2 = np.median(I2, 0); e2 = 1.25 * 1.48 * np.median(abs(I2 - m2), 0) / np.sqrt(len(I2))
    print(f"{C.name:13s} separados: inflado {m2[0]:+.1f} ± {e2[0]:.1f} px · escala {100 * m2[1]:+.2f} ± {100 * e2[1]:.2f} %")
    print(f"{C.name:13s} {len(R)} fotos · contorno a {np.median(R[:, 6]):.1f} px, tras la semejanza {np.median(R[:, 7]):.1f} · escala {e:+.2f} ± {ee:.2f} % · focal (pendiente) {100 * f:+.2f} ± {100 * ef:.2f} % · desplazamiento medio {np.median(t[:, 0]):+.1f}, {np.median(t[:, 1]):+.1f} px; por foto {np.median(np.linalg.norm(t, axis=1)):.1f} · objeto a {np.median(np.linalg.norm(o, axis=1)):.0f} px del centro")
