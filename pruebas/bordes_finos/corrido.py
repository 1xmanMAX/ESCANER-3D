"""Cuánto se corre lo pintado respecto a la foto, por zonas: python corrido.py <carpeta con fNNN.ppm y mNNN.ppm>…
Quitado, vista a vista, lo que se corre la imagen entera. En milésimas del ancho: en todo lo que tiene dibujo, y en la cuarta parte de canto más fuerte."""
import sys
from pathlib import Path

import cv2
import numpy as np

for d in map(Path, sys.argv[1:]):
    todo, canto, vistas = [], [], 0
    for f in sorted(d.glob("f*.ppm")):
        a, m = cv2.imread(str(f)), cv2.imread(str(d / f.name.replace("f", "m", 1))); e = 960 / a.shape[1]
        nada = ((m == [255, 0, 255]).all(-1) | (m == 0).all(-1)).astype(np.float32); a, m, nada = (cv2.resize(x, None, fx=e, fy=e, interpolation=cv2.INTER_AREA) for x in (a, m, nada)); a, m = (cv2.GaussianBlur(cv2.cvtColor(x, cv2.COLOR_BGR2GRAY), (0, 0), .7).astype(np.float32) for x in (a, m)); v, s = [], []
        for y in range(28, a.shape[0] - 28, 14):
            for x in range(28, a.shape[1] - 28, 14):
                q, p = np.s_[y - 14:y + 14, x - 14:x + 14], np.s_[y - 26:y + 26, x - 26:x + 26]
                if nada[p].any(): continue
                gx, gy = cv2.Sobel(a[q], 5, 1, 0) / 8, cv2.Sobel(a[q], 5, 0, 1) / 8; E = np.linalg.eigvalsh([[(gx * gx).mean(), (gx * gy).mean()], [(gx * gy).mean(), (gy * gy).mean()]])
                if E[0] < 2: continue  # con dibujo en una sola dirección no se sabe cuánto se corre
                c = cv2.matchTemplate(m[p], a[q], cv2.TM_CCOEFF_NORMED); _, k, _, (i, j) = cv2.minMaxLoc(c)
                if k < .75 or not (0 < i < 24 and 0 < j < 24): continue
                sub = lambda l, o, r: .5 * (l - r) / (l - 2 * o + r - 1e-9); v.append((i - 12 + sub(c[j, i - 1], c[j, i], c[j, i + 1]), j - 12 + sub(c[j - 1, i], c[j, i], c[j + 1, i]))); s.append(E[1])
        if len(v) < 15: continue
        r = np.hypot(*(np.array(v) - np.median(v, 0)).T) / .96; todo += list(r); canto += list(r[np.array(s) >= np.percentile(s, 75)]); vistas += 1
    P = lambda x: "%.2f / %.2f" % tuple(np.percentile(x, [50, 90])) if x else "—"; print(f"{d.parent.name}/{d.name:14s} {vistas} vistas, {len(todo)} sitios: todo {P(todo)} ‰, cantos {P(canto)} ‰", flush=True)
