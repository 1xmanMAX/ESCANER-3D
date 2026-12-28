"""Qué queda de los bordes finos: python mide.py <salida de portatil.py> <salida de textura_bordes>…
Por variante, juntando las vistas nuevas de frente: parte del marco negro que sale oscura («marco»), parte de él donde hay malla de la tapa («forma»: a menos de 2 cm de lo exacto),
parte del canto de aluminio con su color, y cuántos mm se corre lo pintado en la tapa (mediana y 90 %). «Sin lo común»:
quitado lo que se corre la vista entera, que es del encaje con la verdad y no se ve."""
import sys
from pathlib import Path

import cv2
import numpy as np

S = Path(sys.argv[1])


def corre(a, b, m, z):
    """Corrimiento local, en mm, donde hay dibujo dentro de la máscara."""
    r = []; a, b = (cv2.cvtColor(x, cv2.COLOR_BGR2GRAY).astype(np.float32) for x in (a, b))
    for y in range(24, a.shape[0] - 40, 24):
        for x in range(24, a.shape[1] - 40, 24):
            q = np.s_[y - 16:y + 16, x - 16:x + 16]
            if m[q].mean() < .95 or a[q].std() < 12: continue
            p = np.s_[y - 24:y + 24, x - 24:x + 24]; c = cv2.matchTemplate(b[p], a[q], cv2.TM_CCOEFF_NORMED); _, v, _, (i, j) = cv2.minMaxLoc(c)
            if v > .6: r.append(np.array([i - 8, j - 8]) * z[y, x] / 1.4)
    return r


for d in map(Path, sys.argv[2:]):
    n = np.zeros(6); e, g = [], []
    for i in range(6):
        f, c, z = cv2.imread(str(S / f"vistas/f{i}.png")), cv2.imread(str(S / f"vistas/c{i}.png"), 0), np.load(S / f"vistas/z{i}.npy"); zm = np.fromfile(d / f"z{i}.f32", np.float32).reshape(z.shape)
        mar, alu = c == 1, c == 3; n[:2] += mar.sum(), (np.abs(zm - z) < .02)[mar].sum()
        if (d / f"m{i}.ppm").exists():
            m = cv2.imread(str(d / f"m{i}.ppm")); l = m.max(-1); vacio = (m == [255, 0, 255]).all(-1); n[2] += ((l < 75) & ~vacio)[mar].sum(); n[3:5] += alu.sum(), ((np.abs(m.astype(int) - f).max(-1) < 40) & ~vacio)[alu].sum(); v = corre(f, m, np.isin(c, (1, 2, 3)), z); e += [np.hypot(*x) for x in v]; g += [np.hypot(*(x - np.median(v, 0))) for x in v]
    print(f"{d.name:26s} marco {100 * n[2] / n[0]:5.1f} %  forma {100 * n[1] / n[0]:5.1f} %  canto {100 * n[4] / max(n[3], 1):5.1f} %  corrido {np.median(e) if e else np.nan:.1f} / {np.percentile(e, 90) if e else np.nan:.1f} mm; sin lo común {np.median(g) if g else np.nan:.1f} / {np.percentile(g, 90) if g else np.nan:.1f} ({len(e)})")
