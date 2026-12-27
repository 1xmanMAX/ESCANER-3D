"""¿Gana XFeat (aprendido, Apache-2.0) a buscar parches con una pose inicial buena, en paredes lisas y con el cambio de campo entre la cámara principal y la ultra gran angular?
  python emparejado.py <ARKitScenes upsampling/Validation> --xfeat accelerated_features [--n 40]
Verdad exacta: las dos vistas salen de la misma foto real de 1920×1440 por un giro puro, como en una 360. A: 1008×756 con el campo recortado. B: con 1,7 veces menos aumento, girada, con otra exposición,
otro ruido, algo de desenfoque y JPEG. No hay paralaje, ni distorsión de lente, ni luz distinta de verdad: es un caso amable para todos. Se cuenta por celdas de 48 px de A: acierta si la mediana de
sus parejas cae a menos de 1,5 px (de B; entre paréntesis, 3 px); falla si a más de 4. A XFeat se le da A ya llevada a la escala y el
giro de B, como a los parches, y se le quita lo que se sale del mismo radio de búsqueda: los dos usan la pose inicial."""
import argparse, io, sys, time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

H, W, CEL = 756, 1008, 48


def vistas(im, rng, giro):
    h, w = im.shape[:2]; f0 = 1600.; K0 = np.array([[f0, 0, w / 2], [0, f0, h / 2], [0, 0, 1]]); KA = np.array([[1500., 0, W / 2], [0, 1500., H / 2], [0, 0, 1]]); KB = np.array([[1500 / 1.7, 0, W / 2], [0, 1500 / 1.7, H / 2], [0, 0, 1]])
    R = lambda v: cv2.Rodrigues(np.radians(v))[0]; RA, RB = R(rng.uniform(-2, 2, 3)), R(rng.normal(size=3) / 3**.5 * giro)
    def saca(K, R_, ganancia, ruido, borron):
        M = K @ R_ @ np.linalg.inv(K0); x = cv2.warpPerspective(im, M, (W, H), flags=cv2.INTER_AREA if K is KB else cv2.INTER_LINEAR, borderValue=(0, 0, 0)).astype(np.float32) / 255; ve = cv2.warpPerspective(np.ones((h, w), np.uint8), M, (W, H)) > 0
        x = cv2.GaussianBlur(x, (0, 0), borron) * ganancia; x = np.clip(x + rng.normal(size=x.shape) * ruido * np.sqrt(np.maximum(x, .02)), 0, 1) ** rng.uniform(.9, 1.1); b = io.BytesIO(); Image.fromarray((x * 255).astype(np.uint8)).save(b, "JPEG", quality=92); return np.asarray(Image.open(b)), M, ve
    A, MA, _ = saca(KA, RA, 1, .008, .5); B, MB, vB = saca(KB, RB, rng.uniform(.7, 1.3), .015, .7); return A, B, MB @ np.linalg.inv(MA), vB


def lleva(M, p): q = np.c_[p, np.ones(len(p))] @ M.T; return q[:, :2] / q[:, 2:]


def parches(A, B, Mi, p, radio, lado=21, corte=.8):
    """Correlación normalizada: el parche de A se lleva a la escala y el giro de B con la pose inicial y se busca alrededor; con subpíxel y vuelta atrás no hace falta: basta con que el máximo destaque."""
    g = lambda x: cv2.cvtColor(x, cv2.COLOR_RGB2GRAY).astype(np.float32); a, b = cv2.warpPerspective(g(A), Mi, (W, H), flags=cv2.INTER_AREA), g(B); q = lleva(Mi, p); r = lado // 2; o = []
    for (x, y), p_ in zip(q, p):
        xi, yi = int(round(x)), int(round(y))
        if not (r + radio < xi < W - r - radio - 1 and r + radio < yi < H - r - radio - 1): continue
        t = a[yi - r:yi + r + 1, xi - r:xi + r + 1]; z = b[yi - r - radio:yi + r + radio + 1, xi - r - radio:xi + r + radio + 1]
        if t.std() < 1.: continue
        c = cv2.matchTemplate(z, t, cv2.TM_CCOEFF_NORMED); j = np.unravel_index(c.argmax(), c.shape); v = c[j]
        if v < corte or min(j) == 0 or j[0] == c.shape[0] - 1 or j[1] == c.shape[1] - 1: continue
        lejos = c.copy(); lejos[max(j[0] - 3, 0):j[0] + 4, max(j[1] - 3, 0):j[1] + 4] = -1
        if lejos.max() > .97 * v: continue
        s = lambda l, m, n: .5 * (l - n) / min(l - 2 * m + n, -1e-6); dy, dx = s(c[j[0] - 1, j[1]], v, c[j[0] + 1, j[1]]), s(c[j[0], j[1] - 1], v, c[j[0], j[1] + 1]); o.append([*p_, x + j[1] - radio + dx, y + j[0] - radio + dy])
    return np.array(o).reshape(-1, 4)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("fotos"); ap.add_argument("--xfeat", required=True); ap.add_argument("--n", type=int, default=40); a = ap.parse_args(); sys.path.insert(0, a.xfeat)
    import torch
    from modules.xfeat import XFeat
    X = XFeat(weights=str(Path(a.xfeat) / "weights/xfeat.pt")); fs = sorted(Path(a.fotos).glob("*/wide/*.png")); rng = np.random.default_rng(0); fs = [fs[i] for i in rng.permutation(len(fs))[:a.n]]; T, ms = {}, {}
    for f in fs:
        im = np.asarray(Image.open(f).convert("RGB")); A, B, M, vB = vistas(im, rng, 6); gy = cv2.cvtColor(A, cv2.COLOR_RGB2GRAY).astype(np.float32); ten = lambda x: torch.from_numpy(x.copy()).permute(2, 0, 1)[None].float()
        A0 = cv2.warpPerspective(A, M, (W, H), flags=cv2.INTER_AREA); atras = lambda m: np.c_[lleva(np.linalg.inv(M), m[:, :2]), m[:, 2:]]; t0 = time.time(); u = X.match_xfeat_star(ten(A0), ten(B), top_k=8000); u = u[0] if isinstance(u, (list, tuple)) and len(u) == 1 else u; u = atras(np.concatenate([np.asarray(y) for y in u], 1) if isinstance(u, (list, tuple)) else np.asarray(u)); ms.setdefault("XFeat denso", []).append(time.time() - t0)
        t0 = time.time(); w = atras(np.concatenate([np.asarray(y) for y in X.match_xfeat(A0, B, top_k=4096)], 1)); ms.setdefault("XFeat", []).append(time.time() - t0)
        cy, cx = np.mgrid[CEL // 2:H:CEL, CEL // 2:W:CEL]; cel = np.stack([cx, cy], -1).reshape(-1, 2).astype(float); vis = [0 <= x < W and 0 <= y < H and vB[int(y), int(x)] for x, y in lleva(M, cel)]
        tex = np.array([cv2.GaussianBlur(gy, (0, 0), 1.5)[int(y) - 24:int(y) + 24, int(x) - 24:int(x) + 24].std() for x, y in cel]); d = np.arange(-16, 17, 16); malla = (cel[:, None] + np.stack(np.meshgrid(d, d), -1).reshape(-1, 2)).reshape(-1, 2)
        for e in (3, 10, 25):  # error de la pose inicial, en píxeles de B
            ang = rng.uniform(0, 2 * np.pi); Mi = np.array([[1, 0, e * np.cos(ang)], [0, 1, e * np.sin(ang)], [0, 0, 1]]) @ M; radio = int(1.6 * e + 3); t0 = time.time(); casos = {"Parches": parches(A, B, Mi, malla, radio)}; ms.setdefault(f"Parches ±{e}", []).append(time.time() - t0)
            for n, m in (("XFeat", w), ("XFeat denso", u)): casos[n] = m[np.linalg.norm(lleva(Mi, m[:, :2]) - m[:, 2:], axis=1) < radio]
            for n, m in casos.items():
                err = np.linalg.norm(lleva(M, m[:, :2]) - m[:, 2:], axis=1); c = (m[:, 1] // CEL).astype(int) * cx.shape[1] + (m[:, 0] // CEL).astype(int)
                for i in range(len(cel)):
                    if not vis[i]: continue
                    k = err[c == i]; T.setdefault((n, e, 0 if tex[i] < 3 else 1 if tex[i] < 12 else 2), []).append(0 if not len(k) else 1 if np.median(k) < 1.5 else 2 if np.median(k) > 4 else 3 if np.median(k) < 3 else 4)
    print(f"{len(fs)} parejas. Celdas con acierto % (a 3 px) / con fallo %"); print(f"{'':26s}" + "".join(f"{n:>20s}" for n in ("lisa", "normal", "con dibujo")))
    for e in (3, 10, 25):
        for n in ("Parches", "XFeat", "XFeat denso"): print(f"pose ±{e:2d} px {n:14s}" + "".join(f"{100 * np.mean(np.array(T[n, e, t]) == 1):6.0f} ({100 * np.mean(np.isin(T[n, e, t], (1, 3))):3.0f}) / {100 * np.mean(np.array(T[n, e, t]) == 2):4.1f}  " for t in range(3)))
    print("celdas:", [len(T["XFeat", 3, t]) for t in range(3)], " tiempos (s, 4 núcleos ocupados):", {k: round(float(np.median(v)), 2) for k, v in ms.items()})
