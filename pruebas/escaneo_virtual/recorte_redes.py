"""Recortes con redes abiertas y afinados con la foto, para compararlos con los de Vision (recorte_vision.py mide).
  python recorte_redes.py <carpeta con fotos/> <recortes> [--modnet modnet.onnx] [--birefnet birefnet_lite.onnx] [--afina persona,objeto]
MODNet (Apache-2.0, 6,5 M de parámetros), BiRefNet_lite (MIT, 44 M). «_gf»: filtro guiado (He, 2013). «_cf»: recorte cerrado (Levin, 2008; pymatting, MIT) con la franja dudosa de 12 px a cada lado."""
import argparse, time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image


def guiado(I, p, r=8, e=1e-4):
    """Filtro guiado en color: el recorte sigue los colores de la foto en cada ventana."""
    b = lambda x: cv2.blur(x, (2 * r + 1, 2 * r + 1)); mI, mp = b(I), b(p); c = b(I * p[..., None]) - mI * mp[..., None]; S = np.stack([b(I[..., i] * I[..., j]) - mI[..., i] * mI[..., j] for i in range(3) for j in range(3)], -1).reshape(*p.shape, 3, 3) + e * np.eye(3)
    a = np.linalg.solve(S, c[..., None])[..., 0]; return np.clip((b(a) * I).sum(-1) + b(mp - (a * mI).sum(-1)), 0, 1)


def cerrado(I, p, r=12):
    from pymatting import estimate_alpha_cf
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)); m = (p > .5).astype(np.uint8); t = np.full(p.shape, .5); t[cv2.erode(m, k) > 0] = 1; t[cv2.dilate(m, k) == 0] = 0
    if not ((t == 1).any() and (t == 0).any()): return p  # sin núcleo seguro de persona o de fondo, se queda como está
    return np.clip(estimate_alpha_cf(I.astype(np.float64), t), 0, 1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("datos", type=Path); ap.add_argument("recortes", type=Path); ap.add_argument("--modnet"); ap.add_argument("--birefnet"); ap.add_argument("--birefnet512", help="la misma red exportada a 512×512; «_zoom»: segunda pasada solo con la caja de la persona"); ap.add_argument("--afina", default=""); ap.add_argument("--sin-cf", action="store_true", help="solo el filtro guiado: el recorte cerrado tarda decenas de segundos por foto"); a = ap.parse_args(); a.recortes.mkdir(exist_ok=True); redes, ms = {}, {}
    if a.modnet or a.birefnet or a.birefnet512:
        import onnxruntime as ort
        redes = {n: ort.InferenceSession(p, providers=["CPUExecutionProvider"]) for n, p in (("modnet", a.modnet), ("birefnet", a.birefnet), ("birefnet512", a.birefnet512)) if p}
    for f in sorted((a.datos / "fotos").glob("*.png")):
        I = np.asarray(Image.open(f).convert("RGB")).astype(np.float32) / 255; h, w = I.shape[:2]; M = {}
        def pasa(n, s, I):
            h, w = I.shape[:2]
            if n == "modnet": e = 512 / min(h, w); H, W, m, d = round(h * e / 32) * 32, round(w * e / 32) * 32, .5, .5
            else: H, W = s.get_inputs()[0].shape[2:]; m, d = np.float32([.485, .456, .406]), np.float32([.229, .224, .225])
            t = time.time(); y = s.run(None, {s.get_inputs()[0].name: ((cv2.resize(I, (W, H), interpolation=cv2.INTER_AREA if H < h else cv2.INTER_LINEAR) - m) / d).transpose(2, 0, 1)[None].astype(np.float32)})[-1].squeeze(); ms.setdefault(n, []).append(time.time() - t)
            y = 1 / (1 + np.exp(-y)) if y.min() < -.01 or y.max() > 1.01 else y; return cv2.resize(y.astype(np.float32), (w, h), interpolation=cv2.INTER_LINEAR).clip(0, 1)
        for n, s in redes.items():
            M[n] = pasa(n, s, I); y, x = np.where(M[n] > .5)
            if n == "birefnet512":
                M[n + "_zoom"] = M[n].copy()
                if len(y) > 500: g = 40; c = np.s_[max(y.min() - g, 0):y.max() + g, max(x.min() - g, 0):x.max() + g]; M[n + "_zoom"][:] = 0; M[n + "_zoom"][c] = pasa(n, s, I[c])
        for q in filter(None, a.afina.split(",")):
            g = a.recortes / f"{f.stem}_{q}.png"
            if q not in M and g.exists(): M[q] = np.asarray(Image.open(g).convert("L").resize((w, h), Image.BILINEAR)).astype(np.float32) / 255
            if q in M:
                for n, z in (("gf", guiado), ("cf", cerrado))[: 1 if a.sin_cf else 2]: t = time.time(); M[f"{q}_{n}"] = z(I, M[q]).astype(np.float32); ms.setdefault(n, []).append(time.time() - t)
        for n, y in M.items():
            if n not in ("persona", "instancias", "objeto"): Image.fromarray((y * 255).round().astype(np.uint8)).save(a.recortes / f"{f.stem}_{n}.png")
    print({n: f"{np.median(t):.2f} s" for n, t in ms.items()})
