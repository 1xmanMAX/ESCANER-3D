"""Corrige con el color de la foto las máscaras de MobileBrick, que van corridas entre 5 y 20 píxeles en varios objetos. Miradlas antes de usarlas.
  python contorno.py <imágenes> <máscaras> <salida> [banda en píxeles, 28] [comprobación.png fotos…]"""
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

I, M, O = map(Path, sys.argv[1:4]); B = int(sys.argv[4]) if len(sys.argv) > 4 else 28; O.mkdir(parents=True, exist_ok=True); cv2.setNumThreads(1)


def una(f):
    im, m = cv2.imread(str(f)), cv2.imread(str(M / f"{f.stem}.pgm"), 0) > 0
    if m.sum() < 500: return
    d1, d0 = cv2.distanceTransform(m.astype(np.uint8), 2, 5), cv2.distanceTransform((~m).astype(np.uint8), 2, 5); y, x = np.where(d0 < 3 * B); c = np.s_[max(y.min(), 0):y.max() + 1, max(x.min(), 0):x.max() + 1]
    t = np.where(m, cv2.GC_PR_FGD, cv2.GC_PR_BGD).astype(np.uint8); t[d1 > B] = cv2.GC_FGD; t[d0 > B] = cv2.GC_BGD
    # Lo fino no tiene interior seguro: su eje sí.
    t[(d1 > 6) & (d1 >= cv2.dilate(d1, np.ones((9, 9))) - .01)] = cv2.GC_FGD; r = t[c].copy(); cv2.grabCut(im[c], r, None, np.zeros((1, 65)), np.zeros((1, 65)), 4, cv2.GC_INIT_WITH_MASK)
    s = np.zeros_like(t); s[c] = np.isin(r, (1, 3)); s = cv2.morphologyEx(s, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)); s = cv2.morphologyEx(s, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)); cv2.imwrite(str(O / f"{f.stem}.pgm"), s * 255)


with ThreadPoolExecutor(4) as e: list(e.map(una, sorted(I.glob("*.jpg"))))
if len(sys.argv) > 5:
    r = []
    for i in sys.argv[6:]:
        im, s, m = cv2.imread(str(I / f"{int(i):05}.jpg")), cv2.imread(str(O / f"{int(i):05}.pgm"), 0), cv2.imread(str(M / f"{int(i):05}.pgm"), 0)
        for q, c in ((m, (255, 0, 255)), (s, (0, 255, 0))): cv2.drawContours(im, cv2.findContours((q > 0).astype(np.uint8), cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[0], -1, c, 2)
        y, x = np.where(m > 0); a = cv2.rotate(im[max(y.min() - 50, 0):y.max() + 50, max(x.min() - 50, 0):x.max() + 50], cv2.ROTATE_90_CLOCKWISE); r.append(cv2.resize(a, (800, a.shape[0] * 800 // a.shape[1])))
    h = max(a.shape[0] for a in r); r = [np.pad(a, ((0, h - a.shape[0]), (0, 6), (0, 0))) for a in r]; cv2.imwrite(sys.argv[5], np.vstack([np.hstack(r[k:k + 2] + [np.zeros_like(r[0])] * (2 - len(r[k:k + 2]))) for k in range(0, len(r), 2)]))
