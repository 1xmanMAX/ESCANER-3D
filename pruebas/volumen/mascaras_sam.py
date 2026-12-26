"""Máscaras del objeto como las saca la app (ObjectSegmenter.swift): MobileSAM con un punto y la caja de la malla proyectada en cada foto. Sin mirar la verdad.
  python mascaras_sam.py <repo MobileSAM> <imágenes> <siluetas sNNN.pgm de bordes_real, CORTE=0.003> <salida> [máscaras reales, solo para comparar]
Foto sin máscara fiable (calidad ≤ 0,5): no se escribe."""
import sys, time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt as edt, label

sys.path.insert(0, sys.argv[1]); I, Sil, O = map(Path, sys.argv[2:5]); R = Path(sys.argv[5]) if len(sys.argv) > 5 else None; O.mkdir(parents=True, exist_ok=True)
import torch
from mobile_sam import SamPredictor, sam_model_registry

torch.set_num_threads(4); p = SamPredictor(sam_model_registry["vit_t"](checkpoint=sys.argv[1] + "/weights/mobile_sam.pt").eval()); q, t0 = [], time.time()
for f in sorted(I.glob("*.jpg")):
    i = int(f.stem); s = np.asarray(Image.open(Sil / f"s{i:03}.pgm")) > 0; im = np.asarray(Image.open(f).convert("RGB")); (O / f"{i:05}.pgm").unlink(missing_ok=True)
    if s.sum() < 200: continue
    y, x = np.where(s); caja = np.array([x.min(), y.min(), x.max(), y.max()], np.float32); d = edt(s); c = np.unravel_index(d.argmax(), d.shape); p.set_image(im)
    m, k, bajo = p.predict(point_coords=np.array([[c[1], c[0]]], np.float32), point_labels=np.array([1]), box=caja, multimask_output=False)
    if k[0] <= .5: continue
    # Como en la app: logits de 256×256, ampliados.
    h, w = s.shape; e = 256 / max(w, h); l = Image.fromarray(bajo[0][: round(h * e), : round(w * e)].astype(np.float32)).resize((w, h), Image.BILINEAR); m = np.asarray(l) > 0
    Image.fromarray((m * 255).astype(np.uint8)).save(O / f"{i:05}.pgm")
    if R: r = np.asarray(Image.open(R / f"{i:05}.pgm")) > 0; q.append((i, (m & r).sum() / max((m | r).sum(), 1), (r & ~m).sum() / max(r.sum(), 1), (m & ~r).sum() / max(r.sum(), 1), k[0]))
print(f"{len(list(O.glob('*.pgm')))} máscaras, {time.time() - t0:.0f} s")
if q: a = np.array(q); print(f"IoU mediana {np.median(a[:, 1]):.3f}, peor {a[:, 1].min():.3f} · le falta {100 * a[:, 2].mean():.1f} % del objeto, le sobra {100 * a[:, 3].mean():.1f} % · IoU < 0,9 en {(a[:, 1] < .9).sum()} de {len(a)}: {a[a[:, 1] < .9, 0].astype(int).tolist()}")
