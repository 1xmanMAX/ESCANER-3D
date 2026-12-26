"""La profundidad de multivista.py, con el mismo filtro que multivista_app.py, en los .bin que leen relieve y densa: u32 ancho, u32 alto y f32 en metros por filas; 0 = nada.
  python exporta_profundidad.py <captura> <red.npz> <carpeta de salida> [--original <…/original/test/audi_deriva>]
Con --original (MobileBrick; se quita solo el sufijo _deriva) cada mapa se lleva de la K común de mobilebrick.py a la K de su foto original, tumbada, a 1008×756."""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("captura"); ap.add_argument("red"); ap.add_argument("salida"); ap.add_argument("--original"); a = ap.parse_args()
z = np.load(a.red); S = Path(a.salida); S.mkdir(parents=True, exist_ok=True); cam = np.load(Path(a.captura) / "camaras.npz"); k0, ark = cam["k"], cam["arkit"] if "arkit" in cam.files else cam["cam_a_mundo"]; A, B = (x - x.mean(0) for x in (z["T"][:, :3, 3].astype(float), ark[z["usa"], :3, 3]))
U, s, Vt = np.linalg.svd(A.T @ B); e = (s * np.array([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])).sum() / (A**2).sum(); corte = np.quantile(z["c"], 0.1); ks = None
if a.original: D = Path(a.original.removesuffix("_deriva")); n = [f.stem for f in sorted((D / "pose").glob("*.txt")) if np.isfinite(np.loadtxt(f)).all()]; w0 = Image.open(D / f"image/{n[0]}.jpg").size[0]; ks = [np.loadtxt(D / f"intrinsic/{x}.txt")[[0, 1, 0, 1], [0, 1, 2, 2]] * 1008 / w0 for x in n]
for x, q, i in zip(z["d"], z["c"], z["usa"]):
    x = np.where((q > corte) & (x * e < 4), x * e, 0).astype(np.float32); x[ndimage.maximum_filter(x, 3) - ndimage.minimum_filter(np.where(x > 0, x, 9), 3) > 0.03 * np.maximum(x, .1)] = 0
    if ks is not None:
        f = x.shape[1] / 1008; k, g = ks[i], k0 * f; sx, sy = g[0] / k[0], g[1] / k[1]; x = np.asarray(Image.fromarray(x).transform((1008, 756), Image.AFFINE, (sx, 0, g[2] - k[2] * sx, 0, sy, g[3] - k[3] * sy), Image.NEAREST))
    (S / f"{i:05}.bin").write_bytes(np.array(x.shape[::-1], np.uint32).tobytes() + np.ascontiguousarray(x, np.float32).tobytes())
print(f"{S}: {len(z['usa'])} mapas, escala {e:.4f}")
