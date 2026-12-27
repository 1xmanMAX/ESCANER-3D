"""¿Cómo de bien recorta Vision a una persona? Para cortar con su máscara el mapa de profundidad de la foto 3D (bordes_personas.py).
  python recorte_vision.py baja <carpeta> [--n 40]      python recorte_vision.py mide <carpeta> <recortes>
SynthHuman (DAViD, ICCV 2025; CDLA-Permissive-2.0): recorte suave exacto. Las fotos, de 384×512 o 512×512, se amplían al doble. Se mide en píxeles de la foto ampliada, unos 1.000 de alto como en bordes_personas.py."""
import io, sys, zipfile
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage

AQUI = Path(__file__).resolve(); SH = "https://facesyntheticspubwedata.z6.web.core.windows.net/iccv-2025/data/SynthHuman_%04d.zip"


def baja(D, n):
    exec(compile(AQUI.with_name("mobilebrick.py").read_text().split("\ndef a_k")[0].replace("1 << 23", "1 << 21"), "remoto", "exec"), globals()); (D / "fotos").mkdir(parents=True, exist_ok=True); (D / "verdad").mkdir(exist_ok=True)
    for p in (3, 25, 45):  # cara, cuerpo entero, medio cuerpo
        z = zipfile.ZipFile(io.BufferedReader(Remoto(SH % p), 1 << 20)); d = {i.filename.split("/")[-1]: i for i in z.infolist()}; ids = sorted(k[4:11] for k in d if k.startswith("rgb_"))
        for x in ids[37::len(ids) // n][:n]:
            for c, s in (("rgb", "fotos"), ("alpha", "verdad")): im = Image.open(io.BytesIO(z.read(d[f"{c}_{x}.png"]))); im.resize((im.width * 2, im.height * 2), Image.BICUBIC).save(D / s / f"{p}_{x}.png")
        print(p, "bajadas", flush=True)


def mide(D, R):
    T, S = {}, {}; Q = sorted({"_".join(f.stem.split("_")[2:]) for f in R.glob("*.png")})
    for f in sorted((D / "verdad").glob("*.png")):
        A = np.asarray(Image.open(f).convert("L")).astype(np.float32) / 255; m = A > .5
        if m.sum() < 5000: continue
        largo = (m & ~ndimage.binary_erosion(m, border_value=1)).sum(); banda = ndimage.binary_dilation(m, iterations=12) & ~ndimage.binary_erosion(m, iterations=12, border_value=1); pelo = banda & (ndimage.uniform_filter(((A > .1) & (A < .9)).astype(np.float32), 15) > .3)
        fino = m & ~ndimage.binary_opening(m, np.hypot(*np.mgrid[-5:6, -5:6]) <= 5.5) & ~pelo
        for q in Q:
            g = R / f"{f.stem}_{q}.png"; B = np.asarray(Image.open(g).convert("L").resize(A.shape[::-1], Image.BILINEAR)).astype(np.float32) / 255 if g.exists() else np.zeros_like(A); b = B > .5; mal = b != m; S.setdefault(q, []).append([((B > u) != m)[banda].sum() / largo for u in (.2, .35, .5, .65, .8)])
            T.setdefault((q, f.stem.split("_")[0]), []).append([(mal & banda).sum() / largo, 100 * mal[pelo].mean() if pelo.sum() > 200 else np.nan, 100 * b[fino].mean() if fino.sum() > 100 else np.nan, 100 * (b & m).sum() / (b | m).sum(), 100 * np.abs(A - B)[pelo].mean() if pelo.sum() > 200 else np.nan])
    print(f"{'':28s}fotos  corre px (mediana)  pelo %  dedos %  IoU %  pelo suave %")
    for q in Q:
        for p, n in (("3", "cara"), ("25", "cuerpo entero"), ("45", "medio cuerpo"), (None, "TODAS")):
            x = np.array(sum((v for k, v in T.items() if k[0] == q and p in (None, k[1])), []))
            if not len(x): continue
            e = np.nanmean(x, 0); print(f"{q:14s}{n:14s}{len(x):5d} {e[0]:9.2f} ({np.median(x[:, 0]):.2f}) {e[1]:10.1f} {e[2]:8.1f} {e[3]:6.1f} {e[4]:8.1f}")

    print("\ncorre px si se corta en 0,2 · 0,35 · 0,5 · 0,65 · 0,8 en vez de en 0,5")
    for q in Q: print(f"{q:14s}", np.mean(S[q], 0).round(2))


if __name__ == "__main__":
    if sys.argv[1] == "baja": baja(Path(sys.argv[2]), int(sys.argv[4]) if len(sys.argv) > 4 else 40)
    else: mide(Path(sys.argv[2]), Path(sys.argv[3]))
