"""Monta las comparaciones de una salida de `cargo run --release --example volumen` en un PNG: partida con textura, malla nueva con textura y foto real.
  python comparacion.py <salida> <imagen.png> [foto …] [--zona x,y,ancho,alto]
Solo con escenas simuladas, y el PNG fuera del repositorio."""
import argparse
from pathlib import Path

from PIL import Image

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("salida"); ap.add_argument("imagen"); ap.add_argument("fotos", nargs="*", type=int); ap.add_argument("--zona"); a = ap.parse_args(); D = Path(a.salida); filas = []
for i in a.fotos or [int(p.stem[1:]) for p in sorted(D.glob("f*.ppm"))]:
    ims = [Image.open(D / f"{q}{i:03}.ppm") for q in "bmf"]
    # El magenta es «aquí no hay malla»: en gris se compara mejor.
    ims = [Image.composite(Image.new("RGB", im.size, (70, 70, 70)), im, Image.eval(im.getchannel("G"), lambda g: 255 * (g == 0)).convert("L")) if q != "f" else im for q, im in zip("bmf", ims)]
    if a.zona: x, y, w, h = map(int, a.zona.split(",")); ims = [im.crop((x, y, x + w, y + h)) for im in ims]
    f = Image.new("RGB", (sum(im.width for im in ims) + 16, ims[0].height), "white"); x = 0
    for im in ims: f.paste(im, (x, 0)); x += im.width + 8
    filas.append(f)
s = Image.new("RGB", (filas[0].width, sum(f.height + 8 for f in filas)), "white"); y = 0
for f in filas: s.paste(f, (0, y)); y += f.height + 8
if s.width > 3600: s = s.resize((3600, s.height * 3600 // s.width), Image.LANCZOS)
s.save(a.imagen)
