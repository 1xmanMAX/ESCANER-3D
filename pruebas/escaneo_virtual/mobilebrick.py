"""Objetos REALES en el formato de renderizar.py, para usar con comun.py, relieve_app.py, acabado.py… igual que una captura simulada.
  python mobilebrick.py <carpeta> --objetos audi,camera   |   mirar   |   reservados   |   train:3      [--deriva 3 --giro 0.18]
MobileBrick (Li y otros, CVPR 2023, https://code.active.vision/MobileBrick): maquetas de LEGO grabadas con un móvil con LiDAR, en vertical, a 25–40 cm, con forma exacta. Se bajan sueltas
(30–200 MB cada una), sin cuenta. La web no indica licencia de los datos: solo para medir, y NUNCA en el repositorio.

Escribe en <carpeta>/mb_<objeto>: foto_NNN.png (1008×756, como sale del sensor: tumbada), prof_NNN.npy (exacta, solo dentro del objeto; 0 = sin verdad), camaras.npz, verdad.npz (y arriba, apoyado en 0) y
lidar_real.npz (LiDAR y confianza de ARKit), que ajuste.py usa en vez del simulado. Todo se lleva a una sola K, porque el enfoque la cambia de una foto a otra.

POSES: son las refinadas por sus autores con un ajuste conjunto; las de ARKit tal cual NO se publican. Con ellas, todo sale algo optimista. --deriva (mm) y --giro (grados) les añaden un error suave como
el de ajuste.py. Su artículo mide entre pares de fotos 4,45 mm y 0,58° en ARKit, y 2,06 y 0,52 en las refinadas; restando en cuadrado y repartiendo entre dos fotos salen unos 3 mm y 0,18°."""
import argparse, io, subprocess, time, zipfile
from pathlib import Path

import numpy as np
from PIL import Image

URL = "https://www.robots.ox.ac.uk/~victor/data/MobileBrick/MobileBrick_Mar23.zip"
MIRAR = "audi camera bridge jeep motorcycle cabin".split()  # se pueden mirar y usar para ajustar
RESERVADOS = "aston beetles big_ben boat castle colosseum convertible ferrari london_bus porsche satellite space_shuttle".split()  # solo para comprobar al final; no elegir nada con ellos
# Para comprobar la 0.19, una sola pasada: sorteados el 27-12 entre las 135 de train/ sin mirarlas. random.Random(20261227).shuffle sobre la lista ordenada, sin las cinco que podía dar «train:N» (t[5::27]), y los
# seis primeros que no comparten ninguna pieza (los números del nombre).
NUEVOS = "1995_8577 2471_0013_0342 8911 1855_0293 2492_2619 9145_2104".split()
RAIZ = lambda ob: "train" if ob[0].isdigit() else "test"  # las de train/ se llaman con números
W, H = 1008, 756


class Remoto(io.RawIOBase):
    """Archivo por HTTP con peticiones de rango: para sacar unos ficheros del zip sin bajar sus 13 GB."""
    B = 1 << 23
    def __init__(s, u):
        s.u, s.p, s.c = u, 0, {}
        for k in range(6):  # el servidor a veces corta: se le deja respirar
            h = subprocess.run(["curl", "-sIL", "--max-time", "60", u], capture_output=True, text=True).stdout.lower(); n = [l for l in h.splitlines() if l.startswith("content-length")]
            if n and int(n[-1].split()[1]) > 1 << 30: s.n = int(n[-1].split()[1]); return
            time.sleep(20 * (k + 1))
        raise OSError("el servidor de MobileBrick no contesta:\n" + h[-300:])
    def seekable(s): return True
    def readable(s): return True
    def tell(s): return s.p
    def seek(s, o, w=0): s.p = (0, s.p, s.n)[w] + o; return s.p
    def trozo(s, i):
        if i not in s.c:
            if len(s.c) > 12: s.c.pop(next(iter(s.c)))
            fin = min(s.n, (i + 1) * s.B); falta = fin - i * s.B
            for _ in range(5):
                d = subprocess.run(["curl", "-sSfL", "--retry", "4", "-r", f"{i * s.B}-{fin - 1}", s.u], capture_output=True).stdout
                if len(d) == falta: break
                time.sleep(20)
            else: raise OSError(f"el servidor no da el trozo {i} entero ({len(d)} de {falta} bytes)")
            s.c[i] = d
        return s.c[i]
    def readinto(s, b):
        k = 0  # zipfile no repite una lectura corta: hay que llenarla entera aunque cruce varios trozos
        while k < len(b) and s.p < s.n:
            i, r = divmod(s.p, s.B); d = s.trozo(i)[r:r + len(b) - k]; b[k:k + len(d)] = d; s.p += len(d); k += len(d)
        return k


def a_k(im, k, w, h, k0, modo):
    """Lleva una imagen con K = k (píxeles de su propio tamaño) a w×h con K = k0."""
    sx, sy = k[0] / k0[0], k[1] / k0[1]
    if modo == Image.NEAREST or im.size[0] <= w * 1.5: return im.transform((w, h), Image.AFFINE, (sx, 0, k[2] - k0[2] * sx, 0, sy, k[3] - k0[3] * sy), modo)
    e = im.size[0] / w; return a_k(im.resize((w, round(im.size[1] / e)), Image.LANCZOS), np.array(k) / e, w, h, k0, Image.BICUBIC)


def convierte(D, S, deriva, giro):
    import trimesh
    S.mkdir(parents=True, exist_ok=True); n = [f.stem for f in sorted((D / "pose").glob("*.txt")) if np.isfinite(np.loadtxt(f)).all()]; T = np.stack([np.loadtxt(D / f"pose/{x}.txt") for x in n]); K = np.stack([np.loadtxt(D / f"intrinsic/{x}.txt")[[0, 1, 0, 1], [0, 1, 2, 2]] for x in n])
    m = trimesh.load(D / "mesh/gt_mesh.ply", process=False); G = np.asarray(m.vertices)[np.asarray(m.faces)].astype(np.float32); suelo = float(G[..., 1].min()); G[..., 1] -= suelo; T[:, 1, 3] -= suelo  # apoyado en y = 0, como en renderizar.py
    w0 = Image.open(D / f"image/{n[0]}.jpg").size[0]; k0 = np.median(K, 0) * W / w0; ls, cs = [], []
    for i, x in enumerate(n):
        ab = lambda c, s=".png": Image.open(D / c / (x + s)); a_k(ab("image", ".jpg").convert("RGB"), K[i], W, H, k0, Image.BICUBIC).save(S / f"foto_{i:03}.png")
        g = np.asarray(ab("gt_depth")).astype(np.float32) / 1000; m = np.asarray(ab("mask")); m = (m[..., 0] if m.ndim == 3 else m) > 0; np.save(S / f"prof_{i:03}.npy", np.asarray(a_k(Image.fromarray(np.where(m, g, 0).astype(np.float32)), K[i], W, H, k0, Image.NEAREST)))
        e = 256 / w0; l, c = np.asarray(ab("arkit_depth")).astype(np.float32) / 1000, np.asarray(ab("arkit_depth", "_conf.png")); c = c.astype(np.uint8) if c.max() <= 2 else (c.astype(int) * 2 // 255).astype(np.uint8)
        ls.append(np.asarray(a_k(Image.fromarray(l), K[i] * e, 256, 192, k0 * 256 / W, Image.NEAREST))); cs.append(np.asarray(a_k(Image.fromarray(c), K[i] * e, 256, 192, k0 * 256 / W, Image.NEAREST)))
    ark = T.copy()
    if deriva or giro:
        from scipy.ndimage import gaussian_filter1d
        from scipy.spatial.transform import Rotation
        rng = np.random.default_rng(0); suave = lambda s: (lambda e: e / e.std() * s)(gaussian_filter1d(rng.normal(size=(len(T), 3)), 8 / 2.35, axis=0, mode="nearest")); ark[:, :3, 3] += suave(deriva / 1000 / 3**.5); ark[:, :3, :3] = Rotation.from_rotvec(suave(np.radians(giro) / 3**.5)).as_matrix() @ T[:, :3, :3]
    np.savez(S / "camaras.npz", cam_a_mundo=T, k=k0, tam=[W, H], arkit=ark); np.savez(S / "lidar_real.npz", l=np.stack(ls), c=np.stack(cs)); np.savez(S / "verdad.npz", triangulos=G); return len(n)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("carpeta"); ap.add_argument("--objetos", default="mirar"); ap.add_argument("--deriva", type=float, default=0); ap.add_argument("--giro", type=float, default=0); a = ap.parse_args(); C = Path(a.carpeta); z = None
    ob = {"mirar": [f"test/{x}" for x in MIRAR], "reservados": [f"test/{x}" for x in RESERVADOS]}.get(a.objetos)
    if ob is None and a.objetos.startswith("train:"): z = zipfile.ZipFile(io.BufferedReader(Remoto(URL), 1 << 20)); t = sorted({x.split("/")[1] for x in z.namelist() if x.startswith("train/") and x.count("/") > 1}); ob = [f"train/{x}" for x in t[5 :: 27][: int(a.objetos[6:])]]
    for o in ob or [x if "/" in x else f"{RAIZ(x)}/{x}" for x in a.objetos.split(",")]:
        D = C / "original" / o
        if not (D / "mesh/gt_mesh.ply").exists():
            z = z or zipfile.ZipFile(io.BufferedReader(Remoto(URL), 1 << 20)); fs = sorted((i for i in z.infolist() if i.filename.startswith(o + "/")), key=lambda i: i.header_offset); assert fs, f"no existe {o}"
            for i in fs: assert ".." not in i.filename; z.extract(i, C / "original")
        s = C / f"mb_{Path(o).name}{'_deriva' if a.deriva or a.giro else ''}"; print(s, convierte(D, s, a.deriva, a.giro), "fotos", flush=True)
