"""Fotos del carrete → modelo, de principio a fin: colocar (core/src/colocar) y densa, sin poses ni LiDAR. Objetos reales de MobileBrick con sus fotos originales de 1920×1440.
  python carrete.py <carpeta> <objeto> --coloca examples/coloca --densa examples/densa [--fotos 12,30,60] [--apple ./apple_foto]
Las fotos se dan derechas, sin EXIF y con la focal un 3 % larga. Se compara con densa desde las poses de sus autores (el tope). El tamaño y el sitio, que con fotos no se saben, se toman de la verdad encajando las
cámaras: se juzga solo la FORMA, con comun.py. «Tamaño libre» lo encaja además con la pieza: el de las cámaras hereda la focal
de ARKit, que en estos datos sale un 1,5 % más corta que la que piden las fotos, y en 25 cm eso ya son casi 4 mm. --apple: PhotogrammetrySession, sus poses con densa y su propio modelo; solo en un Mac que lo admita."""
import argparse, json, shutil, subprocess, sys, time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

AQUI = Path(__file__).resolve(); _s = AQUI.with_name("sin_poses.py").read_text().split("\ndef puntos(")[0]; exec(compile(_s, str(AQUI.with_name("sin_poses.py")), "exec")); AQUI = Path(__file__).resolve()


def escribe(W, nombres, T, K, wh):
    (W / "sparse/0").mkdir(parents=True, exist_ok=True); cam, im = [], []
    for i, (n, M, k) in enumerate(zip(nombres, T, K)):
        if not np.isfinite(M).all(): continue
        M = np.linalg.inv(M); q = Rotation.from_matrix(M[:3, :3]).as_quat(); cam.append(f"{i + 1} PINHOLE {wh[0]} {wh[1]} {k[0]} {k[1]} {k[2]} {k[3]}\n"); im.append(f"{i + 1} {q[3]} {q[0]} {q[1]} {q[2]} {M[0, 3]} {M[1, 3]} {M[2, 3]} {i + 1} {n}\n\n")
    (W / "sparse/0/images.txt").write_text("".join(im)); (W / "sparse/0/cameras.txt").write_text("".join(cam))


def lee_sparse(W, nombres):
    cam = {l.split()[0]: np.array(l.split()[4:8], float) for l in (W / "sparse/0/cameras.txt").read_text().splitlines() if l and l[0] != "#"}; T, k = np.full((len(nombres), 4, 4), np.nan), None
    for l in (W / "sparse/0/images.txt").read_text().splitlines():
        v = l.split()
        if len(v) < 10 or l[0] == "#": continue
        M = np.eye(4); M[:3, :3] = Rotation.from_quat(np.array([v[2], v[3], v[4], v[1]], float)).as_matrix(); M[:3, 3] = np.array(v[5:8], float); T[nombres.index(v[9])] = np.linalg.inv(M); k = cam[v[8]]
    return T, k


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("carpeta"); ap.add_argument("objeto"); ap.add_argument("--coloca", required=True); ap.add_argument("--densa", required=True); ap.add_argument("--fotos", default="12,30,60"); ap.add_argument("--apple"); ap.add_argument("--lado", default="1920"); ap.add_argument("--sin-densa", action="store_true")
a = ap.parse_args(); C, ob = Path(a.carpeta), a.objeto; subprocess.run([sys.executable, str(AQUI.with_name("mobilebrick.py")), str(C), "--objetos", ob], check=True); D, V = C / "original/test" / ob, C / f"mb_{ob}"
import trimesh
m = trimesh.load(D / "mesh/gt_mesh.ply", process=False); suelo = float(np.asarray(m.vertices)[:, 1].min()); lo, hi = np.asarray(m.vertices).min(0) - [0, suelo, 0] - .02, np.asarray(m.vertices).max(0) - [0, suelo, 0] + .02; caja = "caja=" + ",".join(f"{x:.4f}" for x in (*lo, *hi))
ns = [f.stem for f in sorted((D / "pose").glob("*.txt")) if np.isfinite(np.loadtxt(f)).all()]


def densa(W, nombre, T):
    if a.sin_densa: return
    t = time.time(); r = subprocess.run([a.densa, str(W), str(W / "sale"), caja, f"lado={a.lado}", "vecinas=10", "voxel=0.001"], capture_output=True, text=True); f = W / "sale/malla.ply"
    if r.returncode or not f.exists(): print(f"  {nombre}: densa FALLA {r.stderr[-300:]}", flush=True); return
    print(f"  densa {time.time() - t:.0f} s", flush=True); mide_(f, nombre); c = np.full((len(ns), 3), np.nan); c[cual] = T[:, :3, 3]; np.save(W / "c.npy", c); mide_(f, nombre + ", tamaño libre", W / "c.npy"); [x.unlink() for x in (W / "sale").glob("*.f32")]


def mide_(f, nombre, camaras=None): r = subprocess.run([sys.executable, "-W", "ignore", str(AQUI.with_name("comun.py")), str(V), str(f), "--nombre", nombre, *(["--camaras", str(camaras)] if camaras else [])], capture_output=True, text=True); print(r.stdout.strip() or f"  {nombre}: sin medir ({r.stderr[-200:]})", flush=True)


for n in map(int, a.fotos.split(",")):
    cual = np.unique(np.linspace(0, len(ns) - 1, n).round().astype(int)); us = [ns[i] for i in cual]; G = np.stack([np.loadtxt(D / f"pose/{x}.txt") for x in us]); G[:, 1, 3] -= suelo; w, h = Image.open(D / f"image/{us[0]}.jpg").size; ks = [np.loadtxt(D / f"intrinsic/{x}.txt")[[0, 1, 0, 1], [0, 1, 2, 2]] for x in us]
    u = np.median(G[:, :3, :3].transpose(0, 2, 1) @ [0, 1, 0], 0); q = int(np.round(np.arctan2(u[0], -u[1]) / (np.pi / 2))) % 4; giro = np.eye(4); nombres = [f"{i:05}.jpg" for i in range(len(us))]; W = C / f"carrete_{ob}_{n}"; shutil.rmtree(W, ignore_errors=True)
    for _ in range(q): ks = [np.array([k[1], k[0], k[3], w - k[2]]) for k in ks]; w, h = h, w; giro = giro @ np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])
    G = G @ giro
    for v in ("propio", "verdad", *(["apple"] if a.apple else [])):
        (W / v / "images").mkdir(parents=True); [Image.fromarray(np.rot90(np.asarray(Image.open(D / f"image/{x}.jpg").convert("RGB")), q)).save(W / v / "images" / y, quality=95) for x, y in zip(us, nombres)]
        if v == "verdad": escribe(W / v, nombres, G, ks, (w, h)); densa(W / v, f"{n} fotos, poses de verdad", G); continue
        f = np.median([k[0] for k in ks])
        if v == "propio": r = subprocess.run([a.coloca, "carpeta=1", str(W / v), f"{f * 1.03}"], capture_output=True, text=True); print(f"{ob} {n}:", r.stdout.strip(), r.stderr[-300:], flush=True); mal = r.returncode
        else:
            r = subprocess.run([a.apple, str(W / v / "images"), str(W / v)], capture_output=True, text=True); print(f"{ob} {n} Apple:", r.stdout.strip()[-600:], r.stderr[-300:], flush=True); mal = r.returncode or not (W / v / "poses.json").exists()
            if not mal: P = json.loads((W / v / "poses.json").read_text()); T = [np.array(P[x], float).reshape(4, 4).T @ np.diag([1, -1, -1, 1.]) if x in P else np.full((4, 4), np.nan) for x in nombres]; escribe(W / v, nombres, T, [[f, f, w / 2, h / 2]] * len(us), (w, h))
        if mal: continue
        T, k = lee_sparse(W / v, nombres); r, M = mide(T, G); print(f"{ob} {n} {v}: puestas {r['puestas']} de {len(us)}  AUC5 {r['auc5']:.1f}  AUC10 {r['auc10']:.1f}  centro {r['centro_mm']:.2f} mm  focal {100 * (k[0] / f - 1):+.1f} %", flush=True)
        if r["puestas"] < 4: continue
        escribe(W / v, nombres, M, [k] * len(us), (w, h)); densa(W / v, f"{n} fotos, {v}", M)

        if v == "apple" and (W / v / "modelo.obj").exists(): c = np.full((len(ns), 3), np.nan); c[cual] = T[:, :3, 3]; np.save(W / "c.npy", c); mide_(W / v / "modelo.obj", f"{n} fotos, modelo de Apple", W / "c.npy")
