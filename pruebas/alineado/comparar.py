"""Prepara un caso para `cargo run --release --example alineado` y, si se dan los pesos, añade las poses de ZIPP.
  python comparar.py <captura de renderizar.py> <carpeta del caso> --nucleo libescaner_core.so [--zipp zipp.pt] [--deriva 3] [--semilla 0]
Mismas fotos, LiDAR simulado y deriva que pruebas/escaneo_virtual/ajuste.py. La malla sale del LiDAR con la deriva puesta."""
import argparse, importlib.util, json, sys, time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

AQUI = Path(__file__).resolve(); VIRTUAL = AQUI.parents[1] / "escaneo_virtual"
sys.path.insert(0, str(AQUI.parent))


def colmap(d, poses, k, w, h, nombres):
    (d / "sparse/0").mkdir(parents=True, exist_ok=True)
    (d / "sparse/0/cameras.txt").write_text("".join(f"{i+1} PINHOLE {w} {h} {k[0]} {k[1]} {k[2]} {k[3]}\n" for i in range(len(poses))))
    l = []
    for i, (T, n) in enumerate(zip(poses, nombres)):
        M = np.linalg.inv(T); q = Rotation.from_matrix(M[:3, :3]).as_quat(); l.append(f"{i+1} {q[3]:.9f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} " + " ".join(f"{x:.9f}" for x in M[:3, 3]) + f" {i+1} {n}\n\n")
    (d / "sparse/0/images.txt").write_text("".join(l))


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("caso"); ap.add_argument("--nucleo", required=True); ap.add_argument("--zipp"); ap.add_argument("--deriva", type=float, default=3.0); ap.add_argument("--semilla", type=int, default=0)
ap.add_argument("--voxel", type=float, default=0.005); ap.add_argument("--objeto", action="store_true", help="fundir en modo objeto"); ap.add_argument("--fotos-duras", action="store_true"); ap.add_argument("--vecinas", type=int, default=8)
o = ap.parse_args(); D, S = Path(o.captura), Path(o.caso); (S / "images").mkdir(parents=True, exist_ok=True)
import os
import types
os.chdir(VIRTUAL); aj = types.ModuleType("ajuste"); aj.__file__ = str(VIRTUAL / "ajuste.py")
exec(compile((VIRTUAL / "ajuste.py").read_text(), str(VIRTUAL / "ajuste.py"), "exec"), aj.__dict__)
L = aj.core(o.nucleo); k, poses, depths, fotos, arkit, fuentes = aj.carga(D, S, L, o.semilla, o.deriva)
if o.fotos_duras: fotos = aj.endurece(fotos, o.semilla)
prof, conf = fuentes["LiDAR"]; h, w = fotos[0].shape[:2]; nombres = [f"{i:05d}.jpg" for i in range(len(fotos))]
for n, p, d, c in zip(nombres, fotos, prof, conf):
    Image.fromarray(p).save(S / "images" / n, quality=92)
    for q, x in (("prof", d), ("conf", c)): (S / q).mkdir(exist_ok=True); np.save(S / q / n.replace("jpg", "npy"), np.asarray(x, np.float32))
colmap(S, arkit, k, w, h, nombres); colmap(S / "exactas", poses, k, w, h, nombres)
for n, d in zip(nombres, depths): (S / "verdad").mkdir(exist_ok=True); np.save(S / "verdad" / n.replace("jpg", "npy"), np.asarray(d, np.float32))  # para examples/bordes.rs
aj.a = types.SimpleNamespace(objeto=o.objeto); aj.PESO, aj.MOTAS, aj.PLANO = 0.5, 150, -1
aj.scan(L, list(zip(prof, conf, fotos, arkit)), k, o.voxel, S / "malla.ply")
if o.zipp:
    from zipp_cpu import Zipp, carga_red
    dentro = [i for i in range(len(fotos)) if i % 8 != 4]; t = time.time()
    z = Zipp(carga_red(o.zipp), [np.asarray(Image.open(S / "images" / nombres[i]).convert("RGB")) for i in dentro], [prof[i] for i in dentro], [conf[i] for i in dentro], k, arkit[dentro], vecinas=o.vecinas)
    T = arkit.copy(); T[dentro] = z.corre(); colmap(S / "zipp", T, k, w, h, nombres)
    e = lambda P: "pose %.2f mm %.3f° objeto %.2f mm" % aj.error_poses(P[dentro], poses[dentro])
    print(f"{S.name}: partida {e(arkit)} · ZIPP {e(T)} · {len(z.pares)} parejas, {len(z.obs[0])} medidas · {time.time()-t:.0f} s {json.dumps({c: round(v) for c, v in z.t.items()})}", flush=True)
