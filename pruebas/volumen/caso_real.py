"""Caso para examples/volumen.rs desde un objeto de MobileBrick ya pasado por densa (pruebas/escaneo_virtual/densa_reales.py): fotos reales y poses de densa.
  python caso_real.py <…/test/audi> <salida de densa_reales/audi/app> <caso>
Escribe además `z/NNNNN.pgm` con la máscara del objeto, para juzgar solo lo que es objeto, y dice la caja. Los datos no llevan licencia: solo medir, fuera del repositorio."""
import shutil, sys
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from scipy.spatial.transform import Rotation

D, A, C = map(Path, sys.argv[1:4]); app = A / "app"; (C / "z").mkdir(parents=True, exist_ok=True); shutil.copytree(app / "images", C / "images", dirs_exist_ok=True)
T = np.fromfile(A / "poses.f32", np.float32).reshape(-1, 4, 4).astype(float); im = sorted(p.name for p in (C / "images").glob("*.jpg")); assert len(im) == len(T)
for d in (C / "sparse/0", C / "exactas/sparse/0"):
    d.mkdir(parents=True, exist_ok=True); shutil.copy(app / "sparse/0/cameras.txt", d); s = ""
    for i, (n, M) in enumerate(zip(im, T)): M = np.linalg.inv(M); q = Rotation.from_matrix(M[:3, :3]).as_quat(); s += f"{i + 1} {q[3]} {q[0]} {q[1]} {q[2]} {M[0, 3]} {M[1, 3]} {M[2, 3]} {i + 1} {n}\n\n"
    (d / "images.txt").write_text(s)
shutil.copy(A / "malla.ply", C / "malla.ply")
# Las mismas fotos que eligió densa_reales.py.
ns = [f.stem for f in sorted((D / "pose").glob("*.txt")) if np.isfinite(np.loadtxt(f)).all()]; ns = [ns[i] for i in np.unique(np.linspace(0, len(ns) - 1, 48 if len(T) <= 48 else 60).round().astype(int))]; assert len(ns) == len(T)
for i, n in enumerate(ns): Image.fromarray(((np.asarray(Image.open(D / f"mask/{n}.png").convert("L")) > 0) * 255).astype(np.uint8)).save(C / f"z/{i:05}.pgm")
G = np.asarray(trimesh.load(D / "mesh/gt_mesh.ply", process=False).vertices); print(",".join(f"{x:.4f}" for x in (*(G.min(0) - .02), *(G.max(0) + .02))))
