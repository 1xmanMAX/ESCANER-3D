"""Forma de mallas ya hechas contra un objeto de MobileBrick, con el medidor de densa_reales.py.
  python forma_real.py <…/test/audi> malla.ply […]"""
import sys
from pathlib import Path

AQUI = Path(__file__).resolve(); V = AQUI.parents[1] / "escaneo_virtual"; __file__ = str(V / "densa_reales.py"); sys.path.insert(0, str(AQUI.parents[2] / "ml/escdepth"))
exec(compile((V / "densa_reales.py").read_text().split("\nap = argparse")[0], "densa_reales", "exec"))
G = trimesh.load(Path(sys.argv[1]) / "mesh/gt_mesh.ply", process=False); G = np.asarray(G.vertices)[np.asarray(G.faces)].astype(float)
for p in sys.argv[2:]:
    m = trimesh.load(p, process=False); r = mide_malla(np.asarray(m.vertices, float), np.asarray(m.faces, int), G); print(f"{Path(sys.argv[1]).name:10s} {Path(p).stem:14s} forma {r[0]:.3f} (p95 {r[1]:.2f}) mm · a 5 mm {r[2]:.1f} % · a 2 mm {r[3]:.1f} % · tamaño {r[4]:+.2f} %", flush=True)
