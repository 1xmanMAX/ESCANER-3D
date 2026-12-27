"""ZIPP (Xu, 2026; código MIT, pesos CC BY-NC 4.0: solo para medir, nunca en el repositorio ni en la app) sobre las poses de «colocar», con fotos reales.
  python zipp_sin_poses.py <captura> <…_propio_poses.npz de sin_poses.py> <coloca con puntos=1: s.txt.xyz> --zipp zipp.pt
Con pruebas/alineado/zipp_cpu.py, que no es ZIPP tal cual: red y búsqueda suyas, ajuste nuestro con K fija. La profundidad de partida, que ZIPP toma de VGGT-Ω, sale aquí de los puntos ya triangulados,
con el más cercano en cada píxel y un error esperado del 4 %."""
import argparse, sys, time
from pathlib import Path

AQUI = Path(__file__).resolve(); _s = AQUI.with_name("sin_poses.py").read_text().split("\ndef puntos(")[0]; exec(compile(_s, str(AQUI.with_name("sin_poses.py")), "exec")); sys.path.insert(0, str(AQUI.parents[1] / "alineado"))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("captura"); ap.add_argument("poses"); ap.add_argument("puntos"); ap.add_argument("--zipp", required=True); ap.add_argument("--sale"); ap.add_argument("--vecinas", type=int, default=16); a = ap.parse_args()
from scipy.ndimage import distance_transform_edt
from zipp_cpu import Zipp, carga_red
D = Path(a.captura); z = np.load(a.poses); usa = z["usa"]; f = float(z["f"]); _, fotos, G, k, giro = lee(D, 10**6 if len(usa) >= len(list(D.glob("foto_*.png"))) else len(usa)); M = z["M"] @ giro  # metros y marco de la verdad, fotos derechas
h, w = fotos[0].shape[:2]; k = np.array([f, f, w / 2, h / 2]); prof, conf = [], []
# Los puntos vienen en el marco de «colocar»: se llevan con sus propias cámaras.
L = [l.split() for l in Path(a.puntos).read_text().splitlines()]; C = np.array([l[1:] for l in L if l[0] == "c"], float); X = np.array([l[1:] for l in L if l[0] == "x"], float); s, R, t = semejanza(C, M[:, :3, 3]); X = s * X @ R.T + t
for T in M:
    p = (X - T[:3, 3]) @ T[:3, :3]; u = np.stack([k[0] * p[:, 0] / p[:, 2] + k[2], k[1] * p[:, 1] / p[:, 2] + k[3]], 1) / 4; ok = (p[:, 2] > 0) & (u >= 0).all(1) & (u[:, 0] < w // 4) & (u[:, 1] < h // 4); d = np.zeros((h // 4, w // 4), np.float32); o = np.argsort(-p[ok, 2]); i = u[ok][o].astype(int); d[i[:, 1], i[:, 0]] = p[ok, 2][o]
    j = distance_transform_edt(d == 0, return_distances=False, return_indices=True); prof.append(d[tuple(j)]); conf.append(np.ones_like(d, np.uint8))
r, _ = mide(M, G); print(f"{D.name:18s} colocar          AUC5 {r['auc5']:5.1f}  centro {r['centro_mm']:.3f} mm", flush=True); t0 = time.time()
q = Zipp(carga_red(a.zipp), fotos, prof, conf, k, M, vecinas=a.vecinas, sigma_t=.01, sigma_r=.01); T = q.corre(); r, _ = mide(T, G); print(f"{D.name:18s} colocar + ZIPP   AUC5 {r['auc5']:5.1f}  centro {r['centro_mm']:.3f} mm  {time.time() - t0:.0f} s", flush=True)
if a.sale: np.savez(a.sale, M=T @ np.linalg.inv(giro), usa=usa, f=f)
