"""Funde lo que deja multivista.py con el núcleo de la app y escribe <salida>.npz (v, t) y, en «fotos», <salida>_cam.npy, para comun.py.
  python funde_multivista.py <captura> <red.npz> --nucleo libescaner_core.so --salida malla [--voxel 0.003] [--escala lidar|poses]
--escala lidar: cada foto se pone a la escala de su LiDAR (lo que la app puede hacer); poses: vale la que da la red al encajar sus cámaras."""
import argparse, ctypes, sys
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("ajuste.py").read_text().replace('if __name__ == "__main__":', "if False:"), str(AQUI.with_name("ajuste.py")), "exec"))
from scipy import ndimage


def semejanza(a, b):
    ca, cb = a.mean(0), b.mean(0); A, B = a - ca, b - cb; U, S, Vt = np.linalg.svd(A.T @ B); d = np.array([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ np.diag(d) @ U.T; s = (S * d).sum() / (A**2).sum(); return s, R, cb - s * R @ ca


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("red"); ap.add_argument("--nucleo", required=True); ap.add_argument("--salida", required=True); ap.add_argument("--voxel", type=float, default=0.003)
ap.add_argument("--escala", default="poses", choices=["poses", "lidar"]); ap.add_argument("--conf", type=float, default=0.1, help="parte de los píxeles menos fiables que se quita"); ap.add_argument("--objeto", type=int, default=1); ap.add_argument("--peso", type=float, default=0.5)
a = ap.parse_args(); a.objeto = bool(a.objeto); PESO, MOTAS, PLANO = a.peso, 150, -1; L = core(a.nucleo); D = Path(a.captura); O = Path(a.salida); (O.parent / D.name).mkdir(parents=True, exist_ok=True)
z = np.load(a.red); d, c, T, usa = z["d"].copy(), z["c"], z["T"].astype(float), z["usa"]; k, poses, depths, photos, arkit, fu = carga(D, O.parent / D.name, L); solo = str(z["entrada"]) == "fotos"; h, w = d.shape[1:]
s, R, t = semejanza(T[:, :3, 3], arkit[usa][:, :3, 3])  # con las cámaras de ARKit; en «fotos» es solo para trabajar en metros: comun.py vuelve a encajar
giro = np.degrees(np.median([Rotation.from_matrix(R @ T[i, :3, :3] @ arkit[j, :3, :3].T).magnitude() for i, j in enumerate(usa)])); lejos = 1000 * np.median(np.linalg.norm(s * T[:, :3, 3] @ R.T + t - arkit[usa][:, :3, 3], axis=1))
if solo:
    d *= s; Tc = np.tile(np.eye(4), (len(usa), 1, 1)); Tc[:, :3, :3] = R @ T[:, :3, :3]; Tc[:, :3, 3] = s * T[:, :3, 3] @ R.T + t; q = np.median(z["k"], 0); K = np.array([q[0, 0], q[1, 1], q[0, 2], q[1, 2]]) * photos[0].shape[1] / w
else:
    d *= s; Tc, K = arkit[usa], k
corte = np.quantile(c, a.conf); esc = []; frames = []
for i, j in enumerate(usa):
    x = np.where((c[i] > corte) & (d[i] < 4), d[i], 0).astype(np.float32); salto = ndimage.maximum_filter(x, 3) - ndimage.minimum_filter(np.where(x > 0, x, 9), 3) > 0.03 * np.maximum(x, .1); x[salto] = 0; x = np.ascontiguousarray(x)
    if a.escala == "lidar": l, q = fu["LiDAR"][0][j], fu["LiDAR"][1][j]; esc.append(L.esc_depth_align(ptr(x, f32), w, h, ptr(l, f32), 256, 192, 1024, ptr(q, ctypes.c_uint8), 256, 0.0))
    frames.append((x, None, photos[j], Tc[i]))
v, tri, _ = scan(L, frames, K, a.voxel, O.with_suffix(".ply")); np.savez(O.with_suffix(".npz"), v=v, t=tri)
# comun.py quiere una cámara por foto de la captura; nan = no usada.
cam = np.full((len(photos), 3), np.nan); cam[usa] = Tc[:, :3, 3]; np.save(str(O) + "_cam.npy", cam)
print(f"{O.name}: cámaras a {lejos:.1f} mm y {giro:.2f}° de las de ARKit, focal {K[0]:.0f} (real {k[0]:.0f}){f', escala al LiDAR {np.median(esc):.4f}' if esc else ''}, {len(tri)} triángulos", flush=True)
