"""Une la profundidad de una red multivista (multivista.py --entrada poses) con los pasos de la app: alinear fotos, relieve y afinar.
  python multivista_app.py <captura> <red.npz> --nucleo libescaner_core.so --ejemplos <carpeta con relieve y acabado> [--pasos red,red+afinar,lidar+relieve+afinar,red+relieve+afinar]"""
import argparse, os, subprocess, sys
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("acabado.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("acabado.py")), "exec"))
from scipy import ndimage

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("red"); ap.add_argument("--nucleo", required=True); ap.add_argument("--ejemplos", required=True); ap.add_argument("--salida", default=".")
ap.add_argument("--voxel", type=float, default=0.003); ap.add_argument("--pasos", default="red,red+afinar,lidar+relieve+afinar,red+relieve+afinar"); ap.add_argument("--ancla", action="store_true", help="corregir la escala con una sola mediana del LiDAR"); ap.add_argument("--relieve", default="", help="clave=valor,… para examples/relieve")
a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = 0.5, 150, -1; L = core(a.nucleo); D = Path(a.captura); S = Path(a.salida) / f"{D.name}_{Path(a.red).stem}{'_ancla' * a.ancla}"; S.mkdir(parents=True, exist_ok=True)
L.esc_fotos_alinear.argtypes = [C.c_char_p, C.c_char_p, C.c_void_p, C.c_void_p, C.c_void_p, C.c_char_p, C.c_size_t]
k, poses, depths, photos, arkit, fu = carga(D, S, L); lidar, conf = fu["LiDAR"]; z = np.load(a.red); assert str(z["entrada"]) != "fotos"; d, c, usa = z["d"], z["c"], z["usa"]; T = z["T"].astype(float)
ca, cb = T[:, :3, 3], arkit[usa][:, :3, 3]; A, B = ca - ca.mean(0), cb - cb.mean(0); U, s_, Vt = np.linalg.svd(A.T @ B); e = (s_ * np.array([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])).sum() / (A**2).sum()
corte = np.quantile(c, 0.1); prof = []
for x, q in zip(d, c):
    x = np.where((q > corte) & (x * e < 4), x * e, 0).astype(np.float32); y = np.where(x > 0, x, 9); x[ndimage.maximum_filter(x, 3) - ndimage.minimum_filter(y, 3) > 0.03 * np.maximum(x, .1)] = 0; prof.append(np.ascontiguousarray(x))
if a.ancla:  # una sola escala para todas las fotos: la mediana del LiDAR fiable (idea de la sesión de malla)
    def razon(x, l, q):
        h, w = x.shape; y = x[((np.arange(192) + .5) * h / 192).astype(int)][:, ((np.arange(256) + .5) * w / 256).astype(int)]; m = (y > 0) & (l > 0) & (q == 2); return np.median(l[m] / y[m]) if m.sum() > 500 else np.nan
    r = np.array([razon(x, lidar[j], conf[j]) for x, j in zip(prof, usa)]); g = np.nanmedian(r); prof = [x * np.float32(g) for x in prof]; print(f"escala del LiDAR: {g:.4f} (entre fotos, {np.nanstd(r):.4f})")
mide = medidor(D, depths, poses, k, 0.005); fotos = [photos[i] for i in usa]


def fila(n, v, t, x=""):
    r = mide(v, t); np.savez(S / f"malla_{n}.npz", v=v, t=t); print(f"{D.name:13s} {n:22s} forma {r['forma_medio']:5.2f} (p95 {r['forma_p95']:5.1f}) mm  a 5 mm {r['forma_cub5']:5.1f} %, a 2 mm {r['forma_cub2']:5.1f} %  {x}", flush=True)


def corre(que, *args):
    t0 = time.time(); o = subprocess.run([str(Path(a.ejemplos) / que), *map(str, args)], capture_output=True, text=True); assert o.returncode == 0, o.stderr[-800:]; return f"{que} {time.time() - t0:.0f} s"


for paso in a.pasos.split(","):
    base, *resto = paso.split("+"); m = S / f"{base}.ply"
    if not m.exists(): scan(L, [(x, None, p, T_) for x, p, T_ in zip(prof, fotos, arkit[usa])] if base == "red" else list(zip(lidar, conf, photos, arkit)), k, a.voxel if base == "red" else 0.005, m)
    x = []
    if resto:
        W = S / f"app_{base}"; W.mkdir(exist_ok=True); dataset(W, fotos, k, arkit[usa]); (W / "sparse/0/images_arkit.txt").unlink(missing_ok=True); (W / "profundidad").mkdir(exist_ok=True)
        for i, q in enumerate(prof): (W / f"profundidad/{i:05}.bin").write_bytes(np.array(q.shape[::-1], np.uint32).tobytes() + q.tobytes())
        err = C.create_string_buffer(512); t0 = time.time(); assert L.esc_fotos_alinear(str(W).encode(), str(m).encode(), None, None, None, err, 512) == 0, err.value; x.append(f"alinear {time.time() - t0:.0f} s")
    for r in resto:
        n = S / f"{m.stem}_{r}.ply"; x.append(corre("relieve", W, m, n, "ia=1", *filter(None, a.relieve.split(","))) if r == "relieve" else corre("acabado", W, m, n)); m = n
    fila(paso, *ply(m), " · ".join(x))
