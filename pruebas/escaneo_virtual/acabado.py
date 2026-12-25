"""Mide el acabado de precisión (core/src/acabado.rs) con las capturas de renderizar.py, sobre la configuración actual de la app: LiDAR,
ajuste conjunto de poses, modo objeto. Compara la malla de partida y la acabada, con fotos limpias o degradadas y poses ajustadas o exactas.
  (cd ../../core && cargo rustc --release --lib --crate-type cdylib && cargo build --release --example acabado)
  python acabado.py <captura> --voxel 0.005 --nucleo libescaner_core.so --acabado target/release/examples/acabado [--fotos-duras] [--exactas] [clave=valor … | lista] …
Cada argumento final es una variante: claves de examples/acabado.rs separadas por comas («-» = valores por defecto)."""
import argparse, subprocess, sys
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("ajuste.py").read_text().replace('if __name__ == "__main__":', "if False:"), str(AQUI.with_name("ajuste.py")), "exec"))


def dataset(S, photos, k, poses):
    (S / "images").mkdir(parents=True, exist_ok=True); (S / "sparse/0").mkdir(parents=True, exist_ok=True); h, w = photos[0].shape[:2]; f = []
    (S / "sparse/0/cameras.txt").write_text(f"1 PINHOLE {w} {h} {k[0]} {k[1]} {k[2]} {k[3]}\n")
    for i, (p, T) in enumerate(zip(photos, poses)):
        Image.fromarray(p).save(S / f"images/{i:05}.jpg", quality=92); M = np.linalg.inv(T); q = Rotation.from_matrix(M[:3, :3]).as_quat()
        f.append(f"{i + 1} {q[3]} {q[0]} {q[1]} {q[2]} {M[0, 3]} {M[1, 3]} {M[2, 3]} 1 {i:05}.jpg\n\n")
    (S / "sparse/0/images.txt").write_text("".join(f))


def ply(p):
    b = p.read_bytes(); i = b.index(b"end_header\n") + 11; c = b[:i].decode().split("\n"); nv, nt = (int(next(l for l in c if l.startswith("element " + e)).split()[2]) for e in ("vertex", "face"))
    paso = (len(b) - i - 13 * nt) // nv; v = np.frombuffer(b, np.uint8, nv * paso, i).reshape(nv, paso)[:, :12].copy().view(np.float32)
    return v.astype(float), np.frombuffer(b, np.uint8, nt * 13, i + nv * paso).reshape(nt, 13)[:, 1:].copy().view(np.uint32).astype(int)


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("--voxel", type=float, default=0.005); ap.add_argument("--nucleo", required=True); ap.add_argument("--acabado", required=True)
ap.add_argument("--fotos-duras", action="store_true"); ap.add_argument("--exactas", action="store_true"); ap.add_argument("--trabajo"); ap.add_argument("variantes", nargs="*")
a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = 0.5, 150, -1
D, L = Path(a.captura), core(a.nucleo); S = Path(a.trabajo or a.captura) / f"{D.name}_{a.voxel * 1000:g}{'_duras' * a.fotos_duras}{'_exactas' * a.exactas}"
if not (S / "base.ply").exists():
    S.mkdir(parents=True, exist_ok=True); k, poses, depths, photos, arkit, fuentes = carga(D, S, L)
    photos = endurece(photos, 0) if a.fotos_duras else photos; prof, conf = fuentes["LiDAR"]
    ds, Ts, _, _ = ajusta(L, prof, conf, photos, k, arkit, corrige_prof=1)
    if a.exactas: Ts = poses
    dataset(S, photos, k, Ts); np.savez(S / "base.npz", poses=poses, k=k); scan(L, list(zip(ds, conf, photos, Ts)), k, a.voxel, S / "base.ply")
z = np.load(S / "base.npz"); depths = [np.load(D / f"prof_{i:03}.npy") for i in range(len(z["poses"]))]; mide = medidor(D, depths, z["poses"], z["k"], a.voxel)


def fila(n, r, x=""): print(f"{S.name:22s} {n:26s} sitio {r['medio']:5.2f}/{r['p95']:6.2f}  forma {r['forma_medio']:5.2f}/{r['forma_p95']:6.2f} mm  a 5 mm {r['forma_cub5']:5.1f} %, a 2 mm {r['forma_cub2']:5.1f} %  {x}", flush=True)


b = mide(*ply(S / "base.ply")); fila("malla de partida", b)
for v in a.variantes or ["-"]:
    o = subprocess.run([a.acabado, S, S / "base.ply", S / "acabada.ply", *([] if v == "-" else v.split(","))], capture_output=True, text=True); assert o.returncode == 0, o.stderr
    r = mide(*ply(S / "acabada.ply")); fila(v, r, f"{100 * (r['forma_medio'] / b['forma_medio'] - 1):+.0f} %  " + o.stdout.strip())
