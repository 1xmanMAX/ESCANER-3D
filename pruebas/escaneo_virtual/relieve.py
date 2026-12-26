"""Mide el relieve desde las fotos (core/src/relieve.rs) sobre lo que deja acabado.py --trabajo: base.ply, fotos y poses ajustadas.
  python relieve.py <captura> --trabajo <carpeta de acabado.py> --nucleo libescaner_core.so --bin ../../core/target/release/examples [clave=valor,… | -] …
Cada argumento final es una variante de examples/relieve.rs. Tras cada una se mide también con «afinar» encima."""
import argparse, subprocess
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("acabado.py").read_text().split("\nap = argparse")[0], "acabado", "exec"))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("--trabajo", required=True); ap.add_argument("--nucleo", required=True); ap.add_argument("--bin", required=True); ap.add_argument("variantes", nargs="*")
a = ap.parse_args(); D, S, B = Path(a.captura), Path(a.trabajo), Path(a.bin); L = core(a.nucleo); z = np.load(S / "base.npz")
mide = medidor(D, [np.load(D / f"prof_{i:03}.npy") for i in range(len(z["poses"]))], z["poses"], z["k"], 0.005)
g = np.load(D / "verdad.npz")["triangulos"].astype(float); tree = cKDTree(sample(g, max(np.ptp(g.reshape(-1, 3), 0).max() / 500, 0.0005), np.random.default_rng(5)))


if (D / "promptda.npy").exists() and not (S / "profundidad").exists():  # la profundidad de IA, como la dejaría la app: mitad de lado
    (S / "profundidad").mkdir(); (S / "tmp").mkdir(exist_ok=True); red = carga(D, S / "tmp", L)[-1]
    for i, d in enumerate(red[next(n for n in red if n != "LiDAR")][0]):
        d = np.ascontiguousarray(d[::2, ::2], np.float32); (S / f"profundidad/{i:05}.bin").write_bytes(np.array(d.shape[::-1], np.uint32).tobytes() + d.tobytes())


def fila(n, p, x=""):
    v, t = ply(p); r = mide(v, t)
    print(f"{D.name:13s} {n:30s} forma {r['forma_medio']:5.2f} (p95 {r['forma_p95']:5.1f}) mm  a 5 mm {r['forma_cub5']:5.1f} %, a 2 mm {r['forma_cub2']:5.1f} %  {x}", flush=True)
    return v, t


def corre(ej, ent, sal, *par):
    o = subprocess.run([B / ej, S, ent, sal, *par], capture_output=True, text=True); assert o.returncode == 0, o.stderr
    return o.stdout.strip()


fila("LiDAR", S / "base.ply"); x = corre("acabado", S / "base.ply", S / "r_a.ply"); fila("LiDAR + afinar", S / "r_a.ply")
for n, var in enumerate(a.variantes or ["-"]):
    x = corre("relieve", S / "base.ply", S / "r.ply", *([] if var == "-" else var.split(","))); v, t = fila("relieve " + var, S / "r.ply", x)
    corre("acabado", S / "r.ply", S / "ra.ply"); v, t = fila("relieve + afinar " + var, S / "ra.ply")
    np.savez(D / f"malla_relieve{n}.npz", v=v, t=t, c=np.full((len(v), 3), 180, np.uint8), e=tree.query(v, workers=-1)[0])
