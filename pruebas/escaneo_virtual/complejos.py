"""Pasa capturas de renderizar.py por lo mismo que hace la app, y compara la 0.9.1 con la actual y con «Afinar la forma con las fotos».
  python complejos.py <captura> … --nucleo libescaner_core.so
LiDAR solo (como viene la app) y poses de ARKit con 3 mm de deriva. No repite la corrección de posición en directo: con 48 fotos sueltas no
representa a un escaneo de cientos de fotogramas. Deja en cada captura malla_<variante>.npz, para comparar.py."""
import argparse
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("acabado.py").read_text().split("\nap = argparse")[0], "acabado", "exec"))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("capturas", nargs="+"); ap.add_argument("--nucleo", required=True)
ap.add_argument("--red", action="store_true", help="solo las variantes con la profundidad de IA (promptda.npy, que deja reconstruir.py --promptda-repo) y con profundidad perfecta"); a = ap.parse_args(); L = core(a.nucleo)
PESO, MOTAS, PLANO = 0.5, 150, -1; P, PP = C.c_void_p, C.POINTER(C.c_void_p)
for n, r, t in [("mesh_load", P, [C.c_char_p]), ("fotos_alinear", C.c_int32, [C.c_char_p, C.c_char_p, P, P, P, C.c_char_p, C.c_size_t]),
                ("acabado", C.c_int32, [C.c_char_p, P, P, P, PP, P, C.c_char_p, C.c_size_t])]:
    f = getattr(L, "esc_" + n); f.restype, f.argtypes = r, t


def afina(S, malla, salida):
    """Los mismos dos pasos que ShapeRefiner.swift."""
    d, err = str(S).encode(), C.create_string_buffer(512); t0 = time.time()
    assert L.esc_fotos_alinear(d, str(malla).encode(), None, None, None, err, 512) == 0, err.value
    m, out = L.esc_mesh_load(str(malla).encode()), C.c_void_p(); assert L.esc_acabado(d, m, None, None, C.byref(out), None, err, 512) == 0, err.value
    L.esc_mesh_export(out, str(salida).encode(), 0); L.esc_mesh_free(m); L.esc_mesh_free(out); return time.time() - t0


for cap in a.capturas:
    D = Path(cap); S = D / "app"; S.mkdir(exist_ok=True); k, poses, depths, photos, arkit, fuentes = carga(D, S, L); prof, conf = fuentes["LiDAR"]
    frames = list(zip(prof, conf, photos, arkit)); mide = medidor(D, depths, poses, k, 0.005)
    g = np.load(D / "verdad.npz")["triangulos"].astype(float); tree = cKDTree(sample(g, max(np.ptp(g.reshape(-1, 3), 0).max() / 500, 0.0005), np.random.default_rng(5)))
    variantes = [("0.9.1", 0.01, False, 0.006, frames), ("0.9.4", 0.005, True, -1, frames), ("0.9.4 a 3 mm", 0.003, True, -1, frames)]
    if a.red:  # lo que hace la app con la red: quitar lo que el LiDAR no respalda, escala del LiDAR y su confianza
        ia = list(zip(*fuentes[next(n for n in fuentes if n != "LiDAR")], photos, arkit))
        variantes = [("IA", 0.005, True, -1, ia), ("IA a 3 mm", 0.003, True, -1, ia), ("perfecta", 0.005, True, -1, [(d, None, p, T) for d, p, T in zip(depths, photos, poses)])]
    for nombre, voxel, objeto, plano, frames in variantes:
        a.objeto, PLANO = objeto, plano; ply_ = S / f"{nombre.replace(' ', '_')}.ply"; v, t, c = scan(L, frames, k, voxel, ply_); filas = [(nombre, v, t, "")]
        if objeto:
            dataset(S, photos, k, arkit); (S / "sparse/0/images_arkit.txt").unlink(missing_ok=True)
            seg = afina(S, ply_, S / "afinada.ply"); filas.append((nombre + " + afinar", *ply(S / "afinada.ply"), f"{seg:.0f} s"))
        for n, v, t, x in filas:
            r = mide(v, t); print(f"{D.name:14s} {n:22s} sitio {r['medio']:5.2f}  forma {r['forma_medio']:5.2f} (p95 {r['forma_p95']:5.1f}) mm  cubierto a 5 mm {r['forma_cub5']:5.1f} %, a 2 mm {r['forma_cub2']:5.1f} %  {x}", flush=True)
            np.savez(D / f"malla_{n.replace(' ', '')}.npz", v=v, t=t, c=c if len(c) == len(v) else np.full((len(v), 3), 180, np.uint8), e=tree.query(v, workers=-1)[0])
