"""Mide el aplanado del modo objeto: planitud y posición de las pantallas de la escena «escritorio», y que lo curvo no empeore.
  python aplanado.py <captura> … --nucleo libescaner_core.so [--voxel 0.005]
LiDAR solo, poses con 3 mm de deriva y modo objeto, como la app. La primera vez guarda el escaneo en la captura."""
import argparse
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("ajuste.py").read_text().split('\nif __name__ == "__main__"')[0], str(AQUI.with_name("ajuste.py")), "exec"))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("capturas", nargs="+"); ap.add_argument("--nucleo", required=True); ap.add_argument("--voxel", type=float, default=0.005); ap.add_argument("--ver", action="store_true", help="deja las mallas en la captura")
a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = 0.5, 150, -1; L, P = core(a.nucleo), C.c_void_p
for n, r, t in [("mesh_load", P, [C.c_char_p]), ("mesh_aplanar_objeto", P, [P, Planos, C.POINTER(u32)])]:
    f = getattr(L, "esc_" + n); f.restype, f.argtypes = r, t


def datos(m):
    nv, nt = L.esc_mesh_vertex_count(m), L.esc_mesh_triangle_count(m)
    return np.ctypeslib.as_array(L.esc_mesh_positions(m), (nv, 3)).astype(float), np.ctypeslib.as_array(L.esc_mesh_indices(m), (nt, 3)).astype(int)


def pantalla(v, t, c, u, w):
    """Puntos de la malla en el cristal (sin 8 mm de borde): ondulación respecto a su mejor plano y a qué queda ese plano del real."""
    c, u, w = c.astype(float), u.astype(float), w.astype(float); lu, lw = np.linalg.norm(u), np.linalg.norm(w); n = np.cross(u, w) / (lu * lw)
    tri = v[t]; nn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); cen = tri.mean(1) - c
    if np.median((poses[:, :3, 3] - c) @ n) < 0: n = -n
    m = (np.abs(cen @ u / lu) < lu - 0.008) & (np.abs(cen @ w / lw) < lw - 0.008) & (cen @ n > -0.010) & (cen @ n < 0.03) & (nn @ n > 0)  # la cara de atrás del monitor, 2 cm detrás, no cuenta
    if m.sum() < 50: return None
    p = sample(tri[m], 0.002, np.random.default_rng(0)); q = p.mean(0); e = np.linalg.svd((p - q).T @ (p - q))[0][:, 2]; d = np.abs((p - q) @ e) * 1000
    return dict(rms=np.sqrt((d**2).mean()), p95=np.percentile(d, 95), giro=np.degrees(np.arccos(min(1, abs(e @ n)))), lejos=abs((q - c) @ n) * 1000, error=np.abs((p - c) @ n).mean() * 1000)


for cap in a.capturas:
    D = Path(cap); S = D / "app"; S.mkdir(exist_ok=True); base = S / f"objeto_{a.voxel:g}.ply"; cams = np.load(D / "camaras.npz"); poses, k = cams["cam_a_mundo"], cams["k"].astype(float)
    if not base.exists():
        k, poses, depths, photos, arkit, fuentes = carga(D, S, L); prof, conf = fuentes["LiDAR"]; scan(L, list(zip(prof, conf, photos, arkit)), k, a.voxel, base)
    depths = [np.load(D / f"prof_{i:03}.npy") for i in range(len(poses))]; mide = medidor(D, depths, poses, k, a.voxel)
    m0 = L.esc_mesh_load(str(base).encode()); filas = [("sin aplanar", m0, 0, 0.0)]
    for nombre, f, p in [("aplanar 6 mm", L.esc_mesh_aplanar, Planos(0.006, 0, 0)), ("aplanar_objeto", L.esc_mesh_aplanar_objeto, Planos(0, 0, 0))]:
        n, t0 = u32(), time.time(); filas.append((nombre, f(m0, p, C.byref(n)), n.value, time.time() - t0))
    # Lo que se ve en la app: después se aligera (RustScanner.lightened).
    for nombre, m in [("solo aligerar", m0), ("objeto+aligerar", filas[-1][1])]:
        t0 = time.time(); filas.append((nombre, L.esc_mesh_aligerar(m, Ligera(0.001, -1, 0, 0)), 0, time.time() - t0))
    ref = None
    for nombre, m, n, seg in filas:
        v, t = datos(m); r = mide(v, t); ref = ref or r; x = lambda c: f"{r[c]:5.2f} ({100 * (r[c] / ref[c] - 1):+5.1f} %)"
        print(f"{D.name:10s} {nombre:15s} {n:3d} planos {seg:4.1f} s {len(t) // 1000:4d} mil tri | sitio {x('medio')} forma {x('forma_medio')} p95 {x('forma_p95')} | a 5 mm {r['forma_cub5']:.1f} %, a 2 mm {r['forma_cub2']:.1f} %", flush=True)
        for q, s in zip(("portátil", "monitor", "tableta"), np.load(D / "pantallas.npy") if (D / "pantallas.npy").exists() else []):
            z = pantalla(v, t, *s); print(f"{'':12s}{q:9s}" + ("sin malla" if z is None else f"ondulación {z['rms']:5.2f} mm, p95 {z['p95']:5.2f} | plano a {z['lejos']:5.2f} mm y {z['giro']:4.2f}° del real | error {z['error']:5.2f}"), flush=True)
        if a.ver: L.esc_mesh_export(m, str(S / f"{nombre.replace(' ', '_')}.ply").encode(), 0)
