"""Paredes finas: huecos, reverso a la vista, precisión, tiempo y memoria de cada forma de fundir.
  python huecos.py <captura> … --nucleo libescaner_core.so [--voxel 0.005] [--variantes espacio,objeto,objeto+lados]
LiDAR solo y poses con 3 mm de deriva. «Huecos»: píxeles del objeto (como en core/examples/bordes.rs, por encima de 4 mm) donde no hay malla o
la que hay está 3 cm por detrás. «Revés»: donde lo primero que se ve es una cara por detrás. En 12 fotos."""
import argparse
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("ajuste.py").read_text().split('\nif __name__ == "__main__"')[0], str(AQUI.with_name("ajuste.py")), "exec"))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("capturas", nargs="+"); ap.add_argument("--nucleo", required=True); ap.add_argument("--voxel", type=float, default=0.005); ap.add_argument("--variantes", default="espacio,objeto,objeto+lados"); ap.add_argument("--ver", action="store_true")
a = ap.parse_args(); L, P = core(a.nucleo), C.c_void_p
for n, r, t in [("scanner_set_object_mode", None, [P, C.c_uint8]), ("scanner_set_split_sides", None, [P, C.c_uint8]), ("scanner_memory_bytes", C.c_uint64, [P]), ("mesh_load", P, [C.c_char_p])]:
    f = getattr(L, "esc_" + n); f.restype, f.argtypes = r, t


def funde(frames, k, variante, salida):
    s = L.esc_scanner_new(Params(a.voxel, max(4 * a.voxel, 0.015), 0.15, 4.0, 128)); L.esc_scanner_set_object_mode(s, "objeto" in variante); L.esc_scanner_set_split_sides(s, "lados" in variante); ms = []
    for d, c, rgb, T in frames:
        h, w = d.shape; d = np.ascontiguousarray(d, np.float32); c = np.ascontiguousarray(c, np.uint8); bgra = np.ascontiguousarray(np.dstack([rgb[..., ::-1], np.full(rgb.shape[:2], 255, np.uint8)]))
        f = Frame(ptr(d, f32), w, h, w * 4, ptr(c, C.c_uint8), w, 1, (f32 * 4)(*(k * w / rgb.shape[1])), (f32 * 16)(*T.T.ravel()), Color(2, rgb.shape[1], rgb.shape[0], ptr(bgra, C.c_uint8), rgb.shape[1] * 4, None, 0))
        t0 = time.perf_counter(); L.esc_scanner_integrate(s, C.byref(f)); ms.append((time.perf_counter() - t0) * 1000)
    mb = L.esc_scanner_memory_bytes(s) / 1e6; t0 = time.perf_counter(); m = L.esc_scanner_extract_mesh(s, 0.5, 3); sm = time.perf_counter() - t0
    q = L.esc_mesh_remove_loose(m, 0, 150, None); L.esc_mesh_free(m); L.esc_scanner_free(s); nv, nt = L.esc_mesh_vertex_count(q), L.esc_mesh_triangle_count(q)
    v, t = np.ctypeslib.as_array(L.esc_mesh_positions(q), (nv, 3)).astype(float), np.ctypeslib.as_array(L.esc_mesh_indices(q), (nt, 3)).astype(int); L.esc_mesh_export(q, str(salida).encode(), 0); L.esc_mesh_free(q)
    return v, t, np.median(ms[len(ms) // 2:]), mb, sm


def mira(v, t, depths, poses, k, radio, D, nombre):
    """Dibuja la malla con puntos sueltos muy juntos (medio píxel) a un cuarto de resolución."""
    c = v[t].mean(1); t = t[(np.hypot(c[:, 0], c[:, 2]) < radio + 0.3) & (c[:, 1] < 0.9)]; tri = v[t]; n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); ar = np.linalg.norm(n, axis=1); rng = np.random.default_rng(0)
    paso = 0.0011 if radio < 0.8 else 0.0014; i = rng.choice(len(t), int(min(ar.sum() / 2 / paso**2, 6e6)), p=ar / ar.sum()); x, y = rng.random((2, len(i), 1)); g = x + y > 1; x, y = np.where(g, 1 - x, x), np.where(g, 1 - y, y)
    p = tri[i, 0] + x * (tri[i, 1] - tri[i, 0]) + y * (tri[i, 2] - tri[i, 0]); n = n[i]; e = 4; tot = [0, 0, 0]
    for f in range(1, len(poses), 4):
        T, z = poses[f], depths[f][e // 2::e, e // 2::e]; h, w = z.shape; q = (p - T[:3, 3]) @ T[:3, :3]; ok = q[:, 2] > 0.05; u, r = (np.full(len(q), -1) for _ in range(2)); u[ok] = (q[ok, 0] / q[ok, 2] * k[0] + k[2]) / e; r[ok] = (q[ok, 1] / q[ok, 2] * k[1] + k[3]) / e
        ok &= (u >= 0) & (r >= 0) & (u < w) & (r < h); o = np.flatnonzero(ok); o = o[np.argsort(-q[o, 2], kind="stable")]; j = r[o].astype(int) * w + u[o].astype(int); zb, de = np.full(h * w, np.inf), np.zeros(h * w, bool); zb[j] = q[o, 2]
        de[j] = (n[o] * (T[:3, 3] - p[o])).sum(1) < 0; y, x = np.mgrid[0:h, 0:w]; X = T[:3, 3] + np.stack([((x + .5) * e - k[2]) / k[0], ((y + .5) * e - k[3]) / k[1], np.ones((h, w))], -1) @ T[:3, :3].T * z[..., None]
        ob = ((z > 0) & (z < 5) & (X[..., 1] > 0.004) & (X[..., 1] < 0.7) & (np.hypot(X[..., 0], X[..., 2]) < radio)).ravel(); hu = zb > z.ravel() + 0.03; tot[0] += ob.sum(); tot[1] += (ob & hu).sum(); tot[2] += (ob & ~hu & de).sum()
        if a.ver and f in (1, 21, 37): im = np.full((h * w, 3), 230, np.uint8); im[ob] = 120; im[ob & de] = (40, 200, 40); im[ob & hu] = (40, 60, 230); Image.fromarray(im.reshape(h, w, 3)).resize((w * 2, h * 2), 0).save(D / f"app/huecos_{nombre}_{f}.png")
    return 100 * tot[1] / tot[0], 100 * tot[2] / tot[0]


for cap in a.capturas:
    D = Path(cap); S = D / "app"; S.mkdir(exist_ok=True); k, poses, depths, photos, arkit, fuentes = carga(D, S, L); prof, conf = fuentes["LiDAR"]; mide = medidor(D, depths, poses, k, a.voxel); radio = 0.5 * np.linalg.norm(poses[:, :3, 3], axis=1).mean(); ref = None
    for nombre in a.variantes.split(","):
        v, t, ms, mb, sm = funde(list(zip(prof, conf, photos, arkit)), k, nombre, S / f"huecos_{nombre}.ply"); r = mide(v, t); hu, re = mira(v, t, depths, poses, k, radio, D, nombre); ref = ref or r if "lados" in nombre or nombre == "objeto" else None
        ref = r if nombre == "objeto" else ref; x = lambda c: f"{r[c]:5.2f}" + (f" ({100 * (r[c] / ref[c] - 1):+5.1f} %)" if ref else " " * 10)
        print(f"{D.name:11s} {nombre:14s} huecos {hu:5.1f} %  revés {re:4.1f} % | sitio {x('medio')} forma {x('forma_medio')} p95 {x('forma_p95')} a 5 mm {r['forma_cub5']:5.1f} % | {ms:5.1f} ms/fotograma {mb:6.1f} MB malla {sm:.2f} s {len(t) // 1000} mil tri", flush=True)
