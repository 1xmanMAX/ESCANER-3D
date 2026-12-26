"""Mide la figura de la «foto 3D» (core/src/figura.rs) con las capturas de persona.py: recorte y postura.
  python figura.py <captura> … --nucleo libescaner_core.so [--sigmas 0.5,1,2] [--ver]
LiDAR simulado, una toma por foto, poses con 3 mm de deriva, vóxel de 8 mm como la app. Contra la postura de la foto central y solo lo que alguna foto ve:
error medio y p95 (mm), parte cubierta a 1 y 2 cm, «sobra» (superficie a más de 3 cm de la persona: suelo, muebles, dobles) y borde (largo del borde entre el del mismo
borde alisado: 1 = liso). --mascaras duras: contorno movido y 1 de cada 8 máscaras mala."""
import argparse, ctypes as C, sys
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("ajuste.py").read_text().split('\nif __name__ == "__main__"')[0], str(AQUI.with_name("ajuste.py")), "exec"))
exec(compile(AQUI.with_name("acabado.py").read_text().split("\nap = argparse")[0].split("\nexec(")[-1].split("\n", 1)[1], "acabado", "exec"))
from scipy import ndimage
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("capturas", nargs="+"); ap.add_argument("--nucleo", required=True); ap.add_argument("--sigmas", default="0.5,1,2"); ap.add_argument("--segundos", type=float, default=8); ap.add_argument("--mascaras", default="exactas", choices=["exactas", "duras"]); ap.add_argument("--holguras", default="0"); ap.add_argument("--otra", action="append", default=[], help="nombre=malla.ply: medir también esta, recortada igual (p. ej. la de densa)"); ap.add_argument("--ver", action="store_true"); a = ap.parse_args(); a.objeto = False; PESO, MOTAS, PLANO = 0.5, 150, -1; L, P = core(a.nucleo), C.c_void_p
for n, r, t in [("mesh_load", P, [C.c_char_p]), ("figura_recorta", P, [C.c_char_p, P, f32, f32]), ("tomas_new", P, []), ("tomas_free", None, [P]), ("tomas_add", C.c_int32, [P, C.POINTER(Frame), C.c_double]), ("tomas_funde", P, [P, C.c_double, C.c_double, f32, f32, f32]), ("foto3d", C.c_int32, [C.c_char_p, P, C.c_char_p, u32, P, P, C.POINTER(P), C.c_char_p, C.c_size_t])]:
    f = getattr(L, "esc_" + n); f.restype, f.argtypes = r, t


def datos(m): nv, nt = L.esc_mesh_vertex_count(m), L.esc_mesh_triangle_count(m); return np.ctypeslib.as_array(L.esc_mesh_positions(m), (nv, 3)).astype(float).copy(), np.ctypeslib.as_array(L.esc_mesh_indices(m), (nt, 3)).astype(int).copy()


def borde(v, t):
    """Largo del borde entre el del mismo borde alisado a unos 4 cm."""
    e = np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]); k = np.sort(e, 1); _, i, c = np.unique(k, axis=0, return_index=True, return_counts=True); e = e[i[c == 1]]; sig = {}; [sig.setdefault(x, y) for x, y in e]; lt = ls = 0
    while sig:
        x, _ = next(iter(sig.items())); l = [x]
        while l[-1] in sig: l.append(sig.pop(l[-1]))
        if len(l) < 30: continue
        p = v[l]; d = np.linalg.norm(np.diff(p, axis=0), axis=1); s = np.r_[0, np.cumsum(d)]; m = max(int(s[-1] / 0.004), 8); q = np.stack([np.interp(np.linspace(0, s[-1], m), s, p[:, j]) for j in range(3)], 1); q = np.stack([ndimage.gaussian_filter1d(q[:, j], 5, mode="nearest") for j in range(3)], 1); lt += s[-1]; ls += np.linalg.norm(np.diff(q, axis=0), axis=1).sum()
    return lt / max(ls, 1e-9)


for cap in a.capturas:
    D = Path(cap); (D / "app").mkdir(exist_ok=True); k, poses, depths, photos, arkit, fu = carga(D, D / "app", L); S = D / f"figura_{a.mascaras}"; S.mkdir(exist_ok=True);  # una carpeta por caso: puede haber varios a la vez
    prof, conf = fu["LiDAR"]; n = len(photos); seg = np.linspace(0, a.segundos, n); G = np.load(D / "verdad.npz")["triangulos"].astype(float); rng = np.random.default_rng(0); g = sample(G, 0.004, rng); c0 = min(range(n), key=lambda i: abs(seg[i] - a.segundos / 2)); vis = np.zeros(len(g), bool); T_ = cKDTree(g)
    # Lo que ven las fotos cercanas a la central (la persona casi en esa postura), con holgura.
    for i in range(n):
        q = (g - poses[i][:3, 3]) @ poses[i][:3, :3]; u, w = q[:, 0] / q[:, 2] * k[0] + k[2], q[:, 1] / q[:, 2] * k[1] + k[3]; ok = (u >= 0) & (w >= 0) & (u < 1008) & (w < 756); vis |= ok & (np.abs(depths[i][np.where(ok, w, 0).astype(int), np.where(ok, u, 0).astype(int)] - q[:, 2]) < 0.03)
    g = g[vis]; eje = np.median(g[(g[:, 1] > 0.9) & (g[:, 1] < 1.2), 0]); (S / "masks").mkdir(exist_ok=True); r2 = np.random.default_rng(4)
    for i in range(n):
        m = np.asarray(Image.open(D / f"masks/{i:05}.png")) > 127
        if a.mascaras == "duras":
            f = ndimage.gaussian_filter(r2.normal(size=m.shape), 12); d = ndimage.distance_transform_edt(m) - ndimage.distance_transform_edt(~m); m = d + f / f.std() * 5 - 1 > 0
            if i % 8 == 3: m = np.roll(m, 120, 1) | (np.indices(m.shape)[1] > 850)
        Image.fromarray((m * 255).astype(np.uint8)).save(S / f"masks/{i:05}.png")
    dataset(S, photos, k, arkit); (S / "sparse/0/images_arkit.txt").unlink(missing_ok=True); ds = str(S).encode()

    def fila(nom, m, x=""):
        if not m: print(f"{D.name:16s} {nom:34s} nada"); return
        v, t = datos(m); p = sample(v[t], 0.004, rng); d = T_.query(p)[0] * 1000; e = cKDTree(p).query(g)[0] * 1000; b = d < 30; bz = lambda x: (np.abs(x[:, 0] - eje) > 0.17) & (x[:, 1] > 0.6) & (x[:, 1] < 1.35); print(f"{D.name:16s} {nom:34s} error {d[b].mean():5.1f} (p95 {np.percentile(d[b], 95):4.1f}) mm · brazos {d[b & bz(p)].mean():4.1f} mm, a 1 cm {100 * (e[bz(g)] < 10).mean():2.0f} % · · a 1 cm {100 * (e < 10).mean():4.1f} %, a 2 cm {100 * (e < 20).mean():4.1f} % · sobra {100 * (~b).mean():4.1f} % · borde {borde(v, t):.2f} · {len(t) // 1000} mil {x}", flush=True)
        if a.ver: L.esc_mesh_export(m, str(S / f"{nom.replace(' ', '_').replace(',', '')}.ply").encode(), 0)

    v, t, _ = scan(L, list(zip(prof, conf, photos, arkit)), k, 0.008, S / "lidar.ply"); m0 = L.esc_mesh_load(str(S / "lidar.ply").encode()); o, err = P(), C.create_string_buffer(300); r = L.esc_foto3d(ds, m0, str(S / "f3d").encode(), 256, None, None, C.byref(o), err, 300); fila("hoy: corte por distancia", o.value if r == 0 else None, err.value.decode())
    for h in map(float, a.holguras.split(",")): fila(f"recorte por siluetas{f', holgura {1000 * h:g}' if h else ''}", L.esc_figura_recorta(ds, m0, h, 0.0))
    fila("recorte, con suelo a los pies", L.esc_figura_recorta(ds, m0, 0, -1.0))
    for nom, f in (x.split("=") for x in a.otra): m = L.esc_mesh_load(f.encode()); fila(nom + ", recortada", L.esc_figura_recorta(ds, m, 0, 0.0))
    if a.sigmas == "no": continue
    tomas = L.esc_tomas_new()
    for d, c, im, T, s in zip(prof, conf, photos, arkit, seg): bg = np.ascontiguousarray(np.dstack([im[..., ::-1], np.full(im.shape[:2], 255, np.uint8)])); f = Frame(ptr(d, f32), 256, 192, 1024, ptr(c, C.c_uint8), 256, 0, (f32 * 4)(*(k * 256 / 1008)), (f32 * 16)(*T.T.ravel()), Color(2, 1008, 756, ptr(bg, C.c_uint8), 4032, None, 0)); assert L.esc_tomas_add(tomas, C.byref(f), s) > 0
    for vx, bn in ((0.008, 0.032),):
        for s in [1e6, *map(float, a.sigmas.split(","))]:
            t0 = time.time(); m = L.esc_tomas_funde(tomas, float(seg[c0]), s, 0.05 if s < 1e5 else 1.0, vx, bn); t1 = time.time() - t0; fila(f"{1000 * vx:g} mm, " + (f"postura σ {s:g} s" if s < 1e5 else "todas igual"), L.esc_figura_recorta(ds, m, 0, 0.0), f"{t1:.1f} s")
    L.esc_tomas_free(tomas)
