"""Mide la corrección por tipo de objeto (core/src/elementos.rs) sobre una captura de renderizar.py con sus máscaras (ml/elementos/mascaras.py).
  python elementos.py <captura> --dataset <carpeta de acabado.py con base.ply> --nucleo libescaner_core.so [--clase 72]
`--clase` pone la misma clase a todos los objetos: sirve para ver que una clase equivocada no estropea nada."""
import argparse, ctypes as C, time
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("acabado.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("acabado.py")), "exec"))


class Info(C.Structure):
    _fields_ = [(n, u32) for n in ("clase", "tipo", "estado", "fotos", "vertices")] + [("nota", f32), ("movido", f32), ("medida", f32), ("centro", f32 * 3)]


def corrige(L, S, z, clase=None):
    P = C.c_void_p
    for n, r, a_ in [("elementos_new", P, [P]), ("elementos_mascara", C.c_int32, [P, C.c_char_p, C.c_char_p, u32, f32, f32p, u32, u32]), ("elementos_resolver", u32, [P]), ("elementos_info", C.c_int32, [P, u32, P]),
                     ("elementos_clase", C.c_int32, [P, u32, u32]), ("elementos_vertices", C.c_int32, [P, P]), ("elementos_corregir", P, [P]), ("elementos_free", None, [P]), ("mesh_load", P, [C.c_char_p])]:
        f = getattr(L, "esc_" + n); f.restype, f.argtypes = r, a_
    t = time.time(); m = L.esc_mesh_load(bytes(S / "base.ply")); e = L.esc_elementos_new(m)
    for i, c, s, k in zip(z["foto"], z["clase"], z["nota"], z["mascara"]):
        k = np.ascontiguousarray(k, np.float32); L.esc_elementos_mascara(e, bytes(S), f"{i:05}.jpg".encode(), int(c), float(s), ptr(k, f32), k.shape[1], k.shape[0])
    n = L.esc_elementos_resolver(e); t1 = time.time() - t
    if clase is not None: [L.esc_elementos_clase(e, i, clase) for i in range(n)]
    r = L.esc_elementos_corregir(e); t2 = time.time() - t - t1; nv = L.esc_mesh_vertex_count(r); v = np.ctypeslib.as_array(L.esc_mesh_positions(r), (nv, 3)).astype(float); de = np.empty(nv, np.int32); L.esc_elementos_vertices(e, de.ctypes.data); inf = []
    for i in range(n): q = Info(); L.esc_elementos_info(e, i, C.byref(q)); inf.append(q)
    L.esc_elementos_free(e); L.esc_mesh_free(r); L.esc_mesh_free(m); return v, de, inf, (t1, t2)


def cristales(D, v0, ns, mallas):
    """Cada pantalla: ondulación (desviación al plano propio), distancia media al cristal, giro y, tumbada, altura sobre la mesa. mm y grados."""
    for j, (c, u, w) in enumerate(np.load(D / "pantallas.npy").astype(float)):
        a, b = np.linalg.norm(u), np.linalg.norm(w); n = np.cross(u, w) / a / b; ojo = np.array([0, 1.0, 0]) if abs(n[1]) > .9 else np.array([0, 0, 1.0]); n *= np.sign(n @ ojo); d = v0 - c
        m = (np.abs(d @ u / a) < a - .008) & (np.abs(d @ w / b) < b - .008) & (np.abs(d @ n) < .025) & (ns @ n > .3); out = []
        for v in mallas:
            p = v[m]; g = np.linalg.svd(p - p.mean(0), full_matrices=False)[2][2]; r = (p - p.mean(0)) @ g; t = f"{1e3 * r.std():5.2f} | {1e3 * ((p - c) @ n).mean():+5.2f} | {np.degrees(np.arccos(min(1, abs(g @ n)))):4.2f}°"
            if abs(n[1]) > .9:
                q = v[(np.abs(d @ u / a) > a + .03) & (np.abs(d @ u / a) < a + .06) & (np.abs(d @ w / b) < b + .06) & (np.abs(d @ n) < .03)]; t += f" | alto {1e3 * (np.median(p[:, 1]) - np.median(q[:, 1])):.1f}"
            out.append(t)
        print(f"  cristal {j}: {m.sum()} vértices, ondulación | sitio | giro: " + "  →  ".join(out))


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("--dataset", required=True); ap.add_argument("--nucleo", required=True); ap.add_argument("--clase", type=int, action="append"); ap.add_argument("--salida")
a = ap.parse_args(); D, S, L = Path(a.captura), Path(a.dataset), core(a.nucleo)
NOMBRE = {44: "botella", 46: "copa", 47: "taza", 51: "cuenco", 72: "pantalla", 73: "portátil", 74: "ratón", 75: "mando", 76: "teclado", 77: "móvil", 84: "libro", 86: "jarrón", 88: "peluche"}; HECHO = ["sin regla", "CORREGIDO", "otra forma", "pocos datos"]
b = np.load(S / "base.npz"); depths = [np.load(D / f"prof_{i:03}.npy") for i in range(len(b["poses"]))]; mide = medidor(D, depths, b["poses"], b["k"], 0.005); v0, t = ply(S / "base.ply")
fn = np.cross(v0[t[:, 1]] - v0[t[:, 0]], v0[t[:, 2]] - v0[t[:, 0]]); ns = np.zeros_like(v0); [np.add.at(ns, t[:, k], fn) for k in range(3)]; ns /= np.maximum(np.linalg.norm(ns, axis=1, keepdims=True), 1e-12)
r0 = mide(v0, t); z = np.load(D / "elementos.npz")
for clase in a.clase or [None]:
    v, de, inf, s = corrige(L, S, z, clase); r = mide(v, t)
    print(f"{D.name}, {'clases de las fotos' if clase is None else 'todo como ' + NOMBRE.get(clase, str(clase))}: forma {r0['forma_medio']:.2f}/{r0['forma_p95']:.2f} → {r['forma_medio']:.2f}/{r['forma_p95']:.2f} mm, a 2 mm {r0['forma_cub2']:.1f} → {r['forma_cub2']:.1f} %   {s[0]:.1f} + {s[1]:.1f} s")
    for i, q in enumerate(inf): print(f"  {NOMBRE.get(q.clase, q.clase)!s:9s} nota {q.nota:.2f}, {q.fotos} fotos, {q.vertices} vértices en ({', '.join(f'{x:+.2f}' for x in q.centro)}): {HECHO[q.estado]}, movido {q.movido:.2f} mm, medida {q.medida:.1f} mm")
    if (D / "pantallas.npy").exists(): cristales(D, v0, ns, [v0, v])
    if a.salida: np.savez(a.salida, v0=v0, v=v, t=t, de=de)
