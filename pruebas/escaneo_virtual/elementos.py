"""Mide la corrección por tipo de objeto (core/src/elementos.rs) sobre una captura de renderizar.py con sus máscaras (ml/elementos/mascaras.py).
  python elementos.py <captura> --dataset <carpeta de acabado.py con base.ply> --nucleo libescaner_core.so [--clase 72]
`--clase` pone la misma clase a todos los objetos: sirve para ver que una clase equivocada no estropea nada."""
import argparse, ctypes as C, time
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("acabado.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("acabado.py")), "exec"))


class Info(C.Structure):
    _fields_ = [(n, u32) for n in ("clase", "tipo", "estado", "fotos", "vertices")] + [("nota", f32), ("movido", f32), ("medida", f32), ("relleno", f32), ("centro", f32 * 3)]


def corrige(L, S, malla, z, clase=None):
    P = C.c_void_p
    for n, r, a_ in [("elementos_new", P, [P]), ("elementos_mascara", C.c_int32, [P, C.c_char_p, C.c_char_p, u32, f32, f32p, u32, u32]), ("elementos_resolver", u32, [P]), ("elementos_info", C.c_int32, [P, u32, P]),
                     ("elementos_clase", C.c_int32, [P, u32, u32]), ("elementos_vertices", C.c_int32, [P, P]), ("elementos_corregir", P, [P]), ("elementos_free", None, [P]), ("mesh_load", P, [C.c_char_p])]:
        f = getattr(L, "esc_" + n); f.restype, f.argtypes = r, a_
    t0 = time.time(); m = L.esc_mesh_load(bytes(malla)); e = L.esc_elementos_new(m)
    for i, c, s, k in zip(z["foto"], z["clase"], z["nota"], z["mascara"]):
        k = np.ascontiguousarray(k, np.float32); L.esc_elementos_mascara(e, bytes(S), f"{i:05}.jpg".encode(), int(c), float(s), ptr(k, f32), k.shape[1], k.shape[0])
    n = L.esc_elementos_resolver(e); t1 = time.time() - t0
    if clase is not None: [L.esc_elementos_clase(e, i, clase) for i in range(n)]
    r = L.esc_elementos_corregir(e); t2 = time.time() - t0 - t1; nv = L.esc_mesh_vertex_count(r); v = np.ctypeslib.as_array(L.esc_mesh_positions(r), (nv, 3)).astype(float); t = np.ctypeslib.as_array(L.esc_mesh_indices(r), (L.esc_mesh_triangle_count(r), 3)).astype(int); de = np.empty(L.esc_mesh_vertex_count(m), np.int32); L.esc_elementos_vertices(e, de.ctypes.data); inf = []
    for i in range(n): q = Info(); L.esc_elementos_info(e, i, C.byref(q)); inf.append(q)
    L.esc_elementos_free(e); L.esc_mesh_free(r); L.esc_mesh_free(m); return v, t, de, inf, (t1, t2)


def cristales(D, mallas):
    """Cada pantalla, en la superficie que mira hacia fuera a menos de 25 mm del cristal: ondulación (desviación a su propio plano), distancia
    media al cristal, giro, parte del cristal con superficie a menos de 5 mm y, si está tumbada, altura sobre la mesa. mm, grados y %."""
    rng = np.random.default_rng(0); caras = []
    for v, t in mallas:
        tri = v[t]; tri = tri[(np.abs(tri.mean(1)) < 1).all(1)]; f = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); a = np.linalg.norm(f, axis=1); k = rng.choice(len(tri), 1500000, p=a / a.sum())
        x, y = rng.random((2, len(k), 1)); s = (x + y) > 1; x, y = np.where(s, 1 - x, x), np.where(s, 1 - y, y); caras.append((tri[k, 0] + x * (tri[k, 1] - tri[k, 0]) + y * (tri[k, 2] - tri[k, 0]), f[k] / np.maximum(a[k, None], 1e-12)))
    for j, (c, u, w) in enumerate(np.load(D / "pantallas.npy").astype(float)):
        a, b = np.linalg.norm(u), np.linalg.norm(w); n = np.cross(u, w) / a / b; ojo = np.array([0, 1.0, 0]) if abs(n[1]) > .9 else np.array([0, 0, 1.0]); n *= np.sign(n @ ojo); out = []
        for q, nq in caras:
            d = q - c; X, Y, Z = d @ u / a, d @ w / b, d @ n; m = (np.abs(X) < a - .008) & (np.abs(Y) < b - .008) & (np.abs(Z) < .025) & (nq @ n > .3); p = q[m]; g = np.linalg.svd((p - p.mean(0))[::7], full_matrices=False)[2][2]
            s = np.abs(Z) < .005; H = np.histogram2d(X[m & s], Y[m & s], bins=[int(2 * a / .008), int(2 * b / .008)], range=[[-a + .008, a - .008], [-b + .008, b - .008]])[0]
            t = f"{1e3 * ((p - p.mean(0)) @ g).std():5.2f} | {1e3 * Z[m].mean():+5.2f} | {np.degrees(np.arccos(min(1, abs(g @ n)))):4.2f}° | {100 * (H > 0).mean():3.0f} %"
            if abs(n[1]) > .9:
                r = (np.abs(X) > a + .03) & (np.abs(X) < a + .06) & (np.abs(Y) < b + .06) & (np.abs(Z) < .03); t += f" | alto {1e3 * (np.median(p[:, 1]) - np.median(q[r, 1])):.1f}"
            out.append(t)
        print(f"  cristal {j}, ondulación | sitio | giro | cubierto: " + "  →  ".join(out))
    # Teclas (renderizar.py): 13×5 de 19×17 mm y 1,5 mm de alto. Cuánto sobresalen de los huecos que hay entre ellas.
    out = []; x0 = np.load(D / "pantallas.npy")[0, 0].astype(float) - np.array([-0.18, 0, 0])  # la escena entera se centra en x
    for q, nq in caras:
        z = q[:, 2] + 0.05 - (np.load(D / "pantallas.npy")[0, 0, 2] + 0.062 + 0.105 * np.sin(np.radians(20))) * 0; X = q[:, 0] - x0[0] + 0.18; dz = q[:, 2] - desz(D); m = (nq[:, 1] > .7) & (np.abs(q[:, 1] - .016) < .015) & (np.abs(X) < .15) & (dz > -.045) & (dz < .063)
        fx, fz = np.abs((X[m] / .0225 + .5) % 1 - .5) * .0225, np.abs(((dz[m] + .0) / .021 + .5) % 1 - .5) * .021; h = q[m, 1] * 1e3; A = np.c_[X[m], dz[m], np.ones(m.sum())]; h = h - A @ np.linalg.lstsq(A, h, rcond=None)[0]
        t = (fx < .007) & (fz < .006); e = (fx > .0102) | (fz > .0092); out.append(f"{h[t].mean() - h[e].mean():+.2f} mm, desviación {h.std():.2f}")
    print("  teclas (sobresalen 1,5 mm): " + "  →  ".join(out))


def desz(D):
    """z en la escena de la fila de teclas del fondo (en renderizar.py, y = 0.03 con el portátil en y = -0.05; aquí z = -y)."""
    c = np.load(D / "pantallas.npy")[0, 0].astype(float); return c[2] + 0.062 + 0.105 * np.sin(np.radians(20)) + 0.003 * np.cos(np.radians(20)) - 0.03


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("--dataset", required=True); ap.add_argument("--nucleo", required=True); ap.add_argument("--malla", help="otra malla de partida, en el mismo marco"); ap.add_argument("--clase", type=int, action="append"); ap.add_argument("--salida")
a = ap.parse_args(); D, S, L = Path(a.captura), Path(a.dataset), core(a.nucleo)
NOMBRE = {44: "botella", 46: "copa", 47: "taza", 51: "cuenco", 72: "pantalla", 73: "portátil", 74: "ratón", 75: "mando", 76: "teclado", 77: "móvil", 84: "libro", 86: "jarrón", 88: "peluche"}; HECHO = ["sin regla", "CORREGIDO", "otra forma", "pocos datos", "dudoso"]
b = np.load(S / "base.npz"); depths = [np.load(D / f"prof_{i:03}.npy") for i in range(len(b["poses"]))]; mide = medidor(D, depths, b["poses"], b["k"], 0.005); M = Path(a.malla) if a.malla else S / "base.ply"; v0, t = ply(M)
r0 = mide(v0, t); z = np.load(D / "elementos.npz")
for clase in a.clase or [None]:
    v, t1, de, inf, s = corrige(L, S, M, z, clase); r = mide(v, t1)
    print(f"{D.name}, {'clases de las fotos' if clase is None else 'todo como ' + NOMBRE.get(clase, str(clase))}: forma {r0['forma_medio']:.2f}/{r0['forma_p95']:.2f} → {r['forma_medio']:.2f}/{r['forma_p95']:.2f} mm, a 2 mm {r0['forma_cub2']:.1f} → {r['forma_cub2']:.1f} %   {s[0]:.1f} + {s[1]:.1f} s")
    for i, q in enumerate(inf): print(f"  {NOMBRE.get(q.clase, q.clase)!s:9s} nota {q.nota:.2f}, {q.fotos} fotos, {q.vertices} vértices en ({', '.join(f'{x:+.2f}' for x in q.centro)}): {HECHO[q.estado]}, movido {q.movido:.2f} mm, medida {q.medida:.1f} mm, relleno {q.relleno:.0f} cm²")
    if (D / "pantallas.npy").exists(): cristales(D, [(v0, t), (v, t1)])
    if a.salida: np.savez(a.salida, v0=v0, v=v, t0=t, t=t1, de=de)
