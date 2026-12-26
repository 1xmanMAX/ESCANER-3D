"""¿Salen planas las pantallas con la fotogrametría densa, y con elementos antes o después? Capturas de mushroom.py con elementos.npz (ml/elementos/mascaras.py).
  python densa_pantallas.py <captura mm_…> … --nucleo libescaner_core.so --densa examples/densa [--variantes "app:alinea,voxel=0.002,vecinas=6;candidata:voxel=0.001,vecinas=10"] [--extra lado=1008]
Por captura y variante: LiDAR + elementos; densa sola; densa + elementos (como la app: densa primero); densa con una guía ya corregida por elementos; y densa con la cara plana que elementos sacó del LiDAR en lugar
de la suya («cara del LiDAR»). Caja: la pantalla y el tablero marcados y 12 cm alrededor. Mide como planitud.py."""
import argparse, shutil, subprocess
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("planitud.py").read_text().split("\nif __name__")[0], str(AQUI.with_name("planitud.py")), "exec"))
AQUI = Path(__file__).resolve(); exec(compile(AQUI.with_name("elementos.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("elementos.py")), "exec"))
AQUI = Path(__file__).resolve(); HECHO = ["sin regla", "corregido", "otra forma", "pocos datos", "dudoso"]


def escribe(f, v, t):
    """Como Mesh::write_ply, que es lo único que lee el núcleo."""
    v, t = np.asarray(v, np.float32), np.asarray(t); g = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]); n = np.zeros_like(v); [np.add.at(n, t[:, i], g) for i in range(3)]; n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    b = np.zeros(len(v), [("p", "<f4", 3), ("n", "<f4", 3), ("c", "u1", 3)]); b["p"], b["n"], b["c"] = v, n, 180; q = np.zeros(len(t), [("n", "u1"), ("t", "<u4", 3)]); q["n"], q["t"] = 3, t
    cab = f"ply\nformat binary_little_endian 1.0\ncomment ESCANER-3D\nelement vertex {len(v)}\n" + "".join(f"property float {x}\n" for x in ("x", "y", "z", "nx", "ny", "nz")) + "".join(f"property uchar {x}\n" for x in ("red", "green", "blue")) + f"element face {len(t)}\nproperty list uchar uint vertex_indices\nend_header\n"
    Path(f).write_bytes(cab.encode() + b.tobytes() + q.tobytes())


def caras(v, t, de, inf):
    """Lo que elementos ha dejado plano en cada pantalla: plano, contorno en él, y sus triángulos."""
    from scipy.spatial import ConvexHull
    o = []
    for i, q in enumerate(inf):
        if q.estado != 1 or q.clase not in (72, 73): continue
        c0 = np.array(q.centro); m = np.linalg.norm(v[t].mean(1) - c0, axis=1) < .5; T_ = t[m]; tri = v[T_]; n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); ar = np.linalg.norm(n, axis=1); n = n / np.maximum(ar, 1e-12)[:, None]; c = tri.mean(1); rng = np.random.default_rng(0); mejor = (0, None)
        for j in rng.choice(len(T_), min(500, len(T_)), replace=False, p=ar / ar.sum()):
            d = np.abs((c - c[j]) @ n[j]); s = ar[(d < .0005) & (np.abs(n @ n[j]) > .999)].sum()
            if s > mejor[0]: mejor = (s, j)
        if mejor[1] is None or mejor[0] < .02: continue  # menos de 100 cm² exactamente planos
        j = mejor[1]; k = (np.abs((c - c[j]) @ n[j]) < .0005) & (np.abs(n @ n[j]) > .999); e = np.linalg.svd(n[j][None])[2][1:]; o.append((c[j], n[j], e, ConvexHull((v[T_[k]].reshape(-1, 3) - c[j]) @ e.T).equations, T_[k]))
    return o


def cambia_cara(v, t, vl, cs):
    """Quita de la malla lo que hay a menos de 3 cm del plano, dentro del contorno, y pone la cara plana del LiDAR."""
    c = v[t].mean(1); fuera = np.zeros(len(t), bool)
    for p, n, e, h, _ in cs: q = (c - p) @ e.T; fuera |= (np.abs((c - p) @ n) < .03) & ((q @ h[:, :2].T + h[:, 2]) < .004).all(1)
    vs, ts = [v], [t[~fuera]]; k = len(v)
    for *_, tl in cs: vs.append(vl[tl].reshape(-1, 3)); ts.append(np.arange(3 * len(tl)).reshape(-1, 3) + k); k += 3 * len(tl)
    return np.concatenate(vs), np.concatenate(ts)


class Cara(C.Structure): _fields_ = [("centro", f32 * 3), ("x", f32 * 3), ("y", f32 * 3), ("medio", f32 * 2), ("n", f32 * 3), ("clase", u32)]


def caras_nucleo(L, S, malla, z):
    """Las caras planas que da el núcleo (esc_elementos_caras) al corregir esa malla."""
    corrige(L, S, malla, z)  # declara las funciones
    L.esc_elementos_caras.argtypes = [C.c_void_p, C.c_void_p, u32]; L.esc_elementos_caras.restype = C.c_int32; m = L.esc_mesh_load(bytes(malla)); e = L.esc_elementos_new(m)
    for i, c, s, k in zip(z["foto"], z["clase"], z["nota"], z["mascara"]): k = np.ascontiguousarray(k, np.float32); L.esc_elementos_mascara(e, bytes(S), f"{i:05}.jpg".encode(), int(c), float(s), ptr(k, f32), k.shape[1], k.shape[0])
    L.esc_elementos_resolver(e); L.esc_mesh_free(L.esc_elementos_corregir(e)); q = (Cara * 64)(); n = L.esc_elementos_caras(e, q, 64); L.esc_elementos_free(e); L.esc_mesh_free(m); return q, n


def pon_nucleo(L, malla, q, n, sale):
    L.esc_caras_poner.argtypes = [C.c_void_p, C.c_void_p, u32]; L.esc_caras_poner.restype = C.c_void_p; m = L.esc_mesh_load(bytes(malla)); r = L.esc_caras_poner(m, q, n); L.esc_mesh_export(r, str(sale).encode(), 0); L.esc_mesh_free(m); L.esc_mesh_free(r); return ply(sale)


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("capturas", nargs="+"); ap.add_argument("--nucleo", required=True); ap.add_argument("--densa", required=True)
ap.add_argument("--variantes", default="app:alinea,voxel=0.002,vecinas=6;candidata:voxel=0.001,vecinas=10"); ap.add_argument("--extra", default="lado=1008"); ap.add_argument("--rapido", action="store_true", help="sin la variante de guía ya corregida"); ap.add_argument("--alcance", type=float, default=1.5, help="hasta dónde se usa el LiDAR en modo objeto (m); la app, 1,5. En modo normal, 4"); a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = .5, 150, -1; L, dibuja, tabla = core(a.nucleo), dibujante(), {}
L.esc_fotos_alinear.argtypes = [C.c_char_p] * 2 + [C.c_void_p] * 3 + [C.c_char_p, C.c_size_t]; L.esc_fotos_alinear.restype = C.c_int32
_r = AQUI.with_name("reconstruir.py").read_text(); _i = _r.index("def scan("); _s = _r[_i:_r.index("\n\n\n", _i)]; assert "0.15, 4.0, 128" in _s and "> 0" in _s
exec(_s.replace("0.15, 4.0, 128", "0.15, a.alcance if a.objeto else 4.0, 128").replace("assert L.esc_scanner_integrate(s, C.byref(f)) > 0", "L.esc_scanner_integrate(s, C.byref(f))"))  # con poco alcance, una foto puede no aportar nada
for cap in a.capturas:
    D = Path(cap); j = json.loads((D / "marcas.json").read_text()); S = D / "densa"; S.mkdir(exist_ok=True); k, poses, _, fotos, ark, fu = carga(D, S, L); l, c = fu["LiDAR"]; z = np.load(D / "elementos.npz"); T0 = poses[j["foto"]]

    def fila(n, v, t, inf=None, x=""):
        r = {q: zona(v, t, T0, k, j[q], dibuja) for q in ("pantalla", "tablero")}; tabla.setdefault(n, []).append([r[q][m] for q in r for m in ("rms", "p95", "salto", "falta")])
        if inf is not None: q = min((q for q in inf if q.clase in (72, 73)), key=lambda q: np.linalg.norm(np.array(q.centro) - j["centro"]), default=None); x += f" | elementos: {HECHO[q.estado]}, a {100 * np.linalg.norm(np.array(q.centro) - j['centro']):.0f} cm" if q else " | elementos: ninguna pantalla"
        print(f"{D.name:7s} {n:34s} " + "  ".join(f"{q}: rms {m['rms']:5.2f} p95 {m['p95']:5.1f} mm, saltos {m['salto']:3.0f} %, falta {m['falta']:3.0f} %" for q, m in r.items()) + x, flush=True)

    base = S / "base"; shutil.rmtree(base, ignore_errors=True); dataset(base, fotos, k, ark); LI = {}
    for n, o in (("objeto", True), ("normal", False)):
        a.objeto = o; f = S / f"lidar_{n}.ply"; v, t, _ = scan(L, list(zip(l, c, fotos, ark)), k, .005, f); fila(f"LiDAR {n}", v, t); v, t, de, inf, _ = corrige(L, base, f, z); fila(f"LiDAR {n} + elementos", v, t, inf); LI[n] = (v, t, de, inf); escribe(S / f"lidar_{n}_elementos.ply", v, t)
    a.objeto = True; v0, t0 = ply(S / "lidar_objeto.ply"); d = dibuja(v0, t0, T0, k, 1008, 756); P_ = []  # la caja: lo marcado, con la profundidad del LiDAR
    for q in ("pantalla", "tablero"):
        im = Image.new("L", (1008, 756)); ImageDraw.Draw(im).polygon([tuple(p) for p in j[q]], fill=1); y, x = np.nonzero((np.asarray(im) > 0) & (d > 0)); w = d[y, x]; X = np.stack([(x + .5 - k[2]) / k[0] * w, (y + .5 - k[3]) / k[1] * w, w], 1); X = X[np.abs(w - np.median(w)) < .4]; P_.append(X @ T0[:3, :3].T + T0[:3, 3])
    P_ = np.concatenate(P_); lo, hi = np.percentile(P_, 1, 0) - .12, np.percentile(P_, 99, 0) + .12; caja = "caja=" + ",".join(f"{x:.4f}" for x in (*lo, *hi)); print(f"{D.name}: caja de {' × '.join(f'{100 * x:.0f}' for x in hi - lo)} cm, {len(fotos)} fotos", flush=True); cs = caras(*LI["objeto"])
    for var in filter(None, a.variantes.split(";")):
        n, op = var.split(":"); op = op.split(","); W = S / n
        for g, guia in (("", "lidar_objeto"), (", guía ya corregida", "lidar_objeto_elementos"))[: 1 if a.rapido else 2]:
            shutil.rmtree(W, ignore_errors=True); shutil.copytree(base, W / "app"); e = C.create_string_buffer(512)
            if "alinea" in op and L.esc_fotos_alinear(str(W / "app").encode(), str(S / f"{guia}.ply").encode(), None, None, None, e, 512): print("  sin alinear:", e.value.decode())
            t1 = time.time(); r = subprocess.run([a.densa, W / "app", W, caja, *a.extra.split(","), f"guia={S / guia}.ply", *[o for o in op if "=" in o]], capture_output=True, text=True); assert r.returncode == 0, r.stderr[-900:]
            s = f"  {time.time() - t1:.0f} s"; v, t = ply(W / "malla.ply") if b"element face 0\n" not in (W / "malla.ply").read_bytes()[:2000] else (None, None)
            if t is None or len(t) < 10:  # no ha medido nada: cuenta como 100 % de falta, y la cara del LiDAR se pone igual
                v, t = np.full((3, 3), 1e3), np.array([[0, 1, 2]]); fila(f"densa {n}{g}", v, t, x=s + " | malla vacía"); fila(f"densa {n}{g} + elementos", v, t, x=" | malla vacía")
                if not g and cs: fila(f"densa {n} + cara del LiDAR", *cambia_cara(v, t, LI["objeto"][0], cs), x=f" | {len(cs)} caras")
                continue
            fila(f"densa {n}{g}", v, t, x=s)
            if not g:  # lo que hará la app: las caras que da el núcleo y, encima, elementos
                qs, nq = caras_nucleo(L, base, S / "lidar_objeto.ply", z); fila(f"densa {n} + caras del núcleo", *pon_nucleo(L, W / "malla.ply", qs, nq, W / "caras.ply"), x=f" | {nq} caras: {', '.join(f'{q.clase} de {200 * q.medio[0]:.0f}×{200 * q.medio[1]:.0f} cm' for q in qs[:nq])}")
                v1, t2, _, inf, _ = corrige(L, W / "app", W / "caras.ply", z); fila(f"densa {n} + caras + elementos", v1, t2, inf)
            v1, t2, _, inf, _ = corrige(L, W / "app", W / "malla.ply", z); fila(f"densa {n}{g} + elementos", v1, t2, inf)
            if not g and cs: fila(f"densa {n} + cara del LiDAR", *cambia_cara(v, t, LI["objeto"][0], cs), x=f" | {len(cs)} caras")
print()
for n, m in tabla.items(): x = np.nanmean(m, 0); print(f"MEDIA de {len(m)} {n:34s} pantalla: rms {x[0]:5.2f} p95 {x[1]:5.1f} saltos {x[2]:3.0f} falta {x[3]:3.0f}  (planas, p95 < 1,5 mm y < 10 % de saltos y falta: {sum(q[1] < 1.5 and q[2] < 10 and q[3] < 10 for q in m)})  tablero: rms {x[4]:5.2f} p95 {x[5]:5.1f} saltos {x[6]:3.0f} falta {x[7]:3.0f}")
