"""Fotogrametría densa con fotos y LiDAR REALES (MobileBrick, ver mobilebrick.py: solo para medir; nada de los datos va al repositorio), con las fotos originales de 1920×1440, como en la app.
  python densa_reales.py <carpeta> --objetos audi,camera --nucleo libescaner_core.so --densa target/release/examples/densa [--variantes "app:guia,alinea;solo fotos:"] [--extra clave=valor,…]
Los baja si faltan. Sin GPU, unos 20 minutos por variante a 1920; en un Mac, un minuto o dos. Hace falta: cargo build --release --features densa --example densa, y el núcleo como cdylib.
Variante = nombre:opciones; «de=OTRA»: con los mapas ya medidos de esa variante, repetir solo contraste y fusión (segundos en vez de minutos); «guia»: la malla del LiDAR real como guía; «alinea»: esc_fotos_alinear antes, como la app; «red»: una profundidad por foto como guía
(--red carpeta con mb_<objeto>_deriva_profundidad/NNNNN.bin, que hace motor_d.sh); lo demás, clave=valor de examples/densa.rs.
La deriva es la de mobilebrick.py (misma semilla). «tamaño»: escala que falta o sobra; «movida»: cuánto hubo que desplazarla para que encajara."""
import argparse, shutil, subprocess, sys
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("ajuste.py").read_text().replace('if __name__ == "__main__":', "if False:"), str(AQUI.with_name("ajuste.py")), "exec"))
import trimesh, zipfile
_m = AQUI.with_name("mobilebrick.py").read_text(); exec(compile(_m.split("\ndef a_k")[0], "mobilebrick", "exec"))


class Ks:
    """scan() usa una sola K; aquí cambia con el enfoque de cada foto."""
    def __init__(s, ks): s.ks, s.i = ks, -1
    def __mul__(s, e): s.i += 1; return s.ks[s.i] * e


def abre():
    """El zip remoto. A veces el servidor no contesta bien a la primera."""
    for vez in range(8):
        try: return zipfile.ZipFile(io.BufferedReader(Remoto(URL), 1 << 20))
        except Exception as e: print(f"  el servidor de los datos ha fallado ({type(e).__name__}); reintento", flush=True); time.sleep(20 * (vez + 1))
    raise SystemExit("no se puede leer el zip de MobileBrick")


_DET = {}
def detalle(G, base):
    """Puntos de la verdad en cantos vivos (a menos de 2 mm hay otra cara a 50–130°) y en piezas finas (otra cara que mira al revés, a 1–8 mm por dentro)."""
    if id(G) not in _DET:
        r = np.random.default_rng(3); e = np.cross(G[:, 1] - G[:, 0], G[:, 2] - G[:, 0]); ar = np.linalg.norm(e, axis=1); i = r.choice(len(G), int(min(ar.sum() / 2 / .0008**2, 1.5e6)), p=ar / ar.sum()); x, y = r.random((2, len(i), 1)); f = x + y > 1; x, y = np.where(f, 1 - x, x), np.where(f, 1 - y, y)
        p, n = G[i, 0] + x * (G[i, 1] - G[i, 0]) + y * (G[i, 2] - G[i, 0]), (e / np.maximum(ar, 1e-15)[:, None])[i]; u = p[:, 1] > base; p, n = p[u], n[u]; T = cKDTree(p); q = r.choice(len(p), min(40000, len(p)), replace=False)
        _, nb = T.query(p[q], k=12, distance_upper_bound=.002, workers=-1); nb = np.where(nb == len(p), q[:, None], nb); co = np.einsum("ij,ikj->ik", n[q], n[nb]); canto = ((co < .64) & (co > -.64)).sum(1) >= 2; fina = np.zeros(len(q), bool)
        for h in np.arange(.001, .0081, .001): d, j = T.query(p[q] - h * n[q], workers=-1); fina |= (d < .0008) & (np.einsum("ij,ij->i", n[q], n[j]) < -.8)
        _DET[id(G)] = p[q], canto, fina
    return _DET[id(G)]


def otra_capa(v, t, lo, hi):
    """Parte de la superficie con otra a 2,5–12 mm que mira al mismo lado, en %: dobles cáscaras, y también los escalones de verdad; hay que compararla con la de la maqueta. El % a 2 mm premia las dobles cáscaras; esto las ve."""
    n = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]); A = np.linalg.norm(n, axis=1) / 2; C_ = v[t].mean(1); ok = (A > 0) & ((C_ > lo - .02) & (C_ < hi + .02)).all(1); t, n, A = t[ok], n[ok] / (2 * A[ok, None]), A[ok]; r = np.random.default_rng(0); N = int(min(A.sum() / 1e-6, 6e5))
    if N < 3000: return np.nan
    k = r.choice(len(A), N, p=A / A.sum()); b = r.random((2, N, 1)); b = np.where(b.sum(0) > 1, 1 - b, b); P = v[t[k, 0]] + b[0] * (v[t[k, 1]] - v[t[k, 0]]) + b[1] * (v[t[k, 2]] - v[t[k, 0]]); Q = n[k]; q = r.choice(N, 2000, replace=False); d = 0; T = cKDTree(P)
    for i in q: j = np.array(T.query_ball_point(P[i], .012)); w = P[j] - P[i]; h = w @ Q[i]; d += ((np.abs(h) > .0025) & (np.linalg.norm(w - h[:, None] * Q[i], axis=1) < .003) & (Q[j] @ Q[i] > .8)).sum() >= 3
    return 100 * d / len(q)


def mide_malla(v, t, G):
    """Forma tras encajarla con un giro y un desplazamiento: medio, p95, y parte del objeto a 5 y 2 mm. Igual que en objetos_reales.py."""
    if not len(t): return np.nan, np.nan, 0.0, 0.0, np.nan, np.nan, 0.0, 0.0, np.nan, np.nan
    lo, hi = G.reshape(-1, 3).min(0), G.reshape(-1, 3).max(0); rng = np.random.default_rng(5); step = max((hi - lo).max() / 500, .0004); g = sample(G, step, rng); base = lo[1] + .012; tree = cKDTree(g); q = g[g[:, 1] > base]
    near = ((v > lo - .05) & (v < hi + .05)).all(1); p0 = sample(v[t[near[t].all(1)]], step * 1.5, rng); p00 = p0; corta = lambda p: p[((p > lo - .025) & (p < hi + .025)).all(1) & (p[:, 1] > base)]
    if len(corta(p0)) < 200: return np.nan, np.nan, 0.0, 0.0, np.nan, np.nan, 0.0, 0.0, np.nan, np.nan  # no hay nada sobre el objeto
    for _ in range(30):
        p = corta(p0); p = p[:: max(1, len(p) // 30000)]; d, i = tree.query(p, workers=-1); u = d < max(np.percentile(d, 85), .002); R, s = encaja(p[u], g[i[u]]); p0 = p0 @ R.T + s
    p = corta(p0); e = 1000 * tree.query(p, workers=-1)[0]; c = 1000 * cKDTree(p).query(q, workers=-1)[0]
    # Escala que mejor encaja (1 = medidas exactas) y cuánto había que moverla para que encajara.
    z, esc = p[:: max(1, len(p) // 40000)], 1.0
    for _ in range(40):
        d, i = tree.query(z, workers=-1); u = d < max(np.percentile(d, 80), .001); R, s = encaja(z[u], g[i[u]]); A, B = z[u] - z[u].mean(0), g[i[u]] - g[i[u]].mean(0); f = np.clip(((A @ R.T) * B).sum() / (A**2).sum(), .98, 1.02); z = f * (z - z[u].mean(0)) @ R.T + g[i[u]].mean(0); esc *= f
    qd, canto, fina = detalle(G, base); cd = cKDTree(p).query(qd, workers=-1)[0]; fl = p0[(p0[:, 1] > base) & ((p0 > lo - .05) & (p0 < hi + .05)).all(1)]; sobra = 100 * (tree.query(fl, workers=-1)[0] > .01).mean(); sitio = 1000 * np.linalg.norm(np.median(p0 - p00, 0)); return e.mean(), np.percentile(e, 95), (c < 5).mean() * 100, (c < 2).mean() * 100, 100 / esc - 100, sitio, *[100 * (cd[x] < .002).mean() if x.any() else np.nan for x in (canto, fina)], sobra, otra_capa(v, t, lo, hi)


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("carpeta"); ap.add_argument("--objetos", default="mirar", help="separados por comas; mirar = los seis para ajustar; reservados = los doce de la comparación final"); ap.add_argument("--nucleo", required=True); ap.add_argument("--densa", required=True); ap.add_argument("--red"); ap.add_argument("--comun", action="store_true", help="medir además con comun.py contra mb_<objeto>_deriva, que hace mobilebrick.py con la misma deriva"); ap.add_argument("--fotos", type=int, default=60, help="como mucho, repartidas; la app usa hasta 60")
ap.add_argument("--deriva", type=float, default=3); ap.add_argument("--giro", type=float, default=.18)
ap.add_argument("--variantes", default="app:guia,alinea;solo fotos:"); ap.add_argument("--extra", default="lado=1920"); a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = .5, 150, -1; L = core(a.nucleo)
L.esc_fotos_alinear.argtypes = [C.c_char_p] * 2 + [C.c_void_p] * 3 + [C.c_char_p, C.c_size_t]; L.esc_fotos_alinear.restype = C.c_int32
Z, mm, gr, todo = None, a.deriva, a.giro, {}
for ob in {"mirar": MIRAR, "reservados": RESERVADOS, "nuevos": NUEVOS}.get(a.objetos) or a.objetos.split(","):
    D, S = Path(a.carpeta) / f"original/{RAIZ(ob)}" / ob, Path(a.carpeta) / "densa" / f"{ob}_{mm:g}_{gr:g}"
    if not (D / "mesh/gt_mesh.ply").exists():
        Z = Z or abre()
        for i in sorted((i for i in Z.infolist() if i.filename.startswith(f"{RAIZ(ob)}/{ob}/")), key=lambda i: i.header_offset): assert ".." not in i.filename; Z.extract(i, Path(a.carpeta) / "original")
    S.mkdir(parents=True, exist_ok=True); G = trimesh.load(D / "mesh/gt_mesh.ply", process=False); G = np.asarray(G.vertices)[np.asarray(G.faces)].astype(float)
    ns = [f.stem for f in sorted((D / "pose").glob("*.txt")) if np.isfinite(np.loadtxt(f)).all()]; todos = ns; todas = len(ns); cuales = np.unique(np.linspace(0, len(ns) - 1, a.fotos).round().astype(int)); ns = [ns[i] for i in cuales]
    T = np.stack([np.loadtxt(D / f"pose/{n}.txt") for n in todos]); ks = [np.loadtxt(D / f"intrinsic/{n}.txt") for n in ns]; ks = [np.array([k[0, 0], k[1, 1], k[0, 2], k[1, 2]]) for k in ks]; w, h = Image.open(D / f"image/{ns[0]}.jpg").size

    if mm or gr:
        rng = np.random.default_rng(0); suave = lambda s: (lambda e: e / e.std() * s)(gaussian_filter1d(rng.normal(size=(len(T), 3)), 8 / 2.35, axis=0, mode="nearest"))
        T[:, :3, 3] += suave(mm / 1000 / 3**0.5); T[:, :3, :3] = Rotation.from_rotvec(suave(np.radians(gr) / 3**0.5)).as_matrix() @ T[:, :3, :3]
    T = T[cuales]  # la deriva, sobre todas las fotos: así es la misma que en mobilebrick.py

    def fila(n, v, t, x=""): m = mide_malla(v, t, G); todo.setdefault(n, []).append(m); print(f"{S.name:13s} {n:28s} forma {m[0]:5.2f} (p95 {m[1]:4.1f}) mm  a 5 mm {m[2]:3.0f} %, a 2 mm {m[3]:4.1f} % (cantos {m[6]:4.1f}, finas {m[7]:4.1f}), sobra {m[8]:.1f} %, otra capa {m[9]:.1f} %, tamaño {m[4]:+.2f} %, movida {m[5]:.1f} mm  {x}", flush=True)

    def comun(n, v, t):
        """Con el mismo guion para todos los métodos, en el marco de mobilebrick.py (apoyado en y = 0)."""
        if not a.comun: return
        d = Path(a.carpeta) / f"mb_{ob}_deriva"; e = [sys.executable, str(AQUI.with_name("mobilebrick.py")), a.carpeta, "--objetos", ob, "--deriva", str(mm), "--giro", str(gr)]
        if not (d / "lidar_real.npz").exists(): subprocess.run(e, check=True, capture_output=True)
        f = S / "comun.npz"; np.savez(f, v=v - [0, G[..., 1].min(), 0], t=t); r = subprocess.run([sys.executable, str(AQUI.with_name("comun.py")), str(d), str(f), "--nombre", n, "--csv", str(Path(a.carpeta) / "comun.csv")], capture_output=True, text=True); print("  comun.py: " + (r.stdout.strip() or f"mb_{ob}_deriva {n}: sin malla sobre el objeto, 0 % ({(r.stderr.strip().splitlines() or ['?'])[-1][:120]})"), flush=True)

    base = S / "base"
    if not (base / "sparse/0/cameras.txt").exists():
        (base / "images").mkdir(parents=True, exist_ok=True); (base / "sparse/0").mkdir(parents=True, exist_ok=True); cam, im = [], []
        for i, (n, M, k) in enumerate(zip(ns, T, ks)):
            shutil.copy(D / f"image/{n}.jpg", base / f"images/{i:05}.jpg"); M = np.linalg.inv(M); q = Rotation.from_matrix(M[:3, :3]).as_quat()
            cam.append(f"{i + 1} PINHOLE {w} {h} {k[0]} {k[1]} {k[2]} {k[3]}\n"); im.append(f"{i + 1} {q[3]} {q[0]} {q[1]} {q[2]} {M[0, 3]} {M[1, 3]} {M[2, 3]} {i + 1} {i:05}.jpg\n\n")
        (base / "sparse/0/images.txt").write_text("".join(im)); (base / "sparse/0/cameras.txt").write_text("".join(cam))
    l, c = [np.asarray(Image.open(D / f"arkit_depth/{n}.png")).astype(np.float32) / 1000 for n in ns], [np.asarray(Image.open(D / f"arkit_depth/{n}_conf.png")) for n in ns]
    c = [x.astype(np.uint8) if x.max() <= 2 else (x.astype(int) * 2 // 255).astype(np.uint8) for x in c]; rgb = [np.asarray(Image.open(D / f"image/{n}.jpg").convert("RGB").resize((1008, 756))) for n in ns]
    print(f"{S.name:13s} maqueta real: otra capa {otra_capa(G.reshape(-1, 3), np.arange(3 * len(G)).reshape(-1, 3), G.reshape(-1, 3).min(0), G.reshape(-1, 3).max(0)):.1f} %", flush=True)
    for vox in (.005, .003): v, t, _ = scan(L, list(zip(l, c, rgb, T)), Ks([k * 1008 / w for k in ks]), vox, S / f"lidar{vox * 1000:g}.ply"); fila(f"LiDAR, vóxel {vox * 1000:g} mm", v, t); comun(f"LiDAR {vox * 1000:g} mm", v, t)
    lo, hi = G.reshape(-1, 3).min(0) - .02, G.reshape(-1, 3).max(0) + .02; caja = "caja=" + ",".join(f"{x:.4f}" for x in (*lo, *hi))
    for var in filter(None, a.variantes.split(";")):
        n, op = var.split(":"); op = [o for o in op.split(",") if o] ; W = S / n.replace(" ", "_"); shutil.rmtree(W, ignore_errors=True); de = next((S / o[3:].replace(" ", "_") for o in op if o.startswith("de=")), None); op = [o for o in op if not o.startswith("de=")]; de or shutil.copytree(base, W / "app"); x = []
        if "alinea" in op: e = C.create_string_buffer(512); r = L.esc_fotos_alinear(str(W / "app").encode(), str(S / "lidar5.ply").encode(), None, None, None, e, 512); r and print(f"  {ob}, {n}: no se han podido alinear las fotos con el LiDAR ({e.value.decode()}); sigue con las poses de partida", flush=True)
        if "red" in op:
            q = Path(a.red) / f"mb_{ob}_deriva_profundidad"; falta = [j for j in cuales if not (q / f"{j:05}.bin").exists()]; assert not falta, f"en {q} faltan las guías de las fotos {falta}"; (W / "app/profundidad").mkdir(); op.append("ia=1")
            for i, j in enumerate(cuales): shutil.copy(q / f"{j:05}.bin", W / f"app/profundidad/{i:05}.bin")
        t0 = time.time(); r = subprocess.run([a.densa, (de or W) / "app", de or W, caja, *([f"saca={W}", "lee=1", "poses=0"] if de else []), *a.extra.split(","), *([f"guia={S / 'lidar5.ply'}"] if "guia" in op else []), *[o for o in op if "=" in o]], capture_output=True, text=True); assert r.returncode == 0, r.stderr[-900:]
        m = trimesh.load(W / "malla.ply", process=False); fila(f"densa, {n}", np.asarray(m.vertices, float), np.asarray(m.faces, int), f"{time.time() - t0:.0f} s"); comun(n, np.asarray(m.vertices, float), np.asarray(m.faces, int))
print()
for n, m in todo.items(): x = np.nanmean(m, 0); print(f"MEDIA de {len(m):2d} ({np.isfinite([q[0] for q in m]).sum()} con malla)  {n:28s} forma {x[0]:5.2f} (p95 {x[1]:4.1f}) mm  a 5 mm {x[2]:3.0f} %, a 2 mm {x[3]:4.1f} % (cantos {x[6]:4.1f}, finas {x[7]:4.1f}), sobra {x[8]:.1f} %, otra capa {x[9]:.1f} %, tamaño {np.nanmean(np.abs([q[4] for q in m])):.2f} % en valor absoluto")
