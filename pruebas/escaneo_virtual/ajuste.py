"""Mide el ajuste conjunto (core/src/ajuste_conjunto.rs) con las capturas de renderizar.py y las mismas condiciones de reconstruir.py.
  python ajuste.py <captura> --voxel 0.0025 --nucleo libescaner_core.so [--salida carpeta] [--solo LiDAR|red] [clave=valor …]
Compara: como está, solo poses, poses y profundidad, y poses exactas (el tope de corregir solo poses). Errores de malla en
el sitio absoluto y tras encajar cada malla con un giro y un desplazamiento (la forma, que es lo que se ve)."""
import argparse, ctypes as C, json, sys, time
from pathlib import Path

import numpy as np

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("reconstruir.py").read_text().split("\nap = argparse")[0], "reconstruir", "exec"))


class Par(C.Structure):
    _fields_ = [(n, u32) for n in ("nodos_x", "nodos_y", "vecinas", "paso")] + [(n, f32) for n in ("sigma_t", "sigma_r", "sigma_prof", "sigma_suave", "peso_geo", "peso_foto")] + [("corrige_prof", u32)]


class Inf(C.Structure):
    _fields_ = [(n, u32) for n in ("aplicado", "parejas", "iteraciones")] + [(n, f32) for n in ("control_antes", "control_despues", "geo_antes", "geo_despues", "mueve_pose", "mueve_prof")]


class Cam(C.Structure):
    _fields_ = [(n, f32) for n in ("fx", "fy", "cx", "cy")]


def ajusta(L, prof, conf, fotos, k, poses, **par):
    """Devuelve (profundidades, poses, informe, segundos)."""
    P = C.c_void_p
    for n, r, a in [("parametros", Par, []), ("nuevo", P, [Par]), ("libre", None, [P]), ("resuelve", C.c_int32, [P, P, P, C.POINTER(Inf)]), ("pose", C.c_int32, [P, u32, f32p]),
                    ("corrige", C.c_int32, [P, u32, f32p, u32, u32, u32]), ("foto", C.c_int32, [P, f32p, u32, u32, u32, u8p, u32, u8p, u32, u32, u32, Cam, f32p])]:
        f = getattr(L, "esc_ajuste_" + n); f.restype, f.argtypes = r, a
    p = L.esc_ajuste_parametros()
    for c, v in par.items():
        setattr(p, c, type(getattr(p, c))(v))
    t0 = time.time(); a = L.esc_ajuste_nuevo(p)
    for d, c, im, T in zip(prof, conf, fotos, poses):
        d = np.ascontiguousarray(d, np.float32); c = np.ascontiguousarray(c, np.uint8); M = np.ascontiguousarray(T.T, np.float32)
        g = np.ascontiguousarray(im @ np.array([0.299, 0.587, 0.114]), np.uint8)
        assert L.esc_ajuste_foto(a, ptr(d, f32), d.shape[1], d.shape[0], d.shape[1], ptr(c, C.c_uint8), c.shape[1], ptr(g, C.c_uint8), g.shape[1], g.shape[0], g.shape[1], Cam(*k), ptr(M, f32)) >= 0
    i, t1 = Inf(), time.time(); L.esc_ajuste_resuelve(a, None, None, C.byref(i)); t2 = time.time()
    ds, Ts = [], []
    for n, d in enumerate(prof):
        d = np.array(d, np.float32, order="C"); M = np.empty(16, np.float32)
        L.esc_ajuste_corrige(a, n, ptr(d, f32), d.shape[1], d.shape[0], d.shape[1]); L.esc_ajuste_pose(a, n, ptr(M, f32))
        ds.append(d); Ts.append(M.reshape(4, 4).T.astype(np.float64))
    L.esc_ajuste_libre(a)
    return ds, np.array(Ts), {c: getattr(i, c) for c, _ in Inf._fields_}, (t1 - t0, t2 - t1)


def encaja(a, b):
    """Giro y desplazamiento de a hacia b (puntos emparejados)."""
    ca, cb = a.mean(0), b.mean(0); U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb)); S = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ S @ U.T; return R, cb - R @ ca


def error_poses(T, G):
    """Error de las poses tras encajarlas todas a la vez: centro (mm), giro (grados) y, lo que importa a la malla, cuánto
    se mueve el objeto visto desde cada foto (mm; el objeto está en el origen, a la altura a la que miran las fotos)."""
    fondo = np.median(np.linalg.norm(G[:, :3, 3], axis=1)); pts = lambda T: T[:, :3, 3] + fondo * T[:, :3, 2]
    todos = lambda T: np.concatenate([T[:, :3, 3], pts(T), pts(T) + 0.3 * fondo * T[:, :3, 0], pts(T) + 0.3 * fondo * T[:, :3, 1]])
    R, t = encaja(todos(T), todos(G)); mm = lambda a, b: 1000 * np.sqrt((((a @ R.T + t - b) ** 2).sum(1)).mean())
    r = Rotation.from_matrix(R @ T[:, :3, :3] @ G[:, :3, :3].transpose(0, 2, 1)).magnitude()
    return mm(T[:, :3, 3], G[:, :3, 3]), np.degrees(np.sqrt((r**2).mean())), mm(pts(T), pts(G))


def medidor(D, depths, poses, k, voxel):
    gt = np.load(D / "verdad.npz")["triangulos"].astype(np.float64); lo, hi = gt.reshape(-1, 3).min(0), gt.reshape(-1, 3).max(0); lo[1] = max(lo[1], 0)  # el suelo está en 0: lo de debajo no se ve
    step = max((hi - lo).max() / 800, 0.0003); rng = np.random.default_rng(5); g = sample(gt, step, rng); g = g[seen(g, depths, poses, k, 0.002 + 2 * step)]
    tree, base = cKDTree(g), lo[1] + max(2 * voxel, 0.012); q = g[g[:, 1] > base]

    def mide(v, t):
        nada = {n + c: x for n in ("", "forma_") for c, x in (("medio", np.nan), ("p95", np.nan), ("cub5", 0.0), ("cub2", 0.0))}  # sin malla sobre el objeto
        near = ((v > lo - 0.06) & (v < hi + 0.06)).all(1)
        if near[t].all(1).sum() < 10: return nada
        todo = sample(v[t[near[t].all(1)]], step * 1.5, rng); r = {}
        dentro = lambda p: p[((p > lo - 0.03) & (p < hi + 0.03)).all(1) & (p[:, 1] > base)]; antes = todo
        if len(dentro(todo)) < 200: return nada
        for nombre in ("", "forma_"):
            if nombre:  # encaje punto a punto con lo del objeto, sin escala
                for _ in range(30):
                    m = ((todo > lo - 0.03) & (todo < hi + 0.03)).all(1) & (todo[:, 1] > base); p = todo[m][:: max(1, m.sum() // 30000)]
                    d, i = tree.query(p, workers=-1); u = d < max(np.percentile(d, 85), 0.002); R, s = encaja(p[u], g[i[u]]); todo = todo @ R.T + s
            p = dentro(todo); e = tree.query(p, workers=-1)[0] * 1000 if len(p) else np.array([np.inf])
            if nombre and (e.mean() > r["medio"] or np.linalg.norm(todo - antes, axis=1).max() > 0.04): p = dentro(antes); e = tree.query(p, workers=-1)[0] * 1000  # en objetos bajos el encaje puede torcerse y meter la mesa, o mover la malla más de 4 cm: entonces vale sin encajar
            c = cKDTree(p).query(q, workers=-1)[0] * 1000
            r |= {nombre + "medio": e.mean(), nombre + "p95": np.percentile(e, 95), nombre + "cub5": (c < 5).mean() * 100, nombre + "cub2": (c < 2).mean() * 100}
        return r
    return mide


def endurece(fotos, semilla):
    """Fotos menos ideales: exposición distinta en cada una (±25 %), esquinas oscuras, desenfoque y ruido."""
    rng = np.random.default_rng(semilla + 100); h, w = fotos[0].shape[:2]; y, x = np.mgrid[0:h, 0:w]
    lente = 1 - 0.25 * (((x - w / 2) ** 2 + (y - h / 2) ** 2) / (w * w / 4 + h * h / 4))[..., None]
    return [np.clip(gaussian_filter1d(gaussian_filter1d(p.astype(float), 1.0, axis=0), rng.uniform(1, 3), axis=1) * lente * rng.uniform(0.75, 1.25) + rng.normal(0, 4, p.shape), 0, 255).astype(np.uint8) for p in fotos]


def con_sesgo(fuente, poses, k, mm, tam=1008):
    """Error de hipótesis, pegado a la superficie e igual en todas las fotos (promediar no lo quita): ondas de ~12 cm, `mm` de desviación típica."""
    out = []
    for d, T in zip(fuente, poses):
        h, w = d.shape; e = tam / w; y, x = np.mgrid[0:h, 0:w]; r = np.stack([((x + 0.5) * e - k[2]) / k[0], ((y + 0.5) * e - k[3]) / k[1], np.ones((h, w))], -1)
        p = (r * d[..., None]) @ T[:3, :3].T + T[:3, 3]; q = p * 2 * np.pi / 0.12
        f = (np.sin(q[..., 0]) + np.sin(q[..., 1] + 1) + np.sin(q[..., 2] + 2)) / 1.5**0.5
        out.append(np.where(d > 0, d + mm / 1000 * f, 0).astype(np.float32))
    return out


def cristal(l, T, k, pantallas):
    """El LiDAR en una pantalla con brillo: ondas de unos 6 mm fijas al cristal (se repiten en todas las fotos, no se promedian) y 3 mm que
    cambian con el ángulo. Las cifras son nuestras, a partir de escaneos en los que una pantalla sale como un terreno; no están medidas."""
    y, x = np.mgrid[0:l.shape[0], 0:l.shape[1]]; r = np.stack([(x + .5 - k[2]) / k[0], (y + .5 - k[3]) / k[1], np.ones(l.shape)], -1) @ T[:3, :3].T
    X = T[:3, 3] + r * l[..., None]; out = l.copy()
    for n, (c, u, v) in enumerate(pantallas):
        a, b = np.linalg.norm(u), np.linalg.norm(v); w = np.cross(u, v) / (a * b); d = X - c; p, q, h = d @ u / a, d @ v / b, np.abs(d @ w)
        m = (np.abs(p) < a) & (np.abs(q) < b) & (h < 0.03); s = T[:3, 3] - c; g = np.arctan2(s @ u / a, abs(s @ w))
        e = 0.005 * (np.sin(p * 75 + n) * np.cos(q * 95 + 2 * n) + 0.7 * np.sin(p * 160 + q * 120 + 3)) + 0.003 * np.sin(p * 60 + 5 * g) * np.cos(q * 70 - 3 * g)
        out[m] += e[m].astype(out.dtype)
    return np.where(l > 0, out, 0)


def carga(D, S, L, semilla=0, deriva=3.0):
    """Fotos, verdad, poses con deriva y las dos profundidades de la app (LiDAR; red filtrada y a la escala del LiDAR)."""
    rng = np.random.default_rng(semilla); cams = np.load(D / "camaras.npz"); poses, k = cams["cam_a_mundo"], cams["k"].astype(np.float64); n = len(poses)
    depths = [np.load(D / f"prof_{i:03}.npy") for i in range(n)]; photos = [np.asarray(Image.open(D / f"foto_{i:03}.png").convert("RGB")) for i in range(n)]
    # Mismo orden de números al azar que reconstruir.py: misma deriva y mismo LiDAR.
    smooth = lambda s: (lambda e: e / e.std() * s)(gaussian_filter1d(rng.normal(size=(n, 3)), 8 / 2.35, axis=0, mode="wrap"))
    arkit = cams["arkit"].copy() if "arkit" in cams.files else poses.copy()  # los objetos reales (mobilebrick.py) ya traen sus poses y su LiDAR
    if deriva > 0 and "arkit" not in cams.files:
        arkit[:, :3, 3] += smooth(deriva / 1000 / 3**0.5); arkit[:, :3, :3] = Rotation.from_rotvec(smooth(np.radians(0.1))).as_matrix() @ poses[:, :3, :3]
    cache = S / f"lidar_{semilla}_{deriva:g}.npz"
    if (D / "lidar_real.npz").exists():
        z = np.load(D / "lidar_real.npz"); lidar = list(zip(z["l"], z["c"]))
    elif cache.exists():
        z = np.load(cache); lidar = list(zip(z["l"], z["c"]))
    else:
        lidar = [simulate_lidar(np.where(d < 5, d, 0), p / 255.0, rng, LidarParams()) for d, p in zip(depths, photos)]
        np.savez(cache, l=np.stack([x[0] for x in lidar]), c=np.stack([x[1] for x in lidar]))
    if (D / "pantallas.npy").exists():
        lidar = [(cristal(l, p, k * 256 / photos[0].shape[1], np.load(D / "pantallas.npy")), c) for (l, c), p in zip(lidar, poses)]
    lidar = [(np.ascontiguousarray(l, np.float32), np.ascontiguousarray(c, np.uint8)) for l, c in lidar]
    fuentes = {"LiDAR": ([l for l, _ in lidar], [c for _, c in lidar])}
    if (D / "promptda.npy").exists() and semilla == 0:  # la red se calculó con este mismo LiDAR
        red, conf = [], []
        for d, (l, c) in zip(np.load(D / "promptda.npy"), lidar):
            d = np.ascontiguousarray(d, np.float32).copy(); h, w = d.shape
            L.esc_depth_reject_unsupported(ptr(d, f32), w, h, ptr(l, f32), 256, 192, 1024, ptr(c, C.c_uint8), 256, 1, 1)
            L.esc_depth_align(ptr(d, f32), w, h, ptr(l, f32), 256, 192, 1024, ptr(c, C.c_uint8), 256, 0.0)
            red.append(d); conf.append(np.asarray(Image.fromarray(c).resize((w, h), 0)))
        fuentes["red"] = (red, conf)
    return k, poses, depths, photos, arkit, fuentes


def error_prof(ds, depths):
    """Error relativo de la profundidad (%): mediana de |log|, sin contar cantos ni fallos de más del 3 %."""
    e = []
    for d, g in zip(ds, depths):
        h, w = d.shape; g = g[((np.arange(h) + 0.5) * g.shape[0] / h).astype(int)][:, ((np.arange(w) + 0.5) * g.shape[1] / w).astype(int)]
        m = (d > 0) & (g > 0) & (g < 5); r = np.abs(np.log(d[m] / g[m])); e.append(r[r < 0.03])
    return 100 * np.median(np.concatenate(e))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("captura"); ap.add_argument("--voxel", type=float, required=True); ap.add_argument("--nucleo", required=True); ap.add_argument("--deriva", type=float, default=3.0); ap.add_argument("--semilla", type=int, default=0)
    ap.add_argument("--fotos-duras", action="store_true"); ap.add_argument("--sesgo", type=float, default=0.0); ap.add_argument("--salida"); ap.add_argument("--solo", default=""); ap.add_argument("--sin-malla", action="store_true"); ap.add_argument("--modos", default="base,poses,conjunto,exactas"); ap.add_argument("par", nargs="*")
    a = ap.parse_args(); par = {c: float(v) for c, v in (x.split("=") for x in a.par)}; PESO, MOTAS, PLANO = 0.5, 150, -1
    D, L = Path(a.captura), core(a.nucleo); S = Path(a.salida or a.captura); S.mkdir(parents=True, exist_ok=True)
    k, poses, depths, photos, arkit, fuentes = carga(D, S, L, a.semilla, a.deriva)
    photos = endurece(photos, a.semilla) if a.fotos_duras else photos
    fuentes = {f: (con_sesgo(p, poses, k, a.sesgo), c) for f, (p, c) in fuentes.items()} if a.sesgo else fuentes
    mide = None if a.sin_malla else medidor(D, depths, poses, k, a.voxel); res = {}
    for fuente, (prof, conf) in fuentes.items():
        if a.solo and fuente != a.solo:
            continue
        for modo in a.modos.split(","):
            inf, seg, ds, Ts = {}, (0, 0), prof, arkit
            if modo == "exactas":
                Ts = poses
            elif modo != "base":
                ds, Ts, inf, seg = ajusta(L, prof, conf, photos, k, arkit, **(par | {"corrige_prof": int(modo != "poses")}))
            em, eg, eo = error_poses(Ts, poses)
            r = dict(pose_mm=em, pose_grados=eg, objeto_mm=eo, prof=error_prof(ds, depths), s_preparar=seg[0], s_resolver=seg[1], **inf)
            if mide:
                v, t, _ = scan(L, list(zip(ds, conf, photos, Ts)), k, a.voxel, S / f"ajuste_{fuente}_{modo}.ply"); r |= mide(v, t)
            res[f"{fuente} {modo}"] = r
            print(f"{D.name:11s} {fuente:5s} {modo:9s} pose {em:5.2f} mm {eg:.3f}° objeto {eo:5.2f} mm  prof {r['prof']:.3f} %" + (f"  malla {r['medio']:5.2f}/{r['p95']:6.2f}  forma {r['forma_medio']:5.2f}/{r['forma_p95']:6.2f} mm  a 5 mm {r['forma_cub5']:5.1f} %, a 2 mm {r['forma_cub2']:5.1f} %" if mide else "")
                  + (f"  ap {inf['aplicado']} ctl {inf['control_antes']:.3f}>{inf['control_despues']:.3f} geo {inf['geo_antes']*1000:.2f}>{inf['geo_despues']*1000:.2f} mueve {inf['mueve_pose']*1000:.1f} mm {inf['mueve_prof']*100:.2f} % it {inf['iteraciones']} par {inf['parejas']}  {seg[0]:.1f}+{seg[1]:.1f} s" if inf else ""), flush=True)
    (S / "ajuste.json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=float))
