"""La API C del núcleo que usan las pruebas de malla, y las medidas contra la escena exacta."""
import ctypes as C
import os
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

import escena

f32, u32, u8p, f32p, P = C.c_float, C.c_uint32, C.POINTER(C.c_uint8), C.POINTER(C.c_float), C.c_void_p
ptr = lambda a, t: a.ctypes.data_as(C.POINTER(t))


class Params(C.Structure):
    _fields_ = [(n, f32) for n in ("voxel", "trunc", "min_depth", "max_depth", "max_weight")]


class Color(C.Structure):
    _fields_ = [("format", u32), ("width", u32), ("height", u32), ("p0", u8p), ("s0", u32), ("p1", u8p), ("s1", u32)]


class Frame(C.Structure):
    _fields_ = [("depth", f32p), ("width", u32), ("height", u32), ("stride", u32), ("conf", u8p), ("conf_stride", u32),
                ("min_conf", C.c_uint8), ("k", f32 * 4), ("pose", f32 * 16), ("color", Color)]


class Planos(C.Structure):
    _fields_ = [("tolerancia", f32), ("angulo", f32), ("lado_minimo", f32)]


class Ligera(C.Structure):
    _fields_ = [("error_max", f32), ("color_max", f32), ("triangulos", u32), ("angulo_canto", f32)]


def nucleo(ruta):
    L = C.CDLL(str(ruta))
    for name, res, args in [("scanner_new", P, [Params]), ("scanner_integrate", C.c_int64, [P, C.POINTER(Frame)]), ("scanner_free", None, [P]),
                            ("scanner_save", C.c_int32, [P, C.c_char_p]), ("scanner_load", P, [C.c_char_p]),
                            ("scanner_extract_mesh", P, [P, f32, u32]), ("mesh_vertex_count", C.c_uint64, [P]), ("mesh_triangle_count", C.c_uint64, [P]),
                            ("mesh_positions", f32p, [P]), ("mesh_normals", f32p, [P]), ("mesh_indices", C.POINTER(u32), [P]), ("mesh_colors", u8p, [P]), ("mesh_free", None, [P]),
                            ("mesh_remove_loose", P, [P, f32, u32, C.POINTER(u32)]), ("mesh_export", C.c_int32, [P, C.c_char_p, u32]),
                            ("mesh_aplanar", P, [P, Planos, C.POINTER(u32)]), ("mesh_aligerar", P, [P, Ligera]),
                            ("tsdf_comprimir", C.c_int64, [C.c_char_p, C.c_char_p, C.c_uint8]), ("tsdf_descomprimir", C.c_int64, [C.c_char_p, C.c_char_p])]:
        fn = getattr(L, "esc_" + name, None)
        if fn is not None:
            fn.restype, fn.argtypes = res, args
    return L


def fundir(L, frames, voxel, ruta):
    """Los mismos parámetros que RustScanner.swift. Deja el TSDF en disco."""
    s = L.esc_scanner_new(Params(voxel, max(4 * voxel, 0.015), 0.15, 4.0, 128))
    for depth, conf, rgb, T in frames:
        h, w = depth.shape; depth = np.ascontiguousarray(depth, np.float32)
        bgra = np.ascontiguousarray(np.dstack([rgb[..., ::-1], np.full(rgb.shape[:2], 255, np.uint8)]))
        f = Frame(ptr(depth, f32), w, h, w * 4, None, 0, 1, (f32 * 4)(*(escena.K * w / rgb.shape[1])), (f32 * 16)(*T.T.ravel()),
                  Color(2, rgb.shape[1], rgb.shape[0], ptr(bgra, C.c_uint8), rgb.shape[1] * 4, None, 0))
        if conf is not None:
            conf = np.ascontiguousarray(conf, np.uint8); f.conf, f.conf_stride = ptr(conf, C.c_uint8), w
        assert L.esc_scanner_integrate(s, C.byref(f)) > 0
    assert L.esc_scanner_save(s, str(ruta).encode()) == 0
    L.esc_scanner_free(s)


def extraer(L, ruta, suavizado, motas=150):
    s = L.esc_scanner_load(str(ruta).encode()); m = L.esc_scanner_extract_mesh(s, 0.5, suavizado); L.esc_scanner_free(s)
    c = L.esc_mesh_remove_loose(m, 0, motas, None); L.esc_mesh_free(m); return c


def datos(L, m):
    nv, nt = L.esc_mesh_vertex_count(m), L.esc_mesh_triangle_count(m)
    return (np.ctypeslib.as_array(L.esc_mesh_positions(m), (nv, 3)).astype(float), np.ctypeslib.as_array(L.esc_mesh_indices(m), (nt, 3)).astype(int),
            np.ctypeslib.as_array(L.esc_mesh_colors(m), (nv, 3)).copy())


def peso(L, m, fmt, tmp):
    L.esc_mesh_export(m, str(tmp).encode(), fmt); n = os.path.getsize(tmp); os.remove(tmp); return n / 1e6


def muestrear(v, t, n=300_000, c=None):
    rng = np.random.default_rng(1); tri = v[t]
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
    i = rng.choice(len(tri), n, p=area / area.sum()); a, b = rng.random((2, n, 1)); f = (a + b) > 1; a, b = np.where(f, 1 - a, a), np.where(f, 1 - b, b)
    mix = lambda x: x[:, 0] + a * (x[:, 1] - x[:, 0]) + b * (x[:, 2] - x[:, 0])
    return mix(tri[i]) if c is None else (mix(tri[i]), mix(c[t[i]].astype(float)))


# Caras planas del original: origen, normal, ejes y semilados, y la zona libre de teclas en la base.
def caras():
    _, cb, hb, _ = escena.CAJAS[1]; _, ct, ht, R = escena.CAJAS[2]
    X, Z = np.array([1.0, 0, 0]), np.array([0, 0, 1.0])
    return {"pantalla": (ct + R[:, 2] * ht[2], R[:, 2], R[:, 0], R[:, 1], ht[0], ht[1]),
            "trasera": (ct - R[:, 2] * ht[2], -R[:, 2], R[:, 0], R[:, 1], ht[0], ht[1]),
            "reposamanos": (np.array([0, escena.BASE, 0.07]), np.array([0, 1.0, 0]), X, Z, hb[0], 0.05),
            "teclado": (np.array([0, escena.BASE + 0.0012, -0.043]), np.array([0, 1.0, 0]), X, Z, 0.152, 0.05),
            "mesa": (np.array([0, 0, 0.26]), np.array([0, 1.0, 0]), X, Z, 0.5, 0.12)}


def cantos():
    """Puntos de los cantos vivos que se ven: contorno de la base por arriba y de la tapa por delante y por detrás."""
    out = []
    _, c, h, R = escena.CAJAS[2]
    for s in (-1, 1):
        out += [(c + R[:, 2] * h[2] * s, R[:, 0] * h[0], R[:, 1] * h[1])]
    _, c, h, _ = escena.CAJAS[1]; out.append((c + np.array([0, h[1], 0]), np.array([h[0], 0, 0]), np.array([0, 0, h[2]])))
    ps, u = [], np.linspace(-0.97, 1, 160)[:, None]
    for o, a, b in out:      # el canto lejano y los dos laterales; el cercano es la bisagra
        ps += [o + b + a * u, o - a + b * u, o + a + b * u]
    return np.concatenate(ps)


VISTOS = None


def medir(v, t):
    global VISTOS
    if VISTOS is None:
        VISTOS = escena.puntos_vistos()
    p = muestrear(v, t); d, quien = escena.distancia(p); d *= 1000
    r = {"medio": d.mean(), "p95": np.percentile(d, 95), "max": np.percentile(d, 99.9)}
    curvo = np.isin(quien, ["taza", "pelota"]); r["curvo"] = d[curvo].mean(); r["curvo_p95"] = np.percentile(d[curvo], 95)
    q = muestrear(v, t, 1_500_000); normal = None
    for k, (o, n, a, b, ha, hb) in caras().items():
        w = q - o; m = (np.abs(w @ n) < 0.02 if k == "mesa" else (np.abs(w @ n) < (0.008 if k not in ("pantalla", "trasera") else 0.012))) & (np.abs(w @ a) < ha - 0.012) & (np.abs(w @ b) < hb - 0.012)
        if k in ("pantalla", "trasera"):      # la tapa es fina: cada punto con la cara a la que está más cerca
            m &= (w @ n) > -escena.TAPA / 2
        s = q[m]
        if len(s) < 100:
            continue
        c = s.mean(0); nn = np.linalg.svd((s - c).T @ (s - c))[0][:, 2]; e = (s - c) @ nn * 1000
        r["plano_" + k] = e.std(); r["giro_" + k] = np.degrees(np.arccos(min(1, abs(nn @ n))))
        r["dist_" + k] = np.abs((s - o) @ n).mean() * 1000
    arbol = cKDTree(q); r["cantos"] = arbol.query(cantos(), workers=1)[0].mean() * 1000
    r["cubierto"] = (arbol.query(VISTOS, workers=1)[0] < 0.005).mean() * 100
    r["tri"] = len(t); return r


def linea(nombre, r):
    return (f"{nombre:34s} medio {r['medio']:5.2f} p95 {r['p95']:5.2f} | curvo {r['curvo']:5.2f}/{r['curvo_p95']:5.2f} | ondulación pant {r.get('plano_pantalla', -1):5.2f} "
            f"reposam {r.get('plano_reposamanos', -1):5.2f} teclado {r.get('plano_teclado', -1):5.2f} mesa {r.get('plano_mesa', -1):5.2f} | cantos {r['cantos']:5.2f} | cubierto {r['cubierto']:5.1f} | {r['tri']:8d} tri")


class Reloj:
    def __enter__(self):
        self.t = time.perf_counter(); return self

    def __exit__(self, *_):
        self.s = time.perf_counter() - self.t
