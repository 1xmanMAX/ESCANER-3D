"""Escanea las fotos de renderizar.py con el núcleo Rust de la app (su misma API C) y lo compara con el modelo original.
  python reconstruir.py <captura> --voxel 0.005 --nucleo libescaner_core.so --promptda-repo … --ckpt …
Modos: LiDAR solo, y PromptDA (foto + LiDAR), que es lo que hace la app por defecto. El LiDAR es el simulado de
ml/escdepth/lidar_sim.py. Las poses llevan una deriva suave de `--deriva` mm, como el seguimiento de ARKit."""
import argparse
import ctypes as C
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ml/escdepth"))
from lidar_sim import LidarParams, simulate_lidar

f32, u32, u8p, f32p = C.c_float, C.c_uint32, C.POINTER(C.c_uint8), C.POINTER(C.c_float)


class Planos(C.Structure):
    _fields_ = [(n, f32) for n in ("tolerancia", "angulo", "lado")]


class Ligera(C.Structure):
    _fields_ = [("error", f32), ("color", f32), ("triangulos", u32), ("canto", f32)]


class Params(C.Structure):
    _fields_ = [(n, f32) for n in ("voxel", "trunc", "min_depth", "max_depth", "max_weight")]


class Color(C.Structure):
    _fields_ = [("format", u32), ("width", u32), ("height", u32), ("p0", u8p), ("s0", u32), ("p1", u8p), ("s1", u32)]


class Frame(C.Structure):
    _fields_ = [("depth", f32p), ("width", u32), ("height", u32), ("stride", u32), ("conf", u8p), ("conf_stride", u32),
                ("min_conf", C.c_uint8), ("k", f32 * 4), ("pose", f32 * 16), ("color", Color)]


def core(path):
    L = C.CDLL(str(path)); P = C.c_void_p
    for name, res, args in [("scanner_new", P, [Params]), ("scanner_integrate", C.c_int64, [P, C.POINTER(Frame)]), ("scanner_free", None, [P]), ("scanner_set_object_mode", None, [P, C.c_uint8]),
                            ("scanner_extract_mesh", P, [P, f32, u32]), ("mesh_vertex_count", C.c_uint64, [P]), ("mesh_triangle_count", C.c_uint64, [P]),
                            ("mesh_positions", f32p, [P]), ("mesh_indices", C.POINTER(u32), [P]), ("mesh_colors", u8p, [P]), ("mesh_free", None, [P]),
                            ("mesh_remove_loose", P, [P, f32, u32, C.POINTER(u32)]), ("mesh_aplanar", P, [P, Planos, C.POINTER(u32)]), ("mesh_aligerar", P, [P, Ligera]), ("mesh_export", C.c_int32, [P, C.c_char_p, u32]),
                            ("prompt_prepare", C.c_int32, [f32p, u32, u32, u32, u8p, u32, C.c_uint8, f32p, f32p, f32p]),
                            ("depth_reject_unsupported", C.c_uint64, [f32p, u32, u32, f32p, u32, u32, u32, u8p, u32, C.c_uint8, u32]),
                            ("depth_align", f32, [f32p, u32, u32, f32p, u32, u32, u32, u8p, u32, f32])]:
        fn = getattr(L, "esc_" + name); fn.restype, fn.argtypes = res, args
    return L


ptr = lambda a, t: a.ctypes.data_as(C.POINTER(t))


def scan(L, frames, k, voxel, out):
    """Igual que RustScanner.swift: mismos parámetros, y malla con 3 suavizados."""
    s = L.esc_scanner_new(Params(voxel, max(4 * voxel, 0.015), 0.15, 4.0, 128))
    if a.objeto: L.esc_scanner_set_object_mode(s, 1)
    if getattr(a, "lados", False): L.esc_scanner_set_split_sides.argtypes = [C.c_void_p, C.c_uint8]; L.esc_scanner_set_split_sides(s, 1)
    for depth, conf, rgb, T in frames:
        h, w = depth.shape; depth = np.ascontiguousarray(depth, np.float32); sx = w / rgb.shape[1]
        bgra = np.ascontiguousarray(np.dstack([rgb[..., ::-1], np.full(rgb.shape[:2], 255, np.uint8)]))
        f = Frame(ptr(depth, f32), w, h, w * 4, None, 0, 1, (f32 * 4)(*(k * sx)), (f32 * 16)(*T.T.ravel()),
                  Color(2, rgb.shape[1], rgb.shape[0], ptr(bgra, C.c_uint8), rgb.shape[1] * 4, None, 0))
        if conf is not None:
            conf = np.ascontiguousarray(conf, np.uint8); f.conf, f.conf_stride = ptr(conf, C.c_uint8), w
        assert L.esc_scanner_integrate(s, C.byref(f)) > 0
    m = L.esc_scanner_extract_mesh(s, PESO, 3)
    clean = L.esc_mesh_remove_loose(m, 0, MOTAS, None); L.esc_mesh_free(m); m = clean
    if PLANO >= 0:
        flat = L.esc_mesh_aplanar(m, Planos(PLANO, 0, 0), None); L.esc_mesh_free(m)
        m = L.esc_mesh_aligerar(flat, Ligera(0.001, -1, 0, 0)); L.esc_mesh_free(flat)
    nv, nt = L.esc_mesh_vertex_count(m), L.esc_mesh_triangle_count(m)
    v = np.ctypeslib.as_array(L.esc_mesh_positions(m), (nv, 3)).copy(); t = np.ctypeslib.as_array(L.esc_mesh_indices(m), (nt, 3)).astype(int)
    c = np.ctypeslib.as_array(L.esc_mesh_colors(m), (nv, 3)).copy()
    L.esc_mesh_export(m, str(out).encode(), 0); L.esc_mesh_free(m); L.esc_scanner_free(s)
    return v, t, c


def sample(tri, step, rng):
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
    n = int(np.clip(area.sum() / step**2, 1e4, 3e6)); i = rng.choice(len(tri), n, p=area / area.sum())
    a, b = rng.random((2, n, 1)); flip = (a + b) > 1; a, b = np.where(flip, 1 - a, a), np.where(flip, 1 - b, b)
    return tri[i, 0] + a * (tri[i, 1] - tri[i, 0]) + b * (tri[i, 2] - tri[i, 0])


def seen(p, depths, poses, k, tol):
    """Puntos del original que alguna foto llega a ver: lo de debajo no se le puede pedir a nadie."""
    ok = np.zeros(len(p), bool)
    for d, T in zip(depths, poses):
        q = (p - T[:3, 3]) @ T[:3, :3]; z = q[:, 2]; u, v = (q[:, 0] / z * k[0] + k[2]).astype(int), (q[:, 1] / z * k[1] + k[3]).astype(int)
        m = (z > 0) & (u >= 0) & (v >= 0) & (u < d.shape[1]) & (v < d.shape[0]); m[m] = np.abs(d[v[m], u[m]] - z[m]) < tol; ok |= m
    return ok


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("--voxel", type=float, required=True); ap.add_argument("--nucleo", required=True)
ap.add_argument("--promptda-repo"); ap.add_argument("--ckpt"); ap.add_argument("--deriva", type=float, default=3.0)
ap.add_argument("--sin-filtro", action="store_true", help="además, PromptDA sin quitar lo que el LiDAR no respalda"); ap.add_argument("--motas", type=int, default=150, help="quitar trozos con menos triángulos"); ap.add_argument("--radio", type=int, default=1)
ap.add_argument("--peso", type=float, default=0.5, help="peso mínimo para sacar superficie"); ap.add_argument("--aplanar", type=float, default=-1, help="aplanar con esta tolerancia (m; 0 = automática) y aligerar"); ap.add_argument("--objeto", action="store_true", help="modo objeto de la app"); ap.add_argument("--modo", help="solo los modos que empiecen así")
a = ap.parse_args(); PESO, MOTAS, PLANO = a.peso, a.motas, a.aplanar
D, L, rng = Path(a.captura), core(a.nucleo), np.random.default_rng(0)
cams = np.load(D / "camaras.npz"); poses, k = cams["cam_a_mundo"], cams["k"].astype(np.float64); n = len(poses)
depths = [np.load(D / f"prof_{i:03}.npy") for i in range(n)]
photos = [np.asarray(Image.open(D / f"foto_{i:03}.png").convert("RGB")) for i in range(n)]

# Deriva de las poses: error suave de unas 8 fotos de largo.
smooth = lambda s: (lambda e: e / e.std() * s)(gaussian_filter1d(rng.normal(size=(n, 3)), 8 / 2.35, axis=0, mode="wrap"))
arkit = poses.copy()
if a.deriva > 0:
    arkit[:, :3, 3] += smooth(a.deriva / 1000 / 3**0.5); R = Rotation.from_rotvec(smooth(np.radians(0.1))).as_matrix()
    arkit[:, :3, :3] = R @ poses[:, :3, :3]

lidar = [simulate_lidar(np.where(d < 5, d, 0), p / 255.0, rng, LidarParams()) for d, p in zip(depths, photos)]
modes = {"LiDAR solo": [(l, c, p, T) for (l, c), p, T in zip(lidar, photos, arkit)]}
if a.promptda_repo:
    import torch
    sys.path.insert(0, a.promptda_repo)
    from promptda.promptda import PromptDA
    net, hd = PromptDA("vits", a.ckpt).eval(), []
    cache = D / "promptda.npy"
    if cache.exists():
        hd = list(np.load(cache))
    else:
        for i, ((l, c), p) in enumerate(zip(lidar, photos)):
            l, c, prompt, lo, hi = np.ascontiguousarray(l, np.float32), np.ascontiguousarray(c, np.uint8), np.empty((192, 256), np.float32), f32(), f32()
            assert L.esc_prompt_prepare(ptr(l, f32), 256, 192, 1024, ptr(c, C.c_uint8), 256, 1, ptr(prompt, f32), C.byref(lo), C.byref(hi)) == 0
            with torch.no_grad():
                x = net(torch.from_numpy(p.copy()).permute(2, 0, 1)[None].float() / 255, torch.from_numpy(prompt)[None, None])
            hd.append((x[0, 0].numpy() * (hi.value - lo.value) + lo.value).astype(np.float32))
        np.save(cache, np.stack(hd))
    if a.sin_filtro:
        modes["PromptDA_sin_filtro"] = [(d, None, p, T) for d, p, T in zip(hd, photos, arkit)]
    kept = []
    for d, (l, c) in zip(hd, lidar):
        d, l, c = d.copy(), np.ascontiguousarray(l, np.float32), np.ascontiguousarray(c, np.uint8)
        L.esc_depth_reject_unsupported(ptr(d, f32), d.shape[1], d.shape[0], ptr(l, f32), 256, 192, 1024, ptr(c, C.c_uint8), 256, 1, a.radio)
        kept.append(d)
    modes["PromptDA"] = [(d, None, p, T) for d, p, T in zip(kept, photos, arkit)]
    # Con «Comprobar el LiDAR con una cinta métrica» hecho, la app escala la red al LiDAR en cada foto.
    fixed, scales = [], []
    for d, (l, c) in zip(kept, lidar):
        d, l, c = d.copy(), np.ascontiguousarray(l, np.float32), np.ascontiguousarray(c, np.uint8)
        scales.append(L.esc_depth_align(ptr(d, f32), d.shape[1], d.shape[0], ptr(l, f32), 256, 192, 1024, ptr(c, C.c_uint8), 256, 0.0)); fixed.append(d)
    print(f"escala de la red al LiDAR: mediana {np.median(scales):.4f}", flush=True)
    modes["PromptDA_calibrado"] = [(d, None, p, T) for d, p, T in zip(fixed, photos, arkit)]
    # Con la confianza del LiDAR ampliada: lo que el sensor mide mal pesa menos también en la red.
    big = [np.asarray(Image.fromarray(np.asarray(c, np.uint8)).resize((d.shape[1], d.shape[0]), 0)) for d, (l, c) in zip(fixed, lidar)]
    modes["PromptDA_confianza"] = [(d, c, p, T) for d, c, p, T in zip(fixed, big, photos, arkit)]
modes["Profundidad y poses perfectas"] = [(d, None, p, T) for d, p, T in zip(depths, photos, poses)]

gt = np.load(D / "verdad.npz")["triangulos"].astype(np.float64)
lo, hi = gt.reshape(-1, 3).min(0), gt.reshape(-1, 3).max(0); step = max((hi - lo).max() / 800, 0.0003)
g = sample(gt, step, rng); g = g[seen(g, depths, poses, k, 0.002 + 2 * step)]; tree = cKDTree(g)
res = {}
for name, frames in modes.items():
    if a.modo and not name.startswith(a.modo):
        continue
    v, t, c = scan(L, frames, k, a.voxel, D / f"malla_{name.split()[0]}.ply")
    # Solo el objeto: por encima del suelo y a menos de 3 cm de su caja.
    near = ((v > lo - 0.05) & (v < hi + 0.05)).all(1)
    p = sample(v[t[near[t].all(1)]], step * 1.5, rng); base = lo[1] + max(2 * a.voxel, 0.012)
    p = p[((p > lo - 0.03) & (p < hi + 0.03)).all(1) & (p[:, 1] > base)]
    acc = tree.query(p, workers=-1)[0] * 1000
    q = g[g[:, 1] > base]; com = cKDTree(p).query(q, workers=-1)[0] * 1000
    # Medidas del objeto: percentiles, para que un punto suelto no decida.
    dim = lambda x: (np.percentile(x, 99.8, 0) - np.percentile(x, 0.2, 0))[[0, 2]].tolist() + [np.percentile(x[:, 1], 99.8)]
    res[name] = dict(error_medio=acc.mean(), error_mediano=np.median(acc), p95=np.percentile(acc, 95), cubierto_5mm=(com < 5).mean() * 100, cubierto_1cm=(com < 10).mean() * 100,
                     medidas_cm=[round(x * 100, 1) for x in dim(p)], reales_cm=[round(x * 100, 1) for x in dim(q)], vertices=len(v))
    e = np.full(len(v), 0.1); e[near] = tree.query(v[near], workers=-1)[0]; np.savez(D / f"malla_{name.split()[0]}.npz", v=v, t=t, c=c, e=e)
    r = res[name]
    print(f"{D.name:9s} {name:30s} medio {r['error_medio']:5.2f} mm  mediana {r['error_mediano']:5.2f}  p95 {r['p95']:6.2f}  cubierto a 5 mm {r['cubierto_5mm']:5.1f} %, a 1 cm {r['cubierto_1cm']:5.1f} %  "
          f"medidas {r['medidas_cm']} reales {r['reales_cm']}  triángulos {len(t)}", flush=True)
(D / "resultado.json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=float))
