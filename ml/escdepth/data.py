"""Datos de EscDepth. Todos devuelven el mismo diccionario:
image (3,H,W) [0,1] · gt (1,H,W) m, 0 = sin etiqueta · k (fx fy cx cy en píxeles de image)
lidar (1,192,256) m · conf (1,192,256) 0/1/2 · tsdf (1,192,256) m · real (bool)

Fuentes: capturas y grabaciones propias de la app, Hypersim (sintético, LiDAR simulado), ARKitScenes (LiDAR de iPad + láser FARO reales) y
habitaciones procedurales sin descargas, para comprobar que toda la cadena funciona."""
import json
import re
import zlib
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import Dataset

from lidar_sim import LIDAR_H, LIDAR_W, simulate_lidar, simulate_tsdf_prior


def _resize(img, h, w, nearest=False):
    import cv2
    return cv2.resize(img, (w, h), interpolation=cv2.INTER_NEAREST if nearest else cv2.INTER_AREA)


def partes_escrec(root):
    """Escaneos bajo `root`: {nombre: partes en orden}. `datos-1.escrec`, `datos-2.escrec`… de una carpeta son uno solo."""
    out = {}
    for f in Path(root).rglob("*.escrec"):
        m = re.fullmatch(r"datos-(\d+)", f.stem)
        out.setdefault(str((f.parent if m else f.with_suffix("")).resolve()), []).append((int(m[1]) if m else 0, f))
    return {k: [f for _, f in sorted(v)] for k, v in sorted(out.items())}


def leer_escrec(path):
    """Registros (JSON, datos) de una grabación de la app (docs/coordinacion/grabaciones.md): un fichero o sus partes en
    orden. El último registro de cada fichero puede estar cortado."""
    if isinstance(path, (list, tuple)):
        return [x for p in path for x in leer_escrec(p)]
    raw = Path(path).read_bytes()
    assert raw[:8] == b"ESCREC1\n", f"{path} no es una grabación"
    i, out = 8, []
    while i + 4 <= len(raw):
        n = int.from_bytes(raw[i : i + 4], "little")
        m = int.from_bytes(raw[i + 4 + n : i + 8 + n], "little")
        if i + 8 + n + m > len(raw):
            break
        out.append((json.loads(raw[i + 4 : i + 4 + n]), raw[i + 8 + n : i + 8 + n + m]))
        i += 8 + n + m
    return out


class Grabaciones(Dataset):
    """Escaneos reales en bruto (`.escrec`): una muestra por foto. Etiqueta: el LiDAR de los `ventana` segundos anteriores y
    posteriores fundido en la vista de la foto, sin dato en los bordes ni donde contradice al LiDAR fiable de ese momento.
    Frente al láser, en 12 vídeos de ARKitScenes: un LiDAR 13,1 mm; etiqueta con 1 o 3 s, 11,2; con el escaneo entero (None), 11,8.
    Es el mismo sensor que la entrada: quita ruido, no el sesgo ni lo que el LiDAR nunca ve; por eso enseña poco por sí sola.
    Las etiquetas (segundos por foto) se guardan en `cache`. Las grabaciones son privadas: nunca al repositorio."""

    MIN_VISTAS = 5

    def __init__(self, root, h, w, seed=0, train=True, cache=None, ventana=3.0):
        self.h, self.w, self.seed, self.train, self.ventana = h, w, seed, train, ventana
        self.cache = Path(cache) if cache else None
        self.files, self.items = [], []
        for name, parts in partes_escrec(root).items():
            lidar, fotos = [], []
            for j, data in leer_escrec(parts):
                if j["tipo"] in ("lidar", "foto"):
                    c2w = np.array(j["pose"], float).reshape(4, 4).T @ np.diag([1.0, -1, -1, 1])
                    r = c2w[:3, :3].T
                    (lidar if j["tipo"] == "lidar" else fotos).append((j["t"], (r, -r @ c2w[:3, 3], np.array(j["k"], float)), j["w"], j["h"], data))
            if lidar and fotos:
                self.items += [(len(self.files), i) for i in range(len(fotos))]
                self.files.append((name, lidar, fotos))
        assert self.items, f"no hay grabaciones con LiDAR y fotos en {root}"

    def __len__(self):
        return len(self.items)

    @staticmethod
    def _depth(rec):
        _, view, w, h, data = rec
        raw = zlib.decompress(data, -15)
        z = np.frombuffer(raw, "<u2", w * h).reshape(h, w).astype(np.float32) / 1000
        return z, np.frombuffer(raw, "u1", w * h, 2 * w * h).reshape(h, w), view

    @staticmethod
    def _warp(z, conf, view, to, hw):
        """Lleva un mapa de LiDAR a otra vista (z-buffer). Los huecos de un píxel se rellenan con el vecino más cercano."""
        import cv2
        (r, t, k), (r2, t2, k2), (h, w) = view, to, hw
        v, u = np.nonzero(z > 0)
        d = z[v, u]
        p = np.stack([(u - k[2]) / k[0] * d, (v - k[3]) / k[1] * d, d], 1)
        p = (p - t) @ r @ r2.T + t2
        keep = p[:, 2] > 0.05
        p, c = p[keep], conf[v, u][keep]
        x, y = (np.round(p[:, i] / p[:, 2] * k2[i] + k2[2 + i]).astype(int) for i in (0, 1))
        ok = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        x, y, d, c = x[ok], y[ok], p[ok, 2], c[ok]
        order = np.argsort(-d)  # el más cercano, el último en escribirse
        out, oc = np.zeros((h, w), np.float32), np.zeros((h, w), np.uint8)
        out[y[order], x[order]], oc[y[order], x[order]] = d[order], c[order]
        hole = out == 0
        near = cv2.erode(np.where(hole, 1e3, out).astype(np.float32), np.ones((3, 3)))
        return np.where(hole & (near < 1e3), near, out).astype(np.float32), np.where(hole & (near < 1e3), 1, oc).astype(np.uint8)

    def label(self, f, i):
        """Etiqueta (378×504) en la vista de la foto i, y el LiDAR de ese momento llevado a esa vista."""
        import cv2
        from validar_fusion import fuse
        name, lidar, fotos = self.files[f]
        t, (r, tr, k), w, h, _ = fotos[i]
        gh, gw = 378, 504
        scale = lambda hh, ww: (r, tr, k * [ww / w, hh / h, ww / w, hh / h])
        z, conf = self._warp(*self._depth(min(lidar, key=lambda x: abs(x[0] - t))), scale(LIDAR_H, LIDAR_W), (LIDAR_H, LIDAR_W))
        side = self.cache and self.cache / f"{Path(name).name}_{zlib.crc32(name.encode()):08x}_{i:04}_{self.ventana}.npy"
        if side and side.exists():
            return np.load(side), z, conf
        # Vistas que miran a lo mismo, repartidas por todo el escaneo.
        ray, centre = r[2], -r.T @ tr
        look = [x for x in lidar if (self.ventana is None or abs(x[0] - t) <= self.ventana) and x[1][0][2] @ ray > 0.5 and np.linalg.norm(-x[1][0].T @ x[1][1] - centre) < 1.5]
        look = [look[j] for j in np.unique(np.linspace(0, len(look) - 1, min(40, len(look))).astype(int))] if look else []
        src = [(d, (c == 2).astype(np.float32), v) for d, c, v in map(self._depth, look)]
        z0 = cv2.resize(z, (gw, gh), interpolation=cv2.INTER_NEAREST)
        gt = fuse(z0, scale(gh, gw), src) if len(src) >= self.MIN_VISTAS else np.zeros((gh, gw), np.float32)
        far, close = cv2.dilate(gt, np.ones((5, 5))), cv2.erode(np.where(gt > 0, gt, 1e3).astype(np.float32), np.ones((5, 5)))
        sure = cv2.resize(np.where(conf == 2, z, 0).astype(np.float32), (gw, gh), interpolation=cv2.INTER_NEAREST)
        gt = np.where((far - close > 0.05 * gt) | (sure == 0) | (np.abs(gt - sure) > 0.05 * sure), 0, gt).astype(np.float32)
        if side:
            self.cache.mkdir(parents=True, exist_ok=True)
            np.save(side, gt)
        return gt, z, conf

    def __getitem__(self, n):
        import cv2
        f, i = self.items[n]
        rng = np.random.default_rng([self.seed, n, int(torch.randint(1 << 30, (1,)))] if self.train else [self.seed, n])
        _, (_, _, k), w, h, jpg = self.files[f][2][i]
        rgb = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)[..., ::-1].astype(np.float32) / 255
        gt, z, conf = self.label(f, i)
        rgb = _resize(rgb, self.h, self.w)
        s = k * [self.w / w, self.h / h, self.w / w, self.h / h]
        return pack(augment_color(rgb, rng) if self.train else rgb, _resize(gt, self.h, self.w, nearest=True), tuple(s), rng, lidar=z, conf=conf, real=True)


def pack(rgb, depth, k, rng, lidar=None, conf=None, tsdf=None, real=False, p_no_tsdf=0.35, p_no_lidar=0.05):
    """Completa una muestra: simula lo que falte y borra entradas al azar (así el mismo modelo vale en
    el primer fotograma, sin escaneo previo, y en un iPhone sin LiDAR)."""
    if lidar is None:
        lidar, conf = simulate_lidar(depth, rgb, rng)
    if tsdf is None:
        tsdf = simulate_tsdf_prior(depth, rng)
    if rng.uniform() < p_no_tsdf:
        tsdf = np.zeros_like(tsdf)
    elif rng.uniform() < p_no_lidar:
        lidar, conf = np.zeros_like(lidar), np.zeros_like(conf)
    t = lambda a: torch.from_numpy(np.ascontiguousarray(a, dtype=np.float32))
    return {"image": t(rgb).permute(2, 0, 1), "gt": t(depth)[None], "k": t(np.asarray(k)), "lidar": t(lidar)[None],
            "conf": t(conf)[None], "tsdf": t(tsdf)[None], "real": real}


def augment_color(rgb, rng):
    """Exposición, balance de blancos y ruido de la cámara del iPhone."""
    rgb = np.clip(rgb * rng.uniform(0.7, 1.3) * rng.uniform(0.92, 1.08, 3), 0, 1) ** rng.uniform(0.85, 1.18)
    return np.clip(rgb + rng.normal(0, rng.uniform(0, 0.02), rgb.shape), 0, 1).astype(np.float32)


class ProceduralRooms(Dataset):
    """Habitaciones con cajas, esferas y piezas finas, trazadas analíticamente: verdad exacta y bordes nítidos.
    `fine`: sillas, mesas, barandillas y listones de 1 a 5 cm (sin ellos, nada mide menos de 8 cm)."""

    def __init__(self, n, h, w, seed=0, train=True, fine=True):
        self.n, self.h, self.w, self.seed, self.train, self.fine = n, h, w, seed, train, fine

    @staticmethod
    def _thin_boxes(rng, o, yaw, size):
        """Cajas (mínimo, máximo) de muebles con patas y barras, a 0,3-2 m de la cámara. y hacia abajo, suelo en 0."""
        out = []
        for _ in range(int(rng.integers(1, 4))):
            az, dist = yaw + rng.uniform(-0.5, 0.5), rng.uniform(0.3, 2)
            x, z = o[0] + dist * np.sin(az), o[2] + dist * np.cos(az)
            t = rng.uniform(0.01, 0.05)  # grosor
            box = lambda x0, x1, y0, y1, z0, z1: out.append((np.array([x + x0, -y1, z + z0]), np.array([x + x1, -y0, z + z1])))
            kind, turn, first = rng.integers(4), rng.uniform() < 0.5, len(out)
            if kind <= 1:  # silla o mesa: patas, tablero y, en la silla, respaldo de barras
                a, b = (rng.uniform(0.35, 0.5, 2) if kind == 0 else rng.uniform(0.5, 1.4, 2)) / 2
                top = rng.uniform(0.4, 0.5) if kind == 0 else rng.uniform(0.6, 1.1)
                for sx in (-a, a - t):
                    for sz in (-b, b - t):
                        box(sx, sx + t, 0, top, sz, sz + t)
                box(-a, a, top, top + rng.uniform(0.01, 0.04), -b, b)
                if kind == 0:
                    high, n = top + rng.uniform(0.3, 0.5), int(rng.integers(2, 6))
                    for s in np.linspace(-a, a - t, n):
                        box(s, s + t, top, high, b - t, b)
                    box(-a, a, high, high + t, b - t, b)
            elif kind == 2:  # barandilla
                length, high, gap = rng.uniform(0.6, 2), rng.uniform(0.7, 1.4), rng.uniform(0.08, 0.2)
                for s in np.arange(-length / 2, length / 2, gap):
                    box(s, s + t, 0, high, 0, t)
                box(-length / 2, length / 2, high, high + t, 0, t)
            else:  # listones sueltos, de pie o en horizontal a cualquier altura
                for _ in range(int(rng.integers(1, 5))):
                    sx, sz, y, length = rng.uniform(-0.4, 0.4), rng.uniform(-0.3, 0.3), rng.uniform(0, 1.8), rng.uniform(0.2, 1.5)
                    box(sx, sx + t, y, y + length, sz, sz + t) if rng.uniform() < 0.6 else box(sx - length / 2, sx + length / 2, y, y + t, sz, sz + t)
            if turn:  # girado 90° sobre su centro
                c = np.array([x, 0, z])
                out[first:] = [(c + (l - c)[[2, 1, 0]], c + (g - c)[[2, 1, 0]]) for l, g in out[first:]]
        return [(l, g) for l, g in out if not (np.all(o > l - 0.15) and np.all(o < g + 0.15))]

    def __len__(self):
        return self.n

    def __getitem__(self, i):
        rng = np.random.default_rng([self.seed, i])
        h, w = self.h, self.w
        f = 0.75 * w * rng.uniform(0.9, 1.1)
        k = (f, f, w / 2 + rng.uniform(-5, 5), h / 2 + rng.uniform(-5, 5))
        v, u = np.mgrid[0:h, 0:w] + 0.5
        d = np.stack([(u - k[2]) / f, (v - k[3]) / f, np.ones_like(u)], -1)
        yaw, pitch = rng.uniform(0, 2 * np.pi), rng.uniform(-0.1, 0.5)
        cy, sy, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
        # y hacia abajo; suelo en y = 0 y techo en y = -2,6.
        rot = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @ np.array([[1, 0, 0], [0, cp, sp], [0, -sp, cp]])
        d = d @ rot.T
        size = np.array([rng.uniform(2.5, 6), 2.6, rng.uniform(2.5, 6)])
        o = np.array([rng.uniform(0.3, 0.7) * size[0], -rng.uniform(1.1, 1.7), rng.uniform(0.3, 0.7) * size[2]])
        safe = np.where(np.abs(d) < 1e-9, 1e-9, d)

        lo, hi = np.array([0, -2.6, 0]), np.array([size[0], 0, size[2]])
        far = np.where(safe > 0, (hi - o) / safe, (lo - o) / safe)
        t, axis = far.min(-1), far.argmin(-1)
        ident = axis * 2 + np.take_along_axis(d, axis[..., None], -1)[..., 0].__gt__(0)
        for b in range(int(rng.integers(5, 14))):
            s = rng.uniform(0.04, 0.5, 3) * (1, rng.uniform(0.5, 2.5), 1)
            # Dos de cada tres, delante de la cámara: los bordes son lo que hay que aprender.
            c = np.array([rng.uniform(0, size[0]), 0, rng.uniform(0, size[2])])
            if rng.uniform() < 0.67:
                az, far_c = yaw + rng.uniform(-0.6, 0.6), rng.uniform(0.7, 3)
                c = np.clip(o + far_c * np.array([np.sin(az), 0, np.cos(az)]), 0, size) * (1, 0, 1)
            if np.linalg.norm((c - o)[[0, 2]]) < 0.6:
                continue
            if rng.uniform() < 0.25:  # esfera
                r = rng.uniform(0.05, 0.35)
                c[1] = -r - rng.uniform(0, 1)
                oc = o - c
                a, bb, cc = (d * d).sum(-1), (d @ oc), oc @ oc - r * r
                disc = bb * bb - a * cc
                hit = (-bb - np.sqrt(np.maximum(disc, 0))) / a
                m, ax = (disc > 0) & (hit > 0.05) & (hit < t), np.full(t.shape, 6)
            else:
                base = -rng.choice([0, 0, 0.7, 1.2])
                l, g = np.array([c[0] - s[0], base - s[1], c[2] - s[2]]), np.array([c[0] + s[0], base, c[2] + s[2]])
                t0, t1 = (l - o) / safe, (g - o) / safe
                near, ax, out = np.minimum(t0, t1).max(-1), np.minimum(t0, t1).argmax(-1), np.maximum(t0, t1).min(-1)
                m, hit = (near < out) & (near > 0.05) & (near < t), near
            t = np.where(m, hit, t)
            ident = np.where(m, 100 + 10 * b + ax, ident)
        # Azar aparte: sin piezas finas, las habitaciones son las mismas de siempre.
        for b, (l, g) in enumerate(self._thin_boxes(np.random.default_rng([self.seed, i, 7]), o, yaw, size) if self.fine else []):
            t0, t1 = (l - o) / safe, (g - o) / safe
            low = np.minimum(t0, t1)
            near, out = low.max(-1), np.maximum(t0, t1).min(-1)
            m = (near < out) & (near > 0.1) & (near < t)
            t = np.where(m, near, t)
            ident = np.where(m, 1000 + 10 * b + low.argmax(-1), ident)
        p = o + d * t[..., None]
        # Color por objeto y cara + textura + luz.
        rgb = np.zeros((h, w, 3))
        for j in np.unique(ident):
            r2 = np.random.default_rng([self.seed, i, int(j)])
            m = ident == j
            q, tex = p[m], r2.uniform(3, 30, 3)
            pat = 0.5 + 0.5 * np.sin(q @ tex) if r2.uniform() < 0.5 else ((np.floor(q * r2.uniform(3, 12)).sum(-1) % 2) if r2.uniform() < 0.4 else np.ones(len(q)))
            rgb[m] = r2.uniform(0.05, 0.95, 3) * (0.7 + 0.3 * pat[:, None])
        rgb = np.clip(rgb * (0.55 + 0.6 / (1 + 0.3 * t[..., None])), 0, 1).astype(np.float32)
        if self.train:
            rgb = augment_color(rgb, rng)
        return pack(rgb, t.astype(np.float32), k, rng, p_no_tsdf=0.35 if self.train else 0.5, p_no_lidar=0.05 if self.train else 0)


class Hypersim(Dataset):
    """https://github.com/apple/ml-hypersim (CC BY-SA 3.0). Carpeta raíz con ai_*_*/images/…"""

    FOCAL, W0, H0 = 886.81, 1024, 768

    def __init__(self, root, h, w, seed=0):
        self.h, self.w, self.seed = h, w, seed
        self.items = sorted(Path(root).glob("ai_*/images/scene_cam_*_geometry_hdf5/frame.*.depth_meters.hdf5"))
        assert self.items, f"no hay fotogramas de Hypersim en {root}"

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        import h5py
        rng = np.random.default_rng([self.seed, i, int(torch.randint(1 << 30, (1,)))])
        geo = self.items[i]
        frame = geo.name.split(".")[1]
        color = geo.parent.parent / geo.parent.name.replace("geometry_hdf5", "final_hdf5") / f"frame.{frame}.color.hdf5"
        with h5py.File(geo) as f:
            dist = f["dataset"][:].astype(np.float32)
        with h5py.File(color) as f:
            hdr = f["dataset"][:].astype(np.float32)
        # Distancia al centro óptico → z de cámara.
        v, u = np.mgrid[0:self.H0, 0:self.W0] + 0.5
        z = dist / np.sqrt(((u - self.W0 / 2) / self.FOCAL) ** 2 + ((v - self.H0 / 2) / self.FOCAL) ** 2 + 1)
        z = np.nan_to_num(z, nan=0, posinf=0, neginf=0)
        rgb = np.clip(hdr / max(np.percentile(hdr, 90), 1e-3) * 0.8, 0, 1) ** (1 / 2.2)
        rgb, z = _resize(rgb, self.h, self.w), _resize(z, self.h, self.w, nearest=True)
        s = self.w / self.W0
        return pack(augment_color(rgb, rng), z, (self.FOCAL * s, self.FOCAL * s, self.w / 2, self.h / 2), rng)


class ARKitScenes(Dataset):
    """Subconjunto "upsampling" de https://github.com/apple/ARKitScenes: LiDAR y láser reales.
    <root>/{Training,Validation}/<vídeo>/{wide,lowres_depth,confidence,highres_depth}
    Los paquetes no traen la calibración: se usa la focal típica de ese iPad (0,827–0,848 × ancho en
    cuatro escenas del conjunto "raw"); solo interviene en las normales. Con wide_intrinsics/ se usa la real."""

    FOCAL = 0.837

    def __init__(self, root, h, w, split="Training", seed=0, align=True):
        """`align`: el LiDAR de este conjunto lee unos 2 cm corto frente al láser (validar_lidar.py) y no se
        sabe si el iPhone también. Se quita ese desplazamiento de cada fotograma a la etiqueta: el modelo
        aprende forma y bordes, y la escala la sigue poniendo el sensor."""
        self.align = align
        self.h, self.w, self.seed, self.train = h, w, seed, split == "Training"
        self.items = sorted(Path(root, split).glob("*/highres_depth/*.png"))
        assert self.items, f"no hay fotogramas de ARKitScenes en {root}/{split}"

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        import cv2
        rng = np.random.default_rng([self.seed, i, int(torch.randint(1 << 30, (1,)))] if self.train else [self.seed, i])
        hi = self.items[i]
        read = lambda d: cv2.imread(str(hi.parent.parent / d / hi.name), cv2.IMREAD_UNCHANGED)
        rgb = read("wide")[..., ::-1].astype(np.float32) / 255
        gt, lidar = cv2.imread(str(hi), cv2.IMREAD_UNCHANGED) / 1000.0, read("lowres_depth") / 1000.0
        conf = read("confidence")
        cam = hi.parent.parent / "wide_intrinsics" / f"{hi.stem}.pincam"
        h0, w0 = rgb.shape[:2]
        fx = fy = self.FOCAL * w0
        cx, cy = w0 / 2, h0 / 2
        if cam.exists():
            w0, h0, fx, fy, cx, cy = np.loadtxt(cam)
        rgb, gt = _resize(rgb, self.h, self.w), _resize(gt.astype(np.float32), self.h, self.w, nearest=True)
        lidar = lidar.astype(np.float32)
        assert lidar.shape == (LIDAR_H, LIDAR_W)
        if self.align:
            g = _resize(gt, LIDAR_H, LIDAR_W, nearest=True)
            ok = (g > 0) & (lidar > 0) & (conf == 2)
            if ok.sum() > 500:
                gt = np.where(gt > 0, gt + np.median((lidar - g)[ok]), 0).astype(np.float32)
        return pack(augment_color(rgb, rng) if self.train else rgb, gt,
                    (fx * self.w / w0, fy * self.h / h0, cx * self.w / w0, cy * self.h / h0), rng,
                    lidar=lidar, conf=conf, real=True)


class Capturas(Dataset):
    """Escaneos hechos con la app con «Guardar LiDAR para entrenar» activado y procesados con
    core/examples/exportar_entrenamiento.rs. La referencia es el TSDF del escaneo completo: buena en
    superficies, sin dato en los bordes (ahí enseñan los sintéticos)."""

    def __init__(self, root, h, w, seed=0):
        self.h, self.w, self.seed, self.items = h, w, seed, []
        for idx in sorted(Path(root).rglob("dataset/entrenamiento/indice.csv")):
            for line in idx.read_text().splitlines()[1:]:
                name, gw, gh, *k = line.split(",")
                if (idx.parents[1] / "lidar" / f"{name}.lidar").exists():
                    self.items.append((idx.parents[1], name, int(gw), int(gh), [float(x) for x in k]))
        assert self.items, f"no hay capturas preparadas en {root}"

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        import cv2
        d, name, gw, gh, (fx, fy, cx, cy) = self.items[i]
        rng = np.random.default_rng([self.seed, i, int(torch.randint(1 << 30, (1,)))])
        rgb = cv2.imread(str(d / "images" / name))[..., ::-1].astype(np.float32) / 255
        gt = np.fromfile(d / "entrenamiento" / f"{name}.gt", "<f4").reshape(gh, gw)
        raw = (d / "lidar" / f"{name}.lidar").read_bytes()  # f32 192×256 + confianza u8 192×256
        n = LIDAR_H * LIDAR_W
        lidar = np.nan_to_num(np.frombuffer(raw, "<f4", n).reshape(LIDAR_H, LIDAR_W)).copy()
        conf = np.frombuffer(raw, "u1", n, n * 4).reshape(LIDAR_H, LIDAR_W).copy()
        # Si el TSDF borró una pieza fina, la referencia ve lo de detrás: mejor sin etiqueta donde un LiDAR
        # fiable mide más de un 5 % más cerca.
        near = _resize(np.where(conf == 2, lidar, 0), gh, gw, nearest=True)
        gt = np.where((near > 0) & (near < 0.95 * gt), 0, gt).astype(np.float32)
        sx, sy = self.w / gw, self.h / gh
        # El TSDF de la propia escena no puede ser entrada y referencia a la vez: se degrada.
        return pack(augment_color(_resize(rgb, self.h, self.w), rng), _resize(gt, self.h, self.w, nearest=True),
                    (fx * sx, fy * sy, cx * sx, cy * sy), rng, lidar=lidar, conf=conf, real=True)
