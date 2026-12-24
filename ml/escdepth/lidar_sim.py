"""Simulador del LiDAR del iPhone (256×192 + confianza) a partir de profundidad perfecta.

Reimplementa la "sparse anchor interpolation" del paper de PromptDA (su código no la publica): el
sensor mide pocos puntos y ARKit rellena el resto guiándose por el color, por eso los bordes salen
redondeados o pegados al color equivocado. Añade lo que el paper no modela: ruido con la distancia,
huecos (oscuro, rasante, lejos), sesgo por superficie, desalineación y mapa de confianza.

También simula la segunda entrada propia de EscDepth: la profundidad del TSDF ya fusionado."""
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

LIDAR_H, LIDAR_W = 192, 256


@dataclass
class LidarParams:
    stride: int = 7            # separación de los puntos medidos, en píxeles LiDAR
    knn: int = 4               # anclas que participan en cada píxel
    color_sigma: float = 0.12  # cuanto menor, más se pega al color
    noise_a: float = 0.003     # σ = a + b·d² (m)
    noise_b: float = 0.0015
    max_range: float = 5.0

    @staticmethod
    def random(rng: np.random.Generator) -> "LidarParams":
        """Aleatorizar los parámetros cubre la diferencia entre modelos de iPhone y de versión de ARKit."""
        return LidarParams(
            stride=int(rng.integers(5, 10)),
            color_sigma=float(rng.uniform(0.06, 0.25)),
            noise_a=float(rng.uniform(0.001, 0.006)),
            noise_b=float(rng.uniform(0.0005, 0.003)),
        )


def _resize_nearest(a, h, w):
    ys = ((np.arange(h) + 0.5) * a.shape[0] / h).astype(int)
    xs = ((np.arange(w) + 0.5) * a.shape[1] / w).astype(int)
    return a[ys][:, xs]


def _resize_area(rgb, h, w):
    f = (rgb.shape[0] / h, rgb.shape[1] / w)
    blurred = np.stack([ndimage.uniform_filter(rgb[..., c], size=(max(1, round(f[0])), max(1, round(f[1])))) for c in range(3)], -1)
    return _resize_nearest(blurred, h, w)


def simulate_lidar(depth, rgb, rng, p: LidarParams | None = None):
    """depth (H, W) en metros (0 = desconocido), rgb (H, W, 3) en [0,1].
    Devuelve (lidar 192×256 con 0 en los huecos, confianza 0/1/2)."""
    p = p or LidarParams.random(rng)
    h, w = LIDAR_H, LIDAR_W
    d = _resize_nearest(depth, h, w)
    c = _resize_area(rgb, h, w)

    # Anclas: rejilla con distorsión. Cada una mide la profundidad exacta en su punto, con ruido.
    ys, xs = np.meshgrid(np.arange(p.stride // 2, h, p.stride), np.arange(p.stride // 2, w, p.stride), indexing="ij")
    jitter = p.stride * 0.35
    ys = np.clip(ys + rng.uniform(-jitter, jitter, ys.shape), 0, h - 1).round().astype(int)
    xs = np.clip(xs + rng.uniform(-jitter, jitter, xs.shape), 0, w - 1).round().astype(int)
    ad, ac = d[ys, xs], c[ys, xs]
    lum = ac.mean(-1)
    sigma = p.noise_a + p.noise_b * ad**2
    ad_noisy = ad + rng.normal(0, 1, ad.shape) * sigma
    # Lo oscuro y lo lejano devuelve poca señal: se pierde el punto.
    p_loss = 0.02 + 0.5 * np.clip(0.08 - lum, 0, 0.08) / 0.08 + 0.6 * np.clip(ad - 0.8 * p.max_range, 0, None) / p.max_range
    alive = (ad > 0) & (ad < p.max_range) & (rng.uniform(size=ad.shape) > p_loss)

    # Relleno por las anclas cercanas ponderadas por distancia y parecido de color.
    gy, gx = np.mgrid[0:h, 0:w]
    cy = np.clip(gy // p.stride, 0, ys.shape[0] - 1)
    cx = np.clip(gx // p.stride, 0, ys.shape[1] - 1)
    ws, vs, ds2 = [], [], []
    for oy in (-1, 0, 1):
        for ox in (-1, 0, 1):
            iy, ix = np.clip(cy + oy, 0, ys.shape[0] - 1), np.clip(cx + ox, 0, ys.shape[1] - 1)
            dist2 = ((gy - ys[iy, ix]) ** 2 + (gx - xs[iy, ix]) ** 2) / p.stride**2
            col2 = ((c - ac[iy, ix]) ** 2).mean(-1)
            ws.append(alive[iy, ix] * np.exp(-1.5 * dist2 - col2 / (2 * p.color_sigma**2)))
            vs.append(ad_noisy[iy, ix])
            ds2.append(dist2)
    ws, vs = np.stack(ws), np.stack(vs)
    order = np.argsort(-ws, axis=0)[: p.knn]
    ws, vs = np.take_along_axis(ws, order, 0), np.take_along_axis(vs, order, 0)
    total = ws.sum(0)
    out = (ws * vs).sum(0) / np.maximum(total, 1e-9)
    out *= 1 + rng.normal(0, 0.002)  # escala del sensor
    if rng.uniform() < 0.5:           # desalineación RGB-LiDAR de menos de un píxel
        out = ndimage.shift(out, rng.uniform(-0.7, 0.7, 2), order=1, mode="nearest")

    # Confianza como la de ARKit: baja donde faltan datos, en bordes, de canto y lejos.
    spread = np.sqrt((ws * (vs - out) ** 2).sum(0) / np.maximum(total, 1e-9)) / np.maximum(out, 0.1)
    conf = np.full((h, w), 2, np.uint8)
    conf[(spread > 0.02) | (total < 0.25) | (out > 0.7 * p.max_range)] = 1
    conf[(spread > 0.06) | (total < 0.05) | (out > 0.9 * p.max_range)] = 0
    out[(total < 0.01) | (out <= 0)] = 0
    conf[out == 0] = 0
    return out.astype(np.float32), conf


def simulate_tsdf_prior(depth, rng, voxel=0.01):
    """Lo que se vería del escaneo ya fusionado: preciso y sin ruido, pero redondeado, con zonas aún
    no vistas y con un pequeño error de pose."""
    d = _resize_nearest(depth, LIDAR_H, LIDAR_W)
    known = d > 0
    soft = ndimage.gaussian_filter(np.where(known, d, 0), 1.0) / np.maximum(ndimage.gaussian_filter(known.astype(float), 1.0), 1e-3)
    out = np.where(np.abs(soft - d) < 0.05 * d, soft, d) + rng.normal(0, voxel * 0.1, d.shape)
    out = ndimage.shift(out, rng.uniform(-1, 1, 2), order=1, mode="nearest") * (1 + rng.normal(0, 0.003))
    # Zonas sin ver: manchas grandes de forma libre.
    noise = ndimage.gaussian_filter(rng.normal(size=d.shape), rng.uniform(10, 40))
    seen = noise > np.quantile(noise, rng.uniform(0, 0.7))
    # Los bordes no son fiables en un TSDF.
    edge = ndimage.maximum_filter(d, 3) - ndimage.minimum_filter(d, 3) > 0.05 * np.maximum(d, 0.1)
    return np.where(seen & known & ~edge, out, 0).astype(np.float32)


def error_stats(lidar, conf, gt):
    """Estadísticas para comparar el simulador con pares reales (ARKitScenes: LiDAR + láser FARO)."""
    g = _resize_nearest(gt, *lidar.shape)
    ok = (lidar > 0) & (g > 0)
    e = np.abs(lidar - g)
    edge = ndimage.maximum_filter(g, 3) - ndimage.minimum_filter(g, 3) > 0.05 * np.maximum(g, 0.1)
    out = {"huecos_%": 100 * float(((lidar == 0) & (g > 0)).sum() / max((g > 0).sum(), 1))}
    for lo, hi in ((0, 1), (1, 2), (2, 3), (3, 5)):
        m = ok & ~edge & (g >= lo) & (g < hi)
        if m.sum() > 100:
            out[f"mediana_mm_{lo}-{hi}m"] = 1e3 * float(np.median(e[m]))
    if (ok & edge).sum() > 20:
        out["mediana_mm_borde"] = 1e3 * float(np.median(e[ok & edge]))
    for c in range(3):
        out[f"conf{c}_%"] = 100 * float((conf == c).mean())
    return out
