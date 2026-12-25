"""Escena exacta para medir la malla final: un portátil abierto sobre una mesa, con una taza y una pelota (lo curvo).
Todo son cajas, un cilindro y una esfera, así que la distancia de cualquier punto a la superficie real se calcula, no se muestrea."""
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ml/escdepth"))
from lidar_sim import LidarParams, simulate_lidar

W, H, F = 640, 480, 480.0          # la foto reducida; el LiDAR sale a 256×192
K = np.array([F, F, W / 2, H / 2])

ANCHO, FONDO, BASE, TAPA, ALTO, ABIERTO = 0.34, 0.24, 0.016, 0.006, 0.225, 110


def cajas():
    """nombre, centro, semilados, giro (columnas = ejes de la caja)."""
    out = [("mesa", np.array([0, -0.02, 0.0]), np.array([0.55, 0.02, 0.4]), np.eye(3)),
           ("base", np.array([0, BASE / 2, 0.0]), np.array([ANCHO / 2, BASE / 2, FONDO / 2]), np.eye(3))]
    a = np.radians(ABIERTO); d = np.array([0, np.sin(a), np.cos(a)]); n = np.array([0, -np.cos(a), np.sin(a)])  # d: a lo largo de la tapa; n: hacia el usuario
    R = np.stack([[1, 0, 0], d, n], 1).astype(float); R[:, 0] = np.cross(R[:, 1], R[:, 2])
    out.append(("tapa", np.array([0, BASE, -FONDO / 2]) + d * ALTO / 2 - n * TAPA / 2, np.array([ANCHO / 2, ALTO / 2, TAPA / 2]), R))
    # Teclas: 14 × 5, 1,2 mm de relieve.
    for i in range(14):
        for j in range(5):
            c = np.array([-0.143 + i * 0.022, BASE + 0.0006, -0.085 + j * 0.021])
            out.append(("tecla", c, np.array([0.0095, 0.0006, 0.009]), np.eye(3)))
    return out


CAJAS = cajas()
CIL = (np.array([0.33, 0.05, 0.05]), 0.04, 0.05)     # centro, radio, media altura
ESF = (np.array([-0.32, 0.06, 0.05]), 0.06)
PARTES = ["mesa", "base", "tapa", "tecla", "taza", "pelota"]


def trazar(o, d):
    """Rayos o + t·d. Devuelve t (inf si no toca) e índice de primitiva."""
    t, who = np.full(len(d), np.inf), np.full(len(d), -1)
    for i, (_, c, h, R) in enumerate(CAJAS):
        with np.errstate(divide="ignore", invalid="ignore"):
            oo, dd = (o - c) @ R, d @ R
            t1, t2 = (-h - oo) / dd, (h - oo) / dd
            a, b = np.minimum(t1, t2).max(1), np.maximum(t1, t2).min(1)
        ok = (a < b) & (a > 0) & (a < t); t[ok], who[ok] = a[ok], i
    n = len(CAJAS)
    oc = o - ESF[0]; b = d @ oc; a = (d * d).sum(1); disc = b * b - a * (oc @ oc - ESF[1] ** 2)
    s = np.where(disc > 0, (-b - np.sqrt(np.maximum(disc, 0))) / a, np.inf); ok = (s > 0) & (s < t); t[ok], who[ok] = s[ok], n
    oc = o - CIL[0]; a = d[:, 0] ** 2 + d[:, 2] ** 2; b = d[:, 0] * oc[0] + d[:, 2] * oc[2]; disc = b * b - a * (oc[0] ** 2 + oc[2] ** 2 - CIL[1] ** 2)
    s = np.where(disc > 0, (-b - np.sqrt(np.maximum(disc, 0))) / a, np.inf); y = oc[1] + s * d[:, 1]
    ok = (s > 0) & (s < t) & (np.abs(y) < CIL[2]); t[ok], who[ok] = s[ok], n + 1
    s = (CIL[2] - oc[1]) / d[:, 1]; q = oc[[0, 2]] + s[:, None] * d[:, [0, 2]]
    ok = (s > 0) & (s < t) & ((q ** 2).sum(1) < CIL[1] ** 2); t[ok], who[ok] = s[ok], n + 1
    return t, who


def parte(i):
    n = len(CAJAS)
    return "pelota" if i == n else "taza" if i == n + 1 else CAJAS[i][0]


def _dist_caja(p, c, h, R):
    q = np.abs((p - c) @ R) - h
    return np.abs(np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0))


def distancia(p):
    """Distancia (m) de cada punto a la superficie real más próxima, y a qué parte pertenece."""
    ds = [_dist_caja(p, c, h, R) for _, c, h, R in CAJAS]
    ds.append(np.abs(np.linalg.norm(p - ESF[0], axis=1) - ESF[1]))
    q = p - CIL[0]; a, b = np.hypot(q[:, 0], q[:, 2]) - CIL[1], np.abs(q[:, 1]) - CIL[2]
    ds.append(np.abs(np.hypot(np.maximum(a, 0), np.maximum(b, 0)) + np.minimum(np.maximum(a, b), 0)))
    ds = np.stack(ds); i = ds.argmin(0)
    return ds[i, np.arange(len(p))], np.array([parte(k) for k in range(len(ds))])[i]


COLOR = {"mesa": (0.62, 0.45, 0.30), "base": (0.70, 0.71, 0.73), "tapa": (0.70, 0.71, 0.73), "tecla": (0.13, 0.13, 0.14), "taza": (0.85, 0.25, 0.2), "pelota": (0.2, 0.45, 0.8)}


def foto(p, who):
    rgb = np.zeros((len(p), 3)); names = np.array([parte(i) for i in range(len(CAJAS) + 2)])[who]
    for k, c in COLOR.items():
        rgb[names == k] = c
    m = names == "mesa"; rgb[m] *= (0.92 + 0.08 * np.sin(p[m, 2] * 90 + 3 * np.sin(p[m, 0] * 7)))[:, None]      # veta
    _, c, h, R = CAJAS[2]; q = (p - c) @ R; s = (names == "tapa") & (q[:, 2] > h[2] - 1e-4) & (np.abs(q[:, 0]) < h[0] - 0.008) & (np.abs(q[:, 1]) < h[1] - 0.010)
    rgb[s] = np.stack([0.15 + 0.2 * (q[s, 1] / h[1] + 1), 0.25 + 0.1 * (q[s, 0] / h[0]), np.full(s.sum(), 0.5)], 1)  # pantalla encendida
    return rgb


def camaras(n=60):
    """Lo que hace una persona: arco de lado a lado a tres alturas, de 45 a 70 cm."""
    out, abajo = [], np.array([0, -1.0, 0])
    for i in range(n):
        f = i / (n - 1); az = np.radians(-150 * np.cos(f * 3 * np.pi)); el = np.radians([28, 45, 62][min(int(f * 3), 2)]); r = 0.62 + 0.1 * np.sin(f * 17)
        tgt = np.array([0.12 * np.sin(f * 11), 0.07, 0.02]); pos = tgt + r * np.array([np.sin(az) * np.cos(el), np.sin(el), np.cos(az) * np.cos(el)])
        z = (tgt - pos) / np.linalg.norm(tgt - pos); x = np.cross(abajo, z); x /= np.linalg.norm(x)
        T = np.eye(4); T[:3, :3] = np.stack([x, np.cross(z, x), z], 1); T[:3, 3] = pos; out.append(T)
    return np.stack(out)


def capturar(nivel, semilla=0):
    """nivel: 'perfecto', 'normal' (LidarParams por defecto, deriva 3 mm) o 'duro' (parámetros al azar en cada foto, con su
    desplazamiento de σ 8,5 mm). Devuelve fotogramas (profundidad, confianza, rgb u8, pose)."""
    rng, frames = np.random.default_rng(semilla), []
    poses = camaras(); est = poses.copy(); n = len(poses)
    if nivel != "perfecto":
        suave = lambda s: (lambda e: e / e.std() * s)(gaussian_filter1d(rng.normal(size=(n, 3)), 8 / 2.35, axis=0, mode="wrap"))
        est[:, :3, 3] += suave(0.003 / 3**0.5); est[:, :3, :3] = Rotation.from_rotvec(suave(np.radians(0.1))).as_matrix() @ est[:, :3, :3]
    v, u = np.mgrid[0:H, 0:W]; rays = np.stack([(u + 0.5 - K[2]) / F, (v + 0.5 - K[3]) / F, np.ones_like(u, float)], -1).reshape(-1, 3)
    for T, E in zip(poses, est):
        d = rays @ T[:3, :3].T; t, who = trazar(T[:3, 3], d); hit = np.isfinite(t)
        rgb = np.full((H * W, 3), 0.8); rgb[hit] = foto(T[:3, 3] + t[hit, None] * d[hit], who[hit])
        depth, rgb = np.where(hit, t, 0).reshape(H, W).astype(np.float32), rgb.reshape(H, W, 3)
        rgb8 = (np.clip(rgb + rng.normal(0, 0.012, rgb.shape), 0, 1) * 255).astype(np.uint8)
        conf = None
        if nivel != "perfecto":
            depth, conf = simulate_lidar(depth, rgb, rng, LidarParams() if nivel == "normal" else LidarParams.random(rng))
        frames.append((depth, conf, rgb8, E))
    return frames


def puntos_vistos(paso=0.002):
    """Muestras de la superficie real que alguna cámara ve, para medir qué parte queda cubierta."""
    ps = []
    v, u = np.mgrid[2:H:6, 2:W:6]; rays = np.stack([(u + 0.5 - K[2]) / F, (v + 0.5 - K[3]) / F, np.ones_like(u, float)], -1).reshape(-1, 3)
    for T in camaras():
        d = rays @ T[:3, :3].T; t, _ = trazar(T[:3, 3], d); ok = np.isfinite(t); ps.append(T[:3, 3] + t[ok, None] * d[ok])
    p = np.concatenate(ps); return p[np.unique(np.floor(p / paso).astype(int), axis=0, return_index=True)[1]]
