"""Compara el simulador de LiDAR con pares reales de ARKitScenes (LiDAR de iPad + láser FARO).

Cada fotograma se mide dos veces con la misma verdad (el láser): el LiDAR real y el que simula
lidar_sim a partir del láser y la foto. Si el simulador es bueno, las dos columnas se parecen.
  python validar_lidar.py --arkitscenes <raíz> [--por-escena 6] [--workers 4]"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy import ndimage

from lidar_sim import LidarParams, _resize_nearest, error_stats, simulate_lidar


def extra(lidar, conf, gt):
    """Lo que error_stats no mide: sesgo, colas, textura del ruido y error según la confianza."""
    g = _resize_nearest(gt, *lidar.shape)
    ok = (lidar > 0) & (g > 0)
    e = lidar - g
    edge = ndimage.maximum_filter(g, 3) - ndimage.minimum_filter(g, 3) > 0.05 * np.maximum(g, 0.1)
    flat = ok & ~ndimage.binary_dilation(edge, iterations=3)
    out = {}
    if flat.sum() > 100:
        rel = 100 * e[flat] / g[flat]
        med = np.median(rel)
        out |= {"sesgo_%_por_fotograma": abs(float(med)), "dispersion_%_sin_sesgo": float(np.median(np.abs(rel - med))),
                "p95_%": float(np.percentile(np.abs(rel), 95))}
        # Diferencia entre píxeles vecinos: ruido fino, frente al error suave que no se quita promediando.
        r = np.where(flat, e / np.maximum(g, 0.1), 0)
        out["salto_entre_vecinos_%"] = 100 * float(np.median(np.abs(r[:, 1:] - r[:, :-1])[flat[:, 1:] & flat[:, :-1]]))
    for c in range(3):
        m = ok & (conf == c)
        if m.sum() > 50:
            out[f"p50_%_conf{c}"] = 100 * float(np.median(np.abs(e[m]) / g[m]))
            out[f"p90_%_conf{c}"] = 100 * float(np.percentile(np.abs(e[m]) / g[m], 90))
    return out


def load(path):
    """(rgb [0,1], láser m, LiDAR m, confianza) de un fotograma de ARKitScenes "upsampling"."""
    import cv2
    cv2.setNumThreads(1)
    hi = Path(path)
    read = lambda d: cv2.imread(str(hi.parent.parent / d / hi.name), cv2.IMREAD_UNCHANGED)
    gt = cv2.imread(str(hi), cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000
    return read("wide")[..., ::-1].astype(np.float32) / 255, gt, read("lowres_depth").astype(np.float32) / 1000, read("confidence")


def one(job):
    path, seed = job
    rgb, gt, lidar, conf = load(path)
    rng = np.random.default_rng(seed)
    sim, sconf = simulate_lidar(gt, rgb, rng, LidarParams.random(rng))
    stats = lambda a, c: error_stats(a, c, gt) | extra(a, c, gt)
    return stats(lidar, conf), stats(sim, sconf)


def frames(root, per_scene):
    items = []
    for scene in sorted(Path(root).glob("*/*/highres_depth")):
        f = sorted(scene.glob("*.png"))
        items += [str(f[i]) for i in np.unique(np.linspace(0, len(f) - 1, per_scene).astype(int))]
    return items


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arkitscenes", required=True)
    ap.add_argument("--por-escena", type=int, default=6)
    ap.add_argument("--workers", type=int, default=4)
    a = ap.parse_args()
    items = frames(a.arkitscenes, a.por_escena)
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(one, zip(items, range(len(items)))))
    print(f"{len(items)} fotogramas\n\n| Medida (mediana entre fotogramas) | Real | Simulado |\n|---|---|---|")
    for k in dict.fromkeys(k for r in rows for s in r for k in s):
        v = [np.median([s[i][k] for s in rows if k in s[i]] or [np.nan]) for i in (0, 1)]
        print(f"| {k} | {v[0]:.2f} | {v[1]:.2f} |")


if __name__ == "__main__":
    main()
