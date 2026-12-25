"""¿Cuánto error quita fusionar los fotogramas anteriores? LiDAR y posiciones reales de ARKitScenes contra el láser.

Cada píxel se proyecta en los fotogramas anteriores y se promedia la diferencia de profundidad, como un TSDF.
  python validar_fusion.py --arkitscenes <"upsampling"> --raw <"raw"> [--por-video 3] [--ventanas 1 3 10 30]
<raw>/<vídeo>/{lowres_wide.traj,lowres_depth,confidence,lowres_wide_intrinsics}: del conjunto "raw", mismos vídeos."""
import argparse
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from data import ARKitScenes

H, W, TRUNC, MAX_SRC = 192, 256, 0.04, 40


def stamp(p):
    return float(p.stem.split("_")[1])


class Video:
    def __init__(self, root):
        t = np.loadtxt(root / "lowres_wide.traj")  # tiempo, eje-ángulo y traslación, mundo → cámara
        self.t, self.pos, self.rot = t[:, 0], t[:, 4:7], Slerp(t[:, 0], Rotation.from_rotvec(t[:, 1:4]))
        self.root, self.depth = root, sorted((root / "lowres_depth").glob("*.png"), key=stamp)
        self.times = np.array([stamp(p) for p in self.depth])
        self.cams = sorted((root / "lowres_wide_intrinsics").glob("*.pincam"), key=stamp)
        self.cam_t = np.array([stamp(p) for p in self.cams])

    def has(self, t):
        return self.t[0] <= t <= self.t[-1]

    def view(self, t):
        k = np.loadtxt(self.cams[np.abs(self.cam_t - t).argmin()])[2:]
        return self.rot(t).as_matrix(), np.array([np.interp(t, self.t, self.pos[:, j]) for j in range(3)]), k

    def before(self, t, window):
        i = np.nonzero((self.times < t - 0.05) & (self.times >= max(t - window, self.t[0])))[0]
        for j in i[np.unique(np.linspace(0, len(i) - 1, min(len(i), MAX_SRC)).astype(int))] if len(i) else []:
            p = self.depth[j]
            conf = cv2.imread(str(self.root / "confidence" / p.name), -1)
            yield cv2.imread(str(p), -1).astype(np.float32) / 1000, (conf == 2).astype(np.float32), self.view(self.times[j])


def fuse(z0, view, sources):
    """z0 en metros del fotograma actual → la misma vista promediada con `sources`. Los intrínsecos de `view`, a la
    resolución de z0; los de cada fuente, a la suya."""
    H, W = z0.shape
    r0, t0, (fx, fy, cx, cy) = view
    v, u = np.mgrid[0:H, 0:W].reshape(2, -1)
    ray, own = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones(H * W)], 1), z0.reshape(-1).astype(np.float64)
    z = own.copy()
    for _ in range(3):
        num, den, world = own - z, np.ones(H * W), (ray * z[:, None] - t0) @ r0
        for depth, sure, (r, t, k) in sources:
            p = world @ r.T + t
            q = np.maximum(p[:, 2], 0.05)
            x, y = ((p[:, i] / q * k[i] + k[2 + i]).astype(np.float32).reshape(H, W) for i in (0, 1))
            seen, ok = (cv2.remap(m, x, y, cv2.INTER_LINEAR, borderValue=0).reshape(-1) for m in (depth, sure))
            d = seen - p[:, 2]
            use = (ok > 0.99) & (p[:, 2] > 0.05) & (np.abs(d) < TRUNC)
            num[use] += d[use]
            den[use] += 1
        z += num / den
    return np.where(z0 > 0, z.reshape(H, W), 0).astype(np.float32)


def error(z, gt, m):
    e = 1e3 * (z - gt)[m]
    o = np.median(e)
    return [np.abs(e).mean(), np.abs(e - o).mean(), np.median(np.abs(e - o)), o]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arkitscenes", required=True); ap.add_argument("--raw", required=True)
    ap.add_argument("--por-video", type=int, default=3); ap.add_argument("--ventanas", type=float, nargs="+", default=[1, 3, 10, 30])
    a = ap.parse_args()
    ds, videos, rows = ARKitScenes(a.arkitscenes, H, W, "Validation", align=False), {}, []
    for i, p in enumerate(ds.items):
        videos.setdefault(p.parent.parent, []).append(i)
    for d, ids in videos.items():
        if not (Path(a.raw) / d.name / "lowres_wide.traj").exists():
            continue
        vid = Video(Path(a.raw) / d.name)
        for j in np.unique(np.linspace(0, len(ids) - 1, a.por_video + 2)[1:-1].round().astype(int)):
            b, p = ds[ids[j]], ds.items[ids[j]]
            if not vid.has(stamp(p)):
                continue
            z0, conf = (cv2.imread(str(d / n / p.name), -1) for n in ("lowres_depth", "confidence"))
            z0, gt = z0.astype(np.float32) / 1000, b["gt"][0].numpy()
            m = (gt > 0) & (z0 > 0) & (conf == 2)
            rows.append([error(z0, gt, m)] + [error(fuse(z0, vid.view(stamp(p)), list(vid.before(stamp(p), w))), gt, m) for w in a.ventanas])
    r = np.array(rows)
    print(f"{len(r)} fotos, mm: error medio | medio y mediana sin el desfase de cada foto | desfase")
    for n, x in zip(["un fotograma"] + [f"{w:g} s anteriores" for w in a.ventanas], r.transpose(1, 0, 2)):
        print(f"{n:16}", x.mean(0).round(2), f"gana en {(x[:, 1] < r[:, 0, 1]).sum()}")


if __name__ == "__main__":
    main()
