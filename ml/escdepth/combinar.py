"""Combina PromptDA sin reentrenar con el LiDAR: los bordes de la red y el nivel de profundidad del sensor.

PromptDA pone los bordes en su sitio, pero se desvía en superficies lisas; el LiDAR ampliado, al revés. Se
corrige la baja frecuencia de la red (en log-profundidad, a 192×256) con lo que miden el LiDAR de confianza
alta y, donde lo hay, el TSDF. Cerca de los bordes no se corrige nada.
  python combinar.py --promptda-repo … --ckpt … [--arkitscenes <raíz>] [--n 8] [--height 756 --width 1008]"""
import argparse
import sys

import torch
import torch.nn.functional as F

from losses import metrics
from model import combine_log


def combine(depth, ref, ok, sigma=6.0, t=0.03):
    """depth (B,1,H,W) de la red; ref (B,1,192,256) medida y ok su validez. Todo en metros."""
    return torch.exp(combine_log(torch.log(depth.clamp_min(1e-3)), torch.log(ref.clamp_min(1e-3)), ok.float(), sigma, t))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--promptda-repo", required=True); ap.add_argument("--ckpt", required=True); ap.add_argument("--arkitscenes")
    ap.add_argument("--n", type=int, default=8); ap.add_argument("--height", type=int, default=756); ap.add_argument("--width", type=int, default=1008)
    a = ap.parse_args()
    sys.path.insert(0, a.promptda_repo)
    from promptda.promptda import PromptDA

    from data import ARKitScenes, ProceduralRooms
    from model import EscDepth, fill_holes, make_prompt
    net, esc = PromptDA("vits", a.ckpt).eval(), EscDepth(a.promptda_repo, a.ckpt, a.height, a.width).eval()
    ds = ARKitScenes(a.arkitscenes, a.height, a.width, "Validation") if a.arkitscenes else ProceduralRooms(200, a.height, a.width, seed=999, train=False)
    acc = {}
    with torch.no_grad():
        for i in range(0, len(ds), max(1, len(ds) // a.n)) if a.arkitscenes else range(a.n):
            b = {k: v[None] for k, v in ds[i].items() if torch.is_tensor(v)}
            lidar, tsdf = b["lidar"], b["tsdf"]
            full = fill_holes(lidar, lidar > 0)
            prompt, med = make_prompt(lidar, b["conf"], tsdf)
            d, sure = net(b["image"], full), (lidar > 0) & (b["conf"] == 2)
            outs = {
                "LiDAR ampliado": F.interpolate(full, (a.height, a.width), mode="bilinear", align_corners=False),
                "PromptDA": d,
                "EscDepth sin entrenar": torch.exp(esc(b["image"], prompt)[0] + med),
                "PromptDA + LiDAR": combine(d, lidar, sure),
                "PromptDA + LiDAR + TSDF": combine(d, torch.where(tsdf > 0, tsdf, lidar), sure | (tsdf > 0)),
            }
            for name, x in outs.items():
                for m, v in metrics(x, b["gt"]).items():
                    acc.setdefault(name, {}).setdefault(m, []).append(v)
    for name, v in acc.items():
        print(name, {m: round(sum(x) / len(x), 1) for m, x in v.items()})


if __name__ == "__main__":
    main()
