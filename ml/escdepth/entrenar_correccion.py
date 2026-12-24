"""Entrena sin GPU solo la corrección de EscDepth (EscDepth.correct) a la resolución de la app.

PromptDA queda congelado: `cache` guarda una vez sus rasgos y su profundidad ya combinada con el LiDAR (~20 MB y
unos segundos por foto) y `entrena` usa recortes de eso, que cuesta muy poco.
  python entrenar_correccion.py cache   --promptda-repo … --ckpt … --arkitscenes <raíz> --split Training --por-video 3 --cache C
  python entrenar_correccion.py entrena --promptda-repo … --ckpt … --cache C --val V --out salida [--steps 4000]
Se entrena sin TSDF: en ARKitScenes habría que fabricarlo desde el propio láser, que es la etiqueta."""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch

from data import ARKitScenes
from losses import escdepth_loss, metrics
from model import EscDepth, make_prompt


def cache(a):
    ds = ARKitScenes(a.arkitscenes, a.height, a.width, a.split)
    ds.train = False  # sin alterar el color: los rasgos se calculan una sola vez
    model = EscDepth(a.promptda_repo, a.ckpt, a.height, a.width).eval()
    videos = {}
    for i, p in enumerate(ds.items):
        videos.setdefault(p.parent.parent.name, []).append(i)
    todo = [(v, ids[j]) for v, ids in videos.items() for j in np.unique(np.linspace(0, len(ids) - 1, a.por_video + 2)[1:-1].round().astype(int))]
    k, n = map(int, a.parte.split("/"))
    for v, i in todo[k::n]:
        out = Path(a.cache, f"{v}_{i}")
        if (out / "base.npy").exists():
            continue
        b = {q: t[None] for q, t in ds[i].items() if torch.is_tensor(t)}
        if not (b["lidar"] > 0).any() or not (b["gt"] > 0).any():
            continue
        prompt, med = make_prompt(b["lidar"], b["conf"], torch.zeros_like(b["tsdf"]))
        with torch.no_grad():
            f, base = model.base(b["image"], prompt)
        out.mkdir(parents=True, exist_ok=True)
        np.save(out / "rgb.npy", (b["image"][0] * 255).round().byte().numpy())
        np.save(out / "f.npy", f[0].half().numpy())
        np.save(out / "gt.npy", b["gt"][0].numpy())
        np.save(out / "k_med.npy", np.r_[b["k"][0].numpy(), med.item()].astype(np.float32))
        np.save(out / "base.npy", base[0].numpy())  # la última: marca que está completa


def load(d, crop=None, rng=None):
    """Una foto entera o un recorte cuadrado de lado `crop`."""
    rgb, f, gt, base = (np.load(d / f"{n}.npy", mmap_mode="r") for n in ("rgb", "f", "gt", "base"))
    km = np.load(d / "k_med.npy")
    h, w = gt.shape[1:]
    y, x, ch, cw = 0, 0, h, w
    if crop:
        ch = cw = crop
        for _ in range(5):  # que tenga etiqueta
            y, x = 2 * int(rng.integers((h - crop) // 2 + 1)), 2 * int(rng.integers((w - crop) // 2 + 1))
            if (gt[0, y : y + ch : 8, x : x + cw : 8] > 0).mean() > 0.2:
                break
    cut = lambda m, s=1: torch.from_numpy(np.array(m[:, y // s : (y + ch) // s, x // s : (x + cw) // s])).float()
    k = torch.tensor([km[0], km[1], km[2] - x, km[3] - y])
    return cut(rgb) / 255, cut(f, 2), cut(gt), cut(base), k, torch.tensor(km[4]).view(1, 1, 1)


@torch.no_grad()
def evaluate(model, dirs):
    """Media por foto: PromptDA + LiDAR (paso 0) y modelo; y en cuántas fotos gana el modelo."""
    rows = []
    for d in dirs:
        rgb, f, gt, base, _, med = (t[None] for t in load(d))
        out = model.correct(rgb, f, base)[0]
        rows.append([[metrics(torch.exp(x + med), gt)[m] for m in ("mae_mm", "mediana_mm", "p95_mm", "borde_mm")] for x in (base, out)])
    r = np.array(rows)
    return {"paso0": r[:, 0].mean(0).round(2).tolist(), "modelo": r[:, 1].mean(0).round(2).tolist(),
            "gana": f"{(r[:, 1, 0] < r[:, 0, 0]).sum()} (medio) y {(r[:, 1, 3] < r[:, 0, 3]).sum()} (bordes) de {len(r)}"}


def train(a):
    torch.manual_seed(0)
    rng = np.random.default_rng(0)
    dirs, val = (sorted(p.parent for p in Path(c).glob("*/base.npy")) for c in (a.cache, a.val))
    video = lambda ds: {d.name.split("_")[0] for d in ds}
    assert dirs and val and not video(dirs) & video(val), "faltan datos o hay vídeos repetidos entre los dos conjuntos"
    model = EscDepth(a.promptda_repo, a.ckpt, a.height, a.width)
    if a.resume:
        model.load_weights(torch.load(a.resume, map_location="cpu", weights_only=True)["ema"])
    new = [p for m in (model.detail1, model.detail2, model.merge2, model.merge1, model.head) for p in m.parameters()]
    ema = [p.detach().clone() for p in new]
    opt = torch.optim.AdamW(new, a.lr, weight_decay=0.01)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, a.steps, pct_start=max(0.05, 2 / a.steps))
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    log, t0, best = (out / "registro.jsonl").open("a"), time.time(), None

    def report(line):
        print(json.dumps(line, ensure_ascii=False), flush=True)
        log.write(json.dumps(line, ensure_ascii=False) + "\n"); log.flush()

    report({"fotos": len(dirs), "vídeos": len(video(dirs)), "fotos de validación": len(val)} | {k: v for k, v in vars(a).items() if k in ("lr", "steps", "pesos", "crop", "batch")})
    zero = torch.zeros(a.batch, 1, 192, 256)
    for step in range(1, a.steps + 1):
        rgb, f, gt, base, k, med = (torch.stack(t) for t in zip(*(load(dirs[rng.integers(len(dirs))], a.crop, rng) for _ in range(a.batch))))
        loss, parts = escdepth_loss(model.correct(rgb, f, base), med, gt, k, zero, zero, real=True, weights=a.pesos)
        opt.zero_grad(set_to_none=True)
        loss.backward()
        if torch.isfinite(torch.nn.utils.clip_grad_norm_(new, 1.0)):
            opt.step()
        sched.step()
        with torch.no_grad():
            for e, p in zip(ema, new):
                e.lerp_(p, 1 - min(0.998, (1 + step) / (10 + step)))
        if step % 100 == 0:
            report({"paso": step, "s": round(time.time() - t0)} | {n: round(v, 4) for n, v in parts.items()})
        if step % a.eval_every == 0 or step == a.steps:
            raw = [p.detach().clone() for p in new]
            with torch.no_grad():
                for p, e in zip(new, ema): p.copy_(e)
            r = evaluate(model, val)
            report({"paso": step, "s": round(time.time() - t0)} | r)
            if best is None or r["modelo"][0] < best:
                best = r["modelo"][0]
                torch.save({"ema": model.state_dict(), "step": step}, out / "mejor.pt")
            with torch.no_grad():
                for p, e in zip(new, raw): p.copy_(e)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("que", choices=["cache", "entrena", "evalua"])
    ap.add_argument("--promptda-repo", required=True); ap.add_argument("--ckpt", required=True); ap.add_argument("--cache", required=True)
    ap.add_argument("--height", type=int, default=756); ap.add_argument("--width", type=int, default=1008)
    ap.add_argument("--arkitscenes"); ap.add_argument("--split", default="Training"); ap.add_argument("--por-video", type=int, default=3)
    ap.add_argument("--parte", default="0/1", help="k/n: reparte la caché entre n procesos")
    ap.add_argument("--val"); ap.add_argument("--out", default="salida"); ap.add_argument("--resume", help="mejor.pt de otra ejecución")
    ap.add_argument("--steps", type=int, default=4000); ap.add_argument("--batch", type=int, default=8); ap.add_argument("--crop", type=int, default=256)
    ap.add_argument("--lr", type=float, default=1e-3); ap.add_argument("--eval-every", type=int, default=500)
    ap.add_argument("--pesos", type=json.loads, default={}, help='pesos de la pérdida: \'{"trim": 0}\' no descarta el 15 %% peor')
    a = ap.parse_args()
    if a.que == "evalua":
        m = EscDepth(a.promptda_repo, a.ckpt, a.height, a.width)
        m.load_weights(torch.load(a.resume, map_location="cpu", weights_only=True)["ema"])
        print(json.dumps(evaluate(m, sorted(p.parent for p in Path(a.cache).glob("*/base.npy"))), ensure_ascii=False))
    else:
        {"cache": cache, "entrena": train}[a.que](a)


if __name__ == "__main__":
    main()
