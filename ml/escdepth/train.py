"""Entrenamiento de EscDepth.

Etapas (docs/analisis/01 §11.4):
  1. Adaptación:  --hypersim … --steps 10000 --lr-encoder 0      (cabezas y canales nuevos)
  2. Mezcla:      --hypersim … --arkitscenes … --steps 150000 --resume etapa1.pt
  3. Afinado:     igual con --capturas … y --steps 20000 --lr-encoder 1e-6 --lr 1e-5
Comprobación sin datos ni GPU: python train.py --procedural --height 252 --width 336 --steps 300

Una GPU de 24 GB con lote 8 a 756×1008 en precisión mixta es el punto de partida razonable."""
import argparse
import copy
import json
import math
import time
from pathlib import Path

import torch
from torch.utils.data import ConcatDataset, DataLoader, Subset, WeightedRandomSampler

from data import ARKitScenes, Capturas, Hypersim, ProceduralRooms
from losses import escdepth_loss, metrics
from model import EscDepth, make_prompt


def predict(model, b, tsdf=True):
    prompt, log_med = make_prompt(b["lidar"], b["conf"], b["tsdf"] if tsdf else torch.zeros_like(b["tsdf"]))
    return model(b["image"], prompt), log_med


@torch.no_grad()
def evaluate(model, loader, device, tsdf=True):
    """Compara con lo que habría sin red: el LiDAR ampliado."""
    import torch.nn.functional as F
    model.eval()
    acc = {}
    for b in loader:
        b = {k: v.to(device) if torch.is_tensor(v) else v for k, v in b.items()}
        (d, _, _), med = predict(model, b, tsdf)
        base = F.interpolate(b["lidar"], d.shape[-2:], mode="bilinear", align_corners=False)
        for name, x in (("modelo", torch.exp(d.float() + med)), ("lidar", base)):
            for k, v in metrics(x, b["gt"], float(b["k"][0, 0])).items():
                acc.setdefault(f"{name}/{k}", []).append(v)
    model.train()
    mean = lambda v: round(sum(v) / len(v), 3) if v else None
    return {k: mean([x for x in v if x == x]) for k, v in acc.items()}  # sin los NaN: fotos sin piezas finas


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--promptda-repo", required=True)
    ap.add_argument("--ckpt", help="pesos de PromptDA-S de partida")
    ap.add_argument("--resume")
    ap.add_argument("--hypersim"); ap.add_argument("--arkitscenes"); ap.add_argument("--capturas"); ap.add_argument("--procedural", action="store_true")
    ap.add_argument("--height", type=int, default=756); ap.add_argument("--width", type=int, default=1008)
    ap.add_argument("--steps", type=int, default=150_000); ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--lr", type=float, default=5e-5); ap.add_argument("--lr-encoder", type=float, default=5e-6)
    ap.add_argument("--lr-nuevas", type=float, default=5e-4, help="capas que parten de cero")
    ap.add_argument("--sobreajustar", type=int, default=0, metavar="N",
                    help="entrena y evalúa con las mismas N habitaciones: si el error no se desploma, hay un fallo")
    ap.add_argument("--workers", type=int, default=8); ap.add_argument("--eval-every", type=int, default=2000)
    ap.add_argument("--eval-batches", type=int, default=50); ap.add_argument("--out", default="salida")
    ap.add_argument("--sin-tsdf", action="store_true", help="en ARKitScenes el TSDF se fabrica desde el láser: así no se cuela la etiqueta")
    ap.add_argument("--pesos", type=json.loads, default={}, help='cambia pesos de la pérdida: \'{"depth": 10}\'')
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    torch.manual_seed(0)

    # Mezcla equilibrada entre fuentes, sea cual sea su tamaño.
    sets = []
    if a.hypersim: sets.append(Hypersim(a.hypersim, a.height, a.width))
    if a.arkitscenes: sets.append(ARKitScenes(a.arkitscenes, a.height, a.width))
    if a.capturas: sets.append(Capturas(a.capturas, a.height, a.width))
    if a.procedural: sets.append(ProceduralRooms(a.steps * a.batch, a.height, a.width))
    if a.sobreajustar: sets.append(ProceduralRooms(a.sobreajustar, a.height, a.width, train=False))
    assert sets, "indica al menos una fuente de datos"
    weights = torch.cat([torch.full((len(s),), 1 / len(s), dtype=torch.double) for s in sets])
    val = ARKitScenes(a.arkitscenes, a.height, a.width, "Validation") if a.arkitscenes else ProceduralRooms(200, a.height, a.width, seed=999, train=False)

    if a.sobreajustar: val = sets[-1]

    model = EscDepth(a.promptda_repo, a.ckpt, a.height, a.width).to(device).train()
    if a.lr_encoder == 0:
        model.vit.requires_grad_(False)  # sin gradientes que no se van a usar: cada paso cuesta mucho menos
    opt = torch.optim.AdamW(model.param_groups(a.lr_encoder, a.lr, a.lr_nuevas), weight_decay=0.01)
    base_lr = [g["lr"] for g in opt.param_groups]
    ema, step = copy.deepcopy(model).eval(), 0
    if a.resume:
        c = torch.load(a.resume, map_location=device, weights_only=True)
        for m, key in ((model, "model"), (ema, "ema")):
            m.load_weights(c[key])
        if c.get("steps") == a.steps:
            opt.load_state_dict(c["opt"]); step = c["step"]
            torch.manual_seed(step)  # que no repita los mismos ejemplos del principio

    sampler = WeightedRandomSampler(weights, (a.steps - step) * a.batch)
    loader = DataLoader(ConcatDataset(sets), a.batch, sampler=sampler, num_workers=a.workers, drop_last=True, pin_memory=device == "cuda")
    # Repartidas por todo el conjunto: ARKitScenes va ordenado y las primeras son de muy pocos vídeos.
    val = Subset(val, sorted({round(i * (len(val) - 1) / max(1, a.eval_batches - 1)) for i in range(a.eval_batches)}))
    val_loader = DataLoader(val, 1, num_workers=min(2, a.workers))
    log, t0 = (out / "registro.jsonl").open("a"), time.time()

    def report(extra):
        line = {"paso": step, "s": round(time.time() - t0)} | extra
        print(json.dumps(line, ensure_ascii=False), flush=True)
        log.write(json.dumps(line, ensure_ascii=False) + "\n"); log.flush()

    report(evaluate(ema, val_loader, device, not a.sin_tsdf))
    for b in loader:
        warm = min(1.0, (step + 1) / min(1000, a.steps // 10 + 1))
        f = warm * (0.05 + 0.95 * 0.5 * (1 + math.cos(math.pi * step / a.steps)))
        for g, lr in zip(opt.param_groups, base_lr):
            g["lr"] = lr * f
        b = {k: v.to(device, non_blocking=True) if torch.is_tensor(v) else v for k, v in b.items()}
        with torch.autocast(device, dtype=torch.bfloat16, enabled=device == "cuda"):
            pred, med = predict(model, b, not a.sin_tsdf)
        pred = tuple(p.float() for p in pred)
        # Un lote puede mezclar etiquetas reales y sintéticas: cada parte con sus reglas.
        loss, parts, real = 0, {}, b["real"].bool()
        for flag in (False, True):
            m = real == flag
            if m.any():
                l, parts = escdepth_loss(tuple(p[m] for p in pred), med[m], b["gt"][m], b["k"][m], b["lidar"][m], b["conf"][m], real=flag, weights=a.pesos)
                loss = loss + l * m.float().mean()
        opt.zero_grad(set_to_none=True)
        loss.backward()
        norm = torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
        if torch.isfinite(norm):
            opt.step()
        step += 1
        decay = min(0.999, (1 + step) / (10 + step))
        with torch.no_grad():
            for e, p in zip(ema.parameters(), model.parameters()):
                e.lerp_(p, 1 - decay)
        if step % 50 == 0:
            report({"perdida": round(float(loss), 4)} | {k: round(v, 4) for k, v in parts.items()})
        if step % a.eval_every == 0 or step == a.steps:
            report(evaluate(ema, val_loader, device, not a.sin_tsdf))
            torch.save({"model": model.state_dict(), "ema": ema.state_dict(), "opt": opt.state_dict(), "step": step, "steps": a.steps}, out / "ultimo.tmp")
            (out / "ultimo.tmp").replace(out / "ultimo.pt")  # si se corta a medias, queda el anterior


if __name__ == "__main__":
    main()
