"""Pérdidas de EscDepth (docs/analisis/01 §11.2). Todo en log-profundidad: error relativo uniforme
entre un objeto a 30 cm y una pared a 4 m."""
import torch
import torch.nn.functional as F


def trimmed_l1(err, mask, trim):
    """L1 descartando la fracción `trim` de píxeles con más error (etiquetas reales defectuosas)."""
    if trim > 0 and mask.any():
        mask = mask & (err <= torch.quantile(err[mask][:: max(1, int(mask.sum()) // 100_000)].float(), 1 - trim))
    return (err * mask).sum() / mask.sum().clamp_min(1)


def gradient_loss(pred, gt, mask, scales=4):
    """Diferencia de gradientes en varias escalas: bordes en su sitio y superficies lisas."""
    total = pred.new_zeros(())
    for _ in range(scales):
        d = (pred - gt) * mask
        gx = (d[..., 1:] - d[..., :-1]).abs() * (mask[..., 1:] & mask[..., :-1])
        gy = (d[..., 1:, :] - d[..., :-1, :]).abs() * (mask[..., 1:, :] & mask[..., :-1, :])
        total = total + (gx.sum() + gy.sum()) / mask.sum().clamp_min(1)
        pred, gt, mask = pred[..., ::2, ::2], gt[..., ::2, ::2], mask[..., ::2, ::2]
    return total / scales


def depth_edges(gt, r=2):
    """Píxeles a menos de `r` de un salto de profundidad mayor del 5 % (los huecos no cuentan como salto)."""
    k = 2 * r + 1
    hi = F.max_pool2d(gt, k, 1, r)
    lo = -F.max_pool2d(torch.where(gt > 0, -gt, torch.full_like(gt, -1e6)), k, 1, r)
    return (gt > 0) & (hi - lo > 0.05 * gt)


def normals_from_depth(depth, k):
    """depth (B,1,H,W); k (B,4) = fx fy cx cy en píxeles. Normal hacia la cámara (OpenCV) y validez."""
    b, _, h, w = depth.shape
    v, u = torch.meshgrid(torch.arange(h, device=depth.device) + 0.5, torch.arange(w, device=depth.device) + 0.5, indexing="ij")
    fx, fy, cx, cy = (k[:, i].view(b, 1, 1) for i in range(4))
    d = depth[:, 0]
    p = torch.stack([(u - cx) / fx * d, (v - cy) / fy * d, d], 1)
    dx = p[:, :, 1:-1, 2:] - p[:, :, 1:-1, :-2]
    dy = p[:, :, 2:, 1:-1] - p[:, :, :-2, 1:-1]
    n = F.pad(F.normalize(torch.cross(dy, dx, dim=1), dim=1), (1, 1, 1, 1))
    c = d[:, 1:-1, 1:-1]
    flat = ((d[:, 1:-1, 2:] - d[:, 1:-1, :-2]).abs() < 0.05 * c) & ((d[:, 2:, 1:-1] - d[:, :-2, 1:-1]).abs() < 0.05 * c)
    return n, F.pad(flat & (c > 0), (1, 1, 1, 1))[:, None]


def escdepth_loss(out, log_med, gt, k, lidar, conf, real=False, weights=None):
    """gt (B,1,H,W) en metros, 0 = sin etiqueta. `real`: etiqueta de sensor o maestro (se recorta el
    15 % peor y no se exige el borde fino de los sintéticos)."""
    # El error típico es del 0,5 %: con peso 1 la profundidad era 10 veces menos que la confianza. "edge" es
    # cuánto más pesa un píxel de borde (son ~2 % de la imagen); solo con etiquetas sintéticas, exactas ahí.
    w = {"depth": 10.0, "grad": 10.0, "normal": 0.2, "normal_head": 0.1, "conf": 0.1, "prompt": 0.1, "edge": 10.0, "trim": 0.15} | (weights or {})
    pred, conf_logit, normal = out
    mask = gt > 0
    target = torch.log(gt.clamp_min(1e-3)) - log_med
    err = (pred - target).abs()
    focus = err if real else err * (1 + w.pop("edge") * depth_edges(gt))
    w.pop("edge", None)
    trim = w.pop("trim")
    parts = {"depth": trimmed_l1(focus, mask, trim if real else 0.0), "grad": gradient_loss(pred, target, mask)}
    gt_n, ok = normals_from_depth(gt, k)
    pr_n, _ = normals_from_depth(torch.exp((pred + log_med).clamp(-5, 5)), k)
    m = ok & mask
    cos = lambda a: ((1 - (a * gt_n).sum(1, keepdim=True)) * m).sum() / m.sum().clamp_min(1)
    parts["normal"] = cos(pr_n)
    parts["normal_head"] = cos(F.normalize(normal, dim=1, eps=1e-4))
    # Confianza calibrada (Pi3X): 1 = error nulo; un 2 % de error ya es ~0,37.
    good = torch.exp(-50 * err.detach())
    parts["conf"] = (F.binary_cross_entropy_with_logits(conf_logit, good, reduction="none") * mask).sum() / mask.sum().clamp_min(1)
    # No alejarse del LiDAR donde ARKit se fía de él.
    low = F.interpolate(pred, lidar.shape[-2:], mode="area")
    sure = (conf == 2) & (lidar > 0)
    parts["prompt"] = ((low - torch.log(lidar.clamp_min(1e-3)) + log_med).abs().clamp_max(0.05) * sure).sum() / sure.sum().clamp_min(1)
    return sum(w[n] * v for n, v in parts.items()), {n: float(v.detach()) for n, v in parts.items()}


def thin_parts(gt, fx, width=0.05):
    """Píxeles de piezas de menos de `width` metros con el fondo más de un 10 % más lejos, y la profundidad de ese
    fondo. Es un cierre morfológico con una ventana de `width` metros a la distancia de cada píxel."""
    def slide(x, k):
        return F.max_pool2d(F.max_pool2d(x, (k, 1), 1, (k // 2, 0)), (1, k), 1, (0, k // 2))
    need, back = width * fx / gt.clamp_min(0.1), gt.clone()
    sizes = [3, 5, 9, 15, 21, 31, 45, 63, 91, 127]
    for k, nxt in zip(sizes, sizes[1:] + [10**6]):
        m = (need >= k) & (need < nxt)
        if m.any():
            back = torch.where(m, -slide(-slide(gt, k), k), back)
    return (gt > 0) & (back > 1.1 * gt), back


@torch.no_grad()
def metrics(depth, gt, fx=None):
    """Con `fx` (píxeles) añade, en %, las piezas finas acertadas (error < 5 %) y las que ven el fondo; NaN si no hay."""
    m = gt > 0
    e = (depth - gt).abs()[m]
    edge = (depth - gt).abs()[depth_edges(gt)]
    r = {"mae_mm": 1e3 * float(e.mean()), "mediana_mm": 1e3 * float(e.median()),
            "p95_mm": 1e3 * float(torch.quantile(e[:: max(1, len(e) // 100_000)], 0.95)),
            "borde_mm": 1e3 * float(edge.mean()) if len(edge) else 0.0, "absrel_%": 100 * float((e / gt[m]).mean())}
    if fx is not None:
        thin, back = thin_parts(gt, fx)
        ok = lambda ref: 100 * float(((depth - ref).abs() < 0.05 * ref)[thin].float().mean()) if thin.sum() > 100 else float("nan")
        r |= {"finas_ok_%": ok(gt), "finas_fondo_%": ok(back)}
    return r
