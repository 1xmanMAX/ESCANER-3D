"""EscDepth: profundidad métrica de alta resolución a partir de foto + LiDAR + escaneo ya fusionado.

Parte de PromptDA-S (Apache-2.0) y cambia lo que el análisis señaló (docs/analisis/00_SINTESIS.md §3.1):
- Prompt de 5 canales: LiDAR, confianza, máscara, TSDF proyectado y su máscara (antes solo LiDAR).
- Conserva entera la red de PromptDA (ViT a resolución completa, cabeza y normalización), que ya sabe poner
  los bordes, y corrige su nivel de profundidad con el sensor (combine_log).
- Salida = esa combinación + una corrección en log-profundidad que empieza en cero: sin entrenar ya da el
  resultado de combinar.py, y el entrenamiento solo puede partir de ahí.
- Confianza calibrada (peso para el TSDF) y normales (guía para los splats).

Formas fijas y solo operaciones que admite el Neural Engine."""
import sys
from pathlib import Path

import torch
import torch.nn as nn
import torch.nn.functional as F

PATCH = 14
PROMPT_CHANNELS = 5


def make_prompt(lidar, conf, tsdf):
    """Entradas crudas (B,1,192,256) → (prompt de 5 canales, log de la mediana (B,1,1,1)).
    En el iPhone lo hace Rust; aquí en torch para entrenar. 0 = sin dato en lidar y tsdf."""
    b = lidar.shape[0]
    valid, seen = lidar > 0, tsdf > 0
    any_depth = torch.where(valid, lidar, tsdf)
    med = torch.stack([d[d > 0].median() if (d > 0).any() else d.new_tensor(1.0) for d in any_depth]).view(b, 1, 1, 1)
    rel = lambda d, m: torch.where(m, torch.log(d.clamp_min(1e-3) / med), torch.zeros_like(d))
    lid = fill_holes(rel(any_depth, any_depth > 0), any_depth > 0)
    return torch.cat([lid, conf.float() / 2, valid.float(), rel(tsdf, seen), seen.float()], 1), med.log()


def fill_holes(x, valid):
    """Relleno por difusión: aproxima el vecino válido más cercano que usa la app."""
    w = valid.float()
    x = x * w
    out, done = x, w
    for k in (3, 7, 15, 31, 63, 127):
        num, den = F.avg_pool2d(x, k, 1, k // 2), F.avg_pool2d(w, k, 1, k // 2)
        new = (den > 1e-6).float() * (1 - (done > 0).float())
        out = out + new * num / den.clamp_min(1e-6)
        done = done + new
    return out


def conv(i, o, k=3, s=1):
    return nn.Conv2d(i, o, k, s, k // 2)


def _blur(x, s):
    r = int(3 * s)
    k = torch.exp(-torch.arange(-r, r + 1, device=x.device).float() ** 2 / (2 * s * s))
    k = (k / k.sum()).to(x.dtype)
    return F.conv2d(F.conv2d(x, k.view(1, 1, 1, -1), padding=(0, r)), k.view(1, 1, -1, 1), padding=(r, 0))


def combine_log(d, ref, ok, sigma=6.0, t=0.03):
    """Bordes de la red y nivel de profundidad del sensor, todo en log-profundidad: d (B,1,H,W) de la red;
    ref (B,1,192,256) medida y ok su validez. Corrige la baja frecuencia y nada cerca de los bordes.
    Sin interpolación "area": con un factor no entero no existe en Core ML."""
    n = max(1, d.shape[-2] // ref.shape[-2])
    low = F.interpolate(F.avg_pool2d(d, n), ref.shape[-2:], mode="bilinear", align_corners=False)
    err = ref - low
    jump = F.max_pool2d(low, 5, 1, 2) + F.max_pool2d(-low, 5, 1, 2)
    w = ok * (jump < 0.05).to(d.dtype) * (err.abs() < 4 * t).to(d.dtype) / (1 + (err / t) ** 2)
    den = _blur(w, sigma)
    fix = _blur(err * w, sigma) / den.clamp_min(1e-3) * (den > 1e-3).to(d.dtype)
    return d + F.interpolate(fix, d.shape[-2:], mode="bilinear", align_corners=False)


class EscDepth(nn.Module):
    def __init__(self, promptda_repo: str, ckpt: str | None = None, height=756, width=1008, encoder="vits"):
        super().__init__()
        assert height % (2 * PATCH) == 0 and width % (2 * PATCH) == 0
        sys.path.insert(0, str(promptda_repo))
        from promptda.promptda import PromptDA  # noqa: PLC0415

        base = PromptDA(encoder=encoder, ckpt_path=ckpt or "sin_pesos")
        self.vit, self.dpt = base.pretrained, base.depth_head
        self.layer_idxs, feats = base.model_config["layer_idxs"], base.model_config["features"]
        self.h, self.w = height, width
        self.ph, self.pw = height // PATCH, width // PATCH
        self.register_buffer("mean", torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1))

        # Embedding posicional a la resolución fija (sin interpolación bicúbica dentro del grafo).
        self._interp_pos = self.vit.interpolate_pos_encoding
        self.register_buffer("pos_embed_fixed", self._pos_embed())
        self.vit.interpolate_pos_encoding = lambda x, w, h: self.pos_embed_fixed

        # Ampliar la entrada del prompt de 1 a 5 canales: los nuevos empiezan a cero.
        for r in (self.dpt.scratch.refinenet1, self.dpt.scratch.refinenet2, self.dpt.scratch.refinenet3, self.dpt.scratch.refinenet4):
            old = r.resConfUnit_depth[0]
            new = conv(PROMPT_CHANNELS, old.out_channels)
            with torch.no_grad():
                new.weight.zero_()
                new.weight[:, :1] = old.weight
                new.bias.copy_(old.bias)
            r.resConfUnit_depth[0] = new

        self.detail1 = nn.Sequential(conv(3, 16), nn.ReLU(), conv(16, 16), nn.ReLU())
        self.detail2 = nn.Sequential(conv(16, 32, s=2), nn.ReLU(), conv(32, 32), nn.ReLU())
        self.merge2 = nn.Sequential(conv(feats // 2 + 32 + 1, 32), nn.ReLU(), conv(32, 32), nn.ReLU())
        self.merge1 = nn.Sequential(conv(32 + 16 + 1, 24), nn.ReLU(), conv(24, 24), nn.ReLU())
        self.head = nn.Conv2d(24, 5, 1)  # corrección de log-profundidad, confianza, normal xyz
        nn.init.zeros_(self.head.weight)
        nn.init.zeros_(self.head.bias)
        # Confianza inicial alta y normal inicial mirando a la cámara.
        self.head.bias.data[1], self.head.bias.data[4] = 1.0, -1.0

    @torch.no_grad()
    def _pos_embed(self):
        dummy = torch.zeros(1, 1 + self.ph * self.pw, self.vit.pos_embed.shape[-1], device=self.vit.pos_embed.device)
        return self._interp_pos(dummy, self.h, self.w).clone()

    def load_weights(self, sd):
        """Carga unos pesos entrenados a cualquier resolución: el embedding posicional se recalcula con ellos."""
        r = self.load_state_dict({k: v for k, v in sd.items() if k != "pos_embed_fixed"}, strict=False)
        assert set(r.missing_keys) <= {"pos_embed_fixed"} and not r.unexpected_keys, r
        self.pos_embed_fixed.copy_(self._pos_embed())

    def forward(self, image, prompt):
        """image (B,3,H,W) en [0,1]; prompt de make_prompt.
        Devuelve log-profundidad relativa a la mediana, logit de confianza y normal sin normalizar."""
        f, base = self.base(image, prompt)
        return self.correct(image, f, base)

    def base(self, image, prompt):
        """Rasgos de PromptDA a media resolución (B,32,H/2,W/2) y su log-profundidad ya combinada con el sensor."""
        x = (image - self.mean) / self.std
        f = self.vit.get_intermediate_layers(x, self.layer_idxs, return_class_token=True)
        # PromptDA tal cual: LiDAR normalizado entre su mínimo y su máximo (da igual la escala).
        lid = torch.exp(prompt[:, :1])
        lo, hi = lid.amin((2, 3), keepdim=True), lid.amax((2, 3), keepdim=True)
        span = (hi - lo).clamp_min(1e-2)
        f = self._dpt(f, torch.cat([(lid - lo) / span, prompt[:, 1:]], 1))
        near = F.interpolate(f, (self.h, self.w), mode="bilinear", align_corners=True)
        net = torch.log((self.dpt.scratch.output_conv2(near) * span + lo).clamp_min(1e-3))
        # Nivel del sensor: TSDF donde ya hay escaneo y, si no, LiDAR de confianza alta.
        seen = prompt[:, 4:5]
        ref = prompt[:, :1] * (1 - seen) + prompt[:, 3:4] * seen
        sure = torch.maximum(seen, prompt[:, 2:3] * (prompt[:, 1:2] > 0.75).to(seen.dtype))
        f = F.interpolate(f, (self.h // 2, self.w // 2), mode="bilinear", align_corners=False)
        return f, combine_log(net, ref, sure)

    def correct(self, image, f, base):
        """Lo que se entrena desde cero: una corrección que empieza en cero. Solo convoluciones, así que admite
        recortes (de esquina y lados pares) de las salidas de `base`."""
        d1 = self.detail1((image - self.mean) / self.std)
        d2 = self.detail2(d1)
        f = self.merge2(torch.cat([f, d2, F.avg_pool2d(base, 2)], 1))
        f = F.interpolate(f, scale_factor=2.0, mode="bilinear", align_corners=False)
        out = self.head(self.merge1(torch.cat([f, d1, base], 1)))
        return base + out[:, :1], out[:, 1:2], out[:, 2:5]

    def _dpt(self, feats, prompt):
        s, maps = self.dpt.scratch, []
        for i, (tokens, _) in enumerate(feats):
            t = tokens.permute(0, 2, 1).reshape(tokens.shape[0], tokens.shape[-1], self.ph, self.pw)
            maps.append(self.dpt.resize_layers[i](self.dpt.projects[i](t)))
        r = [s.layer1_rn(maps[0]), s.layer2_rn(maps[1]), s.layer3_rn(maps[2]), s.layer4_rn(maps[3])]
        p = s.refinenet4(r[3], size=r[2].shape[2:], prompt_depth=prompt)
        p = s.refinenet3(p, r[2], size=r[1].shape[2:], prompt_depth=prompt)
        p = s.refinenet2(p, r[1], size=r[0].shape[2:], prompt_depth=prompt)
        p = s.refinenet1(p, r[0], prompt_depth=prompt)
        return s.output_conv1(p)

    def param_groups(self, lr_encoder, lr_rest, lr_new):
        """Tres ritmos: ViT preentrenado, decoder de PromptDA y capas nuevas (parten de cero)."""
        enc, new = list(self.vit.parameters()), []
        for m in (self.detail1, self.detail2, self.merge2, self.merge1, self.head):
            new += list(m.parameters())
        ids = {id(p) for p in enc + new}
        rest = [p for p in self.parameters() if id(p) not in ids]
        return [{"params": enc, "lr": lr_encoder}, {"params": rest, "lr": lr_rest}, {"params": new, "lr": lr_new}]
