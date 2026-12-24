"""EscDepth: profundidad métrica de alta resolución a partir de foto + LiDAR + escaneo ya fusionado.

Parte de PromptDA-S (Apache-2.0) y cambia lo que el análisis señaló (docs/analisis/00_SINTESIS.md §3.1):
- Prompt de 5 canales: LiDAR, confianza, máscara, TSDF proyectado y su máscara (antes solo LiDAR).
- ViT a media resolución + rama convolucional ligera a resolución completa para los bordes: la
  atención cuesta ~16 veces menos que en PromptDA a 756×1008.
- Salida = LiDAR ampliado + corrección en log-profundidad: empieza igual que el LiDAR, puede salir de
  su rango y no depende del mínimo y máximo del fotograma.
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
    lid = fill_holes(rel(lidar, valid), valid)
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
        self.ph, self.pw = height // 2 // PATCH, width // 2 // PATCH
        self.register_buffer("mean", torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1))

        # Embedding posicional a la resolución fija (sin interpolación bicúbica dentro del grafo).
        with torch.no_grad():
            dummy = torch.zeros(1, 1 + self.ph * self.pw, self.vit.pos_embed.shape[-1])
            pe = self.vit.interpolate_pos_encoding(dummy, height // 2, width // 2).clone()
        self.register_buffer("pos_embed_fixed", pe)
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
        del self.dpt.scratch.output_conv2

        self.detail1 = nn.Sequential(conv(3, 16), nn.ReLU(), conv(16, 16), nn.ReLU())
        self.detail2 = nn.Sequential(conv(16, 32, s=2), nn.ReLU(), conv(32, 32), nn.ReLU())
        self.merge2 = nn.Sequential(conv(feats // 2 + 32 + 1, 32), nn.ReLU(), conv(32, 32), nn.ReLU())
        self.merge1 = nn.Sequential(conv(32 + 16 + 1, 24), nn.ReLU(), conv(24, 24), nn.ReLU())
        self.head = nn.Conv2d(24, 5, 1)  # corrección de log-profundidad, confianza, normal xyz
        nn.init.zeros_(self.head.weight)
        nn.init.zeros_(self.head.bias)
        # Confianza inicial alta y normal inicial mirando a la cámara.
        self.head.bias.data[1], self.head.bias.data[4] = 1.0, -1.0

    def forward(self, image, prompt):
        """image (B,3,H,W) en [0,1]; prompt de make_prompt.
        Devuelve log-profundidad relativa a la mediana, logit de confianza y normal sin normalizar."""
        x = (image - self.mean) / self.std
        half = F.interpolate(x, (self.h // 2, self.w // 2), mode="bilinear", align_corners=False)
        f = self.vit.get_intermediate_layers(half, self.layer_idxs, return_class_token=True)
        f = self._dpt(f, prompt)
        # Base: LiDAR ampliado, prefiriendo el TSDF donde ya hay escaneo.
        base = prompt[:, :1] * (1 - prompt[:, 4:5]) + prompt[:, 3:4] * prompt[:, 4:5]
        b2 = F.interpolate(base, (self.h // 2, self.w // 2), mode="bilinear", align_corners=False)
        b1 = F.interpolate(base, (self.h, self.w), mode="bilinear", align_corners=False)
        d1 = self.detail1(x)
        d2 = self.detail2(d1)
        f = F.interpolate(f, (self.h // 2, self.w // 2), mode="bilinear", align_corners=False)
        f = self.merge2(torch.cat([f, d2, b2], 1))
        f = F.interpolate(f, (self.h, self.w), mode="bilinear", align_corners=False)
        out = self.head(self.merge1(torch.cat([f, d1, b1], 1)))
        return b1 + out[:, :1], out[:, 1:2], out[:, 2:5]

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
