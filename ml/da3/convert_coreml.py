"""Convierte Depth Anything 3 (https://github.com/ByteDance-Seed/Depth-Anything-3, código Apache-2.0) a Core ML para grupos de N fotos con poses.

Entradas: `images` (N,3,H,W), RGB en [0,1]; `poses` (N,9), lo que da `codifica`: traslación, cuaternión xyzw y campos de visión de cada foto respecto a la
primera, con la distancia mediana entre cámaras puesta a 1. Salidas: `depth` y `confidence` (N,H,W) y `cameras` (N,9), en la escala de la red: el factor a metros
sale de encajar los centros de `cameras` con los de las poses de entrada.

Cambios frente al original (la salida se compara en `verifica`): tamaños fijos; posiciones y RoPE calculados de antemano; atención por trozos y centrada, como en
ml/promptda, para no crear matrices de 16 × 7784 × 7784 y poder ir en fp16; sin la cabeza de rayos, que no se usa.
  python convert_coreml.py --codigo depth-anything-3/src --pesos DA3-BASE/model.safetensors --modelo da3-base --out DA3_B_8x378x504.mlpackage
Licencias de los pesos: SMALL y BASE, Apache-2.0. LARGE-1.1: el repositorio dice CC BY-NC 4.0 y su ficha Apache-2.0; se trata como no comercial."""
import argparse, sys, time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn


def gira(x, cos, sin):
    a, b, c, d = x.chunk(4, -1)
    return x * cos + torch.cat((-b, a, -d, c), -1) * sin


def atencion(att, trozo):
    def f(x, tab):
        b, n, c = x.shape; h = att.num_heads; q, k, v = (t.reshape(b, n, h, c // h).transpose(1, 2) for t in att.qkv(x).chunk(3, -1))
        q, k = att.q_norm(q), att.k_norm(k)
        if tab is not None: q, k = gira(q, *tab), gira(k, *tab)
        m = v.mean(2, keepdim=True); k, v = (k - k.mean(2, keepdim=True)).transpose(-2, -1), v - m
        o = torch.cat([((q[:, :, i:i + trozo] * att.scale) @ k).softmax(-1) @ v for i in range(0, n, trozo)], 2) + m
        return att.proj(o.transpose(1, 2).reshape(b, n, c))
    return f


class DA3(nn.Module):
    def __init__(s, net, n, h, w, trozo):
        super().__init__(); s.net, s.n, s.h, s.w = net, n, h, w; v = s.vit = net.backbone.pretrained; s.capas = list(net.backbone.out_layers); s.tab = {}
        ph, pw = h // 14, w // 14; cero = torch.zeros(1, 1 + ph * pw, v.embed_dim); s.register_buffer("pos", v.interpolate_pos_encoding(cero, h, w).detach().clone())
        assert v.register_tokens is None and v.patch_start_idx == 1
        d = v.embed_dim // v.blocks[0].attn.num_heads // 2; r = v.rope; inv = 1 / r.base_frequency ** (torch.arange(0, d, 2).float() / d)
        yx = torch.cartesian_prod(torch.arange(ph), torch.arange(pw)) + 1; sin0 = lambda p: torch.cat([torch.zeros(1, 2), p.float()])
        def tabla(p): a = [torch.cat([p[:, i:i + 1] * inv] * 2, -1) for i in (0, 1)]; a = torch.cat(a, -1)[None, None]; return a.cos(), a.sin()
        for nombre, p in (("l", sin0(yx)), ("g", sin0(torch.ones_like(yx)).repeat(n, 1))):
            for q, t in zip("cs", tabla(p)): s.register_buffer(f"{nombre}{q}", t)
        for i, b in enumerate(v.blocks): b.f = atencion(b.attn, trozo)
        s.register_buffer("cls", v.cls_token.detach().clone().expand(n, -1, -1).clone())
        for b in net.cam_enc.trunk: b.f = atencion(b.attn, trozo)
        hd = net.head; s.cab = hd; hd._add_pos_embed = s.uv; s.uvs = {}

    def uv(s, x, W, H, ratio=0.1):
        k = tuple(int(q) for q in x.shape[1:])
        if k not in s.uvs:
            from depth_anything_3.model.utils.head_utils import create_uv_grid, position_grid_to_embed
            with torch.no_grad(): s.uvs[k] = (position_grid_to_embed(create_uv_grid(k[2], k[1], aspect_ratio=W / H, dtype=torch.float32, device="cpu"), k[0]) * ratio).permute(2, 0, 1)[None].float().clone()
        return x + s.uvs[k]

    @staticmethod
    def bloque(b, x, tab=None):
        x = x + b.ls1(b.f(b.norm1(x), tab)); return x + b.ls2(b.mlp(b.norm2(x)))

    def forward(s, images, poses):
        v, net = s.vit, s.net; x = (images - images.new_tensor([.485, .456, .406]).view(1, 3, 1, 1)) / images.new_tensor([.229, .224, .225]).view(1, 3, 1, 1)
        x = torch.cat((s.cls, v.patch_embed(x)), 1) + s.pos; t = net.cam_enc.token_norm(net.cam_enc.pose_branch(poses))[None]
        for b in net.cam_enc.trunk: t = s.bloque(b, t)
        cam = net.cam_enc.trunk_norm(t)[0][:, None]; n, l, c = x.shape; fs, loc = [], x
        for i, b in enumerate(v.blocks):
            rope = i >= v.rope_start
            if i == v.alt_start: x = torch.cat((cam, x[:, 1:]), 1)
            if i >= v.alt_start and i % 2 == 1: x = s.bloque(b, x.reshape(1, n * l, c), (s.gc, s.gs) if rope else None).reshape(n, l, c)
            else: x = loc = s.bloque(b, x, (s.lc, s.ls) if rope else None)
            if i in s.capas: fs.append((torch.cat((loc, v.norm(x)), -1)[:, 1:], torch.cat((loc, x), -1)[:, 0]))
        hd = s.cab; r = []
        for j in range(4):
            y = hd.norm(fs[j][0]).permute(0, 2, 1).reshape(n, 2 * c, s.h // 14, s.w // 14); r.append(hd.resize_layers[j](s.uv(hd.projects[j](y), s.w, s.h)))
        q = hd.scratch; a, b, c_, d = q.layer1_rn(r[0]), q.layer2_rn(r[1]), q.layer3_rn(r[2]), q.layer4_rn(r[3]); tam = lambda z: tuple(int(k) for k in z.shape[2:])
        o = q.refinenet4(d, size=tam(c_)); o = q.refinenet3(o, c_, size=tam(b)); o = q.refinenet2(o, b, size=tam(a)); o = q.output_conv1(q.refinenet1(o, a))
        o = nn.functional.interpolate(o, (s.h, s.w), mode="bilinear", align_corners=True); o = q.output_conv2(s.uv(o, s.w, s.h))
        cd = net.cam_dec; z = cd.backbone(fs[-1][1])
        return o[:, 0].clamp(max=10).exp(), 1 + o[:, 1].clamp(max=10).exp(), torch.cat((cd.fc_t(z), cd.fc_qvec(z), cd.fc_fov(z)), -1)


def codifica(T, K, h, w):
    """Poses cámara→mundo (N,4,4) y K en píxeles de H×W → entrada `poses`. Igual que _normalize_extrinsics y extri_intri_to_pose_encoding."""
    from scipy.spatial.transform import Rotation
    R = np.linalg.inv(T[0]) @ T; d = max(np.median(np.linalg.norm(R[:, :3, 3], axis=1)), 0.1); K = np.broadcast_to(K, (len(T), 3, 3))
    q = Rotation.from_matrix(R[:, :3, :3]).as_quat(); q = np.where(q[:, 3:] < 0, -q, q); return np.c_[R[:, :3, 3] / d, q, 2 * np.arctan(h / 2 / K[:, 1, 1]), 2 * np.arctan(w / 2 / K[:, 0, 0])].astype(np.float32)


def verifica(m, net, n, h, w):
    """Con fotos al azar suaves y cámaras en arco: diferencia con el original."""
    from depth_anything_3.utils.geometry import affine_inverse
    torch.manual_seed(0); x = nn.functional.interpolate(torch.rand(n, 3, h // 28, w // 28), (h, w), mode="bicubic").clamp(0, 1); T = np.tile(np.eye(4), (n, 1, 1))
    for i, a in enumerate(np.linspace(-.3, .3, n)): T[i, :3, :3] = [[np.cos(a), 0, -np.sin(a)], [0, 1, 0], [np.sin(a), 0, np.cos(a)]]; T[i, :3, 3] = [np.sin(a), 0, 1 - np.cos(a)]
    K = np.array([[w * .755, 0, w / 2], [0, w * .755, h / 2], [0, 0, 1]]); p = torch.from_numpy(codifica(T, K, h, w)); R = np.linalg.inv(T[0]) @ T; R[:, :3, 3] /= max(np.median(np.linalg.norm(R[:, :3, 3], axis=1)), .1)
    nor = (x - torch.tensor([.485, .456, .406]).view(1, 3, 1, 1)) / torch.tensor([.229, .224, .225]).view(1, 3, 1, 1)
    with torch.no_grad():
        o = net(nor[None], torch.tensor(np.linalg.inv(R)[None], dtype=torch.float32), torch.tensor(np.repeat(K[None], n, 0)[None], dtype=torch.float32)); d0, c0 = o["depth"][0], o["depth_conf"][0]
    return x, p, d0, c0


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--codigo", required=True); ap.add_argument("--pesos", required=True); ap.add_argument("--modelo", default="da3-base"); ap.add_argument("--out", required=True)
    ap.add_argument("--fotos", type=int, default=8); ap.add_argument("--alto", type=int, default=378); ap.add_argument("--ancho", type=int, default=504); ap.add_argument("--trozo", type=int, default=512); ap.add_argument("--solo-verificar", action="store_true"); a = ap.parse_args()
    sys.path.insert(0, a.codigo)
    from depth_anything_3.cfg import create_object, load_config
    from depth_anything_3.registry import MODEL_REGISTRY
    from safetensors.torch import load_file
    net = create_object(load_config(MODEL_REGISTRY[a.modelo])).eval(); W = {k.removeprefix("model."): t for k, t in load_file(a.pesos).items()}; f = [k for k in net.load_state_dict(W, strict=False).missing_keys if "output_conv2_aux" not in k]; assert not f, f[:5]
    x, p, d0, c0 = verifica(None, net, a.fotos, a.alto, a.ancho); m = DA3(net, a.fotos, a.alto, a.ancho, a.trozo).eval()
    with torch.no_grad(): d, c, _ = m(x, p)
    e = (d / d0 - 1).abs(); print(f"frente al original: profundidad {100 * e.mean():.4f} % de media, {100 * e.max():.3f} % máximo; confianza {(c / c0 - 1).abs().max():.4f}", flush=True); assert e.mean() < 1e-3
    if a.solo_verificar: sys.exit()
    import coremltools as ct
    t = time.time()
    with torch.no_grad(): tr = torch.jit.trace(m, (x, p), check_trace=False)
    ml = ct.convert(tr, inputs=[ct.TensorType("images", x.shape), ct.TensorType("poses", p.shape)], outputs=[ct.TensorType(n) for n in ("depth", "confidence", "cameras")], convert_to="mlprogram", minimum_deployment_target=ct.target.iOS18, compute_precision=ct.precision.FLOAT16, skip_model_load=True)
    ml.author, ml.license = "ByteDance (Depth Anything 3); conversión de ESCANER-3D", "Código Apache-2.0; pesos según el modelo"; ml.save(a.out)
    mb = sum(q.stat().st_size for q in Path(a.out).rglob("*") if q.is_file()) / 1e6; print(f"{a.out}: {mb:.0f} MB, {time.time() - t:.0f} s")
