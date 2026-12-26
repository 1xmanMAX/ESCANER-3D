"""Convierte Depth Anything 3 (arXiv 2511.10647; código Apache-2.0) a Core ML, en tres modelos para que quepa en un iPhone.

  python convert_coreml.py --codigo Depth-Anything-3/src --pesos DA3-BASE --nombre da3-base --vistas 4 8 --out carpeta [--bits 8]

Licencia de los pesos: SMALL y BASE, Apache-2.0. LARGE, CC BY-NC 4.0 (no comercial). LARGE-1.1, la ficha de Hugging Face dice Apache-2.0 y el
README del proyecto, CC BY-NC 4.0: sin aclarar, no publicarla en la app.

1. Fotos:  una foto → sus vectores (bloques que solo miran dentro de cada foto). Se hace una vez por foto y vale para todas las ventanas.
2. VistasN: vectores de N fotos y sus poses → rasgos de cuatro niveles y la pose que entiende la red (para pasar la profundidad a metros).
3. Cabeza: rasgos de una foto → profundidad y confianza.

Cada modelo lleva dos funciones con los mismos pesos: «apaisada» (504×378) y «vertical» (378×504). La red quiere las fotos derechas, y con el aparato en
vertical la del sensor sale tumbada. Se elige con MLModelConfiguration.functionName; por defecto, «apaisada».

Cambios respecto al original, comprobados en `comprueba()`: tamaño fijo, posiciones precalculadas, sin tensores de 5 dimensiones, sin la rama
de rayos, y atención por trozos y centrada, como en ml/promptda (matrices más pequeñas y menos error en fp16)."""
import argparse, copy, sys, time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

P = 14
MEDIA, DESV = (0.485, 0.456, 0.406), (0.229, 0.224, 0.225)


def carga(codigo, pesos, nombre):
    if not hasattr(torch.jit, "script"):  # los PyTorch recientes no lo traen, y aquí solo acelera
        torch.jit.script = lambda f=None, **_: f if f else (lambda g: g)
    sys.path.insert(0, str(codigo))
    from depth_anything_3.cfg import create_object, load_config
    from depth_anything_3.registry import MODEL_REGISTRY
    from safetensors.torch import load_file
    red = create_object(load_config(MODEL_REGISTRY[nombre])); w = {k.removeprefix("model."): v for k, v in load_file(str(Path(pesos) / "model.safetensors")).items()}
    falta = [k for k in red.load_state_dict(w, strict=False).missing_keys if "output_conv2_aux" not in k]; assert not falta, falta[:5]
    return red.eval().float()


def giros(red, h, w, todas):
    """Coseno y seno de la posición de cada vector (rope 2D). Entre fotos no se distingue la posición: todos los parches son (1, 1)."""
    d = red.backbone.pretrained.embed_dim // red.backbone.pretrained.num_heads // 2; f = 1.0 / 100.0 ** (torch.arange(0, d, 2).float() / d)
    y, x = torch.meshgrid(torch.arange(h) + 1, torch.arange(w) + 1, indexing="ij"); pos = torch.stack([y, x], -1).reshape(-1, 2).float()
    pos = torch.cat([torch.zeros(1, 2), torch.ones_like(pos) if todas else pos]); a = pos[:, :, None] * f; a = torch.cat([a, a], -1).reshape(len(pos), -1)
    return a.cos()[None, None], a.sin()[None, None]


def gira(x, cos, sen):
    a, b, c, d = x.chunk(4, -1); return x * cos + torch.cat([-b, a, -d, c], -1) * sen


def bloque(blk, x, rope, trozo):
    a = blk.attn; b, n, c = x.shape; k_ = a.num_heads
    q, k, v = (t.reshape(b, n, k_, c // k_).transpose(1, 2) for t in a.qkv(blk.norm1(x)).chunk(3, -1)); q, k = a.q_norm(q), a.k_norm(k)
    if rope is not None: q, k = gira(q, *rope), gira(k, *rope)
    # Restar la media no cambia el resultado (el softmax no ve lo que se suma a todas las claves y sus pesos suman 1), pero fp16 redondea menos.
    m = v.mean(2, keepdim=True); k, v = (k - k.mean(2, keepdim=True)).transpose(-2, -1), v - m; paso = trozo or n
    y = torch.cat([((q[:, :, i : i + paso] * a.scale) @ k).softmax(-1) @ v for i in range(0, n, paso)], 2) + m
    x = x + blk.ls1(a.proj(y.transpose(1, 2).reshape(b, n, c))); return x + blk.ls2(blk.mlp(blk.norm2(x)))


class Fotos(nn.Module):
    """1×3×H×W en [0,1] → 1×(1+parches)×C."""

    def __init__(self, red, h, w, trozo=0):
        super().__init__(); v = red.backbone.pretrained; self.v = v; self.trozo = trozo; self.bloques = v.blocks[: v.alt_start]; assert v.rope_start == v.alt_start
        with torch.no_grad(): pos = v.interpolate_pos_encoding(torch.zeros(1, 1 + h * w // P**2, v.embed_dim), h, w).clone()
        self.register_buffer("pos", pos); self.register_buffer("m", torch.tensor(MEDIA).view(1, 3, 1, 1)); self.register_buffer("s", torch.tensor(DESV).view(1, 3, 1, 1))

    def forward(self, foto):
        x = self.v.patch_embed.proj((foto - self.m) / self.s).flatten(2).transpose(1, 2); x = torch.cat([self.v.cls_token.expand(x.shape[0], -1, -1), x], 1) + self.pos
        for b in self.bloques: x = bloque(b, x, None, self.trozo)
        return x


class Vistas(nn.Module):
    """N×(1+parches)×C y N×9 (posición, cuaternión xyzw y campo de visión alto y ancho, de `poses_red`) → 4 × (N×parches×2C) y N×9."""

    def __init__(self, red, n, h, w, trozo=512):
        super().__init__(); v = red.backbone.pretrained; self.v, self.e, self.d = v, red.cam_enc, red.cam_dec; self.n, self.trozo = n, trozo; self.salen = list(red.backbone.out_layers)
        c, s = giros(red, h // P, w // P, False); self.register_buffer("lc", c); self.register_buffer("ls", s)
        c, s = (t.repeat(1, 1, n, 1) for t in giros(red, h // P, w // P, True)); self.register_buffer("gc", c); self.register_buffer("gs", s)

    def forward(self, vectores, poses):
        v, n = self.v, self.n; t, c = vectores.shape[1:]
        p = self.e.token_norm(self.e.pose_branch(poses))[None]
        for b in self.e.trunk: p = bloque(b, p, None, 0)
        x = torch.cat([self.e.trunk_norm(p).reshape(n, 1, c), vectores[:, 1:]], 1); out = []
        for i in range(v.alt_start, len(v.blocks)):
            if i % 2: x = bloque(v.blocks[i], x.reshape(1, n * t, c), (self.gc, self.gs), self.trozo).reshape(n, t, c)
            else: propio = x = bloque(v.blocks[i], x, (self.lc, self.ls), self.trozo // 2)
            if i in self.salen: y = v.norm(x); out.append(torch.cat([propio[:, 1:], y[:, 1:]], -1)); fin = torch.cat([propio[:, :1], x[:, :1]], -1)
        f = self.d.backbone(fin.reshape(n, 2 * c)); return *out, torch.cat([self.d.fc_t(f), self.d.fc_qvec(f), self.d.fc_fov(f)], -1)


class Cabeza(nn.Module):
    """4 × (1×parches×2C) → profundidad (escala de la red) y confianza, 1×H×W."""

    def __init__(self, red, h, w):
        super().__init__(); self.c = red.head; self.h, self.w = h, w; c = self.c; s = c.scratch
        from depth_anything_3.model.utils.head_utils import create_uv_grid, position_grid_to_embed
        pe = lambda ch, a, b: (position_grid_to_embed(create_uv_grid(b, a, aspect_ratio=w / h, dtype=torch.float32, device="cpu"), ch) * 0.1).permute(2, 0, 1)[None]
        # Media tabla depende solo de la columna y la otra media solo de la fila: guardada entera son 49 MB por función en LARGE.
        for i, (n, a, b) in enumerate([(q.out_channels, h // P, w // P) for q in c.projects] + [(s.output_conv1.out_channels, h, w)]):
            t = pe(n, a, b); m = n // 2; x, y = t[:, :m, :1].clone(), t[:, m:, :, :1].clone(); assert torch.equal(torch.cat([x.expand(-1, -1, a, -1), y.expand(-1, -1, -1, b)], 1), t)
            self.register_buffer(f"px{i}", x); self.register_buffer(f"py{i}", y)

    def pos(self, x, i):
        a, b = x.chunk(2, 1); return torch.cat([a + getattr(self, f"px{i}"), b + getattr(self, f"py{i}")], 1)

    def forward(self, r0, r1, r2, r3):
        c, s, ls = self.c, self.c.scratch, []; h, w = self.h // P, self.w // P
        for i, r in enumerate((r0, r1, r2, r3)):
            x = c.norm(r).transpose(1, 2).reshape(1, -1, h, w); ls.append(c.resize_layers[i](self.pos(c.projects[i](x), i)))
        a, b, d, e = s.layer1_rn(ls[0]), s.layer2_rn(ls[1]), s.layer3_rn(ls[2]), s.layer4_rn(ls[3])
        x = s.refinenet4(e, size=d.shape[2:]); x = s.refinenet3(x, d, size=b.shape[2:]); x = s.refinenet2(x, b, size=a.shape[2:]); x = s.output_conv1(s.refinenet1(x, a))
        x = s.output_conv2(self.pos(F.interpolate(x, size=(self.h, self.w), mode="bilinear", align_corners=True), 4)); return torch.exp(x[:, 0]), torch.exp(x[:, 1]) + 1


def cuaternion(R):
    from scipy.spatial.transform import Rotation
    q = Rotation.from_matrix(R).as_quat(); return q * np.where(q[:, 3:] < 0, -1, 1)


def poses_red(T, k, h, w):
    """Poses cámara→mundo (N×4×4, OpenCV) y (fx, fy) en píxeles de la foto a h×w → N×9. La primera foto es el origen y la distancia mediana, 1."""
    Q = np.linalg.inv(T[0]) @ T; esc = max(np.sort(np.linalg.norm(Q[:, :3, 3], axis=1))[(len(T) - 1) // 2], 0.1)
    fov = np.tile([2 * np.arctan(h / 2 / k[1]), 2 * np.arctan(w / 2 / k[0])], (len(T), 1)); return np.concatenate([Q[:, :3, 3] / esc, cuaternion(Q[:, :3, :3]), fov], 1).astype(np.float32)


def escala(sale, T):
    """Metros por unidad de la red: el tamaño del recorrido de las cámaras según ARKit entre el que ve la red (Umeyama, los dos sin girar)."""
    a, b = sale[:, :3] - sale[:, :3].mean(0), T[:, :3, 3] - T[:, :3, 3].mean(0); U, s, Vt = np.linalg.svd(a.T @ b); return (s * [1, 1, np.sign(np.linalg.det(U) * np.linalg.det(Vt))]).sum() / (a**2).sum()


class Partida:
    """Los tres modelos seguidos, en PyTorch, con lo mismo que hará la app."""

    def __init__(self, red, h=378, w=504, trozo=512): self.red, self.h, self.w, self.trozo = red, h, w, trozo; self.f, self.c, self.v = Fotos(red, h, w).eval(), Cabeza(red, h, w).eval(), {}

    def __call__(self, fotos, T, k):
        """fotos N×3×h×w en [0,1]. Devuelve profundidad en metros y confianza."""
        n = len(fotos); self.v.setdefault(n, Vistas(self.red, n, self.h, self.w, self.trozo).eval())
        with torch.inference_mode():
            x = torch.cat([self.f(f[None]) for f in fotos]); *r, p = self.v[n](x, torch.from_numpy(poses_red(T, k, self.h, self.w))); q = [self.c(*[t[i : i + 1] for t in r]) for i in range(n)]
        return torch.cat([a for a, _ in q]).numpy() * escala(p.numpy(), T), torch.cat([b for _, b in q]).numpy()


def prueba(n, h, w):
    """Fotos y poses inventadas, para comparar implementaciones."""
    g = np.random.default_rng(0); T = np.tile(np.eye(4), (n, 1, 1)); a = np.linspace(-0.6, 0.6, n); T[:, 0, 0] = T[:, 2, 2] = np.cos(a); T[:, 0, 2] = np.sin(a); T[:, 2, 0] = -np.sin(a); T[:, 0, 3], T[:, 2, 3] = -np.sin(a), 1 - np.cos(a)
    x = F.interpolate(torch.from_numpy(g.random((n, 3, 12, 16), np.float32)), size=(h, w), mode="bicubic").clamp(0, 1); return x, T, (w * 0.75, w * 0.75)


def comprueba(red, n, h, w, trozo):
    """La red partida, contra la original."""
    x, T, k = prueba(n, h, w); m, s = (torch.tensor(t).view(1, 3, 1, 1) for t in (MEDIA, DESV)); Q = np.linalg.inv(T[0]) @ T; esc = max(np.sort(np.linalg.norm(Q[:, :3, 3], axis=1))[(n - 1) // 2], 0.1); Q[:, :3, 3] /= esc
    K = torch.tensor([[k[0], 0, w / 2], [0, k[1], h / 2], [0, 0, 1]]).float().repeat(1, n, 1, 1)
    with torch.inference_mode(): o = copy.deepcopy(red)(((x - m) / s)[None], torch.from_numpy(np.linalg.inv(Q)).float()[None], K)
    t0 = time.time(); p = Partida(red, h, w, trozo); v = p.v.setdefault(n, Vistas(red, n, h, w, trozo).eval())
    with torch.inference_mode(): *r, _ = v(torch.cat([p.f(f[None]) for f in x]), torch.from_numpy(poses_red(T, k, h, w))); d = torch.cat([p.c(*[q[i : i + 1] for q in r])[0] for i in range(n)])
    e = ((d - o["depth"][0]).abs() / o["depth"][0]).max().item(); print(f"[comprobación] {n} fotos, contra el original: diferencia máxima {100 * e:.4f} % ({time.time() - t0:.0f} s)", flush=True); assert e < 2e-3


def convierte(mod, entradas, nombres, salen, ruta, foto=False, bits=16):
    import coremltools as ct
    with torch.no_grad(): prog = torch.export.export(mod, entradas).run_decompositions({})
    ins = [ct.ImageType(name="foto", shape=tuple(entradas[0].shape), scale=1 / 255.0, color_layout=ct.colorlayout.RGB)] if foto else [ct.TensorType(name=n, shape=tuple(e.shape), dtype=np.float16) for n, e in zip(nombres, entradas)]
    m = ct.convert(prog, convert_to="mlprogram", inputs=ins, outputs=[ct.TensorType(name=n, dtype=np.float16) for n in salen], minimum_deployment_target=ct.target.iOS18, compute_precision=ct.precision.FLOAT16)
    if bits < 16:  # solo pesos: las tablas de posiciones se quedan en fp16
        import coremltools.optimize.coreml as co
        op = co.OpLinearQuantizerConfig(mode="linear_symmetric", dtype=f"int{bits}", granularity="per_channel" if bits == 8 else "per_block", block_size=32) if bits in (4, 8) else co.OpPalettizerConfig(mode="kmeans", nbits=bits, granularity="per_grouped_channel", group_size=16)
        m = (co.linear_quantize_weights if bits in (4, 8) else co.palettize_weights)(m, co.OptimizationConfig(op_type_configs={k: op for k in ("linear", "conv", "conv_transpose")}))
    m.author = "Depth Anything 3 (Lin et al., 2025), convertido para ESCANER-3D"; m.save(str(ruta)); return m


def informe(m, ruta):
    """Tamaño, operaciones, dimensiones y el tensor intermedio más grande: lo que decide si el Neural Engine lo acepta y si cabe."""
    from collections import Counter
    f = m._mil_program.functions["main"]; ops, mayor, dims = Counter(), (0, ""), 0
    for o in f.operations:
        if o.op_type == "const" or o.op_type.startswith("constexpr"): continue
        ops[o.op_type] += 1
        for s in o.outputs:
            if s.shape: b = int(np.prod(s.shape)) * 2; mayor = max(mayor, (b, f"{o.op_type} {tuple(s.shape)}")); dims = max(dims, len(s.shape))
    # Lo que está vivo a la vez, en el orden del programa: sin las copias que haga Core ML ni los pesos.
    lista = [o for o in f.operations if o.op_type != "const" and not o.op_type.startswith("constexpr")]; ultimo, vivo, pico = {}, sum(int(np.prod(v.shape)) * 2 for v in f.inputs.values()), 0
    for i, o in enumerate(lista):
        for q in o.inputs.values():
            for v in (q if isinstance(q, (list, tuple)) else [q]): ultimo[id(v)] = i
    salen, muere = {id(v) for v in f.outputs}, {}
    for i, o in enumerate(lista):
        for v in o.outputs:
            if not v.shape: continue
            b = int(np.prod(v.shape)) * 2; vivo += b
            if id(v) not in salen: muere.setdefault(ultimo.get(id(v), i), []).append(b)
        pico = max(pico, vivo); vivo -= sum(muere.pop(i, []))
    mb = sum(q.stat().st_size for q in Path(ruta).rglob("*") if q.is_file()) / 1e6
    print(f"[core ml] {Path(ruta).name}: {mb:.0f} MB, {sum(ops.values())} operaciones, {dims} dimensiones como mucho, tensores vivos {pico / 1e6:.0f} MB, el mayor {mayor[0] / 1e6:.0f} MB ({mayor[1]}); {dict(ops.most_common(8))}", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--codigo", required=True); ap.add_argument("--pesos", required=True); ap.add_argument("--nombre", required=True); ap.add_argument("--out", type=Path, required=True); ap.add_argument("--vistas", type=int, nargs="+", default=[8])
    ap.add_argument("--alto", type=int, default=378); ap.add_argument("--ancho", type=int, default=504); ap.add_argument("--trozo", type=int, default=512); ap.add_argument("--bits", type=int, default=16, choices=[4, 6, 8, 16]); ap.add_argument("--solo-comprobar", action="store_true"); a = ap.parse_args()
    red, h, w = carga(a.codigo, a.pesos, a.nombre), a.alto, a.ancho; comprueba(red, min(a.vistas), h, w, a.trozo); C = red.backbone.pretrained.embed_dim; t, sf = 1 + h * w // P**2, f"_{a.bits}b" if a.bits < 16 else ""
    if a.solo_comprobar: raise SystemExit
    import shutil, tempfile
    from coremltools.models.utils import MultiFunctionDescriptor, save_multifunction
    a.out.mkdir(parents=True, exist_ok=True); r = [f"rasgos{i}" for i in range(4)]; comprueba(red, min(a.vistas), w, h, a.trozo)

    def piezas(h, w):
        yield "Fotos", Fotos(red, h, w), (torch.rand(1, 3, h, w),), ["foto"], ["vectores"], True
        yield "Cabeza", Cabeza(red, h, w), tuple(torch.rand(1, t - 1, 2 * C) for _ in r), r, ["profundidad", "confianza"], False
        for n in a.vistas: yield f"Vistas{n}", Vistas(red, n, h, w, a.trozo), (torch.rand(n, t, C), torch.from_numpy(poses_red(*prueba(n, h, w)[1:], h, w))), ["vectores", "poses"], r + ["camaras"], False
    with tempfile.TemporaryDirectory(dir=a.out) as tmp:
        for (nom, *x), (_, *y) in zip(piezas(h, w), piezas(w, h)):
            t0 = time.time(); ruta = a.out / f"{a.nombre.upper()}_{nom}{sf}.mlpackage"; d = MultiFunctionDescriptor()
            for f, (mod, ent, inn, sal, foto) in (("apaisada", x), ("vertical", y)):
                q = Path(tmp) / f"{nom}_{f}.mlpackage"; m = convierte(mod.eval(), ent, inn, sal, q, foto, a.bits); d.add_function(str(q), src_function_name="main", target_function_name=f)
                if f == "apaisada": informe(m, q)
            d.default_function_name = "apaisada"; shutil.rmtree(ruta, ignore_errors=True); save_multifunction(d, str(ruta))
            print(f"          {ruta.name}, con las dos funciones: {sum(q.stat().st_size for q in ruta.rglob('*') if q.is_file()) / 1e6:.0f} MB, en {time.time() - t0:.0f} s", flush=True)
            for q in Path(tmp).iterdir(): shutil.rmtree(q)
