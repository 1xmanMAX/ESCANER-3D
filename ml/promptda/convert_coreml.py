"""Convierte Prompt Depth Anything (PromptDA, CVPR 2025, Apache-2.0) a Core ML para el iPhone.

Modelo original: https://github.com/DepthAnything/PromptDA  (pesos en Hugging Face,
depth-anything/prompt-depth-anything-vits[-transparent]). Entrada: foto RGB + profundidad
LiDAR de ARKit (256x192). Salida: profundidad métrica a la resolución de la foto.

Cambios respecto al original (verificados numéricamente en `verify()`):
1. Tamaño de entrada fijo y embedding posicional de DINOv2 precalculado: el original lo
   reinterpola con bicúbica en cada pasada (operación no soportada por Core ML).
2. Normalización de la imagen (media/desviación de ImageNet) dentro del modelo: Swift pasa
   el CVPixelBuffer tal cual (ImageType con escala 1/255).
3. La normalización min/max del prompt sale del modelo (`torch.quantile` no existe en Core ML).
   Además se corrige un fallo: el original toma el mínimo sobre TODOS los píxeles, así que un
   píxel LiDAR inválido (0) hunde la escala. En la app se calcula solo sobre píxeles válidos.
4. Atención por trozos y centrada (`attend`): el mismo cálculo, sin crear de golpe matrices de 6 × 3889 × 3889 y sin
   perder precisión en fp16. Así toda la red va en fp16 y puede usar el Neural Engine. Medido en Core ML (Mac virtual,
   CPU; ml/medir_memoria.py), error medio frente a PyTorch y pico de memoria:
     fp16 sin centrar 13,4 mm, 416 MB · productos en fp32 1,7 mm, 800 MB · fp16 centrada 1,6 mm, 415 MB.

Uso:
  python convert_coreml.py --promptda-repo PATH/PromptDA --ckpt model.ckpt --out PromptDA_S_756x1008.mlpackage
"""

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

PATCH = 14
PROMPT_HW = (192, 256)  # ARKit sceneDepth en orientación del sensor (apaisada)


def load_promptda(repo: Path, ckpt: Path, encoder: str = "vits"):
    sys.path.insert(0, str(repo))
    from promptda.promptda import PromptDA  # noqa: E402

    model = PromptDA(encoder=encoder, ckpt_path=str(ckpt)).eval()
    return model


def attend(blk, chunk: int, center: bool):
    """Atención de un bloque repartiendo las consultas en trozos de `chunk`: mismo resultado, matrices más pequeñas.
    `center` resta a claves y valores su media: el softmax no cambia si a todas las claves se les suma lo mismo, y sus
    pesos suman 1, así que el resultado es idéntico, pero se suman números pequeños y fp16 redondea mucho menos."""
    a = blk.attn

    def forward(x, attn_bias=None):
        b, n, c = x.shape
        q, k, v = a.qkv(x).reshape(b, n, 3, a.num_heads, c // a.num_heads).permute(2, 0, 3, 1, 4).unbind(0)
        mean = 0.0
        if center:
            mean = v.mean(2, keepdim=True)
            k, v = k - k.mean(2, keepdim=True), v - mean
        k = k.transpose(-2, -1)
        out = [(((q[:, :, i : i + chunk] * a.scale) @ k).softmax(-1)) @ v for i in range(0, n, chunk)]
        return a.proj((torch.cat(out, 2) + mean).transpose(1, 2).reshape(b, n, c))

    a.forward = forward


class PromptDACoreML(nn.Module):
    """PromptDA con tamaño fijo, normalizaciones fuera del grafo dinámico y salida normalizada [0,1]."""

    def __init__(self, m, height: int, width: int, chunk: int = 512, center: bool = True):
        super().__init__()
        assert height % PATCH == 0 and width % PATCH == 0, "H y W deben ser múltiplos de 14"
        self.m = m
        self.h, self.w = height, width
        self.ph, self.pw = height // PATCH, width // PATCH
        vit = m.pretrained
        if chunk:
            for blk in vit.blocks:
                attend(blk, chunk, center)
        with torch.no_grad():
            dim = vit.pos_embed.shape[-1]
            dummy = torch.zeros(1, 1 + self.ph * self.pw, dim)
            # Ojo: DINOv2 llama "w, h" a (alto, ancho) en prepare_tokens_with_masks.
            pe = vit.interpolate_pos_encoding(dummy, height, width).clone()
        self.register_buffer("pos_embed_fixed", pe)
        vit.interpolate_pos_encoding = lambda x, w, h: self.pos_embed_fixed  # type: ignore[assignment]

    def forward(self, image01: torch.Tensor, prompt01: torch.Tensor) -> torch.Tensor:
        x = (image01 - self.m._mean) / self.m._std
        feats = self.m.pretrained.get_intermediate_layers(
            x, self.m.model_config["layer_idxs"], return_class_token=True)
        return self.m.depth_head(feats, self.ph, self.pw, prompt01)  # [0,1] (sigmoide)


def fill_holes(depth: torch.Tensor) -> torch.Tensor:
    """Rellena píxeles inválidos (<= 0) con el valor válido más cercano (como hará la app en Rust)."""
    from scipy import ndimage

    d = depth[0, 0].numpy()
    invalid = d <= 0
    if not invalid.any():
        return depth
    idx = ndimage.distance_transform_edt(invalid, return_distances=False, return_indices=True)
    return torch.from_numpy(d[tuple(idx)].copy())[None, None]


def simulate_fp16(module: nn.Module):
    """Aproxima el Neural Engine: pesos redondeados a fp16 y activaciones redondeadas tras cada capa."""
    import copy

    m = copy.deepcopy(module)
    with torch.no_grad():
        for p in m.parameters():
            p.copy_(p.half().float())
        for b in m.buffers():
            b.copy_(b.half().float())
    hooks = [mod.register_forward_hook(lambda _m, _i, o: o.half().float() if torch.is_tensor(o) else o)
             for mod in m.modules() if len(list(mod.children())) == 0]
    return m, hooks


def normalize_prompt(depth: torch.Tensor, valid_only: bool = True):
    """min/max del prompt. valid_only=True ignora píxeles <= 0 (mejora respecto al original)."""
    flat = depth.reshape(-1)
    v = flat[flat > 0] if valid_only and (flat > 0).any() else flat
    lo, hi = v.min(), v.max()
    return (depth - lo) / (hi - lo).clamp_min(1e-6), lo, hi


def example_inputs(repo: Path, h: int, w: int):
    import cv2
    import imageio.v2 as imageio

    img = np.asarray(imageio.imread(repo / "assets/example_images/image.jpg")).astype(np.float32) / 255.0
    dep = np.asarray(imageio.imread(repo / "assets/example_images/arkit_depth.png")).astype(np.float32) / 1000.0
    if img.shape[0] > img.shape[1]:  # retrato → orientación del sensor (apaisada)
        img = np.ascontiguousarray(np.rot90(img, -1))
        dep = np.ascontiguousarray(np.rot90(dep, -1))
    img = cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)
    dep = cv2.resize(dep, (PROMPT_HW[1], PROMPT_HW[0]), interpolation=cv2.INTER_NEAREST)
    return (torch.from_numpy(img).permute(2, 0, 1)[None], torch.from_numpy(dep)[None, None])


def verify(m, wrapped, image, prompt):
    with torch.no_grad():
        t0 = time.time()
        ref = m.predict(image, prompt)  # modelo original, sin tocar
        t_ref = time.time() - t0
        # Misma normalización que el original (todos los píxeles) para comparar el grafo.
        p01, lo, hi = normalize_prompt(prompt, valid_only=False)
        ours = wrapped(image, p01) * (hi - lo) + lo
        diff = (ours - ref).abs()
        print(f"[verificación] original vs adaptado fp32: max {diff.max():.2e} m, medio {diff.mean():.2e} m "
              f"(original {t_ref:.1f}s en CPU)")
        assert diff.max() < 1e-4, "el modelo adaptado no coincide con el original"

        half, hooks = simulate_fp16(wrapped)
        o16 = half(image, p01) * (hi - lo) + lo
        for h in hooks:
            h.remove()
        e16 = (o16 - ours).abs()
        rel = (e16 / ours.clamp_min(1e-3)).mean()
        print(f"[verificación] fp16 simulado vs fp32: medio {e16.mean()*1000:.2f} mm, p99 "
              f"{e16.flatten().quantile(0.99)*1000:.2f} mm, error relativo medio {rel*100:.3f} %")

        # Mejora: robustez frente a píxeles LiDAR inválidos (ceros).
        holes = prompt.clone()
        holes.view(-1)[:: 97] = 0.0
        hp_orig, lo_o, hi_o = normalize_prompt(holes, valid_only=False)
        hp_ours, lo_n, hi_n = normalize_prompt(holes, valid_only=True)
        d_orig = wrapped(image, hp_orig) * (hi_o - lo_o) + lo_o
        d_ours = wrapped(image, hp_ours) * (hi_n - lo_n) + lo_n
        hp_fill, lo_f, hi_f = normalize_prompt(fill_holes(holes), valid_only=True)
        d_fill = wrapped(image, hp_fill) * (hi_f - lo_f) + lo_f
        e_o = (d_orig - ref).abs().mean() * 1000
        e_n = (d_ours - ref).abs().mean() * 1000
        e_f = (d_fill - ref).abs().mean() * 1000
        print(f"[mejora] con 1 % de píxeles LiDAR inválidos, error medio frente a la entrada limpia: "
              f"original {e_o:.1f} mm → min/max válido {e_n:.1f} mm → + relleno de huecos {e_f:.1f} mm")
    return ref


def convert(wrapped, h, w, out: Path, name: str, fp16: bool = True):
    import coremltools as ct

    ex_img = torch.rand(1, 3, h, w)
    ex_prm = torch.rand(1, 1, *PROMPT_HW)
    # torch.export fija las formas (estáticas): con jit.trace los tamaños se vuelven operaciones
    # dinámicas aten::Int que coremltools no resuelve.
    with torch.no_grad():
        program = torch.export.export(wrapped, (ex_img, ex_prm)).run_decompositions({})
    ml = ct.convert(
        program,
        convert_to="mlprogram",
        inputs=[
            ct.ImageType(name="image", shape=(1, 3, h, w), scale=1 / 255.0, color_layout=ct.colorlayout.RGB),
            ct.TensorType(name="prompt", shape=(1, 1, *PROMPT_HW), dtype=np.float32),
        ],
        outputs=[ct.TensorType(name="depth")],
        minimum_deployment_target=ct.target.iOS17,
        compute_precision=ct.transform.FP16ComputePrecision(op_selector=lambda op: fp16 or op.op_type != "matmul"),
    )
    ml.author = "PromptDA (Lin et al., CVPR 2025) — conversión ESCANER-3D"
    ml.license = "Apache-2.0"
    ml.short_description = (
        f"{name}: foto {w}x{h} + LiDAR ARKit 256x192 normalizado a [0,1] (min/max de píxeles válidos) "
        "→ profundidad normalizada [0,1]; desnormalizar con depth*(max-min)+min.")
    ml.input_description["image"] = "Foto RGB en orientación del sensor (apaisada)"
    ml.input_description["prompt"] = "Profundidad LiDAR normalizada [0,1]"
    ml.output_description["depth"] = f"Profundidad normalizada [0,1], 1x1x{h}x{w}"
    ml.save(str(out))
    print(f"[core ml] guardado {out}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--promptda-repo", type=Path, required=True)
    ap.add_argument("--ckpt", type=Path, required=True)
    ap.add_argument("--height", type=int, default=756)
    ap.add_argument("--width", type=int, default=1008)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--name", default="PromptDA-Small")
    ap.add_argument("--chunk", type=int, default=512, help="consultas por trozo en la atención; 0 = todas a la vez")
    ap.add_argument("--no-center", action="store_true", help="no restar la media a claves y valores (en fp16, 13 mm de error)")
    ap.add_argument("--matmul-fp32", action="store_true", help="productos de la atención en fp32: no van en el Neural Engine")
    ap.add_argument("--skip-verify", action="store_true")
    ap.add_argument("--skip-convert", action="store_true")
    a = ap.parse_args()

    torch.manual_seed(0)
    m = load_promptda(a.promptda_repo, a.ckpt)
    image, prompt = example_inputs(a.promptda_repo, a.height, a.width)
    # El original se evalúa antes de parchear el embedding posicional.
    import copy
    original = copy.deepcopy(m)
    wrapped = PromptDACoreML(m, a.height, a.width, a.chunk, not a.no_center).eval()
    if not a.skip_verify:
        verify(original, wrapped, image, prompt)
    if not a.skip_convert:
        convert(wrapped, a.height, a.width, a.out, a.name, not a.matmul_fp32)


if __name__ == "__main__":
    main()
