"""EscDepth → Core ML para el Neural Engine (fp16, formas fijas).
python export_coreml.py --promptda-repo … --ckpt salida/ultimo.pt --out EscDepth.mlpackage"""
import argparse

import torch

from model import PROMPT_CHANNELS, EscDepth


class Export(torch.nn.Module):
    def __init__(self, m):
        super().__init__()
        self.m = m

    def forward(self, image, prompt):
        d, c, n = self.m(image, prompt)
        n = n / torch.sqrt((n * n).sum(1, keepdim=True) + 1e-4)
        return d, torch.sigmoid(c), n


def load(a):
    m = EscDepth(a.promptda_repo, None, a.height, a.width)
    if a.ckpt:
        sd = torch.load(a.ckpt, map_location="cpu", weights_only=True)["ema"]
        r = m.load_state_dict({k: v for k, v in sd.items() if k != "pos_embed_fixed"}, strict=False)
        assert set(r.missing_keys) <= {"pos_embed_fixed"} and not r.unexpected_keys, r
    return m.eval()


@torch.no_grad()
def check_fp16(a, m):
    """El Neural Engine calcula en media precisión: cuánto cambia la profundidad (en CPU, sin Core ML)."""
    from data import ProceduralRooms
    from model import make_prompt
    half = load(a).half()  # otra instancia: una copia compartiría el embedding posicional
    rooms = ProceduralRooms(3, a.height, a.width, seed=999, train=False)
    for i in range(3):
        b = {k: v[None] for k, v in rooms[i].items() if torch.is_tensor(v)}
        prompt, med = make_prompt(b["lidar"], b["conf"], b["tsdf"])
        d32, d16 = (torch.exp(d.float() + med) for d in (m(b["image"], prompt)[0], half(b["image"].half(), prompt.half())[0]))
        e = (d16 - d32).abs() * 1000
        print(f"fp16 frente a fp32: medio {e.mean():.2f} mm, p99 {e.flatten()[::7].quantile(0.99):.2f}, máximo {e.max():.1f} (a {d32.mean():.1f} m)")
        assert torch.isfinite(d16).all() and e.mean() < 5, "fp16 no es fiable con estos pesos"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--promptda-repo", required=True); ap.add_argument("--ckpt"); ap.add_argument("--out", required=True)
    ap.add_argument("--height", type=int, default=756); ap.add_argument("--width", type=int, default=1008)
    a = ap.parse_args()
    m = load(a)
    check_fp16(a, m)
    ex = Export(m).eval()
    img, prm = torch.rand(1, 3, a.height, a.width), torch.zeros(1, PROMPT_CHANNELS, 192, 256)
    with torch.no_grad():
        prog = torch.export.export(ex, (img, prm)).run_decompositions({})
    import coremltools as ct
    ml = ct.convert(
        prog,
        inputs=[ct.ImageType(name="image", shape=img.shape, scale=1 / 255.0, color_layout=ct.colorlayout.RGB),
                ct.TensorType(name="prompt", shape=prm.shape)],
        outputs=[ct.TensorType(name=n) for n in ("log_depth", "confidence", "normal")],
        minimum_deployment_target=ct.target.iOS17, compute_precision=ct.precision.FLOAT16, convert_to="mlprogram")
    ml.short_description = "EscDepth: log-profundidad relativa a la mediana del LiDAR, confianza [0,1] y normal (OpenCV)"
    ml.save(a.out)
    print("guardado", a.out)


if __name__ == "__main__":
    main()
