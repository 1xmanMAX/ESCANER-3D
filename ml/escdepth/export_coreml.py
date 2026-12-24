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


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--promptda-repo", required=True); ap.add_argument("--ckpt"); ap.add_argument("--out", required=True)
    ap.add_argument("--height", type=int, default=756); ap.add_argument("--width", type=int, default=1008)
    a = ap.parse_args()
    m = EscDepth(a.promptda_repo, None, a.height, a.width)
    if a.ckpt:
        sd = torch.load(a.ckpt, map_location="cpu", weights_only=True)["ema"]
        m.load_state_dict({k: v for k, v in sd.items() if k != "pos_embed_fixed"}, strict=False)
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
