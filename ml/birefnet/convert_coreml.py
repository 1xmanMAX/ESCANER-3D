"""BiRefNet_lite (MIT, código y pesos, https://github.com/ZhengPeng7/BiRefNet) → Core ML: recorte suave de lo que hay delante, persona u objeto.

Entrada: `image`, RGB cuadrada de lado LADO (la foto entera, vertical u horizontal, estirada: así se entrenó). Salida: `alpha` (1, 1, LADO, LADO), de 0 a 1; se estira de vuelta al tamaño de la foto.
La conversión usa dos piezas de https://github.com/miracle2k/birefnet-lite-coreml (MIT, a partir de imperatormk/coreml-birefnet, MIT): las convoluciones deformables como `resample` y las ventanas de Swin en
cinco dimensiones; y, como allí, sin la fusión de transpose y matmul, que daba NaN en la GPU. Los pesos no se guardan en el repositorio: se bajan al compilar, con la revisión fijada.
  git clone https://github.com/miracle2k/birefnet-lite-coreml piezas && git -C piezas checkout PIEZAS   (el identificador, abajo)
  pip install numpy==2.2.6 torch==2.7.1 torchvision==0.22.1 coremltools==9.0 transformers==4.48.1 timm==1.0.28 kornia==0.8.3 einops==0.8.2 safetensors==0.8.0 huggingface-hub==0.36.2 pillow   (con numpy más nuevo no convierte)
  python convert_coreml.py --piezas piezas --out Recorte.mlpackage [--lado 1024] [--bits 8]"""
import argparse
import sys
import warnings

import numpy as np
import torch

PIEZAS = "1f259fa70b937ce878102540c82d4881a37569d7"
MEDIA, DESV = (0.485, 0.456, 0.406), (0.229, 0.224, 0.225)


class Recorte(torch.nn.Module):
    def __init__(self, red):
        super().__init__()
        self.red = red
        self.register_buffer("media", torch.tensor(MEDIA).view(1, 3, 1, 1)); self.register_buffer("desv", torch.tensor(DESV).view(1, 3, 1, 1))

    def forward(self, image): return self.red((image - self.media) / self.desv)[-1].sigmoid()


def carga(piezas):
    """La red, con los ficheros comprobados por su SHA-256 (lo hace `load_pinned_birefnet`)."""
    sys.path.insert(0, piezas)
    from convert import load_pinned_birefnet
    from safetensors.torch import load_file
    red, conf, pesos, _ = load_pinned_birefnet(rank5_swin=True); m = red(config=conf()); m.load_state_dict(load_file(pesos), strict=True); return Recorte(m.cpu().float().eval()).eval()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--piezas", required=True); ap.add_argument("--out", required=True); ap.add_argument("--lado", type=int, default=1024); ap.add_argument("--bits", type=int, choices=(8, 16), default=8); a = ap.parse_args(); warnings.filterwarnings("ignore")
    import coremltools as ct
    import coremltools.optimize.coreml as cto
    e = carga(a.piezas); from deform_conv_grid_sample import register_deform_conv2d_real; register_deform_conv2d_real(); x = torch.rand(1, 3, a.lado, a.lado)
    with torch.no_grad(): t = torch.jit.trace(e, x, check_trace=False).eval(); print("trazado, diferencia máxima", float((t(x) - e(x)).abs().max()), flush=True)
    p = ct.PassPipeline.DEFAULT; p.remove_passes(["common::fuse_transpose_matmul"])
    m = ct.convert(t, inputs=[ct.ImageType(name="image", shape=x.shape, scale=1 / 255, color_layout=ct.colorlayout.RGB)], outputs=[ct.TensorType(name="alpha", dtype=np.float32)], convert_to="mlprogram", minimum_deployment_target=ct.target.iOS17,
                   compute_precision=ct.precision.FLOAT16, pass_pipeline=p, skip_model_load=True)
    if a.bits == 8: m = cto.linear_quantize_weights(m, cto.OptimizationConfig(global_config=cto.OpLinearQuantizerConfig(mode="linear_symmetric")))
    m.author, m.license, m.short_description = "Peng Zheng y otros (BiRefNet); conversión a partir de miracle2k e imperatormk", "MIT", f"BiRefNet_lite a {a.lado}: recorte suave de lo que hay delante"; m.save(a.out)
    from pathlib import Path
    print(a.out, f"{sum(f.stat().st_size for f in Path(a.out).rglob('*') if f.is_file()) / 1e6:.0f} MB")


if __name__ == "__main__": main()
