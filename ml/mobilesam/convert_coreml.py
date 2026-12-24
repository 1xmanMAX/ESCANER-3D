"""MobileSAM (Apache-2.0, https://github.com/ChaoningZhang/MobileSAM) → un solo modelo Core ML.

Simplificación propia: las indicaciones son siempre un punto y una caja (las calcula la app proyectando
el objeto 3D elegido en cada foto), así que las etiquetas quedan fijas y codificador y decodificador
van juntos, sin formas dinámicas. Salida: logits 256×256 de la máscara y su calidad estimada."""
import argparse
import sys

import numpy as np
import torch

SIZE = 1024


class PointBoxSAM(torch.nn.Module):
    def __init__(self, sam):
        super().__init__()
        self.sam = sam
        pe = sam.prompt_encoder
        self.register_buffer("mean", sam.pixel_mean.view(1, 3, 1, 1) / 255)
        self.register_buffer("std", sam.pixel_std.view(1, 3, 1, 1) / 255)
        with torch.no_grad():
            self.register_buffer("dense_pe", pe.get_dense_pe())
            self.register_buffer("no_mask", pe.no_mask_embed.weight.reshape(1, -1, 1, 1).expand(1, -1, 64, 64).clone())
            # Etiquetas fijas: 1 = punto del objeto, 2 y 3 = esquinas de la caja.
            self.register_buffer("labels", torch.cat([pe.point_embeddings[i].weight for i in (1, 2, 3)])[None])
        self.register_buffer("gauss", pe.pe_layer.positional_encoding_gaussian_matrix.clone())

    def forward(self, image, coords):
        """image (1,3,1024,1024) RGB [0,1]; coords (1,3,2) = punto, esquina superior izquierda, inferior
        derecha, en píxeles de 1024 (x, y)."""
        emb = self.sam.image_encoder((image - self.mean) / self.std)
        c = (2 * (coords + 0.5) / SIZE - 1) @ self.gauss * (2 * np.pi)
        sparse = torch.cat([torch.sin(c), torch.cos(c)], -1) + self.labels
        masks, iou = self.sam.mask_decoder.predict_masks(
            image_embeddings=emb, image_pe=self.dense_pe, sparse_prompt_embeddings=sparse, dense_prompt_embeddings=self.no_mask)
        return masks[:, :1], iou[:, :1]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--repo", required=True); ap.add_argument("--ckpt", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--image", help="foto para verificar"); ap.add_argument("--prompt", type=float, nargs=6, help="px py x0 y0 x1 y1")
    a = ap.parse_args()
    sys.path.insert(0, a.repo)
    from mobile_sam import SamPredictor, sam_model_registry

    sam = sam_model_registry["vit_t"](checkpoint=a.ckpt).eval()
    m = PointBoxSAM(sam).eval()
    img, crd = torch.zeros(1, 3, SIZE, SIZE), torch.tensor([[[500.0, 400], [300, 200], [700, 600]]])

    if a.image:
        from PIL import Image
        rgb = np.asarray(Image.open(a.image).convert("RGB"))
        h, w = rgb.shape[:2]
        s = SIZE / max(h, w)
        p = np.array(a.prompt).reshape(3, 2)
        pred = SamPredictor(sam)
        pred.set_image(rgb)
        ref, _, ref_low = pred.predict(point_coords=p[:1], point_labels=np.array([1]), box=p[1:].reshape(4), multimask_output=False)
        small = np.asarray(Image.fromarray(rgb).resize((round(w * s), round(h * s)), Image.BILINEAR))
        img[0, :, : small.shape[0], : small.shape[1]] = torch.from_numpy(small.copy()).permute(2, 0, 1) / 255
        img[0, :, small.shape[0]:] = 0
        crd = torch.tensor(p * s, dtype=torch.float32)[None]
        with torch.no_grad():
            low, iou = m(img, crd)
        o, r = low[0, 0].numpy() > 0, ref_low[0] > 0
        ys = slice(0, int(256 * h / max(h, w))), slice(0, int(256 * w / max(h, w)))
        o, r = o[ys], r[ys]
        print(f"[verificación] IoU con el original {(o & r).sum() / max((o | r).sum(), 1):.4f}, calidad {float(iou):.3f}, área {o.mean() * 100:.1f} %")

    with torch.no_grad():
        prog = torch.export.export(m, (img, crd)).run_decompositions({})
    import coremltools as ct
    ml = ct.convert(
        prog,
        inputs=[ct.ImageType(name="image", shape=img.shape, scale=1 / 255.0, color_layout=ct.colorlayout.RGB),
                ct.TensorType(name="coords", shape=crd.shape)],
        outputs=[ct.TensorType(name="mask"), ct.TensorType(name="quality")],
        minimum_deployment_target=ct.target.iOS17, compute_precision=ct.precision.FLOAT16, convert_to="mlprogram")
    ml.save(a.out)
    print("guardado", a.out)


if __name__ == "__main__":
    main()
