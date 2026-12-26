"""RF-DETR-Seg (Apache-2.0, código y pesos, https://github.com/roboflow/rf-detr) → Core ML: qué es cada cosa de una foto.

Entrada: `image`, RGB cuadrada de lado LADO (la foto entera, estirada, sin recortar). Salidas, ya filtradas a las `--cuantos` mejores:
`scores` (N), `labels` (N, clase COCO de 1 a 90) y `masks` (N, LADO/4, LADO/4), en logits: > 0 es el objeto.
Los pesos van a 8 bits: el modelo entero cabe en unos 40 MB. No se guardan en el repositorio.
  pip install rfdetr==1.5.2 torch==2.7.1 torchvision==0.22.1 coremltools==9.0     (con versiones más nuevas de rfdetr o torch no convierte)
  python convert_coreml.py --out Elementos.mlpackage [--image foto.jpg]"""
import argparse
import warnings

import numpy as np
import torch

MEDIA, DESV = (0.485, 0.456, 0.406), (0.229, 0.224, 0.225)


def atencion_5d(self, query, reference_points, input_flatten, input_spatial_shapes, input_level_start_index, input_padding_mask=None):
    """Las mismas cuentas que `MSDeformAttn.forward` con una foto y un nivel, sin pasar de 5 dimensiones, que es el tope de Core ML."""
    assert self.n_levels == 1 and reference_points.shape[-1] == 4 and query.shape[0] == 1
    q, h, p, c = query.shape[1], self.n_heads, self.n_points, self.d_model // self.n_heads
    alto, ancho = (int(x) for x in input_spatial_shapes[0])
    v = self.value_proj(input_flatten)
    if input_padding_mask is not None:
        v = v.masked_fill(input_padding_mask[..., None], 0.0)
    despl, peso = self.sampling_offsets(query).view(q, h, p, 2), self.attention_weights(query).view(q, h, p).softmax(-1)
    ref = reference_points[0, :, 0].view(q, 1, 1, 4)
    donde = ref[..., :2] + despl / p * ref[..., 2:] * 0.5
    v = v[0].t().reshape(h, c, alto, ancho)
    v = torch.nn.functional.grid_sample(v, (2 * donde - 1).transpose(0, 1), mode="bilinear", padding_mode="zeros", align_corners=False)
    return self.output_proj((v * peso.transpose(0, 1)[:, None]).sum(-1).reshape(1, h * c, q).transpose(1, 2))


class Elementos(torch.nn.Module):
    def __init__(self, red, cuantos):
        super().__init__()
        self.red, self.cuantos = red, cuantos
        self.register_buffer("media", torch.tensor(MEDIA).view(1, 3, 1, 1)); self.register_buffer("desv", torch.tensor(DESV).view(1, 3, 1, 1))

    def forward(self, image):
        s = self.red((image - self.media) / self.desv)
        cajas, logits, masks = (s["pred_boxes"], s["pred_logits"], s["pred_masks"]) if isinstance(s, dict) else s
        # Una clase por candidato: dos nombres para lo mismo solo repetirían la máscara.
        nota, clase = logits[0].sigmoid().max(-1)
        nota, i = torch.topk(nota, self.cuantos)
        return nota, clase[i].to(torch.int32), masks[0][i]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True); ap.add_argument("--modelo", default="Medium"); ap.add_argument("--cuantos", type=int, default=30); ap.add_argument("--image", help="foto para comparar con el original")
    a = ap.parse_args(); warnings.filterwarnings("ignore")
    import rfdetr
    m = getattr(rfdetr, "RFDETRSeg" + a.modelo)(); lado = m.model.resolution
    red = m.model.model.cpu().eval().float()
    red.export()
    e = Elementos(red, a.cuantos).eval(); img = torch.rand(1, 3, lado, lado)
    if a.image:
        from PIL import Image
        f = Image.open(a.image).convert("RGB"); img = torch.from_numpy(np.asarray(f.resize((lado, lado), Image.BILINEAR)).copy()).permute(2, 0, 1)[None].contiguous() / 255
    for t in (*e.parameters(), *e.buffers()):  # Core ML no admite tensores traspuestos a medias
        t.data = t.data.contiguous()
    with torch.no_grad():
        antes = e(img)
        for x in red.modules():
            if type(x).__name__ == "MSDeformAttn":
                x.forward = atencion_5d.__get__(x)
        nota, clase, masks = e(img)
    print(f"atención reescrita: diferencia máxima {max(float((a.float() - b.float()).abs().max()) for a, b in zip(antes, (nota, clase, masks))):.2g}")
    print("lado", lado, "máscaras", tuple(masks.shape), "mejores", [(int(c), round(float(n), 2)) for c, n in zip(clase, nota) if n > 0.3])
    with torch.no_grad():
        tr = torch.jit.trace(e, img, strict=False)
    import coremltools as ct
    import coremltools.optimize.coreml as cto
    from coremltools.converters.mil.frontend.torch import ops

    def _cast(context, node, dtype, name, original=ops._cast):
        # coremltools 9 hace int(array de un elemento), que NumPy ya no admite.
        x = context[node.inputs[0]]
        if x.can_be_folded_to_const() and np.size(x.val) == 1:
            context.add(ops.mb.const(val=dtype(np.asarray(x.val).item()), name=node.name), node.name)
        else:
            original(context, node, dtype, name)
    ops._cast = _cast
    ml = ct.convert(tr, inputs=[ct.ImageType(name="image", shape=img.shape, scale=1 / 255.0, color_layout=ct.colorlayout.RGB)],
                    outputs=[ct.TensorType(name=n) for n in ("scores", "labels", "masks")], minimum_deployment_target=ct.target.iOS17,
                    compute_precision=ct.precision.FLOAT16, convert_to="mlprogram")
    ml = cto.linear_quantize_weights(ml, cto.OptimizationConfig(global_config=cto.OpLinearQuantizerConfig(mode="linear_symmetric", weight_threshold=2048)))
    ml.short_description = "RF-DETR-Seg (Roboflow, Apache-2.0): objetos COCO con su máscara"
    ml.save(a.out); print("guardado", a.out)


if __name__ == "__main__":
    main()
