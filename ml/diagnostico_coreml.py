"""Diagnóstico temporal: dónde se separa PromptDA en Core ML del original."""
import sys
from pathlib import Path
import coremltools as ct, numpy as np, torch
import torch.nn.functional as F
H = Path(__file__).parent; W = H / ".work"
sys.path[:0] = [str(H / "escdepth"), str(H / "promptda"), str(W / "PromptDA")]
from convert_coreml import PromptDACoreML
from data import ProceduralRooms
from model import fill_holes
from promptda.promptda import PromptDA
h, w = 756, 1008
b = ProceduralRooms(3, h, w, seed=5, train=False)[0]
img = b["image"][None].contiguous().clone(); lid = fill_holes(b["lidar"][None], b["lidar"][None] > 0)
prm = ((lid - lid.min()) / (lid.max() - lid.min())).contiguous().clone()

class Parts(PromptDACoreML):
    def forward(self, image, prompt):
        m = self.m; x = (image - m._mean) / m._std
        f = m.pretrained.get_intermediate_layers(x, m.model_config["layer_idxs"], return_class_token=True)
        d = m.depth_head; s = d.scratch; maps = []
        for i, (t, _) in enumerate(f):
            maps.append(d.resize_layers[i](d.projects[i](t.permute(0, 2, 1).reshape(1, t.shape[-1], self.ph, self.pw))))
        r = [s.layer1_rn(maps[0]), s.layer2_rn(maps[1]), s.layer3_rn(maps[2]), s.layer4_rn(maps[3])]
        p4 = s.refinenet4(r[3], size=r[2].shape[2:], prompt_depth=prompt)
        p3 = s.refinenet3(p4, r[2], size=r[1].shape[2:], prompt_depth=prompt)
        p2 = s.refinenet2(p3, r[1], size=r[0].shape[2:], prompt_depth=prompt)
        p1 = s.refinenet1(p2, r[0], prompt_depth=prompt)
        o1 = s.output_conv1(p1)
        up = F.interpolate(o1, (self.h, self.w), mode="bilinear", align_corners=True)
        small = [F.interpolate(prompt, q.shape[2:], mode="bilinear", align_corners=False) for q in (r[3], r[2], r[1], r[0])]
        return (*(t for t, _ in f), *maps, *small, p4, p3, p2, p1, o1, up, s.output_conv2(up))
names = [f"vit{i}" for i in range(4)] + [f"mapa{i}" for i in range(4)] + [f"lidar{i}" for i in range(4)] + ["p4", "p3", "p2", "p1", "conv1", "ampliado", "final"]
net = Parts(PromptDA("vits", str(W / "prompt-depth-anything-vits.ckpt")).eval(), h, w).eval()
with torch.no_grad():
    ref = [t.numpy() for t in net(img, prm)]
    prog = torch.export.export(net, (img, prm)).run_decompositions({})
for prec in (ct.precision.FLOAT32, ct.precision.FLOAT16):
    ml = ct.convert(prog, inputs=[ct.TensorType(name="image", shape=img.shape), ct.TensorType(name="prompt", shape=prm.shape)],
                    outputs=[ct.TensorType(name=n) for n in names], minimum_deployment_target=ct.target.iOS17, compute_precision=prec,
                    compute_units=ct.ComputeUnit.CPU_ONLY, convert_to="mlprogram")
    out = ml.predict({"image": img.numpy(), "prompt": prm.numpy()})
    print("==", prec)
    for n, r in zip(names, ref):
        e = np.abs(out[n].astype(np.float32).reshape(r.shape) - r)
        print(f"RESULTADO {n:9s} error relativo {e.mean() / np.abs(r).mean() * 100:8.3f} %  máximo {e.max():9.4f}  (valores hasta {np.abs(r).max():.1f})")
