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

import time
net = PromptDACoreML(PromptDA("vits", str(W / "prompt-depth-anything-vits.ckpt")).eval(), h, w).eval()
span = float(lid.max() - lid.min()) * 1000
with torch.no_grad():
    ref = net(img, prm).numpy()
    prog = torch.export.export(net, (img, prm)).run_decompositions({})
NORM = {"layer_norm", "reduce_mean", "reduce_sum", "reduce_sum_square", "reduce_l2_norm", "softmax"}
MUL = {"matmul", "linear", "scaled_dot_product_attention"}
CONV = {"conv", "conv_transpose"}
UP = {"resize_bilinear", "upsample_bilinear", "resize", "crop_resize"}
ADD = {"add", "sub", "mul", "real_div", "gelu", "relu", "sigmoid"}
tests = {"todo fp16": set(), "normas fp32": NORM, "matmul fp32": MUL, "normas+matmul fp32": NORM | MUL, "conv fp32": CONV,
         "ampliaciones fp32": UP, "conv+ampliaciones fp32": CONV | UP, "sumas fp32": ADD, "conv+ampl+sumas fp32": CONV | UP | ADD}
ops = None
for name, keep in tests.items():
    from coremltools.converters.mil.mil.passes.defs.quantization import FP16ComputePrecision
    seen = {}
    def sel(op, keep=keep):
        seen[op.op_type] = seen.get(op.op_type, 0) + 1
        return op.op_type not in keep
    ml = ct.convert(prog, inputs=[ct.TensorType(name="image", shape=img.shape), ct.TensorType(name="prompt", shape=prm.shape)],
                    outputs=[ct.TensorType(name="depth")], minimum_deployment_target=ct.target.iOS17,
                    compute_precision=ct.transform.FP16ComputePrecision(op_selector=sel), compute_units=ct.ComputeUnit.ALL, convert_to="mlprogram")
    if ops is None:
        ops = seen; print("RESULTADO operaciones", ops)
    for unit in (ct.ComputeUnit.CPU_ONLY, ct.ComputeUnit.CPU_AND_GPU):
        ml.save("/tmp/d.mlpackage"); m = ct.models.MLModel("/tmp/d.mlpackage", compute_units=unit)
        t = time.time(); d = m.predict({"image": img.numpy(), "prompt": prm.numpy()})["depth"]
        e = np.abs(d.reshape(ref.shape) - ref) * span
        print(f"RESULTADO {name:24s} {unit.name:12s} media {e.mean():7.2f} mm  p99 {np.percentile(e, 99):7.2f}  sesgo {(d.reshape(ref.shape) - ref).mean() * span:7.2f}  {time.time() - t:.1f} s", flush=True)
