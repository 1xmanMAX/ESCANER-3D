"""Pico de memoria, velocidad y error de variantes de PromptDA en Core ML. Solo en un Mac.
  python medir_memoria.py --work .work --models <carpeta con *.mlpackage>
Cada medida va en un proceso aparte: el pico es el del proceso (`phys_footprint`, lo que iOS mira para cerrar una app)."""
import argparse
import ctypes
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("--work", type=Path, required=True); ap.add_argument("--models", type=Path, required=True); ap.add_argument("--uno")
a = ap.parse_args()
UNITS = ["CPU_AND_GPU", "CPU_AND_NE", "ALL"]


def footprint():
    """(actual, máximo) en MB, de proc_pid_rusage(RUSAGE_INFO_V4)."""
    buf = (ctypes.c_uint64 * 64)()
    ctypes.CDLL("/usr/lib/libproc.dylib").proc_pid_rusage(os.getpid(), 4, ctypes.byref(buf))
    v = buf[2:]  # tras los 16 bytes de ri_uuid
    return v[7] / 2**20, v[28] / 2**20


def inputs(h, w):
    import numpy as np
    from PIL import Image
    d = np.load(a.work / "entrada.npz")
    return {"image": Image.fromarray(d["rgb"]).resize((w, h), Image.BOX), "prompt": d["prompt"]}


if a.uno:
    import coremltools as ct
    path, units = a.uno.split("|")
    h, w = map(int, Path(path).stem.split("_")[-1].split("x"))
    x, before = inputs(h, w), footprint()[0]
    t = time.time(); m = ct.models.MLModel(path, compute_units=getattr(ct.ComputeUnit, units)); m.predict(x); load = time.time() - t
    first = footprint()
    t = time.time()
    for _ in range(3): out = m.predict(x)["depth"][0, 0]
    ms = (time.time() - t) / 3e-3
    import numpy as np
    from PIL import Image
    d = np.load(a.work / "entrada.npz"); ref = d["ref"]
    if out.shape != ref.shape: out = np.asarray(Image.fromarray(out.astype("f4")).resize(ref.shape[::-1], Image.BILINEAR))
    e = np.abs(out - ref) * float(d["rango"]) * 1e3
    now = footprint()
    print("@@" + json.dumps(dict(antes=round(before), tras_una=round(first[0]), ahora=round(now[0]), pico=round(now[1]), carga_s=round(load, 1), ms=round(ms), mm=round(float(e.mean()), 2), p99=round(float(np.percentile(e, 99)), 1))))
    sys.exit()

import numpy as np
import torch
sys.path[:0] = [str(Path(__file__).parent / "escdepth"), str(a.work / "PromptDA")]
from data import ProceduralRooms
from model import fill_holes
from promptda.promptda import PromptDA
b = ProceduralRooms(3, 756, 1008, seed=5, train=False)[0]
rgb = (b["image"].permute(1, 2, 0).numpy() * 255).round().astype(np.uint8)
lidar = fill_holes(b["lidar"][None], b["lidar"][None] > 0); lo, hi = float(lidar.min()), float(lidar.max())
with torch.no_grad():
    ref = PromptDA("vits", str(a.work / "prompt-depth-anything-vits.ckpt")).eval()(torch.from_numpy(rgb.copy()).permute(2, 0, 1)[None].float() / 255, lidar)[0, 0].numpy()
np.savez(a.work / "entrada.npz", rgb=rgb, prompt=((lidar - lo) / (hi - lo)).numpy().astype("f4"), ref=(ref - lo) / (hi - lo), rango=hi - lo)
print("memoria en MB; mm frente a PyTorch a 756x1008")
for p in sorted(a.models.glob("*.mlpackage")):
    for u in UNITS:
        r = subprocess.run([sys.executable, __file__, "--work", a.work, "--models", a.models, "--uno", f"{p}|{u}"], capture_output=True, text=True)
        line = [x for x in r.stdout.splitlines() if x.startswith("@@")]
        print(f"{p.stem:28} {u:12}", line[0][2:] if line else f"FALLA (código {r.returncode}) {r.stderr[-300:]}", flush=True)
