"""Una red multivista solo con fotos, en su propio proceso (lo llama sin_poses.py): python red_fotos.py da3-base <pesos> <código> <lado> fotos.npy salida.npz → T cámara a mundo, f en píxeles de la foto, d, c"""
import resource, sys, time, types
from pathlib import Path

import numpy as np
from PIL import Image

src = Path(__file__).with_name("multivista.py").read_text(); exec(src[src.index("def apano"):src.rindex("\nif __name__")])
nombre, pesos, codigo, lado, entra, sale = sys.argv[1:]; sys.path.insert(0, codigo); apano(); a = types.SimpleNamespace(nombre=nombre, pesos=pesos, lado=int(lado), exacto=False); fo = np.load(entra)
if nombre.startswith("vggtmu"):  # VGGT-μ (Dillén, Nordström y otros, 2026; MIT, codificador DINOv3): poses en metros y focal, sin profundidad
    import torch
    from vggtmu import VGGTMu, load_images
    m = VGGTMu.from_pretrained(pesos); x = load_images([Image.fromarray(f) for f in fo], resolution=int(lado)); cond = None
    if nombre == "vggtmu-focal": from vggtmu import build_conditioning; n, (hx, wx) = len(fo), x.shape[-2:]; f_ = float(np.load(Path(entra).with_name("focal.npy"))) * wx / fo.shape[2]; K = torch.tensor([[f_, 0, wx / 2], [0, f_, hx / 2], [0, 0, 1]]).expand(1, n, 3, 3); cond = build_conditioning(torch.eye(4).expand(1, n, 4, 4), K, (hx, wx), torch.zeros(1, n, dtype=torch.bool), torch.ones(1, n, dtype=torch.bool))
    t = time.time()
    with torch.inference_mode(): o = {q: v.float().numpy() for q, v in m.predict(x[None], cond).items()}
    t = time.time() - t; E = np.tile(np.eye(4), (len(fo), 1, 1)); E[:, :3] = o["extrinsics"][0]; E[:, :3, 3] *= float(o["scale"][0]); np.savez(sale, T=np.linalg.inv(E), f=float(np.median(o["intrinsics"][0, :, 0, 0])) * fo.shape[2] / x.shape[-1], s=t, conf=o["confidence"][0])
else: d, c, T, ks, t = corre_da3(a, list(fo), None, None, None); np.savez(sale, T=T, f=np.median(ks[:, 0, 0]) * fo.shape[2] / d.shape[2], s=t, d=d.astype(np.float16), c=c.astype(np.float16))
print(nombre, len(fo), "fotos", round(t), "s", round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6, 1), "GB")
