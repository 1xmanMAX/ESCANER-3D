"""Una red multivista solo con fotos, en su propio proceso (lo llama sin_poses.py): python red_fotos.py da3-base <pesos> <código> <lado> fotos.npy salida.npz → T cámara a mundo, f en píxeles de la foto, d, c"""
import resource, sys, time, types
from pathlib import Path

import numpy as np
from PIL import Image

src = Path(__file__).with_name("multivista.py").read_text(); exec(src[src.index("def apano"):src.rindex("\nif __name__")])
nombre, pesos, codigo, lado, entra, sale = sys.argv[1:]; sys.path.insert(0, codigo); apano(); a = types.SimpleNamespace(nombre=nombre, pesos=pesos, lado=int(lado), exacto=False); fo = np.load(entra)
d, c, T, ks, t = corre_da3(a, list(fo), None, None, None); np.savez(sale, T=T, f=np.median(ks[:, 0, 0]) * fo.shape[2] / d.shape[2], s=t, d=d.astype(np.float16), c=c.astype(np.float16)); print(nombre, len(fo), "fotos", round(t), "s", round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6, 1), "GB")
