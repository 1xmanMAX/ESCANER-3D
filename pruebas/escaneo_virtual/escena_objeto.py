"""Un OBJETO de cerca como escena de gaussianas: ¿basta entrenar a 640 o hace falta el tamaño completo? Misma semilla, poses («colocar») y fotos apartadas; se mide pintando a 1.280, en toda la foto y en el recorte del objeto.
  python escena_objeto.py <…/MobileBrick/test/audi> <trabajo> --coloca examples/coloca --escena examples/escena [--lados 640,0]
MobileBrick (ver mobilebrick.py): solo para medir, nunca en el repositorio. Una de cada ocho fotos se aparta, y con ella los puntos y colores que solo ella daría. Deja en <trabajo>/ver las tres versiones de cada recorte."""
import argparse, json, os, shutil, subprocess
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import uniform_filter

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("objeto"); ap.add_argument("trabajo"); ap.add_argument("--coloca", required=True); ap.add_argument("--escena", required=True); ap.add_argument("--nivel", default="1"); ap.add_argument("--lados", default="640,0"); ap.add_argument("--pinta", default="1280"); a = ap.parse_args()
D, S = Path(a.objeto), Path(a.trabajo).resolve(); fotos = sorted((D / "image").glob("*.jpg")); shutil.rmtree(S / "todas", ignore_errors=True); (S / "todas/images").mkdir(parents=True); [shutil.copy(f, S / "todas/images") for f in fotos]; w, h = Image.open(fotos[0]).size
try:
    import hashlib, torch, lpips, torchvision
    # El AlexNet oficial de PyTorch viene en un formato antiguo que la carga segura ya no admite: solo se abre si su huella es la que lleva en el nombre.
    u = torchvision.models.AlexNet_Weights.IMAGENET1K_V1.url; p_ = Path(torch.hub.get_dir()) / "checkpoints" / u.split("/")[-1]; p_.parent.mkdir(parents=True, exist_ok=True)
    if not p_.exists(): torch.hub.download_url_to_file(u, str(p_), hash_prefix="7be5be79", progress=False)
    assert hashlib.sha256(p_.read_bytes()).hexdigest().startswith("7be5be79"), "AlexNet: la huella no coincide"
    red = lpips.LPIPS(net="alex", pretrained=False, pnet_rand=True, verbose=False); red.load_state_dict(torch.load(Path(lpips.__file__).parent / "weights/v0.1/alex.pth", weights_only=False, map_location="cpu"), strict=False); q_ = torchvision.models.alexnet(); q_.load_state_dict(torch.load(p_, weights_only=False, map_location="cpu")); capas = [m for m in q_.features if isinstance(m, torch.nn.Conv2d)]
    for m, x in zip([m for m in red.net.modules() if isinstance(m, torch.nn.Conv2d)], capas): m.load_state_dict(x.state_dict())
    red.eval(); x_ = torch.rand(1, 3, 64, 64) * 2 - 1; assert float(red(x_, x_)) == 0 and .3 < float(red(x_, -torch.ones_like(x_))) < 3
except ImportError: red = None


def nota(x, y):
    x, y = (np.asarray(v).astype(np.float64) / 255 for v in (x, y)); psnr = -10 * np.log10(max(((x - y) ** 2).mean(), 1e-10)); m = lambda v: uniform_filter(v, (7, 7, 0)); a_, b_ = m(x), m(y); va, vb, ab = m(x * x) - a_ * a_, m(y * y) - b_ * b_, m(x * y) - a_ * b_; ssim = (((2 * a_ * b_ + 1e-4) * (2 * ab + 9e-4)) / ((a_**2 + b_**2 + 1e-4) * (va + vb + 9e-4))).mean(); l = np.nan
    if red is not None:
        with torch.no_grad(): t = lambda v: torch.from_numpy(v).permute(2, 0, 1)[None].float() * 2 - 1; l = float(red(t(x), t(y)))
    return psnr, ssim, l


r = subprocess.run([a.coloca, "carpeta=1", str(S / "todas"), str(w * .78)], capture_output=True, text=True, env=os.environ | {"ESC_PISTAS": "1"}); print(r.stdout.strip(), r.stderr[-200:], flush=True); assert r.returncode == 0
O = S / "todas/sparse/0"; cab = {l.split()[9]: l for l in (O / "images.txt").read_text().splitlines() if len(l.split()) >= 10 and l[0] != "#"}; nombres = [f.name for f in fotos]; k = float((O / "cameras.txt").read_text().split()[4]); van = [i for i, n in enumerate(nombres) if n in cab]; prueba = van[4::8]; entrena = [i for i in van if i not in prueba]
P = np.array([l.split()[1:4] for l in (O / "points3D.txt").read_text().splitlines()], float); P = P[[len(set(map(int, l.split())) & set(entrena)) >= 2 for l in (O / "pistas.txt").read_text().splitlines()]]
col, mejor = np.full((len(P), 3), 128), np.full(len(P), np.inf)
for i in entrena:  # el color de cada punto, de la foto de entrenar que lo ve más centrado
    x = cab[nombres[i]].split(); q = np.array(x[1:5], float); a_, b, c, d = q / np.linalg.norm(q); R = np.array([[1 - 2 * (c * c + d * d), 2 * (b * c - a_ * d), 2 * (b * d + a_ * c)], [2 * (b * c + a_ * d), 1 - 2 * (b * b + d * d), 2 * (c * d - a_ * b)], [2 * (b * d - a_ * c), 2 * (c * d + a_ * b), 1 - 2 * (b * b + c * c)]])
    p = P @ R.T + np.array(x[5:8], float); z = np.where(p[:, 2] > 1e-3, p[:, 2], 1); u = np.stack([k * p[:, 0] / z + w / 2, k * p[:, 1] / z + h / 2], 1); l = np.hypot(u[:, 0] - w / 2, u[:, 1] - h / 2); e = (p[:, 2] > 1e-3) & (u >= 0).all(1) & (u[:, 0] < w) & (u[:, 1] < h) & (l < mejor); im = np.asarray(Image.open(fotos[i]).convert("RGB")); col[e] = im[u[e, 1].astype(int), u[e, 0].astype(int)]; mejor[e] = l[e]
for c, q in (("entrena", entrena), ("prueba", prueba)):
    C = S / c; shutil.rmtree(C, ignore_errors=True); (C / "images").mkdir(parents=True); (C / "sparse/0").mkdir(parents=True); [shutil.copy(fotos[i], C / "images") for i in q]; shutil.copy(O / "cameras.txt", C / "sparse/0"); (C / "sparse/0/images.txt").write_text("".join(cab[nombres[i]] + "\n\n" for i in q)); (C / "sparse/0/points3D.txt").write_text("".join(f"{i + 1} {p[0]} {p[1]} {p[2]} {c_[0]} {c_[1]} {c_[2]} 1\n" for i, (p, c_) in enumerate(zip(P, col))))
print(f"{len(entrena)} fotos para entrenar, {len(prueba)} apartadas ({', '.join(nombres[i][:-4] for i in prueba)}), {len(P)} puntos", flush=True); (S / "ver").mkdir(exist_ok=True); todo = {}
for lado in a.lados.split(","):
    E = S / f"n{a.nivel}_{lado}"; r = subprocess.run([a.escena, str(S / "entrena"), str(S / "prueba"), str(E), f"nivel={a.nivel}", f"lado={lado}", f"pinta={a.pinta}"], capture_output=True, text=True); (E / "memoria.txt").write_text(r.stderr); assert r.returncode == 0, r.stderr[-2000:]; m = []
    for i in prueba:
        y = Image.open(E / "pinta" / nombres[i].replace(".jpg", ".png")); x = Image.open(fotos[i]).convert("RGB").resize(y.size, Image.LANCZOS); g = np.asarray(Image.open(D / "mask" / nombres[i].replace(".jpg", ".png")).convert("L").resize(y.size, Image.NEAREST)) > 0; v, u = np.nonzero(g); c = (max(0, u.min() - 8), max(0, v.min() - 8), min(y.size[0], u.max() + 9), min(y.size[1], v.max() + 9)); xo, yo = x.crop(c), y.crop(c); m.append(nota(x, y) + nota(xo, yo)); xo.save(S / "ver" / f"{nombres[i][:-4]}_foto.png"); yo.save(S / "ver" / f"{nombres[i][:-4]}_{lado}.png")
    todo[lado] = np.array(m).tolist(); m = np.mean(m, 0); print(f"lado {lado}: {r.stdout.strip()}\n   toda la foto PSNR {m[0]:.2f}, SSIM {m[1]:.3f}, LPIPS {m[2]:.3f}; objeto PSNR {m[3]:.2f}, SSIM {m[4]:.3f}, LPIPS {m[5]:.3f}", flush=True)
(S / "notas.json").write_text(json.dumps(todo)); print("FIN")
