"""Ejecuta en un Mac los tres modelos de convert_coreml.py, como la app (uno detrás de otro) y en sus dos funciones, apaisada y vertical, y los compara
con PyTorch y con la verdad.
  python comprobar_coreml.py --codigo Depth-Anything-3/src --pesos DA3-BASE --nombre da3-base --modelos carpeta --vistas 8 [--sufijo _8b] [--unidades CPU_AND_GPU CPU_AND_NE]
La escena es inventada (una esfera y una caja con dibujo sobre un suelo), así que no hacen falta fotos. Cada medida va en un proceso aparte: el
pico es el del proceso (`phys_footprint`, lo que mira iOS para cerrar una app). Sale con error si pasa de 2,5 GB o se aparta más del 1 %."""
import argparse, ctypes, gc, json, os, subprocess, sys, tempfile, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--codigo", required=True); ap.add_argument("--pesos", required=True); ap.add_argument("--nombre", required=True); ap.add_argument("--modelos", type=Path, required=True); ap.add_argument("--vistas", type=int, default=8)
ap.add_argument("--sufijo", default=""); ap.add_argument("--funciones", nargs="+", default=["apaisada", "vertical"]); ap.add_argument("--unidades", nargs="+", default=["CPU_AND_GPU", "CPU_AND_NE", "CPU_ONLY"]); ap.add_argument("--solo-escena", action="store_true", help="sin Core ML: comprueba en cualquier máquina la escena y PyTorch"); ap.add_argument("--uno"); ap.add_argument("--trabajo", type=Path)
a = ap.parse_args()


def memoria():
    """(ahora, máximo) en MB, de proc_pid_rusage(RUSAGE_INFO_V4), como ml/medir_memoria.py."""
    b = (ctypes.c_uint64 * 64)(); ctypes.CDLL("/usr/lib/libproc.dylib").proc_pid_rusage(os.getpid(), 4, ctypes.byref(b)); v = b[2:]; return v[7] / 2**20, v[28] / 2**20


def escena(n, H=378, W=504):
    """Fotos (n×H×W×3, uint8), poses cámara→mundo de OpenCV, (fx, fy) y profundidad exacta."""
    f, F_, T_, D_ = 380.0, [], [], []; y, x = np.mgrid[0:H, 0:W] + 0.5
    for i in range(n):
        g = np.radians(-35 + 70 * i / max(n - 1, 1)); o = np.array([0.9 * np.sin(g), 0.55, 0.9 * np.cos(g)]); z = np.array([0, 0.1, 0]) - o; z /= np.linalg.norm(z); d = np.cross(z, [0, 1, 0]); d /= np.linalg.norm(d); R = np.stack([d, np.cross(z, d), z], 1)
        r = np.stack([(x - W / 2) / f, (y - H / 2) / f, np.ones_like(x)], -1) @ R.T; t = np.where(r[..., 1] < 0, -o[1] / np.minimum(r[..., 1], -1e-9), 6.0); t = np.minimum(t, 6.0); q = o + r * t[..., None]; col = 0.55 + 0.25 * np.sign(np.sin(q[..., 0] * 40) * np.sin(q[..., 2] * 40)) + 0.1 * np.sin(q[..., 0] * 130 + q[..., 2] * 90); luz = np.ones_like(t)
        c = o - [-0.15, 0.12, 0]; A, B, C = (r * r).sum(-1), r @ c, c @ c - 0.12**2; s = B * B - A * C; e = np.where(s > 0, (-B - np.sqrt(np.maximum(s, 0))) / A, 9); m = (e > 0) & (e < t); t = np.where(m, e, t); n_ = (o + r * t[..., None] - [-0.15, 0.12, 0]) / 0.12; u = np.arctan2(n_[..., 0], n_[..., 2]); col = np.where(m, 0.5 + 0.3 * np.sin(u * 12) * np.cos(n_[..., 1] * 11), col); luz = np.where(m, 0.6 + 0.4 * np.clip(n_ @ [0.4, 0.8, 0.45], 0, 1), luz)
        lo, hi = np.array([0.08, 0, -0.12]), np.array([0.28, 0.2, 0.1]); p, q = (lo - o) / r, (hi - o) / r; e0, e1 = np.minimum(p, q), np.maximum(p, q); e = e0.max(-1); m = (e < e1.min(-1)) & (e > 0) & (e < t); t = np.where(m, e, t); eje = e0.argmax(-1); q = o + r * t[..., None]; col = np.where(m, 0.5 + 0.35 * np.sin(q @ [70, 45, 25]) * np.cos(q @ [20, -60, 50]), col); luz = np.where(m, np.array([0.75, 1.0, 0.9])[eje], luz)
        F_.append((np.clip(np.stack([col * luz, col * luz * 0.9, luz * (0.8 - 0.4 * col)], -1), 0, 1) * 255).astype(np.uint8)); T = np.eye(4); T[:3, :3], T[:3, 3] = R, o; T_.append(T); D_.append(t)
    return np.stack(F_), np.stack(T_), (f, f), np.stack(D_).astype(np.float32)


def compara(d, v):
    m = (v < 1.6) & np.isfinite(d); e = d[m] / v[m]; s = np.median(e); return 100 * abs(s - 1), 100 * np.median(np.abs(e / s - 1))


if a.uno:
    import coremltools as ct
    from PIL import Image
    z = np.load(a.trabajo / "entrada.npz"); n = a.vistas; funcion, a.uno = a.uno.split("|"); u = getattr(ct.ComputeUnit, a.uno); ini, t0, seg = memoria()[0], time.time(), {}
    abre = lambda q: ct.models.MLModel(str(a.modelos / f"{a.nombre.upper()}_{q}{a.sufijo}.mlpackage"), compute_units=u, function_name=funcion)
    def tramo(q, f):  # cada modelo se suelta antes de abrir el siguiente
        t = time.time(); m = abre(q); f(m); t1 = time.time(); r = f(m); seg[q] = (round(t1 - t, 1), round(time.time() - t1, 2)); del m; gc.collect(); return r
    x = tramo("Fotos", lambda m: np.concatenate([m.predict({"foto": Image.fromarray(f)})["vectores"] for f in z["fotos"]]))
    r = tramo(f"Vistas{n}", lambda m: m.predict({"vectores": x.astype(np.float16), "poses": z["poses"].astype(np.float16)}))
    s = tramo("Cabeza", lambda m: np.concatenate([m.predict({f"rasgos{k}": r[f"rasgos{k}"][i : i + 1].astype(np.float16) for k in range(4)})["profundidad"] for i in range(n)]))
    np.savez(a.trabajo / f"sale_{a.uno}.npz", d=s, c=r["camaras"]); print(json.dumps(dict(pico=memoria()[1] - ini, tiempos=seg))); sys.exit()

import torch
from convert_coreml import Partida, carga, escala, poses_red

red = carga(a.codigo, a.pesos, a.nombre); mal = 0
for funcion in a.funciones:
    H, W = (378, 504) if funcion == "apaisada" else (504, 378); F_, T, k, V = escena(a.vistas, H, W); d, _ = Partida(red, H, W)(torch.from_numpy(F_).permute(0, 3, 1, 2).float() / 255, T, k); e = compara(d, V)
    print(f"{funcion}: PyTorch contra la verdad, escala {e[0]:.2f} % y resto {e[1]:.2f} %", flush=True); assert e[1] < 2, "la red no entiende la escena"
    if a.solo_escena: continue
    with tempfile.TemporaryDirectory() as t:
        np.savez(Path(t) / "entrada.npz", fotos=F_, poses=poses_red(T, k, H, W))
        for u in a.unidades:
            r = subprocess.run([sys.executable, __file__, *sys.argv[1:], "--uno", f"{funcion}|{u}", "--trabajo", t], capture_output=True, text=True)
            if r.returncode: print(f"{funcion}, {u}: ha fallado (código {r.returncode})\n{r.stderr[-800:]}"); mal += 1; continue
            i = json.loads(r.stdout.strip().splitlines()[-1]); z = np.load(Path(t) / f"sale_{u}.npz"); q = z["d"] * escala(z["c"].astype(float), T); v, w = compara(q, V), compara(q, d); bien = np.isfinite(q).all() and w[1] < 1 and w[0] < 1 and i["pico"] < 2500; mal += not bien
            print(f"{funcion}, {u}: {'bien' if bien else 'MAL'} · contra PyTorch, escala {w[0]:.2f} % y resto {w[1]:.2f} % · contra la verdad, {v[0]:.2f} y {v[1]:.2f} % · pico {i['pico']:.0f} MB · (abrir y primera, siguientes) en s: {i['tiempos']}", flush=True)
sys.exit(f"{mal} comprobaciones fallidas" if mal else 0)
