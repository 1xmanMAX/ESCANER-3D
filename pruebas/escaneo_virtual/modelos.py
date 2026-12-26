"""Compara modelos de profundidad foto a foto y en la malla; en la escena «escritorio», además, las ondas de las pantallas.
  python modelos.py <captura> --nucleo libescaner_core.so --promptda-repo PromptDA --modelos "actual=pesos.ckpt,grande=vitl:pesos_l.ckpt,guiada=dav2" [--salida carpeta]
`dav2` es Depth Anything V2 Small (Apache-2.0, por transformers): da la forma sin escala, y una recta por zonas entre su disparidad y la del LiDAR
le pone los metros. `dav2:N` cambia el tamaño de la zona (σ en píxeles del LiDAR, 16). `x+actual=dav2:8` promedia con la red `actual`. Después, `zonas.py <salida>/<captura> nombre,…` mide las mallas."""
import argparse, shutil
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("prompt_malla.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("prompt_malla.py")), "exec"))


def guiada(disp, l, c, sigma):
    """disp: disparidad relativa de la red (h, w). Ajuste local 1/z = a·disp + b con pesos gaussianos, solo donde el LiDAR es fiable y no hay canto."""
    h, w = disp.shape; q = np.asarray(Image.fromarray(disp).resize((256, 192), Image.BOX)); q0 = q.mean(); s = q.std() + 1e-9; q = (q - q0) / s
    m = ((l > 0) & (c >= 1) & ~cantos(l)).astype(np.float64); y = np.where(l > 0, 1 / np.maximum(l, 1e-3), 0)
    G = lambda v: ndimage.gaussian_filter(m * v, sigma, mode="constant"); g = lambda v: (m * v).sum() / m.sum()
    A = max(((g(q * y) - g(q) * g(y)) / (g(q * q) - g(q) ** 2)), 1e-3); B = g(y) - A * g(q)  # toda la foto; manda donde la zona no tiene relieve
    n = G(1.0) + 1e-6; mq, my = G(q) / n, G(y) / n; cov, var = G(q * y) / n - mq * my, G(q * q) / n - mq**2; k = 0.02
    a = np.maximum((cov + k * A) / (var + k), 0.2 * A); b = np.where(G(1.0) > 1e-3, my - a * mq, B); a = np.where(G(1.0) > 1e-3, a, A)
    sube = lambda v: np.asarray(Image.fromarray(v.astype(np.float32)).resize((w, h), Image.BILINEAR)); d = sube(a) * (disp - q0) / s + sube(b)
    return np.where(d > 0.1, 1 / np.maximum(d, 0.1), 0).astype(np.float32)


def dav2():
    import torch
    from transformers import AutoModelForDepthEstimation
    net = AutoModelForDepthEstimation.from_pretrained("depth-anything/Depth-Anything-V2-Small-hf").eval(); media, desv = (torch.tensor(v).view(1, 3, 1, 1) for v in ((.485, .456, .406), (.229, .224, .225)))

    def f(foto):
        x = (torch.from_numpy(foto.copy()).permute(2, 0, 1)[None].float() / 255 - media) / desv
        with torch.no_grad(): return net(pixel_values=x).predicted_depth[0].numpy().astype(np.float32)
    return f


def ondas_foto(x, g, T, k, P):
    """Desviación (mm) de la profundidad respecto a su propio plano en cada pantalla: lo que se ve ondulado, aunque esté corrida."""
    h, w = g.shape; v, u = np.mgrid[0:h, 0:w] + 0.5; r = np.stack([(u - k[2]) / k[0], (v - k[3]) / k[1], np.ones((h, w))], -1); X = r * g[..., None] @ T[:3, :3].T + T[:3, 3]; out = []
    for c, a, b in P:
        la, lb = np.linalg.norm(a), np.linalg.norm(b); n = np.cross(a, b) / (la * lb); d = X - c
        m = (np.abs(d @ a / la) < .85 * la) & (np.abs(d @ b / lb) < .85 * lb) & (np.abs(d @ n) < .003) & (g > 0) & (x > 0); cam = T[:3, 3] - c
        if m.sum() < 2000 or abs(cam @ n) / np.linalg.norm(cam) < 0.3: out.append(np.nan); continue
        q = (r[m] * x[m][:, None]) @ T[:3, :3].T + T[:3, 3] - c; A = np.c_[q @ a / la, q @ b / lb, np.ones(len(q))]; e = q @ n
        out.append(1000 * (e - A @ np.linalg.lstsq(A, e, rcond=None)[0]).std())
    return out


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("captura"); ap.add_argument("--nucleo", required=True); ap.add_argument("--promptda-repo"); ap.add_argument("--modelos", required=True); ap.add_argument("--salida", default=".")
ap.add_argument("--voxel", type=float, default=0.005); ap.add_argument("--cada", type=int, default=1, help="usar una de cada N fotos")
if __name__ == "__main__":
    a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = 0.5, 150, -1; L = core(a.nucleo); D = Path(a.captura); S = Path(a.salida) / D.name; S.mkdir(parents=True, exist_ok=True)
    k, poses, depths, photos, arkit, fuentes = carga(D, S, L); lidar, conf = fuentes["LiDAR"]; usa = range(0, len(photos), a.cada)
    P = np.load(D / "pantallas.npy").astype(float) if (D / "pantallas.npy").exists() else []; gt = np.load(D / "verdad.npz")["triangulos"].reshape(-1, 3); caja = gt.min(0) - 0.005, gt.max(0) + 0.005; caja[0][1] = 0.0015 if len(P) else 0.012
    for f in ("pantallas.npy", "verdad.npz"): (D / f).exists() and shutil.copy(D / f, S / f)
    for nombre, que in [("LiDAR", None)] + [x.split("=") for x in a.modelos.split(",")]:
        t0 = time.time()
        if que is None:
            prof, cs = [lidar[i] for i in usa], [conf[i] for i in usa]
        else:
            cache = S / f"red_{'dav2' if que.startswith('dav2') else nombre}_{a.cada}.npy"
            if not cache.exists():
                if que.startswith("dav2"):
                    f = dav2(); cruda = [f(photos[i]) for i in usa]
                else:
                    sys.path.insert(0, a.promptda_repo); from promptda.promptda import PromptDA
                    enc, pesos = que.split(":") if ":" in que else ("vits", que); net = PromptDA(enc, pesos).eval(); cruda = [red(L, net, photos[i], lidar[i], conf[i]) for i in usa]
                np.save(cache, np.stack(cruda)); print(f"{nombre}: {(time.time() - t0) / len(usa):.1f} s por foto en esta CPU", flush=True)
            cruda = np.load(cache)
            if que.startswith("dav2"): cruda = [guiada(x, lidar[i], conf[i], float(que.split(":")[1]) if ":" in que else 16.0) for x, i in zip(cruda, usa)]
            if "+" in nombre:  # media de disparidades con la red de ese nombre, ya calculada: «guiada+actual=dav2:8»
                otra = np.load(S / f"red_{nombre.split('+')[1]}_{a.cada}.npy", mmap_mode="r"); cruda = [np.where((x > 0) & (y > 0), 2 / (1 / np.maximum(x, .01) + 1 / np.maximum(y, .01)), 0).astype(np.float32) for x, y in zip(cruda, otra)]
            prof = [como_la_app(L, x, lidar[i], conf[i]) for x, i in zip(cruda, usa)]; cs = [np.asarray(Image.fromarray(conf[i]).resize((1008, 756), 0)) for i in usa]
        e, o = Error(caja, k), []
        for x, i in zip(prof, usa):
            e.suma(x, depths[i], poses[i]); h, w = depths[i].shape
            o.append(ondas_foto(x if x.shape == (h, w) else x[((np.arange(h) + .5) * x.shape[0] / h).astype(int)][:, ((np.arange(w) + .5) * x.shape[1] / w).astype(int)], depths[i], poses[i], k, P))
        r = e.resumen(); on = np.nanmedian(np.array(o), 0) if len(P) else []
        print(f"{nombre:16s} por foto: " + "  ".join(f"{z} {q['medio']:.1f}/{q['mediano']:.1f} mm" for z, q in r.items()) + ("  ondas " if len(P) else "") + " ".join(f"{n} {v:.1f}" for n, v in zip(("portátil", "monitor", "tableta"), on)), flush=True)
        v, t, c = scan(L, [(d, q, photos[i], arkit[i]) for d, q, i in zip(prof, cs, usa)], k, a.voxel, S / f"malla_{nombre}.ply"); np.savez(S / f"malla_{nombre}.npz", v=v, t=t, c=c)
        m = medidor(D, depths, poses, k, a.voxel)(v, t); print(f"{nombre:16s} malla: forma {m['forma_medio']:.2f}/{m['forma_p95']:.2f} mm  a 5 mm {m['forma_cub5']:.1f} %, a 2 mm {m['forma_cub2']:.1f} %", flush=True)
