"""Monitores negros en UNA foto: ¿a qué distancia de su plano queda la profundidad, y cae el salto en el borde? Para la foto 3D y la 360.
  python monitores.py <carpeta con mm_13 …> <caras.json> --nucleo libescaner_core.so --promptda-repo PromptDA --ckpt vits.ckpt --moge MoGe --moge-pesos model.pt [--extra mapas/]
Capturas de mushroom.py (MuSHRoom, CC BY 4.0) con elementos.npz. Referencia: el plano que `elementos` saca de todas las fotos del puesto y el contorno puesto a mano, llevado a las demás fotos por ese plano.
El plano parte del LiDAR de muchas fotos, así que un error común a todas no se vería. MuSHRoom no da la confianza del LiDAR: «con hueco» pone a 0 lo que cae en la máscara de la pantalla (RF-DETR).
--extra: carpeta con <método>/<mm_N>_<foto>.npy (756×1008, metros) de otra red."""
import argparse, json, sys
from pathlib import Path

AQUI = Path(__file__).resolve(); _b = AQUI.with_name("bordes_personas.py").read_text().split("\nap = argparse")[0]
exec(compile(_b, str(AQUI.with_name("bordes_personas.py")), "exec"))
from PIL import ImageDraw


def giro_(T):
    """Cuartos de vuelta en sentido antihorario que dejan la foto derecha (mundo con y arriba); como en ml/elementos/mascaras.py."""
    x, y = (T[:3, :3].T @ [0, 1, 0])[:2]
    if np.hypot(x, y) <= .3: return 0
    return (0 if y <= 0 else 2) if abs(x) <= abs(y) else (3 if x < 0 else 1)


def llena(z, c):
    ok = (z > 0) & (c > 0); return vecino(z, ok) if ok.any() else z


def plano_de(z, M, k, L_):
    """Plano por RANSAC con lo que el LiDAR ve en la máscara de la pantalla (los puntos de L_ que caen dentro, sin sus saltos); None si no hay uno claro."""
    h, w = M.shape; hl, wl = L_.shape; m = np.asarray(Image.fromarray(M.astype(np.float32)).resize((wl, hl), Image.BOX)) > .9; v, u = np.nonzero(m & (L_ > 0) & ~cantos(L_))
    if len(v) < 40: return None
    d = L_[v, u]; q = np.stack([((u + .5) * w / wl - k[2]) / k[0], ((v + .5) * h / hl - k[3]) / k[1], np.ones(len(u))], 1); P = q * d[:, None]; rng = np.random.default_rng(0); mejor = 0, None
    for _ in range(400):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]; n = np.cross(b - a, c - a); s = np.linalg.norm(n)
        if s < 1e-6: continue
        n /= s; e = np.abs((P - a) @ n) < .008
        if e.sum() > mejor[0]: mejor = e.sum(), e
    if mejor[0] < .3 * len(P): return None
    c = P[mejor[1]].mean(0); n = np.linalg.svd(P[mejor[1]] - c)[2][2]; y, x = np.mgrid[0:h, 0:w] + .5; den = np.stack([(x - k[2]) / k[0], (y - k[3]) / k[1], np.ones((h, w))], -1) @ n; return np.where(np.abs(den) > .1, (c @ n) / np.where(np.abs(den) > .1, den, 1), 0).astype(np.float32)


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("capturas"); ap.add_argument("caras")
for x in ("--nucleo", "--promptda-repo", "--ckpt", "--moge", "--moge-pesos"): ap.add_argument(x, required=True)
ap.add_argument("--extra"); ap.add_argument("--da3", help="código de Depth Anything 3"); ap.add_argument("--da3-pesos", default="", help="nombre=carpeta,… p. ej. da3-small=pesos/DA3-SMALL: una sola foto, sin poses"); ap.add_argument("--imagen")
if __name__ == "__main__":
    from unittest.mock import MagicMock
    a = ap.parse_args(); a.objeto = False; L = core(a.nucleo); sys.path[:0] = [a.promptda_repo, a.moge]; CARAS = json.loads(Path(a.caras).read_text()); T_, ver, vistos = {}, [], set()
    for n in ("utils3d_moge", "utils3d", "pipeline"): sys.modules[n] = MagicMock()
    from promptda.promptda import PromptDA
    from moge.model.v2 import MoGeModel
    pda, mg = PromptDA("vits", a.ckpt).eval(), MoGeModel.from_pretrained(a.moge_pesos).eval()
    D3 = {}
    if a.da3:
        import types; sys.path.insert(0, a.da3); x = types.ModuleType("depth_anything_3.utils.export"); x.export = None; sys.modules.setdefault(x.__name__, x); src = AQUI.with_name("multivista.py").read_text(); exec(src[src.index("def apano"):src.index("def tiene_bf16")]); apano()
        from depth_anything_3.api import DepthAnything3
        from safetensors.torch import load_file
        for q in a.da3_pesos.split(","): n, p = q.split("="); m = DepthAnything3(model_name=n); m.load_state_dict(load_file(p + "/model.safetensors"), strict=False); D3[n] = m.eval()

    def da3(m, f):
        import torch
        with torch.no_grad(): z = m.inference([f], process_res=756).depth[0]
        return np.asarray(Image.fromarray(z.astype(np.float32)).resize(f.shape[1::-1], Image.BILINEAR))
    for num, R in CARAS.items():
        D = Path(a.capturas) / f"mm_{num}"; j = json.loads((D / "marcas.json").read_text()); z = np.load(D / "camaras.npz"); P, k = z["cam_a_mundo"], z["k"].astype(float); el = np.load(D / "elementos.npz"); li = np.load(D / "lidar_real.npz"); r = R[0]; c0, n0 = np.array(r["centro"]), np.array(r["n"])
        t0 = P[j["foto"]]; q = np.array(j["pantalla"], float); ray = np.stack([(q[:, 0] - k[2]) / k[0], (q[:, 1] - k[3]) / k[1], np.ones(len(q))], 1) @ t0[:3, :3].T; X = t0[:3, 3] + ray * (((c0 - t0[:3, 3]) @ n0) / (ray @ n0))[:, None]  # el contorno a mano, en el plano
        for i, t in enumerate(P):
            p = (X - t[:3, 3]) @ t[:3, :3]
            if (p[:, 2] < .25).any(): continue
            u = np.stack([k[0] * p[:, 0] / p[:, 2] + k[2], k[1] * p[:, 1] / p[:, 2] + k[3]], 1); v = t[:3, 3] - c0; cos = abs(v @ n0) / np.linalg.norm(v)
            if (u < 15).any() or (u[:, 0] > 993).any() or (u[:, 1] > 741).any() or cos < .35 or np.linalg.norm(v) > 2.2 or (v @ n0) * ((t0[:3, 3] - c0) @ n0) < 0: continue
            im = Image.new("L", (1008, 756)); ImageDraw.Draw(im).polygon([tuple(x) for x in u], fill=1); dentro = np.asarray(im) > 0
            if dentro.sum() < 8000: continue
            n_, c_ = t[:3, :3].T @ n0, (c0 - t[:3, 3]) @ t[:3, :3]; y, x = np.mgrid[0:756, 0:1008] + .5; den = np.stack([(x - k[2]) / k[0], (y - k[3]) / k[1], np.ones((756, 1008))], -1) @ n_; zp = np.where(np.abs(den) > .05, (c_ @ n_) / np.where(np.abs(den) > .05, den, 1), 9).astype(np.float32)
            foto = np.asarray(Image.open(D / f"foto_{i:03}.png").convert("RGB")); l, c = li["l"][i].copy(), li["c"][i].copy(); M = np.zeros((756, 1008), bool)
            for f, cl, m in zip(el["foto"], el["clase"], el["mascara"]):  # la pantalla que más coincide con esta
                if f == i and cl in (72, 73): m = np.asarray(Image.fromarray(m.astype(np.float32)).resize((1008, 756), Image.BILINEAR)) > 0; M = m if (m & dentro).sum() / max((m | dentro).sum(), 1) > max(.5, (M & dentro).sum() / max((M | dentro).sum(), 1)) else M
            h2 = np.asarray(Image.fromarray(ndimage.binary_dilation(M, iterations=6).astype(np.float32)).resize((256, 192), Image.BOX)) > .3; l2, c2 = np.where(h2, 0, l), np.where(h2, 0, c).astype(np.uint8); amp = lambda y_: np.asarray(Image.fromarray(np.asarray(y_, np.float32)).resize((1008, 756), Image.BILINEAR))
            casos = {"LiDAR": amp(l), "PromptDA": red(L, pda, foto, l, c)}; q_ = giro_(t); fd, ld, cd = (np.rot90(y_, q_).copy() for y_ in (foto, l, c)); mo = np.rot90(moge(mg, fd, ld, cd, 1800), -q_).copy(); casos["MoGe-2 S + LiDAR suave"] = con_lidar(mo, l, c)
            if M.any():
                casos["LiDAR con hueco, relleno"] = amp(llena(l2, c2)); casos["PromptDA con hueco"] = red(L, pda, foto, l2, c2); casos["MoGe-2 S con hueco"] = con_lidar(np.rot90(moge(mg, fd, np.rot90(l2, q_).copy(), np.rot90(c2, q_).copy(), 1800), -q_).copy(), l2, c2)
                for n, m in D3.items(): casos[n + " con hueco"] = con_lidar(np.rot90(con_escala(da3(m, fd), np.rot90(l2, q_).copy(), np.rot90(c2, q_).copy()), -q_).copy(), l2, c2)
                pl = plano_de(None, M, k, l); casos["PromptDA + plano en la máscara"] = casos["PromptDA"] if pl is None else con_mascara(np.where(M, pl, casos["PromptDA"]), M)
            for e in sorted(Path(a.extra).iterdir()) if a.extra else []:
                if (e / f"mm_{num}_{i:03}.npy").exists(): casos[e.name] = np.load(e / f"mm_{num}_{i:03}.npy").astype(np.float32)
            nucleo = ndimage.binary_erosion(dentro, iterations=12); cosz = np.abs(den) / np.linalg.norm(np.stack([(x - k[2]) / k[0], (y - k[3]) / k[1], np.ones((756, 1008))], -1), axis=-1); pasos = np.linalg.norm(np.stack([(x - k[2]) / k[0], (y - k[3]) / k[1], np.ones((756, 1008))], -1), axis=-1)
            lej = ndimage.binary_dilation(dentro, iterations=24) & ~ndimage.binary_dilation(dentro, iterations=12); fondo = vecino(casos["LiDAR"], lej & (casos["LiDAR"] > 0)); banda = ndimage.binary_dilation(dentro, iterations=10) & ~ndimage.binary_erosion(dentro, iterations=10) & (fondo > zp + .15)
            for n, y_ in casos.items():
                e = 1000 * np.abs(y_ - zp) * pasos * cosz; b = corte(y_, dentro, zp, fondo, banda) if banda.sum() > 1500 else dict(corre=np.nan, goma=np.nan); T_.setdefault(n, {})[(num, i)] = [np.median(e[nucleo]), np.percentile(e[nucleo], 90), 100 * (e[nucleo] > 30).mean(), b["corre"], b["goma"]]
            if a.imagen and num not in vistos:
                vistos.add(num); y0, x0 = np.maximum(u.min(0).astype(int)[::-1] - 60, 0); y1, x1 = u.max(0).astype(int)[::-1] + 60; hi, lo = np.percentile(fondo[banda], 80) if banda.any() else zp[dentro].max() + .5, zp[dentro].min() - .1; s = lambda im: im.resize((230, 300)); g = lambda y_: s(Image.fromarray(np.rot90((255 * np.clip((hi - y_[y0:y1, x0:x1]) / (hi - lo), 0, 1)).astype(np.uint8), q_).copy()).convert("RGB"))
                ver.append([s(Image.fromarray(np.rot90(foto[y0:y1, x0:x1], q_).copy()))] + [g(np.where(dentro, zp, casos["LiDAR"]))] + [g(casos.get(n, casos["LiDAR"])) for n in ("LiDAR", "PromptDA", "MoGe-2 S + LiDAR suave", "PromptDA con hueco", "MoGe-2 S con hueco", "PromptDA + plano en la máscara")])
        print(num, len({x for x in T_["LiDAR"] if x[0] == num}), "fotos", flush=True)
    com = set.intersection(*[set(v) for v in T_.values()]); print(f"\n{len(com)} fotos con todos los métodos; media por monitor y después entre monitores\n{'':34s} al plano mm: mediana   p90  a más de 3 cm %  corre px  goma %")
    for n, v in T_.items(): x = np.nanmean([np.nanmean([v[c] for c in com if c[0] == m], 0) for m in sorted({c[0] for c in com})], 0); print(f"{n:34s} {x[0]:20.1f} {x[1]:6.0f} {x[2]:10.0f} {x[3]:12.1f} {x[4]:8.0f}")
    if a.imagen: o = Image.new("RGB", (230 * 8, 300 * len(ver))); [o.paste(y_, (230 * i_, 300 * j_)) for j_, f in enumerate(ver) for i_, y_ in enumerate(f)]; o.save(a.imagen)
