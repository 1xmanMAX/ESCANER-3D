"""¿Quién corta mejor a una persona, y a los muebles, en un mapa de profundidad del tamaño de la foto? Para la foto 3D. Mide BORDES, no medias.
  python bordes_personas.py <carpeta SynthHuman> <ARKitScenes upsampling/Validation> <raw> --nucleo libescaner_core.so --promptda-repo PromptDA --ckpt vits.ckpt --moge MoGe --moge-pesos model.pt --salida carpeta
Personas de SynthHuman (DAViD, ICCV 2025; CDLA-Permissive-2.0: pelo hebra a hebra, recorte suave y profundidad exactos) pegadas en habitaciones de ARKitScenes con su láser, entre el 45 y el 85 % de la distancia
del fondo y con el tamaño que les toca ahí; se descartan si habría que ampliarlas más de 1,8 veces. LiDAR simulado (escdepth/lidar_sim.py). Los datos no van al repositorio.
Medidas: «corre», cuántos píxeles se aparta el corte del contorno (píxeles mal puestos entre largo del contorno); «goma», píxeles del borde que quedan flotando entre persona y fondo; «pelo», mal puestos donde el
recorte es suave; «dedos», parte que se conserva de lo que mide menos de 11 píxeles de ancho; «relieve», error dentro de la persona sin su desfase, en mm. «Muebles»: lo mismo en los saltos del láser, donde el
registro entre foto y láser ya falla unos píxeles: solo vale para comparar."""
import argparse, os, sys, time, types
from pathlib import Path

AQUI = Path(__file__).resolve(); sys.path.insert(0, str(AQUI.parents[2] / "ml" / "escdepth"))
exec(compile(AQUI.with_name("reales.py").read_text().split("\nif __name__")[0], str(AQUI.with_name("reales.py")), "exec"))
from lidar_sim import LidarParams, simulate_lidar


def persona(D, x):
    import OpenEXR
    im = lambda c: np.asarray(Image.open(D / f"{x[0]}_{c}_{x[1]}.png")).astype(np.float32) / 255
    I, a = im("rgb")[..., :3], im("alpha"); a = a[..., 0] if a.ndim == 3 else a; z = list(OpenEXR.File(str(D / f"{x[0]}_depth_{x[1]}.exr")).channels().values())[0].pixels.astype(np.float32) / 100; z = np.where(z < 100, z, 0)
    for r in (45, 7):  # color de la persona sin el fondo que se ve entre el pelo (Forte, «Approximate fast foreground colour estimation», 2021)
        b = lambda q: np.stack([ndimage.uniform_filter(q[..., i], r) for i in range(3)], -1); w = ndimage.uniform_filter(a, r)[..., None]; F = b(I * a[..., None]) / (w + 1e-5); B = b(I * (1 - a[..., None])) / (1 - w + 1e-5); F = np.clip(F + a[..., None] * (I - a[..., None] * F - (1 - a[..., None]) * B), 0, 1)
    ok = (z > 0) & (a > .5); z = z[tuple(ndimage.distance_transform_edt(~ok, return_indices=True)[1])]; return F, a, z, np.loadtxt(D / f"{x[0]}_cam_{x[1]}.txt")[0, 0]


def pega(r, p, f, rng):
    """r: foto derecha con láser y focal f. Devuelve la foto con la persona, el recorte y la profundidad exacta, o None si no cabe."""
    F, a, z, fp = p; h, w = r["g"].shape; g = r["g"].copy(); hueco = g <= 0; l = np.asarray(Image.fromarray(r["l"]).resize((w, h), Image.BILINEAR)); g[hueco] = l[hueco]; zm = np.median(z[a > .5])
    for _ in range(12):
        x = rng.uniform(.2, .8); d0 = np.percentile(g[:, int(x * w) - w // 8:int(x * w) + w // 8], 20) * rng.uniform(.45, .85); s = zm * f / fp / max(d0, .3)  # a la distancia d0, la persona ocupa s píxeles por cada uno de los suyos
        if d0 < .5 or not .5 < s < 1.8: continue
        t = lambda y: np.asarray(Image.fromarray(y).resize((round(y.shape[1] * s), round(y.shape[0] * s)), Image.BICUBIC if s > 1 else Image.BOX)); a2 = np.clip(t(a), 0, 1); F2 = np.clip(np.stack([t(F[..., i]) for i in range(3)], -1), 0, 1); z2 = t(z) * d0 / zm; h2, w2 = a2.shape
        y0 = h - h2 if np.where(a2 > .5)[0].max() >= h2 - 6 or h2 > h else int(rng.integers(0, h - h2 + 1)); x0 = int(x * w - w2 / 2); A, Z, C_ = np.zeros((h, w), np.float32), np.zeros((h, w), np.float32), np.zeros((h, w, 3), np.float32)
        if y0 < 0: y0 = 0  # más alta que la foto: se ve de la cabeza hacia abajo
        yy, xx = np.s_[y0:min(y0 + h2, h)], np.s_[max(x0, 0):min(x0 + w2, w)]; u = np.s_[:min(h2, h - y0), max(-x0, 0):max(-x0, 0) + min(x0 + w2, w) - max(x0, 0)]; A[yy, xx], Z[yy, xx], C_[yy, xx] = a2[u], z2[u], F2[u]
        cerca = ndimage.binary_dilation(A > .05, iterations=20) & (g > 0)
        if (A > .5).sum() < 8000 or np.percentile(g[cerca], 3) < 1.15 * d0: continue
        foto = r["foto"].astype(np.float32) / 255; foto = A[..., None] * C_ + (1 - A[..., None]) * foto; return (foto * 255).round().astype(np.uint8), A, np.where(A > .5, Z, g), Z, g


def vecino(z, ok): return z[tuple(ndimage.distance_transform_edt(~ok, return_indices=True)[1])]


def corte(d, dentro, zf, zb, banda, A=None):
    """dentro: verdad (delante = True). zf y zb: profundidad de lo de delante y lo de detrás llevada a cada píxel."""
    t = (d - zf) / np.maximum(zb - zf, 1e-3); mal = (t < .5) != dentro; largo = (dentro & ~ndimage.binary_erosion(dentro) & banda).sum(); firme = banda if A is None else banda & ((A < .05) | (A > .95))
    r = dict(corre=(mal & banda).sum() / max(largo, 1), goma=100 * ((t > .2) & (t < .8) & firme).sum() / max(firme.sum(), 1))
    if A is not None:
        suave = (A > .1) & (A < .9); pelo = banda & (ndimage.uniform_filter(suave.astype(np.float32), 15) > .3); r["pelo"] = 100 * mal[pelo].mean() if pelo.sum() > 200 else np.nan
        fino = dentro & ~ndimage.binary_opening(dentro, np.hypot(*np.mgrid[-5:6, -5:6]) <= 5.5) & ~pelo; r["dedos"] = 100 * (~mal[fino]).mean() if fino.sum() > 100 else np.nan
    return r


def con_mascara(d, M, r=8, franja=30):
    """Corta por la máscara. A cada lado, lo que se parece más a la capa contraria que a la suya se borra y se rellena desde su propio lado."""
    m = M > .5; o = d.copy(); nucleo = [ndimage.binary_erosion(z, iterations=r, border_value=1) for z in (m, ~m)]; nucleo = [n if n.sum() > 50 else z for n, z in zip(nucleo, (m, ~m))]; ref = [suaviza(d, n) for n in nucleo]
    cerca = ndimage.binary_dilation(m, iterations=franja) & ~ndimage.binary_erosion(m, iterations=franja, border_value=1); salto = np.abs(ref[1] - ref[0]) > .06 * ref[0]
    for lado, z in ((0, m), (1, ~m)):
        mal = z & cerca & salto & (np.abs(d - ref[lado]) > .3 * np.abs(ref[1] - ref[0])); mal = ndimage.binary_dilation(mal, iterations=2) & z
        if (z & ~mal).sum() > 50: o[mal] = suaviza(d, z & ~mal)[mal]
    return o


def suaviza(d, ok):
    v = vecino(d, ok); w = ok.astype(np.float32); n = ndimage.gaussian_filter(w, 4); s = ndimage.gaussian_filter(d * w, 4) / np.maximum(n, 1e-6); return np.where(n > .02, s, v)


def capas(d, M, l, c):
    """Corrige d con el LiDAR (los dos derechos) por separado dentro y fuera de la máscara: primero escala y desplazamiento de cada lado, luego lo suave. Y corta por la máscara."""
    h, w = d.shape; hl, wl = l.shape; p = np.asarray(Image.fromarray(d).resize((wl, hl), Image.BOX)); m = np.asarray(Image.fromarray((M > .5).astype(np.float32)).resize((wl, hl), Image.BOX)); o = d.copy(); bien = (c > 0) & (l > 0) & ~cantos(l)
    for lado, zona in ((m > .99, M > .5), (m < .01, M <= .5)):
        u = bien & lado
        if u.sum() < 60: continue
        x, y = p[u], l[u]; k = np.ones(len(x), bool)
        for _ in range(8):
            q = 1 / y[k]; s, t = np.linalg.lstsq(np.stack([x[k], np.ones(k.sum()) * .5, ], 1) * q[:, None], y[k] * q, rcond=None)[0]; t *= .5
            if not .3 < s < 3: s, t = np.median(y[k] / x[k]), 0.
            e = np.abs(s * x + t - y) / y; k = e < max(2.5 * np.median(e), .01)
        z, zp = s * d + t, s * p + t; f = (u & (np.abs(zp / l.clip(.05) - 1) < .15)).astype(float); G = lambda v: ndimage.gaussian_filter(v, 8, mode="constant"); r = (G(f * l / np.maximum(zp, .05)) + .02) / (G(f) + .02); o[zona] = (z * np.asarray(Image.fromarray(r.astype(np.float32)).resize((w, h), Image.BILINEAR)))[zona]
    return con_mascara(o, M)


def moge(M, foto, l, c, fichas):
    """MoGe-2 y después su escala y desplazamiento con el LiDAR."""
    import torch
    with torch.no_grad(): return con_escala(M(torch.from_numpy(foto.copy()).permute(2, 0, 1)[None].float() / 255, fichas)["points"][0, ..., 2].numpy().astype(np.float32), l, c)


def con_escala(z, l, c):
    """Una profundidad sin escala, llevada a la del LiDAR fiable con una escala y un desplazamiento; sin lo que no casa."""
    h, w = z.shape; q = np.asarray(Image.fromarray(z).resize((l.shape[1], l.shape[0]), Image.BOX)); m = (c == 2) & (l > 0) & ~cantos(l); x, y = q[m], l[m]; u = np.ones(len(x), bool)
    for _ in range(8):
        W_ = 1 / y[u]; A = np.stack([x[u], np.ones(u.sum())], 1) * W_[:, None]; s, t = np.linalg.lstsq(A, y[u] * W_, rcond=None)[0]; e = np.abs(s * x + t - y) / y; u = e < max(2.5 * np.median(e), .01)
    return np.maximum(s * z + t, .05).astype(np.float32)


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("personas"); ap.add_argument("up"); ap.add_argument("raw")
for x in ("--nucleo", "--promptda-repo", "--ckpt", "--moge", "--moge-pesos", "--salida"): ap.add_argument(x, required=True)
ap.add_argument("--birefnet", help="BiRefNet_lite en ONNX (MIT): además del recorte exacto, el suyo"); ap.add_argument("--n", type=int, default=60); ap.add_argument("--fichas", type=int, default=1800); ap.add_argument("--imagenes", type=int, default=6)
if __name__ == "__main__":
    import torch
    from unittest.mock import MagicMock
    a = ap.parse_args(); a.objeto = False; S = Path(a.salida); S.mkdir(parents=True, exist_ok=True); L = core(a.nucleo); sys.path[:0] = [a.promptda_repo, a.moge]
    for n in ("utils3d_moge", "utils3d", "pipeline"): sys.modules[n] = MagicMock()  # solo sirven para la cámara, que aquí ya se sabe
    from promptda.promptda import PromptDA
    from moge.model.v2 import MoGeModel
    pda, mg = PromptDA("vits", a.ckpt).eval(), MoGeModel.from_pretrained(a.moge_pesos).eval()
    if a.birefnet: import onnxruntime as ort; so = ort.SessionOptions(); so.enable_cpu_mem_arena = so.enable_mem_pattern = False; bi = ort.InferenceSession(a.birefnet, so, providers=["CPUExecutionProvider"])
    ps = sorted({(f.name.split("_")[0], f.stem.split("_")[2]) for f in Path(a.personas).glob("*_cam_*.txt")}); rng = np.random.default_rng(0); ps = [ps[i] for i in rng.permutation(len(ps))]; vids = sorted(p.name for p in Path(a.up).iterdir()); tabla, muebles, hechas = {}, {}, 0
    cuartos = [r for v in vids for r in lee(v, Path(a.up), Path(a.raw), 6)]; cuartos = [cuartos[i] for i in rng.permutation(len(cuartos))]
    for j, x in enumerate(ps):
        if hechas >= a.n: break
        r = cuartos[j % len(cuartos)]; K = np.array([[r["k"][0], 0, r["k"][2]], [0, r["k"][1], r["k"][3]], [0, 0, 1]]); _, _, _, q = derecho([r["foto"]], r["T"][None], K); d = {n: np.rot90(r[n], q).copy() for n in ("foto", "g", "l", "c")}
        c = pega(d, persona(Path(a.personas), x), r["k"][0], rng)
        if c is None: continue
        foto, A, G, Z, fondo = c; sens = lambda y: np.ascontiguousarray(np.rot90(y, -q)); li, co = simulate_lidar(sens(G), sens(foto).astype(np.float32) / 255, np.random.default_rng(j), LidarParams()); li, co = li.astype(np.float32), co.astype(np.uint8)
        gira = lambda y: np.rot90(y, q).copy(); h, w = A.shape; amplia = lambda y: np.asarray(Image.fromarray(np.asarray(y, np.float32)).resize((w, h), Image.BILINEAR)); lv = vecino(gira(li), gira(li) > 0)
        t0 = time.time(); p = gira(red(L, pda, sens(foto), li, co)); t1 = time.time(); m = moge(mg, foto, gira(li), gira(co), a.fichas); t2 = time.time()
        ms = np.rot90(con_lidar(sens(m), li, co), q).copy(); casos = {"LiDAR": amplia(lv), "PromptDA": p, "MoGe-2 S": m, "MoGe-2 S + LiDAR suave": ms}; casos |= {n + " + recorte exacto": con_mascara(casos[n], A) for n in ("LiDAR", "PromptDA")} | {n + " por capas": capas(casos[n], A, gira(li), gira(co)) for n in ("PromptDA", "MoGe-2 S")}
        if a.birefnet:
            x_ = (np.asarray(Image.fromarray(foto).resize((1024, 1024), Image.BILINEAR)).astype(np.float32) / 255 - np.float32([.485, .456, .406])) / np.float32([.229, .224, .225]); y_ = bi.run(None, {bi.get_inputs()[0].name: x_.transpose(2, 0, 1)[None].astype(np.float32)})[-1].squeeze(); y_ = 1 / (1 + np.exp(-y_)) if y_.min() < -.01 or y_.max() > 1.01 else y_; B_ = amplia(y_)
            if (B_ > .5).sum() > 2000: casos |= {"PromptDA + BiRefNet": con_mascara(p, B_), "PromptDA + BiRefNet por capas": capas(p, B_, gira(li), gira(co))}
            else: casos |= {n: p for n in ("PromptDA + BiRefNet", "PromptDA + BiRefNet por capas")}; print("BiRefNet no ve a nadie", flush=True)
        dentro = A > .5; banda = ndimage.binary_dilation(dentro, iterations=12) & ~ndimage.binary_erosion(dentro, iterations=12, border_value=1); zf, zb = vecino(Z, A > .95), vecino(fondo, (A < .05) & (fondo > 0)); banda &= zb > zf * 1.1; centro = ndimage.binary_erosion(dentro, iterations=8)
        # Muebles: los saltos del láser de más del 15 %, lejos de la persona.
        g = np.rot90(r["g"], q); lleno = np.where(g > 0, g, 0); mx, mn = ndimage.maximum_filter(lleno, 9), ndimage.minimum_filter(np.where(g > 0, g, 99), 9); salto = (mx > 1.15 * mn) & (mx < 5) & (ndimage.minimum_filter(g, 9) > 0) & ~ndimage.binary_dilation(A > .02, iterations=20); del_ = g < (mx + mn) / 2
        for n, y in casos.items():
            e = 1000 * (y - Z)[centro]; tabla.setdefault(n, []).append([*corte(y, dentro, zf, zb, banda, A).values(), np.abs(e - np.median(e)).mean()])
            if salto.sum() > 2000 and not any(q_ in n for q_ in ("recorte", "capas", "BiRefNet")): b = corte(y, del_, mn, mx, salto); muebles.setdefault(n, []).append([100 * ((((y - mn) / (mx - mn)) < .5) != del_)[salto].mean(), b["goma"]])
        if hechas < a.imagenes:
            f = np.where(dentro)[0], np.where(dentro)[1]; cy, cx = int(np.percentile(f[0], 6)), int(np.median(f[1][f[0] < np.percentile(f[0], 15)])); rec = np.s_[max(cy - 60, 0):cy + 160, max(cx - 130, 0):cx + 130]; lo, hi = np.percentile(zf[banda], 5) * .9, np.percentile(zb[banda], 80); pinta = lambda y: np.repeat((255 * np.clip((hi - y[rec]) / (hi - lo), 0, 1)).astype(np.uint8)[..., None], 3, -1)
            Image.fromarray(np.concatenate([foto[rec], pinta(np.where(dentro, Z, fondo)), pinta(casos["LiDAR"]), pinta(p), pinta(m), pinta(casos["PromptDA por capas"]), pinta(casos["MoGe-2 S por capas"])], 1)).save(S / f"persona_{hechas}.png")
        hechas += 1; print(f"{hechas} {x[0]}_{x[1]} PromptDA {t1 - t0:.1f} s, MoGe {t2 - t1:.1f} s", flush=True)
    print(f"\nPERSONAS ({hechas} fotos)\n{'':34s} corre px  goma %  pelo %  dedos %  relieve mm")
    for n, y in tabla.items(): e = np.nanmean(y, 0); print(f"{n:34s} {e[0]:7.2f} {e[1]:7.1f} {e[2]:7.1f} {e[3]:7.1f} {e[4]:8.1f}")
    print(f"\nMUEBLES ({len(next(iter(muebles.values()), []))} fotos)\n{'':34s}  mal %  goma %")
    for n, y in muebles.items(): e = np.nanmean(y, 0); print(f"{n:34s} {e[0]:6.1f} {e[1]:7.1f}")
    np.savez(S / "tabla.npz", **{n: np.array(y) for n, y in tabla.items()})
