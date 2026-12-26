"""Objetos REALES de cerca: MobileBrick (https://code.active.vision/MobileBrick; maquetas de LEGO grabadas con un móvil con LiDAR, forma exacta conocida, poses refinadas por sus autores).
  python objetos_reales.py <…/test> audi,camera --codigo depth-anything-3/src --pesos DA3-LARGE-1.1 --promptda-repo PromptDA --ckpt vits_t.ckpt --nucleo libescaner_core.so --salida carpeta
Por foto, dentro del objeto: error de profundidad en mm. Y la malla que sale de fundirlas: sitio (tal cual), forma (tras encajarla con un giro y un desplazamiento) y parte del objeto cubierta."""
import argparse, sys
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("reales.py").read_text().split("\nif __name__")[0], str(AQUI.with_name("reales.py")), "exec"))
H_, W_ = 756, 1008


def lee_objeto(D):
    o = []
    for f in sorted((D / "pose").glob("*.txt")):
        n = f.stem; T = np.loadtxt(f); im = lambda c, s=".png": Image.open(D / c / (n + s))
        if not np.isfinite(T).all(): continue
        k = np.loadtxt(D / f"intrinsic/{n}.txt"); w, h = im("image", ".jpg").size; s = W_ / w; e = lambda x: x[((np.arange(H_) + .5) * h / H_).astype(int)][:, ((np.arange(W_) + .5) * w / W_).astype(int)]
        g = e(np.asarray(im("gt_depth"))).astype(np.float32) / 1000; m = e(np.asarray(im("mask")).reshape(h, w, -1)[..., 0]) > 0; c = np.asarray(im("arkit_depth", "_conf.png")); c = c.astype(np.uint8) if c.max() <= 2 else (c.astype(int) * 2 // 255).astype(np.uint8)
        o.append(dict(foto=np.asarray(im("image", ".jpg").convert("RGB").resize((W_, H_), Image.LANCZOS)), T=T, k=np.array([k[0, 0], k[1, 1], k[0, 2], k[1, 2]]) * s, g=np.where(m, g, 0), l=np.asarray(im("arkit_depth")).astype(np.float32) / 1000, c=c))
    return o


class Ks:
    """scan() usa una sola K; aquí cambia con el enfoque de cada foto."""
    def __init__(s, ks): s.ks, s.i = ks, -1
    def __mul__(s, e): s.i += 1; return s.ks[s.i] * e


def error(ds, r):
    q = []
    for d, x in zip(ds, r):
        d = d if d.shape == x["g"].shape else np.asarray(Image.fromarray(d.astype(np.float32)).resize((W_, H_), Image.BILINEAR)); m = (x["g"] > 0) & (d > 0)
        if m.sum() < 3000: continue
        borde = m & ~ndimage.binary_erosion(x["g"] > 0, iterations=6); e = 1000 * (d - x["g"]); md = np.median(e[m]); a = np.abs(e - md); q.append([np.abs(e[m]).mean(), md, a[m & ~borde].mean(), a[borde].mean()])
    return np.mean(q, 0)


def mide_malla(v, t, G):
    lo, hi = G.reshape(-1, 3).min(0), G.reshape(-1, 3).max(0); rng = np.random.default_rng(5); step = max((hi - lo).max() / 500, .0004); g = sample(G, step, rng); base = lo[1] + .012; tree = cKDTree(g); q = g[g[:, 1] > base]; r = []
    near = ((v > lo - .05) & (v < hi + .05)).all(1); p0 = sample(v[t[near[t].all(1)]], step * 1.5, rng); corta = lambda p: p[((p > lo - .025) & (p < hi + .025)).all(1) & (p[:, 1] > base)]
    antes = p0
    if len(corta(p0)) < 200: return [np.nan, np.nan, 0, 0] * 2
    for vez in range(2):
        if vez:
            for _ in range(30):
                p = corta(p0); p = p[:: max(1, len(p) // 30000)]; d, i = tree.query(p, workers=-1); u = d < max(np.percentile(d, 85), .002); R, s = encaja(p[u], g[i[u]]); p0 = p0 @ R.T + s
        p = corta(p0); e = 1000 * tree.query(p, workers=-1)[0] if len(p) else np.array([np.inf])
        if vez and (e.mean() > r[0] or np.linalg.norm(p0 - antes, axis=1).max() > .04): p = corta(antes); e = 1000 * tree.query(p, workers=-1)[0]  # el encaje se ha torcido con la mesa: vale sin encajar
        c = 1000 * cKDTree(p).query(q, workers=-1)[0]; r += [e.mean(), np.percentile(e, 95), (c < 5).mean() * 100, (c < 2).mean() * 100]
    return r


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("datos"); ap.add_argument("objetos"); ap.add_argument("--codigo", required=True); ap.add_argument("--pesos", required=True); ap.add_argument("--promptda-repo", required=True); ap.add_argument("--ckpt", required=True); ap.add_argument("--nucleo", required=True); ap.add_argument("--salida", required=True)
    ap.add_argument("--nombre", default="da3-large"); ap.add_argument("--ventana", type=int, default=8); ap.add_argument("--lado", type=int, default=504); ap.add_argument("--exacto", action="store_true"); ap.add_argument("--tumbada", action="store_true", help="DA3 con las fotos como salen del sensor"); ap.add_argument("--fotos", type=int, default=48)
    a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = .5, 150, -1; apano(); sys.path[:0] = [a.codigo, a.promptda_repo]; L = core(a.nucleo); S = Path(a.salida); S.mkdir(parents=True, exist_ok=True); from promptda.promptda import PromptDA; import trimesh, torch
    pda = PromptDA("vits", a.ckpt).eval(); tabla = {}
    for ob in a.objetos.split(","):
        r = lee_objeto(Path(a.datos) / ob); r = [r[i] for i in np.unique(np.linspace(0, len(r) - 1, a.fotos).round().astype(int))]; T = np.stack([x["T"] for x in r]); suf = f"{ob}_{a.nombre}_{a.ventana}_{a.lado}{'_tumbada' * a.tumbada}"; f, fp = S / f"{suf}.npy", S / f"{ob}_promptda.npy"
        if not fp.exists():
            np.save(fp, np.stack([red(L, pda, x["foto"], x["l"], x["c"]) for x in r]).astype(np.float32))
        if not f.exists():
            Tz = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.]]) @ T; D = [None] * len(r); t0 = time.time()  # derecho() espera el mundo con z arriba
            for grupo, valen in ventanas(T, a.ventana):
                k = np.median([r[i]["k"] for i in grupo], 0); K = np.array([[k[0], 0, k[2]], [0, k[1], k[3]], [0, 0, 1]]); fo, Tg, giro = [r[i]["foto"] for i in grupo], Tz[grupo], 0
                if not a.tumbada: fo, Tg, K, giro = derecho(fo, Tg, K)
                d = corre_da3(a, fo, K, Tg, None)[0]
                for q in valen: D[grupo[q]] = np.rot90(d[q], -giro)
            np.save(f, np.stack(D)); print(f"{suf}: {time.time() - t0:.0f} s", flush=True)
        D, P = np.load(f), np.load(fp); G = trimesh.load(Path(a.datos) / ob / "mesh/gt_mesh.ply", process=False); G = np.asarray(G.vertices)[np.asarray(G.faces)]; ks = [x["k"] for x in r]
        limpia = lambda d: np.ascontiguousarray(np.where(ndimage.maximum_filter(d, 3) - ndimage.minimum_filter(np.where(d > 0, d, 9), 3) > .03 * np.maximum(d, .1), 0, d), np.float32); amp = lambda c: np.asarray(Image.fromarray(c).resize((W_, H_), 0))
        casos = {"LiDAR": ([x["l"] for x in r], [x["c"] for x in r], .005), "PromptDA": ([como_la_app(L, p, x["l"], x["c"]) for p, x in zip(P, r)], [amp(x["c"]) for x in r], .005), "DA3": ([limpia(d) for d in D], [None] * len(r), .003), "DA3 con LiDAR": ([limpia(con_lidar(d, x["l"], x["c"])) for d, x in zip(D, r)], [None] * len(r), .003)}
        casos |= {n + " 3 mm": (*casos[n][:2], .003) for n in ("LiDAR", "PromptDA")}
        for n, (ds, cs, vox) in casos.items():
            v, t, _ = scan(L, [(d, c, x["foto"], x["T"]) for d, c, x in zip(ds, cs, r)], Ks(ks), vox, S / "tmp.ply"); e, m = error(ds, r), mide_malla(v, t, G); np.savez(S / f"malla_{suf}_{n.replace(' ', '_')}.npz", v=v, t=t); tabla.setdefault(n, []).append([*e, *m])
            print(f"{ob:11s} {n:14s} foto: total {e[0]:5.1f} desfase {e[1]:+6.1f} interior {e[2]:4.1f} borde {e[3]:5.1f} | malla: sitio {m[0]:5.2f} · {m[2]:3.0f} % | forma {m[4]:5.2f} (p95 {m[5]:4.1f}) · a 5 mm {m[6]:3.0f} % · a 2 mm {m[7]:3.0f} %", flush=True)
    print("\nMEDIA")
    for n, x in tabla.items(): e = np.nanmean(x, 0); print(f"{'':11s} {n:14s} foto: total {e[0]:5.1f} desfase {e[1]:+6.1f} interior {e[2]:4.1f} borde {e[3]:5.1f} | malla: sitio {e[4]:5.2f} · {e[6]:3.0f} % | forma {e[8]:5.2f} (p95 {e[9]:4.1f}) · a 5 mm {e[10]:3.0f} % · a 2 mm {e[11]:3.0f} %")
