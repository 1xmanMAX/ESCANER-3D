"""DA3 en grupos de fotos frente a LiDAR y PromptDA con fotos REALES: ARKitScenes, subconjunto «upsampling» (foto de iPad, LiDAR, láser FARO) más las poses de «raw».
  python reales.py <upsampling/Validation> <raw> --codigo depth-anything-3/src --pesos DA3-LARGE-1.1 --promptda-repo PromptDA --ckpt vits.ckpt --nucleo libescaner_core.so --salida carpeta
Error de la profundidad de cada foto contra el láser, en mm. «Alineado»: quitando a cada foto su diferencia mediana con el láser, porque este LiDAR lee unos 2 cm corto y no
se sabe si es del sensor o del registro. DA3 no recibe LiDAR; «+ escala»: con una sola escala por grabación, la mediana del LiDAR. Datos: solo para uso de investigación."""
import argparse, sys
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("prompt_malla.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("prompt_malla.py")), "exec"))
_t = AQUI.with_name("multivista.py").read_text(); _i = _t.index("def apano"); exec(compile(_t[_i:].replace('if __name__ == "__main__":', "if False:"), "multivista", "exec"))


def lee(v, up, raw, tope, h=756, w=1008):
    """Fotos seguidas de una grabación, con su pose (interpolada), K a 1008×756, LiDAR, confianza y láser."""
    tr = np.loadtxt(raw / v / "lowres_wide.traj"); t = tr[:, 0]; E = np.tile(np.eye(4), (len(tr), 1, 1)); E[:, :3, :3] = Rotation.from_rotvec(tr[:, 1:4]).as_matrix(); E[:, :3, 3] = tr[:, 4:]; T = np.linalg.inv(E)
    from scipy.spatial.transform import Slerp
    sl = Slerp(t, Rotation.from_matrix(T[:, :3, :3])); pin = {float(p.stem.split("_")[1]): p for p in (raw / v / "lowres_wide_intrinsics").glob("*.pincam")}; ts = np.array(sorted(pin)); o = []
    for f in sorted((up / v / "wide").glob("*.png"), key=lambda p: float(p.stem.split("_")[1])):
        s = float(f.stem.split("_")[1])
        if not t[0] <= s <= t[-1] or np.abs(ts - s).min() > .1: continue
        W_, H_, fx, fy, cx, cy = np.loadtxt(pin[ts[np.abs(ts - s).argmin()]]); k = np.array([fx * w / W_, fy * h / H_, cx * w / W_, cy * h / H_]); P = np.eye(4); P[:3, :3] = sl(s).as_matrix(); P[:3, 3] = [np.interp(s, t, T[:, i, 3]) for i in range(3)]
        lee_ = lambda d: np.asarray(Image.open(up / v / d / f.name)); g = lee_("highres_depth").astype(np.float32) / 1000
        o.append(dict(s=s, foto=np.asarray(Image.open(f).convert("RGB").resize((w, h), Image.LANCZOS)), T=P, k=k, l=lee_("lowres_depth").astype(np.float32) / 1000, c=lee_("confidence").astype(np.uint8), g=g[((np.arange(h) + .5) * g.shape[0] / h).astype(int)][:, ((np.arange(w) + .5) * g.shape[1] / w).astype(int)]))
    return o[:tope]


def vecinas(v, raw, r, n, h=756, w=1008, paso=0.08):
    """Para cada foto con láser, otras n − 1 del vídeo seguido (vga_wide, 640×480), a los dos lados y separadas al menos `paso` m, como en un escaneo de verdad."""
    from scipy.spatial.transform import Slerp
    tr = np.loadtxt(raw / v / "lowres_wide.traj"); t = tr[:, 0]; E = np.tile(np.eye(4), (len(tr), 1, 1)); E[:, :3, :3] = Rotation.from_rotvec(tr[:, 1:4]).as_matrix(); E[:, :3, 3] = tr[:, 4:]; T = np.linalg.inv(E); sl = Slerp(t, Rotation.from_matrix(T[:, :3, :3]))
    fs = {float(p.stem.split("_")[1]): p for p in (raw / v / "vga_wide").glob("*.png")}; ts = np.array(sorted(fs)); ts = ts[(ts > t[0]) & (ts < t[-1])]; C_ = np.stack([np.interp(ts, t, T[:, i, 3]) for i in range(3)], 1); grupos = []
    for x in r:
        g = []
        for lado in (1, -1):
            i = np.abs(ts - x["s"]).argmin(); c = C_[i]; m = 0
            while 0 <= i + lado < len(ts) and m < (n - 1 + (lado > 0)) // 2 and abs(ts[i] - x["s"]) < 6:
                i += lado
                if np.linalg.norm(C_[i] - c) >= paso: c = C_[i]; m += 1; P = np.eye(4); P[:3, :3] = sl(ts[i]).as_matrix(); P[:3, 3] = c; g.append(dict(foto=fs[ts[i]], T=P))
        grupos.append([x] + g)
    return grupos


def derecho(fotos, T, K):
    """Gira las fotos de 90 en 90 grados para que «arriba» quede arriba (mundo con z vertical). Devuelve también cómo deshacerlo."""
    u = np.median([M_[:3, :3].T[:, 2] for M_ in T], 0); q = int(np.round(np.arctan2(u[0], -u[1]) / (np.pi / 2))) % 4  # cuartos de vuelta, en sentido antihorario
    h, w = fotos[0].shape[:2]; K = K.copy(); G = np.eye(4)
    for _ in range(q): K = np.array([[K[1, 1], 0, K[1, 2]], [0, K[0, 0], w - K[0, 2]], [0, 0, 1]]); h, w = w, h; G = G @ np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])
    return [np.rot90(f, q).copy() for f in fotos], T @ G, K, q


def con_lidar(d, l, c, s=16):
    """El detalle de la red y lo suave del LiDAR (o de otra profundidad de 256×192)."""
    h, w = d.shape; p = np.asarray(Image.fromarray(d.astype(np.float32)).resize((256, 192), Image.BOX)); m = ((c == 2) & (l > 0) & (p > 0) & ~cantos(l) & ~cantos(p)).astype(float); q = np.where(p > 0, l / np.maximum(p, .05), 1)
    if m.sum() < 500: return d
    g0 = np.median(q[m > 0]); m *= np.abs(q / g0 - 1) < .15; G = lambda x: ndimage.gaussian_filter(x, s, mode="constant"); return d * np.asarray(Image.fromarray(((G(m * q) + .02 * g0) / (G(m) + .02)).astype(np.float32)).resize((w, h), Image.BILINEAR))


def ondula(ds, x):
    """Desviación (mm) respecto a su propio plano en trozos de unos 40 cm que el láser confirma planos (menos de 2,5 mm)."""
    g, k = x["g"], x["k"]; h, w = g.shape; o = []; ds = [d if d.shape == g.shape else np.asarray(Image.fromarray(d.astype(np.float32)).resize((w, h), Image.BILINEAR)) for d in ds]
    for y in range(60, h - 60, 60):
        for u in range(60, w - 60, 60):
            z = g[y, u]; r = int(min(.2 * k[0] / max(z, .1), 150)); a, b = slice(max(y - r, 0), y + r), slice(max(u - r, 0), u + r); m = g[a, b] > 0
            if not .3 < z < 3.5 or r < 40 or m.mean() < .97: continue
            vv, uu = (q[::7] for q in np.nonzero(m)); A = np.c_[uu / r, vv / r, np.ones(len(uu))]
            def e(d): i = 1 / np.maximum(d[a, b][vv, uu], .05); return 1000 * (d[a, b][vv, uu] - 1 / (A @ np.linalg.lstsq(A, i, rcond=None)[0]))
            q = e(g)
            if q.std() < 2.5 and np.abs(q).max() < 12: o.append([np.sqrt((e(d) ** 2).mean()) for d in ds])
    return o


def mide(x, g):
    h, w = g.shape; x = x if x.shape == g.shape else np.asarray(Image.fromarray(x.astype(np.float32)).resize((w, h), Image.BILINEAR)); m = (g > .1) & (g < 4) & (x > 0)
    if m.sum() < 5000: return None
    lleno = np.where(g > 0, g, np.nan); salto = np.nan_to_num(ndimage.maximum_filter(np.where(g > 0, g, 0), 5) - ndimage.minimum_filter(np.where(g > 0, g, 99), 5)); b = m & (salto > .1) & (salto < 50); liso = m & ~ndimage.binary_dilation(b, iterations=4)
    e = 1000 * (x - g); d = np.median(e[m]); q = np.abs(e - d); return [np.abs(e[m]).mean(), d, q[m].mean(), np.median(q[m]), q[liso].mean(), q[b].mean() if b.sum() > 200 else np.nan]


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("up"); ap.add_argument("raw"); ap.add_argument("--codigo", required=True); ap.add_argument("--pesos", required=True); ap.add_argument("--promptda-repo", required=True); ap.add_argument("--ckpt", required=True); ap.add_argument("--nucleo", required=True); ap.add_argument("--salida", required=True)
    ap.add_argument("--nombre", default="da3-large"); ap.add_argument("--fotos", type=int, default=16); ap.add_argument("--ventana", type=int, default=8); ap.add_argument("--lado", type=int, default=504); ap.add_argument("--denso", action="store_true", help="grupos con fotogramas cercanos del vídeo (raw/<v>/vga_wide)"); ap.add_argument("--derecho", action="store_true", help="enderezar las fotos antes"); ap.add_argument("--solo", default="", help="solo estas grabaciones, separadas por comas"); ap.add_argument("--exacto", action="store_true"); a = ap.parse_args(); apano()
    sys.path[:0] = [a.codigo, a.promptda_repo]; L = core(a.nucleo); S = Path(a.salida); S.mkdir(parents=True, exist_ok=True); from promptda.promptda import PromptDA; pda = PromptDA("vits", a.ckpt).eval(); filas = {}; ondas = []
    for v in sorted(p.name for p in Path(a.up).iterdir()):
        r = lee(v, Path(a.up), Path(a.raw), a.fotos)
        if a.solo and v not in a.solo.split(","): continue
        if len(r) < a.ventana and not a.denso: print(v, "pocas fotos:", len(r)); continue
        T = np.stack([x["T"] for x in r]); k = np.median([x["k"] for x in r], 0); K = np.array([[k[0], 0, k[2]], [0, k[1], k[3]], [0, 0, 1]]); f = S / f"{v}_{a.nombre}_{a.ventana}_{a.lado}{'_denso' * a.denso}{'_derecho' * a.derecho}.npz"
        if not f.exists():
            D = [None] * len(r)
            if a.denso: G_ = [([None] * len(g), [0], [x["foto"] if isinstance(x["foto"], np.ndarray) else np.asarray(Image.open(x["foto"]).convert("RGB").resize((1008, 756), Image.LANCZOS)) for x in g], np.stack([x["T"] for x in g]), i) for i, g in enumerate(vecinas(v, Path(a.raw), r, a.ventana))]
            else: G_ = [(grupo, valen, [r[i]["foto"] for i in grupo], T[grupo], None) for grupo, valen in ventanas(T, a.ventana)]
            for grupo, valen, fo, Tg, i in G_:
                K_, giro = K, 0
                if a.derecho: fo, Tg, K_, giro = derecho(fo, Tg, K)
                d = corre_da3(a, fo, K_, Tg, None)[0]
                for q in valen: D[grupo[q] if i is None else i] = np.rot90(d[q], -giro)
            np.savez(f, d=np.stack(D), p=np.stack([red(L, pda, x["foto"], x["l"], x["c"]) for x in r]).astype(np.float16))
        z = np.load(f); D = z["d"]; peq = lambda x: np.asarray(Image.fromarray(x.astype(np.float32)).resize((256, 192), Image.BOX)); s = np.median([np.median((x["l"] / peq(d))[(x["c"] == 2) & (x["l"] > 0) & (d.max() > 0)]) for x, d in zip(r, D)])
        for n, ds in (("LiDAR", [x["l"] for x in r]), ("PromptDA S", z["p"].astype(np.float32)), ("DA3", D), ("DA3 + escala", D * s), ("DA3 con LiDAR s16", [con_lidar(d, x["l"], x["c"]) for d, x in zip(D, r)])):
            q = [m for m in (mide(d, x["g"]) for d, x in zip(ds, r)) if m]; filas.setdefault(n, []).append(np.nanmean(q, 0))
        on = [q for i, x in enumerate(r) for q in ondula([x["l"], z["p"][i].astype(np.float32), D[i], D[i] * s, con_lidar(D[i], x["l"], x["c"])], x)]; ondas.append(np.mean(on, 0) if len(on) > 10 else np.full(5, np.nan))
        print(f"{v} {len(r)} fotos, escala {s:.3f}  alineado: " + "  ".join(f"{n} {filas[n][-1][2]:.1f}" for n in filas), flush=True)
    print("\nmedia de las grabaciones, mm      error  desfase | alineado: medio  mediano  liso  bordes | ondulación en lo plano")
    for (n, x), w_ in zip(filas.items(), np.nanmean(ondas, 0)): print(f"{n:28s} " + "  ".join(f"{q:7.1f}" for q in np.nanmean(x, 0)) + f"  {w_:7.2f}")
