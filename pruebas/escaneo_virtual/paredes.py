"""Cuánta pared mide densa con fotos REALES y cuánta pone el LiDAR: ARKitScenes (iPad Pro, láser FARO). Los datos, solo para medir y fuera del repositorio.
  python paredes.py <carpeta> --escenas 47331262,45663149 --nucleo libescaner_core.so --densa …/examples/densa [--variantes "antes:;previo:previo=1"] [--fotos 20] [--extra lado=960]
Baja lo que falte. Por escena: `--fotos` fotos seguidas de 1920×1440 que se separen al menos 12 cm o 9°, en el tramo que mejor se solapa; poses y malla del LiDAR como en la app: ARKit y
después `esc_rehace` (2 cm). Cada foto se compara con SU láser (highres_depth), así que las poses no cuentan. A todo se le quita un mismo desfase por sala, el del LiDAR en
crudo frente al láser (unos 2 cm, de registro o de sensor). «sesgo»: lo que aun así se apartan las fotos. «liso»: en 11×11 píxeles de la foto a 960, el gris varía menos de 3.
Sale, de lo que ve el láser: qué parte han medido las fotos y a qué distancia; lo mismo con lo que ponen los planos lisos y la guía; y la malla final. m²: celdas de 5 cm distintas."""
import argparse, json, subprocess, sys, time, zipfile, io, urllib.request
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import uniform_filter
from scipy.spatial.transform import Rotation, Slerp

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("reconstruir.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("reconstruir.py")), "exec"))
URL = "https://docs-assets.developer.apple.com/ml-research/datasets/arkitscenes/v1/raw/Validation"
AJUSTE = "47331262 45663149 42446527 47333898".split()
COMPRUEBA = "42897541 45260920 47204573 48018566 47895341 47430033".split()  # solo para comprobar al final: no elegir nada con ellas


def baja(C_, v):
    D = C_ / v; D.mkdir(parents=True, exist_ok=True)
    for n in "wide wide_intrinsics highres_depth lowres_depth confidence".split():
        if not any(D.glob(f"**/{n}/*")):
            r = subprocess.run(["curl", "-sSf", "--retry", "4", "-o", D / f"{n}.zip", f"{URL}/{v}/{n}.zip"]); assert r.returncode == 0, n
            z = zipfile.ZipFile(D / f"{n}.zip"); assert not any(".." in x or x.startswith("/") for x in z.namelist()); z.extractall(D); (D / f"{n}.zip").unlink()
    if not (D / "lowres_wide.traj").exists(): subprocess.run(["curl", "-sSf", "--retry", "4", "-o", D / "lowres_wide.traj", f"{URL}/{v}/lowres_wide.traj"], check=True)
    return D


def poses(D):
    tr = np.loadtxt(D / "lowres_wide.traj"); E = np.tile(np.eye(4), (len(tr), 1, 1)); E[:, :3, :3] = Rotation.from_rotvec(tr[:, 1:4]).as_matrix(); E[:, :3, 3] = tr[:, 4:]; T = np.linalg.inv(E); t = tr[:, 0]
    s = Slerp(t, Rotation.from_matrix(T[:, :3, :3]))
    def pose(x): M = np.eye(4); M[:3, :3] = s(x).as_matrix(); M[:3, 3] = [np.interp(x, t, T[:, i, 3]) for i in range(3)]; return M
    return pose, t[0], t[-1]


seg = lambda p: float(p.stem.split("_")[1])


def prepara(D, S, n, L, escaneo=None, largo=1.):
    """Fotos en formato COLMAP y malla del LiDAR. Los 256×192 del LiDAR y la foto tienen el mismo encuadre."""
    pose, t0, t1 = poses(D); fs = [p for p in sorted((D / "wide").glob("*.png"), key=seg) if t0 < seg(p) < t1 and (D / f"highres_depth/{p.name}").exists()]; T, el = [], []
    for p in fs:
        M = pose(seg(p))
        if T and np.linalg.norm(M[:3, 3] - T[-1][:3, 3]) < .12 and np.degrees(Rotation.from_matrix(M[:3, :3].T @ T[-1][:3, :3]).magnitude()) < 9: continue
        T.append(M); el.append(p)
    # El tramo en el que cada foto tiene más compañeras útiles: a 5 cm–1 m y a menos de 35°.
    C_ = np.array(T)[:, :3, 3]; G = np.array(T)[:, :3, 2] @ np.array(T)[:, :3, 2].T; d = np.linalg.norm(C_[:, None] - C_[None], axis=2); u = (d > .05) & (d < 1) & (G > np.cos(np.radians(35))); nota = lambda i: np.minimum(u[i:i + n, i:i + n].sum(1), 6).mean()
    i = max(range(max(1, len(el) - n + 1)), key=nota); el, T = el[i:i + n], T[i:i + n]; buena = nota(i); ld = sorted((D / "lowres_depth").glob("*.png"), key=seg); lt = np.array([seg(p) for p in ld])
    for x in ("images", "sparse/0", "lidar"): (S / x).mkdir(parents=True, exist_ok=True)

    def colmap(T):
        cam, im = [], []
        for i, (p, M) in enumerate(zip(el, T)):
            w, h, *k = np.loadtxt(D / f"wide_intrinsics/{p.stem}.pincam"); M = np.linalg.inv(M); q = Rotation.from_matrix(M[:3, :3]).as_quat()
            cam.append(f"{i + 1} PINHOLE {w:.0f} {h:.0f} {' '.join(map(str, k))}\n"); im.append(f"{i + 1} {q[3]} {q[0]} {q[1]} {q[2]} {M[0, 3]} {M[1, 3]} {M[2, 3]} {i + 1} {i:05}.jpg\n\n")
        (S / "sparse/0/cameras.txt").write_text("".join(cam)); (S / "sparse/0/images.txt").write_text("".join(im)); np.save(S / "poses.npy", np.array(T)); np.save(S / "k.npy", np.array([[float(x) for x in c.split()[4:]] for c in cam]))

    for i, p in enumerate(el):
        Image.open(p).convert("RGB").save(S / f"images/{i:05}.jpg", quality=95); Image.open(D / f"highres_depth/{p.name}").save(S / f"laser_{i:03}.png"); q = ld[int(np.abs(lt - seg(p)).argmin())]
        (S / f"lidar/{i:05}.jpg.lidar").write_bytes((np.asarray(Image.open(q)).astype("<f4") / 1000 * np.float32(largo)).tobytes() + np.asarray(Image.open(D / f"confidence/{q.name}")).astype(np.uint8).tobytes())
    colmap(T)
    if escaneo:  # como en la app: esc_rehace antes, que corrige las poses y vuelve a fundir el LiDAR; el resto del vídeo no se usa
        (S / "rehace").mkdir(exist_ok=True); (S / "rehace/dataset").unlink(missing_ok=True); (S / "rehace/dataset").symlink_to(S.resolve()); r = subprocess.run([escaneo, S / "rehace", S / "rehace_sale", "0.02", "0"], capture_output=True, text=True); assert r.returncode == 0, r.stderr[-600:]
        print("  " + " | ".join(r.stdout.strip().splitlines()[1:]), flush=True); P = np.fromfile(S / "rehace_sale/poses.f32", np.float32).reshape(-1, 4, 4).astype(float); assert len(P) == len(el); colmap(P)
        # La malla del LiDAR, con todo el vídeo de esos segundos y no solo con los mapas de las fotos: a cada uno, la corrección de las dos fotos entre las que cae.
        esc = float(r.stdout.split("profundidad ×")[1].split()[0]); dt = np.array([seg(p) for p in el]); De = P @ np.linalg.inv(np.array(T)); sl = Slerp(dt, Rotation.from_matrix(De[:, :3, :3]))
        def buena_pose(x): M = pose(x); c = np.clip(x, dt[0], dt[-1]); X = np.eye(4); X[:3, :3] = sl(c).as_matrix(); X[:3, 3] = [np.interp(c, dt, De[:, i, 3]) for i in range(3)]; return X @ M
        ls = [p for p in ld if max(dt[0] - 1, t0) < seg(p) < min(dt[-1] + 1, t1)][::6]; sirve = lambda p: ((np.asarray(Image.open(D / f"confidence/{p.name}")) >= 1) & (np.asarray(Image.open(p)) < 3900)).mean() > .05; ls = [p for p in ls if sirve(p)]; ks = np.load(S / "k.npy").mean(0) * 256 / 1920; gris = np.full((192, 256, 3), 180, np.uint8)
        _, t, _ = scan(L, ((np.asarray(Image.open(p)).astype(np.float32) / 1000 * esc * largo, np.asarray(Image.open(D / f"confidence/{p.name}")), gris, buena_pose(seg(p))) for p in ls), ks, .015, S / "lidar.ply"); print(f"  guía: {len(ls)} mapas del LiDAR, {len(t)} triángulos"); print(f"{S.name}: {len(el)} fotos en {seg(el[-1]) - seg(el[0]):.0f} s, {buena:.1f} compañeras de media", flush=True); return
    a, b = seg(el[0]) - 1, seg(el[-1]) + 1; ls = [p for p in sorted((D / "lowres_depth").glob("*.png"), key=seg) if max(a, t0) < seg(p) < min(b, t1)]; ls = ls[::max(6, len(ls) // 300)]; ks = np.load(S / "k.npy").mean(0) * 256 / 1920; gris = np.full((192, 256, 3), 180, np.uint8)
    frames = ((np.asarray(Image.open(p)).astype(np.float32) / 1000, np.asarray(Image.open(D / f"confidence/{p.name}")), gris, pose(seg(p))) for p in ls); _, t, _ = scan(L, frames, ks, .02, S / "lidar.ply")
    print(f"{S.name}: {len(el)} fotos en {seg(el[-1]) - seg(el[0]):.0f} s, {len(ls)} mapas del LiDAR, {len(t)} triángulos", flush=True)


def desfase(S, n):
    """Lo que el LiDAR en crudo se aparta del láser en toda la sala (m): unos −2 cm, del registro o del sensor. No depende de la variante."""
    v = []; esc = float(S.name.split("_l")[1]) if "_l" in S.name else 1.
    for i in range(n):
        d = np.frombuffer((S / f"lidar/{i:05}.jpg.lidar").read_bytes()[:256 * 192 * 4], "<f4").reshape(192, 256) / esc; l = np.asarray(Image.open(S / f"laser_{i:03}.png")).astype(np.float32)[3::15, 3::15][:96, :128] / 1000; d = d[::2, ::2]; o = (l > .2) & (d > .2); v.append(np.median((d - l)[o]))
    return float(np.median(v))


def mide(S, W):
    """Cifras de una carpeta de densa."""
    T, K = np.load(S / "poses.npy"), np.load(S / "k.npy"); n = len(T); w = round(1920 * (((W / "q_000.u8").stat().st_size / 1920 / 1440) ** .5)); h = w * 3 // 4; sesgo = []; r = {k: [] for k in "e q g liso celda".split()}
    des = desfase(S, n)
    for i in range(n):
        l = np.asarray(Image.open(S / f"laser_{i:03}.png")).astype(np.float32) / 1000; f = 1920 / w; y, x = np.mgrid[1:h:2, 1:w:2]; yy, xx = ((y + .5) * f).astype(int), ((x + .5) * f).astype(int); l = l[yy, xx]
        g = np.asarray(Image.open(S / f"images/{i:05}.jpg").convert("L").resize((960, 720), Image.BOX)).astype(np.float32); s = np.sqrt(np.maximum(uniform_filter(g * g, 11) - uniform_filter(g, 11) ** 2, 0)); s = s[((y + .5) * 720 / h).astype(int), ((x + .5) * 960 / w).astype(int)]
        q = np.fromfile(W / f"q_{i:03}.u8", np.uint8).reshape(h, w)[y, x]; z = np.fromfile(W / f"z_{i:03}.f32", np.float32).reshape(h, w)[y, x]; m = np.fromfile(W / f"g_{i:03}.f32", np.float32).reshape(h, w)[y, x]
        ok = (l > .2) & (l < 5); u = (z > 0) & (q == 1) & ok; sesgo.append(float(np.median((z - l)[u]) - des) if u.sum() > 300 else np.nan); l = np.where(ok, l + des, 0); k = K[i]; P = np.stack([(xx + .5 - k[2]) / k[0] * l, (yy + .5 - k[3]) / k[1] * l, l], -1)[ok] @ T[i][:3, :3].T + T[i][:3, 3]; c = np.floor(P / .05).astype(np.int64)
        r["e"].append((z - l)[ok]); r["q"].append(np.where(z > 0, q, 0)[ok]); r["g"].append(np.where(m > 0, m - l, np.nan)[ok]); r["liso"].append(s[ok] < 3); r["celda"].append((c[:, 0] + 2000) * 4000**2 + (c[:, 1] + 2000) * 4000 + c[:, 2] + 2000)
    r = {k: np.concatenate(v) for k, v in r.items()}; o = {"sesgo_mm": 1000 * float(np.nanmedian(np.abs(sesgo)))}; u, inv, tot = np.unique(r["celda"], return_inverse=True, return_counts=True); firme = tot >= 12; o["m2"] = firme.sum() * .0025
    for z, d in (("todo", slice(None)), ("liso", r["liso"])):
        q, e, g = r["q"][d], np.abs(r["e"][d]) * 1000, np.abs(r["g"][d]) * 1000; f = {"parte": len(q) / len(r["q"])}
        for c, nom in ((1, "fotos"), (2, "planos"), (3, "guia")):
            x = e[q == c]; f[nom] = {"cubre": (q == c).mean() * 100, "bien1cm": ((q == c) & (e < 10)).mean() * 100, "bien2cm": ((q == c) & (e < 20)).mean() * 100, "mm": float(np.median(x)) if len(x) else np.nan, "p90": float(np.percentile(x, 90)) if len(x) else np.nan, "malo5cm": float((x > 50).mean() * 100) if len(x) else np.nan}
        v = np.isfinite(g); f["malla"] = {"cubre": v.mean() * 100, "bien1cm": (g < 10).mean() * 100, "bien2cm": (g < 20).mean() * 100, "mm": float(np.median(g[v])), "p90": float(np.percentile(g[v], 90))}; o[z] = f
    b = np.bincount(inv, (r["q"] == 1) & (np.abs(r["e"]) < .02), len(u)); o["m2_fotos"] = float((firme & (b >= np.maximum(4, .1 * tot))).sum() * .0025); return o


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("carpeta"); ap.add_argument("--escenas", default="ajuste"); ap.add_argument("--nucleo", required=True); ap.add_argument("--densa", required=True); ap.add_argument("--variantes", default="antes:")
    ap.add_argument("--fotos", type=int, default=20); ap.add_argument("--extra", default="lado=960,voxel=0.01,banda=0.04"); ap.add_argument("--lidar", type=float, default=1., help="multiplica lo que mide el LiDAR, antes de esc_rehace: 1.03 = un iPhone que mide de más"); ap.add_argument("--escaneo", help="examples/escaneo; por defecto, junto a densa"); ap.add_argument("--arkit", action="store_true", help="con las poses de ARKit en crudo"); a = ap.parse_args(); a.objeto = False; PESO, MOTAS, PLANO = .5, 150, -1; L = core(a.nucleo); medias = {}
    for v in {"ajuste": AJUSTE, "comprueba": COMPRUEBA}.get(a.escenas) or a.escenas.split(","):
        S = Path(a.carpeta) / f"{v}_{a.fotos}{f'_l{a.lidar:g}' if a.lidar != 1 else str()}"
        if not (S / "lidar.ply").exists(): prepara(baja(Path(a.carpeta), v), S, a.fotos, L, None if a.arkit else str(Path(a.densa).with_name("escaneo")) if a.escaneo is None else a.escaneo, a.lidar)
        for var in filter(None, a.variantes.split(";")):
            n, op = var.split(":"); W = S / ("w_" + n.replace(" ", "_")); t0 = time.time()
            r = subprocess.run([a.densa, S, W, "mide=1", f"guia={S / 'lidar.ply'}", *filter(None, a.extra.split(",")), *filter(None, op.split(","))], capture_output=True, text=True); assert r.returncode == 0, r.stderr[-900:]
            o = mide(S, W); o["s"] = time.time() - t0; c = subprocess.run([sys.executable, AQUI.with_name("capas.py"), W / "malla.ply"], capture_output=True, text=True).stdout; o["doble"] = float(c.split("cm:")[1].split("%")[0]) if "cm:" in c else np.nan; o["malla_m2"] = float(c.split("m²")[0].split()[-1]) if "m²" in c else np.nan
            medias.setdefault(n, []).append(o); (W / "cifras.json").write_text(json.dumps(o))
            f, l, m = o["todo"]["fotos"], o["liso"]["fotos"], o["todo"]["malla"]
            print(f"{v} {n:18s} fotos {f['cubre']:4.1f} % (a 1 cm {f['bien1cm']:4.1f}, a 2 cm {f['bien2cm']:4.1f}; {f['mm']:4.1f} mm, p90 {f['p90']:5.1f}, >5 cm {f['malo5cm']:4.1f} %) | liso ({100 * o['liso']['parte']:.0f} %) {l['cubre']:4.1f} (a 2 cm {l['bien2cm']:4.1f}; >5 cm {l['malo5cm']:4.1f} %) | planos {o['todo']['planos']['cubre']:4.1f} ({o['todo']['planos']['mm']:.0f} mm) guía {o['todo']['guia']['cubre']:4.1f} ({o['todo']['guia']['mm']:.0f} mm) | m² {o['m2_fotos']:.2f} de {o['m2']:.2f} | malla a 1 cm {m['bien1cm']:4.1f}, a 2 cm {m['bien2cm']:4.1f}, {m['mm']:.1f} mm p90 {m['p90']:.0f}, doble {o['doble']:.1f} % | sesgo {o['sesgo_mm']:.0f} mm | {o['s']:.0f} s", flush=True)
    for n, r in medias.items():
        x = lambda *k: np.nanmean([__import__("functools").reduce(lambda d, q: d[q], k, o) for o in r])
        print(f"MEDIA {len(r)} {n:18s} fotos a 1 cm {x('todo', 'fotos', 'bien1cm'):.1f} %, a 2 cm {x('todo', 'fotos', 'bien2cm'):.1f} % ({x('todo', 'fotos', 'mm'):.1f} mm, >5 cm {x('todo', 'fotos', 'malo5cm'):.1f} %) | liso a 2 cm {x('liso', 'fotos', 'bien2cm'):.1f} (>5 cm {x('liso', 'fotos', 'malo5cm'):.1f}) | m² {x('m2_fotos'):.2f} de {x('m2'):.2f} | malla a 1 cm {x('todo', 'malla', 'bien1cm'):.1f}, a 2 cm {x('todo', 'malla', 'bien2cm'):.1f}, doble {x('doble'):.1f} % | {x('s'):.0f} s")
