"""¿Qué superficie saca densa de un espacio grabado solo con fotos seguidas? Sala «computer» de MuSHRoom (CC BY 4.0) contra su láser FARO.
  python espacio_densa.py arkit:<raw/VIDEO>:<upsampling/…/VIDEO> <trabajo> …      (vídeo de 640×480 de ARKitScenes, con los fotogramas que tienen láser como verdad: solo lo que se ve en ellos)
  python espacio_densa.py <…/room_datasets/computer> <trabajo> --coloca examples/coloca --densa examples/densa [--tramos 0:60,0:120:2] [--voxel 0.008]
Con las poses de «colocar» (tamaño y marco tomados de las de Polycam) y con las de Polycam. densa usa 60 fotos como mucho: con más, se mide también por zonas de 60 con 10 en común (juntando las superficies, sin fundirlas). «Falla»: distancia de lo reconstruido al láser. «Cubre»: parte del láser que ven al menos
tres de las fotos, a menos de 4 m y sin nada delante, que tiene superficie a menos de 2 o 5 cm. El láser también falla en cristales y pantallas."""
import argparse, json, shutil, subprocess, sys, time
from pathlib import Path

AQUI = Path(__file__).resolve(); _s = AQUI.with_name("espacios.py").read_text().split("\nap = argparse")[0]; exec(compile(_s, str(AQUI.with_name("espacios.py")), "exec"))
import trimesh
from scipy.spatial import cKDTree

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("sala"); ap.add_argument("trabajo"); ap.add_argument("--coloca", required=True); ap.add_argument("--densa", required=True); ap.add_argument("--tramos", default="0:60,0:120:2"); ap.add_argument("--voxel", type=float, default=.008); ap.add_argument("--extra", default="lado=994", help="separadas por punto y coma. La primera mide las profundidades; las demás solo repiten la fusión con ellas (en los pesos, / en vez de coma)"); ap.add_argument("--solo", default="colocar,Polycam")
a = ap.parse_args(); S = Path(a.trabajo); A = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.]]); giro = 0
if a.sala.startswith("arkit:"):
    R_, U_ = map(Path, a.sala.split(":")[1:]); todo, giro = arkit(R_); g, ti = [], [float(x[0].stem.split("_")[1]) for x in todo]; tl = {float(p.stem.split("_")[1]): p for p in (R_ / "lowres_depth").glob("*.png")}; tk = np.array(sorted(tl)); D_ = None
    from scipy.spatial.transform import Slerp
    t_ = np.array(ti); sl = Slerp(t_, Rotation.from_matrix(np.stack([x[1][:3, :3] for x in todo]))); T0 = np.stack([x[1][:3, 3] for x in todo])
    for f in sorted((U_ / "highres_depth").glob("*.png")):
        x = float(f.stem.split("_")[1])
        if not ti[0] < x < ti[-1]: continue
        d = np.asarray(Image.open(f)).astype(float) / 1000; h, w = d.shape; k = todo[int(np.abs(t_ - x).argmin())][2] * w / 640; y, u = np.mgrid[2:h:6, 2:w:6]; z = d[y, u]; P = np.stack([(u + .5 - w / 2) / k * z, (y + .5 - h / 2) / k * z, z], -1)[(z > .2) & (z < 4)]; M = np.eye(3); g.append((x, P @ sl(x).as_matrix().T + [np.interp(x, t_, T0[:, i]) for i in range(3)]))
    gt = np.concatenate([np.full(len(p), x) for x, p in g]); g = np.concatenate([p for _, p in g]); tg = cKDTree(g)

    def visto(sel): lo, hi = ti[sel[0]], ti[sel[-1]]; return (gt > lo - .5) & (gt < hi + .5)
else:
    C = Path(a.sala); D = C / "iphone/long_capture"; todo, _ = mushroom(D); fr = sorted(json.loads((D / "transformations.json").read_text())["frames"], key=lambda f: f["file_path"])
    M_ = np.array(json.loads((C / "icp_iphone.json").read_text())["gt_transformation"]); g = np.asarray(trimesh.load(C / "gt_mesh.ply", process=False).vertices); g = g[np.random.default_rng(0).permutation(len(g))[:1_500_000]]; g = np.c_[g, np.ones(len(g))] @ np.linalg.inv(M_).T @ A.T; g = g[:, :3]; tg = cKDTree(g)  # el láser, en el marco de las fotos

    def visto(sel):
        n = np.zeros(len(g), int)
        for i in sel:
            f, T = fr[i], todo[i][1]; p = (g - T[:3, 3]) @ T[:3, :3]; z = p[:, 2]; ok = (z > .3) & (z < 4); u = np.where(ok, p[:, 0] / np.where(ok, z, 1) * f["fl_x"] + f["cx"], -1); v = np.where(ok, p[:, 1] / np.where(ok, z, 1) * f["fl_y"] + f["cy"], -1); d = np.asarray(Image.open(D / f["depth_file_path"])).astype(float) / 1000
            ok &= (u >= 0) & (v >= 0) & (u < d.shape[1]) & (v < d.shape[0]); w = np.zeros(len(g), bool); w[ok] = z[ok] < d[v[ok].astype(int), u[ok].astype(int)] + .06; n += w
        return n >= 3
G_ = np.eye(4)
for _ in range(giro): G_ = G_ @ np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])


def juzga(fs, n, q, t):
    ms = [m for m in (trimesh.load(f, process=False) for f in fs) if len(getattr(m, "faces", []))]; ar = np.array([m.area for m in ms]); p = np.concatenate([m.sample(int(400_000 * x / ar.sum()) + 1) for m, x in zip(ms, ar)]) if ms else np.zeros((0, 3))
    if len(p) < 100: print(f"{n}: sin malla"); return
    for _ in range(15):  # las poses de Polycam y el láser no casan del todo: unos centímetros
        d, i = tg.query(p[::20], workers=-1); u = d < max(np.percentile(d, 70), .01); x, y = p[::20][u], g[i[u]]; U, _, Vt = np.linalg.svd((x - x.mean(0)).T @ (y - y.mean(0))); R = (U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt).T; p = (p - x.mean(0)) @ R.T + y.mean(0)
    e = 100 * tg.query(p, workers=-1)[0]; c = 100 * cKDTree(p).query(q, workers=-1)[0]; print(f"{n:44s} falla {np.median(e):4.1f} cm (p90 {np.percentile(e, 90):5.1f}), cubre a 2 cm {100 * (c < 2).mean():3.0f} %, a 5 cm {100 * (c < 5).mean():3.0f} %   {t:.0f} s", flush=True)


for tr in a.tramos.split(","):
    sel = list(range(len(todo)))[slice(*[int(x) for x in tr.split(":")])]; v = [todo[i] for i in sel]; f = np.median([x[2] for x in v]); q = g[visto(sel)]; nombres = [f"{i:05}.jpg" for i in range(len(v))]; G = np.stack([x[1] for x in v]) @ G_; print(f"tramo {tr}: {len(v)} fotos, {len(q)} puntos del láser a la vista", flush=True)
    for n in a.solo.split(","):
        W = S / f"{tr.replace(':', '_')}_{n}"; shutil.rmtree(W, ignore_errors=True); (W / "images").mkdir(parents=True); [Image.fromarray(np.rot90(np.asarray(Image.open(x[0]).convert("RGB")), giro).copy()).save(W / "images" / y, quality=95) if giro or x[0].suffix == ".png" else shutil.copy(x[0], W / "images" / y) for x, y in zip(v, nombres)]; w, h = Image.open(W / "images" / nombres[0]).size
        if n == "colocar":
            r = subprocess.run([a.coloca, "carpeta=1", str(W), str(f * 1.03)], capture_output=True, text=True); print("  " + r.stdout.strip(), flush=True)
            if r.returncode: print("  colocar FALLA", r.stdout[-200:], r.stderr[-300:], flush=True); continue
            T = np.full((len(v), 4, 4), np.nan)
            for l in (W / "sparse/0/images.txt").read_text().splitlines():
                x = l.split()
                if len(x) >= 10 and l[0] != "#": M = np.eye(4); M[:3, :3] = Rotation.from_quat(np.array([x[2], x[3], x[4], x[1]], float)).as_matrix(); M[:3, 3] = np.array(x[5:8], float); T[nombres.index(x[9])] = np.linalg.inv(M)
            k = float((W / "sparse/0/cameras.txt").read_text().split()[4]); k = [k, k, w / 2, h / 2]; ok = np.isfinite(T).all((1, 2)); s, R, d = encuadra(T[ok], G[ok]); T[:, :3, 3] = s * T[:, :3, 3] @ R.T + d; T[:, :3, :3] = R @ T[:, :3, :3]; ks = [k] * len(v)
        else: T = G; ks = [[todo[i][2], todo[i][2], w / 2, h / 2] if a.sala.startswith("arkit:") else [fr[i][x] for x in ("fl_x", "fl_y", "cx", "cy")] for i in sel]
        def lanza(cuales, nombre, extra):
            (W / "sparse/0").mkdir(parents=True, exist_ok=True); cam, im = [], []
            for i in cuales: x = np.linalg.inv(T[i]); o = Rotation.from_matrix(x[:3, :3]).as_quat(); k = ks[i]; cam.append(f"{i + 1} PINHOLE {w} {h} {k[0]} {k[1]} {k[2]} {k[3]}\n"); im.append(f"{i + 1} {o[3]} {o[0]} {o[1]} {o[2]} {x[0, 3]} {x[1, 3]} {x[2, 3]} {i + 1} {nombres[i]}\n\n")
            (W / "sparse/0/images.txt").write_text("".join(im)); (W / "sparse/0/cameras.txt").write_text("".join(cam)); r = subprocess.run([a.densa, str(W), str(W / nombre), f"voxel={a.voxel}", *[x.replace("/", ",") for x in extra.split(",")]], capture_output=True, text=True); f = W / nombre / "malla.ply"
            if r.returncode or not f.exists(): print(f"  {n}, {nombre}: densa FALLA {r.stderr[-300:]}", flush=True); return []
            return [f]
        puestas = [i for i in range(len(v)) if np.isfinite(T[i]).all()]
        zonas = [puestas] if len(puestas) <= 60 else [[puestas[i] for i in np.linspace(0, len(puestas) - 1, 60).astype(int)]] + [puestas[max(0, min(j, len(puestas) - 60)):][:60] for j in range(0, len(puestas) - 10, 50)]
        base = a.extra.split(";")[0]
        for m_, e in enumerate(a.extra.split(";")):  # la app reparte 60 fotos por todo el espacio; con más, también grupos seguidos de 60 que comparten 10, y todas las superficies juntas
            t = time.time(); fs = [lanza(z, f"z{i}", base if m_ == 0 else f"{base},{e},lee=1,poses=0") for i, z in enumerate(zonas)]; t = time.time() - t; juzga(fs[0], f"  {n}, {e}" + (" (60 repartidas)" if len(fs) > 1 else ""), q, t / len(fs))
            if len(fs) > 1: juzga([f for x in fs[1:] for f in x], f"  … por {len(fs) - 1} zonas de 60", q, t)
        for i in range(len(zonas)): shutil.rmtree(W / f"z{i}", ignore_errors=True)
