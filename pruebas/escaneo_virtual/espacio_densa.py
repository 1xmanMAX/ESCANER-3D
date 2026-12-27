"""¿Qué superficie saca densa de un espacio grabado solo con fotos seguidas? Sala «computer» de MuSHRoom (CC BY 4.0) contra su láser FARO.
  python espacio_densa.py <…/room_datasets/computer> <trabajo> --coloca examples/coloca --densa examples/densa [--tramos 0:60,0:120:2] [--voxel 0.008]
Con las poses de «colocar» (tamaño y marco tomados de las de Polycam) y con las de Polycam. densa usa 60 fotos como mucho. «Falla»: distancia de lo reconstruido al láser. «Cubre»: parte del láser que ven al menos
tres de las fotos, a menos de 4 m y sin nada delante, que tiene superficie a menos de 2 o 5 cm. El láser también falla en cristales y pantallas."""
import argparse, json, shutil, subprocess, sys, time
from pathlib import Path

AQUI = Path(__file__).resolve(); _s = AQUI.with_name("espacios.py").read_text().split("\nap = argparse")[0]; exec(compile(_s, str(AQUI.with_name("espacios.py")), "exec"))
import trimesh
from scipy.spatial import cKDTree

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("sala"); ap.add_argument("trabajo"); ap.add_argument("--coloca", required=True); ap.add_argument("--densa", required=True); ap.add_argument("--tramos", default="0:60,0:120:2"); ap.add_argument("--voxel", type=float, default=.008); ap.add_argument("--extra", default="lado=994")
a = ap.parse_args(); C, S = Path(a.sala), Path(a.trabajo); D = C / "iphone/long_capture"; todo, _ = mushroom(D); fr = sorted(json.loads((D / "transformations.json").read_text())["frames"], key=lambda f: f["file_path"]); A = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.]])
M_ = np.array(json.loads((C / "icp_iphone.json").read_text())["gt_transformation"]); g = np.asarray(trimesh.load(C / "gt_mesh.ply", process=False).vertices); g = g[np.random.default_rng(0).permutation(len(g))[:1_500_000]]; g = np.c_[g, np.ones(len(g))] @ np.linalg.inv(M_).T @ A.T; g = g[:, :3]; tg = cKDTree(g)  # el láser, en el marco de las fotos


def visto(sel):
    n = np.zeros(len(g), int)
    for i in sel:
        f, T = fr[i], todo[i][1]; p = (g - T[:3, 3]) @ T[:3, :3]; z = p[:, 2]; ok = (z > .3) & (z < 4); u = np.where(ok, p[:, 0] / np.where(ok, z, 1) * f["fl_x"] + f["cx"], -1); v = np.where(ok, p[:, 1] / np.where(ok, z, 1) * f["fl_y"] + f["cy"], -1); d = np.asarray(Image.open(D / f["depth_file_path"])).astype(float) / 1000
        ok &= (u >= 0) & (v >= 0) & (u < d.shape[1]) & (v < d.shape[0]); w = np.zeros(len(g), bool); w[ok] = z[ok] < d[v[ok].astype(int), u[ok].astype(int)] + .06; n += w
    return n >= 3


def juzga(f, n, q, t):
    m = trimesh.load(f, process=False); p = np.asarray(m.sample(400_000)) if len(m.faces) else np.zeros((0, 3))
    if len(p) < 100: print(f"{n}: sin malla"); return
    for _ in range(15):  # las poses de Polycam y el láser no casan del todo: unos centímetros
        d, i = tg.query(p[::20], workers=-1); u = d < max(np.percentile(d, 70), .01); x, y = p[::20][u], g[i[u]]; U, _, Vt = np.linalg.svd((x - x.mean(0)).T @ (y - y.mean(0))); R = (U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt).T; p = (p - x.mean(0)) @ R.T + y.mean(0)
    e = 100 * tg.query(p, workers=-1)[0]; c = 100 * cKDTree(p).query(q, workers=-1)[0]; print(f"{n:44s} falla {np.median(e):4.1f} cm (p90 {np.percentile(e, 90):5.1f}), cubre a 2 cm {100 * (c < 2).mean():3.0f} %, a 5 cm {100 * (c < 5).mean():3.0f} %   {t:.0f} s", flush=True)


for tr in a.tramos.split(","):
    sel = list(range(len(todo)))[slice(*[int(x) for x in tr.split(":")])]; v = [todo[i] for i in sel]; f = np.median([x[2] for x in v]); q = g[visto(sel)]; nombres = [f"{i:05}.jpg" for i in range(len(v))]; G = np.stack([x[1] for x in v]); print(f"tramo {tr}: {len(v)} fotos, {len(q)} puntos del láser a la vista", flush=True)
    for n in ("colocar", "Polycam"):
        W = S / f"{tr.replace(':', '_')}_{n}"; shutil.rmtree(W, ignore_errors=True); (W / "images").mkdir(parents=True); [shutil.copy(x[0], W / "images" / y) for x, y in zip(v, nombres)]; w, h = Image.open(v[0][0]).size
        if n == "colocar":
            r = subprocess.run([a.coloca, "carpeta=1", str(W), str(f * 1.03)], capture_output=True, text=True); print("  " + r.stdout.strip(), flush=True)
            if r.returncode: continue
            T = np.full((len(v), 4, 4), np.nan)
            for l in (W / "sparse/0/images.txt").read_text().splitlines():
                x = l.split()
                if len(x) >= 10 and l[0] != "#": M = np.eye(4); M[:3, :3] = Rotation.from_quat(np.array([x[2], x[3], x[4], x[1]], float)).as_matrix(); M[:3, 3] = np.array(x[5:8], float); T[nombres.index(x[9])] = np.linalg.inv(M)
            k = float((W / "sparse/0/cameras.txt").read_text().split()[4]); k = [k, k, w / 2, h / 2]; ok = np.isfinite(T).all((1, 2)); s, R, d = encuadra(T[ok], G[ok]); T[:, :3, 3] = s * T[:, :3, 3] @ R.T + d; T[:, :3, :3] = R @ T[:, :3, :3]; ks = [k] * len(v)
        else: T = G; ks = [[fr[i][x] for x in ("fl_x", "fl_y", "cx", "cy")] for i in sel]
        (W / "sparse/0").mkdir(parents=True, exist_ok=True); cam, im = [], []
        for i, (m, x, k) in enumerate(zip(nombres, T, ks)):
            if np.isfinite(x).all(): x = np.linalg.inv(x); o = Rotation.from_matrix(x[:3, :3]).as_quat(); cam.append(f"{i + 1} PINHOLE {w} {h} {k[0]} {k[1]} {k[2]} {k[3]}\n"); im.append(f"{i + 1} {o[3]} {o[0]} {o[1]} {o[2]} {x[0, 3]} {x[1, 3]} {x[2, 3]} {i + 1} {m}\n\n")
        (W / "sparse/0/images.txt").write_text("".join(im)); (W / "sparse/0/cameras.txt").write_text("".join(cam)); t = time.time(); r = subprocess.run([a.densa, str(W), str(W / "sale"), f"voxel={a.voxel}", *a.extra.split(",")], capture_output=True, text=True)
        if r.returncode or not (W / "sale/malla.ply").exists(): print(f"  {n}: densa FALLA {r.stderr[-300:]}", flush=True); continue
        juzga(W / "sale/malla.ply", f"  densa con las poses de {n}", q, time.time() - t); [x.unlink() for x in (W / "sale").glob("*.f32")]
