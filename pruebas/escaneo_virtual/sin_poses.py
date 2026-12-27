"""Banco «solo fotos, sin poses»: fotos o vídeo del carrete, sin ARKit ni LiDAR. ¿Quién acierta las poses, la escala y la forma?
  python sin_poses.py <captura> … --fotos 12,30,60 --metodos sift,aliked,sift-global,da3b,da3b+sift --salida carpeta [--codigo depth-anything-3/src --pesos-da3b DA3-BASE] [--densa examples/densa]
Capturas en el formato de renderizar.py con verdad (mobilebrick.py sin --deriva, skoltech.py, mushroom.py). Las fotos se dan derechas, como en el carrete, repartidas por todo el recorrido. La focal se da
con un 3 % de error (la de la foto, EXIF); las redes no la reciben.
Métodos: sift → puntos y parejas de COLMAP (BSD); aliked → ALIKED (BSD-3) con LightGlue (Apache-2.0); xfeat → XFeat con LighterGlue (Apache-2.0); y y su reconstrucción incremental; «-global», la global (GLOMAP). da3s/da3b/da3l → Depth Anything 3 de una pasada; mu → VGGT-μ (MIT; «muf», con la focal de la foto), que además da metros.
«red+puntos»: poses de la red, puntos triangulados con ellas y ajuste de haces, que es lo que haría la app. propio → core/src/colocar, en Rust, lo que iría en la app. Se mide: fotos colocadas; por parejas de fotos, el mayor entre el error de giro y el de dirección del
desplazamiento → AUC a 5 y 10° (una foto sin colocar cuenta como fallo); centro de las cámaras en mm tras encajar giro, sitio y escala; focal; y con --densa, la forma (comun.py). «escala»: metros de la red entre los de verdad, solo vale para mu."""
import argparse, json, shutil, subprocess, sys, time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

AQUI = Path(__file__).resolve()


def lee(D, n):
    z = np.load(D / "camaras.npz"); T, k = z["cam_a_mundo"].astype(float), z["k"].astype(float); usa = np.unique(np.linspace(0, len(T) - 1, n).round().astype(int)); T = T[usa]
    u = np.median(T[:, :3, :3].transpose(0, 2, 1) @ [0, 1, 0], 0); q = int(np.round(np.arctan2(u[0], -u[1]) / (np.pi / 2))) % 4; w, h = 1008, 756; G = np.eye(4)  # derecha, en cuartos de vuelta
    for _ in range(q): k = np.array([k[1], k[0], k[3], w - k[2]]); w, h = h, w; G = G @ np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])
    return usa, [np.rot90(np.asarray(Image.open(D / f"foto_{i:03}.png").convert("RGB")), q).copy() for i in usa], T @ G, k, G


def semejanza(a, b):
    ca, cb = a.mean(0), b.mean(0); A, B = a - ca, b - cb; U, S, Vt = np.linalg.svd(A.T @ B); D = np.array([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ np.diag(D) @ U.T; s = (S * D).sum() / max((A**2).sum(), 1e-12); return s, R, cb - s * R @ ca


def mide(T, G):
    """T: n×4×4 cámara → mundo (nan si no está). Devuelve también las poses llevadas al marco de la verdad."""
    ok = np.isfinite(T).all((1, 2)); e = []; n = len(T)
    for i in range(n):
        for j in range(i + 1, n):
            if not (ok[i] and ok[j]): e.append(180.); continue
            a, b = np.linalg.inv(T[i]) @ T[j], np.linalg.inv(G[i]) @ G[j]; r = np.degrees(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude()); u, v = a[:3, 3], b[:3, 3]; c = u @ v / max(np.linalg.norm(u) * np.linalg.norm(v), 1e-12); e.append(max(r, np.degrees(np.arccos(np.clip(c, -1, 1)))))
    e = np.array(e); auc = lambda t: 100 * np.maximum(0, 1 - e / t).mean(); M = T.copy(); c = np.nan
    if ok.sum() >= 3:
        d = ok.copy()
        for _ in range(6): s, R, x = semejanza(T[d, :3, 3], G[d, :3, 3]); f = np.linalg.norm(s * T[:, :3, 3] @ R.T + x - G[:, :3, 3], axis=1); d = ok & (f <= max(3 * np.median(f[ok]), 1e-4))
        M[:, :3, :3] = R @ T[:, :3, :3]; M[:, :3, 3] = s * T[:, :3, 3] @ R.T + x; c = 1000 * np.median(f[ok])
    return dict(puestas=int(ok.sum()), auc5=auc(5), auc10=auc(10), centro_mm=c, escala=1 / s if ok.sum() >= 3 else np.nan), M


def puntos(S, fotos, k, tipo):
    """Fotos, base de datos con los puntos y las parejas geométricas (todas con todas)."""
    import pycolmap as P
    shutil.rmtree(S, ignore_errors=True); (S / "images").mkdir(parents=True); [Image.fromarray(f).save(S / f"images/{i:05}.jpg", quality=95) for i, f in enumerate(fotos)]; h, w = fotos[0].shape[:2]; f = k[0] * 1.03; t = time.time()
    ro = P.ImageReaderOptions(camera_model="SIMPLE_RADIAL", camera_params=f"{f},{w / 2},{h / 2},0"); fo = P.FeatureExtractionOptions(); mo = P.FeatureMatchingOptions(); fo.use_gpu = mo.use_gpu = False
    if tipo in ("aliked", "xfeat"):
        import torch
        P.Database.open(S / "db.db").close(); P.import_images(S / "db.db", S / "images", camera_mode=P.CameraMode.SINGLE, options=ro); ten = [torch.from_numpy(x.copy()).permute(2, 0, 1).float() / 255 for x in fotos]
        with torch.inference_mode(), P.Database.open(S / "db.db") as db:
            ids = [im.image_id for im in sorted(db.read_all_images(), key=lambda im: im.name)]
            if tipo == "aliked": from lightglue import ALIKED, LightGlue; ex, em = ALIKED(max_num_keypoints=2048).eval(), LightGlue(features="aliked").eval(); r = [ex.extract(x) for x in ten]; pt = [q["keypoints"][0].numpy() for q in r]; une = lambda i, j: em({"image0": r[i], "image1": r[j]})["matches"][0].numpy()
            else: from modules.xfeat import XFeat; ex = XFeat(weights=XFEAT + "/weights/xfeat.pt"); r = [ex.detectAndCompute(x[None], top_k=4096)[0] for x in ten]; [q.update(image_size=(w, h)) for q in r]; pt = [q["keypoints"].numpy() for q in r]; une = lambda i, j: ex.match_lighterglue(r[i], r[j])[2]
            par = []
            for i, q in zip(ids, pt): db.write_keypoints(i, (q + .5).astype(np.float32))
            for i in range(len(fotos)):
                for j in range(i + 1, len(fotos)):
                    m = une(i, j)
                    if len(m) >= 15: db.write_matches(ids[i], ids[j], m.astype(np.uint32)); par.append(f"{i:05}.jpg {j:05}.jpg")
        (S / "par.txt").write_text("\n".join(par)); P.verify_matches(S / "db.db", S / "par.txt"); return time.time() - t
    fo.sift.max_num_features = 8000
    P.extract_features(S / "db.db", S / "images", camera_mode=P.CameraMode.SINGLE, reader_options=ro, extraction_options=fo); P.match_exhaustive(S / "db.db", matching_options=mo); return time.time() - t


def saca(r, n):
    T = np.full((n, 4, 4), np.nan)
    for im in r.images.values():
        if im.has_pose: M = np.eye(4); M[:3] = im.cam_from_world().matrix(); T[int(im.name[:5])] = np.linalg.inv(M)
    return T, float(next(iter(r.cameras.values())).focal_length)


def clasico(S, n, glob):
    import pycolmap as P
    (S / "sp").mkdir(exist_ok=True); o = P.global_mapping(S / "db.db", S / "images", S / "sp") if glob else P.incremental_mapping(S / "db.db", S / "images", S / "sp")
    if not o: return np.full((n, 4, 4), np.nan), np.nan, None
    r = max(o.values(), key=lambda r: r.num_reg_images()); return (*saca(r, n), r)


def con_ajuste(S, T, f, wh, vueltas=3):
    """Las poses de la red como arranque: triangula las parejas ya encontradas, ajusta haces, y otra vez."""
    import pycolmap as P
    with P.Database.open(S / "db.db") as d: ids = {im.name: im.image_id for im in d.read_all_images()}
    w, h = wh; ini = S / "ini"; ini.mkdir(exist_ok=True); lin = []
    for i in range(len(T)): M = np.linalg.inv(T[i]); q = Rotation.from_matrix(M[:3, :3]).as_quat(); lin.append(f"{ids[f'{i:05}.jpg']} {q[3]} {q[0]} {q[1]} {q[2]} {M[0, 3]} {M[1, 3]} {M[2, 3]} 1 {i:05}.jpg\n\n")
    (ini / "cameras.txt").write_text(f"1 SIMPLE_RADIAL {w} {h} {f} {w / 2} {h / 2} 0\n"); (ini / "images.txt").write_text("".join(lin)); (ini / "points3D.txt").write_text(""); r = P.Reconstruction(ini)
    for v in range(vueltas):
        o = P.IncrementalPipelineOptions(); u = (12., 6., 4.)[min(v, 2)]; o.triangulation.create_max_angle_error = o.triangulation.continue_max_angle_error = (6., 3., 2.)[min(v, 2)]; o.mapper.filter_max_reproj_error = u
        (S / "tri").mkdir(exist_ok=True); r = P.triangulate_points(r, S / "db.db", S / "images", S / "tri", clear_points=True, options=o, refine_intrinsics=False)
        if r.num_points3D() < 50: break
        b = P.BundleAdjustmentOptions(); b.ceres.loss_function_type = P.LossFunctionType.CAUCHY; P.bundle_adjustment(r, b)
    return (*saca(r, len(T)), r)


def propio(S, fotos, k, T, ej):
    """El nuestro, core/src/colocar (examples/coloca): solo, o desde las poses de una red."""
    d = S / "images"
    if not d.exists(): d.mkdir(parents=True); [Image.fromarray(f).save(d / f"{i:05}.jpg", quality=95) for i, f in enumerate(fotos)]
    arg = [ej, d, f"{k[0] * 1.03}", S / "s.txt"]
    if T is not None: (S / "ini.txt").write_text("".join(f"{i} " + " ".join(map(str, (*M[:3, :3].flatten(), *M[:3, 3]))) + "\n" for i, M in enumerate(np.linalg.inv(T)))); arg.append(S / "ini.txt")
    t = time.time(); r = subprocess.run([*map(str, arg), *a.opciones.split()], capture_output=True, text=True); t = time.time() - t; print("   ", r.stdout.strip().replace("\n", " | "), r.stderr[-300:], flush=True); L = (S / "s.txt").read_text().splitlines(); o = np.full((len(fotos), 4, 4), np.nan)
    for i, l in enumerate(L[1:]):
        v = l.split()[1:]
        if len(v) == 12: M = np.eye(4); M[:3, :3] = np.reshape(v[:9], (3, 3)).astype(float); M[:3, 3] = np.array(v[9:], float); o[i] = np.linalg.inv(M)
    return o, float(L[0].split()[0]), t


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("capturas", nargs="+"); ap.add_argument("--fotos", default="12,30,60"); ap.add_argument("--metodos", default="sift,aliked,sift-global,da3b,da3b+sift"); ap.add_argument("--salida", required=True)
ap.add_argument("--codigo"); ap.add_argument("--pesos-da3b"); ap.add_argument("--pesos-da3l"); ap.add_argument("--pesos-da3s"); ap.add_argument("--pesos-mu"); ap.add_argument("--codigo-mu"); ap.add_argument("--lightglue", help="repositorio de cvg/LightGlue"); ap.add_argument("--coloca", help="core/target/release/examples/coloca, para «propio» y «red+propio»"); ap.add_argument("--opciones", default=""); ap.add_argument("--xfeat", help="repositorio de verlab/accelerated_features"); ap.add_argument("--lado", type=int, default=504)
if __name__ == "__main__":
    a = ap.parse_args(); XFEAT = a.xfeat; sys.path[:0] = [q for q in (a.lightglue, a.xfeat) if q]; S0 = Path(a.salida); S0.mkdir(parents=True, exist_ok=True); csv = S0 / "poses.csv"
    if not csv.exists(): csv.write_text("captura,fotos,metodo,puestas,auc5,auc10,centro_mm,focal_err,segundos,escala\n")
    hecho = {tuple(l.split(",")[:3]) for l in csv.read_text().splitlines()}
    for cap in a.capturas:
        D = Path(cap)
        for n in map(int, a.fotos.split(",")):
            usa, fotos, G, k, giro = lee(D, n); n_ = len(usa); base = {}; red = {}
            for m in a.metodos.split(","):
                if (D.name, str(n), m) in hecho: continue
                t0 = time.time(); partes = m.split("+")
                def prepara(tipo):
                    if tipo not in base: base[tipo] = puntos(S0 / f"{D.name}_{n}_{tipo}", fotos, k, tipo)
                    return S0 / f"{D.name}_{n}_{tipo}", base[tipo]
                def pasa(q):
                    f_ = S0 / f"{D.name}_{n}_{q}.npz"
                    if q not in red and f_.exists(): z = np.load(f_); red[q] = z["T"], float(z["f"]), float(z["s"])
                    if q not in red:  # en otro proceso: devuelve la memoria al acabar
                        np.save(S0 / "fotos.npy", np.stack(fotos)); np.save(S0 / "focal.npy", k[0] * 1.03); nom, pes = {"da3b": ("da3-base", a.pesos_da3b), "da3l": ("da3-large", a.pesos_da3l), "da3s": ("da3-small", a.pesos_da3s), "mu": ("vggtmu", a.pesos_mu), "muf": ("vggtmu-focal", a.pesos_mu)}[q]
                        subprocess.run([sys.executable, "-W", "ignore", str(AQUI.with_name("red_fotos.py")), nom, pes, a.codigo_mu if q[:2] == "mu" else a.codigo, "256" if q[:2] == "mu" else str(a.lado), str(S0 / "fotos.npy"), str(f_)], check=True); z = np.load(f_); red[q] = z["T"], float(z["f"]), float(z["s"])
                    return red[q]
                try:
                    if partes[0][:2] in ("da", "mu"):
                        T, f, s = pasa(partes[0])
                        if partes[1:] == ["propio"]: S = S0 / f"{D.name}_{n}_p"; base["p"] = 0; T, f, s2 = propio(S, fotos, k, T, a.coloca); s += s2
                        elif len(partes) > 1: S, s2 = prepara(partes[1]); t1 = time.time(); T, f, r = con_ajuste(S, T, f, fotos[0].shape[1::-1]); s += s2 + time.time() - t1
                    elif m == "propio": S = S0 / f"{D.name}_{n}_p"; base["p"] = 0; T, f, s = propio(S, fotos, k, None, a.coloca)
                    else: tipo, *gl = m.split("-"); S, s = prepara(tipo); t1 = time.time(); T, f, r = clasico(S, n_, bool(gl)); s += time.time() - t1
                except Exception as e: print(f"{D.name} {n} {m}: FALLA {str(e)[:200]}", flush=True); T, f, s = np.full((n_, 4, 4), np.nan), np.nan, time.time() - t0
                r_, M = mide(T, G); np.savez(S0 / f"{D.name}_{n}_{m.replace('+', '_y_')}_poses.npz", M=M @ np.linalg.inv(giro), usa=usa, f=f); fe = 100 * (f / k[0] - 1)
                print(f"{D.name:18s} {n_:3d} fotos {m:14s} puestas {r_['puestas']:3d}  AUC5 {r_['auc5']:5.1f}  AUC10 {r_['auc10']:5.1f}  centro {r_['centro_mm']:7.1f} mm  focal {fe:+5.1f} %  escala {r_['escala']:6.3f}  {s:5.0f} s", flush=True)
                with csv.open("a") as h: h.write(f"{D.name},{n},{m},{r_['puestas']},{r_['auc5']:.2f},{r_['auc10']:.2f},{r_['centro_mm']:.2f},{fe:.2f},{s:.1f},{r_['escala']:.4f}\n")
            for t in base: shutil.rmtree(S0 / f"{D.name}_{n}_{t}", ignore_errors=True)
