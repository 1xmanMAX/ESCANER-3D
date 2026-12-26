"""Prepara una captura de renderizar.py para fotogrametría densa sin LiDAR (examples/densa.rs, o OpenMVS como referencia).
  python solo_fotos.py <captura> <trabajo> exactas|arkit|ajustadas      (pip install pycolmap, BSD-3)
«arkit»: poses con 3 mm de deriva, la misma de ajuste.py. «ajustadas»: esas, corregidas solo con las fotos (SIFT y ajuste de haces de COLMAP,
con las posiciones de ARKit como ancla). Escribe images/, sparse/ con puntos (lo que lee InterfaceCOLMAP) y sparse/0 (lo que lee el núcleo)."""
import sys, time, shutil
from pathlib import Path
import numpy as np, pycolmap
from PIL import Image
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation
D, S, modo = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
z = np.load(D / "camaras.npz"); P, k = z["cam_a_mundo"].astype(float), z["k"].astype(float); n = len(P); t0 = time.time()
shutil.rmtree(S, ignore_errors=True); (S / "images").mkdir(parents=True); (S / "ini").mkdir(); (S / "sparse").mkdir()
rng = np.random.default_rng(0); suave = lambda s: (lambda e: e / e.std() * s)(gaussian_filter1d(rng.normal(size=(n, 3)), 8 / 2.35, axis=0, mode="wrap"))
A = P.copy(); A[:, :3, 3] += suave(0.003 / 3**0.5); A[:, :3, :3] = Rotation.from_rotvec(suave(np.radians(0.1))).as_matrix() @ P[:, :3, :3]
T = P if modo == "exactas" else A
for i in range(n): im = Image.open(D / f"foto_{i:03}.png").convert("RGB"); w, h = im.size; im.save(S / f"images/{i:05}.jpg", quality=95)
nombres = [f"{i:05}.jpg" for i in range(n)]
db = S / "db.db"; ro = pycolmap.ImageReaderOptions(camera_model="PINHOLE", camera_params=",".join(map(str, k)))
fo = pycolmap.FeatureExtractionOptions(); fo.sift.max_num_features = 12000; fo.max_image_size = 2016
pycolmap.extract_features(db, S / "images", camera_mode=pycolmap.CameraMode.SINGLE, reader_options=ro, extraction_options=fo)
pycolmap.match_exhaustive(db)
with pycolmap.Database.open(db) as d: ids = {im.name: im.image_id for im in d.read_all_images()}
def escribe(p, T):
    (p / "cameras.txt").write_text(f"1 PINHOLE {w} {h} {k[0]} {k[1]} {k[2]} {k[3]}\n"); (p / "points3D.txt").write_text(""); f = []
    for i in range(n): M = np.linalg.inv(T[i]); q = Rotation.from_matrix(M[:3, :3]).as_quat(); f.append(f"{ids[nombres[i]]} {q[3]} {q[0]} {q[1]} {q[2]} {M[0,3]} {M[1,3]} {M[2,3]} 1 {nombres[i]}\n\n")
    (p / "images.txt").write_text("".join(f))
escribe(S / "ini", T); r = pycolmap.Reconstruction(S / "ini"); r = pycolmap.triangulate_points(r, db, S / "images", S / "sparse")
centros = lambda r: np.array([next(im for im in r.images.values() if im.name == m).projection_center() for m in nombres])
def err(r):
    c, g = centros(r), P[:, :3, 3]; ca, cg = c.mean(0), g.mean(0); U, _, V = np.linalg.svd((c - ca).T @ (g - cg)); R = V.T @ U.T; return 1000 * np.sqrt((((c - ca) @ R.T + cg - g) ** 2).sum(1).mean())
print(f"{modo}: {r.num_points3D()} puntos, reproy {r.compute_mean_reprojection_error():.2f} px, poses a {err(r):.2f} mm, {time.time()-t0:.0f} s")
if modo == "ajustadas":
    # Ajuste de haces con las posiciones de ARKit como ancla (3 mm).
    for v in range(4):
        o = pycolmap.BundleAdjustmentOptions(); o.refine_focal_length = o.refine_principal_point = o.refine_extra_params = False; o.print_summary = False
        o.ceres.loss_function_type = pycolmap.LossFunctionType.CAUCHY; o.ceres.loss_function_scale = 1.0
        c = pycolmap.BundleAdjustmentConfig()
        for i in r.reg_image_ids(): c.add_image(i)
        c.set_constant_cam_intrinsics(1); pri = []
        for i in range(n):
            q = pycolmap.PosePrior(); q.pose_prior_id = i + 1; q.corr_data_id = r.images[ids[nombres[i]]].data_id; q.position = A[i, :3, 3]; q.position_covariance = np.eye(3) * 0.0017**2; q.coordinate_system = pycolmap.PosePriorCoordinateSystem.CARTESIAN; pri.append(q)
        pycolmap.create_pose_prior_bundle_adjuster(o, pycolmap.PosePriorBundleAdjustmentOptions(), c, pri, r).solve()
        print("  ", v, f"poses a {err(r):.2f} mm"); r = pycolmap.triangulate_points(r, db, S / "images", S / "sparse")
    print(f"   tras ajustar: {r.num_points3D()} puntos, reproy {r.compute_mean_reprojection_error():.2f} px, poses a {err(r):.2f} mm, {time.time()-t0:.0f} s")
r.write_text(S / "sparse")
for f in (S / "sparse").glob("*.bin"): f.unlink()
(S / "sparse/0").mkdir(exist_ok=True)
for f in ("cameras", "images"): shutil.copy(S / f"sparse/{f}.txt", S / f"sparse/0/{f}.txt")
