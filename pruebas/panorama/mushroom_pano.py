"""MuSHRoom (Ren y otros, WACV 2024, CC BY 4.0, https://zenodo.org/records/10230733) → dataset de la app para examples/panorama_mide.rs.
  python mushroom_pano.py <room_datasets/sala/iphone/long_capture> <dataset> [--giro RADIO]
--giro: solo las fotos hechas a menos de RADIO metros del punto donde más vueltas se dan sin moverse, que es como lo hará la app. Datos: nunca en el repositorio."""
import argparse, json, shutil
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("toma"); ap.add_argument("salida"); ap.add_argument("--giro", type=float); a = ap.parse_args(); D, S = Path(a.toma), Path(a.salida)
fr = sorted(json.loads((D / "transformations.json").read_text())["frames"], key=lambda f: f["file_path"]); A = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.]]); T = np.array([A @ np.array(f["transform_matrix"]) @ np.diag([1, -1, -1, 1.]) for f in fr])
if a.giro:
    p, d = T[:, :3, 3], T[:, :3, 2]; az = np.degrees(np.arctan2(d[:, 0], -d[:, 2])) // 30; n = [np.linalg.norm(p - q, axis=1) < a.giro for q in p]; i = max(range(len(p)), key=lambda i: (len(set(az[n[i]])), n[i].sum())); si = np.where(n[i])[0]; fr, T = [fr[j] for j in si], T[si]
shutil.rmtree(S, ignore_errors=True); [(S / x).mkdir(parents=True) for x in ("images", "sparse/0", "lidar")]; cam, im = "", ""
for i, (f, M) in enumerate(zip(fr, T)):
    n = Path(f["file_path"]).name; g = Image.open(D / f["file_path"]).convert("RGB"); w, h = g.size; n = f"{Path(n).stem}.jpg"; g.save(S / "images" / n, quality=96, subsampling=0, optimize=False)
    z = np.asarray(Image.open(D / f["depth_file_path"])).astype(np.float32) / 1000; W, H = (192, 256) if h > w else (256, 192); z = z[((np.arange(H) + .5) * z.shape[0] / H).astype(int)][:, ((np.arange(W) + .5) * z.shape[1] / W).astype(int)]
    (S / "lidar" / (n + ".lidar")).write_bytes(np.ascontiguousarray(z).tobytes() + np.where(z > 0, 2, 0).astype(np.uint8).tobytes()); R = np.linalg.inv(M); q = Rotation.from_matrix(R[:3, :3]).as_quat()
    cam += f"{i + 1} PINHOLE {w} {h} {f['fl_x']} {f['fl_y']} {f['cx']} {f['cy']}\n"; im += f"{i + 1} {q[3]} {q[0]} {q[1]} {q[2]} {R[0, 3]} {R[1, 3]} {R[2, 3]} {i + 1} {n}\n\n"
(S / "sparse/0/cameras.txt").write_text(cam); (S / "sparse/0/images.txt").write_text(im); print(S, len(fr), "fotos de", (w, h), "alturas", T[:, 1, 3].min().round(2), T[:, 1, 3].max().round(2))
