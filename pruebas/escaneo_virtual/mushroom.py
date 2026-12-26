"""Pantallas y tableros REALES: sala «computer» de MuSHRoom (Ren y otros, WACV 2024, https://xuqianren.github.io/publications/MuSHRoom/, CC BY 4.0), grabada con un iPhone 12 Pro Max y Polycam.
  python mushroom.py <…/room_datasets/computer> <carpeta>
Hace una captura por puesto (mm_<foto>) en el formato de renderizar.py, con las fotos que ven esa pantalla a menos de 2,2 m (60 como mucho), giradas a como salen del sensor, y marcas.json con el
contorno, puesto a mano, de cada pantalla y de un trozo de tablero sin nada encima. planitud.py mide ahí. Poses: transformations.json, las de Polycam (parten de ARKit y Polycam las puede haber retocado).
El LiDAR viene ampliado a 738×994 y sin confianza: se vuelve a 256×192 y se da por bueno. Sin verdad de profundidad: la medida es la planitud. Datos: nunca en el repositorio."""
import argparse, json
from pathlib import Path

import numpy as np
from PIL import Image

W, H = 1008, 756
# Cinco monitores distintos. foto: {nombre: contorno en píxeles de la foto de 738×994}
MARCAS = {
    13: {"pantalla": [(140, 386), (330, 414), (297, 594), (110, 534)], "tablero": [(225, 779), (465, 639), (485, 689), (425, 729), (350, 804), (300, 814)]},
    23: {"pantalla": [(395, 300), (705, 300), (640, 555), (365, 455)], "tablero": [(442, 774), (522, 749), (552, 774), (560, 839), (722, 854), (702, 904), (622, 944)]},
    196: {"pantalla": [(415, 476), (735, 537), (725, 805), (383, 668)], "tablero": [(200, 769), (320, 769), (600, 894), (620, 984), (450, 979), (290, 849)]},
    200: {"pantalla": [(219, 492), (649, 464), (659, 714), (239, 774)], "tablero": [(112, 764), (222, 794), (322, 834), (272, 884), (272, 989), (72, 989)]},
    430: {"pantalla": [(3, 342), (504, 296), (519, 559), (57, 679)], "tablero": [(654, 534), (729, 594), (729, 834), (584, 874), (574, 784), (654, 694)]},
}

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("sala"); ap.add_argument("carpeta"); a = ap.parse_args(); D = Path(a.sala) / "iphone/long_capture"; fr = {int(f["file_path"][-9:-4]): f for f in json.loads((D / "transformations.json").read_text())["frames"]}
    A = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.]])  # z arriba → y arriba
    pose = {n: A @ np.array(f["transform_matrix"]) @ np.diag([1, -1, -1, 1.]) for n, f in fr.items()}; prof = lambda n: np.asarray(Image.open(D / fr[n]["depth_file_path"])).astype(np.float32) / 1000
    for m, marcas in MARCAS.items():
        f = fr[m]; q = np.array(marcas["pantalla"]).mean(0); z = np.median(prof(m)[int(q[1]) - 15:int(q[1]) + 15, int(q[0]) - 15:int(q[0]) + 15]); C = pose[m][:3, :3] @ (np.array([(q[0] - f["cx"]) / f["fl_x"], (q[1] - f["cy"]) / f["fl_y"], 1]) * z) + pose[m][:3, 3]; ve = []
        for n, g in fr.items():
            p = pose[n][:3, :3].T @ (C - pose[n][:3, 3])
            if .3 < p[2] < 2.2 and 40 < p[0] / p[2] * g["fl_x"] + g["cx"] < 698 and 40 < p[1] / p[2] * g["fl_y"] + g["cy"] < 954: ve.append(n)
        ve = sorted({ve[i] for i in np.linspace(0, len(ve) - 1, 60).round().astype(int)} | {m}); S = Path(a.carpeta) / f"mm_{m}"; S.mkdir(parents=True, exist_ok=True); T, K, L = [], [], []
        # De la foto derecha (738×994) a como sale del sensor: un cuarto de vuelta en sentido antihorario; (x, y) → (y, 737 − x).
        G = np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]]); k0 = np.median([[fr[n]["fl_y"], fr[n]["fl_x"], fr[n]["cy"], 738 - fr[n]["cx"]] for n in ve], 0) * W / 994
        for i, n in enumerate(ve):
            g = fr[n]; k = np.array([g["fl_y"], g["fl_x"], g["cy"], 738 - g["cx"]]); sx, sy = k[0] / k0[0], k[1] / k0[1]; af = (sx, 0, k[2] - k0[2] * sx, 0, sy, k[3] - k0[3] * sy)
            Image.open(D / g["file_path"]).convert("RGB").transpose(Image.ROTATE_90).transform((W, H), Image.AFFINE, af, Image.BICUBIC).save(S / f"foto_{i:03}.png"); d = Image.fromarray(np.rot90(prof(n)).copy()).transform((W, H), Image.AFFINE, af, Image.NEAREST); d = np.asarray(d)
            L.append(d[((np.arange(192) + .5) * H / 192).astype(int)][:, ((np.arange(256) + .5) * W / 256).astype(int)]); np.save(S / f"prof_{i:03}.npy", np.zeros((H, W), np.float32)); T.append(pose[n] @ G)
            if n == m: j = {"foto": i, "fotos_originales": ve, **{c: [[float((y - af[2]) / af[0]), float((738 - x - af[5]) / af[4])] for x, y in v] for c, v in marcas.items()}}
        T = np.array(T); np.savez(S / "camaras.npz", cam_a_mundo=T, k=k0, tam=[W, H], arkit=T); np.savez(S / "lidar_real.npz", l=np.stack(L).astype(np.float32), c=np.full((len(L), 192, 256), 2, np.uint8)); (S / "marcas.json").write_text(json.dumps(j | {"centro": C.tolist()}))
        print(S, len(ve), "fotos; pantalla a", round(float(z), 2), "m; centro", C.round(2), flush=True)
