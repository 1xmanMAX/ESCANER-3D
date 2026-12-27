"""Objetos REALES difíciles (brillo, metal, blanco liso) con forma exacta: Skoltech3D (Voynov y otros, CVPR 2023, https://skoltech3d.appliedai.tech, CC BY-NC 4.0: solo para medir; ni datos ni mallas al repositorio).
  python skoltech.py <carpeta> [--objetos red_kettle,white_box] [--deriva 3 --giro 0.18]
Baja solo 60 de las 100 fotos (Huawei Mate 30 Pro, 7104×5280, luz ambiente) y deja sk_<objeto>: el formato de mobilebrick.py a 1008×756, y en app/ el dataset de examples/densa a 1920 px, con las mismas poses. Las cámaras cubren
solo un lado, a unos 80 cm, y el objeto sale pequeño: cada foto se gira en su sitio hacia él y se recorta para que llene el cuadro, sin inventar píxeles (como un móvil con teleobjetivo que lo apunta). En lugar del LiDAR va el sensor de tiempo de vuelo del móvil, pasado a la foto: NO es el LiDAR de un iPhone. Se mide solo lo que alguna foto ve. Reservados, sin bajar: steel_samovar, white_iron,
golden_bust, fencing_mask, white_toaster, green_bucket."""
import argparse, sys
from pathlib import Path

AQUI = Path(__file__).resolve()
_s = AQUI.with_name("mobilebrick.py").read_text(); exec(compile(_s.split('\nif __name__')[0].replace("> 1 << 30", "> 1 << 20"), str(AQUI.with_name("mobilebrick.py")), "exec"))
AQUI = Path(__file__).resolve(); exec(compile(AQUI.with_name("prompt_malla.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("prompt_malla.py")), "exec"))
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

B, RESERVADOS = "https://skoltech3d.appliedai.tech/data/", ("steel_samovar", "white_iron", "golden_bust", "fencing_mask", "white_toaster", "green_bucket")
VER = "red_kettle,steel_grater,white_box,colanders,black_lunch_box,yellow_bike_wheel"


def poses(txt):
    r = []
    for l in txt.splitlines():
        q = l.split()
        if len(q) == 10 and q[0] != "#": E = np.eye(4); E[:3, :3] = Rotation.from_quat([*map(float, q[2:5]), float(q[1])]).as_matrix(); E[:3, 3] = [*map(float, q[5:8])]; r.append(np.linalg.inv(E))
    return np.stack(r)


if __name__ == "__main__":
    import trimesh
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("carpeta"); ap.add_argument("--objetos", default=VER); ap.add_argument("--fotos", type=int, default=60); ap.add_argument("--deriva", type=float, default=3); ap.add_argument("--giro", type=float, default=.18); a = ap.parse_args()
    abre = lambda n: zipfile.ZipFile(io.BufferedReader(Remoto(B + n), 1 << 20)); cal, prof, stl = (abre(f"dataset.all.{n}.zip") for n in ("calibration", "phone_left.depth.undistorted", "stl.reconstruction.cleaned")); dibuja = dibujante()
    camara = lambda s: np.array(cal.read(f"dataset/calibration/phone_left/{s}/cameras.txt").decode().split("PINHOLE")[1].split()[:6], float)
    WR, HR, *KR = camara("rgb"); WI, HI, *KI = camara("ir"); KR, KI = np.array(KR), np.array(KI)
    for o in a.objetos.split(","):
        assert o not in RESERVADOS, f"{o} está reservado"
        S = Path(a.carpeta) / f"sk_{o}"; A = S / "app"; [(A / x).mkdir(parents=True, exist_ok=True) for x in ("images", "sparse/0")]; T, TI = (poses(cal.read(f"dataset/{o}/phone_left/{s}/images.txt").decode()) for s in ("rgb", "ir")); n = np.unique(np.linspace(0, len(T) - 1, a.fotos).round().astype(int)); T, TI = T[n], TI[n]
        m = trimesh.load(io.BytesIO(stl.read(f"dataset/{o}/stl/reconstruction/cleaned.ply")), file_type="ply", process=False); V, F = np.asarray(m.vertices, float), np.asarray(m.faces, int)
        # Vertical: lo perpendicular al eje horizontal de todas las cámaras. El mundo pasa a y arriba, con el objeto en y = 0.
        y = np.linalg.svd(T[:, :3, 0])[2][2]; y *= -np.sign(y @ T[:, :3, 1].mean(0)); x = np.cross(y, T[:, :3, 2].mean(0)); x /= np.linalg.norm(x); M = np.eye(4); M[:3, :3] = np.stack([x, y, np.cross(x, y)]); V = V @ M[:3, :3].T; M[:3, 3] = -np.array([V[:, 0].mean(), V[:, 1].min(), V[:, 2].mean()]); V += M[:3, 3]; T, TI = M @ T, M @ TI; T0 = T.copy(); c0 = V.min(0) / 2 + V.max(0) / 2
        for q in T: z_ = c0 - q[:3, 3]; z_ /= np.linalg.norm(z_); x_ = np.cross(q[:3, 1], z_); x_ /= np.linalg.norm(x_); q[:3, :3] = np.stack([x_, np.cross(z_, x_), z_], 1)
        X = V[:: max(1, len(V) // 5000)]; an = max(np.abs(((X - q[:3, 3]) @ q[:3, :3])[:, :2] / ((X - q[:3, 3]) @ q[:3, 2])[:, None] / [4 / 3, 1]).max() for q in T); fo = min(720 / 1.2 / an, KR[:2].mean()); K1 = np.array([fo, fo, 960, 720]); k0 = K1 * W / 1920; ark = T.copy()  # foco a 1920×1440
        rng = np.random.default_rng(0); suave = lambda s: (lambda e: e / e.std() * s)(gaussian_filter1d(rng.normal(size=(len(T), 3)), 8 / 2.35, axis=0, mode="nearest")); ark[:, :3, 3] += suave(a.deriva / 1000 / 3**.5); ark[:, :3, :3] = Rotation.from_rotvec(suave(np.radians(a.giro) / 3**.5)).as_matrix() @ T[:, :3, :3]
        z, ls, cam, ims = None, [], [], []
        for i, j in enumerate(n):
            f = A / f"images/{i:05}.jpg"
            if not f.exists() or not (S / f"foto_{i:03}.png").exists():
                z = z or abre(f"dataset.{o}.phone_left.rgb.undistorted.zip"); im = Image.open(io.BytesIO(z.read(f"dataset/{o}/phone_left/rgb/undistorted/ambient@best/{j:04}.jpg"))).convert("RGB")
                r_ = max(1, KR[0] / fo / 1.3); im = im.resize((round(WR / r_), round(HR / r_)), Image.LANCZOS) if r_ > 1 else im; k_ = KR / r_; H_ = np.array([[k_[0], 0, k_[2]], [0, k_[1], k_[3]], [0, 0, 1]]) @ T0[i][:3, :3].T @ T[i][:3, :3] @ np.linalg.inv([[fo, 0, 960], [0, fo, 720], [0, 0, 1]]); H_ /= H_[2, 2]
                im = im.transform((1920, 1440), Image.PERSPECTIVE, H_.ravel()[:8], Image.BICUBIC); im.save(f, quality=95); im.resize((W, H), Image.LANCZOS).save(S / f"foto_{i:03}.png")
            p = dibuja(V, F, T[i], k0, W, H); np.save(S / f"prof_{i:03}.npy", p); d = np.asarray(Image.open(io.BytesIO(prof.read(f"dataset/{o}/phone_left/depth/undistorted/{j:04}.png")))); d = np.ascontiguousarray(d).view("<f4")[..., 0].astype(float)
            v, u = np.nonzero(np.isfinite(d) & (d > .1)); q = d[v, u]; X = np.stack([(u + .5 - KI[2]) / KI[0] * q, (v + .5 - KI[3]) / KI[1] * q, q], 1); C_ = np.linalg.inv(T[i]) @ TI[i]; X = X @ C_[:3, :3].T + C_[:3, 3]; kl = k0 * 256 / W; l = np.full((192, 256), np.inf)
            for du in (-.5, 0, .5):
                for dv in (-.5, 0, .5): a_, b_ = (kl[0] * X[:, 0] / X[:, 2] + kl[2] + du).astype(int), (kl[1] * X[:, 1] / X[:, 2] + kl[3] + dv).astype(int); w = (a_ >= 0) & (b_ >= 0) & (a_ < 256) & (b_ < 192); np.minimum.at(l, (b_[w], a_[w]), X[w, 2])
            ls.append(np.where(np.isfinite(l), l, 0).astype(np.float32)); E = np.linalg.inv(ark[i]); r = Rotation.from_matrix(E[:3, :3]).as_quat()
            cam.append(f"{i + 1} PINHOLE 1920 1440 " + " ".join(map(str, K1)) + "\n"); ims.append(f"{i + 1} {r[3]} {r[0]} {r[1]} {r[2]} {E[0, 3]} {E[1, 3]} {E[2, 3]} {i + 1} {i:05}.jpg\n\n")
        (A / "sparse/0/cameras.txt").write_text("".join(cam)); (A / "sparse/0/images.txt").write_text("".join(ims)); np.savez(S / "camaras.npz", cam_a_mundo=T, k=k0, tam=[W, H], arkit=ark); np.savez(S / "lidar_real.npz", l=np.stack(ls), c=np.full((len(ls), 192, 256), 2, np.uint8)); np.savez(S / "verdad.npz", triangulos=V[F].astype(np.float32))
        P = [np.load(S / f"prof_{i:03}.npy") for i in range(len(n))]; g = np.stack([x[((np.arange(192) + .5) * H / 192).astype(int)][:, ((np.arange(256) + .5) * W / 256).astype(int)] for x in P]); w = (g > 0) & (np.stack(ls) > 0); print(f"{S}: {len(n)} fotos; tamaño {' × '.join(f'{100 * x:.0f}' for x in np.ptp(V, 0))} cm; a {np.median(g[g > 0]):.2f} m, foco {fo:.0f} px a 1920; sensor del móvil: mide el {100 * w.sum() / max((g > 0).sum(), 1):.0f} % del objeto, error mediano {1000 * np.median(np.abs(np.stack(ls) - g)[w]):.0f} mm", flush=True)
