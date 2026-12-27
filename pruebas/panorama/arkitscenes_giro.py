"""ARKitScenes «raw» → dataset de la app con las dos cámaras: `arkitscenes_giro.py <carpeta del vídeo> <traj> <t0> <t1> <salida> [metros]`.

images/NNNNN.jpg = principal, images/uNNNNN.jpg = ultra gran angular, cada una con su cámara y la pose de ARKit de su instante (la de la ultra gran
angular, sin el paso entre cámaras, que los datos no traen). <salida>_prof: las profundidades del tramo, para fundir la malla. Licencia de los datos:
no comercial; solo para medir, nada al repositorio."""
import glob, os, sys
import cv2, numpy as np
from scipy.spatial.transform import Rotation, Slerp

d, traj, t0, t1, sal = sys.argv[1], np.loadtxt(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
R = Rotation.from_rotvec(traj[:, 1:4]); C = -R.inv().apply(traj[:, 4:7]); gira = Slerp(traj[:, 0], R)
Y = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0.0]])  # z arriba → y arriba
hora = lambda f: float(f.rsplit("_", 1)[1][:-4])
def pose(t):
    r = gira(np.clip(t, traj[0, 0], traj[-1, 0])).as_matrix() @ Y.T
    return r, -r @ (Y @ np.array([np.interp(t, traj[:, 0], C[:, k]) for k in range(3)]))
def fila(i, r, t, cam, n):
    q = Rotation.from_matrix(r).as_quat(); return f"{i} {q[3]} {q[0]} {q[1]} {q[2]} {t[0]} {t[1]} {t[2]} {cam} {n}\n\n"
def camara(c):
    g = sorted(glob.glob(f"{d}/{c}_intrinsics/*.pincam")); return np.median([np.loadtxt(x) for x in g], 0)
def escribe(s, cams, filas):
    os.makedirs(s + "/sparse/0", exist_ok=True)
    open(s + "/sparse/0/cameras.txt", "w").write("".join(f"{i + 1} PINHOLE {int(c[0])} {int(c[1])} {c[2]} {c[3]} {c[4]} {c[5]}\n" for i, c in enumerate(cams)))
    open(s + "/sparse/0/images.txt", "w").write("".join(filas)); open(s + "/sparse/0/points3D.txt", "w").write("")
ANDA = float(sys.argv[6]) if len(sys.argv) > 6 else 9.0  # metros que cuentan como otra foto, en un escaneo andando
nitidez = lambda g: cv2.Laplacian(cv2.resize(g, (640, 480), interpolation=cv2.INTER_AREA), cv2.CV_64F).var()
filas = []; os.makedirs(sal + "/images", exist_ok=True)
for cam, (carpeta, pre, grados) in enumerate([("wide", "", 8), ("ultrawide", "u", 12)]):
    v = [f for f in sorted(glob.glob(f"{d}/{carpeta}/*.png")) if t0 - .2 <= hora(f) <= t1 + .2]
    img = [cv2.imread(f) for f in v]; q = [nitidez(cv2.cvtColor(i, cv2.COLOR_BGR2GRAY)) for i in img]; P = [pose(hora(f)) for f in v]
    # De cada trozo de giro, la más nítida.
    grupo, ult = [], None; grupos = []
    for i in range(len(v)):
        if ult is None or np.degrees(np.linalg.norm(Rotation.from_matrix(P[i][0] @ P[ult][0].T).as_rotvec())) > grados or np.linalg.norm(P[i][0].T @ P[i][1] - P[ult][0].T @ P[ult][1]) > ANDA: grupo = [i]; grupos.append(grupo); ult = i
        else: grupo.append(i)
    for g in grupos:
        i = max(g, key=lambda i: q[i]); n = f"{pre}{int(round((hora(v[i]) - t0 + 1) * 100)):05d}.jpg"
        cv2.imwrite(f"{sal}/images/{n}", img[i], [cv2.IMWRITE_JPEG_QUALITY, 95]); filas.append(fila(len(filas) + 1, *P[i], cam + 1, n))
    print(carpeta, len(grupos), "de", len(v))
escribe(sal, [camara("wide"), camara("ultrawide")], filas)
p = sal + "_prof"; os.makedirs(p + "/lidar", exist_ok=True); os.makedirs(p + "/images", exist_ok=True); filas = []; w = camara("wide")
for f in sorted(glob.glob(f"{d}/lowres_depth/*.png"))[::12]:
    t = hora(f)
    if not t0 - .2 <= t <= t1 + .2: continue
    z = cv2.imread(f, -1); z = np.zeros(1) if z is None else z.astype("f4") / 1000; c = cv2.imread(f.replace("lowres_depth", "confidence"), -1); n = f"{len(filas):05d}.jpg"
    if z.shape != (192, 256) or c is None: continue
    open(f"{p}/lidar/{n}.lidar", "wb").write(z.tobytes() + c.astype("u1").tobytes()); open(f"{p}/images/{n}", "wb").write(b""); filas.append(fila(len(filas) + 1, *pose(t), 1, n))
escribe(p, [w], filas); print("profundidades", len(filas))
