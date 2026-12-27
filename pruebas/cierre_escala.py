"""¿Ayuda la escala que deduce el cierre? Contra el láser de ARKitScenes (upsampling, solo investigación; nada al repositorio).
  python cierre_escala.py poses <vídeo> <carpeta>          baja las fotos del láser y deja <vídeo>.poses para `cierre … poses=`
  python cierre_escala.py juzga <vídeo> <carpeta> <malla.ply> <escala> <vídeo.sec>
Dos jueces: «puesto», el láser corrido un 1,46 % de su distancia media (pose_o_sensor.py). Ese número sale de comparar con el LIDAR SIN ESCALAR: favorece la escala 1. Y «libre»: cada foto del láser se
encaja sola (giro y sitio) con cada malla; solo cuenta si la forma y el tamaño casan, y no favorece a ninguna."""
import sys, io, zipfile, urllib.request, numpy as np, cv2
from pathlib import Path
from scipy.spatial import cKDTree
que, vid, C = sys.argv[1], sys.argv[2], Path(sys.argv[3]); U = 'https://docs-assets.developer.apple.com/ml-research/datasets/arkitscenes/v1/'; Z = C / f'{vid}.zip'
if not Z.exists(): Z.write_bytes(urllib.request.urlopen(U + f'upsampling/Validation/{vid}.zip').read())
z = zipfile.ZipFile(Z); hora = lambda n: float(n.rsplit('_', 1)[1].rsplit('.', 1)[0]); L = sorted((n for n in z.namelist() if '/highres_depth/' in n and n.endswith('.png')), key=hora)
R = lambda w: cv2.Rodrigues(np.asarray(w))[0]
if que == 'poses':
    tr = np.array([l.split() for l in urllib.request.urlopen(U + f'raw/Validation/{vid}/lowres_wide.traj').read().decode().splitlines() if len(l.split()) == 7], float); sale = []
    for n in L:
        t = hora(n); i = np.searchsorted(tr[:, 0], t)
        if i == 0 or i >= len(tr): continue
        a, b = tr[i - 1], tr[i]; f = (t - a[0]) / (b[0] - a[0]); A, B = R(a[1:4]).T, R(b[1:4]).T; ca, cb = -A @ a[4:7], -B @ b[4:7]; M = np.eye(4); M[:3, :3] = A @ R(f * cv2.Rodrigues(A.T @ B)[0]); M[:3, 3] = ca + f * (cb - ca); sale.append(' '.join(map(repr, [float(t), *map(float, M.T.ravel())])))
    (C / f'{vid}.poses').write_text('\n'.join(sale)); print(vid, len(sale), 'fotos con láser'); sys.exit()
import trimesh
K = {}  # intrínsecos de cada fotograma, del .sec que usó el cierre
with open(sys.argv[6], 'rb') as f:
    f.read(4)
    while len(b := f.read(88)) == 88: K[np.frombuffer(b[:8], '<f8')[0]] = np.frombuffer(b[72:], '<f4').astype(float); f.seek(256 * 192 * 3, 1); f.seek(int.from_bytes(f.read(4), 'little'), 1)
e = float(sys.argv[5]); m = trimesh.load(sys.argv[4], process=False); v = np.asarray(m.vertices) * e; T = cKDTree(v); N = np.asarray(m.vertex_normals); r = []
P = [np.array(l.split(), float) for l in (C / f'{vid}.poses.sale').read_text().splitlines()]; por = {round(p[0], 3): p[1:].reshape(4, 4).T for p in P}
def dist(q):
    d, i = T.query(q, distance_upper_bound=.1, workers=4); ok = np.isfinite(d); h = np.full(len(q), 1.); j = i[ok]; h[ok] = np.abs(np.einsum('ij,ij->i', q[ok] - v[j], N[j])) + 10 * np.maximum(0, d[ok] - .03); return h, i, ok
for n in L:
    t = round(hora(n), 3)
    if t not in por: continue
    M = por[t].copy(); M[:3, 3] *= e; l = cv2.imdecode(np.frombuffer(z.read(n), 'u1'), -1).astype(float) / 1000; H, W = l.shape; w, h = 256, 192; fx, fy, cx, cy = K[min(K, key=lambda x: abs(x - t))]
    liso = cv2.dilate(l, np.ones((9, 9))) - cv2.erode(np.where(l > 0, l, 99), np.ones((9, 9))) < .05 * np.maximum(l, .1)
    y, x = np.nonzero((l > .3) & (l < 3.5) & liso); s = np.random.default_rng(0).choice(len(y), min(20000, len(y)), False) if len(y) else []
    if len(s) < 5000: continue
    y, x = y[s], x[s]; d = l[y, x]; crudo = np.c_[((x + .5) * w / W - cx) / fx * d, ((y + .5) * h / H - cy) / fy * d, d]; p = crudo / [1.0146, 1.0146, 1]  # la focal: también lo de lado
    q = p - [0, 0, .0146 * np.median(d)]; a = dist(q @ M[:3, :3].T + M[:3, 3])[0]
    def libre(p):
      A, b = M[:3, :3].copy(), M[:3, 3] - .0146 * np.median(d) * M[:3, 2]
      for it in range(25):
          g = p @ A.T + b; _, i, ok = dist(g); j = i[ok]; r0 = np.einsum('ij,ij->i', g[ok] - v[j], N[j]); k = max(.015, .06 * .8 ** it); W2 = 1 / (1 + (r0 / k) ** 2) ** 2; c = g[ok].mean(0); J = np.c_[np.cross(g[ok] - c, N[j]), N[j]]; S = np.linalg.solve(J.T * W2 @ J + 1e-3 * np.eye(6), -(J.T * W2) @ r0); Q = R(S[:3]); A = Q @ A; b = Q @ (b - c) + c + S[3:]
      return dist(p @ A.T + b)[0]
    f, c0 = libre(p), libre(crudo); cerca = (a < .08) | (f < .08) | (c0 < .08); x = lambda h: [(h[cerca] < .01).mean(), (h[cerca] < .02).mean()]; r.append(x(a) + x(f) + [np.median(f[cerca]) * 10] + x(c0))
r = 100 * np.mean(r, 0); print(f'{vid} escala {e:.3f}: puesto 1 cm {r[0]:.1f} %, 2 cm {r[1]:.1f} % | libre 1 cm {r[2]:.1f} %, 2 cm {r[3]:.1f} %, mediana {r[4]:.2f} mm; con la focal tal cual {r[5]:.1f} y {r[6]:.1f} % | {len(L)} fotos')
