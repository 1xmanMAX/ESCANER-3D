"""Un portátil de bordes finos en una habitación, con la forma, el color y las cámaras exactas: para saber qué pieza del camino se come los bordes.
  python portatil.py <salida> [--fotos 100] [--ancho 4032]
Todo son cajas calculadas rayo a rayo. Tapa de 5 mm abierta 110°, marco negro de 6 mm (18 abajo) alrededor de una pantalla encendida, aluminio en el canto.
Deja: dataset exacto (images/, sparse/0), arkit.txt (hora y pose con deriva de cada foto), video.sec para examples/cierre.rs, pieza.ply y vistas/ (vistas nuevas: foto y clase
de cada píxel; 1 marco, 2 pantalla, 3 aluminio, 4 teclado y base, 0 lo demás). Ejes: y arriba; cámaras OpenCV."""
import argparse, struct, sys
from multiprocessing import get_context
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ml/escdepth"))
f32 = np.float32; cv2.setNumThreads(1)


def ruido(u, v, s, semilla):
    """Ruido suave, sin tablas, en [0, 1]."""
    x, y = u * s, v * s; i, j = np.floor(x), np.floor(y); a, b = x - i, y - j; a, b = a * a * (3 - 2 * a), b * b * (3 - 2 * b)
    h = lambda i, j: np.modf(np.abs(np.sin(i * 12.9898 + j * 78.233 + semilla * 37.719) * 43758.5453))[0]
    return (h(i, j) * (1 - a) + h(i + 1, j) * a) * (1 - b) + (h(i, j + 1) * (1 - a) + h(i + 1, j + 1) * a) * b


def liso(c, amp=.12, s=30, sem=0): return lambda f, u, v, dim: np.array(c, f32) * (1 - amp + 2 * amp * (.6 * ruido(u, v, s, sem + f) + .4 * ruido(u, v, s * 4.3, sem + 9 + f)))[..., None]


def carteles(c, sem):
    """Pared con cuadros y textura: que las fotos tengan a qué agarrarse."""
    def pinta(f, u, v, dim):
        o = liso(c, .1, 6, sem)(f, u, v, dim); i, j = np.floor(u / .55), np.floor(v / .5); a, b = u / .55 - i, v / .5 - j; hay = (a > .2) & (a < .75) & (b > .2) & (b < .8) & (ruido(i, j, 1.0, sem + 3) > .35)
        g = np.stack([ruido(u, v, 14, sem + k + i * 3 + j * 7) for k in range(3)], -1) * 190 + 30; return np.where(hay[..., None], g, o)
    return pinta


def pantalla(f, u, v, dim):
    """Cara 4 (+z) de la tapa: marco, cristal con ventanas y letras. u, v desde el centro, en metros."""
    w, h = dim[0] / 2, dim[1] / 2; alu = liso((168, 170, 174), .03, 60, 5)(f, u, v, dim)
    dentro = (np.abs(u) < w - .006) & (v < h - .006) & (v > -h + .018); borde = (np.abs(u) < w - .001) & (np.abs(v) < h - .001)
    fondo = np.stack([110 + 90 * ruido(u, v, 9, 1), 150 + 60 * ruido(u, v, 7, 2), 205 + 40 * ruido(u, v, 5, 3)], -1)
    ven = (np.abs(u + .04) < .085) & (np.abs(v - .012) < .062); i, j = np.floor(u / .0022), np.floor(v / .0055); letra = ven & ((v / .0055 - j) > .4) & (ruido(i, j, 1.0, 8) > .5) & (np.abs(u + .04) < .078)
    img = np.where(ven[..., None], 238.0, fondo); img = np.where(letra[..., None], 60.0, img)
    delante = np.where(dentro[..., None], img, np.where(borde[..., None], 16.0, alu)); return np.where((f == 4)[..., None], delante, alu)


def base(f, u, v, dim):
    alu = liso((168, 170, 174), .03, 60, 5)(f, u, v, dim); tec = (np.abs(u) < .137) & (v < .01) & (v > -.095); a, b = np.modf((u + 1) / .019)[0], np.modf((v + 1) / .0185)[0]
    t = np.where((np.minimum(a, 1 - a) > .06) & (np.minimum(b, 1 - b) > .06), 34.0, 95.0)[..., None]; t = np.where((ruido(np.floor(u / .0035), np.floor(v / .0035), 1.0, 4) > .8)[..., None] & (t < 50) & (np.abs(a - .5) < .2)[..., None] & (np.abs(b - .5) < .2)[..., None], 200.0, t)
    pad = (np.abs(u) < .055) & (v > .022) & (v < .1); return np.where((f == 2)[..., None], np.where(tec[..., None], t, np.where(pad[..., None], alu * .93, alu)), alu)


MESA = .74; giro = R.from_euler("y", 12, degrees=True).as_matrix(); P0 = np.array([.05, MESA, .0])  # la pantalla mira hacia +z
def escena():
    """(centro, medias, giro, pintura, clase)"""
    o = [((0, -.02, 0), (2.2, .02, 2.2), None, liso((120, 88, 62), .3, 7, 20), 0), ((0, 2.52, 0), (2.2, .02, 2.2), None, liso((205, 205, 200), .05, 3, 21), 0)]
    for k, (c, m) in enumerate([((0, 1.25, -1.62), (2.2, 1.27, .02)), ((0, 1.25, 2.22), (2.2, 1.27, .02)), ((-2.22, 1.25, 0), (.02, 1.27, 2.2)), ((2.22, 1.25, 0), (.02, 1.27, 2.2))]): o.append((c, m, None, carteles((186, 190, 180), 30 + 10 * k), 0))
    o += [((0, MESA - .015, 0), (.75, .015, .4), None, liso((176, 140, 100), .28, 16, 70), 0)] + [((x, .36, z), (.025, .36, .025), None, liso((60, 60, 64)), 0) for x in (-.7, .7) for z in (-.35, .35)]
    o += [((-1.7, .5, -1.2), (.4, .5, .35), None, liso((130, 84, 50), .3, 12, 80), 0), ((1.75, .9, .6), (.35, .9, .5), None, liso((92, 110, 130), .3, 10, 81), 0)]
    o += [((-.42, MESA + .012, .05), (.105, .012, .148), R.from_euler("y", -20, degrees=True).as_matrix(), liso((190, 60, 50), .35, 25, 82), 0), ((.5, MESA + .05, -.1), (.04, .05, .04), R.from_euler("y", 30, degrees=True).as_matrix(), liso((60, 130, 90), .35, 30, 83), 0)]
    b = P0 + giro @ [0, .0055, .0]; o.append((b, (.156, .0055, .1105), giro, base, 4))
    g = giro @ R.from_euler("x", -20, degrees=True).as_matrix(); bis = P0 + giro @ [0, .012, -.1105]; o.append((bis + g @ [0, .1075, 0], (.156, .1075, .0025), g, pantalla, 3))
    return [(np.array(c, f32), np.array(m, f32), np.eye(3, dtype=f32) if r is None else np.array(r, f32), p, k) for c, m, r, p, k in o]


E = escena()
LUZ = np.array([.86, .8, 1.0, .72, .97, .84], f32)  # por cara: −x +x · … en el orden de `traza`


def traza(T, k, w, h, color=True):
    """Profundidad z, color y clase. Caras: 0 −x, 1 +x, 2 +y, 3 −y, 4 +z, 5 −z."""
    u, v = np.meshgrid((np.arange(w, dtype=f32) + .5 - k[2]) / k[0], (np.arange(h, dtype=f32) + .5 - k[3]) / k[1]); D = np.stack([u, v, np.ones_like(u)], -1) @ T[:3, :3].T.astype(f32); o = T[:3, 3].astype(f32)
    z, quien, cara = np.full((h, w), np.inf, f32), np.full((h, w), -1, np.int8), np.zeros((h, w), np.int8)
    for n, (c, m, r, _, _) in enumerate(E):
        d, p = D @ r, (o - c) @ r
        with np.errstate(divide="ignore", invalid="ignore"): a, b = (-m - p) / d, (m - p) / d
        lo, hi = np.minimum(a, b), np.maximum(a, b); eje = lo.argmax(-1); t0, t1 = lo.max(-1), hi.min(-1); ok = (t0 < t1) & (t0 > .02) & (t0 < z)
        s = np.take_along_axis(d, eje[..., None], -1)[..., 0] < 0; f = np.choose(eje, [np.where(s, 1, 0), np.where(s, 2, 3), np.where(s, 4, 5)]); z[ok], quien[ok], cara[ok] = t0[ok], n, f[ok]
    if not color: return z
    rgb, clase = np.zeros((h, w, 3), f32), np.zeros((h, w), np.uint8)
    for n, (c, m, r, pinta, k_) in enumerate(E):
        q = quien == n
        if not q.any(): continue
        x = (o + D[q] * z[q][:, None] - c) @ r; f = cara[q]; U = np.where(f < 2, x[:, 2], x[:, 0]); V = np.where((f == 2) | (f == 3), x[:, 2], x[:, 1])
        col = pinta(f, U, V, 2 * m) * LUZ[f][:, None]; cl = np.full(len(x), k_, np.uint8)
        if k_ == 3:
            m_ = (f == 4) & (np.abs(U) < m[0] - .001) & (np.abs(V) < m[1] - .001); cl[m_] = 1; cl[m_ & (np.abs(U) < m[0] - .006) & (V < m[1] - .006) & (V > -m[1] + .018)] = 2
        rgb[q], clase[q] = col, cl
    return z, rgb.clip(0, 255), clase


def mira(ojo, a):
    z = np.subtract(a, ojo); z = z / np.linalg.norm(z); x = np.cross(z, [0, 1., 0]); x /= np.linalg.norm(x); T = np.eye(4); T[:3, :3] = np.stack([x, np.cross(z, x), z], 1); T[:3, 3] = ojo; return T


def recorrido(n, hz):
    """Como se escanea un cuarto: una vuelta mirando las paredes, dos pasadas por la mesa a 1–1,4 m y otra más cerca."""
    nodos = [(1.0, 1.5, 1.5, 0, 1.2, -1.6), (.2, 1.5, 1.6, -1.5, 1.0, -1.3), (-.6, 1.5, 1.5, -2.2, 1.0, .3), (-1.2, 1.5, .9, -2.0, .9, -1.2), (-1.2, 1.5, .5, 0, .8, -.2), (-.9, 1.45, .95, 0, .8, 0), (-.4, 1.4, 1.15, 0, .85, 0), (.2, 1.45, 1.2, 0, .8, 0),
             (.8, 1.5, 1.0, 0, .8, 0), (1.2, 1.55, .5, 0, .8, -.1), (1.3, 1.6, .9, 1.9, .9, .6), (1.2, 1.5, 1.4, 2.2, 1.2, 1.5), (.6, 1.5, 1.4, 0, 1.2, 2.2), (0, 1.5, 1.3, -1.6, 1.2, 2.2), (0, 1.4, 1.2, 0, .8, 0), (.5, 1.25, .95, 0, .85, 0), (.95, 1.3, .6, 0, .85, 0),
             (.6, 1.2, .8, .05, .85, 0), (.1, 1.2, .85, .05, .85, 0), (-.4, 1.2, .8, .05, .85, 0), (-.8, 1.3, .55, .05, .85, 0), (-.5, 1.7, .6, .05, .75, 0), (.1, 1.75, .6, .05, .75, 0), (.5, 1.6, .8, .05, .8, 0)]
    N = np.array(nodos, float); t = np.linspace(0, len(N) - 1, n); X = np.stack([np.interp(t, np.arange(len(N)), N[:, k]) for k in range(6)], 1); X = gaussian_filter1d(X, hz * .9, axis=0, mode="nearest")
    rng = np.random.default_rng(3); X[:, :3] += gaussian_filter1d(rng.normal(size=(n, 3)), hz * .5, axis=0) * .02 * np.sqrt(hz); return np.stack([mira(x[:3], x[3:]) for x in X])


def deriva(T, hz, rng):
    """ARKit: se va poco a poco (unos 15 mm y 0,4° en todo el recorrido) y tiembla menos de 1 mm."""
    n = len(T); lento = lambda s: (lambda e: (e - e[0]) / np.abs(e - e[0]).max() * s)(gaussian_filter1d(np.cumsum(rng.normal(size=(n, 3)), 0), 2 * hz, axis=0)); O = T.copy()
    O[:, :3, 3] += lento(.015) + gaussian_filter1d(rng.normal(size=(n, 3)), .5 * hz, axis=0) * .0012 * np.sqrt(hz); g = lento(np.radians(.4)) + gaussian_filter1d(rng.normal(size=(n, 3)), .5 * hz, axis=0) * np.radians(.03) * np.sqrt(hz)
    O[:, :3, :3] = R.from_rotvec(g).as_matrix() @ T[:, :3, :3]; return O


def foto(a):
    i, T, w, S = a; e = w / 4032
    if Path(f"{S}/images/{i:05}.jpg").exists(): return
    k = np.array([2850 * e, 2850 * e, w / 2, w * .375]); h = w * 3 // 4; rgb = np.zeros((h, w, 3), f32)
    for y in range(0, h, 252): rgb[y:y + 252] = traza(T, k - [0, 0, 0, y], w, min(252, h - y))[1]  # por franjas: entera no cabe en memoria
    rng = np.random.default_rng(i); g = cv2.GaussianBlur(rgb, (0, 0), .8) + rng.normal(size=rgb.shape).astype(f32) * 2.0; cv2.imwrite(f"{S}/images/{i:05}.jpg", g[..., ::-1].clip(0, 255), [1, 92])


def cuadro(a):
    from lidar_sim import LidarParams, simulate_lidar
    i, T, A, t = a; k = np.array([452., 452, 320, 240]); z, rgb, _ = traza(T, k, 640, 480); l, c = simulate_lidar(np.where(z < 5, z, 0), rgb / 255, np.random.default_rng(1000 + i), LidarParams()); j = b""
    if i % 3 == 0: j = cv2.imencode(".jpg", cv2.cvtColor(rgb.astype(np.uint8), cv2.COLOR_RGB2GRAY), [1, 92])[1].tobytes()
    return struct.pack("<d", t) + A.T.astype("<f4").tobytes() + (k * .4).astype("<f4").tobytes() + (l * 1000).round().astype("<u2").tobytes() + c.astype("u1").tobytes() + struct.pack("<I", len(j)) + j


def ply(ruta, v, t):
    a = np.zeros(len(v), [("p", "<f4", 3), ("n", "<f4", 3), ("c", "u1", 3)]); a["p"] = v; a["c"] = 128; f = np.zeros(len(t), [("n", "u1"), ("i", "<u4", 3)]); f["n"] = 3; f["i"] = t
    h = f"ply\nformat binary_little_endian 1.0\ncomment ESCANER-3D\nelement vertex {len(v)}\n" + "".join(f"property float {x}\n" for x in ("x", "y", "z", "nx", "ny", "nz")) + "".join(f"property uchar {x}\n" for x in ("red", "green", "blue")) + f"element face {len(t)}\nproperty list uchar uint vertex_indices\nend_header\n"
    Path(ruta).write_bytes(h.encode() + a.tobytes() + f.tobytes())


def dataset(S, T, w):
    (S / "sparse/0").mkdir(parents=True, exist_ok=True); e = w / 4032; c = im = ""
    for i, M in enumerate(T):
        M = np.linalg.inv(M); q = R.from_matrix(M[:3, :3]).as_quat(); c += f"{i + 1} PINHOLE {w} {w * 3 // 4} {2850 * e} {2850 * e} {w / 2} {w * .375}\n"; im += f"{i + 1} {q[3]} {q[0]} {q[1]} {q[2]} {M[0, 3]} {M[1, 3]} {M[2, 3]} {i + 1} {i:05}.jpg\n\n"
    (S / "sparse/0/cameras.txt").write_text(c); (S / "sparse/0/images.txt").write_text(im); (S / "sparse/0/points3D.txt").write_text("")


def vistas():
    """Nuevas: a 60–75 cm de la tapa, de frente, de lado, de arriba y por detrás. 1 px por mm a esa distancia, por dos."""
    c = P0 + giro @ [0, .1, -.13]; return [mira(c + giro @ np.array(d) * 1., c) for d in ((0, .12, .68), (.42, .15, .52), (-.42, .15, .52), (.2, .42, .5), (-.25, .3, .6), (.62, .1, .25), (0, .55, .35))]


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("salida"); ap.add_argument("--fotos", type=int, default=100); ap.add_argument("--ancho", type=int, default=4032); ap.add_argument("--solo-fotos", action="store_true"); a = ap.parse_args()
    S = Path(a.salida); (S / "images").mkdir(parents=True, exist_ok=True); (S / "vistas").mkdir(exist_ok=True); hz, n = 10, 900; T = recorrido(n, hz); A = deriva(T, hz, np.random.default_rng(5)); hora = 100 + np.arange(n) / hz
    # Fotogramas clave como KeyframeRecorder: cada 6 cm o 10°.
    sel, u = [], None
    for i in range(3, n):
        if u is None or np.linalg.norm(T[i][:3, 3] - T[u][:3, 3]) > .06 or np.linalg.norm(R.from_matrix(T[i][:3, :3] @ T[u][:3, :3].T).as_rotvec()) > .17: sel.append(i); u = i
    sel = [sel[int(k * len(sel) / min(a.fotos, len(sel)))] for k in range(min(a.fotos, len(sel)))]
    dataset(S, T[sel], a.ancho); np.save(S / "exactas.npy", T[sel]); (S / "arkit.txt").write_text("\n".join(f"{hora[i]} " + " ".join(map(str, A[i].T.ravel())) for i in sel))
    V = vistas(); (S / "vistas/vistas.txt").write_text("\n".join(" ".join(map(str, M.T.ravel())) for M in V)); K = np.array([1400., 1400, 500, 400])
    for i, M in enumerate(V): z, rgb, cl = traza(M, K, 1000, 800); cv2.imwrite(str(S / f"vistas/f{i}.png"), rgb[..., ::-1]); cv2.imwrite(str(S / f"vistas/c{i}.png"), cl); np.save(S / f"vistas/z{i}.npy", z.astype(f32))
    vs, ts = [], []
    for c, m, r, _, _ in E:
        q = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * m; b = 8 * len(vs); vs.append(q @ r.T + c); ts += [[b + i for i in t] for t in ((0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3))]
    ply(S / "pieza.ply", np.vstack(vs), np.array(ts)); print(len(sel), "fotos; velocidad máxima", round(np.linalg.norm(np.diff(T[:, :3, 3], axis=0), axis=1).max() * hz, 2), "m/s")
    with get_context("spawn").Pool(4) as p:  # con «fork», los hilos de OpenCV se quedan trabados
        if not a.solo_fotos:
          with open(S / "video.sec", "wb") as f:
            f.write(b"SEC1"); [f.write(b) for b in p.imap(cuadro, [(i, T[i], A[i], hora[i]) for i in range(n)], 8)]
        list(p.imap_unordered(foto, [(k, T[i], a.ancho, S) for k, i in enumerate(sel)], 1))
