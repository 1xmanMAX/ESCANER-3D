"""Ejecuta una red que reconstruye desde varias fotos a la vez y guarda profundidad, poses y K en un .npz. Sin GPU.
  python multivista.py <captura> --red da3 --codigo depth-anything-3/src --pesos DA3-LARGE-1.1 --entrada fotos|poses|lidar --salida x.npz [--lado 504] [--fotos 48]
fotos: solo las fotos. poses: además K y las poses de ARKit (con la deriva de 3 mm de siempre). lidar: además el LiDAR de cada foto (solo Pi3X y MapAnything).
La profundidad es la z de cámara; en «fotos», en la escala propia de la red. Después, funde_multivista.py hace la malla y comun.py la mide."""
import argparse, resource, sys
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("ajuste.py").read_text().replace('if __name__ == "__main__":', "if False:"), str(AQUI.with_name("ajuste.py")), "exec"))


def apano():
    """Los PyTorch recientes ya no traen torch.jit.script, que estos repositorios usan solo para acelerar."""
    import torch
    if not hasattr(torch.jit, "script"): torch.jit.script = lambda f=None, **_: f if f else (lambda g: g)


def tiene_bf16():
    """Sin bf16 en la CPU, PyTorch lo emula y tarda muchísimo más que en precisión completa (los Mac M1 de GitHub no lo tienen)."""
    import platform, subprocess
    if platform.system() == "Darwin": return subprocess.run(["sysctl", "-n", "hw.optional.arm.FEAT_BF16"], capture_output=True, text=True).stdout.strip() == "1"
    f = Path("/proc/cpuinfo"); return f.exists() and any(x in f.read_text() for x in ("amx_bf16", "avx512_bf16", " bf16"))


def rapido(a, f, *x, **y):
    """bf16 en las capas que lo admiten (AMX, unas veces más rápido en esta CPU); --exacto lo quita para comprobar que no cambia nada."""
    import torch
    with torch.inference_mode(), torch.autocast("cpu", dtype=torch.bfloat16, enabled=not a.exacto and tiene_bf16()): return f(*x, **y)


RED = None  # para no cargar los pesos en cada ventana


def corre_da3(a, fotos, K, T, lidar):
    global RED
    # Sus exportadores (vídeo, splats) piden moviepy y más; aquí solo se usan las profundidades.
    import types; x = types.ModuleType("depth_anything_3.utils.export"); x.export = None; sys.modules.setdefault(x.__name__, x)
    from depth_anything_3.api import DepthAnything3
    from safetensors.torch import load_file
    if RED is None: RED = DepthAnything3(model_name=a.nombre); carga_ = True
    else: carga_ = False
    m = RED
    if carga_:
        falta = m.load_state_dict(load_file(a.pesos + "/model.safetensors"), strict=False); falta = [q for q in falta.missing_keys if "output_conv2_aux" not in q]; assert not falta, falta[:5]  # esas son capas compartidas, ya cargadas
        m.eval(); red = m.model.forward; m.model.forward = lambda *x, **y: rapido(a, red, *x, **y)
    t = time.time()
    ext = None if T is None else np.linalg.inv(T).astype(np.float32); ks = None if T is None else np.repeat(K[None], len(T), 0).astype(np.float32)
    p = m.inference(fotos, extrinsics=ext, intrinsics=ks, process_res=a.lado, ref_view_strategy="saddle_balanced"); E = np.tile(np.eye(4), (len(fotos), 1, 1)); E[:, :3] = p.extrinsics[:, :3]
    return p.depth, p.conf, np.linalg.inv(E), p.intrinsics, time.time() - t


def derecho(fotos, T, K):
    """Gira las fotos de 90 en 90 grados para que «arriba» quede arriba (mundo con y vertical, como en las capturas). Devuelve también cómo deshacerlo."""
    u = np.median([M_[:3, :3].T[:, 1] for M_ in T], 0); q = int(np.round(np.arctan2(u[0], -u[1]) / (np.pi / 2))) % 4  # cuartos de vuelta, en sentido antihorario
    h, w = fotos[0].shape[:2]; K = K.copy(); G = np.eye(4)
    for _ in range(q): K = np.array([[K[1, 1], 0, K[1, 2]], [0, K[0, 0], w - K[0, 2]], [0, 0, 1]]); h, w = w, h; G = G @ np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])
    return [np.rot90(f, q).copy() for f in fotos], T @ G, K, q


def ventanas(T, n):
    """Grupos de n fotos vecinas que cubren todas; cada foto se queda con el grupo en el que está más al centro. Devuelve (fotos, cuáles valen)."""
    c = T[:, :3, 3]; fondo = np.median(np.linalg.norm(c - c.mean(0), axis=1)); D = np.linalg.norm(c[:, None] - c[None], axis=2) / fondo + (1 - np.einsum("ni,mi->nm", T[:, :3, 2], T[:, :3, 2]))
    orden = np.argsort(D, 1)[:, :n]; faltan, centros = set(range(len(T))), []
    while faltan:  # el que cubra más de lo que falta con su mitad más cercana
        i = max(range(len(T)), key=lambda i: len(faltan & set(orden[i][: max(n // 2, 1)].tolist()))); centros.append(i); faltan -= set(orden[i][: max(n // 2, 1)].tolist())
    dueno = {j: min((i for i in centros if j in orden[i][: max(n // 2, 1)]), key=lambda i: D[i, j]) for j in range(len(T))}
    return [(orden[i], [q for q, j in enumerate(orden[i]) if dueno[j] == i]) for i in centros]


def tamano(a, h, w):
    s = a.lado / w; return round(h * s / 14) * 14, a.lado // 14 * 14


def corre_pi3x(a, fotos, K, T, lidar):
    import torch
    from pi3.models.pi3x import Pi3X
    from pi3.utils.geometry import recover_intrinsic_from_rays_d
    from safetensors.torch import load_file
    m = Pi3X(use_multimodal=T is not None); m.load_state_dict(load_file(a.pesos + "/model.safetensors"), strict=False); m.eval(); h, w = tamano(a, *fotos[0].shape[:2]); H, W = fotos[0].shape[:2]
    x = torch.from_numpy(np.stack([np.asarray(Image.fromarray(f).resize((w, h), Image.BOX)) for f in fotos])).permute(0, 3, 1, 2)[None].float() / 255; extra = {}
    if T is not None:
        k = np.diag([w / W, h / H, 1]) @ K; extra = dict(intrinsics=torch.tensor(np.repeat(k[None], len(T), 0)[None], dtype=torch.float32), poses=torch.tensor(T[None], dtype=torch.float32))
    if lidar is not None: extra["depths"] = torch.tensor(np.stack([np.asarray(Image.fromarray(np.where(c > 0, l, 0).astype(np.float32)).resize((w, h), Image.NEAREST)) for l, c in lidar])[None])
    cod, dec = m.encode, m.decode; f32_ = lambda r: tuple(q.float() if torch.is_tensor(q) and q.dtype == torch.bfloat16 else q for q in r)
    m.encode = lambda *x, **y: f32_(rapido(a, cod, *x, **y)); m.decode = lambda *x, **y: f32_(rapido(a, dec, *x, **y)); t = time.time()  # las cabezas, siempre en fp32
    with torch.inference_mode(): r = m(imgs=x, **extra)
    t = time.time() - t; lp = r["local_points"][0]; ks = recover_intrinsic_from_rays_d(torch.nn.functional.normalize(r["local_points"], dim=-1).float(), force_center_principal_point=True)[0].numpy()
    return lp[..., 2].numpy(), torch.sigmoid(r["conf"][0, ..., 0]).numpy(), r["camera_poses"][0].numpy(), ks, t


def escala(T, G):
    a, b = T[:, :3, 3] - T[:, :3, 3].mean(0), G[:, :3, 3] - G[:, :3, 3].mean(0); U, s, Vt = np.linalg.svd(a.T @ b); return (s * np.array([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])).sum() / (a**2).sum()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("captura"); ap.add_argument("--red", required=True); ap.add_argument("--codigo", required=True); ap.add_argument("--pesos", required=True); ap.add_argument("--entrada", default="fotos", choices=["fotos", "poses", "lidar"])
    ap.add_argument("--salida", required=True); ap.add_argument("--lado", type=int, default=504); ap.add_argument("--nombre", default="da3-large", help="variante de DA3"); ap.add_argument("--ventana", type=int, default=0, help="grupos de N fotos, como tendría que hacerlo el iPhone"); ap.add_argument("--derecho", action="store_true", help="con --ventana: enderezar las fotos hechas con el móvil en vertical; imprescindible en fotos reales"); ap.add_argument("--exacto", action="store_true"); ap.add_argument("--fotos", type=int, default=0, help="cuántas, repartidas; 0 = todas"); a = ap.parse_args(); sys.path.insert(0, a.codigo); apano()
    D = Path(a.captura); S = Path(a.salida).parent; S.mkdir(parents=True, exist_ok=True); (S / D.name).mkdir(exist_ok=True); k, poses, depths, photos, arkit, fu = carga(D, S / D.name, None); n = len(photos)
    usa = np.arange(n) if not a.fotos else np.unique(np.linspace(0, n - 1, a.fotos).round().astype(int)); K = np.array([[k[0], 0, k[2]], [0, k[1], k[3]], [0, 0, 1]])
    corre, lid = globals()["corre_" + a.red], [(fu["LiDAR"][0][i], fu["LiDAR"][1][i]) for i in usa] if a.entrada == "lidar" else None
    if a.ventana:
        assert a.entrada != "fotos", "las ventanas se unen con las poses de ARKit"; vs, r, t = ventanas(arkit[usa], a.ventana), [None] * len(usa), 0
        for grupo, valen in vs:
            fo, Tg, Kg, giro = [photos[usa[i]] for i in grupo], arkit[usa[grupo]], K, 0
            if a.derecho: fo, Tg, Kg, giro = derecho(fo, Tg, K)
            d, c, T, ks, x = corre(a, fo, Kg, Tg, lid and [lid[i] for i in grupo]); d, c = (np.rot90(y, -giro, (1, 2)) for y in (d, c)); assert not (giro and lid); t += x; e = escala(T, Tg) if a.red != "da3" else 1  # DA3 ya la pone
            for q in valen: r[grupo[q]] = (d[q] * e, c[q], arkit[usa[grupo[q]]], ks[q])
        d, c, T, ks = map(np.stack, zip(*r)); print(f"{len(vs)} ventanas de {a.ventana}, {t / len(vs):.1f} s cada una")
    else:
        d, c, T, ks, t = corre(a, [photos[i] for i in usa], K, None if a.entrada == "fotos" else arkit[usa], lid)
    np.savez(a.salida, d=np.asarray(d, np.float32), c=np.asarray(c, np.float32), T=T, k=ks, usa=usa, entrada=a.entrada, s=t)
    print(f"{D.name} {a.red} {Path(a.pesos).name} {a.entrada}: {len(usa)} fotos a {d.shape[2]}×{d.shape[1]}, {t:.0f} s en esta CPU, memoria máxima {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6:.1f} GB", flush=True)
