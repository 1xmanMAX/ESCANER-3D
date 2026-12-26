"""La función de la app, `esc_multivista`, con la red en PyTorch en lugar de Core ML; y encima, el afinado con las fotos (`esc_acabado`).
  python multivista_iphone.py <captura> … --codigo Depth-Anything-3/src --pesos DA3-LARGE-1.1 --nombre da3-large --nucleo libescaner_core.so [--ventana 8] [--bits 8] [--guarda carpeta] [--casos guia,fotos]
LiDAR y poses con 3 mm de deriva → malla (la guía) → alinear fotos → red por ventanas → malla. `guia`: con esa malla de ancla; `fotos`: sin LiDAR en ningún paso, y con
las poses sin alinear, porque alinearlas pide una malla. `--guarda` deja lo que da la red y no la repite si las poses y los pesos son los mismos."""
import argparse, ctypes as C, hashlib, sys
from pathlib import Path

AQUI = Path(__file__).resolve(); sys.path[:0] = [str(AQUI.parent), str(AQUI.parents[2] / "ml/da3")]
exec(compile(AQUI.with_name("ventanas_da3.py").read_text().split("\nap = argparse")[0], str(AQUI.with_name("ventanas_da3.py")), "exec"))
exec(compile(AQUI.with_name("acabado.py").read_text().split("\nap = argparse")[0].split("\nexec(")[-1].split("\n", 1)[1], "acabado", "exec"))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("capturas", nargs="+"); ap.add_argument("--codigo", required=True); ap.add_argument("--pesos", required=True); ap.add_argument("--nombre", required=True); ap.add_argument("--nucleo", required=True); ap.add_argument("--ventana", type=int, default=8); ap.add_argument("--bits", type=int, default=8, choices=[4, 6, 8, 16])
ap.add_argument("--voxel", type=float, default=0.003); ap.add_argument("--guarda", type=Path); ap.add_argument("--casos", default="guia,fotos"); ap.add_argument("--sin-afinar", action="store_true"); a = ap.parse_args(); a.objeto = True; PESO, MOTAS, PLANO = 0.5, 150, -1; L, P = core(a.nucleo), C.c_void_p


class Inf(C.Structure):
    _fields_ = [(n, t) for n, t in (("fotos", u32), ("ventanas", u32), ("con_guia", u32), ("antes", f32), ("despues", f32), ("ajustado", u32))]


RED = C.CFUNCTYPE(C.c_uint8, C.POINTER(C.c_char_p), C.POINTER(u32), u32, f32p, f32p, f32p, f32p, P); PROG = C.CFUNCTYPE(C.c_uint8, f32, P)
for n, r, t in [("mesh_load", P, [C.c_char_p]), ("fotos_alinear", C.c_int32, [C.c_char_p, C.c_char_p, P, P, P, C.c_char_p, C.c_size_t]), ("acabado", C.c_int32, [C.c_char_p, P, P, P, C.POINTER(P), P, C.c_char_p, C.c_size_t]),
                ("multivista", C.c_int32, [C.c_char_p, P, f32, u32, RED, PROG, P, C.POINTER(P), C.POINTER(Inf), C.c_char_p, C.c_size_t])]:
    f = getattr(L, "esc_" + n); f.restype, f.argtypes = r, t
import torch
red_, vect, seg = None, {}, [0.0]


@RED
def red(fotos, ids, n, poses, prof, conf, cam, _):
    global red_
    try:
        t0 = time.time(); e = np.ctypeslib.as_array(poses, (n, 9)).copy(); clave = hashlib.sha1(b"".join(fotos[i] for i in range(n)) + np.round(e, 5).tobytes() + f"{Path(a.pesos).name}{a.bits}".encode()).hexdigest()[:16]
        cache = a.guarda and a.guarda / f"red_{clave}.npz"
        if cache and cache.exists(): z = np.load(cache); d, c, q = z["d"], z["c"], z["q"]
        else:
            red_ = red_ or Red(a); R = red_
            with torch.inference_mode(), torch.autocast("cpu", dtype=torch.bfloat16):
                for i in range(n):
                    if ids[i] not in vect: vect[ids[i]] = R.p.f(torch.from_numpy(np.asarray(Image.open(fotos[i].decode()).convert("RGB").resize((504, 378), Image.BOX)).copy()).permute(2, 0, 1)[None].float() / 255).float()
                *r, q = R.p.v.setdefault(n, R.Q.Vistas(R.r, n, 378, 504, 2048).eval())(torch.cat([vect[ids[i]] for i in range(n)]), torch.from_numpy(e))
            with torch.inference_mode(): h = [R.p.c(*[k[i : i + 1].float() for k in r]) for i in range(n)]; d, c, q = torch.cat([x for x, _ in h]).numpy(), torch.cat([x for _, x in h]).numpy(), q.float().numpy()
            if cache: a.guarda.mkdir(parents=True, exist_ok=True); np.savez(cache, d=d.astype(np.float32), c=c.astype(np.float32), q=q)
        np.ctypeslib.as_array(prof, (n, 378, 504))[:] = d; np.ctypeslib.as_array(conf, (n, 378, 504))[:] = c; np.ctypeslib.as_array(cam, (n, 9))[:] = q; seg[0] += time.time() - t0; return 1
    except Exception as x: print("red:", repr(x), flush=True); return 0


for cap in a.capturas:
    D = Path(cap); S = D / "app_mv"; S.mkdir(exist_ok=True); (D / "app").mkdir(exist_ok=True); k, poses, depths, photos, arkit, fu = carga(D, D / "app", L); mide = medidor(D, depths, poses, k, 0.005); err = C.create_string_buffer(512)

    def fila(n, v, t, x=""):
        r = mide(v, t); print(f"{D.name:12s} {n:34s} forma {r['forma_medio']:5.2f} (p95 {r['forma_p95']:5.2f}) mm  a 5 mm {r['forma_cub5']:5.1f} %, a 2 mm {r['forma_cub2']:5.1f} %  {x}", flush=True)
        if a.guarda: a.guarda.mkdir(parents=True, exist_ok=True); np.savez(a.guarda / f"malla_{D.name}_{n.replace(' ', '')}.npz", v=v, t=t)

    v, t, _ = scan(L, list(zip(*fu["LiDAR"], photos, arkit)), k, 0.005, S / "lidar.ply"); fila("LiDAR", v, t)
    for caso in a.casos.split(","):
        dataset(S, photos, k, arkit); (S / "sparse/0/images_arkit.txt").unlink(missing_ok=True); d, g = str(S).encode(), None
        if caso == "guia": assert L.esc_fotos_alinear(d, str(S / "lidar.ply").encode(), None, None, None, err, 512) == 0, err.value; g = L.esc_mesh_load(str(S / "lidar.ply").encode())
        vect.clear(); seg[0] = 0; m, i, t0 = P(), Inf(), time.time(); r = L.esc_multivista(d, g, a.voxel, a.ventana, red, PROG(lambda x, _: 1), None, C.byref(m), C.byref(i), err, 512); assert r == 0, (r, err.value.decode()); t1 = time.time() - t0
        n = f"{Path(a.pesos).name} {a.bits}b {caso}"; L.esc_mesh_export(m, str(S / "mv.ply").encode(), 0); fila(n, *ply(S / "mv.ply"), f"red {seg[0]:.0f} s y {t1 - seg[0]:.0f} s más; {i.fotos} fotos, {i.ventanas} ventanas, {i.con_guia} con guía, desacuerdo {100 * i.antes:.2f} → {100 * i.despues:.2f} %, ajustado {i.ajustado}")
        if a.sin_afinar: continue
        f, t0 = P(), time.time(); assert L.esc_acabado(d, m, None, None, C.byref(f), None, err, 512) == 0, err.value; L.esc_mesh_export(f, str(S / "mva.ply").encode(), 0); fila(n + " y afinar", *ply(S / "mva.ply"), f"+ {time.time() - t0:.0f} s"); L.esc_mesh_free(m); L.esc_mesh_free(f)
