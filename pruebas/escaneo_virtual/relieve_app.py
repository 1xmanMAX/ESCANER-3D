"""Lo mismo que hará la app al «Mejorar con IA y fotos» (ShapeRefiner.swift): LiDAR y poses de ARKit → malla → alinear fotos → esc_relieve, con la red
y su entrada sacada de la malla → esc_acabado. La red es PromptDA en PyTorch, no Core ML.
  python relieve_app.py <captura> … --nucleo libescaner_core.so --promptda-repo PromptDA --ckpt prompt-depth-anything-vits-transparent.ckpt"""
import argparse
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("complejos.py").read_text().split("\nap = argparse")[0], "complejos", "exec"))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("capturas", nargs="+"); ap.add_argument("--nucleo", required=True); ap.add_argument("--promptda-repo", required=True); ap.add_argument("--ckpt", required=True); ap.add_argument("--lados", action="store_true", help="guardar aparte las dos caras de lo fino, al escanear")
a = ap.parse_args(); L = core(a.nucleo); PESO, MOTAS, PLANO = 0.5, 150, -1; a.objeto = True; P, PP = C.c_void_p, C.POINTER(C.c_void_p)
RED = C.CFUNCTYPE(C.c_uint8, C.c_char_p, f32p, f32p, P)
for n, r, t in [("mesh_load", P, [C.c_char_p]), ("fotos_alinear", C.c_int32, [C.c_char_p, C.c_char_p, P, P, P, C.c_char_p, C.c_size_t]),
                ("acabado", C.c_int32, [C.c_char_p, P, P, P, PP, P, C.c_char_p, C.c_size_t]), ("relieve", C.c_int32, [C.c_char_p, P, f32, RED, P, P, PP, P])]:
    f = getattr(L, "esc_" + n); f.restype, f.argtypes = r, t
import sys, torch
sys.path.insert(0, a.promptda_repo)
from promptda.promptda import PromptDA
net = PromptDA("vits", a.ckpt).eval()


@RED
def red(foto, entra, sale, _):
    im = np.asarray(Image.open(foto.decode()).convert("RGB").resize((1008, 756)))
    with torch.no_grad():
        x = net(torch.from_numpy(im.copy()).permute(2, 0, 1)[None].float() / 255, torch.from_numpy(np.ctypeslib.as_array(entra, (192, 256)).copy())[None, None])
    np.ctypeslib.as_array(sale, (756, 1008))[:] = x[0, 0].numpy(); return 1


for cap in a.capturas:
    D = Path(cap); S = D / "app"; S.mkdir(exist_ok=True); k, poses, depths, photos, arkit, fuentes = carga(D, S, L); prof, conf = fuentes["LiDAR"]
    mide = medidor(D, depths, poses, k, 0.005); g = np.load(D / "verdad.npz")["triangulos"].astype(float); tree = cKDTree(sample(g, max(np.ptp(g.reshape(-1, 3), 0).max() / 500, 0.0005), np.random.default_rng(5)))
    dataset(S, photos, k, arkit); (S / "sparse/0/images_arkit.txt").unlink(missing_ok=True); d = str(S).encode()
    v, t, c = scan(L, list(zip(prof, conf, photos, arkit)), k, 0.005, S / "lidar.ply"); err = C.create_string_buffer(512)

    def fila(n, v, t, c, x=""):
        r = mide(v, t); print(f"{D.name:13s} {n:18s} forma {r['forma_medio']:5.2f} (p95 {r['forma_p95']:5.1f}) mm  a 5 mm {r['forma_cub5']:5.1f} %, a 2 mm {r['forma_cub2']:5.1f} %  {x}", flush=True)
        np.savez(D / f"malla_{n.replace(' ', '')}.npz", v=v, t=t, c=c if len(c) == len(v) else np.full((len(v), 3), 180, np.uint8), e=tree.query(v, workers=-1)[0])

    fila("LiDAR", v, t, c)
    assert L.esc_fotos_alinear(d, str(S / "lidar.ply").encode(), None, None, None, err, 512) == 0, err.value
    m, rel, fin, inf = L.esc_mesh_load(str(S / "lidar.ply").encode()), C.c_void_p(), C.c_void_p(), (C.c_uint32 * 3)(); t0 = time.time()
    assert L.esc_acabado(d, m, None, None, C.byref(fin), None, err, 512) == 0; L.esc_mesh_export(fin, str(S / "a.ply").encode(), 0); fila("LiDAR + afinar", *ply(S / "a.ply"), [], f"{time.time() - t0:.0f} s"); t0 = time.time()
    assert L.esc_relieve(d, m, 0.003, red, None, None, C.byref(rel), inf) == 0; t1 = time.time(); L.esc_mesh_export(rel, str(S / "r.ply").encode(), 0); fila("relieve", *ply(S / "r.ply"), [], f"{t1 - t0:.0f} s, con red {inf[1]}/{inf[0]}")
    assert L.esc_acabado(d, rel, None, None, C.byref(fin), None, err, 512) == 0; L.esc_mesh_export(fin, str(S / "ra.ply").encode(), 0); fila("relieve + afinar", *ply(S / "ra.ply"), [], f"+ {time.time() - t1:.0f} s")
