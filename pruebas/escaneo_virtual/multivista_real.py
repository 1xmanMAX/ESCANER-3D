"""`esc_multivista`, como la llama la app, y el vóxel del TSDF, con objetos REALES (MobileBrick; ver objetos_reales.py, de donde salen la lectura y la medida).
  python multivista_real.py <…/test/audi> <…/test/camera> … --codigo … --pesos DA3-LARGE-1.1 --nombre da3-large --nucleo libescaner_core.so [--guarda carpeta] [--casos voxel,guia,fotos]
Los argumentos, los de multivista_iphone.py. Las poses son las refinadas por los autores del banco: no se alinean ni llevan deriva."""
import sys
from pathlib import Path

AQUI = Path(__file__).resolve()
exec(compile(AQUI.with_name("multivista_iphone.py").read_text().split("\nfor cap in a.capturas:")[0], str(AQUI.with_name("multivista_iphone.py")), "exec"))
banco = {"__name__": "banco", "__file__": str(AQUI.with_name("objetos_reales.py"))}; exec(compile(AQUI.with_name("objetos_reales.py").read_text(), "objetos_reales", "exec"), banco)
import trimesh
tabla = {}
for cap in a.capturas:
    D = Path(cap); r = banco["lee_objeto"](D); r = [r[i] for i in np.unique(np.linspace(0, len(r) - 1, 48).round().astype(int))]; G = trimesh.load(D / "mesh/gt_mesh.ply", process=False); G = np.asarray(G.vertices)[np.asarray(G.faces)]; err = C.create_string_buffer(512)
    S = (a.guarda or D) / f"mv_{D.name}"; T = np.stack([x["T"] for x in r]); dataset(S, [x["foto"] for x in r], r[0]["k"], T); (S / "sparse/0/images_arkit.txt").unlink(missing_ok=True); d = str(S).encode(); H, W = r[0]["foto"].shape[:2]
    (S / "sparse/0/cameras.txt").write_text("".join(f"{i + 1} PINHOLE {W} {H} {x['k'][0]} {x['k'][1]} {x['k'][2]} {x['k'][3]}\n" for i, x in enumerate(r)))  # cada foto, su enfoque
    ls = [q.split() for q in (S / "sparse/0/images.txt").read_text().splitlines() if q.strip()]; (S / "sparse/0/images.txt").write_text("".join(" ".join([*q[:8], str(i + 1), q[9]]) + "\n\n" for i, q in enumerate(ls)))

    def fila(n, v, t, x=""):
        m = banco["mide_malla"](v, t, G); tabla.setdefault(n, []).append(m); print(f"{D.name:11s} {n:26s} sitio {m[0]:5.2f} · forma {m[4]:5.2f} (p95 {m[5]:4.1f}) mm · a 5 mm {m[6]:3.0f} % · a 2 mm {m[7]:3.0f} %  {x}", flush=True)

    lidar = lambda vox: scan(L, [(np.ascontiguousarray(x["l"]), np.ascontiguousarray(x["c"]), x["foto"], x["T"]) for x in r], banco["Ks"]([x["k"] for x in r]), vox, S / "lidar.ply")
    for vox in (0.005, 0.004, 0.0025, 0.002) if "voxel" in a.casos else ():
        v, t, _ = lidar(vox); fila(f"LiDAR {vox * 1000:g} mm", v, t, f"{len(t) // 1000} mil triángulos")
    v, t, _ = lidar(0.003); fila("LiDAR 3 mm", v, t, f"{len(t) // 1000} mil triángulos")
    for caso in [c for c in a.casos.split(",") if c != "voxel"]:
        g = L.esc_mesh_load(str(S / "lidar.ply").encode()) if caso == "guia" else None; vect.clear(); seg[0] = 0; m, i, t0 = P(), Inf(), time.time()
        assert L.esc_multivista(d, g, a.voxel, a.ventana, red, PROG(lambda x, _: 1), None, C.byref(m), C.byref(i), err, 512) == 0, err.value.decode()
        n = f"{Path(a.pesos).name} {caso}"; L.esc_mesh_export(m, str(S / "mv.ply").encode(), 0); fila(n, *ply(S / "mv.ply"), f"red {seg[0]:.0f} s y {time.time() - t0 - seg[0]:.0f} s más, {i.ventanas} ventanas, desacuerdo {100 * i.antes:.2f} → {100 * i.despues:.2f} %, ajustado {i.ajustado}")
        if a.sin_afinar: continue
        f = P(); assert L.esc_acabado(d, m, None, None, C.byref(f), None, err, 512) == 0, err.value; L.esc_mesh_export(f, str(S / "mva.ply").encode(), 0); fila(n + " y afinar", *ply(S / "mva.ply")); L.esc_mesh_free(m); L.esc_mesh_free(f)
print("\nMEDIA de", len(a.capturas))
for n, x in tabla.items(): m = np.mean(x, 0); print(f"{n:26s} sitio {m[0]:5.2f} · forma {m[4]:5.2f} (p95 {m[5]:4.1f}) mm · a 5 mm {m[6]:3.0f} % · a 2 mm {m[7]:3.0f} %")
