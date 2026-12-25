"""Escanea el portátil simulado con el núcleo de la app y mide la malla antes y después de aplanar y aligerar.
  pip install numpy scipy
  (cd ../../core && cargo rustc --release --lib --crate-type cdylib)
  python medir.py --nucleo ../../core/target/release/libescaner_core.so --nivel normal --voxel 0.005
Niveles: perfecto, normal, duro (ver escena.py). Tarda 1–2 min; el LiDAR simulado se guarda en --tmp."""
import argparse
import ctypes as C
import os
import tempfile
from pathlib import Path

import numpy as np

import escena
from nucleo import Ligera, Planos, Reloj, datos, extraer, fundir, linea, medir, nucleo, peso, u32

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--nucleo", required=True); ap.add_argument("--nivel", default="normal", choices=["perfecto", "normal", "duro"]); ap.add_argument("--voxel", type=float, default=0.005)
ap.add_argument("--tolerancia", type=float, default=0.006); ap.add_argument("--error", type=float, default=0.001); ap.add_argument("--tmp", default=tempfile.gettempdir())
a = ap.parse_args(); L, tmp = nucleo(a.nucleo), Path(a.tmp); tsdf = tmp / f"{a.nivel}_{a.voxel}.tsdf"
if not tsdf.exists():
    fundir(L, escena.capturar(a.nivel), a.voxel, tsdf)

n, nombre = u32(), f"{a.nivel} {a.voxel * 1000:g} mm · "
mallas = [("sin suavizar", extraer(L, tsdf, 0), 0.0), ("hoy (suavizado 3)", extraer(L, tsdf, 3), 0.0)]
hoy = mallas[1][1]
with Reloj() as r:
    plana = L.esc_mesh_aplanar(hoy, Planos(a.tolerancia, 0, 0), C.byref(n))
mallas.append((f"aplanada ({n.value} planos)", plana, r.s))
for texto, origen, p in [("ligera sin aplanar", hoy, Ligera(a.error, 0, 0, 40)), ("aplanada y ligera", plana, Ligera(a.error, 0, 0, 40)), ("ídem sin mirar color", plana, Ligera(a.error, -1, 0, 40)),
                         ("ídem, error × 2", plana, Ligera(2 * a.error, -1, 0, 40))]:
    with Reloj() as r:
        m = L.esc_mesh_aligerar(origen, p)
    mallas.append((texto, m, r.s))
for texto, m, s in mallas:
    v, t, _ = datos(L, m)
    print(linea(nombre + texto, medir(v, t)), f"PLY {peso(L, m, 0, tmp / f'{tsdf.name}.ply'):.2f} OBJ {peso(L, m, 1, tmp / f'{tsdf.name}.obj'):.2f} MB {s:.2f} s", flush=True)
z, y = tmp / f"{tsdf.name}.z", tmp / f"{tsdf.name}.y"
for perdida in (0, 1):
    L.esc_tsdf_comprimir(str(tsdf).encode(), str(z).encode(), perdida); L.esc_tsdf_descomprimir(str(z).encode(), str(y).encode())
    print(f"{nombre}tsdf.bin {os.path.getsize(tsdf) / 1e6:.1f} → {os.path.getsize(z) / 1e6:.1f} MB", "con pérdida" if perdida else ("idéntico" if np.array_equal(np.fromfile(tsdf, np.uint8), np.fromfile(y, np.uint8)) else "DISTINTO"))
z.unlink(); y.unlink()
