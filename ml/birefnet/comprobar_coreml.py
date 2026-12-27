"""Ejecuta Recorte.mlpackage en un Mac: igualdad con PyTorch, tiempo y memoria máxima en CPU, GPU y Neural Engine.
  python comprobar_coreml.py --piezas piezas --modelo Recorte.mlpackage --fotos carpeta [--n 6] [--recortes carpeta --nombre coreml8]
Cada modo va en su propio proceso, para medir su memoria y que un cierre por falta de ella no tumbe la prueba. Con --recortes guarda los de todas las fotos (con el primer modo que cuadre), para recorte_vision.py."""
import argparse, resource, subprocess, sys, tempfile, time
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).parent)); MODOS = {"CPU": "CPU_ONLY", "CPU+GPU": "CPU_AND_GPU", "CPU+Neural Engine": "CPU_AND_NE", "todo": "ALL"}


def corre(modelo, modo, fotos, sale):
    import coremltools as ct
    t = time.time(); m = ct.models.MLModel(modelo, compute_units=getattr(ct.ComputeUnit, MODOS[modo])); lado = m.get_spec().description.input[0].type.imageType.width; r, ms = [], []
    for i, f in enumerate(fotos):
        im = Image.open(f).convert("RGB").resize((lado, lado), Image.BILINEAR); t1 = time.time(); r.append(m.predict({"image": im})["alpha"].squeeze().astype(np.float32)); ms.append(time.time() - t1)
        if not i: print(f"{modo}: carga y primera {time.time() - t:.1f} s", flush=True)
    np.save(sale, np.stack(r)); print(f"{modo}: {1000 * np.median(ms[1:] or ms):.0f} ms por foto, memoria máxima {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / (1e9 if sys.platform == 'darwin' else 1e6):.1f} GB, valores raros {sum(int((~np.isfinite(x)).sum()) for x in r)}", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("--piezas"); ap.add_argument("--modelo", required=True); ap.add_argument("--fotos", required=True); ap.add_argument("--n", type=int, default=6); ap.add_argument("--recortes"); ap.add_argument("--nombre", default="coreml"); ap.add_argument("--modo"); ap.add_argument("--sale"); a = ap.parse_args()
    todas = sorted(p for p in Path(a.fotos).iterdir() if p.suffix.lower() in (".jpg", ".png")); fotos = todas[::max(1, len(todas) // a.n)][:a.n]
    if a.modo: corre(a.modelo, a.modo, todas if a.n < 0 else fotos, a.sale); sys.exit()
    import torch
    from convert_coreml import carga
    import coremltools as ct
    lado = ct.utils.load_spec(a.modelo).description.input[0].type.imageType.width; e = carga(a.piezas); ref = []
    with torch.no_grad():
        for f in fotos: ref.append(e(torch.from_numpy(np.asarray(Image.open(f).convert("RGB").resize((lado, lado), Image.BILINEAR)).copy()).permute(2, 0, 1)[None].float() / 255).squeeze().numpy())
    del e; ref = np.stack(ref); bueno = None; T = Path(tempfile.mkdtemp())
    for modo in MODOS:
        s = T / f"{modo[:4]}{len(modo)}.npy"
        try: q = subprocess.run([sys.executable, __file__, "--modelo", a.modelo, "--fotos", a.fotos, "--n", str(a.n), "--modo", modo, "--sale", str(s)], timeout=900)
        except subprocess.TimeoutExpired: print(f"{modo}: más de 15 minutos", flush=True); continue
        if q.returncode or not s.exists(): print(f"{modo}: SE CIERRA (código {q.returncode})", flush=True); continue
        o = np.load(s); d = np.abs(o - ref); igual = ((o > .5) == (ref > .5)).mean() * 100; print(f"  frente a PyTorch: diferencia media {d.mean():.5f}, píxeles del mismo lado {igual:.3f} %", flush=True)
        if igual > 99.8 and bueno is None: bueno = modo
    if bueno is None: sys.exit("ningún modo cuadra con PyTorch")
    if a.recortes:
        s = T / "todas.npy"; subprocess.run([sys.executable, __file__, "--modelo", a.modelo, "--fotos", a.fotos, "--n", "-1", "--modo", bueno, "--sale", str(s)], check=True)
        for f, y in zip(todas, np.load(s)): Image.fromarray((y.clip(0, 1) * 255).round().astype(np.uint8)).resize(Image.open(f).size, Image.BILINEAR).save(Path(a.recortes) / f"{f.stem}_{a.nombre}.png")
