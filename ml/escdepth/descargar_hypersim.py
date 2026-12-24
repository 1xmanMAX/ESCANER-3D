"""Descarga de Hypersim solo lo que usa EscDepth (color HDR y profundidad), sin bajar los ZIP enteros.

El conjunto completo ocupa ~1,9 TB; de cada escena basta con unos pocos fotogramas. Los ZIP admiten
lecturas parciales: se lee el índice y luego solo los archivos elegidos.
  python descargar_hypersim.py --out datos/hypersim --escenas 450 --por-camara 25
Licencia de los datos: CC BY-SA 3.0 (https://github.com/apple/ml-hypersim)."""
import argparse
import io
import re
import time
import urllib.error
import urllib.request
import zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

BASE = "https://docs-assets.developer.apple.com/ml-research/datasets/hypersim/v1/scenes"
LISTA = "https://raw.githubusercontent.com/apple/ml-hypersim/main/evermotion_dataset/analysis/metadata_images_split_scene_v1.csv"


def get(url, rng=None, tries=4):
    for i in range(tries):
        try:
            req = urllib.request.Request(url, headers={"Range": f"bytes={rng[0]}-{rng[1]}"} if rng else {})
            with urllib.request.urlopen(req, timeout=120) as r:
                if rng and r.status != 206:
                    raise RuntimeError("el servidor no admite lecturas parciales")
                return r.read()
        except (urllib.error.URLError, TimeoutError, ConnectionError):
            if i == tries - 1:
                raise
            time.sleep(2 ** (i + 1))


class Remote(io.RawIOBase):
    """Archivo remoto con lecturas por trozos de 1 MiB (zipfile hace muchas lecturas pequeñas)."""

    def __init__(self, url):
        self.url, self.pos, self.start, self.buf = url, 0, 0, b""
        with urllib.request.urlopen(urllib.request.Request(url, method="HEAD"), timeout=60) as r:
            self.size = int(r.headers["Content-Length"])

    def seekable(self): return True
    def readable(self): return True
    def tell(self): return self.pos

    def seek(self, off, whence=0):
        self.pos = off + (0, self.pos, self.size)[whence]
        return self.pos

    def read(self, n=-1):
        n = self.size - self.pos if n < 0 else min(n, self.size - self.pos)
        if n <= 0:
            return b""
        if not (self.start <= self.pos and self.pos + n <= self.start + len(self.buf)):
            self.start = self.pos
            self.buf = get(self.url, (self.pos, min(self.pos + max(n, 1 << 20), self.size) - 1))
        i = self.pos - self.start
        self.pos += n
        return self.buf[i:i + n]


def scene(name, out, per_cam):
    pat = re.compile(rf"{name}/images/(scene_cam_\d+)_(final_hdf5/frame\.(\d+)\.color|geometry_hdf5/frame\.(\d+)\.depth_meters)\.hdf5$")
    with zipfile.ZipFile(Remote(f"{BASE}/{name}.zip")) as z:
        frames = {}
        for n in z.namelist():
            if m := pat.match(n):
                frames.setdefault(m[1], {}).setdefault(m[3] or m[4], []).append(n)
        done = 0
        for f in frames.values():
            pairs = [v for _, v in sorted(f.items()) if len(v) == 2]
            for pair in pairs[:: max(1, len(pairs) // per_cam)][:per_cam]:
                for n in pair:
                    dst = Path(out, n)
                    if not dst.exists():
                        dst.parent.mkdir(parents=True, exist_ok=True)
                        tmp = dst.with_suffix(".tmp")
                        tmp.write_bytes(z.read(n))
                        tmp.rename(dst)
                done += 1
    return done


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--escenas", type=int, default=450)
    ap.add_argument("--por-camara", type=int, default=25)
    ap.add_argument("--hilos", type=int, default=8)
    a = ap.parse_args()
    # Solo escenas de entrenamiento del reparto oficial.
    names = sorted({l.split(",")[0] for l in get(LISTA).decode().splitlines() if l.strip().endswith("train")})[: a.escenas]
    total = 0

    def job(n):
        try:
            return n, scene(n, a.out, a.por_camara)
        except Exception as e:  # una escena rota no debe parar las demás
            return n, f"ERROR {e}"

    with ThreadPoolExecutor(a.hilos) as ex:
        for n, r in ex.map(job, names):
            print(n, r, flush=True)
            total += r if isinstance(r, int) else 0
    print(f"{total} fotogramas de {len(names)} escenas")
    assert total, "no se ha descargado nada"


if __name__ == "__main__":
    main()
