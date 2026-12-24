"""Servidor propio: una foto (con o sin fondo recortado) → modelo 3D completo.

Los generadores (TRELLIS y similares) necesitan una GPU NVIDIA de ≥ 16 GB: no caben en el iPhone.
El modelo sale sin medidas; la app le da el tamaño y la posición reales con el LiDAR.

  pip install fastapi uvicorn python-multipart pillow numpy
  ESCANER_TOKEN=una-clave-larga python servidor.py --motor trellis --trellis-repo /ruta/TRELLIS
  python servidor.py --motor prueba      # sin GPU: devuelve una figura fija, para probar la conexión

POST /generar  (Authorization: Bearer <token>; formulario con el archivo "foto")
Respuesta binaria little-endian: b"ESCM", u32 vértices, u32 triángulos, f32×3 posiciones (y arriba),
u8×3 colores, u32×3 índices."""
import argparse
import hmac
import io
import os
import struct
import sys
import threading

import numpy as np
from fastapi import FastAPI, File, Header, HTTPException, Response, UploadFile
from PIL import Image

MAX_BYTES = 30 << 20


def pack(v, c, f):
    v, c, f = np.asarray(v, "<f4"), np.asarray(c, "u1"), np.asarray(f, "<u4")
    assert v.shape[1] == c.shape[1] == f.shape[1] == 3 and len(v) == len(c) and (not len(f) or f.max() < len(v))
    return b"ESCM" + struct.pack("<II", len(v), len(f)) + v.tobytes() + c.tobytes() + f.tobytes()


class Prueba:
    """Prisma en L del color medio de la foto."""

    def __call__(self, image):
        rgb = np.asarray(image.convert("RGB")).reshape(-1, 3).mean(0).astype("u1")
        outline = np.array([[0, 0], [1, 0], [1, 0.4], [0.4, 0.4], [0.4, 1], [0, 1]], float)
        v = np.concatenate([np.c_[outline, np.zeros(6)], np.c_[outline, np.full(6, 0.5)]])
        cap = np.array([[0, 1, 2], [0, 2, 3], [0, 3, 5], [3, 4, 5]])
        side = [t for i in range(6) for j in [(i + 1) % 6] for t in ([i, j, j + 6], [i, j + 6, i + 6])]
        return v, np.tile(rgb, (12, 1)), np.concatenate([cap[:, ::-1], cap + 6, side])


class Trellis:
    """microsoft/TRELLIS (MIT). Sin probar en este repositorio: no hay GPU en el entorno de desarrollo."""

    def __init__(self, repo):
        sys.path.insert(0, repo)
        os.environ.setdefault("SPCONV_ALGO", "native")
        from trellis.pipelines import TrellisImageTo3DPipeline
        self.pipe = TrellisImageTo3DPipeline.from_pretrained("microsoft/TRELLIS-image-large")
        self.pipe.cuda()

    def __call__(self, image):
        # Con canal alfa, TRELLIS usa nuestro recorte; si no, quita él el fondo.
        m = self.pipe.run(image, seed=1, formats=["mesh"])["mesh"][0]
        v = m.vertices.detach().cpu().numpy()
        color = m.vertex_attrs[:, :3].detach().cpu().numpy() if m.vertex_attrs is not None else np.full((len(v), 3), 0.7)
        # TRELLIS usa z hacia arriba; la app, y hacia arriba.
        return np.stack([v[:, 0], v[:, 2], -v[:, 1]], 1), (np.clip(color, 0, 1) * 255).astype("u1"), m.faces.cpu().numpy()


def create_app(engine, token):
    app, lock = FastAPI(), threading.Lock()

    @app.post("/generar")
    def generar(foto: UploadFile = File(...), authorization: str = Header("")):
        if token and not hmac.compare_digest(authorization.encode(), f"Bearer {token}".encode()):
            raise HTTPException(401, "token incorrecto")
        data = foto.file.read(MAX_BYTES + 1)
        if len(data) > MAX_BYTES:
            raise HTTPException(413, "foto demasiado grande")
        try:
            image = Image.open(io.BytesIO(data))
            image.load()
        except Exception as e:
            raise HTTPException(400, "no es una imagen válida") from e
        with lock:  # una petición a la vez: el modelo ocupa toda la GPU
            return Response(pack(*engine(image)), media_type="application/octet-stream")

    @app.get("/estado")
    def estado():
        return {"motor": type(engine).__name__}

    return app


if __name__ == "__main__":
    import uvicorn
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--motor", choices=["trellis", "prueba"], default="trellis")
    ap.add_argument("--trellis-repo")
    ap.add_argument("--host", default="127.0.0.1", help="0.0.0.0 para aceptar al iPhone por la red local")
    ap.add_argument("--port", type=int, default=8000)
    a = ap.parse_args()
    token = os.environ.get("ESCANER_TOKEN", "")
    if a.host != "127.0.0.1" and not token:
        sys.exit("Define ESCANER_TOKEN antes de abrir el servidor a la red.")
    uvicorn.run(create_app(Trellis(a.trellis_repo) if a.motor == "trellis" else Prueba(), token), host=a.host, port=a.port)
