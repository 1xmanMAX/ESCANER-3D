"""Saca los archivos de una grabación con dos cámaras (camaras-N.escrec, DualRecorder.swift): python desempaqueta.py salida camaras-1.escrec camaras-2.escrec …"""
import json, struct, sys, zlib
from pathlib import Path

S = Path(sys.argv[1]).resolve(); n = 0
for f in sys.argv[2:]:
    b = Path(f).read_bytes(); assert b[:8] == b"ESCREC1\n", f; i = 8
    while i + 4 <= len(b):
        k = struct.unpack_from("<I", b, i)[0]; j = json.loads(b[i + 4:i + 4 + k]); i += 4 + k; k = struct.unpack_from("<I", b, i)[0]; d = b[i + 4:i + 4 + k]; i += 4 + k
        if j.get("tipo") != "archivo": continue
        p = (S / j["ruta"]).resolve(); assert p.is_relative_to(S), j["ruta"]; p.parent.mkdir(parents=True, exist_ok=True); p.write_bytes(zlib.decompress(d, -15) if j.get("zlib") else d); n += 1
print(n, "archivos en", S)
