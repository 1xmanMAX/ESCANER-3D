#!/usr/bin/env bash
# ¿Qué le hace la mejora con fotos a una habitación? Una zona de una sala real (MuSHRoom, CC BY 4.0) por trabajo: OBJETO=desde_hasta_deriva (fotos y mm). Solo salen cifras.
#   OBJETO=60_120_10 NUCLEO=… EJEMPLOS=core/target/release/examples ./sala_ci.sh CARPETA
set -euo pipefail
Q="$(cd "$(dirname "$0")" && pwd)"; T="$1"; mkdir -p "$T"; IFS=_ read -r A B DERIVA <<< "$OBJETO"
curl -sSfL --retry 5 "https://zenodo.org/records/10230733/files/computer_iphone.tar.gz?download=1" | tar xz -C "$T"
DERIVA="${DERIVA:-0}" python "$Q/sala_convierte.py" "$T/room_datasets/computer/iphone/long_capture" "$T/z" "$A" "$B"
(cd core && cargo build --release --features densa --example panorama 2>&1 | tail -1)
"$EJEMPLOS/panorama" "$T/z" "$T/lidar.ply" "$T/rec" recorrido 512 5 > "$T/rec.txt"
prueba() { n="$1"; shift; "$EJEMPLOS/densa" "$T/z" "$T/$n" guia="$T/lidar.ply" voxel=0.008 "$@" | tail -1; cp "$T/$n/malla.ply" "$T/$n.ply"; }
prueba densa_013
prueba densa_sin_mover_fotos poses=0
prueba densa_estricta acuerdo=5 cmax=0.35
prueba densa_sin_relleno relleno=0
"$EJEMPLOS/acabado" "$T/z" "$T/lidar.ply" "$T/acabado.ply" || true
python "$Q/capas.py" "$T"/{lidar,densa_013,densa_sin_mover_fotos,densa_estricta,densa_sin_relleno}.ply $([ -f "$T/acabado.ply" ] && echo "$T/acabado.ply")
