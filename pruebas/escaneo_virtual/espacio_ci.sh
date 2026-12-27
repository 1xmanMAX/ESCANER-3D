#!/usr/bin/env bash
# Un espacio solo con fotos seguidas, hasta la superficie, en un Mac de Actions (reales.yml, guion=espacio_ci.sh, objetos=["0:60","0:120:2","240:360:2"]). Baja 0,53 GB de Zenodo (MuSHRoom, CC BY 4.0). Solo salen cifras.
set -euo pipefail
Q="$(cd "$(dirname "$0")" && pwd)"; T="$1"; mkdir -p "$T"
(cd "$Q/../../core" && cargo build --release --features densa --example densa --example coloca 2>&1 | tail -1)
curl -sSfL --retry 5 "https://zenodo.org/records/10230733/files/computer_iphone.tar.gz?download=1" | tar xz -C "$T"
mkdir -p "$T/v"; curl -sSfL --retry 5 "https://zenodo.org/records/10222321/files/computer_mesh_pd.tar.gz?download=1" | tar xz -C "$T/v"
C="$(dirname "$(find "$T" -path '*computer/iphone' -type d | head -1)")"; for f in gt_mesh.ply icp_iphone.json; do [ -f "$C/$f" ] || cp "$(find "$T" -name "$f" | head -1)" "$C/"; done
python -W ignore "$Q/espacio_densa.py" "$C" "$T/w" --coloca "$EJEMPLOS/coloca" --densa "$EJEMPLOS/densa" --tramos "$OBJETO"
