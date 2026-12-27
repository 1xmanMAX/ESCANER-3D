#!/usr/bin/env bash
# Un espacio solo con fotos seguidas, hasta la superficie, en un Mac de Actions (reales.yml, guion=espacio_ci.sh). Solo salen cifras. Objetos:
#   "0:60"                     tramo de la sala «computer» de MuSHRoom (CC BY 4.0; baja 0,53 GB de Zenodo): primera:última:paso
#   "45663165@0:60"            tramo del vídeo de ARKitScenes a 5 por segundo (baja unos 0,5 GB)
set -euo pipefail
export CARGO_PROFILE_RELEASE_LTO=off CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16
Q="$(cd "$(dirname "$0")" && pwd)"; T="$1"; mkdir -p "$T"
F="cmax=0.8,pesos=0.5/0.75/1,pmin=0.5"; V=";$F;$F,margen=0.01;$F,margen=0.01,desvio=3"  # la fusión de claude/densa-paredes, y más holgura
(cd "$Q/../../core" && cargo build --release --features densa --example densa --example coloca 2>&1 | tail -1)
case "$OBJETO" in
*@*)
  v="${OBJETO%@*}"; tr="${OBJETO#*@}"; B=https://docs-assets.developer.apple.com/ml-research/datasets/arkitscenes/v1; mkdir -p "$T/raw/$v" "$T/up"
  curl -sSf --retry 4 -o "$T/raw/$v/lowres_wide.traj" "$B/raw/Validation/$v/lowres_wide.traj"
  for z in lowres_wide_intrinsics lowres_depth vga_wide; do curl -sSf --retry 4 -o "$T/z.zip" "$B/raw/Validation/$v/$z.zip"; unzip -oq "$T/z.zip" -d "$T/raw/$v"; done
  curl -sSf --retry 4 -o "$T/z.zip" "$B/upsampling/Validation/$v.zip"; unzip -oq "$T/z.zip" -d "$T/up"; rm "$T/z.zip"
  # De 30 a 5 fotogramas por segundo.
  python - "$T/raw/$v/vga_wide" <<'P'
import sys; from pathlib import Path
u = -1
for f in sorted(Path(sys.argv[1]).glob("*.png"), key=lambda p: float(p.stem.split("_")[1])):
    s = float(f.stem.split("_")[1])
    if s - u >= .195: u = s
    else: f.unlink()
P
  python -W ignore "$Q/espacio_densa.py" "arkit:$T/raw/$v:$(dirname "$(find "$T/up" -name highres_depth -type d | head -1)")" "$T/w" --coloca "$EJEMPLOS/coloca" --densa "$EJEMPLOS/densa" --tramos "$tr" --extra "lado=640$V";;
*)
  curl -sSfL --retry 5 "https://zenodo.org/records/10230733/files/computer_iphone.tar.gz?download=1" | tar xz -C "$T"
  mkdir -p "$T/v"; curl -sSfL --retry 5 "https://zenodo.org/records/10222321/files/computer_mesh_pd.tar.gz?download=1" | tar xz -C "$T/v"
  C="$(dirname "$(find "$T" -path '*computer/iphone' -type d | head -1)")"; for f in gt_mesh.ply icp_iphone.json; do [ -f "$C/$f" ] || cp "$(find "$T" -name "$f" | head -1)" "$C/"; done
  python -W ignore "$Q/espacio_densa.py" "$C" "$T/w" --coloca "$EJEMPLOS/coloca" --densa "$EJEMPLOS/densa" --tramos "$OBJETO" --extra "lado=994$V";;
esac
