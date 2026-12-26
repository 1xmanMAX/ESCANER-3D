#!/usr/bin/env bash
# Planitud de cinco monitores reales (MuSHRoom «computer», CC BY 4.0) con LiDAR, densa y elementos, para lanzar en un Mac. Desde la raíz del repositorio, con el núcleo y el ejemplo densa ya compilados:
#   cd core && cargo rustc --release --lib --crate-type cdylib && cargo build --release --features densa --example densa && cd ..
#   pruebas/escaneo_virtual/pantallas_ci.sh [carpeta de trabajo] [variantes] [extra]
# Baja 0,22 GB de Zenodo. Solo imprime cifras: los datos y las mallas se quedan en la carpeta de trabajo; no subirlos como artefactos.
set -euo pipefail
T="${1:-${RUNNER_TEMP:-/tmp}/pantallas}"; V="${2:-app:alinea,voxel=0.002,vecinas=6;candidata:voxel=0.001,vecinas=10}"; X="${3:-lado=1008}"; R="$(pwd)"; Q="$R/pruebas/escaneo_virtual"; mkdir -p "$T"
case "$(uname)" in Darwin) S=dylib;; *) S=so;; esac
NUCLEO="${NUCLEO:-$R/core/target/release/libescaner_core.$S}"; DENSA="${DENSA:-$R/core/target/release/examples/densa}"
[ -d "$T/room_datasets/computer/iphone" ] || { curl -sSfL --retry 5 "https://zenodo.org/records/10230733/files/computer_iphone.tar.gz?download=1" -o "$T/c.tgz"; tar xzf "$T/c.tgz" -C "$T"; rm "$T/c.tgz"; }
python3 -m venv "$T/medir"; "$T/medir/bin/pip" install -q numpy scipy pillow
python3 -m venv "$T/rf"; "$T/rf/bin/pip" install -q "rfdetr==1.5.2" "torch==2.7.1" "torchvision==0.22.1" "coremltools==9.0" pillow
"$T/medir/bin/python" "$Q/mushroom.py" "$T/room_datasets/computer" "$T/mm"
(cd "$T" && "$T/rf/bin/python" -W ignore "$R/ml/elementos/mascaras.py" "$T"/mm/mm_* 2>/dev/null)   # deja sus pesos en la carpeta de trabajo
"$T/medir/bin/python" -W ignore "$Q/densa_pantallas.py" "$T"/mm/mm_* --nucleo "$NUCLEO" --densa "$DENSA" --variantes "$V" --extra "$X"
