#!/bin/bash
# Paredes con láser en el Mac de Actions (reales.yml: guion=paredes_ci.sh, objetos=["47331262",…]). Las variantes van aquí porque ese paso no las recibe.
set -e
(cd core && CARGO_PROFILE_RELEASE_LTO=off CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16 cargo build --release --features densa --example escaneo)
V="${VARIANTES_PAREDES:-antes:;vecinas:vguia=1;las dos:previo=0.9,textura=3,vguia=1;las dos 0:previo=0.9,textura=3,vguia=1,pprevio=0;antes 103:escala=1.03;vecinas 103:vguia=1,escala=1.03;las dos 103:previo=0.9,textura=3,vguia=1,escala=1.03;las dos 0 103:previo=0.9,textura=3,vguia=1,pprevio=0,escala=1.03}"
python pruebas/escaneo_virtual/paredes.py "$1" --escenas "$OBJETO" --fotos 30 --nucleo "$NUCLEO" --densa "$EJEMPLOS/densa" --extra lado=1920,voxel=0.01,banda=0.04 --variantes "$V"
