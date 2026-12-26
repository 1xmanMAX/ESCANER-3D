#!/usr/bin/env bash
# Un objeto de Skoltech3D en una máquina de Actions, con los ajustes de la final. En Mac (GPU): densa solo con fotos. En Linux: D (la red) y densa con la guía de la red. Solo salen cifras; los datos (CC BY-NC 4.0) no se guardan.
#   OBJETO=red_kettle NUCLEO=…/libescaner_core.so EJEMPLOS=core/target/release/examples ./skoltech_ci.sh CARPETA        (Python con numpy, scipy, pillow y trimesh; el resto se instala aquí)
set -euo pipefail
Q="$(cd "$(dirname "$0")" && pwd)"; T="$1"; O="$OBJETO"; R="$T/res"; mkdir -p "$R"
for i in 1 2 3; do python -W ignore "$Q/skoltech.py" "$T/sk" --objetos "$O" && break; sleep 60; done
[ -f "$T/sk/sk_$O/verdad.npz" ]
VARIANTES=fotos
if [ "$(uname)" = Linux ]; then VARIANTES=red
[ -d "$T/da3" ] || git clone -q --depth 1 https://github.com/ByteDance-Seed/Depth-Anything-3 "$T/da3"
pip install -q torch==2.7.0 torchvision==0.22.0 "numpy<2.4" safetensors einops omegaconf addict huggingface_hub opencv-python-headless imageio evo
for i in 1 2 3; do hf download depth-anything/DA3-LARGE-1.1 model.safetensors --local-dir "$T/pesos" && break; sleep 60; done
PY=python CODIGO="$T/da3/src" PESOS="$T/pesos" SALIDA="$R" "$Q/motor_d.sh" "$T/sk/sk_$O"
fi
CAJA=$(python -c "import numpy as np,sys; g=np.load(sys.argv[1])['triangulos'].reshape(-1,3); print(','.join(f'{x:.4f}' for x in (*(g.min(0)-.02),*(g.max(0)+.02))))" "$T/sk/sk_$O/verdad.npz")
for v in $VARIANTES; do
  W="$R/${O}_$v"; mkdir -p "$W"; cp -r "$T/sk/sk_$O/app" "$W/app"; X=""
  if [ $v = red ]; then mkdir "$W/app/profundidad"; cp "$R/sk_${O}_profundidad/"*.bin "$W/app/profundidad/"; X="ia=1"; fi
  "$EJEMPLOS/densa" "$W/app" "$W" caja="$CAJA" lado=1920 vecinas=10 voxel=0.001 $X | tail -1
  python -W ignore "$Q/comun.py" "$T/sk/sk_$O" "$W/malla.ply" --nombre "densa $v" --csv "$R/tabla.csv"
done
