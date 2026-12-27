#!/usr/bin/env bash
# BiRefNet_lite en Core ML en un Mac de Actions (reales.yml, guion=birefnet_ci.sh, objetos=["1024-8","1024-16","512-8"]): convierte, compara con PyTorch, mide tiempo y memoria, y el borde contra SynthHuman.
set -euo pipefail
Q="$(cd "$(dirname "$0")" && pwd)"; M="$Q/../../ml/birefnet"; T="$1"; LADO="${OBJETO%-*}"; BITS="${OBJETO#*-}"; mkdir -p "$T/recortes"
P="$(sed -n 's/^PIEZAS = "\(.*\)"$/\1/p' "$M/convert_coreml.py")"
git clone -q https://github.com/miracle2k/birefnet-lite-coreml "$T/piezas"; git -C "$T/piezas" checkout -q "$P"
python -m pip install -q virtualenv; python -m virtualenv -q "$T/v"; . "$T/v/bin/activate"
pip install -q numpy==2.2.6 torch==2.7.1 torchvision==0.22.1 coremltools==9.0 "transformers==4.48.1" timm==1.0.28 kornia==0.8.3 einops==0.8.2 safetensors==0.8.0 "huggingface-hub==0.36.2" pillow scipy
python "$Q/recorte_vision.py" baja "$T" --n 10
python -W ignore "$M/convert_coreml.py" --piezas "$T/piezas" --out "$T/Recorte.mlpackage" --lado "$LADO" --bits "$BITS" 2>&1 | grep -v "passes\|ops/s"
python -W ignore "$M/comprobar_coreml.py" --piezas "$T/piezas" --modelo "$T/Recorte.mlpackage" --fotos "$T/fotos" --recortes "$T/recortes" --nombre "coreml$OBJETO"
python -W ignore "$Q/recorte_vision.py" mide "$T" "$T/recortes"
