#!/usr/bin/env bash
# Recortes de Vision contra la verdad de SynthHuman, en un Mac de Actions (reales.yml, guion=vision_ci.sh). Solo salen cifras.
set -euo pipefail
Q="$(cd "$(dirname "$0")" && pwd)"; T="$1"; mkdir -p "$T/recortes"
swiftc -O "$Q/recorte_vision.swift" -o "$T/rv"
python "$Q/recorte_vision.py" baja "$T" --n 40
"$T/rv" "$T/fotos" "$T/recortes"
pip install -q opencv-python-headless pymatting onnxruntime
for r in Xenova/modnet onnx-community/BiRefNet_lite-ONNX; do for i in 1 2 3; do curl -sSfL -o "$T/${r#*/}.onnx" "https://huggingface.co/$r/resolve/main/onnx/model.onnx" && break; sleep 30; done; done
python -c "import sys, pathlib; from PIL import Image; [Image.open(f).save(f.with_suffix('.png')) for f in pathlib.Path(sys.argv[1]).glob('*.pgm')]" "$T/recortes"
python "$Q/recorte_redes.py" "$T" "$T/recortes" --modnet "$T/modnet.onnx" --birefnet "$T/BiRefNet_lite-ONNX.onnx" --afina persona,objeto,modnet,birefnet
python -W ignore "$Q/recorte_vision.py" mide "$T" "$T/recortes"
