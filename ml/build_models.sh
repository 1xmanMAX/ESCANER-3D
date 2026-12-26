#!/usr/bin/env bash
# Descarga PromptDA-Small (Apache-2.0) y lo convierte a Core ML en ios/Models/.
# Funciona en macOS o Linux (la conversión no necesita Xcode). Requiere Python 3.10+.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WORK="${WORK:-$ROOT/ml/.work}"
mkdir -p "$WORK" "$ROOT/ios/Models"

[ -d "$WORK/venv" ] || python3 -m venv "$WORK/venv"
. "$WORK/venv/bin/activate"
pip install -q "torch==2.7.0" --extra-index-url https://download.pytorch.org/whl/cpu
pip install -q coremltools numpy scipy imageio opencv-python-headless huggingface_hub

[ -d "$WORK/PromptDA" ] || git clone --depth 1 https://github.com/DepthAnything/PromptDA "$WORK/PromptDA"
# Dos variantes oficiales del mismo tamaño: la general y otra que sus autores afinaron con LiDAR de iPhone simulado, mejor en
# objetos cercanos en pruebas/escaneo_virtual e igual en fotos reales de habitaciones (docs/coordinacion/entrenamiento.md).
for v in "prompt-depth-anything-vits PromptDA_S_756x1008" "prompt-depth-anything-vits-transparent PromptDA_Objetos_756x1008"; do
  set -- $v
  CKPT="$WORK/$1.ckpt"
  [ -f "$CKPT" ] || curl -L -o "$CKPT" "https://huggingface.co/depth-anything/$1/resolve/main/model.ckpt"
  python "$ROOT/ml/promptda/convert_coreml.py" --promptda-repo "$WORK/PromptDA" --ckpt "$CKPT" \
    --height 756 --width 1008 --out "$ROOT/ios/Models/$2.mlpackage"
done

# MobileSAM (Apache-2.0): recorte del objeto que toque el usuario.
[ -d "$WORK/MobileSAM" ] || git clone --depth 1 https://github.com/ChaoningZhang/MobileSAM "$WORK/MobileSAM"
pip install -q timm pillow --index-url https://pypi.org/simple
pip install -q "torchvision==0.22.0" --extra-index-url https://download.pytorch.org/whl/cpu
python "$ROOT/ml/mobilesam/convert_coreml.py" --repo "$WORK/MobileSAM" --ckpt "$WORK/MobileSAM/weights/mobile_sam.pt" \
  --out "$ROOT/ios/Models/MobileSAM_PuntoCaja.mlpackage"

# RF-DETR-Seg (Apache-2.0): qué es cada cosa. En su propio entorno: pide otras versiones de torch.
[ -d "$WORK/venv-elementos" ] || python3 -m venv "$WORK/venv-elementos"
. "$WORK/venv-elementos/bin/activate"
pip install -q "rfdetr==1.5.2" "torch==2.7.1" "torchvision==0.22.1" "coremltools==9.0" pillow --extra-index-url https://download.pytorch.org/whl/cpu
# Descarga los pesos en la carpeta actual.
(cd "$WORK" && python "$ROOT/ml/elementos/convert_coreml.py" --out "$ROOT/ios/Models/Elementos.mlpackage")
