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

# BiRefNet_lite (MIT): contorno fino de la foto principal de una foto 3D. Conversión de miracle2k (MIT), con todo fijado por versión.
python3 -m venv "$WORK/venv-recorte"; . "$WORK/venv-recorte/bin/activate"
pip install -q numpy==2.2.6 torch==2.7.1 torchvision==0.22.1 coremltools==9.0 transformers==4.48.1 timm==1.0.28 kornia==0.8.3 einops==0.8.2 safetensors==0.8.0 huggingface-hub==0.36.2 pillow --extra-index-url https://download.pytorch.org/whl/cpu
[ -d "$WORK/birefnet" ] || git clone -q https://github.com/miracle2k/birefnet-lite-coreml "$WORK/birefnet"
git -C "$WORK/birefnet" checkout -q 1f259fa70b937ce878102540c82d4881a37569d7
python "$ROOT/ml/birefnet/convert_coreml.py" --piezas "$WORK/birefnet" --out "$ROOT/ios/Models/Recorte.mlpackage"

# Depth Anything 3: mira varias fotos a la vez. LARGE-1.1 es CC BY-NC 4.0 (uso personal, no comercial); BASE, Apache-2.0. DA3="" para no incluirlas.
python3 -m venv "$WORK/venv-da3"
. "$WORK/venv-da3/bin/activate"
pip install -q "torch==2.7.0" "torchvision==0.22.0" "coremltools==9.0" "numpy<2.4" safetensors einops omegaconf addict scipy pillow huggingface_hub opencv-python-headless imageio --extra-index-url https://download.pytorch.org/whl/cpu
[ -d "$WORK/Depth-Anything-3" ] || git clone -q --depth 1 https://github.com/ByteDance-Seed/Depth-Anything-3 "$WORK/Depth-Anything-3"
DA3="${DA3-DA3-LARGE-1.1:da3-large DA3-BASE:da3-base}"
for v in $DA3; do # sin comillas: una red por palabra
  P="$WORK/${v%%:*}"
  for i in 1 2 3; do [ -s "$P/model.safetensors" ] || hf download "depth-anything/${v%%:*}" model.safetensors --local-dir "$P" || sleep 60; done
  python "$ROOT/ml/da3/convert_coreml.py" --codigo "$WORK/Depth-Anything-3/src" --pesos "$P" --nombre "${v##*:}" --vistas 8 --bits 8 --out "$ROOT/ios/Models"
  rm -f "$P/model.safetensors"
done
