#!/usr/bin/env bash
# Entrena EscDepth de principio a fin en una máquina Linux con una GPU NVIDIA (24 GB o más) y CUDA.
#   git clone https://github.com/1xmanMAX/ESCANER-3D && cd ESCANER-3D/ml/escdepth
#   DATOS=/disco/datos SALIDA=/disco/escdepth ./lanzar_gpu.sh prueba      # antes de pagar horas: comprueba todo y mide
#   DATOS=/disco/datos SALIDA=/disco/escdepth nohup ./lanzar_gpu.sh todo > registro.txt &
# Se puede cortar y volver a lanzar: no repite descargas y cada etapa sigue desde su último guardado.
# Tamaños orientativos: Hypersim ~3,5 MB por fotograma, ARKitScenes ~60 MB por vídeo.
set -euo pipefail
cd "$(dirname "$0")"
QUE="${1:?prueba | datos | todo}"
: "${DATOS:?carpeta para los datos}" "${SALIDA:?carpeta para los resultados}"
ESCENAS="${ESCENAS:-450}"; POR_CAMARA="${POR_CAMARA:-25}"; VIDEOS="${VIDEOS:-400}"; LOTE="${LOTE:-8}"
mkdir -p "$DATOS" "$SALIDA"

[ -d "$SALIDA/venv" ] || python3 -m venv "$SALIDA/venv"
. "$SALIDA/venv/bin/activate"
python -c "import torch, cv2, h5py, scipy" 2>/dev/null || {
  pip install -q "torch==2.7.0" --index-url "${TORCH_INDEX:-https://download.pytorch.org/whl/cu126}"
  pip install -q numpy scipy opencv-python-headless h5py imageio
}
python -c "import torch; assert torch.cuda.is_available(), 'no hay GPU CUDA'; print(torch.cuda.get_device_name())"
[ -d "$SALIDA/PromptDA" ] || git clone --depth 1 https://github.com/DepthAnything/PromptDA "$SALIDA/PromptDA"
CKPT="$SALIDA/prompt-depth-anything-vits.ckpt"
[ -f "$CKPT" ] || { curl -sSfL -o "$CKPT.tmp" https://huggingface.co/depth-anything/prompt-depth-anything-vits/resolve/main/model.ckpt; mv "$CKPT.tmp" "$CKPT"; }

entrena() { # nombre, argumentos…
  local n="$1"; shift
  [ -f "$SALIDA/$n/terminado" ] && { echo "$n: ya hecho"; return; }
  local r=("$@"); [ -f "$SALIDA/$n/ultimo.pt" ] && r+=(--resume "$SALIDA/$n/ultimo.pt")
  python train.py --promptda-repo "$SALIDA/PromptDA" --ckpt "$CKPT" --out "$SALIDA/$n" --batch "$LOTE" "${r[@]}"
  touch "$SALIDA/$n/terminado"
}

if [ "$QUE" = prueba ]; then
  python descargar_hypersim.py --out "$DATOS/hypersim_prueba" --escenas 3 --por-camara 5
  ./descargar_arkitscenes.sh "$DATOS/arkit_prueba" 3 2
  rm -rf "${SALIDA:?}/prueba"
  entrena prueba --hypersim "$DATOS/hypersim_prueba" --arkitscenes "$DATOS/arkit_prueba" --steps 200 --eval-every 100 --eval-batches 10
  echo "Mirar en la salida: segundos por paso (campo s), error del modelo frente al LiDAR, y memoria con nvidia-smi."
  exit
fi
python descargar_hypersim.py --out "$DATOS/hypersim" --escenas "$ESCENAS" --por-camara "$POR_CAMARA"
./descargar_arkitscenes.sh "$DATOS/arkitscenes" "$VIDEOS" 60
[ "$QUE" = datos ] && exit
MEZCLA=(--hypersim "$DATOS/hypersim" --arkitscenes "$DATOS/arkitscenes")
entrena etapa1 "${MEZCLA[@]}" --steps "${PASOS1:-10000}" --lr-encoder 0
[ -f "$SALIDA/etapa2/ultimo.pt" ] || { mkdir -p "$SALIDA/etapa2"; cp "$SALIDA/etapa1/ultimo.pt" "$SALIDA/etapa2/ultimo.pt"; }
entrena etapa2 "${MEZCLA[@]}" --steps "${PASOS2:-150000}"
echo "Listo: $SALIDA/etapa2/ultimo.pt. Core ML: python export_coreml.py --promptda-repo … --ckpt … --out EscDepth.mlpackage"
