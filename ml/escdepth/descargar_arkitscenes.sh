#!/usr/bin/env bash
# Descarga N vídeos de entrenamiento y M de validación de ARKitScenes "upsampling" (unos 60 MB cada uno).
#   ./descargar_arkitscenes.sh <carpeta> [N=400] [M=60]
# Antes de usarlos, leer la licencia: https://github.com/apple/ARKitScenes/blob/main/LICENSE
set -euo pipefail
OUT="$1"; N="${2:-400}"; M="${3:-60}"
export OUT URL=https://docs-assets.developer.apple.com/ml-research/datasets/arkitscenes/v1/upsampling
mkdir -p "$OUT/Training" "$OUT/Validation"
curl -sSf --retry 4 -o "$OUT/metadata.csv" "$URL/metadata.csv"
baja() {
  local d="$OUT/$1/$2"
  [ -d "$d" ] && return 0
  local t="$OUT/.tmp_$2"; mkdir -p "$t"
  if curl -sSf --retry 4 -o "$t/v.zip" "$URL/$1/$2.zip" && unzip -oq "$t/v.zip" -d "$t"; then mv "$t/$2" "$d"; else echo "falla $1/$2" >&2; fi
  rm -rf "$t"
}
export -f baja
# Repartidos por toda la lista (vídeos seguidos son de la misma casa) y siempre los mismos.
elige() { awk -F, -v s="$1" -v n="$2" '$4==s{v[c++]=$1} END{p=c/n; if(p<1)p=1; for(i=0;i<c;i+=p) print s, v[int(i)]}' <(tr -d '\r' < "$OUT/metadata.csv"); }
{ elige Validation "$M"; elige Training "$N"; } | xargs -P 8 -L 1 bash -c 'baja "$0" "$1"'
echo "vídeos: $(ls "$OUT/Training" | wc -l) de entrenamiento, $(ls "$OUT/Validation" | wc -l) de validación"
