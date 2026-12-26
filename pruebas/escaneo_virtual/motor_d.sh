#!/usr/bin/env bash
# Motor D de la comparación final: DA3-LARGE-1.1 en grupos de 8 fotos enderezadas con las poses dadas, vóxel de 3 mm, alinear y acabado. No usa el LiDAR.
#   PY=python CODIGO=…/depth-anything-3/src PESOS=…/DA3-LARGE-1.1 NUCLEO=libescaner_core.so EJEMPLOS=carpeta-con-acabado SALIDA=res ./motor_d.sh CARPETA/mb_audi_deriva …
# Deja SALIDA/<captura>.npz (profundidad de la red), SALIDA/<captura>_<captura>/malla_red+afinar.npz (la malla que compite) y SALIDA/<captura>_profundidad/NNNNN.bin (guía del motor E).
# Usa como mucho 60 fotos repartidas, como la app: np.unique(np.linspace(0, n - 1, 60).round()); los .bin llevan el número de foto original.
# Parámetros, todos por defecto en los guiones: 504 px, bf16 si la CPU lo tiene; fuera el 10 % de píxeles con menos confianza y los que tienen al lado un salto de más del 3 %; hasta 4 m.
set -euo pipefail
Q="$(cd "$(dirname "$0")" && pwd)"; mkdir -p "$SALIDA"
for C in "$@"; do
  N="$(basename "$C")"
  [ -f "$SALIDA/$N.npz" ] || "$PY" -W ignore "$Q/multivista.py" "$C" --red da3 --nombre da3-large --codigo "$CODIGO" --pesos "$PESOS" --entrada poses --ventana 8 --derecho --lado 504 --fotos 60 --salida "$SALIDA/$N.npz"
  "$PY" -W ignore "$Q/multivista_app.py" "$C" "$SALIDA/$N.npz" --nucleo "$NUCLEO" --ejemplos "$EJEMPLOS" --salida "$SALIDA" --voxel 0.003 --pasos red,red+afinar
  "$PY" -W ignore "$Q/exporta_profundidad.py" "$C" "$SALIDA/$N.npz" "$SALIDA/${N}_profundidad" ${ORIGINALES:+--original "$ORIGINALES/${N#mb_}"}
  "$PY" -W ignore "$Q/comun.py" "$C" "$SALIDA/${N}_$N/malla_red+afinar.npz" --nombre D --csv "$SALIDA/tabla.csv"
done
