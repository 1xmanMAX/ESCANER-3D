#!/usr/bin/env bash
# Motores C y E de la comparación final: fotogrametría densa con el LiDAR de guía (C) y, además, con la profundidad de DA3 por foto (E). «fotos», solo informativa. A (LiDAR a 5 mm) sale de paso.
#   PY=python NUCLEO=libescaner_core.so DENSA=…/examples/densa RED=<SALIDA de motor_d.sh> ./motor_ce.sh CARPETA audi,camera
# CONGELADO el 26 de diciembre de 2026, antes de bajar ninguno de los objetos reservados. No se toca hasta publicar la comparación.
# RED vacío = sin E. Hasta 60 fotos y deriva de 3 mm y 0,18°, como mobilebrick.py; fotos originales de 1920×1440; mide comun.py (CARPETA/comun.csv).
set -euo pipefail
Q="$(cd "$(dirname "$0")" && pwd)"
CADENA="guia,vecinas=10,voxel=0.001"
V="C:$CADENA;fotos:vecinas=10,voxel=0.001"; [ -z "${RED:-}" ] || V="$V;E:$CADENA,red"
"$PY" -W ignore "$Q/densa_reales.py" "$1" --objetos "$2" --deriva 3 --giro 0.18 --fotos 60 --comun --nucleo "$NUCLEO" --densa "$DENSA" --extra lado=1920 --variantes "$V" ${RED:+--red "$RED"}
