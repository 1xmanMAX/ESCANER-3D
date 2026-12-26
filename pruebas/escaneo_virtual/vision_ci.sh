#!/usr/bin/env bash
# Recortes de Vision contra la verdad de SynthHuman, en un Mac de Actions (reales.yml, guion=vision_ci.sh). Solo salen cifras.
set -euo pipefail
Q="$(cd "$(dirname "$0")" && pwd)"; T="$1"; mkdir -p "$T/recortes"
swiftc -O "$Q/recorte_vision.swift" -o "$T/rv"
python "$Q/recorte_vision.py" baja "$T" --n 40
"$T/rv" "$T/fotos" "$T/recortes"
python -W ignore "$Q/recorte_vision.py" mide "$T" "$T/recortes"
