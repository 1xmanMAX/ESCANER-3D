#!/usr/bin/env bash
# Fotos del carrete → modelo, en un Mac de Actions (reales.yml, guion=carrete_ci.sh, objetos=["audi","camera","bridge","cabin"]). Solo salen cifras.
set -euo pipefail
Q="$(cd "$(dirname "$0")" && pwd)"; T="$1"; mkdir -p "$T"
(cd "$Q/../../core" && cargo build --release --features densa --example densa --example coloca 2>&1 | tail -1)
A=(); if [ "$(uname)" = Darwin ] && swiftc -O "$Q/apple_foto.swift" -o "$T/apple_foto"; then mkdir -p "$T/vacia"; if "$T/apple_foto" "$T/vacia" "$T/vacia" > "$T/a.txt" 2>&1; then :; fi; cat "$T/a.txt"; grep -q "no funciona" "$T/a.txt" || A=(--apple "$T/apple_foto"); fi
python -W ignore "$Q/carrete.py" "$T" "$OBJETO" --coloca "$EJEMPLOS/coloca" --densa "$EJEMPLOS/densa" --fotos 30,60,12 ${A[@]+"${A[@]}"}
