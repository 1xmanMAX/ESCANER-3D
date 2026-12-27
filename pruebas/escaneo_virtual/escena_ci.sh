#!/usr/bin/env bash
# Una habitación como escena de gaussianas, solo con fotos, en un Mac de Actions (reales.yml, guion=escena_ci.sh). OBJETO = primera:última[:paso][@nivel[@pasos]] de la sala «computer» de MuSHRoom (CC BY 4.0;
# baja 0,53 GB de Zenodo). Solo salen cifras.
set -euo pipefail
export CARGO_PROFILE_RELEASE_LTO=off CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16  # sin esto, 74 minutos de compilar
Q="$(cd "$(dirname "$0")" && pwd)"; T="$1"; mkdir -p "$T"; IFS=@ read -r tr n pasos <<<"$OBJETO@@"; pasos="${pasos%%@*}"; n="${n:-0}"; export RUST_BACKTRACE=1  # «0:16@0@20»: solo ver si arranca
(cd "$Q/../../core" && cargo build --release --features splat --example escena 2>&1 | tail -1 && cargo build --release --example coloca 2>&1 | tail -1)
pip install -q torch==2.7.0 torchvision==0.22.0 lpips
curl -sSfL --retry 5 "https://zenodo.org/records/10230733/files/computer_iphone.tar.gz?download=1" | tar xz -C "$T"
C="$(dirname "$(find "$T" -path '*computer/iphone' -type d | head -1)")"
python -W ignore "$Q/escena.py" "$C" "$T/w" --coloca "$EJEMPLOS/coloca" --escena "$EJEMPLOS/escena" --tramos "$tr" --niveles "$n" --pasos "${pasos:-0}"
