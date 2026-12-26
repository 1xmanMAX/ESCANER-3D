#!/usr/bin/env bash
# Compila el núcleo Rust como XCFramework para iPhone (y simulador Apple Silicon).
# Requiere macOS con Xcode y rustup.
set -euo pipefail
cd "$(dirname "$0")/../core"

rustup target add aarch64-apple-ios aarch64-apple-ios-sim >/dev/null

# A20 Pro / A18 / A17: armv8.6+ con NEON; el target por defecto de iOS ya habilita NEON.
export IPHONEOS_DEPLOYMENT_TARGET=17.0
# NO_SPLAT=1: sin el entrenador Brush (compila en ~1 min; para trabajar en la app).
# La fotogrametría densa va siempre: la app la llama.
FEATURES=(--features splat,densa)
[ -n "${NO_SPLAT:-}" ] && FEATURES=(--features densa)
SLICES=()
# SIM_ONLY=1: solo simulador.
if [ -z "${SIM_ONLY:-}" ]; then
  cargo build --release ${FEATURES[@]+"${FEATURES[@]}"} --target aarch64-apple-ios
  SLICES+=(-library target/aarch64-apple-ios/release/libescaner_core.a -headers include)
fi
# DEVICE_ONLY=1: solo iPhone (la mitad de tiempo; lo usa la integración continua).
if [ -z "${DEVICE_ONLY:-}" ]; then
  cargo build --release ${FEATURES[@]+"${FEATURES[@]}"} --target aarch64-apple-ios-sim
  SLICES+=(-library target/aarch64-apple-ios-sim/release/libescaner_core.a -headers include)
fi

OUT=../ios/Frameworks/EscanerCore.xcframework
rm -rf "$OUT"
xcodebuild -create-xcframework "${SLICES[@]}" -output "$OUT"
echo "OK → $OUT"
