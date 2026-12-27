#!/usr/bin/env bash
# Compila el núcleo Rust como XCFramework para iPhone (y simulador Apple Silicon).
# Requiere macOS con Xcode y rustup.
set -euo pipefail
cd "$(dirname "$0")/../core"

rustup target add aarch64-apple-ios aarch64-apple-ios-sim >/dev/null

# Sin decirle nada, Rust compila para el A7 (2013). Todo iPhone con LiDAR lleva un A14 o posterior. Solo para el iPhone, no para lo que se ejecuta al compilar.
export CARGO_TARGET_AARCH64_APPLE_IOS_RUSTFLAGS="-C target-cpu=apple-a14"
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
