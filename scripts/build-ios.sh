#!/usr/bin/env bash
# Compila el núcleo Rust como XCFramework para iPhone (y simulador Apple Silicon).
# Requiere macOS con Xcode y rustup.
set -euo pipefail
cd "$(dirname "$0")/../core"

rustup target add aarch64-apple-ios aarch64-apple-ios-sim >/dev/null

# A20 Pro / A18 / A17: armv8.6+ con NEON; el target por defecto de iOS ya habilita NEON.
export IPHONEOS_DEPLOYMENT_TARGET=17.0
cargo build --release --features splat --target aarch64-apple-ios
cargo build --release --features splat --target aarch64-apple-ios-sim

OUT=../ios/Frameworks/EscanerCore.xcframework
rm -rf "$OUT"
xcodebuild -create-xcframework \
  -library target/aarch64-apple-ios/release/libescaner_core.a -headers include \
  -library target/aarch64-apple-ios-sim/release/libescaner_core.a -headers include \
  -output "$OUT"
echo "OK → $OUT"
