#!/usr/bin/env bash
# COLMAP 4.2.1 (BSD-3) como biblioteca estática para iPhone: ios/Frameworks/EscanerColmap.xcframework. En el repositorio solo van este guion, el puente (motores/colmap) y los avisos.
#   ./scripts/build-colmap-ios.sh            en un Mac con Xcode, para iPhone (arm64, iOS 17). SIM=1: además, simulador.
#   AQUI=1 ./scripts/build-colmap-ios.sh     para la máquina donde se ejecuta, Linux o Mac: deja probar_colmap en $TRABAJO/aqui/colmap. Necesita SQLite. NATIVO="-march=native": más rápido en un PC (hay que empezar de cero).
# Todo se baja con versión y suma SHA-256 fijadas. TRABAJO: carpeta para descargar y compilar (motores/colmap/.trabajo).
set -euo pipefail
R="$(cd "$(dirname "$0")/.." && pwd)"
T="${TRABAJO:-$R/motores/colmap/.trabajo}"
F="$T/fuentes"
N="$(getconf _NPROCESSORS_ONLN)"
mkdir -p "$T/bajado" "$F"

trae() { # nombre url suma carpeta [solo estas partes]
  local a="$T/bajado/$1"
  [ -f "$a" ] || { curl -sSfL --retry 4 -o "$a.tmp" "$2" && mv "$a.tmp" "$a"; }
  echo "$3  $a" | { command -v sha256sum >/dev/null && sha256sum -c --quiet - || shasum -a 256 -c -; }
  [ -d "$F/$4" ] && return
  rm -rf "$F/$4.tmp"; mkdir -p "$F/$4.tmp"; tar xzf "$a" -C "$F/$4.tmp" --strip-components=1 "${@:5}"; mv "$F/$4.tmp" "$F/$4"
}
V=4.2.1
trae colmap.tar.gz "https://github.com/colmap/colmap/archive/refs/tags/$V.tar.gz" 15fb9e333541676e4ee9bc5d8ab95a3ed6e549a20eb13fc5aafd04ca06c76c88 colmap
trae ceres.tar.gz https://github.com/ceres-solver/ceres-solver/archive/refs/tags/2.2.0.tar.gz 12efacfadbfdc1bbfa203c236e96f4d3c210bed96994288b3ff0c8e7c6f350d4 ceres
trae eigen.tar.gz https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz 8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72 eigen
trae glog.tar.gz https://github.com/google/glog/archive/refs/tags/v0.7.1.tar.gz 00e4a87e87b7e7612f519a41e491f16623b12423620006f59f5688bfd8d13b08 glog
trae poselib.tar.gz https://github.com/PoseLib/PoseLib/archive/fa7280fee27f97aff31ae7f98bab7f583fac7d08.tar.gz ff1c44342ab2c84ac9ac74c4028762c50d12ab5a483d20466cc1f635fe8f4d1f PoseLib
trae boost.tar.gz https://archives.boost.io/release/1.90.0/source/boost_1_90_0.tar.gz 5e93d582aff26868d581a52ae78c7d8edf3f3064742c6e77901a1f18a437eea9 boost boost_1_90_0/boost boost_1_90_0/LICENSE_1_0.txt
S="$F/stb_image.h"
[ -f "$S" ] || curl -sSfL --retry 4 -o "$S" https://raw.githubusercontent.com/nothings/stb/21866938dc8288aec83f31bb02e655a0d3847cd7/stb_image.h
echo "dfc2aadda6295f67f677587773f25e5bf8c8ad427ed0db7c518525c91e72e020  $S" | { command -v sha256sum >/dev/null && sha256sum -c --quiet - || shasum -a 256 -c -; }
# Ceres, si nota que es iOS, cambia glog por el suyo recortado, y COLMAP necesita el de verdad.
sed -i.bak 's/^if (IOS)/if (FALSE)/' "$F/ceres/CMakeLists.txt"

compila() { # carpeta opciones…
  local B="$T/$1" P="$T/$1/prefijo"; shift
  local C=(-DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$P" -DCMAKE_INSTALL_PREFIX="$P" -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH "$@")
  uno() { local n="$1" s="$2"; shift 2; cmake -S "$s" -B "$B/$n" "${C[@]}" "$@" >"$B/$n.log" 2>&1 || { tail -40 "$B/$n.log"; return 1; }; cmake --build "$B/$n" -j "$N" >>"$B/$n.log" 2>&1 || { grep -nE "error|Error|Undefined|referenced from|^  \"" "$B/$n.log" | head -40; return 1; }; }
  mkdir -p "$B"
  [ -f "$P/share/eigen3/cmake/Eigen3Config.cmake" ] || { uno eigen "$F/eigen" -DBUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF -DEIGEN_BUILD_PKGCONFIG=OFF -DCMAKE_Fortran_COMPILER=NOTFOUND; cmake --install "$B/eigen" >/dev/null; }
  [ -f "$P/lib/cmake/glog/glog-config.cmake" ] || { uno glog "$F/glog" -DBUILD_TESTING=OFF -DWITH_GFLAGS=OFF -DWITH_GTEST=OFF -DWITH_UNWIND=none -DWITH_SYMBOLIZE=OFF -DCMAKE_INSTALL_LIBDIR=lib; cmake --install "$B/glog" >/dev/null; }
  [ -f "$P/lib/cmake/Ceres/CeresConfig.cmake" ] || { uno ceres "$F/ceres" -DSUITESPARSE=OFF -DEIGENSPARSE=ON -DACCELERATESPARSE=OFF -DLAPACK=OFF -DUSE_CUDA=OFF -DGFLAGS=OFF -DMINIGLOG=OFF -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF -DLIB_SUFFIX=; cmake --install "$B/ceres" >/dev/null; }
  uno colmap "$R/motores/colmap" -DCOLMAP="$F/colmap" -DFUENTES="$F" -DESC_COLMAP_VERSION="$V"
  echo "OK → $B/colmap"
}

if [ -n "${AQUI:-}" ]; then compila aqui ${NATIVO:+-DCMAKE_CXX_FLAGS="$NATIVO" -DCMAKE_C_FLAGS="$NATIVO"}; exit; fi

IOS=(-DCMAKE_SYSTEM_NAME=iOS -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET=17.0 -DCMAKE_XCODE_ATTRIBUTE_CODE_SIGNING_ALLOWED=NO -DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY)
XC=()
junta() { libtool -static -no_warning_for_no_symbols -o "$T/$1/libescanercolmap.a" "$T/$1/colmap/libesc_colmap.a" "$T/$1/prefijo/lib/libceres.a" "$T/$1/prefijo/lib/libglog.a"; ls -la "$T/$1/libescanercolmap.a"; XC+=(-library "$T/$1/libescanercolmap.a" -headers "$T/cabeceras"); }
rm -rf "$T/cabeceras"; mkdir -p "$T/cabeceras/EscanerColmap"; cp "$R/motores/colmap/puente/"{esc_colmap.h,module.modulemap} "$T/cabeceras/EscanerColmap/" # en su carpeta, para no pisar el module.modulemap de EscanerCore
compila iphone "${IOS[@]}" -DCMAKE_OSX_SYSROOT=iphoneos; junta iphone
[ -z "${SIM:-}" ] || { compila simulador "${IOS[@]}" -DCMAKE_OSX_SYSROOT=iphonesimulator; junta simulador; }
O="$R/ios/Frameworks/EscanerColmap.xcframework"; rm -rf "$O"; mkdir -p "$R/ios/Frameworks"
xcodebuild -create-xcframework "${XC[@]}" -output "$O"
echo "OK → $O"
