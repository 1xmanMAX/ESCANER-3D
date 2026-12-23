# ESCANER-3D

App de iPhone para escaneo 3D de alta precisión, con procesamiento local en Rust + Metal.

**Modos:** LiDAR (fusión TSDF en tiempo real) · Fotos/Vídeo (fotogrametría en el dispositivo) ·
LiDAR + Fotos (geometría métrica + fotogramas con pose para Gaussian Splatting) · IA (una foto →
vistas desde varios ángulos con Gemini → reconstrucción).

Arquitectura, referencias de GitHub estudiadas y hoja de ruta: [docs/ARQUITECTURA.md](docs/ARQUITECTURA.md).

## Estructura

```
core/            Núcleo Rust: TSDF disperso, Surface Nets, nube de puntos, exportaciones, FFI C
  include/       Cabecera C + module map para Swift
  tests/         Test de precisión con escaneo sintético
ios/             App SwiftUI (ARKit, RealityKit, Metal, SceneKit) — proyecto XcodeGen
scripts/         build-ios.sh → EscanerCore.xcframework
docs/            Arquitectura
```

## Compilar (macOS con Xcode 16+)

```bash
./scripts/build-ios.sh
```

```bash
cd ios && brew install xcodegen && xcodegen && open Escaner3D.xcodeproj
```

Necesitas un iPhone Pro (con LiDAR) para los modos LiDAR e híbrido. Para el modo IA, pon tu API
key de Gemini en *Ajustes de IA* dentro de la app.

## Tests del núcleo (cualquier plataforma)

```bash
cd core && cargo test --release -- --nocapture
```
