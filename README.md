# ESCANER-3D

App de iPhone para escaneo 3D de alta precisión, con procesamiento local en Rust + Metal.

**Descargar:** el `.ipa` está en [Releases](https://github.com/1xmanmax/escaner-3d/releases). No está en la App Store: se instala con
AltStore, SideStore o Sideloadly y un Apple ID (con uno gratuito hay que renovar la firma cada 7 días). Cambios: [CAMBIOS.md](CAMBIOS.md).

**Modos:** Escaneo rápido (12 s de vídeo → Gaussian Splat) · LiDAR (fusión TSDF en tiempo real, con las fotos sobre el modelo) · Captura guiada (Object Capture de Apple) ·
Habitación (RoomPlan) · Fotos/Vídeo (fotogrametría en el dispositivo) ·
LiDAR + Fotos (geometría métrica + fotogramas con pose → Gaussian Splatting entrenado en el iPhone con Brush) · IA (una foto →
vistas desde varios ángulos con Gemini → reconstrucción).

Arquitectura, referencias de GitHub estudiadas y hoja de ruta: [docs/ARQUITECTURA.md](docs/ARQUITECTURA.md).

## Estructura

```
core/            Núcleo Rust: TSDF disperso, Surface Nets, nube de puntos, exportaciones, FFI C
  include/       Cabecera C + module map para Swift
  tests/         Test de precisión con escaneo sintético
ios/             App SwiftUI (ARKit, RealityKit, Metal, SceneKit) — proyecto XcodeGen
scripts/         build-ios.sh → EscanerCore.xcframework
ml/              Modelos: PromptDA, MobileSAM, EscDepth (propio) y servidor 3D
pruebas/         Escaneo virtual: error en mm contra modelos 3D conocidos
docs/            Arquitectura, análisis de ~60 proyectos y marcadores imprimibles
```

**Proyectos grandes:** secciones y jornadas alineadas con un grafo de poses global, puntos de control
(a mano o con marcadores AprilTag), LAS georreferenciado e informe de precisión.

## Compilar (macOS con Xcode 16+)

```bash
./scripts/build-ios.sh
```

Modelos Core ML (opcional; sin ellos la app funciona, pero sin profundidad IA ni recorte por toque):

```bash
./ml/build_models.sh
```

```bash
cd ios && brew install xcodegen && xcodegen && open Escaner3D.xcodeproj
```

Necesitas un iPhone Pro (con LiDAR) para los modos LiDAR e híbrido. Para el modo IA, pon tu API
key de Gemini en *Crear › Otras formas › Crear desde una foto con IA › Claves*.

## Tests del núcleo (cualquier plataforma)

```bash
cd core && cargo test --release -- --nocapture
```

Pipeline completo de Gaussian Splatting con Brush (necesita GPU o Vulkan por software, p. ej. `mesa-vulkan-drivers`):

```bash
cd core && cargo test --release --features splat --test splat_pipeline -- --nocapture
```

Requiere Rust 1.98 o superior (lo exige Brush).
