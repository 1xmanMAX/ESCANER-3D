# ESCANER-3D — Arquitectura

Objetivo: escaneo 3D de **alta precisión**, procesado **en el iPhone** (A17 Pro / A18 Pro / A20 Pro),
con cuatro modos: LiDAR, fotos/vídeo, LiDAR + fotos, y generación asistida por IA (Gemini).

```
┌────────────────────────── App iOS (Swift / SwiftUI) ──────────────────────────┐
│  ARKit (pose 6DoF + sceneDepth 256×192 + confianza + imagen YCbCr 1920×1440+) │
│      │                         │                              │               │
│      ▼                         ▼                              ▼               │
│  RustScanner ──FFI C──►  Núcleo Rust (core/)            KeyframeRecorder       │
│                          · TSDF disperso (rayon)        · fotos nítidas + pose │
│                          · Surface Nets → malla         · dataset COLMAP       │
│                          · Taubin, filtros, normales            │              │
│                          · PLY / OBJ / PLY-3DGS                  ▼              │
│  Metal: nitidez de        ▲                         Gaussian Splatting (fase 2)│
│  fotogramas, retroproy.   │ nube LiDAR = inicialización y prior de profundidad │
│                                                                               │
│  Fotos/vídeo → VideoFrameExtractor (Metal) → Object Capture (RealityKit)      │
│  IA: foto → Gemini (Nano Banana) → vistas orbitales + poses teóricas → dataset │
└───────────────────────────────────────────────────────────────────────────────┘
```

## 1. Por qué esta combinación

| Fuente | Fortaleza | Debilidad |
|---|---|---|
| LiDAR (ARKit) | Escala métrica real, funciona sin textura, tiempo real | Resolución baja (256×192), ruido ~1 cm, falla en negro/brillante |
| Fotos | Detalle fino y color realista | Sin escala, falla sin textura, cálculo pesado |
| LiDAR + fotos | Geometría métrica + detalle/color de las fotos; **poses ARKit evitan el SfM** | Requiere iPhone Pro |
| IA (Gemini) | Objetos a partir de una sola foto | Vistas no exactas geométricamente: es una *aproximación*, no una medición |

La precisión máxima sale del modo **híbrido**: la nube TSDF del LiDAR da la forma con escala correcta
y sirve de inicialización y regularizador de profundidad para un Gaussian Splatting entrenado con
las fotos y las poses de ARKit.

## 2. Núcleo Rust (`core/`) — implementado

- **TSDF disperso por bloques 8³** (`tsdf.rs`), al estilo *Voxel Hashing* (Nießner 2013) / Open3D
  `ScalableTSDFVolume` / nvblox. Memoria proporcional a la superficie, no al volumen.
  - Peso por vóxel = confianza ARKit × 1/(1+d²) (el ruido LiDAR crece con la distancia).
  - Color fusionado desde YCbCr directamente (sin conversión previa en la CPU de Swift).
  - Paralelo por bloque con `rayon` (núcleos P+E del chip A).
- **Surface Nets** (`surface_nets.rs`): malla estanca con menos triángulos degenerados que Marching
  Cubes; normales por gradiente del TSDF; orientación verificada por test.
- **Malla** (`mesh.rs`): suavizado de Taubin (no encoge), normales ponderadas por área, PLY binario, OBJ con color.
- **Nube de puntos** (`pointcloud.rs`): voxelizado, filtro estadístico de atípicos (como PCL/Open3D),
  normales por PCA, y exportación como **Gaussianas iniciales en formato PLY de 3DGS** (aplanadas a
  lo largo de la normal, prior de superficie al estilo 2DGS/PGSR).
- **FFI C** (`ffi.rs`, `include/escaner_core.h`) + script `scripts/build-ios.sh` → XCFramework.

Precisión medida (test `tests/sphere_scan.rs`, esfera sintética r = 30 cm, 48 vistas, vóxel 1 cm):
**error medio 0,49 mm, máximo 1,9 mm**, 34 k triángulos, ~0,1 s en CPU de escritorio.
Con LiDAR real el límite lo pone el ruido del sensor (~5–10 mm); el detalle fino lo aportan las fotos.

## 3. Proyectos de referencia estudiados

| Proyecto | Qué aporta | Licencia / nota | Uso en ESCANER-3D |
|---|---|---|---|
| [graphdeco-inria/gaussian-splatting](https://github.com/graphdeco-inria/gaussian-splatting) | 3DGS original | **No comercial** | Formato PLY y algoritmo de referencia (no copiar código) |
| [nerfstudio-project/gsplat](https://github.com/nerfstudio-project/gsplat) | Rasterizador CUDA optimizado, MCMC, AbsGS | Apache-2.0 | Referencia de kernels para portar a Metal |
| [ArthurBrussee/brush](https://github.com/ArthurBrussee/brush) | **Entrenamiento 3DGS en Rust + wgpu** (corre sobre Metal) | Apache-2.0 | **Candidato principal para fase 2** (entrenar splats en el iPhone) |
| [pierotofy/OpenSplat](https://github.com/pierotofy/OpenSplat) | 3DGS en C++ con backend Metal | AGPL-3.0 (cuidado) | Referencia |
| [hbb1/2d-gaussian-splatting](https://github.com/hbb1/2d-gaussian-splatting), PGSR, SuGaR | Splats "planos" → superficies/mallas precisas | Ver cada repo | Regularización de normales/profundidad para mallas fieles |
| [colmap/colmap](https://github.com/colmap/colmap), [colmap/glomap](https://github.com/colmap/glomap) | SfM / MVS | BSD | Formato del dataset; con poses ARKit no hace falta SfM |
| [naver/dust3r](https://github.com/naver/dust3r) / MASt3R, [facebookresearch/vggt](https://github.com/facebookresearch/vggt) | Reconstrucción feed-forward sin poses | Revisar licencias (varias no comerciales) | Modo fotos sin LiDAR / vistas IA |
| [Wang-pengfei/WorldMirror-3](https://github.com/Wang-pengfei/WorldMirror-3) ([web](https://wang-pengfei.github.io/WorldMirror3_page/)) | Feed-forward (Tencent Hunyuan): fotos (+ intrínsecos/poses opcionales) → profundidad, poses y nube densa; atención dispersa, escala a 2000 vistas | Licencia no indicada en la web; GPU de servidor (64 GB a 2000 vistas, H20) | **Backend servidor** opcional: acepta las poses ARKit como prior; ideal para las vistas generadas por IA |
| [isl-org/Open3D](https://github.com/isl-org/Open3D), voxblox, nvblox | TSDF escalable | MIT / BSD / Apache | Diseño del TSDF implementado |
| Apple Object Capture (RealityKit) | Fotogrametría en el dispositivo | SDK de Apple | Línea base del modo fotos (ya integrada) |

## 4. Modo IA (Gemini / Nano Banana)

1. El usuario hace una foto ("un carrito").
2. `MultiViewGenerator` pide a Gemini 16 vistas (8 azimuts × 2 elevaciones) con un prompt que fija
   cámara, focal, fondo e iluminación, pasando como referencia la foto original y las 2 vistas ya
   generadas más próximas (mejora la coherencia entre ángulos).
3. Se guardan las vistas con sus **poses orbitales teóricas** en formato COLMAP.
4. Reconstrucción: como las vistas de IA no son geométricamente exactas, la fotogrametría estricta
   suele fallar. Opciones, de mejor a peor:
   - **WorldMirror 3 / VGGT en servidor** con las poses como prior → nube densa → 3DGS/malla.
   - 3DGS (Brush) con optimización de poses activada, inicializado con las poses teóricas.
   - Object Capture local (puede fallar con vistas incoherentes).

El ID del modelo es configurable en la app (por defecto `gemini-3-pro-image-preview`); cuando
"Nano Banana 3" tenga su ID público se cambia en Ajustes sin recompilar. La API key se guarda en el Llavero.

## 5. Hoja de ruta

- [x] Fase 1: núcleo Rust (TSDF, Surface Nets, filtros, exportaciones) con tests; app iOS con los 4 modos; Gemini; dataset COLMAP con poses ARKit.
- [ ] Fase 2: **Gaussian Splatting en el dispositivo** integrando Brush (Rust/wgpu→Metal) como crate: dataset híbrido + init LiDAR + pérdida de profundidad LiDAR + regularización de normales (2DGS/PGSR) → extracción de malla por TSDF de las profundidades renderizadas (reutiliza `tsdf.rs`).
- [ ] Fase 3: refinamiento de poses (ICP punto-a-plano frame-a-modelo sobre el TSDF + bundle adjustment fotométrico) para reducir la deriva de ARKit en escaneos grandes/terrenos.
- [ ] Fase 4: integración TSDF en GPU (Metal compute) para vóxeles de 2 mm en tiempo real; texturizado UV desde los fotogramas clave; exportación USDZ/GLB.
- [ ] Fase 5: backend opcional en servidor (WorldMirror 3) y destilación de un modelo feed-forward pequeño a Core ML para correr en el Neural Engine.

## 6. Convenciones

- Cámara en el núcleo: **OpenCV** (x derecha, y abajo, z delante). ARKit → OpenCV: `T · diag(1,−1,−1,1)` (`Pose.arkitToOpenCV`).
- Matrices 4×4 column-major (igual que `simd` y `glam`).
- Intrínsecos de ARKit son para `capturedImage`; se reescalan a la resolución de profundidad.
