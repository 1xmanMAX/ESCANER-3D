# ESCANER-3D — Arquitectura

Objetivo: escaneo 3D de **alta precisión**, procesado **en el iPhone** (A17 Pro / A18 Pro / A20 Pro),
con seis modos: LiDAR, LiDAR + fotos, captura guiada de Apple, habitación (RoomPlan), fotos/vídeo y generación asistida por IA (Gemini).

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

## 4. Fase 2 — Gaussian Splatting en el iPhone (Brush)

```
Escaneo híbrido ─► <escaneo>/dataset/images/*.jpg      fotogramas nítidos (filtro de velocidad angular)
                   <escaneo>/dataset/sparse/0/*.txt    poses ARKit en COLMAP (sin SfM)
                   <escaneo>/dataset/init.ply          gaussianas iniciales desde la nube LiDAR (8 mm)
                   <escaneo>/puntos.ply                nube LiDAR filtrada
        │
        ▼  esc_splat_train  (core/src/splat.rs → brush-process → Burn/CubeCL → wgpu → Metal)
   splat_entrenamiento/splat_<iter>.ply
        │
        ▼  esc_splat_prune  (core/src/splat_ply.rs): poda guiada por LiDAR
   <escaneo>/splat.ply  ──►  visor Metal (EWA splatting, orden en Rust con radix sort)
```

**Por qué Brush:** es el único entrenador 3DGS maduro escrito en Rust y sin CUDA: Burn + CubeCL
generan los kernels y wgpu los ejecuta sobre Metal. Licencia Apache-2.0. Lee COLMAP y prioriza
`init.ply` como semilla, así que encaja directamente con nuestro dataset.

**Integración:**
- Dependencia git fijada al commit `f0c682cc` (Brush sigue `main` de burn; el `Cargo.lock` se
  partió del de Brush para heredar versiones compatibles). Requiere Rust ≥ 1.98.
- Feature `splat` del crate `core`: una sola librería estática para iOS (dos librerías Rust
  enlazadas a la vez duplican símbolos de `std`).
- `core/vendor/rrfd`: sustituto del crate de diálogos de archivo de Brush, cuyo `rfd` no compila
  para iOS. No se usan diálogos: Swift pasa la ruta del dataset.
- API C propia (no la de `brush-c`): preajustes de calidad, progreso (paso, nº de gaussianas,
  tiempo) limitado a ~10 Hz, cancelación y errores como texto.

**Preajustes** (`TrainOptions::preset`): vista previa 3k pasos / 960 px / 300k gaussianas / SH 1;
estándar 7k / 1280 px / 800k / SH 2; alta 15k / 1600 px / 1,5M / SH 3; máxima 30k / 1920 px / 3M / SH 3.
La densificación se detiene a mitad del entrenamiento, como en el 3DGS original.

**Poda guiada por LiDAR:** Brush no tiene supervisión de profundidad, así que pueden aparecer
"floaters" (gaussianas flotando en el aire). Tras entrenar se eliminan las que quedan a más de
3 cm de la superficie LiDAR dentro de su caja envolvente, las casi transparentes y las gigantes.
Lo que queda fuera de la caja (fondo lejano que el LiDAR no alcanza) se conserva por defecto.

**Verificado** en Linux con Vulkan por software (lavapipe) mediante `tests/splat_pipeline.rs`:
escaneo sintético → TSDF → `init.ply` (6.304 gaussianas) → dataset COLMAP (36 vistas) →
Brush 300 pasos (38 s en CPU con lavapipe, sin GPU) → 7.842 gaussianas → poda → centros a
0,55 mm de media de la superficie real.
Para iOS, `cargo check --target aarch64-apple-ios --features splat` compila sin errores;
el rendimiento real en GPU de iPhone queda por medir en el dispositivo.

**Fase 2b (hecha):** guía geométrica con el TSDF y malla desde los splats; ver «Brush geométrico» más abajo.

## 5. Frameworks de Apple para LiDAR y 3D

| Framework (iOS mín.) | API | Uso en ESCANER-3D |
|---|---|---|
| ARKit (14) | `frameSemantics .sceneDepth / .smoothedSceneDepth`, `confidenceMap` | Entrada del TSDF en Rust (profundidad 256×192 + confianza por píxel) |
| ARKit (13.4) | `sceneReconstruction .meshWithClassification`, `ARMeshAnchor` | Vista previa de cobertura y exportación `malla_arkit_clasificada.obj` con grupos por clase (suelo, pared, techo, mesa, asiento, ventana, puerta) |
| ARKit 6 (16) | `configurableCaptureDeviceForPrimaryCamera` | `CameraLock`: tras 1,5 s de ajuste automático se bloquean foco, exposición y balance de blancos: color consistente para splats y texturas |
| ARKit 6 (16) | `recommendedVideoFormatForHighResolutionFrameCapturing`, `captureHighResolutionFrame` | Modo híbrido: los fotogramas clave se toman a resolución completa del sensor con su pose e intrínsecos |
| ARKit (16) | `videoHDRAllowed = false` | El HDR cambia el tono entre fotos |
| RealityKit Object Capture (17) | `ObjectCaptureSession` + `ObjectCaptureView` | Modo "Captura guiada": guía de pasadas de Apple, fotos HEIC con profundidad, gravedad y máscaras |
| RealityKit (17 en iOS) | `PhotogrammetrySession` | Reconstrucción local a USDZ (modos fotos/vídeo y captura guiada, reutilizando el checkpoint de la captura) |
| RoomPlan (16) | `RoomCaptureView`, `CapturedRoom.export` | Modo "Habitación": paredes, puertas, ventanas y muebles paramétricos con medidas, USDZ + JSON |
| Vision (17) | `VNGenerateForegroundInstanceMaskRequest` | Máscaras del objeto en `dataset/masks/` (Neural Engine); Brush ignora el fondo al entrenar |
| SceneKit / Model I/O | `SCNScene.write(to: .usdz)` | Exportar nuestra malla TSDF a USDZ para AR Quick Look |
| Metal / MetalKit | compute + render | Nitidez de fotogramas, retroproyección de profundidad, visor de Gaussian Splats; Brush entrena sobre Metal vía wgpu |

**Evaluados y no usados (por ahora):**
- `AVCaptureDevice.builtInLiDARDepthCamera` (AVFoundation, iOS 15.4): da profundidad LiDAR sincronizada
  con fotos de alta resolución, pero **sin pose 6DoF**; ARKit da ambas cosas, que es lo que necesitan
  el TSDF y el Gaussian Splatting. Útil en el futuro para fotos sueltas con profundidad.
- Object Capture "area mode" (escenas grandes, iOS 18): conviene probarlo frente a nuestro modo híbrido
  en terrenos y fachadas; hay que confirmar la API exacta en la documentación de Apple antes de integrarlo.
- Core ML: lo usaríamos para un modelo feed-forward destilado (fase 5); Apple no publica uno de reconstrucción.

## 6. Modo IA (Gemini / Nano Banana)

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

## 7. Hoja de ruta

- [x] Fase 1: núcleo Rust (TSDF, Surface Nets, filtros, exportaciones) con tests; app iOS con los 4 modos; Gemini; dataset COLMAP con poses ARKit.
- [x] Fase 2: **Gaussian Splatting en el dispositivo** con Brush: dataset híbrido + init LiDAR, entrenamiento con progreso/cancelación, poda guiada por LiDAR, visor Metal.
- [x] Frameworks de Apple: bloqueo de cámara, fotos de alta resolución, malla clasificada, Object Capture guiado, RoomPlan, máscaras de Vision, USDZ.
- [ ] Fase 2b: pérdida de profundidad LiDAR en Brush, regularización de normales (2DGS/PGSR), malla desde el splat.
- [ ] Fase 3: refinamiento de poses (ICP punto-a-plano frame-a-modelo sobre el TSDF + bundle adjustment fotométrico) para reducir la deriva de ARKit en escaneos grandes/terrenos.
- [ ] Fase 4: integración TSDF en GPU (Metal compute) para vóxeles de 2 mm en tiempo real; texturizado UV desde los fotogramas clave; exportación USDZ/GLB.
- [ ] Fase 5: backend opcional en servidor (WorldMirror 3) y destilación de un modelo feed-forward pequeño a Core ML para correr en el Neural Engine.

## 8. Convenciones

- Cámara en el núcleo: **OpenCV** (x derecha, y abajo, z delante). ARKit → OpenCV: `T · diag(1,−1,−1,1)` (`Pose.arkitToOpenCV`).
- Matrices 4×4 column-major (igual que `simd` y `glam`).
- Intrínsecos de ARKit son para `capturedImage`; se reescalan a la resolución de profundidad.

## Análisis de proyectos de referencia

Ver [docs/analisis/00_SINTESIS.md](analisis/00_SINTESIS.md): resumen de ~60 repositorios y diseño del sistema propio (EscDepth, Brush+, secciones/jornadas, GCP).

## Georreferenciación con puntos de control (GCP)

- Rust `core/src/georef.rs` (f64 en CPU): marco ARKit → ENU provisional (E=x, N=−z, U=y) →
  `survey = s·R·enu + t`. Modelos 4 (rumbo + traslación, usa la gravedad de ARKit), 5 (+ escala, absorbe
  el factor de escala UTM), 6 (rígida) y 7 (Helmert, método de Horn). Automático: 4 con 2 controles, 5 con ≥ 3.
- Informe con tres precisiones: ajuste de controles (optimista), **validación cruzada dejando uno
  fuera** y **puntos de comprobación** (la precisión real). Detección de GCP erróneos.
- `core/src/las.rs`: LAS 1.2 XYZ+RGB, escala 1 mm, offset entero, CRS por EPSG (validado con laspy/pyproj).
- App: `Georef/GeoreferenceView.swift`: tocar la malla para situar cada punto, teclear o importar
  "nombre,E,N,H", elegir modelo y EPSG, ver residuos y exportar LAS + informe CSV. Se guarda en `georef.json`.
- Marcadores AprilTag, GCP en el grafo de poses: ver «Ajuste global» y «Marcadores». Las coordenadas se pueden importar en latitud y
  longitud: `geodesy.rs` las pasa a UTM (error < 1 mm frente a PROJ en 8 ciudades; no cambia de datum ni de altura).

## Alineación de secciones (ICP) y persistencia

- `core/src/icp.rs`: ICP punto-a-plano multirresolución (4×, 2×, 1× vóxel) con núcleo Geman-McClure,
  matriz de información 6×6 para el grafo de poses y detección de degeneración (pasillos).
  Converge desde 6° y 22 cm de error inicial con 0,05° / 2 mm de error final (test).
  Lección aprendida en las pruebas: la escala del núcleo robusto no puede salir solo de la
  mediana de residuos, o descarta como atípicos los pocos elementos que fijan la dirección de
  deslizamiento (suelo y paredes encajan enseguida y dominan la mediana).
- `TsdfVolume::save/load` (`esc_scanner_save/load`): cada sección se guarda en disco y se recarga
  exactamente igual (test de ida y vuelta).

## Proyectos: secciones y jornadas (app)

Flujo (`ios/EscanerApp/Project/`):
1. **Proyecto** (`Documents/Proyectos/<nombre>/proyecto.json`): resolución y si se guardan fotos.
2. **Jornada**: una sesión ARKit. Al terminarla se guarda su `ARWorldMap`. La siguiente jornada lo
   carga como `initialWorldMap`; hasta que ARKit se relocaliza no se fusiona nada. Si no lo consigue
   (tras 20 s se ofrece "Continuar sin relocalizar"), la jornada queda con marco propio y fuera del
   conjunto, a la espera del registro global.
3. **Sección**: "Nueva sección" cierra la actual (malla, nube, `tsdf.bin`, fotos) sin parar ARKit y
   abre otra con el TSDF vacío: la memoria queda acotada por sección. Conviene empezarla mirando
   parte de la anterior para que haya solape.
4. **Alineación** (`SectionAligner`, en segundo plano): ICP contra las secciones anteriores cuya caja
   envolvente solapa (solo esas se cargan). Cada medida aceptable entra en el grafo de poses, que recoloca todas las secciones.
   Esto también cierra bucles entre jornadas relocalizadas.
5. **Conjunto**: "Ver y exportar el proyecto completo" une todas las secciones con sus
   transformaciones; desde ahí se georreferencia con GCP y se exporta LAS/PLY/OBJ/USDZ.

## Ajuste global (`core/src/posegraph.rs`, `global_reg.rs`, `project_fuse.rs`)

- **Grafo de poses**: un nodo por sección, centrado en ella. Une odometría ARKit (con deriva según la
  distancia), ICP por parejas, gravedad y puntos de control. La información del ICP se rebaja (puntos
  correlacionados) y lleva un suelo de 5 mm / 0,1°. Los cierres contradictorios se descartan.
  Test con ICP real en un recorrido de 48 m: deriva máxima 21 cm → 5 mm.
- **Puntos de control**: «Repartir la corrección entre las secciones» mueve cada sección, no solo el
  conjunto. Test: error de comprobación 4,7 cm → 1 cm.
- **Registro global** para jornadas que ARKit no relocaliza: FPFH + RANSAC con la vertical conocida. Si
  hay otra solución parecida (habitaciones iguales) no se acepta.
- **Fusión**: los TSDF de todas las secciones se funden por teselas de 3 m (memoria acotada), sin
  superficies dobles en los solapes. El vóxel ocupa 9 bytes (antes 24) con la misma precisión.

## Marcadores AprilTag (`core/src/markers.rs`)

Hoja imprimible: `docs/marcadores/marcadores_0-11.pdf` (tag36h11; se genera con `scripts/marcadores.py`).
La app los detecta sola al escanear y triangula el centro desde ≥ 3 sitios con > 5° de separación. Al
georreferenciar aparecen ya situados; basta que el punto se llame como el marcador («7», «TAG7»).
Error en simulación con poses perfectas: 0,3 mm. En la práctica manda la precisión de ARKit.

## Brush geométrico (`core/vendor/brush-train`, `raycast.rs`, `splat_geometry.rs`)

**Estado: funciona en simulación, sin probar en iPhone.** Las gaussianas nacen sobre la superficie LiDAR con opacidad 0,6 y el
TSDF, proyectado desde cada cámara, puede guiar el entrenamiento: atrae a la superficie, alinea normales,
borra lo que flota en espacio vacío y pide que la superficie sea opaca. La superficie se lee de los splats
con intersección rayo-plano en la primera capa, no con la profundidad media (99 → 4,5 mm a 300 pasos).

El colapso en entrenamientos largos (183 mm a 3.000 pasos) está corregido: Brush entrena con un color de fondo
aleatorio que, en fotos opacas, premiaba tapar lo negro con gaussianas gigantes. Ahora solo se usa con fotos
recortadas. Comprobado por separado en las dos sesiones: 6,3 mm sin guía y 3,9 mm con ella a 1.200 pasos.

En una habitación sintética a 480×360 el error mediano es de 4,4 mm con el ajuste normal y 1,8 mm con guía, frente a
1,1 mm de la semilla. Con un LiDAR realista, la malla del TSDF se desvía 0,90 mm en la esfera y 6,14 en las paredes, y la
de splats con guía 1,23 y 6,87: **para medir, la malla buena sigue siendo la del LiDAR**. La guía y la malla desde splats
(`SplatTrainer.fineMeshEnabled`) quedan desactivadas por defecto hasta comprobar en un iPhone que el LiDAR no lee
corto: una guía fuerte copiaría ese error. Mediciones: `docs/coordinacion/`.

`core/vendor/wgpu-core` es wgpu-core 30.0.2 sin una aserción que fallaba en falso por una carrera entre
hilos y podía cerrar la app a mitad de entrenamiento.

## Objetos: aislar y completar

- **Aislar** (`object.rs`, `ObjectSegmenter.swift`): un toque en la malla → se separa de su apoyo en 3D → se
  proyecta en cada foto como punto y caja → MobileSAM recorta la silueta. Máscaras coherentes entre fotos.
- **Completar con IA** (`fit_model.rs`, `ml/servidor_3d`): la mejor foto recortada va a un servidor propio con
  GPU, que devuelve un modelo completo sin medidas; la app lo ajusta a lo escaneado (escala, rumbo y
  posición). Test: 0,2 mm con un modelo de forma idéntica; un modelo generado real tendrá su propio error
  de forma. **El motor TRELLIS no se ha probado** (no hay GPU en el entorno de desarrollo).

## Comprobar el LiDAR (`plane_check.rs`, `LiDARCheckView.swift`)

En ARKitScenes el LiDAR del iPad parece leer unos 2 cm corto, pero casi seguro es la colocación del láser; del iPhone no se sabe. La pantalla
«Comprobar el LiDAR con una cinta métrica» ajusta un plano a la pared y compara. Con 3 medidas o más que coincidan
(± 1 cm) ofrece corregirlo sumando ese desplazamiento a los escaneos siguientes, por separado para LiDAR y red.
De esa medida depende: activar la guía de Brush, combinar PromptDA con el LiDAR y la exactitud absoluta de todo.

## Splats por secciones (`splat_merge.rs`)

Cada sección de un proyecto se entrena por su cuenta (memoria acotada) y se unen en un PLY en el marco del proyecto,
girando también los armónicos esféricos. En los solapes gana la sección con el centro más cercano.

## EscDepth (`ml/escdepth`)

Modelo propio de profundidad. **Diseño actual**: PromptDA-S entera, corregida con el nivel de profundidad del LiDAR y del
TSDF (`combine_log`), más una corrección aprendida que empieza en cero. El primer diseño quitaba la cabeza de PromptDA y
perdía sus bordes. Sin entrenar da 12,8 mm de error medio en habitaciones simuladas (PromptDA 17,9; LiDAR 18,7).

Con 36 fotos reales de ARKitScenes, combinar baja el error medio del LiDAR de 16,2 a 14,8 mm. La cifra
que la dejó fuera (18,0 → 27,8 mm) dependía de dónde está colocada la cámara del láser y no vale; no se usa porque la ganancia es pequeña.

Incluye simulador de LiDAR ajustado con datos reales, datos, pérdidas, entrenamiento, `lanzar_gpu.sh` (sin probar en una GPU) y
exportación a Core ML. La app lo usa en lugar de PromptDA si encuentra `EscDepth_756x1008` entre sus modelos. **Sin entrenar.**
Con 1.000 pasos en habitaciones simuladas mejora en otras simuladas (17,4 → 12,8 mm), pero no en las 36 fotos reales a
756×1008 (14,9 → 15,1 mm). Falta probar el entrenamiento con fotos reales. **No alquilar GPU para el entrenamiento completo**
hasta medir un iPhone con cinta y ver que una prueba corta con datos reales gana a esos 14,9 mm.
Capturas propias: activar «Guardar LiDAR para entrenar» y pasar `core/examples/exportar_entrenamiento.rs`.

## Integración continua

`.github/workflows/ci.yml`: pruebas de Rust (Linux) y compilación de la app con Xcode (macOS) en cada push.
`ios-splat.yml`: núcleo con Brush para iPhone. Comprueba que compila; **no sustituye a probar en un iPhone**.

## Medir, recortar y recuperar

- `core/src/edit.rs`: recorte con caja girada (corta los triángulos, borde recto), trozos sueltos, y volumen y superficie
  sobre una base horizontal. En la app, «Medir y recortar» desde el resultado; lo editado va a `malla_editada.ply` y el
  original no se toca. El volumen cuenta como macizo lo que no se vio por debajo.
- El TSDF y las poses se guardan cada 45 s (archivo aparte y renombrar). Si la app se cierra, «Escaneos» o el proyecto
  ofrecen recuperar el escaneo.

## Comprobaciones en macOS (GitHub Actions)

- `simulador.yml`: abre 20 pantallas en el simulador con un escaneo sintético (`App/Demo.swift`, solo depuración), guarda
  capturas y falla si la app se cierra. No cubre cámara, LiDAR ni ARKit.
- `modelos.yml`: ejecuta PromptDA y MobileSAM en Core ML y los compara con PyTorch.
- `ipa.yml` (a mano): app completa sin firmar, para instalar con AltStore, SideStore o Sideloadly.

## Escaneo virtual (`pruebas/escaneo_virtual`)

Compara en milímetros lo que reconstruye el núcleo con modelos 3D conocidos; resultados en su README. De ahí salen dos pasos
tras PromptDA (`depth_prep.rs`): `reject_unsupported` quita la profundidad que el LiDAR no respalda y `align_to_lidar` la escala
al LiDAR en cada foto, solo cuando el usuario ya ha comprobado el LiDAR con la cinta.

## Arranque en el iPhone

- Los modelos Core ML se cargan una sola vez y fuera del hilo principal (`DepthEnhancer.shared`). La cámara no espera: hasta
  que el modelo está listo se fusiona solo con el LiDAR.
- Las sesiones de cámara y sus carpetas se crean al aparecer la pantalla, no en el `init` de la vista, que SwiftUI repite.
- «Prueba de velocidad» mide carga e inferencia en GPU, Neural Engine y automático, y deja puesto el más rápido.

## Del escaneo al modelo que se comparte

1. `malla.ply`: el escaneo tal cual (lo usan el ICP, la semilla de los splats y las medidas). No se toca.
2. `ScanMesh.lightened`: aplana lo plano y simplifica (`planos.rs`, `simplificar.rs`; docs/coordinacion/malla.md). Se puede desactivar.
3. `PhotoTexture`: pega las fotos sobre esa malla (`textura.rs`; docs/coordinacion/textura.md) y escribe `modelo_fotos.usdz` y `.glb`.

El modo LiDAR guarda pocas fotos, a máxima resolución, solo para esto. «Escaneo rápido» no usa malla: 12 s de vídeo con poses y
un splat de 1.500 pasos que se enseña mientras mejora.
