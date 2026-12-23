# 05 — SLAM, fusión densa, registro y mapeo multisesión

> Análisis de código fuente (no de papers) de RTAB-Map, Open3D, KISS-ICP, nvblox, voxblox, GTSAM, ORB-SLAM3, DROID-SLAM y MASt3R-SLAM, con el objetivo de diseñar el back-end de **secciones / jornadas** de ESCANER-3D en Rust.
> Repos clonados con `--depth 1` en `scratchpad/ext/` (no se compiló ni ejecutó nada). Las rutas de este documento son relativas a la raíz de cada repo.
> Leyenda: **[V]** verificado leyendo el código; **[NV]** no verificado en el código (memoria de documentación/papers, o deducción).

---

## 0. Resumen ejecutivo

| Pregunta | Respuesta corta |
|---|---|
| ¿Qué proyecto se parece más a ESCANER-3D? | **RTAB-Map iOS** (`app/ios` + `app/android/jni`): ARKit da la odometría, RTAB-Map sólo añade cierres de bucle + grafo de poses + base SQLite. **No usa TSDF**: guarda keyframes (RGB + profundidad + pose) y regenera la malla al exportar con las poses optimizadas. |
| ¿Cómo corregir la deriva entre secciones? | Submapas (secciones) con TSDF en **marco local**, grafo de poses a nivel de sección, aristas ICP punto-a-plano robusto (kernel Geman-McClure tipo KISS-ICP), información de ICP como Open3D, cierres robustos (switchable / line process / GNC-TLS) y factores GCP. Tras optimizar sólo se mueven las poses de sección (rígido, sin reintegrar); la reintegración se reserva para la deriva **intra-sección**. |
| ¿Qué falta a nuestro TSDF? | Peso de color separado (hay un sesgo hacia negro), vóxel compacto (20 B → 8 B), caída del peso detrás de la superficie, seguimiento de bloques sucios para mallado incremental, persistencia/streaming de bloques y almacén de keyframes para reintegrar. |
| ¿Algo aprendido (DROID/MASt3R) en el iPhone? | El SLAM completo no (CUDA, varios GB de VRAM). Sí son portables ideas: recuperación de imágenes con descriptor global para detectar cierres entre jornadas y, a lo sumo, un matcher ligero (LightGlue/XFeat vía Core ML) como semilla de registro cuando no hay relocalización ARKit. |

---

## 1. RTAB-Map — la referencia más cercana

### 1.1 Cómo el app iOS consume ARKit **[V]**

Ficheros: `app/ios/RTABMapApp/ViewController.swift`, `app/ios/RTABMapApp/RTABMap.swift`, `app/android/jni/RTABMapApp.cpp` (código C++ compartido Android/iOS), `app/android/jni/CameraMobile.cpp`.

| Paso | Dónde | Qué hace |
|---|---|---|
| Configuración | `ViewController.startCamera()` | `ARWorldTrackingConfiguration` con `frameSemantics = .sceneDepth` (no usa `smoothedSceneDepth`, ni `sceneReconstruction`, ni `ARWorldMap`). `session.run(... [.resetSceneReconstruction, .resetTracking, .removeExistingAnchors])`. |
| Por frame | `session(_:didUpdate:)` → `RTABMap.postOdometryEvent(frame:...)` | Pasa `camera.transform` (posición + cuaternión), `intrinsics` (fx, fy, cx, cy), plano Y y UV del `capturedImage` (YUV 420f, código 875704422), `sceneDepth.depthMap` (Float32, 1717855600) y `confidenceMap` (U8, 1278226488), `rawFeaturePoints`, matrices de vista/proyección para el render AR. |
| Estado de tracking | `RTABMap.postOdometryEvent` | `.normal`, `.limited(.excessiveMotion)` y `.limited(.insufficientFeatures)` se aceptan; cualquier otro (`initializing`, `relocalizing`, `notAvailable`) se trata como **perdido**: envía pose nula. |
| Pérdida | `RTABMapApp::postOdometryEvent` → `camera_->resetOrigin()` | Pose nula ⇒ "nuevo mapa en la próxima actualización": `CameraMobile::poseReceived` recalcula `originOffset_` y marca `firstFrame_`; RTAB-Map abre una **nueva sesión** (`Memory::incrementMapId`). Los mapas se unen después por cierre de bucle. |
| Confianza | `RTABMapApp::postOdometryEvent` | `confidence[0..2]` se reescala ×50 a `[0,100]`; el umbral (`setDepthConfidence`) filtra al generar nubes (`util3d::cloudRGBFromSensorData(..., depthConfidence_)`). |
| Registro depth→RGB | idem, `util2d::registerDepth` | Si hay desfase temporal entre RGB y profundidad interpola poses del buffer (`CameraMobile::getPose`) y reproyecta la profundidad al marco RGB. En ARKit ambos llegan sincronizados, así que normalmente no se aplica. |
| Covarianza de odometría | `CameraMobile::captureImage` | `odomCovariance = I·1e-5` (σ≈3 mm por keyframe), roll/pitch ×0.01 (VIO alineado con gravedad), ×10 en x,y,z,yaw si `dataGoodTracking_ == false`; primer frame 9999 (sin enlace). |

**Filtro de "saltos" de ARKit [V]** (`CameraMobile::poseReceived`): ARKit corrige su propia deriva con relocalizaciones internas que producen saltos. RTAB-Map estima la aceleración lineal entre poses consecutivas; si supera `upstreamRelocalizationAccThr_` sustituye la traslación por un modelo de velocidad constante, absorbe la diferencia en `originOffset_` y marca el frame como mal tracking. Es decir: **prefiere una odometría suave con deriva a una con saltos**, y deja que su propio grafo cierre los bucles. Lección directa para nosotros (§6.3).

### 1.2 Memoria WM/LTM (memoria acotada) **[V]**

Ficheros: `corelib/src/Memory.cpp`, `corelib/src/Rtabmap.cpp`, `corelib/include/rtabmap/core/Parameters.h`.

- **STM** (`Mem/STMSize`, 10 por defecto): últimos nodos; no participan en cierre de bucle global (son demasiado parecidos al actual). Al salir de STM pasan a WM (`Memory::moveSignatureToWMFromSTM`).
- **WM**: nodos candidatos a cierre de bucle. Límite por tiempo (`Rtabmap/TimeThr`, ms; el app usa 800) o por número (`Rtabmap/MemoryThr`).
- **LTM**: SQLite (`DBDriverSqlite3.cpp`). Si el ciclo supera el umbral, `Memory::forget()` → `Memory::getRemovableSignatures()` transfiere a LTM los nodos con **menor peso y mayor antigüedad** (`WeightAgeIdKey`), protegiendo los posteriores al último cierre (`Mem/RecentWmRatio` = 0.2) y los vecinos del nodo actual.
- **Peso** = número de veces que un nodo fue "reensayado" (`Memory::rehearsal` fusiona nodos consecutivos muy similares, `Mem/RehearsalSimilarity` = 0.6): los lugares visitados mucho pesan más y se quedan en WM.
- **Recuperación** (`Rtabmap::process`, bloques "RETRIEVAL 1/3..3/3"): cuando hay un cierre, se traen de LTM los vecinos del nodo cerrado (`Rtabmap/MaxRetrieved`, el app usa 1).

Para ESCANER-3D la idea traducible es: **sección activa + vecinas en RAM, el resto en disco, con política de retención por peso/antigüedad** (§6.6).

### 1.3 Detección de cierres de bucle **[V]**

1. **Global por apariencia** (`Rtabmap::process`, "Likelihood computation" / "Apply the Bayes filter"): bolsa de palabras visuales incremental (`VWDictionary.cpp`, FLANN), verosimilitud tf-idf (`Memory::computeLikelihood`), filtro bayesiano discreto (`BayesFilter.cpp`). Hipótesis aceptada si supera `Rtabmap/LoopThr` (0.11). El app usa GFTT/FREAK (`Kp/DetectorStrategy=5`), 200 features.
2. **Verificación geométrica**: `Memory::computeTransform` → `RegistrationVis` (PnP, `Vis/MinInliers` = 25 en el app) y opcionalmente refinamiento ICP (`RegistrationIcp`, punto-a-plano; el app fija `Icp/MaxCorrespondenceDistance=0.05`, `Icp/MaxTranslation=0.05`, `Icp/MaxRotation=0.17`, `Icp/CorrespondenceRatio=0.49`).
3. **Proximidad espacial** (`RGBD/ProximityBySpace`): candidatos cercanos según la pose actual. **El app iOS la desactiva** (confía en ARKit localmente).
4. **Rechazo tras optimizar** (`Rtabmap::process`, "Optimize map graph", ~línea 3473): `graph::computeMaxGraphErrors` calcula para cada enlace |error|/σ; si el máximo supera `RGBD/OptimizeMaxError` (3.0) el cierre se **rechaza**. Con `RGBD/OptimizeMaxErrorRepairRadius` puede retirar cierres antiguos erróneos (`Rtabmap::findLoopClosureToRepair`, `Rtabmap::repairGraph`).
5. **Post-proceso offline** (`RTABMapApp::postProcessing` → `Rtabmap::detectMoreLoopClosures(1.0 m, π/6, 5 iteraciones, intra=true, inter=true)` → `LoopClosureLocalSearch`): agrupa nodos cercanos en el grafo optimizado (radio 1 m, ángulo 30°), registra cada par candidato, re-optimiza y repite. **Este es exactamente el patrón que necesitamos entre secciones**.

### 1.4 Multisesión **[V]**

- Cada sesión es un `mapId`. `Memory::incrementMapId` abre sesión nueva; con `Rtabmap/StartNewMapOnLoopClosure` (modo "append" del app) la sesión nueva no se integra en el grafo hasta que se encuentra un cierre con un mapa previo.
- Las sesiones desconectadas tienen su propio origen; `Rtabmap::setInitialGuessFromPreviousMaps` / `updatePreviousMapsOptimizedPoses` sirven de semilla al unirlas.
- **Modo localización** (`Mem/IncrementalMemory=false`): carga la base, no añade nodos y sólo busca cierres para relocalizarse.
- Enlaces tipados (`corelib/include/rtabmap/core/Link.h`): `kNeighbor`, `kGlobalClosure`, `kLocalSpaceClosure`, `kLocalTimeClosure`, `kUserClosure`, `kPosePrior` (GPS/prior absoluto), `kLandmark` (marcadores), `kGravity`.

### 1.5 Back-end y anclaje absoluto **[V]**

- Optimizador por defecto GTSAM (`Optimizer/Strategy=2`, `corelib/src/optimizer/OptimizerGTSAM.cpp`): `BetweenFactor<Pose3>` por enlace, `PriorFactor<Pose3>` en la raíz, `Pose3AttitudeFactor` para gravedad (`Optimizer/GravitySigma`, 0.2 en el app), opcional iSAM2 incremental.
- Robustez: `Optimizer/Robust` = Vertigo **switchable constraints** (`BetweenFactorSwitchableLinear` + `SwitchVariableLinear` con prior); sólo para cierres, nunca para odometría.
- **Marcadores = GCP**: `MarkerDetector.cpp` (ArUco/AprilTag), `Marker/Priors` = "id x y z roll pitch yaw|..." (poses mundiales conocidas de los marcadores), `Marker/PriorsVarianceLinear` 0.001. Con GTSAM puede usar factor bearing/range en vez de pose completa (`Marker/VarianceOrientationIgnored`). GPS del iPhone entra como `kPosePrior` (`RTABMapApp::setGPS`), ignorado por defecto en la optimización (`Optimizer/PriorsIgnored=true`) y usado para exportar georreferenciado (`GeodeticCoords.cpp`).

### 1.6 Malla y exportación **[V]**

- En vivo: malla organizada por keyframe (`util3d::organizedFastMesh` sobre la profundidad decimada) — **sin TSDF**.
- `RTABMapApp::exportMesh(...)`: toma `getLocalOptimizedPoses()`, regenera nubes desde los datos crudos guardados (`cloudRGBFromSensorData`), `voxelize`, normales, Poisson (`pcl::Poisson`) o mallas por keyframe ensambladas (`assemblePolygonMesh`), texturizado multi-banda (`createTextureMesh`, `mergeTextures`, `cleanTextureMesh`), compensación de ganancia (`gainCompensation`). Formatos: OBJ/PLY, nube LAS (`LASWriter.cpp`) / PDAL.
- `postProcessing(approach)`: más cierres, SBA con g2o (`optimizeBA`), filtrado de polígonos, ganancia, bilateral.

**Conclusión clave**: la deriva se corrige porque **todo se puede reconstruir desde los keyframes crudos + poses optimizadas**. Nosotros debemos conservar esa propiedad (almacén de keyframes), aunque usemos TSDF.

---

## 2. Fusión volumétrica: Open3D, nvblox, voxblox vs. nuestro `tsdf.rs`

### 2.1 Comparativa de estructuras **[V]**

| | Open3D `VoxelBlockGrid` (t) | Open3D `ScalableTSDFVolume` (legacy) | nvblox | voxblox | **ESCANER-3D** |
|---|---|---|---|---|---|
| Fichero | `cpp/open3d/t/geometry/VoxelBlockGrid.cpp`, `kernel/VoxelBlockGridImpl.h` | `pipelines/integration/ScalableTSDFVolume.cpp` | `nvblox/include/nvblox/map/voxels.h`, `blox.h` | `voxblox/include/voxblox/core/voxel.h` | `core/src/tsdf.rs` |
| Bloque | `block_resolution` configurable (16 típico) | `volume_unit_resolution=16` | 8³ (`kVoxelsPerSide`) | 16³ por defecto | 8³ |
| Hash | `core::HashMap` (GPU/CPU) | `unordered_map` | GPU hash (`gpu_hash/`) | `AnyIndexHashMap` | `FxHashMap<IVec3,u32>` + `Vec<Box<Block>>` |
| Vóxel | atributos tipados (`tsdf` f32, `weight` f32/u16, `color` f32/u16) | tsdf f32, weight f32, color f32×3 | `TsdfVoxel{f32 distance, f32 weight}` + capa `ColorVoxel{Color, f32 weight}` separada | `{f32, f32, Color(u8×4)}` = 12 B | `tsdf f32, weight f32, color f32×3` = **20 B** |
| Distancia | normalizada [-1,1] | normalizada | **metros**, recortada a truncación | metros | normalizada |
| Peso por medida | constante (+1) | constante | `WeightingFunction`: constante, inverso-cuadrático, **con caída tras la superficie**, penalización fuera de banda, lineal | `use_weight_dropoff`, `use_const_weight`, compensación de dispersión | `conf/(1+d²)` |
| Peso máximo | sin tope | sin tope | `projective_integrator_max_weight` = 5 | 10000 | 64 |
| Reserva de bloques | `DepthTouch` (rayos ±trunc, submuestreo) | `depth_sampling_stride=4` | `ViewCalculator` (planos de frustum o raycast submuestreado) | raycast por punto ("merged"/"fast") | todos los píxeles × pasos en ±trunc |
| Mallado | MC por bloque (`ExtractTriangleMesh`) | MC | MC incremental sólo de **bloques sucios** (`BlocksToUpdateTracker`), soldado opcional | MC por bloque | Surface Nets global |
| Persistencia | `Save/Load` npz | — | `map_saving/internal/sqlite_database.h` (bloques serializados), `serialization/layer_streamer.h` (streaming priorizado por radio/altura) | protobuf | ninguna |
| Transformar mapa | — | — | `mesh_transform.h` | `merge_integration.h`: `transformLayer` (remuestreo trilineal), `mergeLayerAintoLayerB` | — |
| Olvido / dinámicos | — | — | `tsdf_decay_integrator.h`, `invalid_depth_decay_factor_`, discrepancia dinámica | — | — |

Detalle nvblox **[V]** (`integrators/internal/cuda/impl/projective_tsdf_integrator_impl.cuh`): `fused = (d_meas·w_meas + d_cur·w_cur)/(w_meas+w_cur)`, `w = min(w_meas+w_cur, max_weight)`. La función `kInverseSquareDropoffWeight` = `1/z²` × caída lineal a 0 entre la superficie y `−trunc` detrás (`weighting_function_impl.h`). Open3D (`VoxelBlockGridImpl.h`, ~línea 262) descarta `sdf < −trunc`, recorta a `+trunc`, normaliza y promedia con peso 1.

### 2.2 Hallazgos en nuestro código

| # | Hallazgo | Ubicación | Gravedad |
|---|---|---|---|
| T1 | **Sesgo de color hacia negro**: el color se actualiza sólo si `|t|<1`, pero usa `w0` (peso TSDF acumulado, que incluye observaciones donde no se actualizó color) partiendo de `color=0`. Un vóxel visto primero "por delante" (t=1) y luego en la banda queda oscurecido. nvblox usa una capa de color con **su propio peso**. | `TsdfVolume::integrate`, bloque `if t.abs() < 1.0` | Alta (calidad visual) |
| T2 | Vóxel de 20 B ⇒ 10 KiB por bloque. Una sala de 100 m² a 1 cm ≈ 30 k bloques ≈ **300 MB**; un edificio no cabe. Con `f16` tsdf + `u16` peso + `u8×3` color (+1 relleno) = 8 B ⇒ 4 KiB/bloque (÷2.5). | `Block` | Alta (memoria) |
| T3 | Sin caída del peso detrás de la superficie: los vóxeles en `[-trunc,0]` pesan igual que en la superficie → superficies "engordadas" y finas paredes contaminadas por la cara opuesta. | `integrate` (cálculo de `wi`) | Media |
| T4 | Reserva de bloques: recorre **todos** los píxeles con `steps` muestras cada uno. A 256×192 es aceptable, pero si se usa profundidad aumentada (p. ej. 1920×1440 de Depth Pro/PromptDA) explota. Open3D usa stride 4. | `integrate` paso 1 | Media |
| T5 | Sin seguimiento de bloques modificados → no hay mallado incremental ni persistencia incremental. | `integrate` (`touched` se descarta) | Media |
| T6 | Sin persistencia ni descarga de bloques → sin límite de memoria. | `TsdfVolume` | Alta para edificios |
| T7 | Sin almacén de keyframes → imposible reintegrar con poses optimizadas. | — | Alta para multisección |
| T8 | Surface Nets usa un `FxHashMap` global celda→vértice: memoria O(vértices) y no incremental; en bordes de bloque requiere los 7 vecinos presentes (huecos en bordes de banda). | `surface_nets.rs::extract_mesh` | Baja/Media |
| T9 | Truncación fija; el ruido del LiDAR crece con d² (ya reflejado en el peso). Truncación ∝ σ(d) mejora paredes lejanas. | `TsdfParams` | Baja |
| T10 | No se eliminan bloques vacíos (todo peso 0 o todo t=1 lejos de superficie). | — | Baja |

Puntos a favor: integración paralela por bloque, peso por confianza ARKit y por `1/(1+d²)` (equivale al `kInverseSquareWeight` de nvblox), tope de peso (nvblox también usa uno pequeño, 5, para adaptarse), Surface Nets da menos triángulos degenerados que MC.

### 2.3 Mejoras propuestas para el TSDF (ordenadas)

1. **T1**: añadir `color_weight: u16` (o reutilizar el peso sólo de observaciones en banda) — 0,5 día.
2. **T2**: `struct Voxel { tsdf: f16 (o i16 normalizado), weight: u16 (punto fijo), rgb: [u8;3], flags: u8 }` = 8 B; operar en f32 dentro del kernel — 1-2 días.
3. **T3**: peso `w = conf · 1/z² · drop(sdf)` con `drop = 1` si sdf ≥ −ε, lineal a 0 en `−trunc` (nvblox `computeDropoff`) — 0,5 día.
4. **T5/T8**: `dirty: Vec<u32>` por integración; caché de malla por bloque; re-mallar sólo bloques sucios + vecinos (nvblox `BlocksToUpdateTracker`) — 2-3 días.
5. **T6**: serialización por bloque (Morton-ordenado, LZ4/zstd) y `BlockStore` con desalojo LRU por distancia a la cámara (nvblox `LayerStreamer`) — 3-4 días.
6. **T4**: reserva de bloques con stride y con frustum por bloque — 0,5 día.
7. **T10**: recolección de bloques vacíos tras cada sección — 0,5 día.
8. Opcional: **port a Metal** del paso 2 (un hilo por vóxel, como el kernel CUDA de nvblox/Open3D) cuando el CPU no llegue a 30-60 Hz a 5 mm.

---

## 3. Registro (alineación sección ↔ sección)

### 3.1 KISS-ICP **[V]** (`cpp/kiss_icp/`)

- **Umbral adaptativo** (`core/Threshold.cpp`, `AdaptiveThreshold`): tras cada registro calcula la desviación entre la predicción y el resultado, `model_error = ‖Δt‖ + 2·max_range·sin(θ/2)`; si supera `min_motion_threshold` acumula `model_sse += e²`. `σ = sqrt(model_sse / n)` (`ComputeThreshold`).
- **Uso** (`pipeline/KissICP.cpp::RegisterFrame`): distancia máxima de correspondencia = `3σ`, escala del kernel = `σ`. Predicción con velocidad constante (`last_pose_ * last_delta_`).
- **ICP** (`core/Registration.cpp::AlignPointsToMap`): **punto-a-punto** sobre un mapa `VoxelHashMap` (varios puntos por vóxel, `max_points_per_voxel`), vecino más cercano buscando en vóxeles adyacentes, sistema 6×6 `JᵀWJ dx = −JᵀWr` con `J = [I | −[p]×]`, actualización `SE3::exp(dx)`, parada `‖dx‖ < ε`.
- **Kernel robusto** Geman-McClure: en código `w = κ² / (κ + r²)²` (nótese que el denominador usa `κ` y no `κ²`, tal como está escrito).
- **Doble voxelizado** (`Voxelize`): mapa con `0.5·voxel`, fuente con `1.5·voxel`.

Lección: un ICP robusto **sin tuning manual**: escala del kernel derivada de la incertidumbre observada de la predicción. Para nosotros la "predicción" es la pose relativa de ARKit entre secciones, y `σ` se puede estimar del histórico de correcciones entre secciones de la misma jornada.

### 3.2 Open3D: variantes ICP y su matemática **[V]** (`cpp/open3d/pipelines/registration/`)

| Variante | Fichero / función | Residuo por correspondencia (p fuente transformada, q destino) | Notas |
|---|---|---|---|
| Punto-a-punto | `TransformationEstimation.cpp::TransformationEstimationPointToPoint::ComputeTransformation` | `p − q` (cerrado, Umeyama/Kabsch) | Opcional escala (Sim3). |
| Punto-a-plano | `TransformationEstimationPointToPlane::ComputeTransformation` | `r = (p − q)·n_q`, `J = [p × n_q, n_q]` | Gauss-Newton lineal (`utility::ComputeJTJandJTr`), con `RobustKernel` (IRLS). **El caballo de batalla.** |
| Simétrico | `SymmetricICP.cpp` | `(p − q)·(n_p + n_q)` | Converge más rápido y con más cuenca. |
| Coloreado (Park 2017) | `ColoredICP.cpp` | geométrico `√λ·(p−q)·n_q` + fotométrico `√(1−λ)·(I_q(proj p) − I_p)` con gradiente de intensidad en el plano tangente (`InitializePointCloudForColoredICP`) | `lambda_geometric = 0.968`. Útil en paredes planas con textura. |
| Generalizado (GICP) | `GeneralizedICP.cpp` | Mahalanobis `rᵀ(C_q + R C_p Rᵀ)⁻¹ r`, covarianzas planas `diag(ε,1,1)` rotadas a la normal (`GetRotationFromE1ToX`) | Más robusto con densidades distintas. |
| NDT | `NormalDistributionsTransform.cpp` | — | (nuevo en la rama main; no estudiado a fondo). |
| Kernels robustos | `RobustKernel.h` | `L2, L1, Huber, Cauchy, GM (Geman-McClure), Tukey` → `Weight(r)` | IRLS. |
| Información del registro | `Registration.cpp::GetInformationMatrixFromPointClouds` + `InformationMatrixReducer` | `Ω = Σ GᵀG`, con `G_x = [0, z, −y, 1, 0, 0]`, etc. por coordenada | Se usa como información de la arista en el grafo. `Ω(5,5)` = nº de correspondencias. |

**Registro global** **[V]**:
- `Feature.cpp::ComputeFPFHFeature`: 33 bins (3×11) de `ComputePairFeatures` (ángulos de Darboux).
- `Registration.cpp::RegistrationRANSACBasedOnFeatureMatching`: `ransac_n=3`, `mutual_filter`, comprobadores `CorrespondenceCheckerBasedOnEdgeLength` (similaridad 0.9), `...Distance`, `...Normal`; parada adaptativa `log(1−conf)/log(1−inlier_ratio^n)`.
- `FastGlobalRegistration.cpp` (FGR, Zhou 2016): tuplas consistentes (`tuple_scale 0.95`, `maximum_tuple_count 1000`), kernel GM con **no-convexidad gradual** (μ ÷ `division_factor 1.4`). Más rápido que RANSAC, determinista.

### 3.3 Qué implementar en Rust para sección↔sección

Orden de prioridad (todas en `core/src/registration/`):

| # | Componente | Base de diseño | Complejidad |
|---|---|---|---|
| R1 | Extracción de puntos de superficie de una sección: vértices Surface Nets + normales del gradiente TSDF, voxelizados a 2 resoluciones (KISS-ICP doble voxelizado) y con peso TSDF como confianza | `surface_nets.rs`, `pointcloud.rs` | 1 día |
| R2 | Estructura de vecinos: reutilizar `spatial::HashGrid` (como `VoxelHashMap` de KISS-ICP, búsqueda 27 celdas) — evita k-d tree | KISS-ICP `VoxelHashMap::GetClosestNeighbor` | 0,5 día |
| R3 | **ICP punto-a-plano / simétrico** robusto (IRLS con GM o Cauchy), escala adaptativa estilo KISS-ICP, multi-resolución 4 cm → 2 cm → 1 cm, solver 6×6 LDLT en f64 (glam `DMat`/código propio), acumulación paralela con `rayon` `fold/reduce` | Open3D `TransformationEstimationPointToPlane`, `SymmetricICP`, KISS-ICP | 3-4 días |
| R4 | Matriz de información (Ω = ΣGᵀG) + **detección de degeneración**: autovalores de Ω (pasillos, suelos) → si λ_min/λ_max < umbral, no fiarse de esa dirección (inflar covarianza) | Open3D `GetInformationMatrixFromPointClouds` | 1 día |
| R5 | Validación: `fitness` (fracción solapada), RMSE de inliers, consistencia con la predicción ARKit (‖Δ‖ vs σ), umbral tipo RTAB-Map `CorrespondenceRatio` | RTAB-Map `RegistrationIcp`, Open3D `RegistrationResult` | 0,5 día |
| R6 | ICP coloreado (opcional, paredes lisas con textura) | Open3D `ColoredICP` | 2 días |
| R7 | Global: FPFH + FGR (sin semilla, p. ej. jornada sin relocalización ARWorldMap) | Open3D `ComputeFPFHFeature`, `FastGlobalRegistration` | 4-5 días |

Pseudocódigo del núcleo (punto-a-plano con kernel adaptativo):

```rust
// por iteración: correspondencias en HashGrid con d < 3σ
let (h, g) = pairs.par_iter().fold(zero6, |(mut h, mut g), (p, q, n)| {
    let r = (*p - *q).dot(*n);
    let j = [p.cross(*n), *n];          // 6 componentes
    let w = sigma2 / (sigma2 + r*r).powi(2); // Geman-McClure
    accum(&mut h, &mut g, j, w * r, w); (h, g)
}).reduce(zero6, add);
let dx = ldlt6(h).solve(-g); t = se3_exp(dx) * t;
```

---

## 4. Back-end: grafo de poses

### 4.1 Formulaciones estudiadas

| | GTSAM | Open3D | RTAB-Map | ORB-SLAM3 |
|---|---|---|---|---|
| Fichero | `gtsam/slam/BetweenFactor.h`, `nonlinear/ISAM2.h`, `nonlinear/GncOptimizer.h`, `linear/LossFunctions.h`, `navigation/GPSFactor.h`, `navigation/AttitudeFactor.h` | `pipelines/registration/GlobalOptimization.cpp`, `PoseGraph.h` | `corelib/src/optimizer/OptimizerGTSAM.cpp` | `src/Optimizer.cc::OptimizeEssentialGraph`, `src/LoopClosing.cc` |
| Variables | `Pose3` (o `Similarity3`) | `Matrix4d` por nodo | `Pose3` + landmarks + switches | `Sim3` (monocular) / SE3 |
| Residuo arista | `Local(z, T_i⁻¹T_j)` (logmap) | lineal en `ξ` alrededor de la pose actual | idem GTSAM | Sim3 log |
| Solver | LM / Dogleg / GN, iSAM2 incremental (Bayes tree, `relinearizeThreshold 0.1`) | GN/LM con **matriz densa** (`ComputeLinearSystem` → `Eigen::MatrixXd`) | GTSAM/g2o/Ceres/TORO | g2o LM |
| Robustez | M-estimators (`Huber, Cauchy, Tukey, GemanMcClure, DCS, TruncatedLeastSquares...`), **GNC** (`GncParams`: GM o TLS, `knownInliers`) | **Line process** (Choi 2015): por arista `uncertain_` una confianza `l = (μ/(μ+rᵀΩr))²`, poda si `l < edge_prune_threshold (0.25)`; `μ = preference_loop_closure · d_max² · media(Ω(5,5))` | Vertigo switchable + rechazo por `RGBD/OptimizeMaxError` (3σ) | Consistencia temporal: 3 coincidencias (`mnLoopNumCoincidences >= 3`) antes de aceptar |
| Prior absoluto | `PriorFactor`, `GPSFactor`, `PoseTranslationPrior` | `reference_node` fijo | `kPosePrior`, `Marker/Priors` | — |
| Gravedad | `Pose3AttitudeFactor` | — | `kGravity` + `Optimizer/GravitySigma` | IMU |

ORB-SLAM3 **[V]**: `Atlas::CreateNewMap` al perder el tracking; `LoopClosing::NewDetectCommonRegions` busca candidatos BoW (`KeyFrameDatabase::DetectNBestCandidates`) tanto en el mapa activo (loop) como en otros (merge), exige 3 detecciones consistentes; `LoopClosing::MergeLocal` crea una **ventana de soldadura** (`numTemporalKFs = 25` keyframes por lado), hace BA local en la zona de unión y luego `OptimizeEssentialGraph` con la zona soldada fija. Idea traducible: **al unir dos secciones/jornadas, primero se refina localmente la zona de solape y después se propaga por el grafo**.

### 4.2 Formulación propuesta para ESCANER-3D (un único problema)

Variables: `T_s ∈ SE(3)` pose mundo←sección para cada sección `s` (y opcionalmente `T_k` de keyframes dentro de la sección para un segundo nivel). Opcionalmente una transformación `T_geo ∈ SE(3)` (o Sim3) mundo-local→sistema de coordenadas del proyecto.

| Factor | Residuo | Información / robustez | Fuente |
|---|---|---|---|
| Odometría ARKit entre secciones consecutivas de la **misma** jornada | `Log(Z_ab⁻¹ · T_a⁻¹ T_b)`, `Z_ab` = pose relativa ARKit entre los anclajes de sección | σ_t ≈ 1-2 % de la distancia recorrida, σ_rot ≈ 0,5-1°/min (**[NV]**, calibrar con datos); roll/pitch mucho más fiables (RTAB-Map ×0.01) | ARKit |
| ICP solape | idem con `Z_ab` del ICP | `Ω` de R4, inflada en direcciones degeneradas; **robusta** (switchable o GNC-TLS) | R3 |
| Relocalización entre jornadas | idem con `Z` de `ARWorldMap` (pose del anclaje de sección reencontrado) | moderada; robusta; siempre refinada por ICP antes de entrar | ARKit |
| Gravedad | `(R_s · g_s) × ĝ` (2 dof) | σ≈0,2 rad en RTAB-Map; para nosotros menor (ARKit muy bueno en gravedad) | ARKit |
| GCP (punto de control) | `T_geo · T_s · p_s − X_gcp` (3 dof) — `p_s` = punto medido en la sección (marcador o punto tocado), `X_gcp` = coordenada topográfica | σ = precisión del levantamiento ⊕ precisión de medida en escaneo; **Huber** (un GCP mal tecleado no debe romper todo) | Usuario / estación total / GNSS RTK |
| Prior de gauge | `PriorFactor(T_s0)` si no hay GCP; si hay ≥3 GCP no colineales, fijar mediante GCP | — | — |

Notas:
- **Escala**: LiDAR + VIO tienen escala métrica; usar SE(3). Si los GCP muestran discrepancia sistemática de escala (p. ej. > 0,1 %), estimar Sim(3) en `T_geo` como diagnóstico **[NV]**.
- **Inicialización GCP**: Umeyama/Horn con ≥3 GCP para `T_geo`, después todo al optimizador.
- **Rechazo**: tras optimizar, ratio |e|/σ > 3 ⇒ desactivar la arista y re-optimizar (RTAB-Map); con GNC-TLS esto sale solo. Las aristas de odometría nunca son robustas (RTAB-Map y Open3D coinciden: sólo cierres `uncertain_`).
- **Solver en Rust**: con decenas-cientos de secciones el sistema es pequeño (6N ≤ ~3000): LM sobre matriz por bloques 6×6 con Cholesky disperso. Opciones: implementación propia (Schur no hace falta), `faer` (Cholesky disperso), o crates de grafos de factores en Rust como `factrs`/`tiny-solver` **[NV: no revisados en este análisis]**. Para el nivel keyframe (miles de nodos) sí conviene disperso.
- **Incremental**: iSAM2 no es necesario al nivel sección: re-optimizar todo en < 10 ms. Útil sólo si se optimiza a nivel keyframe en vivo.

---

## 5. DROID-SLAM y MASt3R-SLAM

| | DROID-SLAM **[V parcial]** | MASt3R-SLAM **[V parcial]** |
|---|---|---|
| Ficheros | `droid_slam/droid_net.py` (`DroidNet`, `UpdateModule` GRU, `GraphAgg`), `factor_graph.py` (`add_proximity_factors`, `update`, `update_lowmem`), `droid_backend.py` | `mast3r_slam/global_opt.py` (`FactorGraph.add_factors`, `solve_GN_rays`, `solve_GN_calib`), `retrieval_database.py` (`RetrievalDatabase`: ASMK/IVF sobre features del codificador MASt3R), `config/base.yaml` |
| Núcleo aprendido | Volúmenes de correlación + GRU que predice flujo y pesos; capa **Dense Bundle Adjustment** diferenciable (CUDA, `src/` extensiones) sobre poses + disparidad inversa por píxel | Red MASt3R (ViT-L, ~700 M parámetros) da mapas de puntos + descriptores densos; matching iterativo por proyección |
| Back-end | Grafo de frames con aristas por proximidad temporal/espacial; BA global al final (`DroidBackend`) | Grafo de keyframes Sim(3), GN sobre error de rayos (`sigma_ray 0.003`, `sigma_dist 10`), cierres vía recuperación (`retrieval.k=3`, `min_thresh 5e-3`) + matching MASt3R |
| ¿iPhone? | No: CUDA, ~10+ GB VRAM en entrenamiento, varios GB en inferencia; la capa DBA no tiene port a Metal. | No en tiempo real: el backbone ViT-L es inviable a 15+ Hz en ANE; posible offline a baja resolución (lento, **[NV]**). |
| Ideas portables | Pesos de confianza por píxel aprendidos para el BA (análogo: confianza LiDAR ARKit). Aristas por proximidad + "frame distance" para elegir pares. | **Recuperación de imágenes con descriptor global + IVF** para proponer candidatos de cierre entre jornadas; Sim(3) para unir mapas sin escala. |

Recomendación para el iPhone: no hace falta SLAM aprendido porque ARKit ya da VIO excelente y el LiDAR da geometría métrica. Lo útil aprendido es (a) **descriptor global** pequeño (p. ej. tipo NetVLAD/MixVPR/DINOv2-small cuantizado en Core ML **[NV: rendimiento en ANE no medido]**) para proponer pares sección↔sección entre jornadas, y (b) **matcher ligero** (XFeat / LightGlue, ya clonados en `ext/`) para semilla de pose 6-DoF con profundidad LiDAR (PnP + RANSAC) cuando no hay relocalización ARWorldMap. Ambos alimentan el ICP R3, nunca sustituyen la verificación geométrica.

---

## 6. Lecciones para ESCANER-3D — arquitectura de secciones y jornadas

### 6.1 Jerarquía de datos

```
Proyecto
 ├─ sistema de coordenadas (local / proyectado, T_geo, lista de GCP)
 ├─ grafo.bin              (nodos = secciones, aristas tipadas, estado de switches)
 └─ jornadas/<J>/
     ├─ worldmap.arexperience   (ARWorldMap serializado, para relocalizar la siguiente jornada)
     └─ secciones/<S>/
         ├─ meta.json      (T_s inicial ARKit, T_s optimizada, AABB, nº bloques, jornada, vecinas)
         ├─ tsdf.blk       (bloques 8³ compactos, orden Morton, LZ4, en MARCO LOCAL de la sección)
         ├─ keyframes.bin  (por KF: pose local, intrínsecos, depth f16 256×192, conf u8, JPEG 960×720, timestamp)
         ├─ surf.pts       (puntos de superficie + normales para ICP, 2 resoluciones)
         └─ mesh.ply       (caché, regenerable)
```

Coste estimado por keyframe: depth f16 ≈ 98 KB + conf 49 KB + JPEG ≈ 100-150 KB ≈ **0,3 MB**; 1 KF cada ~10 cm / 10° (como `RGBD/LinearUpdate` 0,05 del app RTAB-Map) ⇒ una sala ≈ 300-600 KF ≈ 100-200 MB en disco. Aceptable; RTAB-Map hace lo mismo en SQLite.

### 6.2 Fronteras de sección (cuándo cortar)

Cortar y abrir sección nueva cuando se cumpla **cualquiera**:
1. **Presupuesto de memoria**: nº de bloques activos > N_max (p. ej. 40 k bloques × 4 KiB = 160 MB con vóxel compacto).
2. **Extensión espacial**: AABB > p. ej. 6×6×4 m o recorrido > 15-20 m (limita la deriva intra-sección, ~1-2 % ⇒ < 20-40 cm antes de corregir **[NV]**).
3. **Tracking**: ARKit entra en `limited(.relocalizing)` / `notAvailable`, o se detecta un **salto** (filtro de aceleración de `CameraMobile::poseReceived`) ⇒ cerrar sección; la siguiente se une por ICP, no por odometría.
4. **Acción del usuario** ("Nueva sección", "Nueva habitación") y **fin de jornada**.
5. Opcional: puerta/cambio de habitación detectado por caída brusca de solape de frustum.

**Solape**: al abrir una sección nueva, reintegrar en ella los últimos K keyframes (≈1-2 m de recorrido) de la anterior. Así cada par consecutivo comparte una zona común garantizada para ICP (objetivo: ≥ 30 % de los puntos de la sección menor con correspondencia).

### 6.3 Poses de ARKit

- Cada sección tiene un **ARAnchor** creado al abrirla; las poses de keyframe se guardan relativas a ese anclaje. ARKit corrige la pose de los anclajes con su propio mapa a lo largo de la sesión **[NV: comportamiento documentado por Apple, no verificado aquí]**: leer `T_anchor` actualizado al cerrar la sección y usarlo como `Z_ab` de odometría.
- Filtro de saltos estilo RTAB-Map: si la aceleración aparente > umbral, marcar el frame como "salto", no integrarlo y forzar corte de sección.
- Covarianza ARKit: más confianza en roll/pitch que en yaw y traslación (RTAB-Map ×0.01 para roll/pitch).
- Jornada nueva: cargar `ARWorldMap` de la anterior en `initialWorldMap`; si relocaliza, la pose del anclaje de la última sección da la arista inter-jornada (refinada por ICP). Si no relocaliza en X s, continuar con origen propio y unir después por recuperación de imagen + PnP/FGR (R7, §5).

### 6.4 Registro y cierres de bucle

1. Al **cerrar** cada sección: extraer `surf.pts`; ICP R3 contra la sección anterior usando `Z_ab` ARKit como semilla ⇒ arista ICP.
2. **Búsqueda de cierres por proximidad** (equivalente a `Rtabmap::detectMoreLoopClosures`): secciones cuyo AABB, en el grafo optimizado actual, se solape con la nueva (y de otras jornadas) ⇒ candidatos; ICP multi-resolución; aceptar si fitness, RMSE y coherencia con la predicción pasan (R5).
3. Iterar (como `LoopClosureLocalSearch` con `iterations`): re-optimizar, reconsultar candidatos con las nuevas poses, hasta que no haya cierres nuevos.
4. Robustez: aristas ICP/relocalización en GNC-TLS (o switchable); rechazo final a 3σ.
5. **Soldadura local** (ORB-SLAM3 `MergeLocal`): cuando se une una jornada, antes de la optimización global, refinar por ICP conjunto las 2-3 secciones de la zona de unión.

### 6.5 GCP (puntos de control) — como un levantamiento con dron

- **Captura**: (a) marcadores impresos AprilTag (librería `apriltag` en C, ya clonada en `ext/`; ARKit/Vision no detectan AprilTag de forma nativa **[NV]**) con centro medido por la profundidad LiDAR; (b) dianas de topografía tocadas por el usuario en la imagen (raycast al TSDF/malla) con su coordenada introducida; (c) GPS del iPhone sólo como prior débil (σ ≥ 3-5 m), como `kPosePrior` en RTAB-Map.
- **Modelo**: factor punto `T_geo·T_s·p_s − X_gcp` (§4.2) con Huber; marcador con orientación conocida ⇒ factor de pose completa (como `Marker/Priors`).
- **Coordenadas**: trabajar en un marco local ENU/proyectado en doble precisión y aplicar el offset grande sólo al exportar (PROJ ya en `ext/` para transformar a UTM/EPSG local) — evita perder precisión en f32.
- **Informe de calidad**: residuos por GCP (como en fotogrametría con dron): RMSE XY/Z y puntos de control de verificación (checkpoints) que no entran en la optimización.

### 6.6 Reintegración tras optimizar y memoria acotada

| Corrección | Qué se hace | Coste |
|---|---|---|
| Entre secciones (lo habitual) | Sólo cambia `T_s`; el TSDF local no se toca | 0 |
| Dentro de una sección (deriva intra-sección > tolerancia, o tras optimizar a nivel keyframe) | Reintegrar los keyframes de esa sección con poses corregidas en un TSDF nuevo (sección pequeña ⇒ segundos) | O(KF de la sección) |
| Exportación global | Por **teselas** del mundo (p. ej. 4×4 m): para cada tesela, cargar las secciones que la tocan, remuestrear sus bloques al marco mundo (`voxblox::transformLayer`, trilineal) y fusionar por peso (`mergeLayerAintoLayerB`), mallar, escribir y liberar. Alternativa más precisa: reintegrar keyframes de las secciones implicadas directamente en el TSDF de la tesela | Memoria = O(tesela) |
| Costuras | Regla de propiedad por bloque mundo: el bloque pertenece a la sección con mayor peso acumulado (o fusión ponderada en el solape); Surface Nets por tesela con 1 bloque de margen | — |

Memoria en vivo (WM/LTM de RTAB-Map): **sección activa** (lectura/escritura) + **vecinas inmediatas** (sólo lectura, para render y cierres) en RAM; el resto en disco. Desalojo por distancia al usuario + antigüedad. El render de las secciones lejanas usa su `mesh.ply` decimado.

### 6.7 Plan priorizado

| Prio | Tarea | Módulo Rust | Depende de | Estimación |
|---|---|---|---|---|
| P0 | Corregir sesgo de color (T1) + caída de peso (T3) + stride de reserva (T4) | `tsdf.rs` | — | 1 día |
| P0 | Vóxel compacto 8 B (T2) | `tsdf.rs`, `surface_nets.rs` | — | 1-2 días |
| P0 | Almacén de keyframes (formato binario + escritura asíncrona) | `keyframes.rs`, `ffi.rs` | — | 2-3 días |
| P1 | `Section` (TSDF en marco local + meta + persistencia de bloques LZ4) y reglas de corte §6.2 | `section.rs`, `block_store.rs` | P0 | 4-5 días |
| P1 | Puntos de superficie + ICP punto-a-plano/simétrico robusto, multi-resolución, información y degeneración (R1-R5) | `registration/icp.rs` | P1 | 5-6 días |
| P1 | Grafo de poses SE(3) LM disperso con odometría, ICP, gravedad, prior; rechazo 3σ | `graph/` | — | 5-7 días |
| P2 | Robustez GNC-TLS o switchable para cierres + búsqueda iterativa de cierres por solape | `graph/robust.rs`, `loops.rs` | P1 | 3-4 días |
| P2 | GCP: factor punto, inicialización Umeyama, `T_geo`, informe de residuos, exportación georreferenciada | `graph/gcp.rs`, `georef.rs` | P1 | 3-4 días |
| P2 | Exportación por teselas con remuestreo/fusión de secciones y costuras | `export_tiles.rs` | P1 | 4-5 días |
| P2 | Mallado incremental por bloques sucios (T5/T8) | `surface_nets.rs` | P0 | 2-3 días |
| P3 | Multi-jornada: ARWorldMap + filtro de saltos + soldadura local (lado Swift + aristas) | Swift + `graph/` | P1-P2 | 3-4 días |
| P3 | ICP coloreado (R6) | `registration/colored.rs` | P1 | 2 días |
| P3 | Global sin semilla: FPFH + FGR (R7) y/o recuperación de imagen + XFeat/LightGlue (Core ML) + PnP | `registration/global.rs` | P1 | 5-8 días |
| P3 | Kernel de integración en Metal | `metal/` | P0 | 5+ días |

Ruta crítica para "edificio por secciones con deriva corregida y GCP": P0 → Section → ICP → grafo → GCP → exportación por teselas ≈ **5-6 semanas-persona**.

---

## 7. Qué no se pudo verificar

- No se compiló ni ejecutó nada: los valores de rendimiento (ms, MB) son estimaciones de cálculo, no mediciones.
- Comportamiento de actualización de `ARAnchor` y de relocalización con `ARWorldMap` (documentación de Apple, no código).
- Rendimiento en ANE de descriptores globales / matchers aprendidos.
- Crates de Rust para grafos de factores (`factrs`, `tiny-solver`) y `faer` sparse: nombrados, no revisados.
- En ORB-SLAM3, DROID-SLAM y MASt3R-SLAM sólo se revisaron las funciones citadas (back-end/cierres), no el front-end completo.
- Open3D se clonó con checkout parcial (`pipelines`, `t/pipelines`, `t/geometry`); la parte CUDA/SYCL no se revisó.
