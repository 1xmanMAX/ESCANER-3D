# 06 · Fotogrametría, matching y herramientas topográficas

> Estudio de código abierto para el módulo de **georreferenciación con puntos de control (GCP)**, exportaciones para topógrafos y el modo **solo-fotos (SfM/MVS)** de ESCANER-3D.
> Todos los repositorios se clonaron con `--depth 1` en `scratchpad/ext/` (diciembre 2026) y se **leyeron sin compilar ni ejecutar**. Las rutas son relativas a la raíz de cada repo.
> Leyenda: ✅ verificado leyendo el código · ⚠️ no verificado en este análisis (memoria/literatura, hay que confirmarlo).

| Repo | Qué estudiamos | Licencia (orientativa) |
|---|---|---|
| OpenDroneMap/ODM | Formato GCP, offsets UTM, exportación LAS, DEM | AGPL-3 |
| mapillary/OpenSfM | GCP dentro del bundle adjustment, alineación, estadísticas | BSD-2 |
| colmap/colmap | SfM incremental y global, `model_aligner`, PatchMatch MVS | BSD-3 |
| colmap/glomap | SfM global (ya **deprecado**, integrado en COLMAP) | BSD-3 |
| cdcseacave/openMVS | Densify, malla, refinamiento, texturizado (**tiene backend Metal**) | AGPL-3 |
| PDAL/PDAL | Escritor LAS (escala/offset/WKT), SMRF, CSF | BSD |
| OSGeo/PROJ | ENU topocéntrico, UTM exacto, rejillas de geoide | MIT |
| mkazhdan/PoissonRecon | Screened Poisson | MIT |
| AprilRobotics/apriltag | Detección de marcadores, refinamiento de bordes | BSD-2 |
| opencv (objdetect/aruco) | ArUco, refinamiento de esquinas | Apache-2 |
| cvg/LightGlue, verlab/accelerated_features (XFeat), Parskatt/RoMa | Matchers aprendidos | Apache-2 / Apache-2 / MIT |

---

## 1. Flujo GCP extremo a extremo

### 1.1 ODM (capa de orquestación) ✅

**Formato `gcp_list.txt`** (`opendm/config.py` ayuda de `--gcp`, parser en `opendm/gcp.py::GCPFile.read/parse_entry`):

```
EPSG:32630                      <- 1ª línea: SRS ("WGS84 UTM 30N", "+proj=...", "EPSG:xxxx")
geo_x geo_y geo_z im_x im_y image_name [gcp_name] [extra...]
```

- Una línea **por observación** (punto × imagen). Las coordenadas 3D se repiten en cada línea; el GCP se identifica por la tupla `(x,y,z)` (`coords_key`) — no por nombre.
- `im_x im_y` en **píxeles** de la imagen original (hay `make_resized_copy` si se redimensiona).
- `GCPFile.check_entries()` avisa si un GCP tiene < 3 imágenes o si hay < 3 GCP ("for best results use at least 5"), pero **procesa igualmente**.
- `ODM_Reconstruction.georeference_with_gcp()` (`opendm/types.py`): convierte el fichero a UTM (`create_utm_copy`, vía pyproj) porque "el resto del pipeline no maneja bien otros SRS"; calcula el **offset RTC** = media de E y N **redondeada a entero** y lo guarda en `odm_georeferencing/coords.txt` (`WGS84 UTM 30N\n<x_off> <y_off>`). La Z no tiene offset.
- `opendm/osfm.py::setup()` escribe la config de OpenSfM: `bundle_use_gcp: yes`, `bundle_use_gps: no` (salvo `--force-gps`, que activa `bundle_compensate_gps_bias`), `align_method: auto`; copia el fichero a `gcp_list.txt` y escribe `reference_lla.json` en el punto del offset UTM (altitud 0).
- Tras la reconstrucción: `export_geocoords --reconstruction --proj ... --offset-x --offset-y` (`stages/run_opensfm.py`).
- **No hay concepto de checkpoints** en ODM/OpenSfM (grep de `checkpoint|check_point` sin resultados útiles). Todo GCP con coordenadas es de control. El informe (`stages/odm_report.py`, sección "GPS/GCP Errors Details") muestra errores de los propios GCP usados en el ajuste → **optimista**.

### 1.2 OpenSfM (donde ocurre la matemática) ✅

| Paso | Archivo / función | Detalle |
|---|---|---|
| Lectura | `opensfm/io.py::read_gcp_list`, `_read_gcp_list_lines`, `_parse_projection` | Convierte (E,N) → (lat,lon) con pyproj; Z NaN ⇒ `has_altitude=False`. Píxeles → **coordenadas normalizadas** (`features.normalized_image_coordinates`, divididas por max(w,h)). Formato alternativo JSON `ground_control_points.json` (`read_ground_control_points`: `id`, `position{latitude,longitude,altitude}`, `observations[{shot_id, projection}]`). |
| Marco local | `opensfm/geo.py` (`ecef_from_lla`, `ecef_from_topocentric_transform`, `topocentric_from_lla`) | Todo el SfM vive en un **ENU topocéntrico** (WGS84 → ECEF → ENU) en torno a `reference_lla`. |
| Alineación inicial | `opensfm/align.py::align_reconstruction` → `compute_reconstruction_similarity` | Métodos: `naive` (`compute_naive_similarity`: Umeyama/`superimposition_matrix` 3D-3D con escala; 1 punto ⇒ solo traslación; 2 puntos ⇒ rotación indeterminada, duplica el 2º), `orientation_prior` (`compute_orientation_prior_similarity`: estima plano del suelo, horizontaliza, luego **similitud 2D (4 parámetros) + desplazamiento vertical** = media de Z). `auto` elige con `detect_alignment_constraints`. |
| Triangulación GCP | `opensfm/multiview.py::triangulate_gcp` | Punto medio de rayos (`triangulate_bearings_midpoint`), umbral reproyección 0.02, ángulo mínimo 1°. |
| Bundle | `opensfm/src/sfm/src/ba_helpers.cc::BAHelpers::AddGCPToBundle` | Cada GCP se añade como **punto 3D libre** `gcp-<id>` con: (a) **prior de posición** `AddPointPrior(ENU(lla), std/global_weight)`; (b) **observaciones de proyección** `AddPointProjectionObservation(shot, gcp, proj, 0.001/global_weight)`. |
| Pesos | `opensfm/config.py` | `gcp_horizontal_sd = 0.01 m`, `gcp_vertical_sd = 0.1 m`, `gcp_global_weight = 0.01`. `global_weight = 0.01 · (#rigs + #proyecciones + #movimientos relativos) / #términos_GCP` → los GCP pesan en conjunto ≈1 % del problema, **independientemente de cuántos haya**. σ de observación = 0.001 en coords normalizadas (≈4 px en una imagen de 4032 px) antes de dividir por el peso global. |
| Estadísticas | `opensfm/stats.py::gcp_errors`, `_gps_gcp_errors_stats` | Para cada GCP con LLA: triangula con la reconstrucción final y resta ENU esperado. Devuelve `mean{x,y,z}`, `std{x,y,z}`, `error{x,y,z}` = **RMSE por eje**, `average_error` = media de la norma 3D. |
| Herramienta GUI | `annotation_gui_gcp/run_ba.py` | Fusión de reconstrucciones con GCP, `compute_gcp_std` (RMS de reproyección), `get_number_of_wrong_annotations_per_gcp` (detección de anotaciones erróneas por umbral), error planar ignorando altitud. ⚠️ En `gcp_geopositional_error` la línea `expected = reconstruction.reference.to_lla(*gcp.lla_vec)` parece usar `to_lla` donde debería ir `to_topocentric` (posible bug; no verificado ejecutando). |

**Lecciones clave de OpenSfM:**
1. GCP = **restricción blanda** (prior + reproyecciones), no fijación rígida post-hoc. Eso permite corregir **deriva no rígida**, que una similitud de 7 parámetros no puede.
2. El peso global relativo evita que pocos GCP dominen o se pierdan, pero hace que las σ "en metros" no sean σ reales. **Nosotros: usar σ reales del levantamiento** (RTK/estación total) y que el peso salga de la estadística, con pérdida robusta.
3. El fallback de 4 parámetros con plano horizontal es exactamente nuestro caso ARKit (gravedad conocida).

### 1.3 COLMAP ✅

- **COLMAP no tiene GCP con observaciones de píxel en el BA** (grep de `control point|ground_control|gcp` en `src/` y `pycolmap/`: sin resultados). Lo que sí tiene:
  - **Priors de pose** (GPS en centros de cámara): `estimators/bundle_adjustment.h::BundleAdjustmentPosePriorOptions` (`use_position`, `position_stddev` por eje E/N/U, covarianza por prior, `position_alignment_ransac`) + `AlignReconstructionToPosePriors`.
  - **`model_aligner`** (`exe/model.cc::RunModelAligner`): `alignment_type ∈ {plane, ecef, enu, enu-plane, enu-plane-unscaled, custom}`, `ref_is_gps`, `min_common_images ≥ 3`, `alignment_max_error` (umbral RANSAC). Llama a `estimators/alignment.cc::AlignReconstructionToLocations` → `EstimateSim3dRobust` (Umeyama + LO-RANSAC, `estimators/solvers/similarity_transform.h`, también `EstimateRigid3d[Robust]` sin escala). Informa solo **error medio y mediano** de centros de cámara.
  - `geometry/gps.h::GPSTransform`: `EllipsoidToECEF`, `ECEFToENU`, `EllipsoidToUTM`/`UTMToEllipsoid` (implementación propia, sin PROJ).
  - `AlignToENUPlane(..., unscaled)`: tras alinear en ECEF, pasa a un plano ENU local (lo mismo que haremos).
- Para GCP reales en COLMAP la comunidad usa herramientas externas; ⚠️ no verificado cuáles.

### 1.4 Similitud vs rígida vs 4 parámetros

| Transformación | Parámetros | Cuándo | Referencia en código |
|---|---|---|---|
| Rígida (Rigid3d) | 6 (R,t) | Escala ya métrica y fiable (LiDAR) y destino en un marco **no** proyectado (ENU local) | `EstimateRigid3d` (COLMAP) |
| Similitud (Sim3d, Helmert 7p) | 7 (s,R,t) | SfM solo-fotos (escala libre) o destino en rejilla UTM (la escala absorbe el factor de escala combinado) | `EstimateSim3dRobust`, `compute_naive_similarity` |
| 4 parámetros (yaw + t) | 4 (+1 escala opcional) | Marco ya alineado con gravedad (ARKit `.gravity`), pocos GCP, geometría pobre (casi colineal) | `compute_orientation_prior_similarity` (2D + vertical) |

---

## 2. Sistemas de coordenadas y precisión numérica

### 2.1 Cadena correcta

```
ARKit mundo (Y arriba, m, f32)  →  [transformación estimada, f64]  →  ENU local (lat0,lon0,h0)
ENU ⇄ ECEF ⇄ geodésicas (φ,λ,h elipsoidal)  ⇄  proyección (UTM/TM nacional, E,N)
h elipsoidal ⇄ H ortométrica: H = h − N(φ,λ)   (N = ondulación del geoide, rejilla)
```

- **PROJ** ✅: `src/conversions/topocentric.cpp` implementa ENU (`+proj=topocentric` con `X_0/Y_0/Z_0` o `lon_0/lat_0/h_0`, mutuamente excluyentes); `src/conversions/cart.cpp` geodésicas⇄ECEF; `src/projections/tmerc.cpp` tiene dos algoritmos: Evenden/Snyder ("approx", rápido) y **Poder/Engsager ("exact")** — para topografía usar siempre el exacto (es el que PROJ usa por defecto para UTM, ⚠️ confirmar flag `+approx`); `src/transformations/vgridshift.cpp` aplica rejillas de geoide; `helmert.cpp` 7/15 parámetros entre datums.
- **OpenSfM `actions/export_geocoords.py::_get_transformation`** ✅ **linealiza** ENU→UTM con diferencias finitas de 1 m en el origen (matriz afín 4×4). Captura convergencia de meridianos y factor de escala en el origen, pero ignora su variación y la **curvatura terrestre** (caída ≈ d²/2R: 5 mm a 250 m, 2 cm a 500 m, 8 cm a 1 km). Para edificios/obra pequeña es aceptable; para exportar mejor transformar **punto a punto**.
- **Factor de escala combinado** (rejilla × elevación): una distancia LiDAR (terreno) ≠ distancia UTM (rejilla). En UTM k₀ = 0.9996 en el meridiano central y ≈1.0004 en el borde de zona; el factor de elevación ≈ 1 − H/R (−157 ppm a 1000 m). En 100 m eso son hasta ±4 cm. ⇒ Con transformación rígida/4p **hay que** resolver en ENU y proyectar después, o aplicar k explícito; con 7p directo a rejilla, la escala lo absorbe (válido mientras k sea ~constante en el sitio, < ~1 km).
- **Alturas**: ODM/OpenSfM tratan la Z del GCP como "altitude" sin distinguir elipsoidal/ortométrica (✅ en `_read_gcp_list_lines` va directo a `lla.altitude`). Si GCP en H ortométrica y fotos con h elipsoidal (GPS) se mezclan, aparecen sesgos verticales de decenas de metros. ODM no lo resuelve; lo deja al usuario.
- **Vertical ARKit vs normal al elipsoide**: difieren en la desviación de la vertical (típicamente < 10″, ⚠️ hasta decenas de ″ en montaña) → ~0.5 cm/100 m. Despreciable salvo sitios grandes; si los residuos muestran inclinación sistemática, pasar de 4p a 7p.

### 2.2 float vs double — números concretos

ULP de f32 (24 bits de mantisa) en coordenadas típicas:

| Valor | Rango 2^k | ULP f32 |
|---|---|---|
| 50 m (local ARKit) | 2^5 | 3.8 µm |
| 500 000 m (Este UTM) | 2^18 | **3.1 cm** |
| 4 500 000 m (Norte UTM, España) | 2^22 | **50 cm** |

⇒ **Nunca** almacenar coordenadas proyectadas en f32 (nuestro `core/src/pointcloud.rs` usa `f32`, correcto para local, inaceptable para UTM). Las GPU Metal **no tienen `double`** ⇒ la georreferenciación se hace en CPU (Rust `f64`), y la GPU siempre trabaja en coordenadas locales.

### 2.3 Cómo lo resuelven ODM / PDAL / LAS ✅

- ODM trabaja en **coordenadas locales + offset entero** (`coords.txt`) durante todo el pipeline (patrón "RTC", relative-to-center). Al exportar (`stages/odm_georeferencing.py`):
  `pdal translate ... filters.transformation.matrix="1 0 0 x_off 0 1 0 y_off ..."` + `writers.las.offset_x=x_off`, `offset_y=y_off`, `offset_z=0`, `scale = min(potencia10(spacing)/10, 0.001)` (milímetro por defecto), `a_srs=<proj4>` (comentario del propio código: "this should maybe be WKT"). Además incrusta los GCP como VLR (GeoJSON zip).
- El OBJ texturizado se transforma con `transform_obj(..., geo_offset)` y el offset se guarda aparte.
- **PDAL `io/LasWriter.cpp`** ✅: `scale_x/y/z` (por defecto 0.01), `offset_x/y/z`, ambos admiten `auto` (`pdal/Scaling.cpp::setAutoXForm` usa min/max del conjunto; en modo streaming el offset auto = primer punto y la escala auto = 1.0 ¡cuidado!). `minor_version`, `dataformat_id`, `global_encoding`, `enhanced_srs_vlrs` (escribe WKT2 y PROJJSON en VLRs propios de PDAL); **LAS 1.4 exige WKT1** en la VLR OGC (`getWKT1()`).
- LAS guarda `X_int = round((X − offset)/scale)` en **int32**: con escala 0.001 el rango es ±2147 km alrededor del offset → sobra. La precisión efectiva es la escala (1 mm) — elegir 0.001 m (o 0.0001 para objetos pequeños).

---

## 3. Reconstrucción densa, malla y textura

### 3.1 SfM

| Sistema | Esquema | Puntos fuertes | Archivos |
|---|---|---|---|
| COLMAP incremental | Par inicial → registro PnP → triangulación → BA local/global | Robusto, preciso, lento O(n²–n³) | `sfm/incremental_mapper*.cc`, `controllers/incremental_pipeline.cc` |
| COLMAP global (ex-GLOMAP) | View-graph calibration → poses relativas → **promediado de rotaciones** (admite **priors de gravedad**, L1-IRLS) → tracks → **posicionamiento global** cámaras+puntos (`GlobalPositionerOptions`: init aleatoria, escalas por observación) → BA → retriangulación | 1–2 órdenes más rápido, calidad similar | `estimators/rotation_averaging*.cc`, `estimators/global_positioning.cc`, `estimators/gravity_refinement.cc`, `sfm/global_mapper.cc` (y `glomap/controllers/global_mapper.h`, ya deprecado) |
| OpenSfM | Incremental + GCP/GPS en BA | Integración geo nativa | `opensfm/reconstruction.py` |

Para iPhone: ARKit ya da poses y gravedad ⇒ nuestro "SfM" es en realidad **refinamiento** (BA con poses iniciales ARKit + gravedad + LiDAR); el promediado de rotaciones con gravedad de COLMAP-global es la referencia si las poses ARKit fallan (solo-fotos importadas).

### 3.2 MVS denso

- **COLMAP PatchMatch** (`mvs/patch_match_options.h`) ✅: `window_radius=5`, `num_samples=15`, `ncc_sigma=0.6`, `geom_consistency=true` (`regularizer 0.3`, `max_cost 3`), filtros `filter_min_ncc=0.1`, `filter_geom_consistency_max_cost=1 px`. Fusión en `mvs/fusion.cc`; mallado Poisson (`poisson_meshing.cc`) o Delaunay (`delaunay_meshing.cc`). Implementación CUDA.
- **OpenMVS** ✅ — dato clave: **tiene backend Metal** para PatchMatch (`libs/MVS/PatchMatchMetal.{h,mm,metal}` ~1000 líneas de shader, kernels `InitializeScore`, `BlackPixelProcess`, `RedPixelProcess` (propagación tablero rojo/negro), `FilterPlanes`; planos `float4(normal, depth)`; y `ConfidenceMetal.metal`). Es la referencia más directa para un MVS en Metal en el iPhone. Parámetros (`libs/MVS/DepthMap.cpp`, `OPTDENSE`): `nResolutionLevel=1`, `nMaxResolution=3200`, `nMinViews=2`, `nMaxViews=12`, `nMinViewsFuse=2`, ángulos de triangulación min/ópt/máx = **3°/12°/65°**, `fDescriptorMinMagnitudeThreshold=0.02` (descarta zonas sin textura).
- **Mallado**: OpenMVS `SceneReconstruct.cpp` = **Delaunay 3D (CGAL) + graph-cut de visibilidad** (robusto a outliers de MVS, usa los rayos cámara-punto). PoissonRecon (`Src/PoissonRecon.cpp`) = screened Poisson: `depth=8` por defecto, `samplesPerNode=1.5`, `pointWeight` (screening, por defecto 2·grado), `--confidence`, `bType` (frontera), soporte doble/simple precisión en compilación; requiere normales orientadas y recorte posterior por densidad (`SurfaceTrimmer`). Para LiDAR+TSDF (lo nuestro) ya tenemos Surface Nets; Poisson es útil para cerrar huecos en objetos pequeños.
- **Refinamiento fotométrico** (`apps/RefineMesh`): `resolution-level`, `decimate`, `rigidity-elasticity-ratio=0.9`, `planar-vertex-ratio`, máscaras de imagen. Mejora detalle fino sobre una malla LiDAR (aplicable a nuestro modo LiDAR+Fotos).
- **Texturizado** (`libs/MVS/SceneTexture.cpp`, `apps/TextureMesh`): selección de vista por cara como MRF resuelto con **LBP** (suavizado Potts), `outlier-threshold=0.06`, `cost-smoothness-ratio=0.1`, `global-seam-leveling` y `local-seam-leveling` activos, `virtual-face-images` (agrupa caras coplanares).

### 3.3 Productos topográficos (ODM) ✅

- Clasificación de suelo: `opendm/dem/pdal.py::run_pdaltranslate_smrf` → **SMRF** (`PDAL filters/SMRFilter.cpp`: `cell=1.0`, `slope=0.15`, `scalar=1.25`, `threshold=0.5`, `window` máx.). Alternativa **CSF** (`filters/CSFilter.cpp`: `resolution=1.0`, `rigidness=3`, `step=0.65`, `threshold=0.5`, `hdiff=0.3`, `iterations=500`).
- DEM (`stages/odm_dem.py`, `opendm/dem/commands.py::create_dem`): `writers.gdal` con `output_type = idw` (DTM) o `max` (DSM), **radios crecientes ×√2** (`get_dem_radius_steps`) para rellenar huecos, resolución limitada por GSD (`gsd.cap_resolution`), mapa euclídeo opcional, suavizado mediana.
- Ortofoto a partir de la malla texturizada 2.5D (`stages/odm_orthophoto.py`).

### 3.4 Consideraciones de precisión
- La precisión absoluta final ≈ √(σ_GCP² + σ_modelo² + σ_marcado²). Con RTK (σ_H ≈ 1–2 cm, σ_V ≈ 2–3 cm ⚠️ valores típicos de fabricante) el GCP suele ser el término dominante en escenas pequeñas.
- MVS: la precisión de profundidad ∝ Z²/(f·B); ángulos < 3° se descartan (OpenMVS) por eso.
- Deriva ARKit: ⚠️ del orden de 1 % de la distancia recorrida según literatura/foros; en edificios grandes **una sola similitud no basta** → seccionar o BA/pose-graph con GCP (ver §6).

---

## 4. Matchers para móvil

| Matcher | Arquitectura | Entrenamiento | Coste / idoneidad móvil | Export ONNX/Core ML |
|---|---|---|---|---|
| **XFeat** (`accelerated_features/modules/xfeat.py`, `model.py::XFeatModel`) | CNN ligera; heatmap de keypoints a 1/8 con clasificación en celdas 8×8 (64 bins), descriptores **64-D**, NMS 5×5, `top_k=4096`, `detection_threshold=0.05`; modo denso semidenso (`detectAndComputeDense`, multiescala) + módulo fino de offsets | `modules/training/train.py`: MegaDepth + warps sintéticos de COCO, `n_steps=160k`, `batch_size=10`, `lr=3e-4`. Pérdidas (`losses.py`): `dual_softmax_loss` (temp 0.2), `keypoint_position_loss` (clasificación 8×8), `alike_distill_loss` (destila keypoints de ALIKE), `coordinate_classification_loss`/`fine_loss` | **Muy apto**: diseñado para CPU; convoluciones simples → Core ML/ANE sin problemas. Salida a 1/8 + refinamiento fino → localización subpíxel moderada | El README pide aún un script de export ONNX/TensorRT ("would be nice") ⇒ no oficial; la CNN es trivial de convertir con coremltools ⚠️ |
| **LighterGlue** (en XFeat, `modules/lighterglue.py`) | LightGlue reducido sobre XFeat, entrenado con glue-factory | — | ≈3× más rápido que LightGlue (README) | Mismo problema de formas dinámicas que LightGlue |
| **LightGlue** (`lightglue/lightglue.py`) | Transformer: `n_layers=9`, `descriptor_dim=256`, `num_heads=4`, self+cross attention con codificación posicional rotatoria; **parada adaptativa** (`depth_confidence=0.95`, umbral por capa `0.8+0.1·e^(−4l/L)`) y **poda de puntos** (`width_confidence=0.99`, solo si > 1024 kp en CUDA; desactivada en CPU/MPS); `filter_threshold=0.1` | glue-factory: homografías sintéticas + MegaDepth ⚠️ | Medio: O(N²) atención; con 1–2k kp viable en ANE/GPU. Extractores soportados: SuperPoint, DISK, ALIKED, SIFT, DoG-HardNet | Export requiere **formas fijas** (padding a N + máscaras) y **desactivar** early-exit/poda (control de flujo dependiente de datos). Existe el proyecto comunitario LightGlue-ONNX ⚠️ no verificado |
| **RoMa** (`romatch/models/model_zoo/__init__.py`) | Matcher **denso**: encoder grueso **DINOv2 ViT-L/14** (`coarse_res=560`) + CNN fina (VGG) y decodificador; `upsample_res=864`; regresión por anclas + refinadores en cascada | MegaDepth + ScanNet ⚠️ | **No apto** en tiempo real (ViT-L ≈300 M parámetros); útil offline en Mac/servidor para pares difíciles. Existe `tiny_roma_v1` (`romatch/models/tiny.py::TinyRoMa`, construido sobre XFeat) | ViT exportable, pero memoria/latencia prohibitivas en iPhone para alta resolución |

**Recomendación**: XFeat (+ LighterGlue o MNN con verificación geométrica) en Core ML para solo-fotos; refinamiento subpíxel posterior (p. ej. ajuste de parches/KLT en Metal) cuando se requiera precisión topográfica. SIFT en GPU como base de comparación (Vision no ofrece SIFT ⚠️).

---

## 5. Detección de marcadores y posición 3D

### 5.1 AprilTag 3 ✅
- Familia recomendada por el README: **`tagStandard41h12`** ("for the vast majority of applications"). Familias circulares (`tagCircle21h7`, `tagCircle49h12`) y `tagCustom48h12` (con hueco central → **marcadores anidados** para un rango amplio de distancias, citado para drones).
- Parámetros del detector (`apriltag.h`): `quad_decimate` (diezmado para buscar cuadriláteros; `refine_edges` compensa la pérdida), `quad_sigma` (desenfoque), `refine_edges=true`, `decode_sharpening`, `nthreads`.
- **Subpíxel**: `apriltag.c::refine_edges()` remuestrea a lo largo de la normal de cada borde en la imagen **original** (no diezmada), ajusta una recta por borde con gradientes ponderados y recalcula las esquinas como intersección de rectas. Calidad: `decision_margin`, `hamming`.
- Pose: `apriltag_pose.c::estimate_tag_pose` / `estimate_tag_pose_orthogonal_iteration` (resuelve la ambigüedad de dos mínimos). **`tagsize` se mide entre esquinas de detección** (borde blanco/negro), no el exterior.

### 5.2 OpenCV ArUco ✅ (`modules/objdetect/include/opencv2/objdetect/aruco_detector.hpp`)
- `cornerRefinementMethod`: `NONE` (por defecto), `SUBPIX` (`cornerSubPix`), `CONTOUR` (ajuste de rectas al contorno, `_refineCandidateLines`), `APRILTAG` (usa el método de AprilTag 2).
- `cornerRefinementWinSize=5`, `relativeCornerRefinmentWinSize=0.3` (ventana = min(5, 0.3·tamaño de módulo)), `cornerRefinementMaxIterations=30`, `cornerRefinementMinAccuracy=0.1`; `useAruco3Detection` (busca en imagen reducida y refina en la pirámide).
- ChArUco (`charuco_detector.cpp`): esquinas de tablero de ajedrez interpoladas → la mejor precisión subpíxel (silla de montar), útil para calibración y para dianas de GCP.

### 5.3 Precisión y tamaño de marcador (estimación propia)
Precisión de esquina típica ≈ 0.05–0.2 px en buenas condiciones ⚠️ (literatura). El **centro** (intersección de diagonales/homografía) promedia 4 esquinas. Con `capturedImage` de ARKit 1920×1440 (fx ≈ 1450–1600 px ⚠️ varía por modelo; usar `ARCamera.intrinsics`):

| Distancia | Lado mínimo recomendado (≥ 100 px de lado) | mm/px | Error lateral de centro a 0.1 px |
|---|---|---|---|
| 1 m | 7 cm | 0.65 | 0.07 mm |
| 2 m | 14 cm | 1.3 | 0.13 mm |
| 5 m | 33 cm | 3.3 | 0.33 mm |
| 10 m | 65 cm | 6.5 | 0.65 mm |

El error lateral en imagen es ínfimo; el error real lo dominan la **profundidad** (LiDAR ±1–2 cm ⚠️ y peor a > 3 m o con ángulo rasante), la **pose ARKit** y el **centrado físico** del jalón/prisma sobre la diana. Con `captureHighResolutionFrame` (iOS 16+) o formatos 4K se gana resolución ⚠️ confirmar intrínsecos.

### 5.4 Obtener la 3D del marcador con LiDAR + pose (diseño)
1. **No** muestrear la profundidad del píxel central (el `sceneDepth` es 256×192, bordes ruidosos, `confidenceMap`).
2. Por cada frame con detección: esquinas subpíxel → centro `c`. Rayo `r = R_wc · K⁻¹ [c,1]`.
3. **Plano local**: puntos LiDAR (confianza alta) dentro del cuadrilátero del marcador → plano robusto (RANSAC + mínimos cuadrados) → intersección rayo-plano = X_k. Alternativa: ray-cast contra la **TSDF fusionada** (menos ruido que el frame).
4. **Multi-vista**: triangular `c` en N frames (DLT/punto medio con ponderación, como `multiview.triangulate_gcp`, ángulo mínimo ≥ 1–3°) y fusionar con X_k en mínimos cuadrados ponderados; descartar frames con reproyección > 1 px o ángulo de incidencia > 60°.
5. Consistencia: tamaño del marcador vía PnP (IPPE) vs tamaño impreso → valida escala/LiDAR; σ final = covarianza del ajuste → entra como σ de observación del GCP.
6. Guardar siempre **las observaciones 2D** (frame, píxel), no solo el 3D: permiten re-ajustar en BA (estilo OpenSfM).

---

## 6. Lecciones para ESCANER-3D

### 6.1 Prioridades

| P | Entregable | Esfuerzo | Inspiración |
|---|---|---|---|
| **P0** | Tipos geo en `f64` + patrón *local + offset* en todo el core; nunca UTM en f32/GPU | S | ODM `coords.txt`, LAS scale/offset |
| **P0** | Módulo `geo` en Rust: WGS84⇄ECEF⇄ENU, TM/UTM exacto (Poder/Engsager o Karney), geoide por rejilla | M | PROJ `topocentric.cpp`, `tmerc.cpp`, `vgridshift.cpp`; COLMAP `gps.h` |
| **P0** | Solver de transformación: 4p (yaw+t, ±escala) y 7p (Helmert/Umeyama ponderado) + RANSAC/LOO + robusto | S | COLMAP `EstimateSim3dRobust`, OpenSfM `align.py` |
| **P0** | Informe de residuos con **control vs checkpoints** | S | OpenSfM `stats.py` (y lo que les falta) |
| **P0** | Exportador LAS 1.4 (PDRF 7, escala 0.001, offset, WKT1 compuesto) + CSV de puntos + JSON de informe | M | PDAL `LasWriter.cpp`, ODM `odm_georeferencing.py` |
| **P1** | Captura de GCP: AprilTag en `capturedImage` + 3D LiDAR/multivista (§5.4); toque manual como alternativa | M | apriltag `refine_edges` |
| **P1** | Ajuste no rígido: pose-graph/BA con GCP como priors (σ reales) → corrige deriva ARKit en edificios | L | OpenSfM `AddGCPToBundle`; COLMAP pose priors |
| **P1** | Seccionado: transformación por sección + puntos de enlace entre secciones | M | ODM split-merge (`stages/splitmerge.py`) |
| **P2** | DTM/DSM GeoTIFF (SMRF/CSF + IDW/max con radios ×√2) | M | ODM `dem/commands.py`, PDAL SMRF/CSF |
| **P2** | Modo solo-fotos con GCP (ver §6.8) | L | OpenSfM, COLMAP, OpenMVS Metal |

### 6.2 Modelo de datos (Rust, serializable a JSON)

```rust
pub struct Crs { horizontal_epsg: u32, vertical_epsg: Option<u32>, wkt1: String,
                 geoid_model: Option<String> }           // p. ej. 25830 + 5782 (EGM08-REDNAP) ⚠️
pub enum GcpRole { Control, Check, Disabled }
pub struct Gcp {
    id: String, role: GcpRole,
    target: [f64; 3],            // E, N, H en el Crs del proyecto
    sigma: [f64; 3],             // σE, σN, σH del levantamiento (m)
    source: String,              // "RTK", "estación total", "manual"
    observations: Vec<GcpObservation>,
    local: Option<[f64; 3]>,     // posición estimada en el marco ARKit (f64)
    local_cov: Option<[[f64; 3]; 3]>,
}
pub struct GcpObservation { frame_id: u64, pixel: [f64; 2], marker_id: Option<u32>,
                            method: ObsMethod /* AprilTag | Tap | ImageAnchor */, depth_m: Option<f32> }
pub struct GeoRef { crs: Crs, enu_origin_llh: [f64; 3], model: TransformModel,
                    params: Sim3d /* f64 */, offset: [f64; 3], report: ResidualReport }
pub enum TransformModel { FourParam { scale: bool }, Helmert7, PerSection(Vec<SectionTransform>) }
```

El fichero de proyecto debe poder **importar/exportar el `gcp_list.txt` de ODM** y el `ground_control_points.json` de OpenSfM (interoperabilidad gratis con ODM/WebODM).

### 6.3 Captura de GCP en el iPhone

| Método | Precisión esperada | Uso |
|---|---|---|
| **AprilTag `tagStandard41h12`** impreso con cruz central (el topógrafo mide la cruz con RTK/estación) + detección propia (port de AprilTag 3 en Rust/Metal, o OpenCV) | sub-cm (dominado por LiDAR/pose) | **Recomendado** |
| Toque manual en pantalla + lupa + refinamiento subpíxel de esquina/cruz (cornerSubPix-like) en ≥ 3 frames | 1–3 cm | Dianas existentes (pintadas, clavos) |
| ARKit `ARReferenceImage` (`ARImageAnchor`) | ⚠️ cm–varios cm, pose filtrada por ARKit | Solo detección/ID rápida; luego refinar con nuestro detector |
| Vision `VNDetectBarcodesRequest` (QR/Aztec) | ⚠️ esquinas sin garantía subpíxel | ID de la diana; no para coordenadas |
| `ARGeoAnchor`/CoreLocation | metros | Solo pre-posicionar/elegir zona UTM; nunca como control |

UX: al detectar un marcador, mostrar contador de vistas (objetivo ≥ 5 vistas, ángulos variados), σ estimada en vivo y semáforo. Opcional: receptor GNSS RTK externo por Bluetooth (NMEA) para medir GCP desde la app ⚠️ (ExternalAccessory/MFi o BLE, a investigar).

### 6.4 Solver

1. Convertir cada GCP de (E,N,H) del CRS → (φ,λ,h) [inversa TM + `h = H + N_geoide`] → ECEF → **ENU** con origen en el centroide de los GCP (f64).
2. **Modelo por defecto: 4p** (rotación alrededor de la vertical + traslación 3D; escala fija a 1 porque LiDAR es métrico), resuelto en forma cerrada (Procrustes 2D ponderado en planta + media ponderada en altura) → exactamente `compute_orientation_prior_similarity` pero en un ENU real. Opción **5p** (+escala) para detectar error de escala del LiDAR/ARKit.
3. **7p Helmert** (Umeyama ponderado, σ por eje) cuando haya ≥ 4 GCP bien distribuidos y los residuos 4p muestren inclinación; reportar los ángulos de inclinación estimados (si > ~0.05° algo va mal en la captura).
4. Robustez: RANSAC (mínimo 2 puntos en 4p, 3 en 7p) + Huber; **leave-one-out** obligatorio por GCP (residuo cuando ese punto no participa) → detecta errores groseros con pocos puntos. Mínimos: 4p ≥ 2 GCP (recomendado ≥ 4), 7p ≥ 3 no colineales (recomendado ≥ 5) + **≥ 3 checkpoints**.
5. Escaneos grandes: (a) transformación por sección con GCP compartidos, o mejor (b) pose-graph de keyframes ARKit + GCP como priors con σ reales (+ cierres de bucle ICP) → después re-fusionar TSDF. Es el equivalente "LiDAR" del BA con GCP de OpenSfM.
6. Salida: transformación local→ENU (f64) + offset; export transforma **punto a punto** ENU→ECEF→geodésicas→TM, H = h − N (no linealizar como `export_geocoords`, salvo vista previa).

### 6.5 Informe de residuos (lo que ODM/OpenSfM no dan)

Por punto: id, rol, ΔE, ΔN, ΔH, Δ2D, Δ3D, residuo LOO, nº de vistas, σ_local, flag de outlier (|Δ| > 3σ).
Agregados **separados para control y checkpoints**: media (sesgo) y desviación por eje (como `stats.py`), **RMSE_E, RMSE_N, RMSE_H, RMSE_2D = √(RMSE_E²+RMSE_N²), RMSE_3D**, máximo. Precisión al 95 %: vertical = 1.96·RMSE_H; horizontal = 1.7308·RMSE_2D (fórmula ASPRS 2014/NSSDA cuando RMSE_E≈RMSE_N) ⚠️ la edición ASPRS 2023 cambió la forma de reportar — confirmar antes de etiquetar el informe como "conforme ASPRS". Incluir: CRS (EPSG + WKT), modelo de geoide, modelo de transformación y parámetros (escala en ppm, rotaciones), factor de escala combinado medio, fecha, dispositivo, versión de app. Formatos: PDF/HTML + JSON + CSV.

### 6.6 Exportaciones

- **LAS/LAZ 1.4**, PDRF 7 (XYZ+RGB+GPS time) o 6; `scale = 0.001` (0.0001 para objetos pequeños), `offset` = mínimo redondeado a múltiplo de 1000 m (como ODM, entero); bit WKT en `global_encoding`; VLR OGC WKT1 con CRS **compuesto** (horizontal+vertical); clasificación ASPRS (2 = suelo si hay SMRF/CSF). Implementar el escritor en Rust (formato sencillo; LAZ con crate `laz`/`las` ⚠️ verificar licencia/estado para iOS).
- **CSV/TXT de GCP** en formato ODM y estilo "P,N,E,Z,código" para software topográfico.
- PLY/OBJ/E57 en **local + offset** con sidecar `.json`/`.prj` (como ODM con `transform_obj`); los visores en f32 no aguantan UTM.
- GeoTIFF (DTM/DSM/ortho) en P2.

### 6.7 CRS en iOS sin PROJ completo

Apple no ofrece transformaciones de CRS (ni Core Location ni MapKit hacen UTM/EPSG) ⚠️. Opciones:
1. **Implementación propia en Rust (recomendada para P0)**: elipsoides (WGS84, GRS80), TM con series de Krüger orden 6 o Poder/Engsager (precisión sub-mm en la zona), ENU/ECEF, tabla pequeña de EPSG soportados (UTM WGS84 326xx/327xx, ETRS89 258xx, SIRGAS, etc.) generada offline desde `proj.db` con su WKT1, y lectura de rejillas de geoide GeoTIFF/GTX con interpolación bilineal (como `vgridshift`). Validar contra `cct`/`cs2cs` de PROJ con tests de oro (≤ 0.1 mm).
2. Compilar **PROJ** (C++, MIT) para iOS con su `proj.db` (SQLite, ~9 MB ⚠️) si necesitamos CRS arbitrarios y transformaciones de datum con rejillas (NTv2).
3. Crates puros Rust (`proj4rs`, `geographiclib-rs`) ⚠️ no auditados aquí.
Transformaciones entre datums (WGS84↔ETRS89↔ITRF) son de orden métrico/decimétrico: **no aplicarlas implícitamente**; los GCP definen el datum del proyecto.

### 6.8 Qué tomar para el modo solo-fotos

1. **Poses iniciales**: si se capturó con ARKit, usar sus poses + gravedad como priors; si son fotos sueltas, COLMAP global (promediado de rotaciones con gravedad del EXIF/IMU ⚠️) o incremental.
2. **Features**: XFeat (Core ML) + LighterGlue/MNN + verificación RANSAC; SIFT-GPU como fallback.
3. **BA con GCP estilo OpenSfM**: GCP como puntos 3D con prior (σ reales) + reproyecciones de las observaciones de píxel (AprilTag detectado automáticamente en todas las fotos ⇒ adiós a marcar a mano en WebODM). Ponderación honesta (σ_px de la detección), no `gcp_global_weight`.
4. **Alineación**: 7p (la escala es libre sin LiDAR) → luego BA con GCP.
5. **MVS**: estudiar `PatchMatchMetal.metal` de OpenMVS (tablero rojo/negro, planos float4, filtrado) y los parámetros de COLMAP (ventana 5, 15 muestras, consistencia geométrica) para nuestro propio PatchMatch en Metal; fusión con ≥ 2 vistas y ángulos 3–65°.
6. **Malla/textura**: Delaunay+graph-cut o Poisson screened; texturizado MRF/LBP + seam leveling (OpenMVS) si Object Capture no basta.
7. Informe idéntico al modo LiDAR (control/checkpoints) — misma ruta de código.

### 6.9 Riesgos y puntos abiertos
- Deriva ARKit en recorridos largos: cuantificar con checkpoints antes de prometer precisión.
- Precisión LiDAR a > 3–5 m y sobre superficies oscuras/brillantes: ⚠️ medir con banco de pruebas propio.
- Licencias: ODM y OpenMVS son AGPL → solo ideas, reimplementación limpia (ya es el plan).
- ASPRS 2023, crates LAS/LAZ y PROJ para iOS: verificar antes de implementar.
