# Proyectos de código abierto candidatos (con modelos o código ya entrenado/probado)

Lista para analizar. Se incluyen todos sin filtrar por licencia; la columna de licencia es
orientativa (**verificar** = no confirmada; revisar el repo y la tarjeta de los pesos, que a
veces tienen licencia distinta del código). "NC" = solo uso no comercial; para uso comercial
habría que negociar licencia con los autores.

Encaje: ⭐⭐⭐ directo para ESCANER-3D · ⭐⭐ útil · ⭐ referencia.
"iPhone" = viabilidad de ejecutarlo en el dispositivo (Core ML / Metal) a corto plazo.

## A. Profundidad mejorada (LiDAR + foto) y profundidad desde una foto

| Proyecto | Qué aporta | Licencia | iPhone | Encaje |
|---|---|---|---|---|
| Prompt Depth Anything (PromptDA), ZJU/ByteDance, CVPR 2025 | LiDAR 256×192 + foto → profundidad métrica hasta 4K. Entrenado con LiDAR de iPhone | Small: Apache-2.0; Large: verificar | Sí (Small 25M) | ⭐⭐⭐ |
| PromptDA++ (anunciado) | Sucesor | Pendiente de publicar | — | ⭐⭐ |
| Depth Anything V2 | Profundidad relativa desde una foto | Small Apache-2.0; Base/Large/Giant CC-BY-NC-4.0 | Sí (Apple publica versión Core ML) | ⭐⭐ |
| Depth Anything 3 (ByteDance) | Geometría "any-view": profundidad + poses desde 1..N fotos | Varía por modelo (verificar) | Modelos pequeños, quizá | ⭐⭐⭐ |
| Video Depth Anything | Profundidad estable en vídeo | Small Apache; grandes NC (verificar) | Quizá | ⭐⭐ |
| Depth Pro (Apple) | Profundidad métrica + focal desde una foto | Licencia propia de Apple (verificar uso comercial) | Pesado | ⭐⭐ |
| MoGe / MoGe-2 (Microsoft) | Nube de puntos métrica desde una foto | MIT | Sí (ViT-S/B) | ⭐⭐⭐ |
| Metric3D v2 | Profundidad y normales métricas | BSD-2 (verificar) | Quizá | ⭐⭐ |
| UniDepth / UniDepthV2 | Profundidad métrica + cámara | CC-BY-NC-4.0 | Quizá | ⭐⭐ |
| Marigold (ETH) | Profundidad/normales por difusión, muy detallada | Apache-2.0 código; pesos verificar | No (lento) | ⭐ |
| DSINE / StableNormal | Normales de superficie desde una foto | MIT / verificar | Quizá | ⭐⭐ (regularizar splats) |

## B. Reconstrucción multivista "feed-forward" (fotos → nube densa + poses, sin SfM)

| Proyecto | Qué aporta | Licencia | iPhone | Encaje |
|---|---|---|---|---|
| VGGT (Meta, CVPR 2025 best paper) | Poses, profundidad y nube desde 1..cientos de fotos en segundos | VGGT License (NC); existe VGGT-1B-Commercial bajo petición | No (1B), servidor | ⭐⭐⭐ |
| WorldMirror 3 / HunyuanWorld-Mirror (Tencent) | Como VGGT, escala a 2000 vistas, acepta poses/intrínsecos como prior | Verificar (licencias Tencent suelen excluir UE/UK/Corea) | No, servidor | ⭐⭐⭐ |
| π³ (Pi3) | Reconstrucción sin vista de referencia, robusta | Verificar | No | ⭐⭐ |
| MapAnything (Meta) | Reconstrucción métrica con entradas opcionales (poses, profundidad, intrínsecos) | Verificar (parte Apache, parte NC) | No | ⭐⭐⭐ |
| DUSt3R / MASt3R / MASt3R-SfM (Naver) | Pares de fotos → nube + correspondencias; SfM completo | CC-BY-NC-SA-4.0 | No | ⭐⭐ |
| MUSt3R / Spann3R / CUT3R | Versiones incrementales/streaming (vídeo) | Naver NC / verificar | No | ⭐⭐ |
| Fast3R (Meta) | 1000+ vistas en una pasada | Verificar (NC probable) | No | ⭐⭐ |
| MASt3R-SLAM | SLAM denso en tiempo real con MASt3R | NC | No | ⭐⭐ |

## C. Gaussian Splatting y superficies (entrenamiento por escena)

| Proyecto | Qué aporta | Licencia | iPhone | Encaje |
|---|---|---|---|---|
| Brush (ya integrado) | 3DGS en Rust/wgpu, corre en Metal | Apache-2.0 | Sí | ⭐⭐⭐ |
| gsplat (nerfstudio) | Kernels CUDA optimizados, MCMC, AbsGS, 2DGS, profundidad | Apache-2.0 | Portar kernels | ⭐⭐⭐ |
| DN-Splatter | Splats con priors de profundidad y normales; probado con LiDAR de iPhone | Apache-2.0 (verificar) | Portar pérdidas a Brush | ⭐⭐⭐ |
| 3DGS original (Inria) | Referencia | NC (Inria) | — | ⭐ |
| 2D Gaussian Splatting (2DGS) | Splats planos → mallas precisas | Verificar (deriva de Inria, NC probable) | Portar | ⭐⭐⭐ |
| PGSR | Superficies planas de alta precisión | Verificar | Portar | ⭐⭐⭐ |
| Gaussian Opacity Fields (GOF) / RaDe-GS | Extracción de malla desde splats | Verificar (NC probable) | Portar | ⭐⭐ |
| SuGaR | Malla desde splats | NC (Inria) | — | ⭐ |
| Mip-Splatting / 3DGS-MCMC / AbsGS | Calidad, antialiasing, densificación mejor | Verificar | Portar | ⭐⭐ |
| Hierarchical 3DGS (Inria), CityGaussian, VastGaussian, Octree-GS | Escenas enormes por bloques/LOD (edificios, calles) | NC / verificar | Por bloques | ⭐⭐⭐ (gran escala) |
| OpenSplat | 3DGS en C++ con backend Metal | AGPL-3.0 | Sí | ⭐⭐ |
| Nerfstudio (NeRF + splats) | Marco completo, splatfacto, datasets de iPhone | Apache-2.0 | — | ⭐⭐ |
| Neuralangelo / instant-ngp (NVIDIA) | Superficies neuronales de altísimo detalle | NVIDIA NC | No | ⭐ |

## D. Splatting feed-forward (fotos → gaussianas sin entrenar por escena)

| Proyecto | Licencia | Encaje |
|---|---|---|
| AnySplat (sin poses, muchas vistas) | Verificar | ⭐⭐⭐ |
| NoPoSplat, MVSplat, DepthSplat, pixelSplat | MIT/verificar | ⭐⭐ |

## E. SLAM, fusión densa, multi-sesión y gran escala

| Proyecto | Qué aporta | Licencia | iPhone | Encaje |
|---|---|---|---|---|
| RTAB-Map | SLAM multi-sesión con cierre de bucle; **tiene app iOS con LiDAR** | BSD-3 | Sí (ya existe) | ⭐⭐⭐ (secciones/jornadas) |
| Open3D | TSDF escalable, ICP (punto-a-plano, coloreado), registro global, Poisson | MIT | C++ portable | ⭐⭐⭐ |
| nvblox (NVIDIA) / voxblox | TSDF/ESDF por bloques en tiempo real | Apache-2.0 / BSD | Portar a Metal | ⭐⭐ |
| KISS-ICP | ICP muy robusto para LiDAR, simple | MIT | Sí | ⭐⭐⭐ |
| DROID-SLAM / DPV-SLAM | SLAM visual denso aprendido | BSD-3 / verificar | No | ⭐⭐ |
| ORB-SLAM3 | SLAM visual-inercial multi-mapa | GPL-3.0 | Sí | ⭐⭐ |
| Kimera | SLAM + malla semántica | BSD-2 | — | ⭐ |
| BundleFusion / ElasticFusion | Fusión RGB-D con reintegración | NC / verificar | — | ⭐ |
| GTSAM / Ceres / g2o | Optimización de grafos de poses y bundle adjustment | BSD / BSD / BSD | Sí | ⭐⭐⭐ (alinear secciones) |

## F. SfM/MVS clásico y correspondencias

| Proyecto | Licencia | Encaje |
|---|---|---|
| COLMAP / GLOMAP | BSD-3 | ⭐⭐⭐ (formato y BA) |
| OpenMVG / OpenMVS | MPL-2.0 / AGPL-3.0 | ⭐⭐ |
| AliceVision / Meshroom | MPL-2.0 | ⭐⭐ |
| LightGlue + SuperPoint / DISK / ALIKED | LightGlue Apache; SuperPoint NC; DISK/ALIKED verificar | ⭐⭐ |
| LoFTR / RoMa / XFeat | Apache / MIT / Apache | ⭐⭐ (XFeat es ligero para móvil) |

## G. Topografía, georreferenciación y nubes de puntos

| Proyecto | Qué aporta | Licencia | Encaje |
|---|---|---|---|
| OpenDroneMap (ODM / WebODM) | Fotogrametría de dron completa con **GCP**, ortofotos, MDT/MDS | AGPL-3.0 | ⭐⭐⭐ (flujo de GCP a imitar) |
| PROJ / GDAL | Sistemas de coordenadas (UTM, EPSG), transformaciones | MIT / MIT | ⭐⭐⭐ |
| PDAL / LAStools / laspy | Lectura/escritura LAS/LAZ, filtros, clasificación de suelo | BSD / mixta / BSD | ⭐⭐⭐ |
| CloudCompare | Comparación nube-a-nube, registro, medición | GPL-2.0 | ⭐⭐ (validación) |
| PCL (Point Cloud Library) | Filtros, registro, segmentación | BSD-3 | ⭐⭐ |
| AprilTag / ArUco (OpenCV) | Dianas impresas para puntos de control | BSD / Apache-2.0 | ⭐⭐⭐ |
| PoissonRecon (Kazhdan) | Malla estanca desde nube orientada | MIT | ⭐⭐⭐ |

## H. Generación 3D desde imagen (modo IA)

| Proyecto | Licencia | Encaje |
|---|---|---|
| TRELLIS / TRELLIS.2 (Microsoft) | MIT | ⭐⭐⭐ |
| Hunyuan3D-2 / 2.1 (Tencent) | Tencent Community License (excluye UE, UK y Corea del Sur) | ⭐⭐⭐ |
| SAM 3D Objects (Meta) | Licencia SAM (verificar) | ⭐⭐⭐ |
| TripoSR | MIT | ⭐⭐ |
| Stable Fast 3D / SPAR3D (Stability) | Stability Community License | ⭐⭐ |
| InstantMesh / Zero123++ | Apache-2.0 / verificar | ⭐⭐ |
| SV3D (Stability) | NC | ⭐ |

## I. Segmentación (máscaras de objeto para splats y limpieza)

| Proyecto | Licencia | Encaje |
|---|---|---|
| SAM 2 (Meta) | Apache-2.0 | ⭐⭐⭐ |
| SAM 3 (Meta) | SAM License (verificar) | ⭐⭐ |
| MobileSAM / EfficientSAM | Apache-2.0 | ⭐⭐⭐ (móvil) |

## Propuesta de orden de análisis

1. **PromptDA** (en curso): precisión LiDAR mejorada en el propio iPhone.
2. **RTAB-Map + Open3D + KISS-ICP + GTSAM**: secciones, jornadas, cierre de bucle y alineación.
3. **OpenDroneMap + PROJ + PDAL**: flujo de puntos de control y exportación topográfica.
4. **DN-Splatter + gsplat + 2DGS/PGSR**: pérdidas de profundidad/normales para portar a Brush.
5. **VGGT / WorldMirror 3 / MapAnything / Depth Anything 3**: modo servidor y vistas generadas por IA.
6. **TRELLIS / Hunyuan3D / SAM 3D**: generación 3D desde una foto.
7. **Hierarchical 3DGS / CityGaussian**: splats de edificios completos por bloques.
