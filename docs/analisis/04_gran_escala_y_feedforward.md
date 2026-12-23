# 04 — Gaussian Splatting a gran escala (secciones, LOD) y splatting feed-forward

> Estudio de código para ESCANER-3D (iPhone A17/A18/A20 Pro, LiDAR, Metal, núcleo Rust, entrenamiento
> en el dispositivo con Brush). La licencia no importa en este estudio: aprendemos ideas y las
> reimplementamos nosotros. Todo lo que sigue se ha leído en el código clonado en
> `/tmp/claude-0/s/139841595210/scratchpad/ext/<repo>` (clon `--depth 1`, sin ejecutar nada).
> Las cifras de velocidad o calidad que vienen de los artículos, y no del código, van marcadas como
> **(paper, no verificado)**.

---

## 0. Resumen ejecutivo

| Pregunta | Respuesta corta |
|---|---|
| ¿Cómo particionan la escena los métodos de gran escala? | Rejilla 2D en el plano del suelo (H3DGS: celdas fijas de 100 m; CityGS: `block_dim` 4×2 alineado a la escena o en espacio contraído; VastGaussian: cuantiles de las posiciones de cámara para equilibrar el nº de cámaras), **ampliada ~20 %** y con **cámaras externas añadidas por visibilidad**. |
| ¿Cómo evitan las costuras? | (a) Contexto congelado fuera del bloque (el "scaffold" de H3DGS); (b) recorte por propiedad al fusionar (las gaussianas de la zona ampliada se descartan); (c) H3DGS además hace un fundido de opacidad lineal en una banda de ±5 % alrededor de la frontera de Voronoi entre centros de chunk. |
| ¿Exposición/apariencia? | H3DGS: **matriz afín 3×4 por imagen** aplicada al render (barata, ideal para nosotros). VastGaussian: CNN de apariencia desacoplada (solo en entrenamiento). Scaffold/Octree-GS: embedding por cámara en el MLP de color. CityGS: embedding de apariencia por grupo de imágenes. |
| ¿LOD? | H3DGS: árbol kd binario + fusión por momentos (media/covarianza ponderadas por opacidad×superficie) + selección por tamaño proyectado (τ píxeles) con interpolación padre-hijo. Octree-GS: anclas por nivel de octree elegidas por distancia a la cámara. CityGS: LOD discreto por bloque (varios modelos podados) elegido por distancia. **Brush: solo diezmado global por puntuación PUP (Hessiano 6×6) que exporta `_lod1.ply`, `_lod2.ply`; sin selección en tiempo de ejecución.** |
| ¿Feed-forward en el iPhone? | Los modelos sin poses (AnySplat, NoPoSplat, WorldMirror, DA3) usan ViT-L/VGGT (300 M–1,2 G parámetros): solo servidor. Los modelos **con poses** (MVSplat, DepthSplat-small, FreeSplat con EfficientNet) son pequeños y **encajan con nuestras poses ARKit y la profundidad LiDAR**. |
| ¿Sirve para inicializar Brush? | Sí, y el formato ya encaja (Brush prioriza `init.ply`). Propuesta: P0 inicialización **sin red** (gaussianas alineadas a píxel desde LiDAR, escala = huella del píxel, fusión por vóxel con softmax de confianza tipo AnySplat); P1 una **red pequeña "LiDAR-DepthSplat"** destilada de modelos 3DGS optimizados por escena. |

---

## Parte A — Gran escala: partición, fusión, apariencia y LOD

### A.1 Hierarchical 3D Gaussians (graphdeco-inria, SIGGRAPH 2024)

Repos: `hierarchical-3d-gaussians` (Python), `gaussian-hierarchy` (C++/CUDA, construcción y
selección), `hierarchy-rasterizer` (rasterizador CUDA con interpolación padre/hijo).

**Pipeline real** (`scripts/full_train.py`):

1. `train_coarse.py` → modelo global **grueso** ("scaffold") con skybox de 100 k puntos (`--skybox_num 100000`).
2. Por chunk: `train_single.py` (30 k iteraciones) con el scaffold como contexto y `--bounds_file` del chunk.
3. `GaussianHierarchyCreator` (C++) → `hierarchy.hier` por chunk.
4. `train_post.py` (15 k iteraciones, lr reducidos: `feature_lr 0.0005`, `opacity_lr 0.01`, `scaling_lr 0.001`) → optimiza los **nodos internos** de la jerarquía.
5. `GaussianHierarchyMerger` → `merged.hier` global.
6. Ejecutable en paralelo con SLURM (un job por chunk) o secuencialmente en una sola GPU (`--use_slurm` opcional). **El diseño secuencial ya existe**: cada chunk es independiente una vez hay scaffold.

**Partición** (`preprocess/make_chunk.py`):

| Aspecto | Implementación |
|---|---|
| Geometría | Rejilla 2D en XY (Z infinito) sobre la caja de **centros de cámara**, `chunk_size=100` (m), relleno `min_padd=0.2·chunk_size`. Los chunks del borde extienden su caja de puntos a ±∞. |
| Puntos | Puntos SfM con `error < 10` dentro de la caja del chunk. |
| Cámaras | Dentro del chunk → válida si ve > 50 puntos del chunk. Dentro de 2× la caja → válida si > 50 puntos **y** con prob. 0,5. Lejanas → `random.uniform(0,0.5) < n_pts/len(pts)` (proporcional a la fracción de su vista que cae en el chunk). |
| Filtro de nitidez | Varianza del laplaciano; descarta `< media − 1·σ` (por chunk). |
| Límites | `min_n_cams=100` (si no, chunk excluido), `max_n_cams=1500` (submuestreo aleatorio). |
| Salida | COLMAP por chunk + `center.txt` + `extent.txt`. |

**Contexto / costuras durante el entrenamiento** (`scene/gaussian_model.py::create_from_pcd`):

- Del scaffold se cargan las gaussianas en el **anillo** `0.5·extent < max(|dx|,|dy|) < 1.5·extent` alrededor del centro del chunk (más el skybox) y se concatenan delante de las del chunk.
- Esos `scaffold_points` quedan **excluidos de densificación, poda y del recorte de escalas grandes** (`densify_and_split/clone`, `prune_mask[:self.scaffold_points] = False`), pero siguen recibiendo gradiente. Es decir: el exterior "explica" los píxeles que no son del chunk y evita que el chunk invente floaters en los bordes.
- El skybox se bloquea anulando sus gradientes (`train_single.py` l. 162-168).
- Recorte de gaussianas gigantes cada paso: `max_scale > 0.02·cameras_extent → ×0.8`.
- **Profundidad monocular** (Depth Anything V2 / DPT) con escala+offset por imagen ajustados a los puntos SfM (`preprocess/make_depth_scale.py`, medianas) y pérdida L1 en profundidad inversa con peso 1.0 → 0.01.

**Exposición**: `self._exposure = eye(3,4)` por imagen, optimizado con Adam (lr 1e-3 → 1e-4, con retardo de 5000 pasos) y aplicado en el render: `img = img·E[:3,:3] + E[:3,3]` (`gaussian_renderer/__init__.py` l. 116-117). Se guarda y se reutiliza en `train_post` (`pretrained_exposures`).

**Construcción de la jerarquía** (`gaussian-hierarchy/`):

- `PointbasedKdTreeGenerator.cpp`: árbol kd **binario** por mediana (`nth_element`) en el eje de mayor extensión, con cajas que incluyen 3σ de cada gaussiana. Una hoja = una gaussiana.
- `ClusterMerger.cpp`: cada nodo interno = fusión de sus hijos con peso `w = opacidad × superficie_elipsoide (s0s1+s0s2+s1s2)`; posición y SH = media ponderada; covarianza = Σ w·(Σ_i + dd^T) (momento de segundo orden); escala y rotación por autodescomposición; `opacidad = Σw / superficie(padre)`.
- `RotationAligner` (consistencia de cuaterniones para interpolar) y `AppearanceFilter` (elimina nodos que ninguna cámara de entrenamiento vería por encima de un tamaño límite, `limit = 0.0005`).
- Formato `.hier` con floats `half` (`half.hpp`) para SH → compresión ×2 gratis.

**Selección en tiempo de ejecución** (`runtime_switching.cu`, `render_hierarchy.py`):

- Umbral `threshold = 2(τ+0.5)·tan(fovx)/(0.5·W)` (τ en píxeles, se evalúan τ ∈ {0, 3, 6, 15}).
- `expand_to_size`: recorre el árbol y corta donde el tamaño proyectado de la caja del nodo baja del umbral → lista de índices a rasterizar (+ índice del padre).
- `get_interpolation_weights`: peso de mezcla padre↔hijo según cuánto se pasa del umbral → transición sin "popping"; el rasterizador interpola posición/rotación/escala/opacidad (backward con `atomicAdd` sobre el padre, `backward.cu` l. 458-487).
- `train_post.py` entrena con un τ aleatorio en cada iteración para que los nodos internos también se vean bien.

**Fusión de chunks** (`mainHierarchyMerger.cpp` + `hierarchy_explicit_loader.cpp::getWeight`):

- Cada gaussiana (hoja o nodo) recibe un peso según su distancia al centro de su chunk frente al centro de chunk más cercano: `1` si `d ≤ 0.95·d_otro`, `0` si `d > 1.05·d_otro`, rampa lineal en medio. La opacidad se multiplica por ese peso y se descartan las de peso 0.
- → Partición de **Voronoi entre centros de chunk con fundido de ±5 %**. Raíz global = hijos = raíces de cada chunk.

**Memoria**: no hay presupuesto explícito; se controla con `chunk_size`, `max_n_cams` y la densificación estándar. En render el presupuesto se controla con τ.

### A.2 CityGaussian V1/V2 (DekuLiuTesla/CityGaussian, ECCV 2024 / ICLR 2025)

La rama `main` está rebasada sobre *gaussian-splatting-lightning*; V1 original en la rama `V1-Original` (no clonada).

**Pipeline** (`doc/run&eval.md`, `scripts/citygs/run_citygs_lfls.sh`):
1. Modelo grueso global 30 k (V2 usa **2DGS**, `internal.models.gaussian_2d.Gaussian2D`, SH 2).
2. `utils/partition_citygs.py` → partición y asignación de datos (opcional `--contract`, `--reorient`).
3. `utils/train_citygs_partitions.py` → **ajuste fino** por bloque partiendo del modelo grueso (`initialize_from`).
4. `utils/merge_citygs_ckpts.py` → fusión.
5. `tools/vectree_lightning.py` → compresión.

**Partición** (`internal/utils/citygs_partitioning_utils.py`, `internal/dataparsers/colmap_block_dataparser.py`):

| Aspecto | Implementación |
|---|---|
| Geometría | Rejilla `block_dim` (p. ej. `[4, 2]`, sin Z) sobre la caja de puntos+cámaras; opcionalmente en **espacio contraído** (`contract_to_unisphere`, estilo Mip-NeRF 360) para que las zonas lejanas ocupen menos bloques. |
| Asignación 1 | `camera_center_based_partition_assignment`: cámaras dentro del bloque ampliado (`enlarge=0.1`). |
| Asignación 2 | `cameras_point_based_visibilities_calculation`: fracción de los puntos visibles por la cámara que caen en el bloque. |
| Asignación 3 | `projection_based_partition_assignment`: renderiza el modelo grueso **con y sin** las gaussianas del bloque (opacidad a 0) y añade la cámara si `1 − SSIM(con, sin) > content_threshold` (0,05–0,08). Muy elegante: mide la contribución **real** del bloque a la imagen. |
| Mínimo | `assert len(images) > 50` por bloque ("easy to overfit"). |

**Fusión** (`utils/merge_citygs_ckpts.py`): cada bloque conserva solo las gaussianas cuyo XY (contraído si procede) cae en **su** caja (`is_in_bounding_boxes(...)[block_id]`) → recorte duro, sin fundido. Funciona porque cada bloque se ajustó viendo el contexto del modelo grueso.

**V2** (configs `citygsv2_*`): 2DGS + `CityGSV2DensityController` (gradiente de densificación descompuesto, filtro de elongación `axis_ratio > 0.01` para no clonar gaussianas degeneradas), pérdida de profundidad estimada `l1+ssim` (peso 0.5 → ×0.05), pérdida de normales `0.0125`, renderer con **trimming** (`prune_ratio 0.05`: poda por importancia durante el entrenamiento). Extracción de malla TSDF (`gs2d_mesh_extraction.py`, vóxel 1 cm, trunc 4 cm).

**LOD** (`internal/renderers/partition_lod_renderer.py`): carga **N modelos por bloque** (niveles podados/comprimidos), umbrales por defecto `lod_thresholds = arange(1, N)·0.25·partition_size` y elige nivel por bloque según la distancia de la cámara al bloque; solo reconstruye el buffer si cambia algún nivel. Simple y suficiente para recorridos.

**Compresión** (`tools/vectree_lightning.py`): importancia estilo Trim-GS/LightGaussian, VQ de SH con **codebook 8192** (`2**13`) sobre el 40 % menos importante (`vq_ratio 0.4`), índices empaquetados en bits, resto en half.

**Apariencia**: embedding por grupo de imágenes (por `camera_id` o por exposición, `utils/generate_image_apperance_groups_by_exposure.py`); `fuse_appearance_embeddings_into_shs_dc.py` hornea la apariencia en SH DC para el visor.

### A.3 VastGaussian (implementación no oficial kangpeilun/VastGaussian)

No hay código oficial; esta reimplementación sigue el paper (CVPR 2024). Código en `scene/vastgs/`.

| Paso | Función | Detalle |
|---|---|---|
| División por cámaras | `data_partition.py::Camera_position_based_region_division` | Ordena cámaras por X y corta en `m` grupos de **igual nº de cámaras**; cada grupo se ordena por Z y se corta en `n` (por defecto 2×4). Equilibra la carga, no el área. |
| Selección por posición | `Position_based_data_selection` | Caja de cámaras ampliada `extend_rate=0.2`; puntos dentro. |
| Selección por visibilidad | `Visibility_based_camera_selection` | "Airspace-aware": proyecta las 8 esquinas de la caja ampliada del bloque i en cada cámara del bloque j; casco convexo (Graham scan) ∩ imagen / área imagen ≥ `visible_rate=0.25` → añade la cámara y los puntos que ve. |
| Apariencia desacoplada | `appearance_network.py` | Imagen renderizada ↓32 + embedding 64-D por vista → CNN (conv + 4 bloques PixelShuffle) → mapa multiplicativo sigmoid; `transformed = mapping · render`. Solo en entrenamiento: el modelo final queda libre de cambios de exposición. |
| Fusión sin costuras | `seamless_merging.py` | Para cada bloque se conservan las gaussianas dentro de su caja **original** (sin ampliar), con los bordes exteriores extendidos a ∞ (`extend_inf_x_z_bbox`); deduplicación con `np.unique`. |
| Alineación | `utils/manhattan_utils.py` | Alineación Manhattan **manual** (nosotros la tenemos gratis: ARKit da la gravedad). |

### A.4 Scaffold-GS y Octree-GS (city-super)

**Scaffold-GS** (`gaussian_renderer/__init__.py::generate_neural_gaussians`):
- Anclas en vóxeles (`voxel_size 0.001` o 1-NN), cada una con `feat_dim=32` y `n_offsets=10` desplazamientos.
- Por vista: `[feat, dirección, distancia]` (+ embedding de apariencia 32-D por cámara) → 3 MLP (opacidad, color, covarianza) → 10 gaussianas por ancla; se descartan las de opacidad ≤ 0. Solo se generan las anclas en el frustum.
- Ventaja: memoria ∝ nº de anclas (feature 32 + 10×3 offsets ≈ 70 floats por 10 gaussianas), robusta a cambios de vista. Inconveniente para nosotros: **MLP por vista en el render** (no es un PLY 3DGS estándar; el visor y la exportación se complican) y la entrenabilidad en Brush exigiría reescribir el modelo.

**Octree-GS** (`scene/gaussian_model.py`):
- `set_level`: nº de niveles = `round(log2(dist_max/dist_min)/log2(fork)) + 1` con cuantiles 5–95 % de las distancias punto-cámara.
- `octree_sample`: anclas en cada nivel `voxel_size / fork^level` cuantizando la nube.
- `weed_out`: elimina anclas que casi nunca se seleccionarían desde las cámaras de entrenamiento.
- `set_anchor_mask`: nivel deseado `log2(standard_dist/dist)/log2(fork) + extra_level` (aprendido por ancla); se renderizan las anclas con `level ≤ nivel`; modo `progressive` con fracción para transición suave; el entrenamiento desbloquea niveles finos progresivamente (`set_coarse_interval`).
- Lección: **LOD por distancia con niveles aprendidos y entrenamiento progresivo grueso→fino**; aplicable a gaussianas explícitas sin MLP (LoG, de zju3dv, hace lo mismo con un árbol de gaussianas explícitas: `LoG/model/tensor_tree.py`, división por `min_resolution_pixel=3`).

**LODGE**: no encontré un repositorio público accesible (`InternRobotics/LODGE` pide credenciales). **No verificado.**

### A.5 LOD de Brush (`crates/brush-train/src/lod.rs`, `crates/brush-process/src/train_stream.rs`)

- Tras `total_train_iters`, por cada nivel (`lod_levels`, por defecto 0 = desactivado): exporta el nivel actual, calcula **puntuaciones PUP** y diezma al `lod_decimation_keep` % (50 % por defecto), reescala imágenes al `lod_image_scale` % (50 %) acumulativo y **reentrena `lod_refine_steps` (5000)** pasos creando un `SplatTrainer` nuevo.
- `compute_pup_scores`: un forward+backward por **cada** vista, acumula `H_i = Σ J Jᵀ` con `J = [∂media, ∂log_escala]` (6-D) y puntúa con `log det(H_i)` (Cholesky 6×6 en CPU).
- **Coste de memoria**: el acumulador es un tensor `[N, 6, 6]` f32 = **144 B por gaussiana** (1,5 M gaussianas → 216 MB, más la copia a CPU). En el iPhone hay que hacerlo por lotes de gaussianas o acumular solo la diagonal (24 B/gaussiana).
- Lo que **no** tiene Brush: partición espacial, contexto congelado, exposición por imagen, jerarquía ni selección en tiempo real. Los niveles son PLY independientes (útiles para el esquema CityGS por bloques).

### A.6 Tabla comparativa (Parte A)

| | H3DGS | CityGS V2 | VastGaussian | Octree-GS | Brush |
|---|---|---|---|---|---|
| Partición | Rejilla fija (m) | Rejilla `block_dim`, contraída opcional | Cuantiles de cámaras m×n | — (una escena) | — |
| Solapamiento | Scaffold en anillo 0,5–1,5 ext. | `enlarge 0.1` + visibilidad | `extend 0.2` | — | — |
| Cámaras externas | Por fracción de puntos visibles | Por puntos y por ΔSSIM render | Por área proyectada ≥ 25 % | — | — |
| Init por bloque | Puntos SfM + scaffold | Modelo grueso (fine-tune) | Puntos SfM | — | `init.ply` |
| Fusión | Voronoi de centros ±5 % fundido | Recorte por caja | Recorte por caja original | — | — |
| Apariencia | Afín 3×4 por imagen | Embedding por grupo | CNN desacoplada | Embedding en MLP | **Ninguna** |
| Profundidad | Mono alineada a SfM | Mono `l1+ssim` | No | No | No (pendiente LiDAR) |
| LOD | Árbol kd + τ px + interpolación | Niveles discretos por bloque/distancia | No | Octree por distancia | Diezmado PUP global |
| Compresión | half en `.hier` | VQ 8192 + half | No | Anclas | No |

---

## Parte B — Splatting feed-forward

### B.1 pixelSplat (dcharatan/pixelsplat, CVPR 2024)

- **Backbone**: ResNet-50 + DINO ViT-B/8 (`config/model/encoder/backbone/dino.yaml`), `d_feature 128`.
- **Correspondencia**: transformador **epipolar** (`epipolar/epipolar_transformer.py`, 32 muestras por rayo, 2 capas) entre las 2 vistas.
- **Profundidad**: distribución discreta por píxel (`depth_predictor_monocular.py`, `num_monocular_samples 32`) muestreada; la probabilidad se mapea a opacidad (`map_pdf_to_opacity`) → truco de reparametrización para que el gradiente llegue a la distribución.
- **Gaussianas**: `gaussians_per_pixel: 3`, escala 0,5–15 (× huella del píxel), SH 4.
- **Poses**: requeridas (posed). **Pérdidas**: MSE + LPIPS. **Datos**: RealEstate10K/ACID 256×256, 2 vistas, batch 7, 300 k pasos.
- Velocidad: ~0,1 s/escena en GPU, ~125 M parámetros **(paper, no verificado)**.

### B.2 MVSplat (donydchen/mvsplat, ECCV 2024)

- **Backbone**: CNN + transformador multivista estilo UniMatch (`backbone/backbone_multiview.py`, `multiview_transformer.py`).
- **Volumen de coste plano-barrido** (`costvolume/depth_predictor_multiview.py`): `warp_with_pose_depth_candidates` con `grid_sample` sobre **128 candidatos de disparidad** (config re10k), correlación `⟨f0, f1_warp⟩/√C`, media entre vistas, U-Net 2D de refinamiento con atención a 1/4, `softmax` → profundidad gruesa = Σ p·d, `pdf_max` como confianza; U-Net de refinamiento a resolución completa; cabeza `to_gaussians` (conv) sobre `[refine_out, imagen, features]`.
- **Opacidad** ← confianza del volumen de coste (`pdf_max`). Escala = softplus clamp × huella del píxel (`get_scale_multiplier`), SH DC sumado al RGB de entrada (`RGB2SH(imgs)`).
- **Poses**: requeridas. **Pérdidas**: MSE + 0,05 LPIPS. **Datos**: RE10K 256×256, 2 vistas, batch 14, 300 k pasos.
- ~12 M parámetros, ~22 fps de inferencia **(paper, no verificado)**. Es la arquitectura más ligera y la más cercana a lo que necesitamos.

### B.3 DepthSplat (cvg/depthsplat, CVPR 2025)

- = MVSplat + **features monoculares de Depth Anything V2** (`unimatch/mv_unimatch.py`): ViT-S/B/L congelable, piramide `ViTFeaturePyramid`, volumen de coste **multiescala** (`num_scales=2`, candidatos `128 // 4^i`), concatenación `[coste, CNN, mv, mono]`; `DPTHead` como `feature_upsampler`; `gaussian_regressor` conv.
- Modelos publicados: **small (ViT-S)**, base, large; entrenados a 256×256 (RE10K) y 256×448 / 448×768 (DL3DV), 2–10 vistas (`scripts/dl3dv_depthsplat_train.sh`: 150 k + 100 k pasos, 6 vistas).
- Modo **solo profundidad** (`scripts/inference_depth.sh`) → la misma red da depth multivista sin GS.
- README: "12 vistas 512×960 en 0,6 s en una A100" (no verificado por nosotros).
- Pérdidas: MSE + LPIPS; existe supervisión de profundidad opcional.

### B.4 NoPoSplat (cvg/NoPoSplat, ICLR 2025)

- **Sin poses**: backbone CroCo/**MASt3R ViT-L** (`pretrained_weights MASt3R_ViTLarge...`), dos decodificadores cruzados; cabezas DPT `pts3d` (centros) y `gs_params` (`encoder_noposplat.py`). Las gaussianas se predicen **en el sistema de la vista 1** (espacio canónico), no por profundidad + pose.
- Intrínsecos como **token** (`intrinsics_embed_type: token`) → resuelve la ambigüedad de escala.
- Entrenamiento: las vistas objetivo se renderizan con la pose GT relativa normalizada (`make_scale_invariant: true`). Test: **alineación de pose** del objetivo por optimización fotométrica (`model_wrapper.py::test_step_align`, `pose_align_steps`).
- Pérdidas: MSE + LPIPS. RE10K 256×256, 2 vistas, batch 16, 18 751 pasos (fine-tune desde MASt3R).

### B.5 AnySplat (InternRobotics/AnySplat, 2025) — sin poses, muchas vistas

- **Backbone**: **VGGT completo** (aggregator de 24 capas en bf16, `camera_head`, `depth_head`) → `src/model/encoder/anysplat.py`. Cabeza `VGGT_DPT_GS_Head` con capas intermedias `[4, 11, 17, 23]`.
- Flujo: imágenes → poses + profundidad (VGGT) → puntos 3D → cabeza GS (features 128-D + confianza) → **voxelización diferenciable** `voxelizaton_with_fusion`: índice de vóxel `round(p/voxel_size)` (0,002 en unidades normalizadas), pesos `softmax(conf)` por vóxel con `scatter_max/scatter_add`, media de puntos y features → una gaussiana por vóxel. Reduce 24 vistas × H×W a una fracción (registra `voxelize_ratio`).
- **Destilación**: copia congelada de VGGT (`distill_aggregator/camera_head/depth_head`) que supervisa pose, profundidad y normales con máscara de confianza al 30 % superior (`DistillLoss`). Así entrena **sin poses GT**: la pérdida fotométrica es sobre las **propias vistas de contexto** renderizadas con las poses predichas (`target_gt = batch["context"]["image"]`).
- Pérdidas: MSE 1,0 + LPIPS 0,05 + consistencia de profundidad 0,1 (+ opacidad opcional). 24 vistas 224×448, lr 2e-4 (backbone ×0,1), 30 k pasos, bf16, multi-dataset (CO3Dv2, DL3DV, ScanNet++), 8–16 GPUs.
- **Post-optimización** incluida (`src/post_opt/simple_trainer.py`, gsplat): el resultado feed-forward se usa como inicialización. Este es exactamente el uso que proponemos.

### B.6 Sucesores 2024-2025 para secuencias largas (revisados en código)

| Proyecto | Idea clave (código) | Relevancia |
|---|---|---|
| **FreeSplat** (wangys16, NeurIPS 2024) | Backbone **EfficientNet**, 384×512, volumen de coste 128, interiores (ScanNet/Replica). **Fusión triple por píxel** (`encoder_freesplat.py::fuse_gaussians`): proyecta las gaussianas globales en la vista nueva; si `|d_global − d_nueva| < max(0.05·d, 0.1)` las fusiona con media ponderada por densidad y una **GRU** actualiza la feature; si no, añade. Config `fvt` (free-view trajectory). | **Muy alta**: fusión incremental tipo TSDF de gaussianas, ligera, interiores, con profundidad. |
| **Long-LRM** (arthurhero) | 32 vistas 960×540, bloques **Mamba2** + transformador, fusión de tokens (`merge_layers`), **poda del 50 % por opacidad + 10 % aleatorio** (`llrm.py` l. 351-369), pérdida de profundidad con Depth Anything opcional, opacity loss 0,1. | Alta: cómo mantener el nº de gaussianas acotado en feed-forward. |
| **ZPressor / ZPressor++** (ziplab) | Selecciona **vistas ancla** y comprime las vistas de soporte en ellas por atención cruzada con sesgo de afinidad (`zpressor_pp/compressor.py`, `blocks.py`), presupuesto elástico; se acopla a MVSplat/DepthSplat. | Media: limitar el coste con muchas vistas. |
| **Depth Anything 3** (`model/gs_adapter.py`) | Cabeza GS opcional sobre DA3: offset xy por píxel, offset de profundidad, escala sigmoid × huella, alineación de escala Umeyama con poses. | Media (servidor). |
| **HunyuanWorld-Mirror / WorldMirror-3** | Feed-forward con priors opcionales (poses, intrínsecos, profundidad) → nube, profundidad, normales **y 3DGS**; post-optimización 3DGS opcional. WorldMirror-3 solo tiene README en el repo. | Servidor (ya en ARQUITECTURA.md). |

### B.7 Tabla comparativa (Parte B)

| Modelo | Poses | Backbone | Geometría | Vistas / res. | Tamaño aprox. | ¿iPhone? |
|---|---|---|---|---|---|---|
| pixelSplat | Sí | ResNet50+ViT-B/8 | Epipolar + distribución | 2 / 256² | ~125 M (paper) | Difícil |
| MVSplat | Sí | CNN+Transformer UniMatch | Plane-sweep 128 | 2 / 256² | ~12 M (paper) | **Sí** |
| DepthSplat-S | Sí | + DA-V2 ViT-S | Plane-sweep multiescala + mono | 2-12 / hasta 512×960 | ~37 M (no verificado) | **Sí** |
| FreeSplat | Sí | EfficientNet | Plane-sweep + fusión PTF | 2-3 + trayectoria / 384×512 | pequeño (no verificado) | **Sí** |
| NoPoSplat | No | MASt3R ViT-L | Puntos canónicos | 2 / 256² | ~300 M+ | No |
| AnySplat | No | VGGT (~1,2 G) | Profundidad + pose + vóxel | 24+ / 448 | ~1,2 G | No (servidor) |
| Long-LRM | Sí | Mamba2+Transformer | Regresión directa | 32 / 960×540 | grande | No |

**Calidad frente a optimización por escena**: en RE10K/DL3DV los feed-forward quedan unos dB por debajo de 3DGS optimizado cuando hay muchas vistas, y lo superan con 2-4 vistas (paper, no verificado). Lo relevante para nosotros: **todos los que lo prueban (AnySplat, WorldMirror, DA3) los usan como inicialización de una post-optimización corta**, que es nuestro caso.

---

## Lecciones para ESCANER-3D

### L.0 Ventajas que ya tenemos y ellos no

1. **Poses métricas** de ARKit (VIO) → no hace falta SfM ni modelos sin poses.
2. **Gravedad conocida** → la rejilla 2D en el plano del suelo es directa (VastGaussian necesita alinear Manhattan a mano; H3DGS `auto_reorient.py`).
3. **Profundidad LiDAR + confianza** por fotograma y un **TSDF por bloques 8³** (`core/src/tsdf.rs`) → visibilidad exacta cámara↔sección, área de superficie por región y semilla `init.ply`.
4. **Exposición/ISO/balance de blancos por fotograma** en los metadatos de AVFoundation/ARKit → inicialización analítica de la compensación de exposición.

### L.1 Captura por secciones y jornadas, entrenamiento secuencial y fusión (prioridad alta)

**Conceptos**:
- **Proyecto** = sistema de coordenadas global (ENU local con origen en doble precisión; georreferenciado con puntos de control). Los splats se guardan **en float32 relativo al origen de su sección**, nunca en coordenadas UTM (float32 pierde precisión milimétrica a ~10⁵–10⁶ m).
- **Jornada** = una sesión ARKit; se registra en el proyecto (relocalización ARWorldMap, marcadores/GCP, ICP sobre la nube LiDAR; ver otros análisis). La partición es **espacial**, no por jornada: una sección puede mezclar fotogramas de varias jornadas (las afines de exposición absorben las diferencias de luz).
- **Sección** = celda espacial con presupuesto de memoria.

**P1 — Partición adaptativa por presupuesto (Rust, `core/src/sections.rs` nuevo)**:
1. A partir del TSDF global (o de la nube fusionada) contar **área de superficie** por columna XY (bloques 8³ ocupados). Para edificios, dividir primero por **planta** (histograma de Z de suelos, gravedad ARKit) y luego en XY.
2. Árbol kd 2D (como `PointbasedKdTreeGenerator`, pero sobre área de superficie) hasta que cada celda cumpla `gaussianas_estimadas ≤ presupuesto` con `gaussianas_estimadas ≈ área / (paso_vóxel²) × factor` (factor calibrado en el dispositivo). Mejor que la rejilla fija de H3DGS (100 m) o el `block_dim` de CityGS, porque una habitación llena de objetos pesa más que un pasillo.
3. **Caja ampliada** = caja núcleo + 20 % (VastGaussian/H3DGS) con un mínimo absoluto (p. ej. 0,5 m en interiores).
4. **Asignación de fotogramas con LiDAR** (sustituye la heurística de puntos SfM): para cada fotograma, fracción de píxeles de profundidad válida (confianza ≥ media) cuyo punto 3D cae en la caja núcleo. Incluir si fracción ≥ 0,25 (umbral VastGaussian) o si la cámara está dentro de la caja y ve ≥ 5 %. Después filtro de nitidez por laplaciano (H3DGS) y tope de fotogramas (p. ej. 300–400) con submuestreo **por cobertura**, no aleatorio.
5. Opcional (P3): criterio ΔSSIM de CityGS usando el scaffold para afinar la asignación.

**P1 — Presupuesto de memoria por sección (estimación, a medir en el dispositivo)**:

| Concepto | Bytes por gaussiana (SH3) | Notas |
|---|---|---|
| Parámetros (59 floats) | 236 | medias, rot, escala, opac, 48 SH |
| Gradientes | 236 | |
| Adam (2 momentos) | 472 | |
| Buffers de rasterizado/ordenación | ~100–300 | depende de la resolución y de las intersecciones por tile |
| **Total** | **~1–1,3 KB** | 1 M gaussianas ≈ 1–1,3 GB |

Con el límite de memoria de una app iOS (varios GB en Pro con el *entitlement* de memoria ampliada; **cifra exacta no verificada**) se recomienda **≤ 1,5 M gaussianas SH3 o ≤ 3 M con SH1 por sección**, imágenes a 1280 px en caché comprimida (no todas en RAM) y el acumulador PUP diagonal. El preajuste "máxima" actual (3 M, SH3, 1920 px) es probablemente inviable en una sola pieza: con secciones deja de serlo.

**P1 — Scaffold global grueso (la idea más valiosa de H3DGS)**:
1. Entrenamiento global rápido en Brush: SH0, 640–960 px, ≤ 300 k gaussianas, 2–3 k pasos, desde `init.ply` LiDAR. Cabe en memoria incluso para un edificio pequeño; para edificios grandes, scaffold por planta.
2. En cada sección: cargar del scaffold el **anillo exterior** (caja ampliada ∖ caja núcleo, más un margen) como **gaussianas de contexto**: participan en el render y, opcionalmente, reciben gradiente de color/opacidad, pero **no se densifican ni se podan**. Las gaussianas propias se densifican **solo dentro de la caja ampliada**.
3. **Cambios necesarios en Brush** (fork en `core/vendor` o PR): (a) máscara `frozen` por gaussiana (gradiente a cero y excluida de `refine`), (b) caja de densificación, (c) **exposición afín 3×4 por imagen** como en H3DGS (inicializada con la exposición/ISO de ARKit; lr 1e-3 → 1e-4 con retardo), (d) pérdida de profundidad LiDAR (ya pendiente en fase 2b; H3DGS demuestra que L1 en profundidad inversa con peso 1 → 0,01 basta).

**P1 — Fusión de secciones**:
1. Propiedad: cada sección conserva las gaussianas con centro en su caja núcleo; en una banda de ±5 % del ancho de celda alrededor de la frontera, **fundido lineal de opacidad** (fórmula de `getWeight` de H3DGS, pero sobre la distancia a la frontera de la caja, que es nuestra partición real).
2. **Ajuste fino de costura** (opcional, P2): seleccionar las gaussianas a < d de cada frontera y los fotogramas que las ven; 500–1 000 pasos de Brush solo sobre ellas, resto congelado (CityGS hace el ajuste por bloque desde el global; aquí lo hacemos en la costura).
3. Guardar el proyecto como **colección de secciones** (`seccion_XXX.ply` + caja + origen + afines de exposición), no como un PLY único: permite reentrenar una sola sección cuando llega una jornada nueva.

**P1 — Secuencia de procesamiento en el dispositivo**:
```
Jornada k ─► registro en el proyecto ─► actualizar TSDF/nube global
          ─► recalcular partición SOLO en zonas nuevas/cambiadas (secciones "sucias")
          ─► scaffold (global o por planta) ─► cola de secciones sucias (BGProcessingTask)
          ─► por sección: dataset (fotos+poses+profundidad) → Brush → poda LiDAR → LOD → disco
          ─► fusión/costuras ─► visor con streaming por sección
```
Cada sección cabe sola en memoria; el progreso se guarda por sección (reanudable si iOS mata el proceso).

**P2 — LOD y visor**:
1. Fase inicial (barata, ya casi disponible): **LOD discreto por sección al estilo CityGS** usando el diezmado PUP de Brush (`lod_levels=2`, 50 % → 25 %), umbrales `0.25·k·tamaño_sección` y streaming desde disco de las secciones lejanas en su nivel bajo.
2. Fase de edificio: **jerarquía H3DGS en Rust** por sección (kd binario + fusión por momentos `ClusterMerger`, ~200 líneas, CPU) y en el visor Metal un *compute pass* que corta el árbol por tamaño proyectado τ (2–6 px) con interpolación padre/hijo para evitar saltos. Raíz global = secciones (como `mainHierarchyMerger`). Opcional: `train_post` corto con τ aleatorio.
3. Compresión: half en SH (como `.hier`) y VQ de SH de alto orden con codebook 4096–8192 (CityGS/LightGaussian) para el archivo final.

**P3**: Scaffold-GS/Octree-GS (anclas + MLP) no compensan: rompen el formato PLY 3DGS, el visor y el cálculo de malla. Tomar solo la idea de **entrenamiento progresivo grueso→fino por niveles** de Octree-GS.

**Objetos pequeños**: una única sección, sin scaffold ni partición; el presupuesto entero va a densidad (vóxel `init.ply` de 2–4 mm, 1600–1920 px).

### L.2 ¿Una red feed-forward pequeña para inicializar Brush? Sí, por fases

**Por qué**: Brush desde una nube LiDAR arranca con colores por punto y escalas isótropas; los primeros miles de pasos se dedican a encontrar escala, orientación y opacidad. Un predictor que entregue gaussianas ya plausibles (PSNR alto en el paso 0) permite **acortar el calendario y saltar parte de la densificación**. AnySplat (`post_opt`), WorldMirror y DA3 usan sus predicciones exactamente así.

**P0 — Inicialización "feed-forward sin red" (1-2 semanas, sin entrenamiento)**:
Copiar el adaptador de gaussianas de MVSplat/DepthSplat/DA3 usando datos que ya tenemos:
1. Para fotogramas clave (cada ~10–15 cm o 10°): una gaussiana por píxel (a 1/4–1/8 de resolución) en la profundidad LiDAR (o PromptDA, ya en `ml/promptda`) con confianza alta.
2. **Escala = huella del píxel** `d·(1/fx, 1/fy)·k` (`get_scale_multiplier`) en el plano tangente y mínima a lo largo de la normal (ya lo hacemos en `pointcloud.rs`); rotación desde la normal del TSDF; SH DC = RGB del píxel; opacidad ← confianza LiDAR.
3. Fusión entre fotogramas con **voxelización ponderada por softmax de confianza** (`AnySplat::voxelizaton_with_fusion`) con tamaño de vóxel proporcional a la distancia (o el test de consistencia de profundidad de FreeSplat: fusionar si `|Δd| < max(0,05·d, umbral)`).
4. Límite de nº de gaussianas: poda por opacidad + 10 % aleatorio (Long-LRM).
5. Escribir `init.ply` → Brush lo usa sin cambios. **Medir**: PSNR en el paso 0 y pasos necesarios para llegar al PSNR del preajuste "estándar" frente a la inicialización actual.

**P1 — Red pequeña "LiDAR-DepthSplat" (2-3 meses)**:

| Componente | Elección | Fuente de la idea |
|---|---|---|
| Entrada | 4–8 fotogramas clave por ventana, 256×352 o 384×512, poses e intrínsecos ARKit, profundidad LiDAR 256×192 + confianza | MVSplat/DepthSplat (posed), PromptDA (LiDAR como prompt) |
| Backbone | EfficientNet/MobileNet o DA-V2 ViT-S (inicializado de DepthSplat-small / PromptDA-S) | FreeSplat, DepthSplat-S |
| Geometría | Volumen de coste plano-barrido **corto** (32–48 candidatos) **centrado en la profundidad LiDAR** (residuo ± banda) en lugar de near/far globales | MVSplat `warp_with_pose_depth_candidates` |
| Cabeza | Conv/DPT ligera → por píxel: Δprofundidad, offset xy (DA3), opacidad, escala (sigmoid × huella), rotación, SH0 (+SH1) | `gaussian_adapter.py` (MVSplat/DA3) |
| Fusión entre ventanas | Vóxel con softmax de confianza (AnySplat) o PTF con GRU (FreeSplat) | — |
| Despliegue | Core ML FP16 en ANE (backbone/coste) + fusión en Rust | Apple Core ML |

**Datos y receta de entrenamiento** (en servidor, PyTorch):
1. **Datos con iPhone/LiDAR**: ScanNet++ (incluye flujos RGB-D de iPhone), ARKitScenes (LiDAR+RGB de Apple), más DL3DV-10K y Hypersim para diversidad; y **nuestras propias capturas** (el formato del dataset ya existe). Verificar licencias de uso de cada conjunto antes de producción.
2. **Profesores**: para cada escena, 3DGS optimizado por escena (Brush/gsplat, 30 k pasos, con pérdida de profundidad) → renders de vistas no vistas, profundidad y normales "limpias".
3. **Etapa 1** (como MVSplat/DepthSplat): render de vistas objetivo, MSE + 0,05 LPIPS + profundidad L1+gradiente frente a la malla/LiDAR (`depthgt` de AnySplat) ; 100–150 k pasos.
4. **Etapa 2 — destilación** (como AnySplat): pérdidas sobre los renders y la profundidad del profesor en vistas intermedias (que el feed-forward no vio), + regularización de opacidad (AnySplat `opacity`, Long-LRM 0,1) y presupuesto de gaussianas.
5. **Etapa 3 — "bueno para optimizar"** (objetivo real): aumentaciones del ruido de pose ARKit (±1 cm, ±0,5°) y del ruido/agujeros del LiDAR; métrica de validación = PSNR tras **N = 500 pasos de Brush** desde la predicción (no solo PSNR en el paso 0).
6. **Cuantización**: entrenamiento con FP16/INT8 consciente para Core ML.

**Integración con Brush tras la inicialización** (hipótesis a validar con A/B en el dispositivo):
- Sin crecimiento aleatorio inicial: `growth_start_iter` más tarde y `growth_grad_threshold` mayor (las zonas ya están cubiertas).
- `lr_mean` inicial ×0,3 (las posiciones ya están ancladas a LiDAR); SH desde grado 0 → 1 → 2 progresivo.
- Calendario objetivo: "estándar" 7 k → 2–3 k pasos con PSNR igual o mejor. **Hipótesis, no medida.**

**P2**: AnySplat/WorldMirror/DA3 en **servidor** para el modo "solo fotos" (sin LiDAR) y para vistas generadas por IA; el resultado vuelve al iPhone como `init.ply` y se refina con Brush.

### L.3 Prioridades (lista ordenada)

| # | Tarea | Esfuerzo | Impacto | Base |
|---|---|---|---|---|
| 1 | Exposición afín 3×4 por imagen en Brush (init. con metadatos de cámara) | S | Alto (multijornada) | H3DGS |
| 2 | Partición adaptativa por presupuesto + asignación de fotogramas con LiDAR (`sections.rs`) | M | Alto | H3DGS, VastGaussian, CityGS |
| 3 | Inicialización P0 alineada a píxel + fusión por vóxel con confianza | S–M | Alto (tiempo de entrenamiento) | MVSplat/DA3 adapter, AnySplat |
| 4 | Gaussianas congeladas + caja de densificación en Brush; scaffold global grueso | M | Alto (costuras) | H3DGS |
| 5 | Fusión con fundido de opacidad en banda + proyecto como colección de secciones | S | Alto | H3DGS `getWeight`, CityGS |
| 6 | Pérdida de profundidad LiDAR en Brush | M–L | Alto (precisión) | H3DGS, CityGS V2 |
| 7 | LOD discreto por sección con PUP (diagonal para ahorrar memoria) + streaming | S | Medio | Brush, CityGS |
| 8 | Jerarquía H3DGS en Rust + corte por τ en el visor Metal | L | Medio–alto (edificios) | gaussian-hierarchy |
| 9 | Red "LiDAR-DepthSplat" + destilación | L | Medio–alto | DepthSplat, FreeSplat, AnySplat |
| 10 | VQ de SH para el archivo final | S | Medio | CityGS vectree |

### L.4 Lo que no pude verificar

- Cifras de velocidad, nº de parámetros y PSNR de los papers (pixelSplat, MVSplat, DepthSplat, AnySplat): no se ejecutó nada.
- LODGE: repositorio no accesible. CityGaussian V1 original (rama `V1-Original`) no clonada; lo descrito de V1 sale de la rama `main`, que lo reimplementa.
- Límite exacto de memoria de una app iOS en A17/A18/A20 Pro y consumo real de Brush en Metal: hay que medirlo en el dispositivo (la tabla de bytes por gaussiana es una estimación por recuento de tensores).
- Licencias de los datasets propuestos para entrenar la red (ScanNet++, ARKitScenes, DL3DV) para uso comercial.
