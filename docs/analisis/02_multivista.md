# 02 — Reconstrucción multivista feed-forward: análisis de código y lecciones para ESCANER-3D

> Estudio técnico basado en la **lectura del código fuente**. Los clones superficiales están en
> `/tmp/claude-0/s/139841595210/scratchpad/ext/` (vggt, dust3r, mast3r, must3r, spann3r, CUT3R, fast3r,
> Pi3 + rama `training` en `Pi3-training`, map-anything, HunyuanWorld-Mirror, WorldMirror-3, MASt3R-SLAM,
> Depth-Anything-3). No se ejecutó ningún script de los repos.
>
> Convención: **[código]** = verificado leyendo el archivo citado. **[paper/página]** = tomado del README, del paper o de la
> página del proyecto, sin verificar en código. **[estimación]** = cálculo propio (p. ej. parámetros ≈ 12·d²·L por bloque ViT).

---

## 0. Resumen ejecutivo

| Modelo | Backbone | Fusión multivista | Salidas | Priors opcionales | Streaming | Params (aprox.) |
|---|---|---|---|---|---|---|
| DUSt3R | CroCo ViT-L enc (24×1024) + 2 decoders ViT-B (12×768) | Cross-attention entre **2 vistas** | pointmap en el frame de la vista 1 + conf | No | No (alineación global posterior) | ~570M [estimación] |
| MASt3R | = DUSt3R | = DUSt3R | + descriptores locales 24-D + conf desc | No | No; SfM con `sparse_ga` | ~690M [estimación] |
| MUSt3R | Encoder DUSt3R + decoder simétrico con **memoria KV multi-capa** | Cross-attention a memoria de keyframes | pts globales + pts locales + conf | No | Sí (memoria creciente de keyframes) | ~similar a DUSt3R |
| Spann3R | DUSt3R completo + memory encoder (6 capas) | Lectura de memoria espacial (working + long-term) | pointmaps en frame global | No | Sí | ~DUSt3R + ~80M |
| CUT3R | CroCo ViT-L + decoder 12×768 + **estado recurrente** de 768 tokens | Interacción bidireccional estado↔imagen en cada capa | pts propio, pts en mundo, pose, RGB, conf | **Ray-map** (cámara) por vista | Sí (estado fijo) | ~800M [estimación] |
| Fast3R | CroCo ViT-L + decoder global **all-to-all** (12×768 ó 24×1024) | Atención global completa sobre todas las vistas | pts global + pts local | No | No | 0.65–1B [estimación] |
| VGGT | DINOv2-L (reg) + Aggregator 24×(frame+global) d=1024 | **Atención alternante** frame/global | cámara (9-D), depth+conf, pointmap+conf, tracks | No | No | ~1.2B [estimación ≈ paper] |
| π³ / Pi3X | DINOv2-L + decoder 36 capas alternantes | Alternante, **sin vista de referencia** (permutation-equivariant) | puntos locales, pose c2w (SVD 9-D), conf, (Pi3X: escala métrica) | Pi3X: depth, rayos, **poses vía PRoPE** | No | ~0.95–1.1B [estimación] |
| MapAnything | DINOv2-G (24 primeras capas) + transformer alternante 16 capas d=1536 | Alternante con embedding de vista ref. | rayos, depth-along-ray, pose (quat+t), **factor de escala métrico**, conf, máscara | Rayos/K, depth (densa o dispersa), poses, escala | No | ~1.2B [estimación] |
| WorldMirror 1.x | ≈ VGGT (DINOv2-L + 24 alternantes) | Alternante | cámara, pts, depth, **normales**, 3DGS | Pose (7-D token), intrínsecos (4-D token), depth (patch-embed) | No | ~1.2B+ |
| WorldMirror 3 | 24 bloques (7 "register" + 10 globales + 7 **sparse 3D Hilbert**) | Atención dispersa guiada por geometría | cámara, depth, puntos | Intr./Extr. como tokens | Delta3R (memoria delta) | sin publicar |
| DA3 (multivista) | **Un solo DINOv2** con capas alternantes a partir de `alt_start` | Alternante dentro del propio ViT | depth + rayos (DualDPT), cámara | Pose como token (`CameraEnc`) | No | DA3-Small ≈ 25–35M [estimación] |

**Conclusión principal**: la receta ganadora 2025–2026 converge en *(i)* ViT preentrenado tipo DINOv2, *(ii)* atención alternante frame/global, *(iii)* salidas **factorizadas** (depth + rayos/cámara) mejor que pointmap global directo, *(iv)* confianza aprendida, *(v)* **priors geométricos opcionales con dropout** (MapAnything, Pi3X, WorldMirror, CUT3R). Para iPhone la plantilla más cercana es **DA3-Small** (ViT-S con alternancia desde la capa 4) combinada con la **inyección de priors de MapAnything/Pi3X** y la **memoria de estado fijo de CUT3R / Delta3R** para streaming.

---

## 1. DUSt3R (Naver)

### 1.1 Arquitectura [código: `dust3r/dust3r/model.py`]
- `AsymmetricCroCo3DStereo` hereda de CroCo: encoder ViT-L/16 compartido (`enc_embed_dim=1024, enc_depth=24`), RoPE2D (`pos_embed='RoPE100'`).
- Dos decoders ViT-B (`dec_blocks`, `dec_blocks2 = deepcopy(dec_blocks)`, 12×768): cada bloque = self-attn + **cross-attn** a los tokens de la otra vista + MLP (`_decoder`, l.147). Asimétrico: el decoder 1 es la vista de referencia.
- Heads `downstream_head1/2` (`head_type` `linear` o `dpt`). Salida: pointmap 3D de **ambas** vistas expresado en el frame de la cámara 1 + confianza.
- Activación de puntos `reg_dense_depth` modo `exp` [código: `heads/postprocess.py`]: `xyz/‖xyz‖ · expm1(‖xyz‖)`; confianza `conf = 1 + exp(x)` (`conf_mode=('exp',1,inf)`).
- `ManyAR_PatchEmbed` permite múltiples relaciones de aspecto (512×384 … 512×160).

### 1.2 Pérdidas [código: `dust3r/dust3r/losses.py`]
- `Regr3D(L21, norm_mode='avg_dis')`: ambos pointmaps (pred y GT) se normalizan por la distancia media al origen (`normalize_pointcloud`), error euclídeo por píxel.
- `ConfLoss(..., alpha=0.2)`: `L = ℓ·c − α·log(c)` con `c ≥ 1`. Es la "confidence-aware regression" que reutilizan casi todos.
- Test: `Regr3D_ScaleShiftInv`.

### 1.3 Receta [README de dust3r, l.315–390]
- Init desde CroCo v2 (`CroCo_V2_ViTLarge_BaseDecoder.pth`).
- 3 etapas: 224 lineal (100 épocas, lr 1e-4, warmup 10, bs 16, 8 GPU) → 512 lineal (100 ép., bs 4×accum 2) → 512 DPT (90 ép.). AdamW, coseno a 1e-6.
- Datos: 8 conjuntos × 100k pares (224) o 10k (512): Habitat, BlendedMVS, MegaDepth, **ARKitScenes**, Co3D, StaticThings3D, ScanNet++, y uno interno no publicado. Aug: `aug_crop`, `ColorJitter`, `mask_bg='rand'` en Co3D.

### 1.4 Alineación global [código: `dust3r/cloud_opt/base_opt.py`, `optimizer.py`]
- Grafo de pares (complete / swin / logwin). Inicialización por **MST** (`init_minimum_spanning_tree`) + PnP.
- Optimiza poses por par (`pw_poses`), escalas por par (`pw_adapt`), depthmaps, focales y pp: pérdida `dist(proj_pts3d[i], T_e·s_e·pred_i)` ponderada por la confianza, promedio sobre aristas. `global_alignment_loop(lr=0.01, niter=300, schedule='cosine')`.
- `preset_pose`, `preset_focal`: **permite fijar poses/intrínsecos conocidos** → útil para nosotros con ARKit.

### 1.5 Coste
- Cuadrático en pares: N vistas → O(N²) inferencias + optimización. Inviable en iPhone para N grande; el par 512 con ViT-L ya rebasa lo razonable en ANE.

---

## 2. MASt3R y MASt3R-SfM (Naver)

### 2.1 Arquitectura [código: `mast3r/mast3r/model.py`, `catmlp_dpt_head.py`]
- `AsymmetricMASt3R` = DUSt3R + head `Cat_MLP_LocalFeatures_DPT_Pts3d`: DPT para puntos + **MLP sobre [tokens encoder ‖ decoder]** que produce `local_feat_dim` descriptores por píxel (24-D en el modelo publicado, `output_mode='pts3d+desc24'`), normalizados L2 (`reg_desc`), y `two_confs=True` (confianza separada para descriptores).
- Variante `AsymmetricMASt3RWithDUNEBackbone` (backbone destilado DUNE ViT-B/14) — ejemplo de **destilación de backbone** para reducir tamaño.

### 2.2 Pérdidas [código: `mast3r/mast3r/losses.py` + README l.463]
```
ConfLoss(Regr3D(L21, norm_mode='?avg_dis'), alpha=0.2, loss_in_log=False)
+ 0.075 * ConfMatchingLoss(MatchingLoss(InfoNCE(mode='proper', temperature=0.05), blocksize=8192), alpha=10.0)
```
- `'?avg_dis'`: el prefijo `?` significa **no normalizar los datasets métricos** (`is_metric_scale`): la red aprende escala métrica cuando el GT es métrico. Para no métricos, se normaliza pred y GT.
- Píxeles de cielo: se fuerzan a pérdida constante `sky_loss_value=2` (obliga a baja confianza).
- `loss_in_log` → `apply_log_to_norm`: pérdida sobre `log(1+‖x‖)`, robusto a escenas grandes.
- InfoNCE sobre correspondencias GT (8192 por par, `nneg=0.5`), en bloques de 8192 para memoria.

### 2.3 Receta [README l.459–466]
- 512 catmlp+DPT, 50 épocas, lr 1e-4, warmup 8, bs 4×accum 2, 8 GPU.
- 14 datasets (muestras/época): Habitat512 57k, BlendedMVS 68.4k, MegaDepth 68.4k, ARKitScenes 45.6k, Co3d 22.8k, StaticThings3D 22.8k, ScanNet++ 45.6k, TartanAir 45.6k, UnrealStereo4K 4.6k, VirtualKitti 1.1k, WildRgbd 22.8k, **NianticMapFree 145.9k**, DL3DV 2×57k, interno 34.2k.
- Augs: `aug_crop='auto'`, `aug_monocular=0.005` (pares de la misma imagen), `aug_rot90='diff'`.

### 2.4 MASt3R-SfM: `sparse_global_alignment` [código: `mast3r/cloud_opt/sparse_ga.py`]
1. Pares por recuperación de imágenes (ASMK sobre features del encoder, `mast3r/retrieval/`) → grafo disperso.
2. Inferencia simétrica por par, extracción de correspondencias por NN recíproco en descriptores (`fast_nn.py`) con `subsample=8`.
3. **Cadena cinemática**: `kinematic_mode='hclust-ward'` (clustering jerárquico) o MST sobre scores de pares.
4. Optimización en dos fases sobre poses + profundidades "ancla" (una por bloque de 8×8 con offsets relativos, `anchor_depth_offsets`) + intrínsecos:
   - Coarse: error 3D entre puntos correspondientes, `lr1=0.07, niter1=300, loss1=gamma_loss(1.5)`.
   - Fine: error de **reproyección 2D**, `lr2=0.01, niter2=300, loss2=gamma_loss(0.5)`.
   - Regularizador `loss_dust3r_w=0.01` con las pointmaps; `matching_conf_thr=5`; `shared_intrinsics` opcional.
- Lección: la parametrización "profundidad ancla por bloque + offsets predichos" reduce variables ×64 manteniendo detalle. Aplicable a nuestro BA en Rust.

---

## 3. MASt3R-SLAM (breve) [código: `MASt3R-SLAM/config/base.yaml`, `mast3r_slam/tracker.py`, `global_opt.py`, `matching.py`]
- Usa MASt3R por pares frame↔keyframe. Matching por **proyección iterativa** (`match_iterative_proj`, `max_iter=10`, `radius=3`, `dilation_max=5`) en el pointmap en lugar de NN global → muy barato.
- Tracking Sim(3) con Gauss-Newton + Huber (`huber=1.345`), error de **rayos** (`sigma_ray=0.003`) y distancia (`sigma_dist=10`) en modo no calibrado; con calibración, error píxel + log-depth.
- Fusión de pointmap por keyframe con media ponderada por confianza (`filtering_mode: weighted_pointmap`).
- Backend: grafo de keyframes, GN sobre rayos (`solve_GN_rays`), retrieval `k=3` para cierres de bucle, relocalización con `min_match_frac=0.3`.
- Lección: el **front-end ligero (proyección iterativa sobre pointmaps) + backend GN Sim(3)** es directamente portable a Rust/Metal. Nosotros tenemos ARKit como odometría, así que solo necesitamos el backend y la fusión.

---

## 4. MUSt3R (Naver)

### 4.1 Arquitectura [código: `must3r/model/decoder.py`, `feedback_mechanism.py`]
- Encoder DUSt3R (`Dust3rEncoder`). Decoder **simétrico único** (se elimina la asimetría vista1/vista2; la primera imagen recibe un embedding, las demás `image2_embed`).
- **Memoria por capa**: en cada bloque del decoder la imagen actual hace cross-attention a `current_mem[l]` (tokens de keyframes anteriores en esa capa). `memory_mode` ∈ {`norm_y`, `kv`, `raw`}: con `kv` se guardan K y V ya proyectados (2·D) → inferencia más barata.
- `make_mem_mask`: al actualizar memoria, una imagen no se atiende a sí misma.
- **Feedback**: `run_feedback_layers` suma a la memoria de todas las capas un offset calculado de la última capa (`single_mlp` inicializado a cero) → la memoria de capas bajas recibe información de alto nivel.
- Salidas: `pts3d` (frame de la memoria/mundo) y `pts3d_local` (frame cámara) + conf. La pose se obtiene por **Procrustes ponderado** entre ambos (`get_camera_pose` en `slam/model.py`: `roma.rigid_points_registration`, pesos `conf-1`) y la focal con `estimate_focal_knowing_depth` (Weiszfeld).

### 4.2 Pérdida [código: `must3r/engine/losses.py`]
- `Regr3D` con `norm_mode='?avg_dis'`, `loss_in_log` sobre puntos globales y locales, `sky_loss_value=2`, conf con α (ConfLoss estándar).

### 4.3 Receta [README l.250–270]
- Entrenamiento con `CausalMUSt3R`: bloques de 5 imágenes con máscara causal (paraleliza el entrenamiento de un modelo secuencial).
- `memory_num_views 20`, `memory_batch_views 5`, `min_memory_num_views 2`, `mem_dropout=0.1` (modo `temporary`), 100 épocas, warmup 10, bf16, 8 GPU, resoluciones 512×{384…160}. Dataloader garantiza que cada vista solape con al menos un keyframe en memoria.

### 4.4 Streaming/SLAM [código: `must3r/slam/model.py`]
- Selección de keyframes por **solapamiento 3D**: `get_overlap_score` (k-d tree sobre puntos de memoria, `keyframe_overlap_thr=0.15`, `min_conf_keyframe=1.5`, `overlap_percentile=70`).
- Memoria crece con los keyframes → memoria O(K·P) por capa; para secuencias muy largas hay que limitar `num_mem_imgs` (50 por defecto en `get_reconstruction.py`).

---

## 5. Spann3R

### 5.1 Arquitectura [código: `spann3r/spann3r/model.py`]
- Envuelve un DUSt3R completo (`self.dust3r = AsymmetricCroCo3DStereo.from_pretrained(...)`).
- `SpatialMemory`: keys = features del encoder (query de la vista nueva vs. keys de memoria), values = salida de un **memory/value encoder** de 6 bloques que codifica la pointmap predicha + features del decoder.
- `memory_read`: atención `softmax(q·k)` con umbral `attn_thresh=5e-4`; el resultado (`feat_fuse`) sustituye a la "vista 1" del decoder DUSt3R. Así DUSt3R pasa de pares a secuencia.
- Gestión: **working memory** de 5 frames (`work_mem_size=5`) + **long-term** hasta 4000 tokens (`long_mem_size`); `check_sim` descarta frames redundantes (`sim_thresh=0.95`); `memory_prune` elimina tokens con menor atención acumulada.

### 5.2 Pérdida y receta [código: `spann3r/spann3r/training.py`, `loss.py`]
- `ConfLoss_t(Regr3D_t(L21, norm_mode='avg_dis', fix_first=False), alpha=0.4)`.
- 224 px, 5 frames por muestra, 120 épocas, lr 5e-5, warmup 10, wd 0.05, AdamW β=(0.9,0.95), datasets Co3D, BlendMVS, ScanNet++, Habitat, ScanNet, ARKitScenes (10k muestras c/u).

### 5.3 Lección
- Memoria con poda por atención acumulada es simple y acotada. Pero la calidad depende del DUSt3R base y deriva en secuencias largas (no hay optimización global).

---

## 6. CUT3R (Continuous Updating Transformer)

### 6.1 Arquitectura [código: `CUT3R/src/dust3r/model.py`]
- `ARCroco3DStereo`: encoder CroCo ViT-L + decoder 12×768.
- **Estado recurrente** de `state_size=768` tokens (config real en `config/stage*.yaml`), inicializados con `register_tokens` y PE 2D (`_encode_state`).
- `_decoder`: en cada capa hay dos bloques en paralelo: `dec_blocks_state` (estado lee imagen) y `dec_blocks` (imagen lee estado) → **actualización bidireccional estado↔frame**. El estado nuevo sustituye al viejo (con `update_mask`; `reset_mask` permite reiniciar).
- `LocalMemory` (`pose_retriever`, `local_mem_size=256`): memoria de (feature global de imagen → token de pose) para inicializar el token de pose de cada frame.
- **Prior de cámara**: `_encode_ray_map` codifica un ray-map 6-canales (origen + dirección por píxel) con un encoder propio (`ray_enc_depth=2`) y **se suma** a los tokens de imagen. En entrenamiento `get_img_and_ray_masks` [código: `datasets/base/base_multiview_dataset.py`] usa p=[0.8 solo imagen, 0.15 solo ray-map, 0.05 ambos] → la red aprende también a "renderizar" una vista nueva desde una pose (query sin imagen).
- Heads: puntos en vista propia (`pts3d_in_self_view`, `conf_self`), puntos en el frame mundo (`conf`), pose (`pose_head`), RGB (`rgb_head`).

### 6.2 Pérdidas [código: `src/dust3r/losses.py`]
- `ConfLoss(Regr3DPose(L21, norm_mode='?avg_dis'), alpha=0.2) + RGBLoss(MSE)`.
- `compute_pose_loss`: `‖t̂−t‖ + ‖q̂−q‖` (sin pesos extra); normalización de escala conjunta para puntos/poses en no métricos.

### 6.3 Receta (4 etapas) [código: `config/stage1..4.yaml`]
| Etapa | Res. | Vistas | Épocas | lr | Notas |
|---|---|---|---|---|---|
| 1 | 224 | 4 | 100 | 1e-4 (warmup 10) | 15 datasets (Co3D, WildRGBD, ARKitScenes, ARKitScenesHighRes, ScanNet++, ScanNet, HyperSim, BlendedMVS, MegaDepth, MapFree, Waymo, VKITTI2, UnReal4K, TartanAir, DL3DV) |
| 2 | 512 multi-AR | 4 | 35 | 5e-6 | `Regr3DPoseBatchList` |
| 3 | 512 multi-AR | 4 | 40 | 1e-5 | 33 datasets (añade dinámicos: BEDLAM, PointOdyssey, Spring, HOI4D…), grad-ckpt |
| 4 | 512 | **32** | 10 | 1e-6 | **encoder congelado**, `long_context: True` |
- Curriculum: pocas vistas a baja res → alta res → **secuencias largas con encoder congelado**. Batch 16.

### 6.4 Streaming y deriva
- Coste por frame constante (estado fijo de 768 tokens) → memoria O(1) en N. Desventaja documentada en la literatura (y visible en el diseño): olvido y deriva en secuencias largas; no hay cierre de bucle.
- **Muy relevante para nosotros**: estado fijo + ray-map de cámara = modelo streaming que acepta poses (ARKit) como prior.

---

## 7. Fast3R (Meta)

### 7.1 Arquitectura [código: `fast3r/fast3r/models/fast3r.py`, `configs/model/fast3r.yaml`]
- Encoder CroCo ViT-L/16 (o DINOv2), decoder **global all-to-all**: concatena tokens de todas las vistas (`torch.cat(encoded_feats, dim=1)`) y aplica 12 bloques (24×1024 en `super_long_training`), FlashAttention.
- Identidad de vista: embedding sinusoidal 1-D de índice de imagen (`image_idx_emb`, 1000 posiciones). Con `random_image_idx_embedding=True` la vista 0 recibe índice 0 y las demás **índices aleatorios** de [1,999] (`_get_random_image_pos`) → generaliza a más vistas que las vistas de entrenamiento.
- Dos heads DPT: global (`head`) y local (`local_head`, `with_local_head`); en evaluación se usan los puntos locales + alineación.
- Variante `LlamaDecoder` (experimento).

### 7.2 Pérdida y receta [código: `configs/experiment/super_long_training/super_long_training.yaml`]
- `ConfLossMultiviewV2(Regr3DMultiviewV4(L21, norm_mode='avg_dis'), alpha=0.2)`.
- Init desde DUSt3R 512 DPT. 20 vistas por muestra, 512 multi-AR, AdamW lr 1e-4 β=(0.9,0.95), wd 0.05, warmup 10, coseno a 1e-6, 500 épocas máx, DeepSpeed, bs 1/GPU.
- Datos: Co3D, ScanNet++, ARKitScenes, Habitat, BlendMVS, MegaDepth (80k c/u).

### 7.3 Coste
- Atención O((N·P)²): con P≈768 tokens (512×384/16²) y N=20 → 15k tokens; N=200 → 150k tokens. Solo viable con FlashAttention en GPU grande. **Inviable en ANE**.

---

## 8. VGGT (Meta)

### 8.1 Arquitectura [código: `vggt/vggt/models/aggregator.py`, `vggt.py`, `heads/*`]
- Patch embed = **DINOv2 ViT-L/14 con registros** completo (`patch_embed="dinov2_vitl14_reg"`), img 518.
- `Aggregator`: `depth=24` pares de bloques `frame_blocks` + `global_blocks` (d=1024, 16 cabezas, `qk_norm=True`, RoPE2D freq 100, LayerScale 0.01). `aa_order=["frame","global"]`, `aa_block_size=1`.
  - frame: tokens con forma (B·S, P, C) → atención intra-imagen.
  - global: (B, S·P, C) → atención sobre todas las vistas.
- Tokens especiales por frame: **1 camera token + 4 register tokens**, con dos juegos de parámetros: uno para el primer frame (referencia) y otro para el resto (`slice_expand_and_flatten`). Los tokens especiales tienen posición RoPE 0.
- Se guardan las salidas de las capas `(4, 11, 17, 23)` concatenando frame‖global → `dim_in = 2·1024` para las heads.
- `CameraHead` [código: `heads/camera_head.py`]: trunk de 4 bloques sobre los camera tokens, **refinamiento iterativo 4 veces** con adaLN modulado por la pose previa (detach entre iteraciones), salida 9-D `absT_quaR_FoV` (t 3 + quat 4 + FoV 2).
- `DPTHead` depth (`output_dim=2`, act `exp`, conf `expp1` = 1+exp) y point (`output_dim=4`, act `inv_log` = sign·(e^|y|−1)).
- `TrackHead`: tracker estilo CoTracker/VGGSfM sobre features DPT (opcional).

### 8.2 Pérdidas [código: `vggt/training/loss.py`, `config/default.yaml`]
- Cámara: L1 sobre la codificación 9-D (comentario: "el paper usa smooth-L1, L1 es más estable"), por iteración con decaimiento `gamma=0.6^(n−i−1)`, pesos `T 1.0, R 1.0, FL 0.5`; peso total de cámara **5.0**.
- Depth/point: `regression_loss`: `loss_conf = γ·‖pred−gt‖·c − α·log(c)` con γ=1, **α=0.2**; + `loss_reg` sin conf; + **gradiente multiescala** (`gradient_loss_fn="grad"`, 4 escalas, también ponderado por conf) o `normal` (normales por producto cruz de vecinos); filtro de outliers por cuantil `valid_range=0.98`.
- Normalización GT [código: `train_utils/normalization.py`]: todo se expresa en el frame de la **primera cámara** y se divide por la **distancia media** de los puntos válidos; la red predice en ese espacio normalizado (no métrico).

### 8.3 Receta
- [código] Dataloader dinámico: `img_nums: [2, 24]`, `max_img_per_gpu: 48` (batch = 48/N), aspecto `[0.33, 1.0]`, escala `[0.8, 1.2]`, `ColorJitter(0.5,0.5,0.5,0.1, p=0.9)`, grayscale, `cojitter` (jitter compartido entre frames 30%), `get_nearby=True` (vistas cercanas). AdamW lr 5e-5 wd 0.05, warmup lineal 5% + coseno, bf16, clip 1.0 por módulo. El config público es de **fine-tuning** (aggregator congelado, solo Co3D).
- [paper] 160k iteraciones, 64 A100 ~9 días; ~17 datasets (Co3D, BlendedMVS, DL3DV, MegaDepth, Kubric, WildRGB, ScanNet, HyperSim, Mapillary, Habitat, Replica, MVS-Synth, PointOdyssey, Virtual KITTI, Aria Synthetic Env., Aria Digital Twin, y un dataset sintético tipo Objaverse). **No verificado en código.**

### 8.4 Coste
- [estimación] DINOv2-L ≈ 0.30B + aggregator 48 bloques × 12.6M ≈ 0.60B + heads (camera trunk en dim 2048 ≈ 0.2B, DPTs, tracker) ≈ **1.2B**.
- Tokens: 518×392 → 37×28 = 1036 tokens/frame. Global attention con N=24 → ~25k tokens. Memoria de activaciones crece O(N·P) y FLOPs de atención O((N·P)²).

---

## 9. π³ (Pi3) y Pi3X

### 9.1 Arquitectura π³ [código: `Pi3/pi3/models/pi3.py`]
- Encoder `dinov2_vitl14_reg`; decoder de **36 bloques** `BlockRope` d=1024 (`decoder_size='large'`; existen `base` 24×768 y `small` 24×384), capas pares = frame, impares = global.
- **Sin camera token ni vista de referencia**: 5 register tokens idénticos para todas las vistas → la red es **equivariante a permutaciones**. Salidas en el frame "propio" de cada vista; la referencia global es arbitraria (las pérdidas son relativas).
- Tres decoders ligeros separados (`point_decoder`, `conf_decoder`, `camera_decoder`, `TransformerDecoder`) sobre la concatenación de las dos últimas capas (in_dim 2·1024).
- `LinearPts3d` para puntos locales: xy y z con `z = exp(z)` → `local_points = [xy·z, z]` (parametrización de **rayo × profundidad**).
- `CameraHead` [código: `layers/camera_head.py`]: ResConv + pooling → rotación **9-D ortogonalizada por SVD** + traslación; pose c2w.

### 9.2 Pi3X [código: `Pi3/pi3/models/pi3x.py`, `layers/prope.py`, `layers/conv_head.py`]
- Head **convolucional** (elimina artefactos de rejilla del head lineal por parche).
- **Inyección de priors** (`use_multimodal`):
  - Depth: copia del encoder DINOv2 con `PatchEmbed` de 2 canales [depth normalizada, máscara] + `depth_emb`; se **suma** a los tokens de imagen.
  - Rayos/intrínsecos: `ray_embed` (patch-embed 2 canales: x/z, y/z), **inicializado a cero** (no perturba el modelo preentrenado al inicio).
  - Poses: 5 `PoseInjectBlock` con **PRoPE** (Projective Positional Encoding: atención con matrices de vista y K) insertados tras las capas globales `[1, 9, 17, 25, 33]`; máscara de atención para que solo interactúen vistas con pose; requiere ≥2 vistas con pose (pose relativa).
  - Normalización: poses relativas a la primera, depth normalizado por la media y traslaciones divididas por la misma escala.
  - Dropout de priors en entrenamiento: `mask_add_* = rand < p`.
- **Escala métrica**: `metric_token` + `ContextOnlyTransformerDecoder` sobre todos los tokens → `metric = exp(linear)`, multiplica puntos y traslaciones.
- `rays` normalizados devueltos → intrínsecos implícitos.

### 9.3 Pérdidas [código: `Pi3-training/pi3/models/loss.py`, `pi3x_dirty_training/pi3x_loss.py`]
- **Alineación de escala óptima** pred→GT (`align_points_scale`, sobre ~4096 puntos submuestreados `prepare_ROE`), después **L1** sobre puntos locales con peso `1/z` (`weights = 1/max(z, 0.1·media)`) → más peso a lo cercano (bueno para objetos pequeños).
- **Normal loss** (4 productos cruz por celda, ángulo clamp [1°, 90°], smooth β=3°, excluye bordes `depth_edge(rtol=0.03)`), solo en datasets de alta/media calidad.
- Global points loss opcional.
- Cámara (`CameraLoss`): poses **relativas de todos los pares** i≠j; traslación Huber δ=0.1 con peso α=100, rotación = ángulo geodésico; peso total 0.1.
- Confianza: π³ → BCE contra máscara binaria `err < 0.02`; **Pi3X → BCE contra objetivo continuo `exp(−50·err)`** + cielo (Segformer) a 0; peso 0.05. Confianza calibrada como probabilidad (sigmoid).
- Pi3X añade: L1 de rayos, depth loss, **sparse depth loss** (depth dispersa), metric loss `(log1p(m̂) − log1p(m))²`; cámara con `trans_weight=10, rot_weight=0.1`.

### 9.4 Receta [código: `Pi3-training/configs/*`]
- **Init desde VGGT** (`load_vggt: true`): encoder ← `aggregator.patch_embed`, decoder par/impar ← `frame_blocks`/`global_blocks` intercalados (`pi3_training.py` l.155–174). Encoder congelado (`freeze_encoder: true`).
- 3 etapas: low-res 224 (`max_img_per_gpu: 64`) → high-res (100k–255k píxeles, aspecto [0.5, 2.0], 24 img/GPU) → **solo confianza** (20 épocas, resto congelado). `image_num_range [2, 24]`, AdamW lr 5e-5, wd 0.05, β=(0.9,0.95), bf16, clip 1.0, `clip_loss 10`, 80 épocas × 800 iters.
- Lista de datasets completa: no verificada (el config de datos es un `example.yaml`).

---

## 10. MapAnything (Meta)

### 10.1 Arquitectura [código: `mapanything/models/mapanything/model.py`, `configs/model/*`]
- Encoder: **DINOv2-Giant, solo 24 primeras capas** (`keep_first_n_layers: 24`); las capas 24–40 se usan para **inicializar** el transformer multivista (`aat_init_w_dinov2_vitg_layers_24_to_40.pth`). Idea elegante: el "aggregator" arranca de pesos DINO, no aleatorios.
- Info-sharing: `alternating_attention`, 16 capas d=1536, 24 cabezas, `distinguish_ref_and_non_ref_views: True` (embedding de vista de referencia), intermedios `[7, 11]`, register tokens del encoder.
- **Encoders de priors** (todos se suman a los tokens de imagen y luego `fusion_norm_layer` LayerNorm):
  - `ray_dirs_encoder` (`dense_rep_encoder`, 3 canales) — intrínsecos como rayos.
  - `depth_encoder` (1 canal): depth-along-ray **normalizada por vista** y en escala log (`apply_log_to_norm`); + `depth_scale_encoder` con `log(norm_factor)` (solo si es métrica).
  - `cam_rot_encoder` (quat 4) + `cam_trans_encoder` (t normalizada en frame de la vista 0) + `cam_trans_scale_encoder` (log escala) — vectores globales.
- Heads (`dpt_pose_scale`): DPT → **rayos + depth-along-ray + confianza + máscara no ambigua**; pose head (ResConv, quat); **scale head** desde un token de escala → factor métrico global.
- Salida "factorizada": `X = s · (R·(d·r) + t)`.

### 10.2 Pérdidas [código: `configs/loss/overall_loss_highpm_plus_rel_pose.yaml`, `train/losses.py`]
```
ConfAndExcludeTopNPercentPixelLoss(
  FactoredGeometryScaleRegr3DPlusNormalGMLoss(
    RobustRegressionLoss(alpha=0.5, scaling_c=0.05), norm_mode='avg_dis',
    depth_type_for_loss='depth_along_ray', loss_in_log=True,
    compute_absolute_pose_loss, compute_pairwise_relative_pose_loss, compute_world_frame_points_loss,
    pesos: cam_frame_points 0.1, depth 0.1, ray_dirs 0.1, quats 0.1, trans 0.1, scale 0.1,
           world_frame_points 1.0, normal 0.3, gm (gradient matching) 0.3 (normal/GM solo en sintéticos)),
  conf_alpha=0.2, top_n_percent=5 (excluye el 5% peor en datos reales), ...)
+ 0.03 * NonAmbiguousMaskLoss(BCELoss())
```
- `RobustRegressionLoss` = pérdida robusta general de Barron (α=0.5, c=0.05).
- `compute_gradient_matching_loss` (multiescala, 4) tipo MiDaS.
- Variante sin conf para la etapa 2.

### 10.3 Receta [código: `bash_scripts/train/main/*.sh`, `configs/model/task/aug_training.yaml`]
- 13 datasets en formato WAI: ASE, BlendedMVS, DL3DV-10K, Dynamic Replica, MPSD, MegaDepth, MVS-Synth, Parallel Domain 4D, SAIL-VOS 3D, ScanNet++ v2, Spring, TartanAirV2-WB, UnrealStereo4K (≈315k muestras/época c/u en la config de 13 datasets).
- Etapas: (1) 4 vistas, 100 épocas, warmup 10, 64 GPU (8 nodos), 36 img/GPU, lr 2e-4 (encoder 1e-5) → (2) 24 vistas, 60 épocas, sin conf → (3) 24 vistas, **solo heads** (`finetune_heads_only`) con conf, 30 épocas.
- **Probabilidades de priors** (aug_training): `overall_prob 0.9`, `dropout_prob 0.05` por vista, `ray_dirs_prob 0.5`, `depth_prob 0.5`, `cam_prob 0.5`, `sparse_depth_prob 0.5` con `sparsification_removal_percent 0.9` (quita 90% de la depth → simula LiDAR/SfM disperso), `depth_scale_norm_all_prob 0.05`, `pose_scale_norm_all_prob 0.05`.
- Resolución 518 multi-AR.

### 10.4 Lección
- Es el **modelo de referencia más alineado con nuestro caso**: imágenes + intrínsecos + depth dispersa/densa + poses métricas → geometría métrica refinada. Su factorización y su esquema de dropout de priors son la base de nuestro diseño.

---

## 11. HunyuanWorld-Mirror (WorldMirror 1.x) y WorldMirror 3 / Delta3R (Tencent)

### 11.1 WorldMirror 1.x [código: `HunyuanWorld-Mirror/src/models/models/visual_transformer.py`, `worldmirror.py`, `utils/priors.py`]
- Estructura VGGT: DINOv2-L/14 reg + 24 frame + 24 global (d=1024), cam token + 4 registros con versión "primer frame".
- **Priors (`condition_strategy=["token","pow3r","token"]`)**:
  - Pose: `pose_embed` MLP(7→1024) → **1 token extra por vista** (quat+t tras `normalize_poses` a cubo unidad con padding 0.1).
  - Depth: `depth_embed` patch-embed conv+mlp de 1 canal, **sumado a los patch tokens** (estilo Pow3R); depth normalizada a [0,1] con percentiles 1–99 por imagen.
  - Intrínsecos: `ray_embed` MLP(4→1024) sobre `[fx/w, fy/h, cx/w, cy/h]` → token extra.
  - `patch_start_idx = 1 + 4 + 1 + 1`. Si no hay prior, se inserta un token cero.
- `cond_flags` aleatorios en entrenamiento (`training/wrapper.py`: `random.randint(0,1)` por modalidad o probabilidades configurables). En validación evalúa nocond / con cada prior / todos.
- Heads DPT: cámara, pts (`inv_log+expp1`), depth (`exp+expp1`), **normales** (`norm+expp1`), y **3DGS** (gs_head + rasterizador gsplat).

### 11.2 Pérdidas y receta [código: `training/configs/wrapper/worldmirror.yaml`, `train/stage1|2.yaml`]
- Pesos `[Camera 5.0, Point 1.0, Depth 1.0, Normal 1.0, GSDepth 0.1, RenderMSE 1.0, Perceptual 0.05, RenderDepth 0.1]`; point/depth = regresión con conf (γ=1, α=0.2, cuantil 0.98) con pérdida de normal o gradiente (igual que VGGT); normales con pérdida `AL` (angular).
- AdamW β=(0.9,0.95), grupos lr: patch embed 2e-5, backbone 1e-4, **nuevos módulos 2e-4** (priors, normal, GS), wd 0.1, coseno con `eta_min_ratio 0.1`, 100k pasos, bf16.
- Etapa 1 sin GS (geometría) → etapa 2 solo GS (resto congelado). Datos: `max_images_per_gpu 24`, 100k–250k píxeles, aspecto [0.5, 2.0]. El config público solo incluye HyperSim como ejemplo; la lista completa no está verificada.

### 11.3 WorldMirror 3 y Delta3R [página del proyecto; **sin código publicado** — el repo `Wang-pengfei/WorldMirror-3` solo contiene README y assets]
- WM3: 24 bloques alternantes = 7 "register" (atención global solo entre 19 tokens especiales por vista: 1 cámara + 16 registros + 2 priors opcionales, con sincronización global en ℓ∈{1,4,7}), 10 globales densos y 7 **sparse 3D** en los que cada parche atiende solo a su **ventana de curva de Hilbert 3D** (W=4096→2048) + los tokens especiales globales. El enrutado usa geometría estimada en capas intermedias (probes en ℓ=16 y ℓ=20). Coste O(NPW + N²MP) en lugar de O(N²P²). Reportan 2000+ frames en una GPU (64.4 GiB), −74% memoria total en entrenamiento frente a 24 capas globales. Priors intr./extr. como tokens.
- Delta3R: streaming con **Frame-wise Delta Attention** (estado de memoria actualizado una vez por frame con regla delta y "write strength" μ=sigmoid(Wx) por token) + **Anchored Sliding-window Attention** (frames ancla + ventana reciente); pico de 11.9 GiB constante hasta 10.000 frames; modo VO con alineación Sim(3) de ventanas solapadas y cierre de bucle; supervisión de cámara intermedia (ICS) en L13.
- **Lección clave**: nosotros tenemos la geometría **antes** de la red (ARKit + LiDAR), así que el enrutado 3D de WM3 se puede calcular gratis desde los sensores (sin probes), y la memoria tipo Delta3R es el patrón correcto para escaneos largos.

---

## 12. Depth Anything 3 (solo aspecto multivista)
[código: `Depth-Anything-3/src/depth_anything_3/model/dinov2/vision_transformer.py`, `configs/da3-small.yaml`, `cam_enc.py`]
- Un **único ViT DINOv2** donde, a partir de `alt_start`, las capas impares son globales (cross-view) y las pares locales; RoPE y QK-norm activados a partir de la misma capa. DA3-Small: ViT-S, `alt_start: 4`, `out_layers [5,7,9,11]`, head `DualDPT` (depth + rayos) de 64 features.
- Selección automática de vista de referencia antes de la primera capa global (`select_reference_view`, estrategia `saddle_balanced`) y reordenamiento.
- `CameraEnc`: pose 9-D (como VGGT) → token de cámara; permite inyectar poses conocidas.
- **Es la prueba de que un ViT-S (≈22M en backbone) con alternancia tardía funciona como modelo multivista** → la plantilla de tamaño correcto para el Neural Engine.

---

## 13. Comparativa transversal

### 13.1 Pérdidas
| Componente | DUSt3R/MASt3R | VGGT | π³/Pi3X | MapAnything | WorldMirror |
|---|---|---|---|---|---|
| Regresión geométrica | L2-euclídea sobre pointmap normalizado (`avg_dis`; `?` = métrico sin normalizar) | ‖·‖ en espacio frame-0/dist. media | L1 tras **alinear escala**, peso 1/z | Barron robusto (α=.5,c=.05) en log, factorizado | como VGGT |
| Confianza | `ℓ·c − α log c`, c=1+e^x, α=0.2 | igual, α=0.2, también en gradientes | BCE con objetivo `exp(−50·err)` (Pi3X) | conf α=0.2 + excluir top-5% | como VGGT |
| Gradiente/normales | — | grad multiescala o normales | normal loss angular smooth | normal 0.3 + GM 0.3 (sintéticos) | normal head + AL |
| Cámara | — (vía alineación) | L1 9-D, 5.0, iterativo γ=0.6 | **relativa todos-los-pares**, Huber t + geodésica R | abs + relativa por pares, 0.1 | 5.0 |
| Métrica | `?avg_dis` | no | metric token, `(log1p)²` | scale token | no |

### 13.2 Escalado con N vistas
| Esquema | Memoria | Cómputo | Comentario iPhone |
|---|---|---|---|
| Pares (DUSt3R/MASt3R) | O(1) por par | O(N²) pares | Sólo con grafo disperso y modelo pequeño |
| Global all-to-all (Fast3R) | O(N·P) activ., O((NP)²) atención | O((NP)²) | No |
| Alternante (VGGT, π³, MapAnything, DA3) | O(N·P) | O(N·P²) frame + O((NP)²) global | Sí si N·P ≤ ~4–6k tokens |
| Estado fijo (CUT3R) | O(S) | O(P·S) por frame | **Sí**, ideal ANE (forma estática) |
| Memoria creciente (MUSt3R, Spann3R) | O(K·P) | O(P·K·P) | Sí con K acotado y poda |
| Sparse 3D (WM3) | O(N·P·W) | O(NPW) | Sí, pero el gather disperso va mejor en Metal que en ANE |

---

## 14. Qué es imposible en iPhone y qué se puede encoger

- **Imposible** (A17/A18/A20 Pro, 8–12 GB RAM, ANE ~35–38 TOPS fp16 [dato público de Apple, no del código]): modelos de 1B+ params en fp16 (2.4 GB solo pesos, más activaciones), atención global sobre >10k tokens, resolución 518 con N=24 vistas (~25k tokens), optimizadores globales tipo `sparse_ga` con cientos de pares en tiempo real, Segformer/DPT gigantes en paralelo.
- **Encogible**:
  - Backbone ViT-L/G → ViT-S/B destilado (DA3-Small y DUNE demuestran el camino).
  - Atención global → (a) global solo en 4–6 capas tardías (DA3: desde la 4 de 12), (b) solo sobre tokens especiales/registros (capas "register" de WM3), (c) cross-attention a un **estado fijo** (CUT3R) o memoria de keyframes acotada (MUSt3R).
  - Resolución: entrada RGB 1920×1440 → 336×252 (24×18 = 432 tokens con patch 14) para la red; detalle fino recuperado con head conv guiado por la imagen y el LiDAR a resolución mayor.
  - Heads DPT pesados → head conv ligero (Pi3X `conv_head`), features 64 (DA3-Small).
  - Rotación por SVD (π³) → cuaternión/6-D en red; SVD/Procrustes en Rust/Accelerate.

---

## 15. Lecciones para nuestro modelo en iPhone

### 15.1 Diseño propuesto ("E3D-MV", nombre de trabajo), por prioridad

**P0 — Entradas y priors (la mayor ventaja que tenemos frente a todos estos modelos)**
1. Por frame: RGB redimensionado a 336×252 (ANE-friendly, forma fija), **LiDAR 256×192 + confianza ARKit** (0/1/2), intrínsecos ARKit, pose ARKit 6DoF.
2. Inyección de priors combinando lo mejor de cada uno:
   - Depth: patch-embed de **3 canales [log-depth normalizada, máscara válida, confianza LiDAR]** sumado a los patch tokens (MapAnything/Pi3X/WorldMirror), **pesos inicializados a cero** (Pi3X) para no destruir el backbone preentrenado. Normalización por vista con `log(norm_factor)` codificado aparte como escala métrica (MapAnything `depth_scale_encoder`), porque el LiDAR es métrico.
   - Intrínsecos: **ray-map** denso (2–3 canales) sumado (MapAnything/Pi3X), no un token de 4 valores (WorldMirror): conserva distorsión/pp.
   - Poses: relativas a un keyframe ancla, **PRoPE en las capas globales** (Pi3X `PoseInjectBlock`) o ray-map de Plücker 6-D (CUT3R). PRoPE es preferible porque es relativo e invariante al frame mundo; implementable con matmuls 4×4 (ANE-ok).
3. Dropout de priors en entrenamiento con las probabilidades de MapAnything (`overall 0.9`, cada prior 0.5, `dropout_prob 0.05` por vista, depth dispersa 50% con 90% eliminado), más **ruido realista de ARKit**: deriva de pose (random walk), jitter de rotación, errores de escala ±1–2%, LiDAR con huecos en superficies oscuras/especulares, multipath en bordes y la confianza baja asociada.

**P0 — Backbone y fusión**
4. Backbone ViT-S/14 (≈22M) o ViT-B/14 (≈86M) con registros, inicializado desde DINOv2 (o desde DA3-Small). Capas 0–3 solo frame (cacheables por frame: se ejecutan **una vez** al capturar). Capas 4–11 alternantes frame/global como DA3, con global **restringida** (ver 15.2).
5. Inicializar los bloques globales a partir de pesos de capas DINO (truco de MapAnything) o de los `global_blocks` del teacher si coinciden dimensiones (truco π³←VGGT).
6. Tokens especiales: 1 camera token + 4 registros por vista. Elegir **referencia = keyframe ancla** (tenemos poses, así que no necesitamos la equivarianza de π³; pero sí sus pérdidas relativas).

**P0 — Salidas**
7. Salida factorizada (MapAnything/π³): por píxel **corrección residual de log-depth respecto al LiDAR** (`log d = log d_LiDAR_upsampled + Δ`; donde no hay LiDAR, depth absoluta), rayos (opcional, para validar intrínsecos), **confianza calibrada** (sigmoid, Pi3X) y normales (opcional, WorldMirror/π³ normal loss).
8. Por vista: **corrección de pose** `δξ ∈ se(3)` pequeña respecto a ARKit, desde el camera token con 2–4 iteraciones de refinamiento con adaLN (VGGT `CameraHead`), + incertidumbre de pose (log-varianza) para ponderar el BA en Rust.
9. Escala: no hace falta scale token si hay LiDAR; mantenerlo solo para frames sin LiDAR (modo fallback) — idea MapAnything/Pi3X.

**P1 — Streaming**
10. Procesamiento por **ventanas** de N=4–8 frames (keyframes por solape 3D estilo MUSt3R `keyframe_overlap_thr`) + **estado fijo** de S=128–256 tokens (CUT3R `state_size`, Delta3R FDA) que se actualiza una vez por ventana; las capas globales hacen cross-attention ventana↔estado. Forma estática → ANE.
11. Anclas: mantener 2–4 keyframes ancla en el estado (Delta3R ASA).
12. La deriva **no** se corrige en la red: cada ventana se alinea Sim(3)/SE(3) con ARKit + correspondencias, y el backend Rust ejecuta un BA/pose-graph con factores ponderados por la confianza (MASt3R-SLAM `solve_GN_rays`, MASt3R-SfM coarse 3D → fine 2D). Para "jornadas"/secciones: cada sección es un submapa con su propio estado; se unen con pose-graph y con los **puntos de control** (targets/AprilTags tipo GCP) como factores absolutos.

**P1 — Atención dispersa geométrica (adaptación de WM3)**
13. Como tenemos depth+pose antes de la red, calcular para cada parche su punto 3D (LiDAR + ARKit) y agrupar parches de todas las vistas por **voxel/curva de Hilbert 3D**; la atención global de las capas tardías se limita a esos grupos + tokens especiales. Implementación: el agrupamiento (sort por código Morton/Hilbert) en Metal/Rust, la atención por bloques de tamaño fijo en Core ML (bloques padded → forma estática).

**P2 — Extras**
14. Descriptores locales 16–24-D (MASt3R) para emparejamiento entre secciones/jornadas y relocalización.
15. Head de tracking (VGGT) solo si se necesita para objetos pequeños; probablemente sustituible por los descriptores.

### 15.2 Presupuesto de cómputo (objetivo)
| Configuración | Tokens/vista | Vistas | Tokens globales | Comentario |
|---|---|---|---|---|
| Ventana tiempo real | 432 (336×252/14²) | 4 + estado 256 | ~2k | ViT-S: decenas de ms en ANE [estimación, a medir] |
| Refinado offline en el dispositivo | 432–972 | 8–16 | 3.5k–15k | Solo con atención dispersa 3D o por ventanas |
| Objetos pequeños | 972 (504×378) | 8 | ~8k | Recorte alrededor del objeto (ROI), más resolución |

### 15.3 Pérdidas para nuestro modelo
- Geometría: Barron robusto (α=0.5) en **log-depth métrica** (no normalizar: GT métrico, como `?avg_dis`), peso extra cercano (1/z de π³) para objetos pequeños; puntos en mundo (peso 1.0 como MapAnything) para coherencia multivista.
- Gradiente multiescala (VGGT/MapAnything GM) + normales angulares (π³: clamp 1°–90°, β=3°, sin bordes) → planos de habitaciones/edificios limpios.
- Confianza: BCE con objetivo continuo `exp(−err/β)` (Pi3X) con β en metros ligado a la tolerancia del levantamiento (p. ej. β=1 cm en interiores); excluir top-5% en datos reales (MapAnything); etapa final dedicada solo a la confianza (π³, MapAnything).
- Pose: pérdida **relativa por pares** (π³) sobre la pose corregida (Huber δ pequeño en traslación + geodésica en rotación) y L1 sobre `δξ` contra la corrección GT (ARKit vs. GT de BA/escáner).
- Consistencia: reproyección entre vistas de los depths predichos (fotométrica + geométrica) en datos propios sin GT denso.

### 15.4 Receta de entrenamiento (adaptada)
1. Curriculum de vistas y resolución (todos lo hacen): 2–4 vistas a 224 → 4–8 a 336 → ventanas+estado con 16–32 frames y encoder congelado (CUT3R etapa 4) → etapa de confianza.
2. Batch dinámico por número de imágenes (`max_img_per_gpu`, VGGT/π³), aspectos variados pero entrenando también la forma fija de despliegue 4:3.
3. Datos prioritarios con LiDAR/ARKit reales: **ARKitScenes** (incluye LiDAR + poses ARKit + láser Faro de alta precisión), ScanNet++ (iPhone + DSLR + láser), y sintéticos con GT perfecto (HyperSim, ASE, TartanAir, MVS-Synth) a los que se les **simula** el LiDAR y la pose ARKit. Más **capturas propias** con GT de estación total/escáner terrestre y GCPs.
4. AdamW β=(0.9,0.95), wd 0.05, lr 1e-4 nuevos módulos / 1e-5 backbone (MapAnything/WorldMirror), warmup + coseno, bf16, clip 1.0.
5. Entrenamiento con conocimiento de cuantización (QAT/palettización 4–6 bits) en la última etapa.

### 15.5 Plan de destilación (teachers grandes → student pequeño)
| Teacher | Qué destilar | Cómo |
|---|---|---|
| **MapAnything** (con priors) | Depth/rayos/pose métricos condicionados a LiDAR+ARKit | Pseudo-GT denso en nuestras capturas: alimentarlo con nuestros priors reales; es el teacher más parecido a nuestra tarea |
| **Pi3X** (con priors, conf continua) | Puntos locales, poses relativas, **confianza calibrada** | Pseudo-GT + destilación de la confianza (KL entre sigmoid) |
| **VGGT** | Poses y depth sin priors, features intermedias | **Feature distillation**: alinear tokens del student (capas 7/11) con los del teacher (capas 11/23) mediante proyector lineal + coseno |
| **DA3-Giant/Large** | Detalle fino de depth (bordes) | Pseudo-depth monocular/multivista para la pérdida de gradiente |
| **MASt3R** | Descriptores locales | InfoNCE contra correspondencias del teacher |
| **WorldMirror 1.x** | Normales | Pseudo-normales para la pérdida angular |
| Pipeline offline (COLMAP/GLOMAP + MVS con init ARKit, o el propio `sparse_ga`) | GT geométrico "fuerte" | Fusión de teachers + BA = etiquetas de máxima calidad |

Pasos:
1. **Generar pseudo-etiquetas offline** sobre un gran corpus de capturas propias de iPhone (RGB + LiDAR + ARKit) en GPU: ensamble de teachers, fusionado con BA, filtrado por consenso (solo píxeles donde ≥2 teachers y el LiDAR coinciden dentro de tolerancia) → la confianza del ensemble también se destila.
2. Mezclar datos con GT real (ARKitScenes/ScanNet++ con láser) y pseudo-GT (~50/50), ponderando pseudo-GT por su confianza.
3. Destilación de features en las etapas tempranas (acelera la convergencia del ViT-S), luego solo salidas.
4. Destilar el comportamiento streaming: el teacher procesa la ventana completa (offline, todas las vistas), el student solo ve ventana + estado → aprende a imitar la reconstrucción global con memoria acotada.
5. Validar en dispositivo: error absoluto en mm contra estación total/GCPs, no solo AbsRel.

### 15.6 Reglas de despliegue Core ML / Neural Engine
- Dividir en 3 modelos: (a) **encoder por frame** (capas 0–3 + embeddings de priors; se ejecuta al capturar, resultados cacheados), (b) **fusión multivista** (capas alternantes + estado; formas enumeradas N∈{4,8}), (c) **heads** (conv, fp16). Postproceso (Procrustes, Sim(3), BA, TSDF/fusión) en Rust + Metal/Accelerate.
- Evitar en red: SVD, ordenamientos, gathers dinámicos, formas variables, `torch.where` complejos; RoPE expresado como mult/add elementales; atención en bloques ≤ ~1–2k tokens; LayerNorm en fp16 con cuidado (escala de activaciones: LayerScale pequeño como VGGT `init_values=0.01`).
- Cuantización de pesos (palettización 4–6 bits) para el backbone; heads en fp16.

### 15.7 Riesgos y puntos no verificados
- Cifras de entrenamiento de VGGT (iteraciones, GPUs, lista de datasets) y parámetros exactos de todos los modelos: **no verificados en código** (estimados o del paper).
- WorldMirror 3 / Delta3R: **sin código**; todo viene de las páginas del proyecto (sin params, sin datos de entrenamiento, sin top-k).
- Listas completas de datasets de π³ y WorldMirror 1.x no están en los configs públicos.
- La latencia real en ANE de la propuesta debe medirse con prototipos (Core ML Tools + Instruments); las estimaciones de esta sección son orientativas.
