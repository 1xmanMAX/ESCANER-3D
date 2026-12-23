# 01 — Estimación y completado de profundidad: análisis de código y lecciones para ESCANER-3D

> Estudio de ingeniería (diciembre 2026). Objetivo: aprender cómo construyen y entrenan sus modelos los
> proyectos de referencia para diseñar **nuestro propio** modelo de profundidad LiDAR+RGB para iPhone
> (A17/A18/A20 Pro, Neural Engine vía Core ML, Metal, núcleo Rust). La licencia no se tiene en cuenta
> aquí: se estudian ideas para reimplementarlas.
>
> Código leído (clones superficiales, no ejecutados) en `/tmp/claude-0/s/139841595210/scratchpad/ext/`:
> `PromptDA`, `Depth-Anything-V2`, `Depth-Anything-3`, `Video-Depth-Anything`, `MoGe` (v1/v2/v3),
> `ml-depth-pro`, `Metric3D`, `UniDepth`, `Marigold`, `DSINE`, `StableNormal`.
> Papers leídos (texto extraído de arXiv / página del proyecto): PromptDA (CVPR'25 + supl.), PromptDA++
> (`PromptDA/assets/paper.pdf`), DA-V2 (2406.09414), DA3 (2511.10647), Video Depth Anything (2501.12375),
> MoGe-2 (2507.02546), Depth Pro (2410.02073), UniDepthV2 (2502.20110).
>
> Convención: las rutas de código son relativas a ese directorio `ext/`. **[código]** = verificado en el
> código; **[paper]** = solo en el paper (el código de entrenamiento no está publicado o no lo cubre);
> **[no verificado]** = no encontrado, se indica explícitamente.

---

## 0. Resumen ejecutivo

| Proyecto | Entrada extra | Salida | Backbone / decoder | Código de entrenamiento | Relevancia para nosotros |
|---|---|---|---|---|---|
| **PromptDA** | LiDAR 192×256 (1 canal) | profundidad métrica (normalizada min-max por el LiDAR) | DINOv2 + DPT con fusión del prompt en los 4 niveles | **No publicado** (solo inferencia) | ⭐⭐⭐ base directa |
| Depth Anything V2 | — | disparidad afín-invariante (rel.) / métrica `sigmoid·max_depth` | DINOv2 + DPT | Solo fine-tune métrico (`metric_depth/train.py`) | ⭐⭐⭐ receta teacher→student |
| Depth Anything 3 | N vistas, poses+intrínsecos opcionales | profundidad (exp) + confianza + rayos/poses | DINOv2 con atención local/global alternada + DualDPT | **No publicado** | ⭐⭐⭐ multi-vista con poses ARKit |
| Video Depth Anything | 32 fotogramas | disparidad afín-invariante, consistente en el tiempo | DA-V2 congelado + cabeza DPT temporal | Solo las pérdidas (`loss/loss.py`) | ⭐⭐ estabilidad temporal |
| MoGe-1/2(/3) | FOV opcional | nube de puntos afín-invariante + escala métrica + normales + máscara | DINOv2 + neck/cabezas conv con UV | **Sí, completo** | ⭐⭐⭐ pérdidas y datos reales refinados |
| Depth Pro (Apple) | focal opcional | profundidad inversa canónica + FOV | 2× ViT-L (parches multi-escala) + decoder multirres | No publicado | ⭐⭐ receta de nitidez (currículum) |
| Metric3D v2 | intrínsecos (espacio canónico) | profundidad métrica + normales + confianza | DINOv2-reg + DPT + ConvGRU (RAFT) | **Sí** (reimplementado) | ⭐⭐ espacio canónico, pérdidas profundidad-normal |
| UniDepth V2 | cámara opcional | log-profundidad métrica + cámara + incertidumbre | DINOv2 + decoder con atención condicionada a rayos | **Sí** | ⭐⭐ pérdida EG-SSI, incertidumbre |
| Marigold | — | profundidad afín (difusión) | SD2 latente | Sí | ⭐ (no apto para móvil) |
| DSINE / StableNormal | intrínsecos (DSINE) | normales | EfficientNet+ConvGRU / SD+ControlNet | DSINE sí | ⭐ normales para regularizar malla |

**Conclusión principal:** la mejor base para el iPhone es la familia **DINOv2-S + DPT con fusión
multi-escala del LiDAR (PromptDA)**, entrenada con la **receta de datos** que se repite en todos los
buenos proyectos: *teacher grande entrenado solo con sintético → pseudo-etiquetas densas → alineadas
a la medida métrica real (LiDAR/TSDF) → student pequeño*, con pérdidas de **gradiente/borde** solo
donde la etiqueta es nítida, y **trimming** del 10–20 % de los píxeles con más error en datos reales.

---

## 1. Prompt Depth Anything (PromptDA, CVPR 2025) y PromptDA++

### 1.1 Arquitectura [código]
- `promptda/promptda.py::PromptDA`: backbone DINOv2 cargado localmente (`torchhub/facebookresearch_dinov2_main`),
  `patch_size=14`, `use_clstoken=False`, `output_act='sigmoid'`.
- Capas intermedias por tamaño (`promptda/model/config.py`): ViT-S `[2,5,8,11]`, features 64,
  `out_channels [48,96,192,384]`; ViT-L `[4,11,17,23]`, features 256. Parámetros (README): **S 25,1 M, L 340 M**.
- Decoder `promptda/model/dpt.py::DPTHead`: DPT clásico (proyección 1×1, `ConvTranspose2d` ×4/×2,
  identidad, conv stride 2 → 4 escalas; `refinenet4..1`; `output_conv1` → interpolación bilineal a
  `patch·14` → `output_conv2` → **sigmoide**).
- **Fusión del prompt** (`promptda/model/blocks.py::FeatureFusionDepthBlock`): en cada uno de los 4
  bloques de fusión, el LiDAR normalizado (1 canal) se **reescala bilinealmente** a la resolución del
  bloque y pasa por `resConfUnit_depth` = Conv3×3(1→F) → ReLU → Conv3×3 → ReLU → **Conv3×3 inicializada a cero**
  (`zero_module`), y se **suma** a la salida del bloque antes del upsample. Al inicio el modelo es
  idéntico a Depth Anything (ControlNet-style zero-init). El paper dice "1×1 conv" para la proyección
  zero-init; el código usa 3×3 — discrepancia menor.
- **Normalización del prompt** (`PromptDA.normalize`): `min/max` por imagen con `torch.quantile(…,0.)`
  y `(…,1.)` sobre **todos** los píxeles (incluidos los inválidos = 0); la salida sigmoide se
  desnormaliza con el mismo `min/max` (`denormalize`). → La salida está **acotada al rango del LiDAR
  del fotograma**: nada más cerca que el mínimo ni más lejos que el máximo.
- Entrada RGB: `io_wrapper.load_image` redimensiona con `max_size=1008` múltiplo de 14 (`INTER_AREA`).

### 1.2 Pérdidas [paper]
- Datos reales ScanNet++: **pérdida de borde** `L_edge = L1(D_gt, D̂) + λ·L_grad(D_pseudo, D̂)`, con
  `L_grad = |∂x(D̂−D_pseudo)| + |∂y(D̂−D_pseudo)|`, **λ = 0,5**. `D_gt` = profundidad renderizada de la malla
  FARO (buena en planos, mala en bordes/huecos); `D_pseudo` = profundidad renderizada de **Zip-NeRF**
  (buenos bordes, mala en zonas sin textura/reflectantes). Se usa solo el **gradiente** de la pseudo-GT.
- ARKitScenes: **solo L1**. Sintético (Hypersim): **L1 + gradiente** con la GT sintética (supl. C.1).
- El código de pérdidas **no está publicado** [no verificado en código].

### 1.3 Receta de entrenamiento [paper]
- Inicialización: modelo **métrico** de DA-V2; **10 K pasos de warm-up** reajustándolo a la salida
  normalizada por min-max del LiDAR; luego **200 K pasos**, batch 2 × 8 GPU, AdamW, **LR 5e-6 backbone / 5e-5 resto**.
- Datos: Hypersim (sintético) + ARKitScenes (≈40 K imágenes train, protocolo de upsampling) +
  ScanNet++ (230 escenas, ≈60 K imágenes). Resolución de entrenamiento 1440×1920 (ARKit4) para datos reales.
- Pseudo-GT: Zip-NeRF por escena de ScanNet++ con fotogramas iPhone **no borrosos** (varianza del
  Laplaciano, 1 de cada 30 fotogramas a 60 fps, sin repetir en 6 consecutivos, al menos 1 cada 2 s) +
  vídeos DSLR. Coste: ≈ 280 × 2,5 × 8 GPU·h.
- **Simulación de LiDAR de iPhone a partir de GT sintética** ("sparse anchor interpolation"):
  1) bajar la GT a **192×256**; 2) muestrear anclas sobre una **rejilla distorsionada con stride 7**;
  3) rellenar el resto **interpolando desde las anclas con KNN ponderado por similitud RGB**.
  Esto reproduce el "emborronado" y los errores de borde del LiDAR real (la simple reducción de
  resolución enseña al modelo a hacer super-resolución pero no a **corregir** el ruido).
  **El código de esta simulación no está en el repositorio** [no verificado]; los parámetros exactos de
  la distorsión de la rejilla, K y el kernel RGB no se publican.
- Variante *transparent*: +10 K pasos con el dataset HAMMER y la misma simulación (README).
- Ablaciones (Tab. 3): AdaLN, cross-attention y ControlNet rinden peor que la fusión conv
  multi-escala; ControlNet+fusión no mejora (F-score 0,730 vs 0,731) y cuesta más.

### 1.4 PromptDA++ [paper, código no publicado]
- **Prompt agnóstico al patrón**: los puntos de profundidad se serializan como tokens (MLP), se concatenan
  con los tokens de imagen, se añade codificación **UV 2D** a ambos, varias capas de self-attention,
  se descartan los tokens de profundidad y los de imagen se suman a los originales (residual) → DPT.
- Normaliza con la **mediana** del prompt (no min-max) porque un prompt disperso no cubre el rango.
- Entrenamiento de completado con Hypersim, VKITTI2, TartanAir, UrbanSyn, DynamicReplica; prompts de
  1.500 puntos aleatorios en test. Conclusión de su Tab. VII: **la fusión por mapas es mejor para
  upsampling (nuestro caso LiDAR denso 256×192)**; la de tokens solo gana con patrones dispersos (SfM).

### 1.5 Rendimiento e inferencia
- ViT-L: 20,4 FPS a 768×1024 y 2,0 FPS a 2160×3840 en A100; **ViT-S: 80 y 10,3 FPS** [paper].
- Problemas Core ML [código]: `torch.quantile`, reinterpolación **bicúbica** del embedding posicional
  de DINOv2 (`vision_transformer.py:184`, `mode="bicubic"`), tamaño dinámico. Nuestro
  `ml/promptda/convert_coreml.py` ya los resuelve (embedding fijo, min/max fuera del grafo, fp16).
- Tokens: a 756×1008 el ViT ve 54×72 = **3.888 tokens** → la atención (cuadrática) domina en el ANE.

### 1.6 Debilidades
- Salida acotada a `[min,max]` del LiDAR (sigmoide + min-max): fallos en objetos más cercanos que el
  mínimo LiDAR (p. ej. < 20–30 cm) o en fondos lejanos fuera del alcance (~5 m).
- min-max sobre todos los píxeles: un 0 inválido hunde la escala (corregido en nuestra conversión).
- Un solo fotograma: no usa poses ni historia → parpadeo temporal; no da confianza.
- El prompt es solo profundidad: ignora la **confianza ARKit** (0/1/2) y la máscara de validez.
- Datos reales casi solo interiores (ScanNet++, ARKitScenes).

---

## 2. Depth Anything V2

### 2.1 Arquitectura [código]
- `depth_anything_v2/dpt.py::DepthAnythingV2`: DINOv2 + `DPTHead` (igual que PromptDA sin prompt).
  Relativo: cabeza final `ReLU → Identity` y `F.relu` → **disparidad afín-invariante**.
  Métrico (`metric_depth/depth_anything_v2/dpt.py`): `Sigmoid()` × `max_depth` (20 m interior, 80 m exterior).
- Entrada por defecto 518 lado corto, `keep_aspect_ratio`, múltiplo de 14, `cv2.INTER_CUBIC`
  (`image2tensor`). Parámetros: S 24,8 M; L 335 M.

### 2.2 Pérdidas
- [paper] Relativo: `L_ssi` (MiDaS, escala+desplazamiento) + `L_gm` (gradient matching multi-escala),
  **ratio 1:2**; el peso de `L_gm` se subió de 0,5 a 2,0 porque **solo con etiquetas sintéticas** mejora
  la nitidez (B.7). En pseudo-etiquetas: se **ignora el 10 % de píxeles con mayor pérdida** y se añade
  pérdida de **alineación de características** con DINOv2 (heredada de V1).
- [código] Métrico: `metric_depth/util/loss.py::SiLogLoss(lambd=0.5)`:
  `sqrt(mean(g²) − 0.5·mean(g)²)`, `g = log(gt) − log(pred)`.

### 2.3 Entrenamiento
- [paper] **Teacher ViT-G** solo con **595 K imágenes sintéticas** (BlendedMVS 115K, Hypersim 60K,
  IRS 103K, TartanAir 306K, VKITTI2 20K) → pseudo-etiquetas en **62 M imágenes reales sin etiqueta**
  (BDD100K, Google Landmarks, ImageNet-21K, LSUN, Objects365, Open Images, Places365, SA-1B) →
  **students S/B/L/G entrenados solo con pseudo-etiquetas**. 518×518 (lado corto 518 + crop).
  Teacher: batch 64, 160 K it.; student: batch 192, 480 K it.; Adam, LR enc 5e-6 / dec 5e-5; datasets
  concatenados sin balancear.
- [código] Fine-tune métrico `metric_depth/train.py` + `dist_train.sh`: carga **solo el encoder**
  (`'pretrained' in k`), decoder desde cero, `SyncBatchNorm`, AdamW (wd 0,01), LR 5e-6 enc / ×10 dec,
  **poly 0,9**, 120 épocas, bs 4 × 8 GPU, flip horizontal 50 %, 518 px; Hypersim convertido de
  distancia a profundidad z (`hypersim_distance_to_depth`, focal 886,81).

### 2.4 Móvil
- Apple publica `apple/coreml-depth-anything-v2-small` (verificado en HF): F16 49,8 MB, a 518×396
  **31–34 ms en iPhone 12/15 Pro Max (Neural Engine)**. Es nuestro punto de referencia de latencia para
  un ViT-S de ~1.000 tokens.

### 2.5 Debilidades
- Disparidad relativa: requiere alineación; disparidad comprime la precisión en lejanos.
- Métrico con `sigmoid·max_depth` fija el rango por dominio.

---

## 3. Depth Anything 3 ("any-view")

### 3.1 Arquitectura [código]
- `src/depth_anything_3/model/da3.py::DepthAnything3Net`: entrada `(B, N, 3, H, W)`.
- Backbone `model/dinov2/vision_transformer.py`: DINOv2 "plano" con, a partir de `alt_start` (8 en
  ViT-L), **atención alternada local (por vista) / global (todas las vistas)** (`process_attention`,
  global en capas impares), **QK-norm** y **RoPE 2D** desde la capa 8, y `cat_token=True` concatena
  características local+global (por eso `dim_in 2048` en la cabeza). Selección de **vista de referencia**
  (`reference_view_selector.py`, estrategia `saddle_balanced`) si hay muchas vistas.
- **Condicionamiento por pose** (`model/cam_enc.py::CameraEnc`): extrínsecos+intrínsecos →
  `[t(3), quat(4), fov_h, fov_w]` (`utils/transform.py::extri_intri_to_pose_encoding`) → MLP + 4 bloques
  transformer → **sustituye el token de cámara** de cada vista en la capa `alt_start`. Sin poses se usan
  tokens de cámara aprendidos (ref/src).
- Cabeza `model/dualdpt.py::DualDPT`: dos salidas, **profundidad** (activación `exp`) + confianza
  (`expp1` = 1+exp) y **mapa de rayos** 6D (origen + dirección no normalizada) + confianza. Las poses se
  derivan del mapa de rayos (`_process_ray_pose_estimation`) o de una cabeza de cámara (`cam_dec`).
- Variantes (README): Small 0,08 B, Base 0,12 B, Large 0,35 B, Giant 1,15 B, Nested Giant+Large 1,40 B,
  Metric-Large y Mono-Large 0,35 B. `da3metric`: `profundidad_m = focal · salida / 300`
  (`utils/alignment.py::apply_metric_scaling`). `NestedDepthAnything3Net` alinea la salida any-view
  con la métrica por **mínimos cuadrados de escala** sobre píxeles de confianza > mediana y no-cielo.
- `da3_streaming/`: inferencia por **chunks con solape + alineación Sim(3) + cierre de bucles**
  (basado en VGGT-Long) para vídeos largos con < 12 GB.

### 3.2 Pérdidas [paper; código de entrenamiento no publicado]
- Modelo any-view: `L = L_D + L_M + L_P + β·L_C + α·L_grad`, todas L1, α = β = 1;
  `L_D = (1/Z)·Σ m·(D_c·|D̂−D| − λ_c·log D_c)` (**profundidad ponderada por confianza aprendida**);
  `L_grad` = L1 de diferencias finitas en x/y. GT normalizada por la **norma L2 media** del mapa de puntos.
- Teacher monocular (solo sintético): `L_T = 0,5·L_grad + L_gl (global-local de MoGe, alineación ROE)
  + L_N + L_sky + L_obj`, donde `L_N` es una **pérdida de normales ponderada por distancia**
  (4 vecinos, pesos `w_i = Σ‖n_j‖ − ‖n_i‖`), y máscaras de cielo/objeto con MSE. Predice
  **profundidad exponencial** (no disparidad).
- Etiquetas reales: profundidad relativa del teacher **alineada por RANSAC (escala+desplazamiento,
  umbral = MAD de residuos)** a la medida dispersa/ruidosa (COLMAP o sensor).

### 3.3 Entrenamiento [paper]
- 128 H100, 200 K pasos, warm-up 8 K, LR pico 2e-4; base **504×504** (divisible por 2,3,4,6,9,14) y
  aspectos 504×378, 504×336, 504×280, 336×504, 896×504, 756×504, 672×504; **2–18 vistas**; batch
  dinámico a tokens constantes; supervisión pasa de GT a etiquetas del teacher a los 120 K pasos;
  **condicionamiento de pose activado con p = 0,2**.
- Datos (Tab. 1): AriaSyntheticENV, ARKitScenes, BlendedMVS, Co3Dv2, DL3DV, HyperSim, MapFree,
  MegaDepth, MegaSynth, MVS-Synth, Objaverse, OmniObject, OmniWorld, PointOdyssey, Replica,
  ScanNet++, ScenenetRGBD, TartanAir, Trellis, vKITTI2, WildRGBD.
- Métrico: espacio canónico Metric3D (f_c = 300), 14 datasets (Taskonomy, DIML, DDAD, Argoverse, Lyft,
  PandaSet, Waymo, ScanNet++, ARKitScenes, Map-free, DSEC, DrivingStereo, Cityscapes; estéreo con
  FoundationStereo), etiquetas del teacher alineadas (80 %) o GT original (20 %), rotación 90/270° con
  p = 5 %, batch 64, 160 K it.

### 3.4 Móvil / debilidades
- Atención global sobre N×tokens: coste O((N·T)²) → inviable en ANE más allá de 2–4 vistas pequeñas.
- La pose ARKit entra como token global, no geométricamente (sin warping); no usa LiDAR.
- `quantile` y `randint` en postproceso (`_process_mono_sky_estimation`) → fuera del grafo.
- Small/Base Apache-2.0, Large/Giant CC-BY-NC (README) — irrelevante para estudio, relevante para uso.

---

## 4. Video Depth Anything

### 4.1 Arquitectura [código]
- `video_depth_anything/video_depth.py`: encoder DA-V2 (**congelado** en entrenamiento [paper]) +
  `dpt_temporal.py::DPTHeadTemporal` con **4 `TemporalModule`** (`motion_module/motion_module.py`)
  sobre `layer_3`, `layer_4`, `path_4`, `path_3` (las escalas **bajas**), cada uno con 2 bloques de
  atención temporal, PE sinusoidal absoluta y **`proj_out` inicializado a cero**.
- Inferencia larga: ventanas de `INFER_LEN=32`, `OVERLAP=10`, `KEYFRAMES=[0,12,24,25..31]`,
  `INTERP_LEN=8`: los fotogramas clave de la ventana anterior se reinyectan, se alinea escala/desplazamiento
  y se interpola en el solape. Modo *streaming* (`video_depth_stream.py`): cachea estados ocultos de la
  atención temporal; sin reentrenar cae el δ1 de ScanNet de 0,926 a 0,836 (README).
- Parámetros: S 28,4 M; B 113 M; L 381,8 M. Latencia A100 1×32×518²: S 7,5 ms FP16 (README).

### 4.2 Pérdidas [código `loss/loss.py`]
- `VideoDepthLoss`: espacial `TrimmedProcrustesLoss` (normalización robusta mediana/MAD + MAE con
  `trim` + `GradientLoss` de **4 escalas**, α = 0,5) + **`TemporalGradientMatchingLoss` × 10**
  (`stable_scale=10`): tras alinear la predicción con **una sola escala/desplazamiento para todo el clip**,
  L1 entre `Δt pred` y `Δt gt`, solo donde `|Δt gt| < 5 %` del rango (zonas estáticas). No usa flujo óptico.
- [paper] pesos: frame 1,0, TGM 10,0, distilación 0,5.

### 4.3 Entrenamiento [paper]
- Vídeo sintético: TartanAir, VKITTI, PointOdyssey, IRS ≈ 0,55 M fotogramas (muestreador uniforme por
  dataset) + **0,62 M imágenes sin etiqueta** con pseudo-etiquetas de DA-V2; clips 32×518×518; AdamW,
  coseno, LR 1e-4, batch 16 clips / 128 imágenes; dos etapas.

### 4.4 Debilidades
- Profundidad relativa (alineación global por vídeo); deriva de escala en vídeos muy largos.
- No usa poses aunque existan: la consistencia es "aprendida", no geométrica.

---

## 5. MoGe-1 / MoGe-2 (y MoGe-3) — Microsoft

### 5.1 Arquitectura [código]
- `moge/model/v2.py::MoGeModel`: `DINOv2Encoder` (capas `[5,11,17,23]`, proyectadas y **sumadas**) →
  `ConvStack` neck compartido (`ConvTranspose` ×3 + bilineal, ResBlocks **sin normalización**) con
  **codificación UV** (rectángulo de la imagen mapeado al círculo unidad, conserva aspecto) concatenada
  en **cada** nivel → cabezas separadas `points_head` (3), `normal_head` (3, normalizada), `mask_head`
  (sigmoide) y `scale_head` = MLP sobre el **token CLS** → `exp` (escala métrica **desacoplada**).
- Salida de puntos con `remap_output='exp'`: `z = exp(z)`, `xy = xy·z` (`_remap_points`).
- Resolución variable por **número de tokens** (`num_tokens_range [1200, 3600]`; entrenamiento con
  1.200 tokens los primeros 50 K pasos, `low_resolution_training_steps`).
- Inferencia (`infer`): `recover_focal_shift` (`moge/utils/geometry_torch.py`) resuelve focal y
  desplazamiento z por mínimos cuadrados **en CPU con NumPy/SciPy** (no exportable); luego reproyecta.
- MoGe-3 (`moge/model/v3.py`): añade un **refinador volumétrico disperso 3D** (`Sparse3DUNet`, voxeliza
  log-z) iterativo; depende de FlexGEMM/Triton → no apto para iOS (el README dice que ni macOS).
- Parámetros (README): MoGe-2 L 326 M, B 104 M, **S 35 M**; MoGe-3 L 370 M.
- ONNX (`docs/onnx.md`): solo `forward()`; `onnx_compatible_mode` desactiva el `antialias` del resize.

### 5.2 Pérdidas [código `moge/train/losses.py`, pesos en `configs/train/v2.json`]
- `affine_invariant_global_loss` (peso 1): alinea escala + **desplazamiento solo en z** (ROE,
  `align_points_scale_z_shift`) a baja resolución (48×48) y aplica L1 3D ponderada por `1/z_gt`
  (recortada a 10× la media). La escala de esta alineación sirve de **GT de la escala métrica**.
- `affine_invariant_local_loss` (peso 1 cada nivel): parches esféricos en 3D a **niveles 4, 16, 64**
  (16, 256, 4.096 parches; mín. 32 puntos), cada uno con su propia escala + desplazamiento xyz; se
  descartan parches con escala local fuera de [0,1×, 10×] de la global. Enseña **geometría local
  correcta aunque la global esté mal**.
- `edge_loss` (peso 1): ángulo entre diferencias finitas pred/GT (suavizado, 0,1°–90°).
- `normal_map_loss` (0,1): ángulo² con la normal GT; `mask_bce_loss` (0,1); `metric_scale_loss`
  (0,1): MSE en log de la escala.
- Por tipo de etiqueta: **A** (sintético) todas; **B** (real denso: ARKitScenes, ScanNet++, Taskonomy,
  BlendedMVS…) sin `patch_64`; **C** (LiDAR exterior / SfM: Waymo, A2D2, Argoverse2, MegaDepth) solo
  global + `patch_4` + escala + máscara. → **la granularidad de la pérdida local se adapta a la calidad
  de la etiqueta**.

### 5.3 Entrenamiento
- [código] `configs/train/v2.json`: 24 datasets con pesos de muestreo (p. ej. BlendedMVS 12, Taskonomy
  10, ARKitScenes 8,6, Argoverse2 7,4…); imágenes de 0,25–1 MP, aspecto 0,5–2; aumentos de
  **perspectiva** (FOV relativo 0,33–1, recorte descentrado 50 %), jitter de color, JPEG, blur,
  **profundidad de campo (dof)**, ruido de disparo; AdamW 1e-4 cabezas / 1e-5 backbone, warm-up 1–2 K,
  StepLR ×0,5 cada 25 K; EMA 0,999 (`train_moge12.py`); checkpointing de gradiente.
- [paper] 120 K iteraciones, **32 A100 durante 120 h**.
- [paper] **Refinado de datos reales**: un MoGe entrenado solo con sintético (`G_syn`) (1) **filtra**
  la GT real comparando **localmente** (esferas alrededor de cada punto, alineación ROE por región) y
  marca como atípicos los puntos que se desvían más que el radio; (2) **completa** los huecos con
  **Poisson en log-profundidad**: `min Σ‖∇log d − ∇log d̂‖²` con la GT válida como contorno. En el
  código los datos ya vienen como `depth_completed.png`; **el script de filtrado/completado no está
  en el repo** [no verificado].
- Latencia A100 FP16 (Tab. B.3 MoGe-2): 29 ms a 1.200 tokens, 39 ms a 2.500, 55 ms a 3.600 (ViT-L).

### 5.4 Debilidades
- Monocular: la escala métrica es una suposición aprendida (~5–10 % de error típico).
- Recuperación de focal en CPU; MoGe-3 no portable.

---

## 6. Apple Depth Pro

### 6.1 Arquitectura [código `src/depth_pro/`]
- Tamaño **fijo 1536×1536** (`depth_pro.py::forward` hace `assert H == img_size`).
- `network/encoder.py::DepthProEncoder`: pirámide 1536 / 768 / 384; **35 parches de 384×384**
  (5×5 con solape 25 % + 3×3 con solape 50 % + 1) en un único batch por un **ViT-L (DINOv2-L16 a 384)**
  de parches; un segundo **ViT-L de imagen** a 384 da contexto global; `merge` recorta los solapes.
- `network/decoder.py::MultiresConvDecoder` + cabeza conv/`ConvTranspose`/ReLU → **profundidad inversa
  canónica** `C`; métrica `= C·(W/f_px)`, `depth = 1/clamp(inv, 1e-4, 1e4)`.
- `network/fov.py::FOVNetwork`: tercer ViT-L a 1/4 + convs stride 2 (kernels 3,3,6) → FOV horizontal;
  entrenado aparte con L2 sobre características **congeladas** [paper].
- 504 M parámetros, ~4.370 GFLOPs, 0,3 s en V100 [paper].

### 6.2 Pérdidas y currículum [paper, Tab. 16–17]
- Todo en **profundidad inversa canónica** (prioriza lo cercano).
- **Etapa 1** (mezcla real+sintético): MAE en métricos; **MAE recortado 20 %** en reales (ARKitScenes,
  DIML, ScanNet, SmartPortraits); SSI-MAE (normalización mediana/MAD) en no métricos; **SSI-MAGE**
  (gradiente Scharr invariante) solo en sintético.
- **Etapa 2** (solo sintético, para nitidez): MAE + MSE + **MAGE + MALE + MSGE** (gradiente Scharr L1,
  Laplaciano L1, gradiente L2, **6 escalas** con blur+downsample ×2). Invierte la práctica habitual
  (primero real, después sintético para afinar bordes).
- 250 + 100 épocas × 72.000, batch 128, Adam, LR enc 1,28e-5 / dec 1,28e-4, clip 0,2, LayerNorm
  preentrenada congelada, color 75 %, blur 30 %, recorte central 50 % para aumentar el FOV, etiquetas
  en espacio canónico (CSTM de Metric3D).
- Métricas de borde (`eval/boundary_metrics.py`): F1 de bordes usando ratios de profundidad entre
  vecinos y máscaras de matting/segmentación como GT — **útil para nuestra evaluación**.

### 6.3 Móvil / debilidades
- 3 ViT-L y 1536² fijos: fuera del presupuesto de iPhone en tiempo real. La idea transferible es el
  **currículum** y las **pérdidas de derivadas multi-escala**, no la arquitectura.
- PromptDA (Tab. 5) probó Depth Pro como base con prompt LiDAR: mejora mucho a Depth Pro pero queda
  por debajo de Depth Anything como base.

---

## 7. Metric3D v2

### 7.1 Arquitectura [código]
- `mono/model/decode_heads/RAFTDepthNormalDPTDecoder5.py::RAFTDepthNormalDPT5`: DINOv2-reg + DPT →
  inicialización a 1/4 de **profundidad por bins** (log-espaciados, softmax + esperanza,
  `regress_depth`) + **normales con concentración (κ)** + confianza → **ConvGRU multinivel** (1/4,
  1/8, 1/16) refina conjuntamente profundidad, confianza y normales (`iters` 4 en S, 8 en L) →
  **upsampling convexo** (`upsample_flow`, máscara softmax 9 vecinos, `F.unfold`). Incluye capas LoRA.
- **Espacio canónico** (`training/mono/utils/transform.py::LabelScaleCononical`): la etiqueta se
  escala por `f_canónica / f_x` (f_canónica = 1000); en inferencia se deshace. Entrada fija 616×1064.
- ONNX exportable (`onnx/metric3d_onnx_export.py`, entrada 616×1064).

### 7.2 Pérdidas [código `training/mono/configs/RAFTDecoder/vit.raft5.large.py`]
- `VNLoss` 1,0 (normales virtuales con tríos de puntos), `GRUSequenceLoss` 0,5 (γ = 0,9 por iteración
  + pérdida de confianza), `SkyRegularizationLoss` 0,001, `HDNRandomLoss` 0,5 (normalización
  jerárquica: SSI-MAE en rangos de profundidad aleatorios), `HDSNRandomLoss` 0,5 (lo mismo en ventanas
  espaciales), `PWNPlanesLoss` 1, `NormalBranchLoss` 1 (NLL de normales), `DeNoConsistencyLoss` 0,01
  (consistencia profundidad↔normal).

### 7.3 Entrenamiento
- [código] 800 K iteraciones, AdamW enc 1e-5 / dec 1e-4, poly 0,9, warm-up 500, bs 4/GPU, AMP;
  grupos de datos exterior (Waymo, Argoverse2, DDAD, Lyft, Pandaset, DSEC, DrivingStereo, Cityscapes,
  Mapillary-PSD, UASOL, DIML) e interior (Taskonomy, Matterport3D, HM3D, Replica, Hypersim, ScanNet).
  Aumentos `RandomResize 0,85–1,15`, crop. Las anotaciones JSON no se publican (README).
- [paper, no verificado aquí] ~16 M imágenes de miles de cámaras.

### 7.4 Debilidades
- Pesado (L 412 M, 87 ms FP16 A100 según MoGe-2 Tab. B.3); GRU iterativa y `unfold` complican Core ML.
- Depende de la focal correcta: un error de intrínsecos es un error de escala directo.

---

## 8. UniDepth / UniDepthV2

### 8.1 Arquitectura [código `unidepth/models/unidepthv2/decoder.py`]
- `CameraHead`: tokens latentes con atención sobre características → intrínsecos (`fx, fy` vía `exp`) →
  **rayos** por píxel. Si se da la cámara GT (`Pinhole(K=…)`, `scripts/demo.py`) se usan los rayos GT.
- `DepthHead`: los rayos se pasan a coordenadas esféricas (polar, azimut) + **Fourier features** y
  condicionan las características por **cross-attention** (`prompt_camera`, 4 niveles); upsampling con
  `ConvTranspose` + `ResUpsampleBil`; salida **log-profundidad** + **confianza**.
- `export.py`: rutas de exportación (ONNX en la lista de tareas del README).

### 8.2 Pérdidas [código `configs/config_v2_vits14.json`, `unidepth/ops/losses/`]
- `SILog` 1,0 (log, `integrated 0,15`), `SelfDistill` 0,1 (**invariancia geométrica**: dos copias
  aumentadas de la misma imagen, se deshacen zoom/flip y se exige consistencia, `distill.py`),
  cámara `Regression` 0,25, **`EdgeGuidedLocalSSI` 1,0** (`local_ssi.py`: bordes Sobel de la **imagen
  RGB**, se muestrean parches en el 10 % de bordes más fuertes, tamaño 4–8 % del lado, SSI local + SSI
  global), `Confidence` 0,1 (L1 entre confianza y error log detenido).
- [paper] `L = L_λMSE + 0,1·L_con + 1,0·L_EG-SSI + 0,1·L_L1`.

### 8.3 Entrenamiento
- [paper] 23 datasets, **16 M imágenes** (incluye ARKitScenes, ScanNet++, WildRGBD, HM3D…), 0,2–0,6 MP
  variables, 300 K it., batch 128, **6 días en 16 RTX 4090** (fp16). [código] AdamW LR 1e-4 (backbone
  2e-6), wd 0,1, warm-up 75 K, EMA, clipping 1,0; aumentos escala ×2, jitter, blur, gamma, gris, flip.
- Rendimiento ViT-L: 33–50 ms FP16 A100 (MoGe-2 Tab. B.3).

### 8.4 Debilidades
- Cross-attention con rayos: caro y poco "ANE-friendly"; resultados ETH3D muy variables (Tab. II).

---

## 9. Marigold, DSINE, StableNormal (breve)

- **Marigold** [código `config/train_marigold_depth.yaml`]: fine-tune de **Stable Diffusion 2** en
  latente; profundidad afín normalizada a [−1,1] con cuantiles 2 %/98 %; Hypersim 90 % + VKITTI 10 %
  (480×640); ruido multi-resolución (0,9, recocido); MSE en el ruido; Adam 3e-5, batch efectivo 32,
  ~20–30 K iteraciones; inferencia 4 pasos (LCM: 1) + ensembles. **No apto para iPhone**; útil solo
  como teacher offline de detalle.
- **DSINE** [código `models/dsine/v02.py`, `projects/dsine/`]: EfficientNet-B5 + **codificación de la
  dirección del rayo** (necesita intrínsecos — nosotros los tenemos de ARKit), refinamiento ConvGRU
  que predice **rotaciones relativas** (eje-ángulo) entre normales vecinas (5×5), `RayReLU` que
  impide normales que miran fuera de la cámara; pérdida angular (AL) con γ = 0,8 por iteración. Ligero y
  CNN → **candidato realista para normales en el ANE**.
- **StableNormal** [código `stablenormal/`]: SD + ControlNet en dos fases (YOSO de un paso para
  estimación gruesa + refinamiento guiado por DINOv2-L, `DINOv2_Encoder`); sin código de entrenamiento.
  Offline/servidor.

---

## 10. Tabla comparativa de técnicas (qué copiar)

| Técnica | Dónde | Coste móvil | Beneficio esperado para nosotros |
|---|---|---|---|
| Fusión LiDAR multi-escala zero-init en DPT | PromptDA `blocks.py` | Muy bajo (convs 3×3) | Escala métrica exacta + detalle RGB |
| Simulación LiDAR "sparse anchor + KNN RGB" | PromptDA (paper) | Solo entrenamiento | Aprender a **corregir** el LiDAR, no solo subir resolución |
| Pérdida de borde: L1 sobre GT densa + gradiente sobre pseudo-GT nítida | PromptDA | — | Bordes nítidos sin heredar huecos/errores |
| Teacher sintético → pseudo-etiquetas → student | DA-V2, DA3, VDA | — | Robustez a datos reales sucios |
| Pseudo-etiqueta alineada por RANSAC a medida métrica | DA3 §4.2 | — | Etiquetas densas y métricas en nuestras capturas |
| Filtrado local + completado Poisson log | MoGe-2 §3.3 | — | Limpiar LiDAR/TSDF real para usarlo como GT |
| Trimming 10–20 % del error en reales | DA-V2, Depth Pro, VDA | — | Ignorar etiquetas malas |
| Gradiente multi-escala / Laplaciano (MAGE/MALE/MSGE) | Depth Pro, VDA `GradientLoss` | — | Nitidez |
| Pérdidas locales afín-invariantes por parches 3D | MoGe `affine_invariant_local_loss` | — | Geometría local correcta (planos, esquinas) |
| Normales: edge_loss angular / normal ponderada por distancia | MoGe, DA3 | Cabeza extra pequeña | Mallas TSDF/2DGS más fieles |
| Confianza aprendida (`D_c·|e| − λ log D_c`) | DA3, UniDepth, Metric3D | 1 canal | Pesos de fusión TSDF por píxel |
| Pérdida temporal TGM (×10, zonas estáticas) | VDA `loss.py` | — | Menos parpadeo en el escaneo |
| Módulos temporales zero-init en baja resolución | VDA `dpt_temporal.py` | Medio | Consistencia (alternativa: usar poses) |
| Tokens de pose ARKit (cámara) | DA3 `cam_enc.py` | Alto (atención global) | Multi-vista; mejor en servidor |
| Codificación UV / rayos por nivel | MoGe, UniDepth, DSINE | Muy bajo | Robustez a recortes/zoom/aspecto |
| Espacio canónico de focal | Metric3D, DA3-metric, Depth Pro | Nulo | Útil si mezclamos cámaras (ultra gran angular) |
| Currículum: mezcla → solo sintético para afinar | Depth Pro | — | Nitidez final |

---

## 11. Lecciones para nuestro modelo en iPhone

### 11.1 Arquitectura propuesta ("ESC-Depth"), en orden de prioridad

1. **Base: PromptDA-S (DINOv2-S + DPT) a resolución de ViT reducida y salida alta.**
   - ViT a **504×378** (36×27 = 972 tokens, aspecto 4:3 exacto del sensor ARKit, múltiplo de 14 y es
     una de las resoluciones de entrenamiento de DA3). Coste de atención ~16× menor que a 756×1008
     (3.888 tokens). Referencia medida por Apple: DA-V2-S a 518×396 ≈ 31–34 ms en ANE.
   - **Rama de alta resolución CNN ligera** guiada por RGB (2–3 bloques conv a 1/2 y 1/1 de 1008×756)
     que recibe el RGB completo y el LiDAR, y refina la salida del DPT. Es la idea de Depth Pro (detalle
     de alta resolución por otra vía) sin su coste. El upsampling final puede ser **convexo** (Metric3D
     `upsample_flow`), implementado con convs de desplazamiento fijas en vez de `unfold` (a validar en
     Core ML).
   - Embedding posicional **precalculado** (sin bicúbica), tamaño **fijo** (o `EnumeratedShapes` para
     2–3 tamaños), sin `quantile`, toda normalización fuera o con ops simples.

2. **Prompt LiDAR mejorado (3–4 canales en vez de 1)**: profundidad normalizada + **confianza ARKit**
   (0/1/2 → [0,1]) + **máscara de validez** (+ opcionalmente la profundidad TSDF renderizada, ver 4).
   Fusión idéntica a PromptDA (conv-ReLU-conv-ReLU-**conv zero-init**, suma en los 4 niveles DPT y en la
   rama de alta resolución). Inicializar desde PromptDA-S para no partir de cero.

3. **Parametrización de salida**: abandonar `sigmoide + min-max` (rango acotado, frágil).
   Propuesta: normalizar con la **mediana robusta** del LiDAR válido (como PromptDA++),
   `z_in = log(d) − log(med)`, y que la red prediga **log-profundidad residual** respecto al LiDAR
   reescalado: `log d̂ = log(med) + f(·)`. Sin límites artificiales, error relativo uniforme y estable en
   fp16. Más un canal de **confianza** (`exp(x)+1`, como DA3) y, opcional, **normales** (cabeza pequeña
   sobre el mismo neck, estilo MoGe-2; o DSINE si queremos una red CNN separada).

4. **Multi-fotograma con poses (lo que nadie hace en móvil y nosotros tenemos gratis)**:
   - **Opción A (recomendada, barata)**: el núcleo Rust ya fusiona un **TSDF**; renderizar (Metal,
     ray-casting) la profundidad del TSDF desde la **pose ARKit actual** y pasarla como canal extra del
     prompt. El TSDF es más denso, menos ruidoso y temporalmente estable que un único fotograma LiDAR:
     convierte el problema en "refinar una estimación ya multi-vista" sin atención entre vistas.
   - **Opción B**: warping de la profundidad/características del fotograma anterior con la pose relativa
     (concatenar como canal) + pérdida TGM de VDA en entrenamiento.
   - **Opción C (servidor)**: DA3 con condicionamiento de pose ARKit para refinar escenas completas
     (habitaciones/edificios) por chunks como `da3_streaming`.
   - Evitar la atención global multi-vista en el ANE (coste cuadrático en N·T).

5. **Intrínsecos**: ARKit da `K` exacta por fotograma. Inyectarla como **UV/rayos por nivel** (MoGe:
   concatenar 2 canales UV en cada escala del neck; coste casi nulo) protege frente a recortes, zoom y
   cambios de orientación. El espacio canónico de focal solo hace falta si mezclamos cámaras.

6. **Neural Engine**: fp16 (verificar como ya hace `convert_coreml.py`), paletización de pesos 6–8 bits
   para reducir ancho de banda, evitar reshapes/permutes innecesarios en la atención, bilineal
   `align_corners` explícito, activaciones ReLU/GELU, sin bucles iterativos (no ConvGRU en el camino
   crítico), sin postproceso en CPU (MoGe `recover_focal_shift` no es necesario: tenemos K).
   Presupuesto objetivo: ≤ 30–40 ms por fotograma clave (medir en dispositivo; no hay cifras publicadas
   de PromptDA en iPhone).

### 11.2 Pérdidas recomendadas (pesos iniciales, a ajustar)

| Término | Fórmula / origen | Dónde se aplica | Peso inicial |
|---|---|---|---|
| L1 en log-profundidad ponderada por confianza | DA3 `L_D`: `c·|log d̂ − log d| − λ_c·log c` | todo píxel con GT | 1,0 (λ_c ≈ 0,1–0,2) |
| Gradiente multi-escala (4 escalas) | VDA `GradientLoss` / Depth Pro MAGE | sintético y pseudo-GT nítida | 0,5–2,0 (DA-V2 usa 2 en sintético) |
| **Borde PromptDA** | L1(GT densa) + 0,5·L_grad(pseudo-GT) | capturas reales propias | 0,5 en gradiente |
| Laplaciano (MALE) | Depth Pro | solo etapa final sintética | 0,25 |
| Local afín-invariante (parches 3D niveles 4/16) | MoGe | sintético (4/16/64), real (4/16) | 1,0 por nivel |
| Normales angular | MoGe `edge_loss` / `normal_map_loss` o DA3 `L_N` | sintético + TSDF | 0,1–1,0 |
| TGM temporal | VDA (×10, solo zonas estáticas) | clips sintéticos / capturas propias | 10 (escala VDA) |
| Trimming | descartar 10–20 % peor | todos los datos reales | — |
| Consistencia de prompt | salida en píxeles LiDAR de alta confianza ≈ LiDAR | real | 0,1 (evita que "ignore" el sensor) |

Nota: el L1 en log equivale al MAE relativo; Depth Pro usa profundidad inversa para priorizar lo cercano.
Para escaneo de objetos pequeños a 20–60 cm ambas opciones son razonables; el log da error relativo
uniforme en habitaciones y objetos.

### 11.3 Simulación de LiDAR de iPhone (crítico; PromptDA no publica el código)
Reimplementar y **ampliar** la "sparse anchor interpolation":
1. GT sintética → 192×256 (y 240×320 / 144×256 para los otros modos de ARKit).
2. Anclas en rejilla con stride ≈ 7 y **jitter** aleatorio; interpolación KNN ponderada por
   similitud RGB → bordes "pegados" al color, como el LiDAR real.
3. Añadir lo que el paper no dice: ruido dependiente de distancia (σ ∝ d²), **huecos** en materiales
   oscuros/especulares/transparentes (por máscara de material de Hypersim o por luminancia/normal
   rasante), píxeles volantes en discontinuidades, cuantización, alcance máximo ~5 m, mapa de
   **confianza** sintético coherente (baja en bordes y lejos), suavizado temporal (si se usa
   `smoothedSceneDepth`) y desalineación sub-píxel RGB↔LiDAR.
4. Validar estadísticamente contra pares reales (ARKitScenes trae LiDAR de iPhone + GT láser FARO):
   histogramas de error por distancia, por borde y por material.

### 11.4 Plan de entrenamiento y destilación

**Teachers (offline, GPU):**
- **PromptDA-L** (340 M): teacher específico de LiDAR iPhone sobre **nuestras propias capturas** ARKit
  (RGB + LiDAR + confianza + poses) → etiqueta densa métrica directa.
- **DA3 (Giant / Nested)** y **MoGe-2-L**: profundidad relativa nítida + normales; alinear a LiDAR/TSDF
  con **RANSAC escala+desplazamiento** (DA3 §4.2) o filtrado local + **Poisson log** (MoGe-2).
- **Depth Pro**: bordes/estructuras finas (pelo, cables, patas de sillas) como fuente de gradiente.
- Ensemble: usar la mediana de teachers alineados; los píxeles donde discrepan > umbral se enmascaran.

**Etiquetas "estilo PromptDA" con nuestra propia tubería** (reproduce FARO + Zip-NeRF):
- **TSDF multi-fotograma** (núcleo Rust) renderizado por pose ≈ papel de la malla FARO: buena en
  planos y zonas sin textura → término L1.
- **Gaussian Splatting / 2DGS** (fase 2 con Brush) o teachers ≈ papel de Zip-NeRF: buenos bordes →
  término de gradiente. Seleccionar fotogramas nítidos igual que PromptDA (varianza del Laplaciano).

**Datos:**
- Sintético con GT perfecta + LiDAR simulado: Hypersim, Replica/ReplicaGSO, Structured3D,
  TartanAir, IRS, MVS-Synth, UnrealStereo4K, **Objaverse/OmniObject renderizados** (objetos pequeños
  a 20–80 cm), HAMMER (transparentes).
- Real con LiDAR de iPhone: **ARKitScenes**, **ScanNet++** (iPhone + DSLR + FARO), y **nuestras
  capturas** (habitaciones, edificios por secciones, objetos sobre mesa) con pseudo-GT.
- Clips para pérdida temporal: secuencias sintéticas (TartanAir, PointOdyssey) + nuestras capturas.

**Etapas (inspiradas en PromptDA + Depth Pro + DA-V2):**
1. *Warm-up* 10 K pasos desde PromptDA-S: adaptar la nueva parametrización (log residual + confianza)
   y los canales extra del prompt (zero-init → no rompe nada).
2. *Mezcla* ~150–200 K pasos: sintético (LiDAR simulado) + ARKitScenes/ScanNet++ + capturas propias con
   pseudo-GT; L1 log + gradiente + local MoGe + trimming en reales. AdamW, LR **5e-6 encoder / 5e-5
   resto** (valor común a PromptDA, DA-V2, DA3-metric), poly o coseno, EMA 0,999, multi-aspecto
   alrededor de 504×378, prompt dropout parcial (zonas sin LiDAR) para robustez.
3. *Temporal/TSDF* ~30 K pasos: activar el canal de TSDF renderizado y la pérdida TGM en clips.
4. *Afinado de nitidez* ~20–40 K pasos **solo sintético** con MAGE/MALE/MSGE (currículum Depth Pro).
5. *Cuantización*: QAT ligera o calibración fp16/palettizada; comparar con fp32 como hace nuestro
   `convert_coreml.py` (error medio en mm y p99).

**Evaluación:** AbsRel, L1 en mm, δ1.05 / δ1.25, F1 de bordes (Depth Pro `boundary_metrics.py`),
error de normales, TAE temporal (VDA) y, sobre todo, **calidad de la malla TSDF final**
(Acc/Comp/F-score como PromptDA) en escenas propias medidas con cinta/láser o con dianas topográficas.

### 11.5 Riesgos y decisiones abiertas
- La simulación de LiDAR es el factor de mayor riesgo (PromptDA admite que no reproduce del todo el
  ruido real → los datos reales siguen siendo imprescindibles).
- Licencias de pesos de teachers (PromptDA-L, DA3-L/G, VDA-B/L, Depth Pro, MoGe) a revisar antes de
  distribuir nada derivado; el estudio es libre, el uso comercial no necesariamente.
- No se ha medido ningún modelo en iPhone en este análisis: todas las latencias de iPhone citadas son
  las publicadas por Apple para DA-V2-S; el resto son GPU de servidor.
- No verificado en código (no publicado): entrenamiento de PromptDA/PromptDA++ (incluida la simulación
  LiDAR), entrenamiento de DA3, DA-V2 relativo, Video Depth Anything (salvo pérdidas), Depth Pro, y el
  script de filtrado/completado de datos reales de MoGe-2.
