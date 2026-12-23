# 07 — Generación 3D desde imagen y segmentación

> Estudio de código fuente (no se ejecutó nada; repos clonados con `--depth 1` en
> `/tmp/claude-0/s/139841595210/scratchpad/ext/`). La licencia no se tuvo en cuenta: el objetivo es aprender
> ideas y reimplementarlas nosotros. Los datos marcados **(README)** salen de la documentación del repo;
> los marcados **(código)** se leyeron en ficheros concretos; **(no verificado)** son cifras que no
> encontré en el repo (suelen estar en el `pipeline.json` de Hugging Face o en el paper).

## 0. Por qué el enfoque actual (Gemini multivista) es frágil

`ios/EscanerApp/AI/MultiViewGenerator.swift` pide a Gemini 8 azimuts × N elevaciones con un prompt que
“fija” cámara, focal y fondo, y escribe poses COLMAP *supuestas*. Problemas estructurales:

1. **Las poses son una suposición**, no una propiedad del generador: el modelo no ha sido entrenado para
   respetar azimut/elevación exactos → la reconstrucción (splat/SfM) recibe vistas incoherentes.
2. **Sin restricción geométrica compartida**: cada vista es una muestra independiente; los detalles
   ocultos “cambian” entre vistas.
3. **Sin escala**: nada liga el resultado a metros.

Todos los sistemas estudiados resuelven (1) y (2) de una de tres formas: (a) generar **directamente en 3D**
(TRELLIS, Hunyuan3D, SAM 3D), (b) multivista diffusion con **poses fijas entrenadas** + reconstructor
feed‑forward (Zero123++ → InstantMesh) o (c) regresión feed‑forward tipo **LRM** (TripoSR, SF3D, SPAR3D).
Ninguno resuelve (3): la escala la tenemos que poner nosotros (LiDAR/ARKit), y eso es nuestra ventaja.

---

## 1. Tabla resumen

| Proyecto | Paradigma | Representación latente | Salida | Params | Coste inferencia | ¿iPhone? |
|---|---|---|---|---|---|---|
| **TRELLIS** (MS) | 2 etapas rectified‑flow DiT | Sparse structure 16³×8 + SLAT (vóxeles 64³ activos × 8 canales) | Gaussians, RF (Strivec), mesh (FlexiCubes) → GLB | 1.2B img‑large **(README)** | 2×~12–25 pasos Euler+CFG; ≥16 GB VRAM; ~10–20 s A100 (no verificado) | No; servidor |
| **TRELLIS.2** (MS) | 3 flows (SS → shape → material), DiT 1.3B c/u | **O‑Voxel** “field‑free” dual grid, VAE sparse ConvNeXt 16× downsample, 32 canales | Mesh PBR (albedo, rough, metal, alpha) GLB | 4B **(README)** | 512³ ~3 s, 1024³ ~17 s, 1536³ ~60 s en H100 **(README)**; ≥24 GB | No; servidor |
| **Hunyuan3D‑2 / 2mini / 2mv** | Flow‑matching DiT sobre *vecset* (3DShape2VecSet) + Paint multivista | ~3072–4096 tokens latentes (vecset), decodificador SDF por cross‑attn | Mesh (MC) + textura por multivista diffusion | DiT 1.1B, mini 0.6B, mv 1.1B; Paint 1.3B **(README)** | 50 pasos (5 con *Turbo*); 6 GB shape, 16 GB total **(README)** | mini‑turbo: quizá en Mac M‑series; iPhone muy difícil |
| **Hunyuan3D‑2.1** | Igual, DiT 3.3B + **Paint PBR** 2B (SD2.1, 6 vistas) | vecset 4096 tokens | Mesh PBR | 3.3B + 2B **(README)** | 10 GB shape / 21 GB tex / 29 GB total **(README)** | No |
| **SAM 3D Objects** (Meta) | Basado en TRELLIS (`tdfy_dit`), condicionado en imagen+máscara+**pointmap** (MoGe) | SS + SLAT (como TRELLIS) + *layout* (R, t, s) | Gaussians PLY + mesh GLB, **pose en la escena** | no verificado | 25+25 pasos por defecto, opción *shortcut distillation* **(código)** | No; servidor |
| **TripoSR** | LRM feed‑forward (DINO → transformer → triplano → NeRF) | Triplano | Mesh por MC con color por vértice | ~0.3–0.5B (no verificado) | <0.5 s A100, 6 GB **(README)** | Posible portar (1 pase) |
| **SF3D** | TripoSR + malla diferenciable + UV + delighting + materiales | Triplano | Mesh UV‑mapped + PBR | ~1B (no verificado) | ~0.5 s, 6 GB; **MPS soportado** **(README)** | Candidato a Core ML (1 pase) |
| **SPAR3D** | SF3D + **difusión de nube de puntos** (512 pts) como condición | Triplano + point tokens | Mesh UV + PBR | no verificado | 10.5 GB (7 GB low‑VRAM), MPS **(README)** | Parte LRM portable; acepta nube externa |
| **InstantMesh** | Zero123++ (6 vistas) → LRM triplano → FlexiCubes | Triplano 64² × 80 | Mesh | LRM 16 capas, dim 1024 **(código)** | ~10 s (multivista domina) | No |
| **Zero123++ v1.2** | SD multivista: 6 vistas en una imagen 3×2, poses fijas | — | 6 imágenes 320² (+ normal ControlNet, depth ControlNet) | ~1B (SD2) | 28–75 pasos **(README)** | No |

---

## 2. Análisis por proyecto

### 2.1 TRELLIS (microsoft/TRELLIS)

**Pipeline** (`trellis/pipelines/trellis_image_to_3d.py`, `TrellisImageTo3DPipeline`):
1. `preprocess_image`: quita fondo con `rembg` (u2net), recorta y centra.
2. `encode_image`: **DINOv2 ViT‑L/14 con registros** (`dinov2_vitl14_reg`), 518 px → tokens 1024‑d.
3. `sample_sparse_structure`: flow `SparseStructureFlowModel` (24 bloques, 1024 ch, 16 cabezas) genera un
   latente denso **16³×8**; el decoder `ss_dec_conv3d_16l8` lo convierte en ocupación **64³** → coordenadas de vóxeles activos.
4. `sample_slat`: `ElasticSLatFlowModel` (24 bloques, patch 2, *sparse* attention) genera un latente de
   8 canales **sólo en los vóxeles activos** (SLAT, ≤32 768 vóxeles).
5. `decode_slat`: tres decoders del mismo SLAT (`configs/vae/*`): Gaussians (32 gaussianas/vóxel,
   `ElasticSLatGaussianDecoder`), radiance field (Strivec) y mesh (FlexiCubes, `representations/mesh/cube2mesh.py`).
   `utils/postprocessing_utils.to_glb` hornea textura desde los gaussianos a la malla.

**Detalles útiles** (código):
- `run_multi_image(..., mode='stochastic'|'multidiffusion')`: varias fotos reales del mismo objeto
  sin poses → en cada paso de muestreo se usa una imagen distinta (stochastic) o se promedia la velocidad
  (multidiffusion). **Acepta varias fotos reales sin calibración.**
- `TrellisTextTo3DPipeline.run_variant(mesh, prompt)`: **voxeliza una malla dada y salta la etapa 1**;
  sólo genera el SLAT sobre esa geometría. → Prueba de que la etapa 2 puede consumir geometría medida.
- Samplers: `FlowEulerCfgSampler` / `FlowEulerGuidanceIntervalSampler` (CFG sólo en un intervalo de t).
  En `README` los params comentados son 12 pasos, CFG 7.5 (etapa 1) y 3 (etapa 2).

**Entrenamiento** (`configs/*.json`, `dataset_toolkits/`):
- Datos: **TRELLIS‑500K** = Objaverse(-XL) + ABO + 3D‑FUTURE + HSSD + Toys4k, filtrado por
  **aesthetic score ≥ 4.5** (`calculate_aesthetic_scores.py`, CLIP‑aesthetic sobre renders).
- Preparación: Blender renderiza 150 vistas (`blender_script/render.py`), `voxelize.py` a 64³,
  `extract_feature.py` proyecta features DINOv2 de las vistas a cada vóxel (entrada del encoder SLAT).
- VAE SLAT: swin‑attention 3D (ventana 8), pérdidas L1 + 0.2 SSIM + 0.2 LPIPS + KL 1e‑6 + regularizadores
  de volumen/opacidad de gaussianas.
- Flows: rectified flow, `t` ~ **logit‑normal(1,1)**, `p_uncond=0.1` (CFG), AdamW 1e‑4, EMA 0.9999,
  fp16, `AdaptiveGradClipper` (percentil 95), `LinearMemoryController` para batch elástico
  (nº de vóxeles variable). Entrenado en A100 (README); horas‑GPU no verificadas.

### 2.2 TRELLIS.2 (microsoft/TRELLIS.2)

- **O‑Voxel** (`o-voxel/o_voxel/convert/flexible_dual_grid.py`): vóxel disperso que guarda geometría
  *dual‑grid* (vértice por celda + flags de arista, estilo Dual Contouring) y atributos PBR; no requiere
  SDF/campo → admite superficies abiertas, no‑manifold, interiores. Mesh→O‑Voxel <10 s CPU,
  O‑Voxel→mesh <100 ms CUDA (README).
- **VAE** `FlexiDualGridVaeEncoder/Decoder`: CNN dispersa ConvNeXt 3D, canales 64→1024, **16× downsample**,
  32 canales latentes (`configs/scvae/shape_vae_next_dc_f16c32_fp16.json`). Pérdidas: máscara, profundidad (×10),
  normales, SSIM/LPIPS, KL 1e‑6 + regularizaciones de subdivisión/vértices.
- **Generación** (`trellis2_image_to_3d.py`): `ss_flow` (64³ o 32³) → `img2shape` flow (DiT 1536 ch, 30 bloques,
  **RoPE**, `share_mod`, ~1.3B) → `imgshape2tex` flow (materiales). Modos `'512'`, `'1024'`, `'1024_cascade'`,
  `'1536_cascade'`: generan a baja resolución y **suben de resolución en cascada** (`sample_shape_slat_cascade`).
- Condición: DINOv2 o **DINOv3** (`modules/image_feature_extractor.py`), fondo con **BiRefNet** (`pipelines/rembg/BiRefNet.py`).
- `Trellis2TexturingPipeline.run(mesh, image)`: **texturiza PBR una malla que tú le das** (codifica la malla
  con el shape‑VAE y sólo muestrea el flow de textura). → directamente aplicable a mallas LiDAR.
- Datos: ObjaverseXL (sketchfab + github), ABO, HSSD, **TexVerse**; test en Toys4k y SketchfabPicked.
- Muestreo: Euler + CFG con **guidance rescale** y **guidance interval** (`pipelines/samplers/`).

### 2.3 Hunyuan3D‑2 / 2.1 (Tencent)

**Forma** (`hy3dgen/shapegen/`, `hy3dshape/hy3dshape/`):
- `ShapeVAE` (`models/autoencoders/model.py`): **vecset** a la 3DShape2VecSet. El encoder muestrea
  puntos de superficie (`pc_size` 81 920 en 2.1, + puntos de aristas vivas `pc_sharpedge_size`) con
  Fourier embedding, cross‑attn a N latentes (≈4096 tokens). El decoder es un campo SDF consultado por
  cross‑attention.
- Extracción de superficie: `HierarchicalVolumeDecoding` (octree, refina sólo cerca de la superficie) y
  **`FlashVDMVolumeDecoding`** (top‑k cross‑attn, decodificado ~10× más rápido) en `volume_decoders.py`.
- DiT: `Hunyuan3DDiT` estilo **Flux** (16 *double‑stream* + 32 *single‑stream*), condición DINOv2‑L 518 px
  (`conditioner.py`). Hay **`DinoImageEncoderMV`** (2mv) con *view embeddings* para 4 vistas fijas
  (front/left/back/right): **acepta varias fotos reales** como condición.
- Variantes de velocidad: *Fast* = **guidance distillation** (CFG metido en la red, mitad de coste);
  *Turbo* = **step distillation** (≈5 pasos) + FlashVDM. 2mini (0.6B) baja a ~6 GB.
- Entrenamiento 2.1 (`configs/hunyuandit-finetuning-…yaml`): flow matching (SiT transport, path lineal),
  AdamW con warm‑up cosine, bf16, `drop_ratio 0.1` en la condición (CFG). Datos: Objaverse(-XL)
  renderizado (el loader `dit_asl` lee superficie + imagen); el filtrado exacto no está en el repo.

**Textura** (`hy3dgen/texgen/`, `hy3dpaint/`):
- Paint = SD 2.1 modificado (`hunyuanpaintpbr`), **6 vistas 512²** generadas a la vez, condicionadas en
  **mapas de normales y de posición renderizados de la malla** + imagen de referencia; atención multivista y
  de referencia. 2.1 añade salida PBR (albedo + metal/rough). Luego retroproyección y *inpainting* UV
  (`DifferentiableRenderer`, `custom_rasterizer`).
- Delight‑v2 (1.3B): quita iluminación de la foto de entrada antes de pintar.
- **Lección clave:** las vistas son coherentes porque **la geometría ya existe y condiciona** cada vista;
  exactamente lo que le falta a nuestro flujo con Gemini.

### 2.4 SAM 3D Objects (facebookresearch/sam-3d-objects)

- Reusa el backbone de TRELLIS (`model/backbone/tdfy_dit/`: SS‑flow, SLAT‑flow, decoders GS/mesh/RF con
  FlexiCubes) pero el condicionamiento es **imagen completa + máscara del objeto + pointmap**
  (`dit/embedder/pointmap.py: PointPatchEmbed`, `embedder_fuser.py`).
- `inference_pipeline_pointmap.py`: si no se pasa pointmap, lo estima con **MoGe**
  (`pipeline/depth_models/moge.py`); el pointmap se normaliza (`pointmap_scale`, `pointmap_shift`) y la red
  predice **forma canónica + layout (rotación, traslación, escala)** del objeto en la cámara.
- **Post‑optimización de layout** (`layout_post_optimization_utils.py`): ICP entre la malla generada y los
  puntos del pointmap dentro de la máscara (`run_ICP`), luego *render‑and‑compare* de la máscara con Adam
  (5 iteraciones sobre t,s; 25 sobre q,t,s), comprobaciones de oclusión/borde (`check_occlusion`).
- Velocidad: `ss_inference_steps=25`, `slat_inference_steps=25` por defecto; flags
  `use_stage1_distillation/use_stage2_distillation` con **shortcut models** (`generator/shortcut/model.py`:
  pasos `d` binarios + pérdida de auto‑consistencia) para muestreo en 1–4 pasos.
- Entrenamiento (README/paper, no en el repo): pre‑entrenamiento sintético → *mid‑training* con objetos
  compuestos en escenas → post‑entrenamiento con **data engine** (anotadores eligen la mejor de N mallas,
  DPO‑like). Parámetros y cómputo: **no verificados**.
- **Para nosotros es el más relevante**: ya está diseñado para fotos reales con oclusión y ya admite un
  pointmap externo → podemos sustituir MoGe por **profundidad LiDAR/ARKit en metros**.

### 2.5 TripoSR / SF3D / SPAR3D (VAST + Stability)

- **TripoSR** (`tsr/system.py`): DINO ViT‑B/16 → transformer “image‑to‑triplane” (`models/transformer`) →
  triplano → MLP NeRF (`nerf_renderer.py`) → marching cubes (`isosurface.py`) con color por vértice;
  `bake_texture.py` opcional. Un solo pase, <0.5 s en A100, 6 GB.
- **SF3D** (`sf3d/system.py`): mismo esqueleto + `global_estimator` (materiales globales: rough/metal) +
  `image_estimator`, malla diferenciable (DMTet/FlexiCubes‑like), **UV unwrapper rápido** (`uv_unwrapper/`)
  y **texture baker con kernels Metal** (`texture_baker/`). Soporte MPS explícito.
- **SPAR3D** (`spar3d/system.py`): antes del LRM, un modelo de **difusión de puntos** (`models/diffusion/`,
  512 puntos XYZRGB) genera la nube completa; el LRM se condiciona con tokens de puntos
  (`point_embedder(batch["pc_cond"])`). `run_image(..., pointcloud=...)` **acepta una nube externa** y salta
  la difusión. → Inyección directa de geometría medida (normalizada al marco canónico del modelo).
- Pérdidas típicas LRM (ver InstantMesh abajo): MSE + LPIPS + máscara + profundidad + normales sobre renders.

### 2.6 InstantMesh + Zero123++ (multivista + reconstrucción)

- **Zero123++ v1.2**: SD con 6 vistas en mosaico 3×2 a **poses fijas** (elevaciones +20°/−10°, azimuts
  alternos 30°…330°), FOV unificado 30°, escala normalizada. ControlNet de **normales** (máscara precisa) y de
  **profundidad** (permite condicionar la multivista con una geometría). 28–75 pasos.
- **InstantMesh** (`src/models/lrm_mesh.py`): encoder DINO ViT‑B/16 con **modulación por cámara**, transformer
  16×1024 → triplano 64²×80 → FlexiCubes (grid 128). Pérdidas (`src/model_mesh.py`):
  `MSE + 2·LPIPS + máscara + 0.5·L1 profundidad + 0.2·normales + regularización FlexiCubes`; se entrena primero
  como NeRF (`instant-nerf-*`) y luego se afina como mesh. Datos: Objaverse filtrado, 32 vistas aleatorias,
  6 de entrada / 4 de supervisión.
- **Lección**: el LRM recibe cámaras explícitas → en teoría podemos darle **fotos reales con poses ARKit**
  (con reescalado al radio canónico), no sólo las de Zero123++. Calidad fuera de distribución: no verificada.

---

## 3. Segmentación

| Modelo | Arquitectura | Params | Velocidad (README) | Vídeo | Core ML / ANE |
|---|---|---|---|---|---|
| **SAM 2.1 tiny/small** | Hiera (embed 96, stages [1,2,7,2]) + FPN → decoder SAM; **memory attention** 4 capas d=256; banco de 7 memorias + punteros de objeto | 38.9M / 46M | 91 / 85 FPS (A100) | Sí, streaming | Viable: encoder + decoder + memory‑attn en 3 modelos; Apple publica conversiones SAM2 Core ML (no verificado aquí) |
| **SAM 2.1 base+/large** | Igual, Hiera mayor | 80.8M / 224M | 64 / 40 FPS | Sí | base+ viable en GPU/ANE a baja FPS; large sólo servidor |
| **MobileSAM** | TinyViT 5M (destilado del ViT‑H de SAM, sólo encoder) + decoder SAM 3.9M | 9.66M | 12 ms GPU (8+4) | No | Muy fácil (ONNX/Core ML), ANE ok |
| **EfficientSAM** | ViT‑T/ViT‑S pre‑entrenado con **SAMI** (MAE que reconstruye features de SAM) | ~10M / ~25M | — | No | Export ONNX/TorchScript incluido (`export_to_onnx.py`) |
| **SAM 3 / 3.1** | Detector DETR condicionado por **texto**/ejemplares + tracker tipo SAM 2, encoder compartido, *presence token*; 3.1 = *Object Multiplex* (memoria compartida multi‑objeto) | 848M | — | Sí | No en tiempo real; servidor (o para *auto‑etiquetado* offline) |

**Mecanismo de memoria SAM 2** (`sam2/modeling/sam2_base.py`, `memory_encoder.py`, `memory_attention.py`):
cada frame → features Hiera; `MemoryEncoder` fusiona máscara predicha + features en una memoria
(64 ch); `MemoryAttention` hace self‑attn + cross‑attn contra las últimas `num_maskmem=7` memorias + los
frames con prompt + *object pointers* (tokens del decoder). Coste por frame constante → streaming. En
`sam2_video_predictor.py` existe `offload_video_to_cpu/offload_state_to_cpu` y `vos_optimized` (torch.compile).

**Para escaneo**: el usuario toca el objeto en el primer frame (punto/caja) → SAM 2 propaga la máscara por
el vídeo del escaneo; además tenemos **profundidad LiDAR**, así que la máscara se puede **reforzar
geométricamente** (proyectar la máscara a 3D, recortar por profundidad, reproyectar a frames siguientes como
prompt de caja) — esto reduce deriva sin necesidad del banco de memoria completo.

---

## 4. Cómo obtener objetos precisos y a escala métrica desde 1 foto (+ pocas fotos / LiDAR)

| Fuente | Qué aporta | Cómo se usa |
|---|---|---|
| Foto única + modelo generativo | Forma completa plausible (incl. lado oculto) en marco **canónico sin escala** | Prior |
| Profundidad LiDAR (ARKit `sceneDepth`) en esa foto | Superficie visible **en metros** + intrínsecos | (a) pointmap de condición (SAM 3D), (b) ICP/escala, (c) nube de SPAR3D |
| Varias fotos reales con poses ARKit | Vistas reales coherentes | multi‑imagen (TRELLIS `run_multi_image`, Hunyuan 2mv), LRM con cámaras (InstantMesh), o *render‑and‑compare* |
| Escaneo parcial (malla/TSDF) | Geometría medida de las zonas vistas | **voxelizar como estructura dispersa** (TRELLIS `run_variant`) o texturizar (TRELLIS.2 `Trellis2TexturingPipeline`) |

**Receta de alineado (adaptada de `layout_post_optimization_utils.py`)**:
1. Máscara del objeto (SAM 2/MobileSAM) → puntos LiDAR del objeto en cámara (metros).
2. Generar malla canónica. Escala inicial = ratio de extensiones del *bounding box* visible
   (o mediana de profundidad) → Umeyama/**ICP con escala** malla‑visible ↔ puntos LiDAR.
3. Refinar (q, t, s) por *render‑and‑compare*: IoU de máscara + L1 de profundidad renderizada vs LiDAR
   (SAM 3D sólo usa máscara; nosotros añadimos profundidad, que es mucho más fuerte).
4. **Fusión**: en zonas observadas, *la medida manda* (reemplazar/deformar la malla generada hacia la
   superficie LiDAR con un campo de desplazamiento suave, p.ej. TSDF ponderada donde la generada tiene peso
   bajo); en zonas no vistas queda la forma generada. Marcar cada vértice con un **flag de confianza**
   (medido / inferido) — útil para el modo topográfico.

---

## 5. Lecciones para ESCANER‑3D (priorizadas)

### P0 — Sustituir “Gemini multivista → reconstrucción” por **generación 3D nativa en servidor + alineado LiDAR**
- Servicio GPU (A100/H100/L40S) con **SAM 3D Objects** como primera opción (fotos reales, máscara, acepta
  pointmap) y **TRELLIS.2** como alternativa de máxima calidad PBR (512³ ≈3 s, 1024³ ≈17 s en H100).
  Hunyuan3D‑2.1 como tercera opción (buena geometría con aristas vivas; textura multivista condicionada).
- El iPhone envía: foto RGB, **máscara**, **profundidad LiDAR + intrínsecos + pose ARKit**. El servidor
  devuelve malla/gaussianos canónicos; **la escala y la pose se resuelven en el iPhone** (Rust core: ICP con
  escala + render‑compare en Metal), pasos de §4.
- Gemini queda, como mucho, para *limpiar/desiluminar* la foto de entrada (papel de Hunyuan Delight), nunca
  para inventar vistas con poses supuestas. Retirar `writeColmap` de poses supuestas.

### P0 — Segmentación on‑device: **MobileSAM (o EfficientSAM‑ViT‑T) para imagen, SAM 2.1‑tiny para vídeo**
- Foto única: MobileSAM (9.7M, ~12 ms GPU) en Core ML; encoder en ANE (fp16), decoder en GPU/ANE;
  embeddings se calculan una vez y cada toque sólo ejecuta el decoder (≈4 ms).
- Escaneo/vídeo: SAM 2.1 tiny (38.9M) dividido en 3 `MLModel` (image encoder, memory encoder, memory
  attention + mask decoder), banco de memoria reducido (3–4 en vez de 7) y a 512–768 px en vez de 1024; ayudado
  por la profundidad LiDAR para re‑promptear con cajas 3D reproyectadas. FPS en iPhone: **no verificado**,
  hay que medir.
- SAM 3 (848M, texto) sólo en servidor: útil para segmentar por concepto (“todas las sillas”) en el modo
  edificios/cuartos o para auto‑etiquetar datos de entrenamiento.

### P1 — **Generación como prior que completa un escaneo real** (no al revés)
- Para objetos escaneados parcialmente (base apoyada, parte trasera inaccesible): voxelizar el escaneo y
  usarlo como estructura dispersa fija/parcialmente fija (patrón `run_variant` de TRELLIS; con
  *inpainting* en el sampler: en cada paso re‑imponer la ocupación medida y sólo muestrear vóxeles no
  observados — técnica tipo RePaint, a implementar nosotros).
- Para texturizar mallas LiDAR (que suelen tener mala textura): `Trellis2TexturingPipeline` o Hunyuan Paint
  condicionado en normales/posición de *nuestra* malla, más la foto real proyectada donde haya cobertura.

### P1 — Modo “pocas fotos reales”
- 2–6 fotos reales alrededor del objeto con poses ARKit → TRELLIS `run_multi_image(mode='multidiffusion')`
  o Hunyuan3D‑2mv (vistas front/left/back/right). Después, el mismo alineado LiDAR. Esto reemplaza el
  objetivo original de “multivista” con vistas **reales**, coherentes por construcción.

### P2 — Modelo propio on‑device (largo plazo)
- Arquitectura recomendada para portar: **SF3D/SPAR3D** (un solo pase feed‑forward, triplano, ya tiene
  kernels Metal de baking y soporte MPS) con la entrada de **nube de puntos LiDAR** en vez de la nube
  difundida (SPAR3D `pointcloud=`). Reentrenar/afinar el encoder de puntos con nubes parciales
  simuladas (renderizar profundidad de Objaverse con ruido tipo LiDAR iPhone, 256×192).
- Alternativa generativa “pequeña”: Hunyuan3D‑2mini‑Turbo (0.6B, ~5 pasos, FlashVDM) cuantizado a 4–8 bit;
  presupuesto en iPhone: ~0.6B params ≈ 0.3–0.6 GB en int4/int8, 5 pasos × DiT + decodificado SDF jerárquico
  en GPU. Viabilidad y tiempos **no verificados**; probar primero en Mac.
- Trucos de velocidad a reutilizar: **guidance distillation** (Hunyuan *Fast*), **step/shortcut
  distillation** (Hunyuan *Turbo*, SAM 3D `shortcut`), CFG sólo en un intervalo de t (TRELLIS), decodificado
  jerárquico/top‑k de SDF (FlashVDM), cascada de resolución (TRELLIS.2).

### P2 — Datos y entrenamiento propios (cuando toque)
- Pipeline tipo `dataset_toolkits` de TRELLIS: Objaverse‑XL + ABO + HSSD + 3D‑FUTURE, filtro estético ≥4.5,
  renders Blender 150 vistas; **añadir** canales que ellos no tienen: profundidad con ruido LiDAR, poses
  ARKit simuladas, escala real (ABO/3D‑FUTURE/HSSD tienen dimensiones plausibles; Objaverse no).
- Objetivo: flow matching con `t` logit‑normal, CFG con p_uncond 0.1, EMA 0.9999 (configuración común en
  TRELLIS/Hunyuan), y pérdidas de reconstrucción LRM (MSE+LPIPS+máscara+profundidad+normales).

### Riesgos / pendientes de verificar
- Licencias (fuera de alcance aquí, pero importan para despliegue: Hunyuan restringe ciertas regiones;
  SAM 3D/SAM 3 licencias propias de Meta; SPAR3D/SF3D licencia comunitaria Stability).
- Tamaño y pasos reales de SAM 3D Objects, TripoSR y SF3D (están en HF/paper, no en el repo).
- Robustez de SAM 3D/SPAR3D con pointmaps **LiDAR** reales (cambio de distribución frente a MoGe/difusión):
  requiere prueba en servidor antes de comprometer arquitectura.
- FPS reales de SAM 2.1‑tiny/MobileSAM en ANE: medir con un prototipo Core ML.
