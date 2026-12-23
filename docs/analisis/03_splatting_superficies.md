# 03 — Optimización de Gaussian Splatting por escena y reconstrucción de superficies

> Estudio de código (no de papers) para diseñar nuestra propia variante de Brush orientada a
> **precisión geométrica en iPhone** (A17/A18/A20 Pro, LiDAR, Metal vía wgpu, núcleo Rust).
> Todos los repos se clonaron con `--depth 1` en `scratchpad/ext/` y se leyeron sin ejecutar nada.
> Brush analizado en el commit `f0c682ccd370c4d1b7fa6ef60c02531587de82d2`, **el mismo que fija
> `core/Cargo.toml`**, así que las rutas de Brush citadas aquí son exactamente las que compilamos.

Repos leídos (rutas relativas a `scratchpad/ext/`):

| Proyecto | Repo | Rasterizador leído |
|---|---|---|
| 3DGS (referencia) | `gaussian-splatting` (graphdeco-inria) | `dgr-3dgs` (rama `dr_aa` de diff-gaussian-rasterization) |
| gsplat | `gsplat` (nerfstudio-project) | `gsplat/cuda/csrc/*` |
| DN-Splatter / AGS-Mesh | `dn-splatter` (maturk) | usa gsplat |
| 2DGS | `2d-gaussian-splatting` (hbb1) | `dsr-2dgs` (diff-surfel-rasterization) |
| PGSR | `PGSR` (zju3dv) | `PGSR/submodules/diff-plane-rasterization` |
| GOF | `gaussian-opacity-fields` (autonomousvision) | `submodules/diff-gaussian-rasterization` (fork GOF) |
| RaDe-GS | `RaDe-GS` (BaowenZ) | `submodules/diff-gaussian-rasterization/cuda_rasterizer/render_forward.cu` |
| Mip-Splatting | `mip-splatting` (autonomousvision) | — |
| 3DGS-MCMC | `3dgs-mcmc` (ubc-vision) | — |
| AbsGS | `AbsGS` (TY424) | — (submódulo no clonado) |
| SuGaR | `SuGaR` (Anttwo) | — (lectura breve) |
| Brush | `brush` | `crates/brush-render/src/kernels`, `bwd/kernels` (CubeCL, no WGSL a mano) |

Convención: **[verificado]** = leído en el código/README; **[no verificado]** = recuerdo del paper,
no encontrado en el repo.

---

## 0. Resumen ejecutivo

1. **Brush ya es muy bueno en lo "fotométrico" y en memoria**, y ya incluye ideas de AbsGS, MCMC,
   Mip-Splatting y PUP-3DGS. Lo que le falta es **todo lo geométrico**: no renderiza profundidad
   ni normales, no tiene pérdida de profundidad, ni de normales, ni de distorsión, y el dataset
   (`SceneBatch`) no transporta profundidad.
2. La vía con mejor relación precisión/coste para nosotros es **RaDe-GS + PGSR "ligero"** sobre
   el rasterizador 3D actual de Brush: por splat se precomputa un **plano de profundidad lineal en
   píxel** (`t = a·dx + b·dy + t_c`) y una **normal por vista** (3+3 floats extra), y se renderizan
   profundidad esperada, profundidad mediana y normal en el mismo bucle de rasterizado. Es
   barato en un rasterizador por teselas como el de Brush y no obliga a reescribir el kernel
   EWA como haría 2DGS.
3. Con LiDAR métrico y poses ARKit no necesitamos alinear escala/desplazamiento (lo que hace 3DGS con
   profundidad monocular): una **log-L1 con bordes (EdgeAwareLogL1 de DN-Splatter) enmascarada por
   la confianza ARKit**, más una consistencia **profundidad↔normal** (2DGS/RaDe-GS, λ=0.05) y una
   pérdida de **aplanado** (escala mínima, PGSR) cubren el 80 % de la ganancia.
4. Mallado: **renderizar profundidad mediana → nuestra TSDF dispersa en Rust → Surface Nets**.
   Es lo que hacen 2DGS, PGSR, RaDe-GS y DN-Splatter (Open3D `ScalableTSDFVolume`). Marching
   tetrahedra (GOF/RaDe-GS) requiere una triangulación de Delaunay de ~9·N puntos con CGAL: no es
   viable en iPhone.

---

## 1. Brush (lo que ya tenemos)

### 1.1 Representación y rasterizado

- Splats 3D: `transforms [N,10]` = medias(3) + quat(4) + log-escalas(3), `sh_coeffs [N,C,3]`,
  `raw_opacities [N]` (`crates/brush-render/src/gaussian_splats.rs`). Modos `SplatRenderMode::{Default, Mip}`.
- Pipeline en `crates/brush-render/src/render.rs` (`SplatOps::render` para `CubeBackend`):
  1. `kernels::project_forward::project_forward_kernel`: culling por FOV, profundidad de la media
     (`depths[...] = mean_c.z()`), cuenta de teselas por splat.
  2. **Ordenación en dos fases sin claves de 64 bits**: `radix_argsort(depths, …, 32)` de los visibles
     y después `radix_argsort(tile_id_from_isect, …, bits)` con `bits = log2(num_tiles)` sobre las
     intersecciones ya generadas en orden de profundidad (ordenación estable). gsplat y 3DGS usan
     una clave de 64 bits `tile_id << 32 | depth` (`gsplat/cuda/csrc/IntersectTile.cu:197`). La
     variante de Brush ahorra ancho de banda: es la buena para GPU móvil.
  3. `prefix_sum` (crate `brush-scan`) → `tile_offsets`.
  4. `kernels::project_visible`: escribe por splat visible **9 lanes** (`PROJECTED_LANES = 9`,
     `kernels/helpers.rs`): `xy, conic(3), opacidad, rgb`.
  5. `kernels::rasterize::rasterize_kernel`: una workgroup de 16×16 (= `TILE_SIZE` 256) por tesela, un
     hilo por píxel, lotes cooperativos en memoria compartida (`local_batch`), corte alfa 1/255, α
     máx 0.999, terminación con T ≤ 1e-4. Con `bwd_info` acorta `tile_offsets[tile*2+1]` al último
     splat útil, así el backward termina antes.
- **Backward** (`bwd/kernels/rasterize_backwards.rs`): un hilo **por splat** (`SPLAT_BATCH = 32`,
  un SIMD-group de Apple), estado de píxel en memoria compartida (`pix_state`, 4 floats/píxel:
  color restante + T), planificación diagonal y **un atómico por componente y lote**. Atómicos f32
  nativos o CAS según el dispositivo. Proyección inversa en `bwd/kernels/project_backwards.rs`.
- Anti-aliasing: `compensate_cov2d` (filtro 2D de Mip-Splatting si está en modo `Mip`) y **filtro 3D
  de Mip-Splatting** como suelo de escala por splat (`compute_min_scale` en `brush-train/src/train.rs`,
  `min_scale_factor = 0.1`, se recalcula en cada refine y se congela al 90 % del entrenamiento).

### 1.2 Pérdidas

- `brush-loss/src/lib.rs::image_loss`: kernel fusionado L1 + SSIM (ventana gaussiana de 11 taps) que
  reduce por teselas de 16×16 sin materializar el mapa por píxel. El GT viaja como RGBA8 empaquetado en u32.
  Pesos: `ssim_weight = 0.2` → `0.8·L1 − 0.2·SSIM`. Opcionalmente alpha-matching (0.1) y LPIPS (0 por defecto).
- **No hay** pérdida de profundidad, normales, distorsión ni regularizadores de escala u opacidad en la
  función de pérdida. El "decaimiento de opacidad" se aplica fuera del gradiente (ver 1.3).

### 1.3 Densificación (`brush-train/src/train.rs::refine`, `stats.rs`)

| Mecanismo | Brush | Origen de la idea |
|---|---|---|
| Señal de crecimiento | `grad.refine += ‖v_xy·(W,H)‖ / final_a` **por píxel** (suma de normas = absgrad), acumulado con **máximo entre vistas** (`RefineRecord::gather_stats`) | AbsGS (suma de \|grad\| por píxel) + máximo como GOF `xyz_gradient_accum_abs_max` |
| Umbral | `growth_grad_threshold = 0.0025`, y solo crece una fracción `growth_select_fraction = 0.25` elegida por muestreo multinomial ponderado por gradiente | propio |
| Split | Determinista, "consciente de la covarianza": contracción por eje `k` (1/√2 en el eje mayor), hijos en ±offset a lo largo del eje, opacidad `1-(1-α)^{1/√2}` | propio (≈ conservación de masa de MCMC) |
| Poda | α < 1/255, escala > 100× extensión, fuera de límites, NaN. **No poda por escala mínima** (comentario explícito: los splats planos son legítimos) | — |
| Reposición | Los splats podados se **reemplazan** muestreando por `opacidad × visibilidad` (presupuesto constante) | 3DGS-MCMC (relocation) |
| Splats enormes en pantalla | `split_at_screen_size = 0.5`: se dividen en vez de matarlos | — |
| Ruido | Ruido en medias `∝ (1-α)^150 · lr_mean · 50` solo en visibles | 3DGS-MCMC (`op_sigmoid`) |
| Reset de opacidad | **No hay**. En su lugar, decaimiento `−0.004·(1−t)` en cada refine | — |
| Calendario | `refine_every = 200`, crecimiento 0→15 000, total 30 000, `max_splats = 10M` | — |
| LOD | `lod.rs`: puntuación PUP-3DGS (`log det` de un Hessiano 6×6 aproximado) y diezmado + afinado | PUP 3D-GS |

Optimizador: `adam_scaled.rs`, Adam con escalas de LR por columna. Para las medias, LR exponencial
`2e-5 → 2e-7` × `median_scale`; para el SH, LR reducido /10 en bandas ≥ 1.

### 1.4 Coste y memoria

- Memoria por splat entrenable ≈ (10 + 48 + 1) floats × 3 (parámetro + 2 momentos de Adam) ≈ 0.7 kB
  con SH de grado 3, más los buffers de proyección e intersecciones. 1M de splats ≈ 0.7–1 GB. En un
  iPhone de 8 GB (con un límite práctico de ~3–4 GB por app) el techo realista es de ~2–3M splats con
  SH 3 a 1080p. **[estimación propia, no medida]**
- Lo caro es el backward: atómicos, sobre todo cuando muchos splats grandes cubren muchas teselas.
  De ahí `split_at_screen_size`.

---

## 2. 3DGS de referencia (graphdeco-inria)

| Aspecto | Implementación (archivo/función) |
|---|---|
| Representación | Gaussianas 3D, EWA, teselas 16×16, clave 64 bit tesela\|profundidad |
| Profundidad | `dgr-3dgs/cuda_rasterizer/forward.cu:375`: **profundidad inversa esperada** `Σ (1/z_i)·α_i·T_i` con `z_i` = profundidad del **centro**. Backward: `dL_dtz -= dL_dinvdepth / z²` (`backward.cu:315`) |
| AA | `antialiasing` → `h_var = 0.3` en la cov 2D y compensación de opacidad `sqrt(det/det+h)` (≈ Mip 2D) |
| Fotométrica | `(1−0.2)·L1 + 0.2·(1−SSIM)` (`train.py:126`) |
| Profundidad | `train.py:130-137`: `|invD_render − invD_mono| · mask`, con peso **exponencial 1.0 → 0.01** en 30k (`depth_l1_weight_init/final`) |
| Alineación mono | `utils/make_depth_scale.py::get_scales`: escala y desplazamiento por imagen en inversa de profundidad con mediana/MAD contra los puntos COLMAP; descarta vistas con escala fuera de [0.2, 5]× la mediana (`scene/cameras.py:69`) |
| Densificación | `scene/gaussian_model.py`: media de ‖∇xy‖ ≥ `2e-4`; clone si `max_scale ≤ 0.01·extent`, split N=2 con escala /1.6 si es mayor; poda con α < 0.005 y radio 2D > 20; **reset de opacidad cada 3000** iteraciones; densificación entre 500 y 15 000, cada 100 |
| Exposición | Afín por imagen opcional (`exposure_lr 0.01→0.001`) |
| Conteo típico | ~3.2M en Mip-NeRF360 (tabla de gsplat, ver §3) |

Lección: la profundidad de 3DGS es la del **centro** de la gaussiana, no la de la intersección
rayo-gaussiana. Es sesgada en splats inclinados y es la razón de que sus mallas sean malas.

---

## 3. gsplat (nerfstudio)

### 3.1 Rasterizado y modos de render
- `gsplat/rendering.py::rasterization`, `render_mode ∈ {RGB, D, ED, RGB+D, RGB+ED, …}`: `D` = `Σ w_i z_i`
  (acumulada), `ED` = `Σ w_i z_i / Σ w_i` (esperada normalizada). `z_i` es la profundidad del centro.
- Claves de intersección de 64 bits `iid | tile_id<<32 | depth` (`IntersectTile.cu:197`); modo `packed`
  (listas dispersas por cámara) para ahorrar memoria.
- **Modo 2DGS** (`rasterization_2dgs`, `RasterizeToPixels2DGSSerialBatchFwd.cu`): `ray_transforms`
  (matriz 3×3 por splat), intersección rayo-surfel por producto vectorial de dos planos
  (`ray_cross = cross(h_u, h_v)`, l.356), filtro paso-bajo `FILTER_INV_SQUARE_2DGS = 2`,
  `min(rho3d, rho2d)`, **normales**, **distorsión** (`2·(vis·d·(1−T) − vis·Σ…)`, l.417) y **mediana**
  (primer splat con T < 0.5, guarda `median_ids` para el backward).

### 3.2 Estrategias
| Estrategia | Parámetros por defecto (`gsplat/strategy/*.py`) |
|---|---|
| `DefaultStrategy` | `grow_grad2d 2e-4`, `grow_scale3d 0.01`, `prune_opa 0.005`, `prune_scale3d 0.1`, `reset_every 3000`, `refine 500→15000 cada 100`. `absgrad=True` lee `.absgrad` de `means2d` (con umbral 6e-4 en benchmarks) |
| `MCMCStrategy` | `cap_max 1M`, `noise_lr 5e5`, `refine 500→25000 cada 100`, `min_opacity 0.005`; `_relocate_gs` (muertos → vivos por muestreo de opacidad), `_add_new_gs` (+5 %), `inject_noise_to_position` (ruido ∝ `Σ · sigmoid(−100(α−0.005))`) |
| Reubicación MCMC | `relocation.py::compute_relocation` + kernel: `α_new = 1 − (1−α)^{1/n}` y escala re-normalizada con coeficientes binomiales (ecuación 9 del paper), tabla `binoms 51×51` |
| Config MCMC (`simple_trainer.py:1593`) | `init_opa 0.5`, `init_scale 0.1`, **`opacity_reg 0.01`** (media de sigmoid), **`scale_reg 0.01`** (media de exp(escala)) |

### 3.3 Pérdidas de profundidad y normales
- `losses.py::depth_l1_loss`: L1 en **disparidad** (1/z) × `scene_scale`, con λ = **1e-2**, evaluada
  solo en los **puntos SfM proyectados** (`grid_sample` sobre el render `ED`, `simple_trainer.py:971`),
  es decir, supervisión **dispersa**. Es lo más parecido a usar los puntos LiDAR crudos.
- También están `pearson_depth_loss` (para mono), `normal_cosine_loss`, `log_l1` y `lidar_distance_loss`.
- Entrenador 2DGS (`examples/simple_trainer_2dgs.py:180-194`): `depth_lambda 1e-2`, `normal_lambda 5e-2`
  desde la iteración 7000, `dist_lambda 1e-2` desde la 3000.

### 3.4 Rendimiento reportado [verificado, `docs/source/tests/eval.rst`, A100, Mip-NeRF360]
| Config | PSNR | Nº GS | Mem | Tiempo |
|---|---|---|---|---|
| default | 29.00 | 3.24M | 5.62 GB | 19.4 min |
| absgrad | 29.11 | 2.47M | 4.40 GB | 18.1 min |
| mcmc 1M | 29.18 | 1.00M | **1.98 GB** | 15.4 min |
| mcmc 3M | 29.65 | 3.00M | 4.99 GB | 27.6 min |

Además: gsplat usa **hasta 4× menos memoria** que el 3DGS de Inria con la misma calidad (README).
**Conclusión para iPhone: MCMC con tope fijo da la mejor calidad por byte**, y Brush ya funciona
casi así (tope + reposición).

---

## 4. DN-Splatter / AGS-Mesh (smartphone + LiDAR)

Es el proyecto más cercano a nuestro caso: datos de iPhone (MuSHRoom), profundidad de sensor y normales.

| Aspecto | Código |
|---|---|
| Base | Splatfacto (gsplat) con `two_d_gaussians=True` (fuerza una escala pequeña) |
| Normales por splat | `dn_model.py:542-565`: normal = **eje de escala mínima** rotado (`argmin(scales)` → one-hot → `R·e`), con el signo orientado hacia la cámara; se rasteriza como si fuera color y se normaliza |
| Profundidad render | `RGB+ED` (esperada); donde α=0 se rellena con el máximo |
| Pérdida de profundidad por defecto | `DepthLossType.EdgeAwareLogL1` (`losses.py:185`): `log(1+|D̂−D|)` ponderada por `exp(−|∇I|)` en x e y, máscara `gt > depth_tolerance (0.1 m)` |
| Peso | Recomendado `depth_lambda 0.2` (README). **Ojo, bug**: `DNRegularization.get_depth_loss` hace `depth_loss += λ·depth_loss`, así que el peso efectivo es (1+λ) |
| Normales | `normal_lambda 0.1`, L1 sobre normales mono (Omnidata/DSINE) o **"pseudo-normales a partir de la profundidad del sensor"** (`normal_supervision="depth"`), más TV sobre las normales |
| Escala | `get_scale_loss`: media de `min(exp(scales))` (aplanado, como PGSR) |
| AGS-Mesh | Hasta 7k usa toda la profundidad; después **solo píxeles con `confidence_map>0`**, una confianza que sale de la **consistencia profundidad-normal** (`scripts/depth_normal_consistency.py`). Las normales se filtran fuera de bordes dilatados y por error angular > 0.1 rad respecto a la normal del render (desde 15k) |
| Mono | `PearsonDepth` + `LocalPearsonDepthLoss` (parches de 128) para profundidad sin escala |
| Mallado | `gs-mesh o3dtsdf` recomendado (TSDF de Open3D, como 2DGS); también `dn` (backproyección de profundidad y normales → Poisson), `gaussians` (centros + normales → Poisson), `sugar-coarse`. Objetos pequeños: voxel 0.004, trunc 0.02 |

Lecciones: (1) para profundidad de sensor la mejor opción es **log-L1 con bordes** (robusta a los
errores grandes del LiDAR en bordes y superficies oscuras); (2) hay que **filtrar la profundidad del
sensor** con la consistencia profundidad-normal cuando el modelo ya converge; (3) derivar normales de la
propia profundidad LiDAR es una alternativa sin red neuronal.

---

## 5. 2D Gaussian Splatting (hbb1)

| Aspecto | Código (`dsr-2dgs/cuda_rasterizer/forward.cu`, `2d-gaussian-splatting/`) |
|---|---|
| Representación | Surfels 2D (2 escalas + rotación); la normal es el tercer eje |
| Intersección | l.355-362: `k = px·Tw − Tu`, `l = py·Tw − Tv`, `p = cross(k,l)`, `s = p.xy/p.z` → coordenadas (u,v) en el surfel; `rho = min(rho3d, FilterInvSquare(=2)·‖d‖²)` (filtro paso-bajo para surfels degenerados) |
| Profundidad | `depth = s.x·Tw.x + s.y·Tw.y + Tw.z` (**profundidad real de intersección**); `D = Σ w·depth`; **mediana** = la última profundidad con `T > 0.5` |
| Distorsión | l.399-402: versión O(1) por píxel del paper (apéndice), en espacio NDC `m = f/(f−n)·(1−n/depth)`; acumula `M1, M2` |
| Pérdidas | `train.py:74-88`: RGB 0.8 L1 + 0.2 D-SSIM; **normal** `λ=0.05` desde 7000: `1 − n_render·n_surf`, con `n_surf = depth_to_normal(surf_depth)` (diferencias finitas) × α; **distorsión** `λ_dist`: 0 por defecto, **1000 en DTU**, 100 o 10 en TnT (`scripts/*_eval.py`) |
| surf_depth | `depth_ratio`: 1 = mediana (escenas acotadas), 0 = esperada (no acotadas, menos "disk aliasing") (`gaussian_renderer/__init__.py:141`) |
| Densificación | La de 3DGS |
| Mallado | `utils/mesh_utils.py::extract_mesh_bounded`: Open3D `ScalableTSDFVolume`; DTU: `voxel 0.004, sdf_trunc 0.016 (4·voxel), depth_trunc 3.0`. `extract_mesh_unbounded`: contracción esférica + truncamiento adaptativo `5·voxel/(2−‖x‖)` + marching cubes. `post_process_mesh` conserva los clústeres grandes |
| Resultados [verificado, README] | **DTU Chamfer 0.80 (paper) / 0.74 (reproducción)**; TnT F1 0.32 (reproducción) |

Lección: la profundidad **mediana** y la **consistencia profundidad↔normal** son las dos piezas que
más mejoran el mallado. La distorsión ayuda en objetos (DTU), pero en escenas grandes se baja mucho.

---

## 6. PGSR (Planar-based GS)

| Aspecto | Código |
|---|---|
| Representación | Gaussianas 3D aplanadas. Normal = eje mínimo (`get_normal`) |
| Render plano | `gaussian_renderer/__init__.py:130-155`: por splat se pasan `local_normal` (3), 1 y `local_distance = |n·p_cam|` (distancia del plano a la cámara) como canales "all_map"; el kernel (`diff-plane-rasterization/forward.cu:404`) calcula **`plane_depth = D / −(n·ray)`** por píxel a partir de la normal y la distancia **renderizadas** (sin sesgo en planos inclinados) |
| Escala | `scale_loss_weight = 100` × media de la **escala mínima** de los visibles |
| Single-view | Desde 7000, `λ = 0.015`: `|n_depth − n_render|₁ · (1 − ∇I)²` (se pondera menos en los bordes de la imagen) |
| Multi-view geo | Desde 7000, `λ = 0.03`: se renderiza una **vista vecina**, se reproyecta ida y vuelta (ref→vecina→ref) usando las dos profundidades plano y la pérdida es `mean(exp(−e)·e)` con `e` = error de píxel; se enmascara si `e > 1 px` (oclusión) |
| Multi-view fotométrica | `λ = 0.15`: **NCC** en parches de 7×7 (`patch_size 3`) en gris, deformados por la **homografía del plano** `H = K'(R − t·nᵀ/d)K⁻¹`, con hasta 102 400 píxeles muestreados y `ncc_scale 0.5` |
| Densificación | 3DGS + AbsGS: `densify_abs_grad_threshold 8e-4`, `abs_split_radii2D_threshold 20`, `max_abs_split_points 50k`, `max_all_points 6M`, `percent_dense 0.001` |
| Apariencia | `app_model`: afín por imagen `exp(a)·I + b` (exposición) |
| Mallado | `render.py`: TSDF Open3D, `voxel 0.002` por defecto, `sdf_trunc 4·voxel`, `max_depth 5`; filtro opcional que descarta píxeles con **ángulo de incidencia > 80°** |
| Resultados [verificado, README] | **DTU 0.53 (paper) / 0.47 (código v1.0)**, 0.5 h; **TnT F1 0.50 / 0.51**, 45 min–1.2 h |

Lección: lo que más precisión da es la **consistencia multivista geométrica + NCC con homografía
de plano**, pero cuesta un render extra por paso (≈2× tiempo). La pérdida de normal single-view y la
de escala mínima son casi gratis.

---

## 7. Gaussian Opacity Fields (GOF)

| Aspecto | Código |
|---|---|
| Intersección | `forward.cu:500-525`: con `view2gaussian` (10 floats), resuelve la cuadrática a lo largo del rayo: `t* = −B/2A` (punto de **máxima densidad en el rayo**), `min_value = C − B²/4A`; `alpha = α·exp(−½·min_value)` |
| Normal | Gradiente de la cuadrática en el punto (por píxel y splat, no constante por splat) |
| Profundidad | "mediana" = `t` del último splat con `T > 0.5`; distorsión en NDC como 2DGS |
| Pérdidas | `train.py:161-188`: RGB + **distorsión λ=100** (1000 en DTU) desde 15 000 + **profundidad-normal λ=0.05** desde 15 000 |
| Densificación | `densify_and_prune`: además del gradiente normal, gradiente **absoluto** con umbral dinámico `Q = quantile(grads_abs, 1 − ratio)` (crecen tantos por absgrad como por el criterio clásico) |
| Filtro 3D | De Mip-Splatting (`compute_3D_filter`) |
| Mallado | `extract_mesh.py`: puntos = **centro + 8 esquinas de la caja a 3σ** de cada gaussiana → **Delaunay (CGAL, tetra-nerf)** → opacidad evaluada en los vértices renderizando todas las vistas → `sdf = α − 0.5` → **marching tetrahedra** + **8 pasos de búsqueda binaria** sobre las aristas |
| Coste | README: "TnT en ~24 min, bicycle ~45 min" tras la fusión de operaciones. Delaunay de ~9N puntos es pesado en CPU y memoria |
| Resultados | No están en el README. [no verificado: paper DTU ≈ 0.74, TnT F1 ≈ 0.46] |

Lección: la idea de **profundidad = punto de máxima densidad en el rayo** es el "estándar oro" de
precisión para 3DGS. El mallado por tetraedros es adaptativo y muy bueno en escenas no acotadas,
pero **no apto para iPhone**. En su lugar nos sirve la TSDF.

---

## 8. RaDe-GS (Rasterizing Depth)

| Aspecto | Código |
|---|---|
| Idea clave | `render_forward.cu:73-244`: para cada gaussiana y vista se precomputa un **`ray_plane = (a, b, t_c)`** tal que la profundidad del punto de máxima densidad en el rayo de un píxel desplazado `d` del centro es **lineal**: `t = a·dx + b·dy + t_c` (l.513). La **normal** es constante por splat y vista (`normal_vector = normalize(nJ·(−a', −b', −1))`) |
| Coste | 3 floats + 3 floats extra por splat proyectado; una FMA por par píxel-splat. Prácticamente el mismo coste que el 3DGS normal |
| Mediana | `before_median = T > 0.5; mDepth = before_median ? t : mDepth` |
| Pérdidas | `train.py:142-189`: desde 7000, `λ_depth_normal 0.05` (con `depth_ratio` 0 = esperada; admite mezcla esperada/mediana con `depth_double_to_normal`), y **multivista de PGSR**: `λ_geo 0.02`, `λ_ncc 0.3` (submódulo `warp-patch-ncc`) |
| Apariencia | `use_decoupled_appearance` 0..3 (ninguna / GS / GOF / PGSR) |
| Mallado | `mesh_extract.py`: TSDF Open3D con `voxel 0.002` sobre la profundidad esperada o la mediana; `mesh_extract_tetrahedra.py` (estilo GOF) |
| Resultados | No están en el README. [no verificado: paper DTU ≈ 0.68, TnT ≈ 0.43 sin multivista] |

**Lección clave para nosotros**: RaDe-GS da profundidad y normales "de superficie" **sin cambiar de
primitiva** y con coste marginal. Es el candidato ideal para el kernel de Brush.

---

## 9. Mip-Splatting, 3DGS-MCMC, AbsGS, SuGaR

### Mip-Splatting
- Filtro 3D: `filter_3D = dist_min / focal · sqrt(0.2)` (`scene/gaussian_model.py:190`), aplicado a la
  escala como `sqrt(s² + f²)` y a la opacidad como `sqrt(det1/det2)`; se recalcula cada 100 iteraciones.
- Filtro 2D: `kernel_size = 0.1` en la cov 2D.
- **Brush ya lo implementa** (`compute_min_scale`, `min_scale_factor = 0.1`, `apply_scale_floor` en
  los kernels). Para geometría, **ojo**: el suelo de escala impide los splats infinitamente finos.
  Eso es bueno contra el aliasing, pero añade un grosor mínimo de ≈0.3 px de cámara a la superficie.
  Con depth+normal conviene mantenerlo.

### 3DGS-MCMC
- `train.py:100-142`: `opacity_reg 0.01·mean(α)`, `scale_reg 0.01·mean(s)`; relocalización de muertos
  (α ≤ 0.005) y `add_new_gs` +5 % hasta `cap_max` (configs por escena: 1M–5M, por ejemplo `bicycle` 5M,
  `room` 1.5M); ruido `randn · op_sigmoid(1−α; k=100, x0=0.995) · noise_lr(5e5) · lr_xyz` multiplicado
  por la covarianza; inicialización aleatoria posible (`init_type random`).
- Ventaja: **memoria predecible** (tope fijo). Es justo lo que queremos en iPhone.

### AbsGS
- `densify_grad_abs_threshold = 4e-4` junto al clásico `2e-4` (`arguments/__init__.py:89-90`): split
  por gradiente absoluto (suma de normas por píxel, sin cancelación entre píxeles) y clone por el
  gradiente normal. Resuelve el "sobre-reconstruido" en zonas de alta frecuencia. **Brush ya usa la
  señal absoluta** (`grad.refine += len`).

### SuGaR (breve)
- `sugar_trainers/coarse_density.py`: entropía de opacidad (7k-9k, ×0.1) para binarizarla, y luego
  **regularización SDF** (desde 9k): la SDF "ideal" derivada de la densidad debe coincidir con la estimada
  en muestras cercanas a la superficie; normales mejores. Extracción: muestreo del nivel de densidad
  → **Poisson**; después, "refined SuGaR" con gaussianas ancladas a la malla.
- Superado en precisión por 2DGS/PGSR [no verificado: paper DTU ≈ 1.33]. La idea útil para nosotros
  es la de **regularizar los splats contra una SDF**, que en nuestro caso ya existe (la TSDF LiDAR).

---

## 10. Tablas comparativas

### 10.1 Cómo se renderiza la geometría

| Método | Primitiva | Profundidad por par píxel-splat | Normal | Mediana | Distorsión | Coste extra |
|---|---|---|---|---|---|---|
| 3DGS | 3D | z del centro (inversa) | — | — | — | mínimo |
| gsplat D/ED | 3D | z del centro | — | — | — | mínimo |
| DN-Splatter | 3D aplanada | z del centro (ED) | eje mínimo (por splat) | — | — | 2º rasterizado de normales |
| 2DGS | surfel 2D | intersección rayo-plano exacta | eje del surfel | sí | sí | kernel nuevo, ~1.2-1.5× [no medido] |
| PGSR | 3D aplanada | `d/(n·ray)` de la normal y distancia renderizadas | eje mínimo | — | — | +5 canales; multivista ≈2× |
| GOF | 3D | máx. densidad en el rayo (cuadrática) | gradiente por píxel | sí | sí | alto (10 floats/splat, por píxel) |
| **RaDe-GS** | 3D | **lineal `a·dx+b·dy+t_c`** (≈ máx. densidad) | por splat y vista | sí | — | **+6 floats/splat, 1 FMA** |

### 10.2 Pérdidas y pesos (todo verificado en código)

| Método | RGB | Profundidad | Normal | Distorsión | Escala/opacidad | Multivista |
|---|---|---|---|---|---|---|
| 3DGS | 0.8 L1 + 0.2 DSSIM | invD L1, 1.0→0.01 (mono alineada) | — | — | — | — |
| gsplat | lerp(L1, SSIM, 0.2) | disparidad L1 ×1e-2 (puntos SfM) | 2DGS: 0.05 desde 7k | 2DGS: 0.01 desde 3k | MCMC: 0.01 / 0.01 | — |
| DN-Splatter | 0.8 L1 + 0.2 DSSIM | EdgeAwareLogL1 ×0.2 (sensor) | L1 + TV ×0.1 | — | min-escala | — |
| 2DGS | idem | — | 1−n·n, 0.05 desde 7k | 0 / 1000 DTU / 10-100 TnT | — | — |
| PGSR | idem | — | L1 ponderada por (1−∇I)², 0.015 desde 7k | — | min-escala ×100 | geo 0.03, NCC 0.15 desde 7k |
| GOF | idem | — | 1−n·n, 0.05 desde 15k | 100 (1000 DTU) desde 15k | — | — |
| RaDe-GS | idem | — | 1−n·n, 0.05 desde 7k | — | — | geo 0.02, NCC 0.3 desde 7k |
| Brush | 0.8 L1 − 0.2 SSIM | **—** | **—** | **—** | decaimiento de opacidad (sin gradiente) | **—** |

### 10.3 Precisión reportada

| Método | DTU Chamfer (mm) ↓ | TnT F1 ↑ | Fuente |
|---|---|---|---|
| 2DGS | 0.80 (paper) / 0.74 (repro) | 0.32 (repro) | README [verificado] |
| PGSR | 0.53 (paper) / 0.47 (código) | 0.50 / 0.51 | README [verificado] |
| GOF | ≈0.74 | ≈0.46 | [no verificado] |
| RaDe-GS | ≈0.68 | ≈0.43 | [no verificado] |
| SuGaR | ≈1.33 | — | [no verificado] |
| 3DGS | ≈1.96 (según tablas de 2DGS) | ≈0.09 | [no verificado] |

---

## 11. Lecciones para ESCANER-3D (plan priorizado para Brush)

Principios: (a) **la LiDAR es métrica y las poses ARKit también**, así que no hace falta alinear
escala ni desplazamiento; (b) cada canal extra en el rasterizado cuesta memoria compartida y
atómicos en el backward, así que hay que añadir el mínimo; (c) todo debe ir en CubeCL dentro de los
kernels existentes y no como ops de tensor sueltas (Brush evita materializar mapas por píxel en el
grafo).

### P0 — Datos: profundidad LiDAR y confianza en el batch
- **Dónde**: `crates/brush-dataset/src/scene.rs::SceneBatch`, añadir `depth: Option<TensorData>`
  (f16 o f32, `[h_d, w_d]`) y `depth_conf: Option<TensorData>` (u8). Desde nuestro núcleo,
  `core/src/splat.rs::train` las rellena con la `sceneDepth` de ARKit (256×192) o, mejor, con la
  **profundidad densificada por PromptDA** que ya calculamos en el Neural Engine
  (`core/src/depth_prep.rs` + `ml/promptda`), a resolución de entrenamiento.
- Usar solo **confianza ARKit = 2 (alta)** en la máscara. Descartar profundidades por encima de
  ~4 m, donde el error de la LiDAR del iPhone crece mucho [estimación].
- Precomputar una vez por frame, en CPU, la **normal derivada de la LiDAR** (producto vectorial de
  diferencias finitas sobre la profundidad suavizada) para la supervisión de normales de P2. No hace
  falta ninguna red.

### P0 — Rasterizar profundidad, alfa y normal al estilo RaDe-GS
- **Dónde**:
  - `kernels/helpers.rs`: `PROJECTED_LANES 9 → 15` (+`ray_plane a, b, t_c` y +`normal xyz`), ampliar
    `Splat`, `write_projected_splat` y `read_projected_splat`. Memoria compartida del forward:
    256×15×4 B = 15 kB (< 32 kB de threadgroup en Apple).
  - `kernels/project_visible.rs`: calcular `ray_plane` y la normal en cámara (portar
    `RaDe-GS/.../render_forward.cu:73-244`, función de cov 2D + plano).
  - `kernels/rasterize.rs::rasterize_kernel`: añadir acumuladores `D = Σ w·t`, `N = Σ w·n`, y la
    mediana (`if t_acc > 0.5 { med = t }`). Con `bwd_info`, escribir `out_depth[pix]` (D, med, α) y
    `out_normal[pix]`. Variante comptime `render_geo` para no pagarlo en el visor.
  - `bwd/kernels/rasterize_backwards.rs`: ampliar `pix_state` de 4 a 8 floats (D restante, N restante 3)
    y `SplatGrad` con `ray_plane(3)` y `normal(3)`. Los gradientes de la mediana van solo al splat
    "mediano" (como 2DGS/gsplat con `median_ids`): guardar el índice de intersección mediana por píxel.
  - `bwd/kernels/project_backwards.rs`: VJP de `ray_plane` y la normal → media, quat y escala.
  - `bwd/burn_glue.rs::SplatOutputDiff`: añadir `depth: Tensor<3>` y `normal: Tensor<3>` en el grafo
    autodiff (como `img`).
- **Por qué RaDe-GS y no 2DGS**: mantiene el kernel EWA, el filtro Mip y toda la densificación de
  Brush; el coste es una FMA y 6 floats. 2DGS exigiría un proyector y un backward nuevos
  (`ray_transforms`), y el filtro 3D de Mip no encaja con surfels.
- Validación: los tests de diferencias finitas de Brush (`brush-render/src/tests/mod.rs`, modo
  `smooth_cutoff`) sirven para validar los nuevos gradientes.

### P0 — Pérdida de profundidad con LiDAR
- **Formulación recomendada**: DN-Splatter `EdgeAwareLogL1` sobre la **profundidad esperada
  normalizada** `D/α` (o la mediana a partir de ~60 % del entrenamiento):
  `L_d = λ_d · mean_{conf=2, gt>0.1} [ exp(−|∇I|) · log(1 + |D̂ − D_lidar|) ]`.
  - λ_d = **0.2** (DN-Splatter, pero sin su bug de (1+λ)); **sin decaimiento a 0.01** como 3DGS, que lo
    hace porque su profundidad es mono y poco fiable. Recomendación: decaer a 0.05, no a 0.01.
  - AGS-Mesh: a partir de ~7k pasos (o del 25 %), enmascarar además los píxeles donde la normal
    LiDAR y la normal del render discrepan más de ~0.1 rad (consistencia), para no copiar errores del
    sensor en bordes y superficies oscuras o especulares.
  - Si se usa la LiDAR cruda (256×192) en vez de PromptDA: hacerlo como gsplat, muestreando el
    render en los **puntos LiDAR proyectados** (supervisión dispersa) en vez de reescalar la imagen de profundidad.
- **Dónde**: nuevo kernel `depth_loss` en `crates/brush-loss/src/lib.rs`, siguiendo el patrón de
  `image_loss_forward_kernel` y `image_loss_backward_kernel` (reducción por teselas de 16×16, la
  profundidad GT como u16 en mm o f16). Se llama en `brush-train/src/train.rs::step` junto a `image_loss`.
  Configuración nueva en `brush-train/src/config.rs::TrainConfig`: `depth_weight`, `depth_weight_end`,
  `depth_conf_min`, `depth_max_m`.

### P1 — Consistencia profundidad↔normal + aplanado
- `L_n = λ_n · mean[ w(∇I) · (1 − n_render · n_from_depth(D̂)) ]`, con λ_n = **0.05** (2DGS/RaDe-GS)
  desde el 25 % del entrenamiento y `w = (1−∇I)²` (PGSR). `n_from_depth` se calcula con diferencias
  finitas sobre la profundidad renderizada (cuidado con la intrínseca: usar `camera.rs`).
- Aplanado: `L_s = λ_s · mean_visibles(min_axis(exp(log_scale)))`. PGSR usa λ=100 con escalas en
  unidades de escena, y nosotros en metros, así que conviene empezar más bajo y ajustar. Se puede
  aplicar **directamente en el gradiente** de `log_scales` dentro de `adam_scaled.rs` o como término
  en `train.rs::step` (barato: N floats).
- Supervisión de normales externa (opcional): L1 contra la normal LiDAR de P0 con λ = 0.05–0.1 (DN-Splatter).
- **Dónde**: kernel `normal_consistency_loss` en `brush-loss` (necesita vecinos 3×3: el mismo patrón de
  carga en teselas que el SSIM); el término de escala en `train.rs::step`.

### P1 — Densificación para memoria limitada
- **Mantener la base de Brush** (absgrad + máximo entre vistas + reposición tipo MCMC + tope
  `max_splats`). Es básicamente "MCMC con señal absgrad", la combinación con mejor calidad por byte
  según la tabla de gsplat. Ajustes:
  1. `max_splats` según el presupuesto de memoria **medido** en el dispositivo (no 10M): de ~0.8M a 1.5M
     en "estándar/alta", según nuestros presets de `core/src/splat.rs::TrainOptions::preset`.
  2. Añadir `opacity_reg` y `scale_reg` de MCMC (0.01 / 0.01) como opción: reducen los splats
     semitransparentes, que son los que estropean la profundidad mediana.
  3. **Densificación guiada por profundidad** (propia): en cada `refine`, en las zonas donde
     `|D̂ − D_lidar| > τ` o α < 0.5 con LiDAR válida, **sembrar splats en los puntos LiDAR
     retroproyectados** en vez de solo dividir. Se implementa en `train.rs::refine` antes de
     `refine_splats`, usando el presupuesto de podados (`pruned_count`).
  4. **Poda por espacio libre con nuestra TSDF** (propia, inspirada en SuGaR): los splats cuyo centro cae
     en vóxeles TSDF con `tsdf ≈ +1` y peso alto (espacio libre observado) son *floaters*, así que se
     podan o se recolocan. Hay que pasar a `SplatTrainer` una consulta de la TSDF (`core/src/tsdf.rs::TsdfVolume::voxel`)
     muestreada en CPU en cada refine, o subida como textura 3D dispersa (más complejo).
  5. Inicializar desde la nube LiDAR ya fusionada (lo hacemos) con escalas KNN (`splat_init.rs::compute_knn_scales`)
     y **rotación inicial alineada con la normal TSDF**, con la escala mínima pequeña. Así se arranca "plano".
- El "decaimiento de opacidad" de Brush (sin reset) es adecuado. No conviene reintroducir el reset
  de opacidad de 3DGS, que destruye la geometría temporalmente.

### P1 — Exposición por imagen
- ARKit cambia la exposición y el balance de blancos entre frames. PGSR y 3DGS optimizan una afín
  por imagen (`exp(a)·I + b`). Sin ella, el optimizador "pinta" las variaciones de exposición con
  geometría falsa. **Dónde**: parámetro `[n_views, 6]` (o 12 para una afín 3×4 de color) en
  `SplatTrainer`, aplicado dentro de `image_loss` a `pred` antes de comparar (el kernel ya hace
  composición de fondo, así que es un sitio natural).

### P2 — Multivista (PGSR) en modo ligero
- Pérdida geométrica de ida y vuelta (λ 0.02–0.03) + NCC con homografía de plano (λ 0.15–0.3)
  usando **una vista vecina** a **resolución 0.5**, **cada k pasos** (por ejemplo, 1 de cada 4) para
  amortizar el render extra. La vecina se elige con las poses ARKit (solapamiento por frustum y una línea
  base mínima).
- **Dónde**: `train.rs::step` (segundo `render_splats` sin backward completo de color: solo
  profundidad y normal), kernel de *warp* + NCC en `brush-loss`. Coste ≈ +50 % por paso en los pasos
  en que se aplica [estimación].
- Con LiDAR métrica, la ganancia marginal frente a P0+P1 es menor que en DTU (donde no hay
  profundidad). Por eso es P2.

### P2 — Distorsión
- 2DGS/GOF: suma O(1) con `M1, M2` en NDC dentro del forward (2 floats más de estado). Útil en
  objetos pequeños (DTU usa 1000). En habitaciones o edificios puede emborronar y PGSR no la usa.
  Implementarla como opción `dist_weight` en `rasterize.rs` y `rasterize_backwards.rs`.

### P0 (export) — Malla: profundidad de splats → TSDF Rust → Surface Nets
- Tras entrenar, renderizar **solo profundidad mediana y α** (variante forward de `rasterize_kernel`
  sin `bwd_info`, que ya existe; añadir la salida de profundidad) desde **todas las poses de
  entrenamiento** (o keyframes), con máscara `α > 0.5`, descarte de **ángulo de incidencia > 80°**
  (PGSR) y de `depth > max_depth`.
- Integrar en **nuestra TSDF dispersa** (`core/src/tsdf.rs::TsdfVolume::integrate` con `DepthFrame`):
  `voxel_size` = 2–4 mm en objetos y 1 cm en habitaciones, `truncation = 4·voxel` (2DGS/PGSR).
  Extraer con `core/src/surface_nets.rs::extract_mesh` y suavizar con `Mesh::taubin_smooth`.
- **Fusión híbrida (propia)**: integrar en la misma TSDF la LiDAR (peso bajo, más ruido) y la
  profundidad de splats (peso alto donde la consistencia profundidad-normal es buena). Así se cubren
  huecos de los splats con LiDAR y viceversa. Es posible porque los dos están en el mismo sistema
  métrico ARKit; también permite georreferenciar por secciones con nuestros puntos de control.
- Seccionado de escenas grandes: entrenar y fusionar por bloques (la TSDF ya es por bloques
  hash), con solape de 1–2 bloques y Surface Nets por sección.
- Descartado para iPhone: marching tetrahedra de GOF/RaDe-GS (Delaunay CGAL de ~9N puntos) y Poisson
  (SuGaR/DN-Splatter `gs-mesh dn`): el primero por coste, el segundo porque ya tenemos TSDF+SN.

### Resumen del plan

| Prio | Tarea | Archivos de Brush | Coste GPU estimado | Ganancia esperada |
|---|---|---|---|---|
| P0 | Profundidad/conf. en el batch | `brush-dataset/src/scene.rs`, `core/src/splat.rs` | 0 | habilita todo |
| P0 | Raster de profundidad/normal/mediana RaDe-GS | `kernels/helpers.rs`, `project_visible.rs`, `rasterize.rs`, `bwd/kernels/*`, `bwd/burn_glue.rs` | +15–30 % por paso [estim.] | profundidad sin sesgo |
| P0 | EdgeAwareLogL1 LiDAR + confianza | `brush-loss/src/lib.rs`, `train.rs::step`, `config.rs` | <5 % | escala métrica, sin floaters |
| P0 | Malla: profundidad → TSDF Rust → SN | `rasterize.rs` (forward), `core/src/tsdf.rs`, `surface_nets.rs` | segundos | malla final |
| P1 | Profundidad↔normal + aplanado | `brush-loss`, `train.rs::step` | <5 % | superficies lisas |
| P1 | Densificación guiada por LiDAR, poda por TSDF, regs MCMC | `train.rs::refine`, `stats.rs`, `splat_init.rs` | ≈0 | menos splats, mejor cobertura |
| P1 | Exposición afín por imagen | `train.rs`, `brush-loss` | ≈0 | menos geometría falsa |
| P2 | Multivista PGSR ligera | `train.rs::step`, `brush-loss` | +50 % en 1/4 de los pasos | precisión fina |
| P2 | Distorsión | `rasterize.rs`, `rasterize_backwards.rs` | +2 floats | objetos pequeños |

---

## 12. No verificado o pendiente

- Cifras DTU/TnT de GOF, RaDe-GS, SuGaR y 3DGS: no están en sus READMEs y las doy de memoria.
- Los submódulos de AbsGS y 3DGS-MCMC (rasterizadores) no se clonaron. El absgrad se ha verificado
  en gsplat y en el backward de Brush.
- Todos los costes en iPhone (porcentaje por paso, techo de splats) son **estimaciones** que hay
  que medir con `brush-bench-test` en el dispositivo.
- La reproducción de RaDe-GS de `ray_plane` para nuestros modelos de cámara no pinhole
  (`camera_model/*.rs` de Brush) no se ha estudiado. ARKit es pinhole, así que basta con `pinhole.rs`.
