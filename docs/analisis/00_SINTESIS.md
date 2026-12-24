# Síntesis del análisis y diseño del sistema propio de ESCANER-3D

Este documento resume los 7 informes de `docs/analisis/` (unas 2.800 líneas, ~60 repositorios
leídos en su código real) y define **nuestro propio sistema**, pensado desde el principio para el
iPhone: Neural Engine (Core ML, fp16), GPU Apple (Metal/wgpu) y núcleo en Rust.

| # | Informe | Pregunta que responde |
|---|---|---|
| 01 | [Profundidad](01_profundidad.md) | Cómo obtener profundidad métrica densa y precisa a partir de foto + LiDAR |
| 02 | [Multivista](02_multivista.md) | Cómo aprovechar varios fotogramas y las poses de ARKit en una red |
| 03 | [Splatting y superficies](03_splatting_superficies.md) | Cómo convertir Brush en un reconstructor geométrico preciso |
| 04 | [Gran escala y feed-forward](04_gran_escala_y_feedforward.md) | Cómo escanear edificios por secciones y arrancar Brush más rápido |
| 05 | [SLAM y registro](05_slam_registro_multisesion.md) | Cómo alinear secciones y jornadas y corregir la deriva |
| 06 | [Fotogrametría y topografía](06_fotogrametria_topografia.md) | Cómo georreferenciar con puntos de control como un levantamiento con dron |
| 07 | [Generación 3D y segmentación](07_generacion_3d_y_segmentacion.md) | Cómo sustituir el modo Gemini y aislar objetos |

---

## 1. Lo que aprendimos (las 12 ideas que más pesan)

1. **Todos los modelos punteros comparten receta**: backbone DINOv2 preentrenado, decoder DPT,
   salida en log-profundidad (o profundidad + rayos), y una **confianza aprendida** con la pérdida
   `ℓ·c − α·log c` (α = 0,2). Pi3X la mejora con BCE contra `exp(−50·err)` → confianza calibrada.
2. **La forma de inyectar sensores es "sumar con capa inicializada a cero"** (PromptDA en los 4
   niveles del DPT; MapAnything/Pi3X con priors). El modelo arranca igual que el preentrenado y
   aprende a usar el sensor sin olvidar.
3. **Priors con dropout** (MapAnything: 50 % de las veces cada prior, 90 % de la profundidad
   borrada para imitar LiDAR) hacen que un mismo modelo funcione con o sin LiDAR/poses.
4. **Los datos mandan más que la arquitectura**: maestro grande entrenado en sintético → pseudo-
   etiquetas en reales → alineación a la medida real (RANSAC / Poisson en log) → alumno pequeño.
   Se descarta el 10–20 % de píxeles con más error en datos reales.
5. **PromptDA no publica su entrenamiento**; solo el paper (simulación de LiDAR: GT a 192×256,
   anclas en rejilla distorsionada paso 7, relleno KNN guiado por color). Hay que reimplementarlo.
6. **Pérdidas geométricas buenas y baratas**: gradiente multi-escala (Depth Pro, MAGE/MALE/MSGE),
   parches 3D locales y normales (MoGe), temporal ×10 solo en estático (Video Depth Anything).
7. **Brush ya tiene lo mejor en densificación** (AbsGS + MCMC con tope de splats + filtro 3D Mip),
   pero **nada geométrico**: ni profundidad renderizada, ni pérdidas de profundidad/normal.
   RaDe-GS es la forma más barata de añadirlo (6 floats por splat, 1 FMA por píxel-splat).
8. **Malla desde splats = renderizar profundidad mediana e integrarla en un TSDF**, exactamente lo
   que nuestro núcleo Rust ya sabe hacer. Delaunay/tetraedros (GOF) y Poisson no caben en el iPhone.
9. **Edificios = secciones con costuras suaves** (H3DGS: anillo de contexto sin densificar, rampa de
   opacidad ±5 %; exposición afín por imagen). Solo se reentrena lo afectado por una jornada nueva.
10. **RTAB-Map es la app más parecida a la nuestra**: mapas múltiples unidos por cierres de bucle,
    memoria acotada en SQLite, marcadores como puntos de control, y reconstrucción final desde poses
    optimizadas usando keyframes guardados.
11. **Topografía**: separar puntos de control y de comprobación (ODM y COLMAP no lo hacen → errores
    optimistas), cálculo en f64 en CPU (float32 da pasos de 3–50 cm en UTM), ajuste de 4 parámetros
    con gravedad (OpenSfM), LAS con escala 0,001 + offset entero, transformación exacta por punto.
12. **Generación desde una foto**: las vistas de Gemini son incoherentes por construcción. Lo
    correcto es generar directamente en 3D (SAM 3D Objects, TRELLIS.2, Hunyuan3D-2.1) en servidor y
    fijar la escala con LiDAR (ICP con escala). Nadie da escala métrica sin sensor.

## 2. Errores reales encontrados en nuestro código (ya corregidos)

| Problema | Origen de la idea | Estado |
|---|---|---|
| Min/max del prompt de PromptDA contaminado por píxeles 0 (95 mm de error con 1 % de huecos) | Lectura de `PromptDA/.../blocks.py` | ✅ Relleno + min/max válido en Rust (`depth_prep.rs`): 0,1 mm |
| Color del TSDF sesgado hacia el negro | nvblox / Open3D | ✅ Peso de color propio + test |
| Conversión Core ML fallaba (`aten::Int` dinámico) | — | ✅ `torch.export` con formas estáticas |

## 3. Diseño del sistema propio

```
              ┌──────────────── iPhone ────────────────────────────────────────────┐
 ARKit ──────►│ RGB 1920×1440 · LiDAR 256×192 + conf · pose VIO · gravedad          │
              │        │                                                            │
              │        ▼                                                            │
              │  [EscDepth] red propia (Neural Engine, fp16)                        │
              │   entrada: RGB 504×378 + LiDAR + conf + máscara + render TSDF       │
              │   salida : log-profundidad residual 1008×756, confianza, normales   │
              │        │                                                            │
              │        ▼                                                            │
              │  Núcleo Rust: TSDF por sección (vóxel 8 B, peso de color propio)    │
              │   · ICP robusto entre secciones · grafo de poses + GCP (f64)        │
              │   · keyframes guardados → reintegración tras optimizar              │
              │        │                                                            │
              │        ├──► Malla (Surface Nets) · nube · LAS georreferenciado      │
              │        └──► init.ply ──► Brush+ (RaDe-GS + pérdida LiDAR + normal)  │
              │                           └──► profundidad mediana → TSDF → malla   │
              └────────────────────────────────────────────────────────────────────┘
 Servidor (opcional): SAM 3D / TRELLIS.2 para objeto desde una foto; maestros de destilación.
```

### 3.1 EscDepth: nuestro modelo de profundidad

Punto de partida: **PromptDA-S** (ya convertido y verificado). Cambios, por orden de impacto:

| Cambio | De dónde viene | Por qué |
|---|---|---|
| Prompt de 1 → 4 canales: profundidad, confianza ARKit, máscara de validez, **profundidad del TSDF renderizada desde la pose** | PromptDA + MapAnything (priors) + nuestra fusión | El TSDF ya acumula decenas de vistas: es el mejor prior posible y gratis |
| ViT a 504×378 + rama CNN ligera de alta resolución para bordes | Depth Pro (multi-escala), análisis de coste | ~16× menos atención que a 756×1008 |
| Salida: log-profundidad **residual** sobre la mediana del LiDAR (no sigmoide en [min,max]) | DA3, MoGe | Puede salir del rango del LiDAR (objetos lejanos/cercanos) |
| Cabeza de confianza calibrada (BCE contra `exp(−k·err)`) | Pi3X | El TSDF la usa como peso de integración |
| Cabeza de normales opcional | MoGe, DSINE | Pérdida de normales en Brush y suavizado guiado |
| Dropout de priors (sin LiDAR, sin TSDF) | MapAnything | El mismo modelo sirve en iPhone sin LiDAR y en modo foto |
| Fase 2 (más adelante): ventana de 4–8 frames con atención entre vistas y poses vía PRoPE + estado fijo | VGGT, Pi3X, CUT3R | Coherencia multivista y corrección de pose |

**Pérdidas del alumno** (pesos iniciales, a ajustar):
`L = L1_log(GT láser) + 0,5·grad_multiescala + 0,2·normales + 0,1·parches_3D_locales + conf(BCE) + destilación(maestro)`,
con descarte del 15 % de píxeles de mayor error en datos reales.

**Restricciones Neural Engine**: formas fijas, sin interpolación bicúbica ni cuantiles dentro del
grafo (normalización fuera, en Rust), embeddings posicionales precalculados, fp16 verificado contra
fp32 en cada conversión (ya hecho para PromptDA: 0,21 mm de error medio).

### 3.2 Plan de entrenamiento (posterior)

| Etapa | Datos | Qué se entrena |
|---|---|---|
| 0. Simulador de LiDAR iPhone | Hypersim, Replica (sintético) | Reimplementar la simulación de PromptDA y validarla contra ARKitScenes reales |
| 1. Maestros | PromptDA-L, Depth Anything 3, MoGe-2, Depth Pro, MapAnything | Solo inferencia: pseudo-etiquetas alineadas al láser FARO / LiDAR |
| 2. Alumno monocular + prompt | Hypersim + ARKitScenes + ScanNet++ | Arquitectura 3.1 sin TSDF |
| 3. Prior TSDF | Secuencias reales re-fusionadas | Canal de profundidad renderizada (con dropout) |
| 4. Afinado propio | Nuestras capturas con láser/estación total de referencia | Ajuste final + calibración de la confianza |
| 5. Multivista | ScanNet++, ARKitScenes secuencias | Ventanas de frames + corrección de pose |

Métrica de aceptación: error absoluto medio y percentil 95 frente a láser en mm, por distancia
(0,3 / 1 / 3 m), y precisión de la malla final (chamfer) — no solo métricas de imagen.

### 3.3 Brush+ (splatting geométrico)

1. Profundidad y normal por splat al estilo RaDe-GS (`kernels/helpers.rs`, `project_visible.rs`,
   `rasterize.rs`, backward en `bwd/`).
2. Pérdida LiDAR log-L1 con bordes (DN-Splatter, solo confianza alta, peso 0,2) — **ojo: DN-Splatter
   tiene un bug que deja el peso en 1+λ; no copiarlo**.
3. Consistencia profundidad-normal (1 − n·n, 0,05) y pérdida de escala mínima (PGSR).
4. Exposición afín por imagen (ARKit varía la exposición).
5. Poda de splats en espacio libre con nuestro TSDF; nuevos splats donde el error de profundidad es alto.
6. Malla: profundidad mediana desde las poses de entrenamiento → TSDF (truncamiento 4 vóxeles) → Surface Nets.
7. Inicialización inmediata sin red: gaussianas alineadas a píxel desde LiDAR (fusión por vóxel).

### 3.4 Secciones, jornadas y georreferenciación (Rust, f64)

- Proyecto → jornadas → secciones; cada sección con su TSDF en su marco local y origen ENU en f64.
- Corte de sección por presupuesto de memoria (calculado del TSDF) y por planta.
- Alineación: ICP punto-plano/simétrico con Geman-McClure de escala adaptativa (KISS-ICP), matriz
  de información, detección de degeneración (pasillos); FPFH+FGR si no hay pose inicial.
- Grafo de poses SE(3): odometría ARKit + ICP + gravedad + GCP; cierres robustos (GNC-TLS) y
  rechazo a 3σ como RTAB-Map. Tras optimizar solo se mueven las poses de sección.
- GCP: marcadores AprilTag `tagStandard41h12` con refinado subpíxel, posición 3D por plano LiDAR +
  triangulación multivista; ajuste 4/5/7 parámetros con RANSAC y leave-one-out; informe separado
  de control y comprobación (RMSE por eje); LAS 1.4 con escala/offset y CRS compuesto.

### 3.5 Objeto desde una foto y segmentación

- Servidor: SAM 3D Objects (condicionado con máscara + **profundidad LiDAR** en vez de MoGe), luego
  TRELLIS.2 / Hunyuan3D-2.1; escala con ICP con escala contra la nube LiDAR en Rust.
- En el iPhone: MobileSAM (foto) y SAM 2.1-tiny (vídeo), con prompts a partir del LiDAR.
- Gemini queda como respaldo sin servidor.

## 4. Hoja de ruta priorizada

| Prioridad | Trabajo | Esfuerzo aprox. |
|---|---|---|
| P0 | Georreferenciación GCP en Rust (4/7 parámetros, control vs comprobación, LAS) | 1 semana |
| P0 | ICP robusto + persistencia de TSDF por sección + keyframes | 1–2 semanas |
| P0 | Inicialización de Brush desde LiDAR alineada a píxel | 2–3 días |
| P0 | Vóxel de 8 B y mallado incremental | 1 semana |
| P1 | Brush+: profundidad RaDe-GS + pérdida LiDAR + normales + exposición | 2–3 semanas |
| P1 | Grafo de poses con cierres robustos y GCP | 2 semanas |
| P1 | Medir PromptDA-S en iPhone real (latencia ANE, precisión frente a cinta/láser) | 2 días con dispositivo |
| P2 | EscDepth: simulador LiDAR + destilación (etapas 0–3) | 4–6 semanas, GPU servidor |
| P2 | Objeto desde foto en servidor (SAM 3D) + escala LiDAR | 1–2 semanas |
| P3 | EscDepth multivista y corrección de pose | investigación |

## 5. Lo que sigue sin verificar

- Ningún modelo se ha medido en un iPhone (latencias del Neural Engine son estimaciones o cifras de Apple).
- La app compila en Xcode (integración continua), pero no se ha ejecutado en un iPhone.
- Cifras de papers marcadas ⚠️ en cada informe; WorldMirror 3 no tiene código publicado.
- Licencias: este estudio es de aprendizaje; lo que se distribuya en la app se reimplementa o usa
  pesos con licencia compatible (PromptDA, Depth Anything V2-S: Apache-2.0).
