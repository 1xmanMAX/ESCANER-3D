# Investigación del 27-12 (segunda tanda)

Tres informes de solo lectura: lo que proponen está sin probar, salvo lo que diga CAMBIOS.md.

# A. Reconstrucción densa: qué hacen mejor los programas abiertos

**Aviso sobre la base.** El 85 % a 2 mm es de los seis objetos con los que se ajustó. En los reservados (`precision.md`, 27-12) `densa`+LiDAR da **55,7 %** y el LiDAR solo 25,7 %. Conviene medir contra esa cifra.

No he ejecutado nada. Las mejoras que propongo están sin probar.

## 1. `densa` frente a lo publicado

| | `densa` hoy | Lo mejor publicado |
|---|---|---|
| Coste | Correlación ponderada, 11×11 (36 muestras), con término de ruido; media de las 3 mejores vecinas | Vecinas elegidas y ponderadas por píxel (ACMH); parche deformable (APD) |
| Propagación | Tablero, 8 zonas, hasta 23 px | Mucho más lejos, frenando en los bordes (DPE) |
| Hipótesis | Azar, perturbación y planos por mancha lisa | Planos por triangulación (ACMP) o RANSAC de anclas (APD) |
| Escalas | ×2 desde ≥480 px | Similar (ACMM/ACMMP), con recuperación de detalle |
| Consistencia geométrica | Sí, peso 0,15 | Igual en esencia (0,1–0,2) |
| Sin textura | `lisas.rs`; la malla LiDAR solo guía **la primera ronda** | Previo en toda la optimización y parche deformable |
| Filtrado | 3 vecinas, 0,5 %, 1,5 px | COLMAP: 2 vistas, 1 px |
| Fusión | TSDF | AliceVision: tetraedros y corte de grafo |

**[ETH3D](https://www.eth3d.net/high_res_multi_view?set=test&metric=f1-score&tolerance_id=2), F1 a 2 cm (test):**
- Gipuma 45,2; COLMAP 73,0; ACMH 75,9; OpenMVS 79,8; ACMM 80,8; ACMP 81,5.
- ACMMP 85,9; APD 87,4; DVP 89,6; DVP++ 90,2; RoFA-MVS 90,95 (sin artículo localizado).
- Con red: MVSFormer 82,9; IterMVS-LS 80,1; PatchmatchNet 73,1.

## 2. Cinco mejoras, por beneficio/esfuerzo

**1. LiDAR como previo en todas las escalas, según la textura** (paredes, liso)
- **Hueco nuestro:** tras la primera ronda, `propone()` solo recibe `por_foto`, no la malla.
- **Fórmula** (adaptación mía): `C = (1−t)·C_foto + t·min(|z−z_L|/(σz), 1)`, con `t = exp(−var/σ²)`.
- **Ganancia publicada:**
  - [ACMP](https://arxiv.org/abs/1912.11744) frente a ACMH: compleción en interiores 64,8 → 74,2 %.
  - [TAPA-MVS](https://arxiv.org/abs/1903.10929): sin ponderar por textura, F1 63,1; con ella, 77,7.
  - En [KITTI](https://arxiv.org/abs/2207.08439), más puntos LiDAR al iniciar bajan el error; es conducción, no interiores.
- **Riesgos:** el LiDAR puede medir hasta un 3,4 % de más, así que antes hay que ajustar escala y desplazamiento por foto. Lo que ponga el previo debe seguir marcado `DE_GUIA`, no como medido.
- **Ficheros:** `densa/mod.rs`, `plano.wgsl` (`coste`). Esfuerzo bajo.

**2. Propagación larga frenada por bordes** (liso, paredes)
- **Método:** 11–22 muestras por dirección, con paso proporcional a la distancia al borde.
- **Ganancia publicada** ([DPE-MVS](https://arxiv.org/abs/2412.20328), ETH3D train, 2 cm): ACMP 79,8 → 83,0; ACMMP 83,4 → 86,6.
- **Matiz:** en ACMM, sin previo de planos, ayuda menos. Conviene hacerla después de la 1.
- **Ficheros:** `plano.wgsl` (`mejor`) y un mapa de distancia a bordes en `gpu.rs`. Esfuerzo bajo.

**3. Parche deformable con anclas** (paredes con poco dibujo)
- **Método:** `C = 0,25·C_centro + 0,75·media(8 anclas)`. Las anclas son píxeles fiables del mismo plano, buscados en 32 direcciones con RANSAC. Es fiable quien tiene un mínimo único y bajo al mover la disparidad ±30 px.
- **Por qué nos sirve:** a 2 m y 504 px, nuestra ventana cubre unos 6 cm (cálculo). Las anclas alcanzarían dibujo lejano de la misma pared. El plano del LiDAR puede elegirlas sin red de segmentación.
- **Coste calculado:** 108 muestras frente a 36, solo en píxeles débiles; unos 98 MB por foto en curso a 3 MP.
- **Ganancia publicada:** APD 87,4 frente a ACMMP 85,9.
- **Ficheros:** `plano.wgsl`, `gpu.rs`, `lisas.rs`. Esfuerzo medio-alto.

**4. Elección conjunta de vecinas por píxel** (reflejos, tapados)
- **Método** (ACMH): se comparan las 8 hipótesis con todas las vecinas. Una vecina entra si varias dan coste bajo, con umbral `τ₀·e^(−t²/α)`, y la elección se comparte entre hipótesis. Hoy cada hipótesis elige sus 3 mejores y un reflejo puede ganar.
- **Ganancia publicada:** [DVP-MVS](https://arxiv.org/abs/2412.11578) pasa de 87,4 a 88,7 con visibilidad en el parche. No hay cifra aislada para reflejos.
- **Ficheros:** `plano.wgsl` (`propaga`, `coste`). Esfuerzo medio.

**5. Rescatar superficie débil por espacio libre** (negro, huecos)
- **Método** ([AliceVision, `GraphFiller.cpp`](https://github.com/alicevision/AliceVision/blob/develop/src/aliceVision/fuseCut/GraphFiller.cpp)): hay superficie si el «vacío» cae de golpe tras el punto (`detrás/delante < 0,1`).
- **Adaptación mía:** acumular rayos en nuestro TSDF y admitir puntos con solo 2 vecinas si se da ese salto. Los umbrales no se trasladan tal cual.
- **Ganancia publicada:** no encontrada.
- **Ficheros:** `densa/mod.rs` (`funde`), `relleno.rs`, `tsdf.rs`. Esfuerzo medio.

**No recomiendo:** SGM de AliceVision (volumen de coste, más memoria) ni [MVSFormer++](https://arxiv.org/abs/2401.11673) (127 M de parámetros, unos 6 GB). Las redes pequeñas quedan por debajo de ACMMP.

**Metal.** Ninguna de las cinco usa entrenamiento (DVP sí usa Depth Anything V2). El código de COLMAP denso, ACM*, APD y DVP es CUDA, pero son cálculos trasladables a nuestro WGSL. Precedente: [PR 4944 de COLMAP](https://github.com/colmap/colmap/pull/4944), abierto y sin revisar. Tarda 30,8 s por imagen en un M5 frente a 28,9 en una RTX 3090, con ~99,6 % de píxeles a menos del 1 %.

**Licencias leídas**

| Licencia | Proyectos | Uso |
|---|---|---|
| BSD-3 | [COLMAP](https://github.com/colmap/colmap/blob/main/LICENSE) | Copiable con aviso |
| MIT | [ACMH](https://github.com/GhiXu/ACMH), [ACMM](https://github.com/GhiXu/ACMM), [ACMP](https://github.com/GhiXu/ACMP), [ACMMP](https://github.com/GhiXu/ACMMP), [APD](https://github.com/whoiszzj/APD-MVS), [DVP](https://github.com/ZhenlongYuan/DVP-MVS), PatchmatchNet, IterMVS | Copiable con aviso |
| Apache-2.0 | MVSFormer++ | Copiable con aviso |
| MPL-2.0 | AliceVision | El fichero copiado sigue siendo MPL |
| AGPL-3 | [OpenMVS](https://github.com/cdcseacave/openMVS/blob/master/LICENSE) | Solo método |
| GPL-3 | [Gipuma](https://github.com/kysucix/gipuma/blob/master/LICENSE), TSAR-MVS | Solo método |
| Solo no comercial | MVSAnywhere | No usar |
| Sin LICENSE encontrada | SD-MVS, SED-MVS, HPM-MVS, APDe-MVS (su README dice MIT) | No copiar |

## 3. Cómo medir

Una mejora cada vez, con interruptor en `core/examples/densa.rs`. Los reservados, una sola pasada al final.

- **1–3, paredes:** ARKitScenes con láser, vóxel 1 cm. Contar **aparte** los m² medidos por fotos y los puestos por plano o LiDAR, su error al láser y la superficie doble (`capas.py`). Para la 1, repetir con el LiDAR escalado un +3 %: las fotos deben corregirlo.
- **2:** además, piezas finas y cantos (`cantos.py`), por si engordan.
- **3:** además, tiempo y memoria en el iPhone.
- **4:** pato simulado y camera (negro con brillo); mirar p95 y % a 2 mm.
- **5:** camera y monitores (`densa_pantallas.py`); superficie recuperada frente a inventada.
- **Control:** los seis de MobileBrick no deben bajar.

## 4. No confirmado

- El dato «1,5 de 10 m²» no aparece en `docs/`; no sé de qué sala sale.
- **Artículo de APD-MVS, no leído:** la web de CVF dio 403. Un segundo intento con otro identificador de navegador también falló, y el permiso bloqueó el lote que pedía la copia archivada. Lo de APD sale de su código y de los artículos de DVP y DPE.
- Las ganancias son de ETH3D (cámara réflex, 2 cm). No se pueden trasladar a 2 mm con iPhone, ni sumarse.
- No encontré ningún trabajo con LiDAR de iPhone dentro de PatchMatch en interiores.
- Nada garantiza medir una pared totalmente lisa: ahí manda el LiDAR.
- AliceVision no tiene cifra visible en esa tabla de ETH3D. Su SGM y el refinado de malla de OpenMVS no los revisé en código.

# B. Qué parte del chip usa cada paso

**Conclusión:** en los `docs/coordinacion` no consta ningún tiempo ni memoria de cálculo medido en un iPhone. Lo primero es medir. Antes de portar nada a Metal hay tres arreglos que apenas tocan el resultado (2, 3 y 4). No he modificado ni ejecutado nada.

## 1. Proceso actual
Tiempos en máquinas de 4 núcleos. Todo Rust es CPU con rayon, salvo indicación.

| Paso | Dónde | Medido |
|---|---|---|
| Captura y JPEG | ARKit + Core Image | – |
| Profundidad IA | Core ML, unidad elegible; pre y post en CPU | – |
| Fusión TSDF | CPU por bloques | 6,7 ms a 1 cm; 28 ms con 1008×756; +2,8 ms refinar pose (precision.md) |
| Vista en directo | CPU + SceneKit | 3,0–3,5 ms (malla.md) |
| `esc_rehace` | CPU; lectura de fotos y pirámides **en serie** | 31 s, 1,07 GB: 6 min, 240 fotos (precision.md) |
| Elementos | Core ML CPU+GPU, y Rust | corregir, hasta 8 s (precision.md) |
| Densa | GPU (wgpu) + CPU | unos 900 MB de planos, 240 de grises y 400 de GPU con 60 fotos de 3 MP, calculado (precision.md) |
| Aligerar | CPU | 0,5–3,3 s (malla.md) |
| Textura | CPU | 120 fotos: 23,8 s, 16,2 en alinear e igualar exposición (alineado.md). Atlas de 8192: 0,9 GB, calculado (textura.md) |
| Foto 3D | CPU; figura con Vision, BiRefNet en `.cpuOnly` | 18 s, 0,9 GB: 40 fotos de 12 MP (malla.md). BiRefNet: 5,3 s, 1,4 GB (entrenamiento.md) |
| 360 | CPU | 40 fotos de 12 MP a 8192: 18–22 s, unos 850 MB (textura.md) |
| Odometría | CPU | 6–8 ms por fotograma (precision.md) |
| Solo fotos (rama) | CPU: SIFT, todas las parejas, haces | sin tiempos en docs |
| Gaussianas | GPU (Brush) | sin tiempo en iPhone |

## 2. El chip
**Confirmado**
- A20 Pro: CPU de 2 súper núcleos + 4 de eficiencia, GPU de 7 con Neural Accelerators, Neural Engine doble de 16 ([Apple](https://www.apple.com/ie/iphone-18-pro/specs/)).
- Un 50 % más de ancho de banda que el A19 Pro y Neural Accelerators también en la CPU ([Apple](https://www.apple.com/newsroom/2026/09/apple-debuts-iphone-18-pro-and-iphone-18-pro-max/)).
- 12 GB de RAM según Xcode 27; Apple no lo publica ([MacRumors](https://macrumors.com/2026/09/09/iphone-18-pro-and-pro-max-ram/)).

**Sin dato fiable**
- Familia Metal: la [tabla de Apple](https://developer.apple.com/metal/capabilities/) del 23-10-2026 no incluye el A20. El A19 es Apple10, con Metal 3 y 4. Hay que consultarlo con `supportsFamily`.
- Si Accelerate usa SME en este chip.
- JPEG por hardware: no hay API pública documentada. WebKit indica que CoreGraphics tiene una vía hardware y otra software ([bug 241560](https://bugs.webkit.org/show_bug.cgi?id=241560)). Usar ImageIO y medir. No he confirmado JPEG en VideoToolbox para iOS.

**APIs:** Metal 4 (tensores), Core ML, Accelerate, ImageIO.

## 3. Cambios, por beneficio/esfuerzo
Solo doy ganancia donde hay base.

1. **Medir por paso** (sección 4). Decide todo lo demás.

2. **Compilar para el chip.** `scripts/build-ios.sh` y `.github/workflows/ipa.yml`.
   - El comentario dice «armv8.6+», pero no se pasa `target-cpu`: Rust usa `apple-a7`. Además, la IPA desactiva LTO y usa 16 unidades de código.
   - Probar `-C target-cpu=apple-a17` solo en el iPhone, y LTO.
   - Riesgo: no arranca en iPhones antiguos y compila más lento.
   - Verificar: `examples/rendimiento -- guardar/comparar`.

3. **Densa: solapar CPU y GPU.** `densa/mod.rs::profundidades`, `gpu.rs::Gpu::mide`.
   - Hoy la GPU espera mientras la CPU prepara cada foto (`propone`), y la CPU espera a la GPU. Se crean búferes por foto y se leen 20 bytes por píxel que luego quedan en 5.
   - Preparar la foto siguiente mientras se mide la actual, reutilizar búferes y empaquetar en el shader.
   - Dentro de una ronda las fotos no dependen entre sí. Riesgo: memoria de una foto más.
   - Verificar: mapas idénticos (`Mapa::escribe`) con el solape; el empaquetado, aparte y con tolerancia.

4. **`esc_rehace`: leer en paralelo.** `escaneo.rs::de_grabacion/de_fotos`.
   - Decodificar y crear `Piramide` por lotes; dar de alta en orden.
   - Riesgo: memoria, acotada por el lote. Verificar: poses y malla idénticas.

5. **Lector JPEG del sistema.** `textura.rs::lee_jpeg(_bytes)`, `acabado.rs::lee_vista`, `colocar/ffi.rs`.
   - ImageIO desde Swift, pidiendo la foto ya reducida o solo luminancia. Hoy se abre entera: 36 MB en RGB a 12 MP.
   - Riesgo: cambian redondeos, croma y perfil de color.
   - Verificar: diferencia por píxel, y después poses, costuras y `comun.py`. Conservar zune de respaldo.

6. **Emparejar SIFT con matrices.** Rama, `sift.rs::parejas`.
   - `cblas_sgemm` por bloques; Metal después si hace falta.
   - Los descriptores son enteros no negativos y sus productos suman unos 270.000, muy por debajo de 2²⁴: **en fp32 el resultado es exacto; en fp16, no.**
   - Riesgo: rayon y Accelerate compitiendo por hilos. Verificar: mismas parejas.

7. **Bucles Swift por fotograma.** `DepthEnhancer.enhance/plane`.
   - Pasan 1008×756 valores uno a uno (fp16→fp32, escala, confianza). Usar vImage/vDSP y `outputBackings`.
   - Conversión exacta; la escala puede variar en el último bit. Verificar: comparar mapas.

8. **Core ML: elegir unidad midiendo.** `FineCutout` (hoy CPU), `ElementCorrector` y `MultiviewNetwork` (CPU+GPU).
   - Ampliar `SpeedTestView.run`, hoy solo para la profundidad.
   - Riesgo: precisión fp16 y memoria; docs recoge que a otros CPU+GPU les cerraba la app.
   - Verificar: borde de máscara y error frente a CPU.

**Todavía no**
- **TSDF en Metal:** refinado, malla, vista y guardado leen el volumen en CPU; habría que sincronizar o portar todo. Decidir con `fusionMS`, que **ya se guarda** en `informe.json`. Competiría con la red si corre en GPU.
- **Correlación del 360 en GPU** (`esfera.rs::juntas`): falta saber cuánto pesa. La última mejora en CPU ya bajó de 32,3 a 16,1 s (textura.md).
- **Accelerate para sistemas:** solo tiene sentido en `ajuste_conjunto.rs::cholesky/cholesky32` (1.800 incógnitas con 300 fotos). La odometría usa bloques dispersos de 6×6. Cambiaría redondeos.

## 4. Medir en el iPhone sin Xcode
**Ya existe:** `ScanReport` (ms de fusión e IA, memoria libre mínima en captura, eventos), «Prueba de velocidad» y MetricKit (`uso.json`). `ScanReport.bundle()` lo exporta todo.

**Añadir** a `ScanReport` un campo opcional `pasos`, con:
- nombre, segundos, fotos y resolución;
- memoria máxima (`phys_footprint`, muestreada cada 0,25 s) y libre mínima;
- `thermalState` al empezar, el peor y al acabar;
- unidad pedida y prevista; versión, modelo e iOS.

**Unidad usada:** en Core ML, [`MLComputePlan`](https://developer.apple.com/documentation/coreml/mlcomputeplan-1w21n) (iOS 17.4) da la **prevista**, no la real. En wgpu, marcas de tiempo si el adaptador las admite. En Rust, segundos de reloj y de CPU.

**Dónde engancharlo**
- `MeshViewer.improve`: refit, elementos y cada motor.
- `PhotoTexture.run`; el núcleo ya calcula `Informe.tiempos` (`textura.rs`), falta comprobar si llega a Swift.
- `PanoramaMaker.tour/photo`, `SplatTrainer.start`, `PhotogrammetryReconstructor.run`.
- `LiDARScanSession.saveReport`: añadir percentil 95 y temperatura.
- Dentro de `esc_rehace`, `parada` y `profundidades`: junto a cada `sigue(…)`.

**Protocolo:** mismo escaneo guardado, tres pasadas, empezando en `nominal`; anotar aparte la primera, que incluye preparar Core ML.

# C. Cómo escanea Apple

**Conclusión.** La tela sale bien sobre todo por las fotos (nítidas, muchas, de cerca) y por la textura y las normales, no por la malla. En iOS, Apple entrega menos de 50 000 triángulos. Y nuestra app tira parte de ese resultado al pulsar «Abrir».

No he modificado el repositorio ni he compilado o probado nada: lo del código sale de leerlo.

## Lo que dice Apple
- **Disparo:** elige sola tomas con buena [nitidez, claridad y exposición](https://developer.apple.com/videos/play/wwdc2023/10191/), se detiene si vas rápido y avisa de luz, distancia y encuadre. Un dial marca qué ángulos faltan. Recomienda tres pasadas, girando el objeto solo si es rígido.
- **Solape:** [70 % o más](https://developer.apple.com/documentation/realitykit/capturing-photographs-for-realitykit-object-capture) y ajustes de cámara constantes. En 2021 aconsejaba [20-200 fotos](https://developer.apple.com/videos/play/wwdc2021/10076/).
- **HEIC:** [profundidad y gravedad](https://developer.apple.com/videos/play/wwdc2024/10107/), más [confianza](https://developer.apple.com/documentation/realitykit/photogrammetrysample/depthconfidencemap), cámara, caja y pasada. También una [nube LiDAR privada](https://developer.apple.com/forums/thread/810457), que ayuda en superficies lisas. Las poses de ARKit son solo el punto de partida: el motor las recalcula.
- **Salidas** ([documentación](https://developer.apple.com/documentation/realitykit/photogrammetrysession/request/detail)):

| Nivel | Triángulos | Textura | Mapas |
|---|---|---|---|
| `.reduced` (único en iOS) | <50 000 | 2048² | color, normales, oclusión |
| `.medium` | <100 000 | 4096² | los mismos |
| `.full` | <250 000 | 8192² | + rugosidad y desplazamiento |
| `.raw` | <30 M | varias de 8192² | solo color |
| `.custom` (macOS) | a elegir | hasta 16K | a elegir |

- **2024:** modo área (iOS 18). En Mac, mallas de cuadriláteros y hasta 2000 fotos.
- **2025-2026:** no encontré sesión propia de Object Capture ni novedades suyas en las notas de iOS 27. Sí hay un [algoritmo mejorado para poca textura](https://developer.apple.com/documentation/macos-release-notes/macos-26-release-notes) en macOS 26, para fotos hechas fuera de su captura, y [`Pose.intrinsics`](https://developer.apple.com/documentation/realitykit/photogrammetrysession/pose/intrinsics) (iOS 26).
- **No publicado:** umbrales de disparo, límite de fotos del iPhone, resolución de captura y algoritmo de malla.

**Aviso:** en el [foro de Apple](https://developer.apple.com/forums/tags/object-capture) un desarrollador dice que Object Capture figura como no compatible en el iPhone 18 Pro Max (FB24864578). No pude leer la respuesta. Conviene saber con qué iPhone, iOS y app se escaneó la tela.

## Patentes y artículos de Apple
- [US 11580692](https://patents.google.com/patent/US11580692B2/en): descarta fotos movidas calculando la velocidad de cada píxel con el **movimiento y la distancia**. También filtra por distancia, encuadre y ángulo rasante (más de 60°). No consta que Object Capture la use.
- [LivePose](https://arxiv.org/abs/2304.00054): cuando se corrige una pose, **retira** del volumen lo fundido con la antigua y lo vuelve a fundir. Volver a fundir sin retirar deja la capa vieja.
- [RoomPlan](https://machinelearning.apple.com/research/roomplan): depende del SLAM, pero no explica cómo trata la deriva. Ajusta paredes y cajas paramétricas, no una malla libre.
- **ARKit:** [actualiza la malla continuamente y la aplana](https://developer.apple.com/documentation/arkit/visualizing-and-interacting-with-a-reconstructed-scene) donde detecta planos. No publica cómo evita la segunda capa.

## Por qué sale bien la tela (deducción)
- Con 0,5 m² de superficie, 50 000 triángulos dan lados de unos 5 mm, y 2048² da como mejor caso 0,35 mm por texel.
- **Pliegues grandes: malla. Arrugas finas: normales y color. Trama: casi solo color.**
- «Full» [hornea el detalle en los mapas](https://developer.apple.com/videos/play/wwdc2021/10076/), según Apple. Que `.reduced` parta de una malla más densa es probable, pero no está publicado.
- **Pista:** nuestro `TexturedViewer` usa iluminación `.constant`, que ignora las normales. Si la tela se vio bien ahí, el mérito es de la foto y la malla.

## Comparación

| Apple | Nosotros | Diferencia |
|---|---|---|
| Elige por nitidez y exposición | `KeyframeRecorder.blur` solo cuenta el **giro** | Ignoramos desplazamiento y distancia. Ejemplo: 10 cm/s, 1/60 s, a 30 cm y focal 3000 px = 17 px de borrón |
| Evalúa la toma | No revisamos la foto que devuelve `captureHighResolutionFrame` | `SharpnessMeter` solo se usa con vídeo |
| Dial, tres pasadas, avisos | Sectores en «Solo fotos»; consejos en LiDAR | En «Guiado» no mostramos sus avisos ni ofrecemos girar el objeto |
| HEIC con profundidad y nube LiDAR | JPEG 0,92; LiDAR aparte solo si se guardan datos | Usamos el LiDAR en directo |
| Mapa de normales | No existe en `textura.rs` ni en `glb.rs` | GLB sin iluminar, USDZ emisivo |
| 2048², <50 000 triángulos | Atlas de 4096 y más malla | Ahí no perdemos |
| Segunda capa: no publicado | Ajuste de poses y nueva fusión **al terminar** (4,2 → 1,4 % según CAMBIOS) | Falta en directo; ya es tarea del encargo «cierre» |

## Seis cambios, por beneficio/esfuerzo
1. **Borrón real.** En `KeyframeRecorder.blur/shouldCapture`, sumar velocidad × exposición × focal / distancia (`centerDepth`), con la focal de la foto final y no la del vídeo. En «Solo fotos», sin LiDAR, estimar la distancia. *Medir:* borrón previsto frente a anchura de bordes en grabaciones (ya guardan la exposición), y % de fotos nítidas.
2. **Revisar cada foto recibida.** En `captureHighRes` y `PhotoScanSession`, pasar `SharpnessMeter` y repetir si es peor que sus vecinas. Extender `limitExposure(1/125)` a objetos cuando haya luz. *Medir:* nitidez mediana y texto legible; vigilar el ruido.
3. **No perder el resultado de Apple.** En `ObjectCaptureFlow.reconstruct` y `PhotogrammetryReconstructor.adopt`: las fotos están en `images/`, pero `adopt` las busca en `dataset/images`. «Abrir» da así una malla **gris**, sin fotos ni textura. Hay que convertir los HEIC a JPEG girado (como `PhotoImport.upright`) y usar `Pose.intrinsics` en iOS 26. Después, nuestra `esc_densa` y la textura podrían aprovechar las fotos de Apple. *Medir:* mismo objeto en tres versiones: Apple, Apple + nuestro motor y captura propia.
4. **Completar «Guiado».** Mostrar `feedback`, guiar tres pasadas y ofrecer `beginNewScanPassAfterFlip()` solo en objetos rígidos (una tela, no). El comentario de `isOverCaptureEnabled` es erróneo: las fotos extra [no se usan en el iPhone](https://developer.apple.com/documentation/realitykit/objectcapturesession/configuration-swift.struct/isovercaptureenabled), solo en Mac. *Medir:* huecos y área sin foto.
5. **Visor con luz.** Interruptor en `TexturedViewer` para ver malla sola, color y normales. *Medir:* aclara de dónde sale el detalle de esa tela. Barato; conviene hacerlo antes del 6.
6. **Mapa de normales.** Hornear la malla completa sobre la aligerada, en el mismo atlas (`textura.rs`), y exportarlo en `glb.rs`. *Medir:* error angular frente a la malla completa y peso del archivo. Riesgo: la foto ya lleva sombras y se iluminaría dos veces, así que debe ser opcional.

**Prueba decisiva:** la misma tela, con la misma luz, capturada con «Guiado» y con nuestro modo, y ambos juegos de fotos procesados por los dos motores. Eso separa el mérito de la captura del mérito de la reconstrucción.
