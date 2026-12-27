# Panorámica 360 y foto 3D: qué falla, cómo lo hacen los buenos y qué cambiar

26-12-2026. Rutas de código ajeno: `P/` = ``. `OCV/` = `P/ocv/modules/stitching/`.
Marcas: **[C]** comprobado leyendo el código · **[P]** lo dice un artículo o documento que he leído · **[calc]** cuenta o simulación mía · **[S]** suposición.
No he visto las capturas del usuario ni he probado nada en un iPhone: qué causa pesa más en SU caso es [S].

## 0. Lo esencial

1. **ARKit no deja usar la ultra gran angular (UW).** Respuestas de Apple: «no supported way» (foro 769604, dic-2024; 812818, ene-2026); el seguimiento ya la usa por dentro pero no la expone (831657, jun-2026). Una AVCaptureSession en paralelo se corta.
2. **Sí se pueden usar a la vez principal + LiDAR + UW sin ARKit**: `AVCaptureMultiCamSession` con `.builtInLiDARDepthCamera` y `.builtInUltraWideCamera` (WWDC22, sesión 110429). LiDAR a 768×576 en foto y 320×240 en vídeo, frente a 256×192 de ARKit. Apple da la posición de una cámara respecto a la otra (`AVCaptureDevice.extrinsicMatrix(from:to:)`, en mm, de fábrica; exige estabilización de vídeo apagada). La posición en el espacio la calculamos nosotros: giróscopo + puntos comunes + LiDAR.
3. **Solo la UW a 12 MP ya da tantos píxeles por grado como lo que usamos hoy.** UW 13 mm, 4032 px: f ≈ 1.515 px. Principal en vídeo de 1920 px y 65°: f ≈ 1.507 px. Unos 26 px/° en ambas [calc, campo sin contar el recorte por distorsión; píxeles, no nitidez óptica].
4. **Reparto recomendado:** la UW pinta toda la esfera (geometría, color, frecuencias bajas y medias) y la principal solo añade detalle fino donde case. Así las costuras de la principal no se ven, porque lo que cambia de una foto a otra no contiene ni color ni formas grandes.

## 1. Diagnóstico de `core/src/panorama.rs`

### 1.1 Recorrido 360

| # | Qué | Dónde | Por qué daña | Quién lo hace distinto |
|---|---|---|---|---|
| 1 | **[C]** El detalle cambia de foto en un corte seco; solo se funde un tono de 48 px por foto | `tono` a 48 px: 410; detalle: 634-638 | 65°/48 = 1,35° por celda. Todo desajuste, sombra o viñeteo de menos de ~2-3° se ve como raya. No hay ninguna banda intermedia | OpenCV: 5 bandas (`OCV/include/opencv2/stitching/detail/blenders.hpp:130`); para 5120×2560 su ejemplo usa 7 (`P/ocv/samples/cpp/stitching_detailed.cpp:1010-1016`) |
| 2 | **[C]** La costura no mira si las fotos coinciden: cuesta siempre 0,45 | `COSTURA` 661, 674-675; minimización local en damero de 24 pasadas, 663 | Cruza caras, marcos y pantallas con la misma facilidad que una pared lisa | OpenCV pesa cada paso con la diferencia de color (y con el gradiente): `OCV/src/seam_finders.cpp:1181-1208` y `1239-1243` |
| 3 | **[C]** El centro de la panorámica es la posición de UNA foto | 833 `centro: camaras[i]`; elección en 744-760 | Quien gira lleva el móvil a 30-50 cm de su eje: las fotos opuestas quedan a 2 radios | Instant 3D §4.3 [P]: el punto más cercano a todos los ejes de las cámaras prolongados hacia atrás. AnyStitch: media (`P/AnyStitch/stitching/geometry.py:47`) |
| 4 | **[C]** Hacia arriba y abajo no hay foto: se inventa un difuminado | `rellena` 715-738; la guía solo cuenta 12 rumbos y nunca pide inclinar (`TourCapture.swift:20,38-42`) | Con 65° en vertical y el móvil a nivel queda sin ver el **46 %** de la esfera. Con la UW (106°), el **20 %** [calc] | — |
| 5 | **[C]** Resolución: 5120 px = 14,2 px/° | `PanoramaMaker.swift:138-139`; la 360 no usa la foto de 12 MP: `LiDARScanSession.swift:341` | Se tira casi la mitad de los 26 px/° de la foto. El visor abre a 75° (`TourViewer.swift:131`): en 2868 px de pantalla harían falta 38 px/° [calc; alto de pantalla del 17 Pro Max, el del 18 sin comprobar] | Instant 3D [P]: 8192×4096 |
| 6 | **[C]** Exposición libre en la 360 y corregida con UNA ganancia por foto, limitada a ×0,5-×2 | `LiDARScanSession.swift:267-268`; `iguala` 462-499, límite ±0,7 en logaritmo: 494 | De ventana a pasillo puede hacer falta más de ×2. No corrige viñeteo ni cambios dentro de la foto. Vuestras notas ya la llaman inestable (`textura.md:31-32`) | OpenCV: ganancia por bloques de 32×32 px suavizada 2 veces (`exposure_compensate.hpp:173-174`) |
| 7 | **[C]** El ajuste de poses no toca focal ni distorsión y es solo fotométrico denso | `ajuste_conjunto.rs`, `Rigida {r,t}` y `Parametros`; no hay emparejado de puntos | No cierra la vuelta con puntos comunes ni absorbe un error de focal. Además `align` descarta el informe (`PanoramaMaker.swift:123-128`): si no se aplicó, nadie se entera | OpenCV: focal + giro por foto (`OCV/src/motion_estimators.cpp:500-519,555-613`) |
| 8 | **[C]** Hay paradas donde nadie giró | `paradas` 755-757 añade cualquier cámara a más de 1,5 m | Entre dos giros separados sale una esfera hecha con las fotos de andar | Solo paradas con vuelta cerrada |
| 9 | **[C]** Una sola capa, y el visor une todo con una malla de 192 columnas sin cortes | `Relief.node`, `PanoramaMaker.swift:44-90` | Goma entre objeto y fondo; desde el centro no se nota, al pasar de una parada a otra sí | Instant 3D corta y añade fondo |

**Matiz importante sobre el centro (n.º 3)** [calc, `centro_pano.py`, 2D; error de profundidad 2 %, fotos cada 15°, radio 0,4 m, escena a 2,5 m; mediana del desajuste entre vecinas, en px de una esfera de 5120]:

| Error | Centro en una cámara | Centro en el eje |
|---|---|---|
| Solo profundidad | 1,2 | 0,3 |
| + pose mala (0,3° y 8 mm por foto) | 4,1 | 4,1 |
| + pose ajustada (0,05° y 2 mm) | 1,7 | 0,8 |

Lectura: **primero hay que afinar las poses; cambiar solo el centro no arregla nada.** Después el centro reduce a la mitad lo que queda. No simula lo tapado, que también mejora al acercar el centro.

**Contra lo ya probado por el equipo** (`docs/coordinacion/textura.md:24-29`): allí ni las costuras por color, ni girar las fotos, ni afinar poses mejoraron casi nada. No lo contradigo, pero no vale para decidir la 360: (a) esas notas dicen que «las fotos casi no se solapan», y la app dispara cada 0,26 rad con un campo corto de unos 51°, es decir **~70 % de solape** [calc]; (b) se mide contra una foto apartada desde SU posición, lo que castiga un giro uniforme que en una esfera no se ve; (c) allí las costuras se probaron sin bandas intermedias. Hace falta medir en un giro de verdad (apartado 6).

### 1.2 Foto 3D

| # | Qué | Dónde | Por qué daña |
|---|---|---|---|
| 1 | **[C]** Nunca se enseña la foto. Ni desde la vista inicial: se ve una malla de vóxeles de 8 mm con textura mezclada, delante de un mural | `Photo3DCapture.swift:99`; `foto3d` 955-1000; textura en `PanoramaMaker.swift:172` | Parte peor que una foto normal. Todos los sistemas de foto 3D leídos ponen la foto original como primera capa |
| 2 | **[C]** El borde de la figura es corte de triángulos, sin transparencia | `figura.rs` (cabecera: corta donde el valor cruza cero) | Pelo y dedos a dientes o recortados |
| 3 | **[C]** Lo que no es figura se aplana como mural | `como_mural` 1004-1022: ventana de ±1/9 del ancho y 3 suavizados | El suelo bajo los pies y los muebles cercanos no acompañan: la figura parece flotar o patinar [S en cuánto se nota] |
| 4 | **[C]** Lo destapado sin foto es un difuminado | `rellena`, llamado en 652 | Mancha detrás de la persona al mover |
| 5 | **[C]** Se deja girar hasta donde se movió, tope 0,9 rad (51°) | 915-916; el visor usa el 90 % | Una malla de 8 mm no aguanta 25° a cada lado; las fotos 3D de referencia limitan el movimiento |
| 6 | **[C]** Todo depende de 6-10 s de una persona quieta | cabecera de `figura.rs` | Ya pesáis más lo central, pero la textura sigue mezclando fotos de instantes distintos |

## 2. Cómo lo hacen los que lo hacen bien

### A. Panorámica de giro

Orden común a AutoStitch, OpenCV, Hugin y OpenPano:

1. **Puntos comunes.** OpenCV: fotos a 0,6 MP, ORB, cociente 1−0,3 (`OCV/src/stitcher.cpp:51,57`; `matchers.hpp:196`). OpenPano: SIFT a 800 px, cociente 0,8, RANSAC 1500 y 3,5 px (`P/OpenPano/src/config.cfg`). Hugin reparte los puntos en rejilla 10×10, máximo 100 por celda, y deja 1 pareja por celda de 5×5 (`P/hugin/src/hugin_cpfind/cpfind/PanoDetector.cpp:103-106`): **lo importante es repartirlos**, no tener muchos en un sitio.
2. **Aceptar una pareja** [P, Brown-Lowe, versión revisada]: buenos > 8,0 + 0,3 × puntos en el solape.
3. **Ajuste conjunto por rayos.** Residuo = √(f1·f2)·(rayo1 − rayo2), en px (`motion_estimators.cpp:605-608`); 4 incógnitas por foto. Brown-Lowe [P]: Huber sin límite al empezar y 2 px al final; amortiguación σ giro π/16, σ focal f/10. OpenPano: 100 iteraciones, para tras 5 sin mejora (`incremental_bundle_adjuster.cc:24,139-160`), derivadas exactas.
4. **Focal y distorsión después, por etapas.** Hugin (`P/hugin/src/hugin_base/algorithms/optimizer/PTOptimizer.cpp:444-566`): primero posición; luego lente. Focal solo si la panorámica cubre ≥ 150°; centro óptico solo si el campo > 60°; a y c solo si los puntos llegan del centro al borde; **si un coeficiente pasa de 0,2, deshace y repite sin él**. Una sola lente para todas las fotos.
5. **Llevar todas las fotos a la esfera; igualar exposición a baja resolución antes de buscar costuras.** OpenCV a 0,1 MP; α = 0,01, β = 100 (`exposure_compensate.cpp:215-242`). Brown-Lowe [P]: σN = 10, σg = 0,1.
6. **Costura.** Corte de grafo con coste de color; terminal 10000, fuera de foto 1000 (`seam_finders.hpp:245-246`). Enblend: corte de grafo a 1/8 (`P/enblend/src/enblend.cc:124-131`).
7. **Mezcla multibanda** con el mapa de costuras.

**Qué se gana al ajustar todo junto:** sin ello, los errores de cada pareja se suman y los extremos no cierran [P, Brown-Lowe §4]. En nuestro caso ARKit ya da un inicio bueno; el objetivo es pasar de 0,3° a menos de 0,07° (1 px a 14,2 px/°). Con paralaje, girar no basta: hay que poner profundidad en el residuo (apartado 3).

**Paralaje.** APAP y ICE no dan una panorámica con profundidad coherente y dejan errores en los recortes [P, Instant 3D §5.5]. No pude bajar el artículo de APAP (servidor con 403): no cito sus parámetros. UDIS2 y StabStitch2 (Apache-2.0) aprenden deformación y costura **por parejas**, no una vuelta entera; su coste de costura es la misma idea, diferencia de color al cuadrado en el corte (`P/UDIS2/Composition/Codes/loss.py`).

**Reciente:** Neural Light Spheres (código y app MIT) parte solo de giróscopo y ajusta giro, traslación, distorsión y desplazamiento por rayo; 12 min en una RTX 4090 por 40 fotos de 12 MP, menos de 30 s en calidad previa con 3 MP; no inventa lo no visto [P]. AnyStitch (Apache-2.0 el código): profundidad + difusión sobre FLUX.2 9B; unos 5 min y 40 GB de vídeo por panorámica 2K [P]. Ninguna cabe en un iPhone.

### B. Relieve y foto 3D

- **Casual 3D (2017)** [P]: dos capas, delantera y trasera (la trasera, invirtiendo la prueba de profundidad); penaliza triángulos estirados (ángulo < 1,66°); 5 vistas de acuerdo para fiarse; costura con color τ = 0,05 y disparidad τ = 0,05 m⁻¹. **5 h 15 min** por escena.
- **Instant 3D (2018)** [P], lo más parecido a lo nuestro (iPhone, 20-200 fotos, medio brazo): (1) esquinas repartidas a ≥1 % de la diagonal, DAISY, cociente 0,85, descarta desplazamientos a >2 % de la mediana; (2) **ajusta poses y una rejilla 5×5 de escala y desplazamiento en 1/z por foto**, con robusto log(1+s), unas 50 iteraciones; (3) por píxel, fuente con consenso de ≥5 vistas (cociente 0,9-1,1), 5 % de borde castigado, saturadas (>0,98) castigadas ×3, coste filtrado con guía de profundidad al 2,5 % del ancho: **0,5 s frente a 3,25 min del corte de grafo, con resultado visual parecido**; (4) color afín por canal en Lab y fundido de 50 px; (5) mediana 9×9, **corta la malla si la disparidad salta más de 0,05**, prolonga el fondo 30 pasos y lo colorea. 34,7 s en PC.
- **One Shot 3D (2020)** [P]: mediana ponderada 5×5, corte 0,05, quita islas de menos de 20 px, prolonga 50 pasos agrupando bordes para que el plano medio no invada, y rellena color con una red **sobre las capas**. 1,1 s en iPhone 11 Pro. El código publicado es solo la red de profundidad (MIT).
- **3D photo inpainting** (MIT): `P/3dphoto/argument.yml`: umbral 0,04, 5 pasadas de filtro (7,7,5,5,5), fondo 70 px, contexto 140 px.
- **SHARP (Apple, dic-2025)**: una foto → 1,2 millones de gaussianas en dos capas, en menos de 1 s en GPU [P]. **702 M de parámetros**; licencia de pesos **solo investigación** (`P/ml-sharp/LICENSE_MODEL`). Port de terceros a Core ML: 1,9 s en M4 Max; en iPhone no hay dato. Repositorio público y app instalable: no meterlo. Su idea sí sirve: una gaussiana por píxel y dos capas.

### C. Dos cámaras

- **Google, Hybrid Zoom (2023)** [P], **500 ms y 300 MB por 12 MP en móvil**. Pasos: traslación global con FAST; igualar media y varianza de color; **flujo a 384×512** (a 12 MP salía ruidoso); fundir **solo luminancia**; y mezclar con rechazo: M = max(1 − oclusión − desenfoque − incertidumbre − rechazo, 0). Rechazo: comparar parches de 16 px cada 8, sin su media, **con la foto nítida rebajada antes a la resolución de la otra**: 1 − exp(−‖Δ‖²/(σ²+ε)).
- Hay que excluir desenfoque: la cámara larga tiene menos profundidad de campo [P].
- **DCSR, ZeDuSR, KeDuSR**: sin archivo de licencia en los repositorios → no copiar. ZeDuSR entrena por foto: 13 min; EffZeDuSR 18 s en RTX 4060 (resumen de búsqueda, no leído).
- **Calibración**: extrínsecos de Apple. Con foto virtual de dos cámaras, los datos de calibración solo se entregan con la corrección de distorsión apagada (Apple, foro 741815); con `AVCaptureVideoDataOutput` hay intrínsecos.

### D. Gaussianas

- **LighthouseGS (WACV 2026)** [P]: el caso exacto (girar con el iPhone a medio brazo, ARKit, 1920×1440, hasta 100 fotos). COLMAP **falla** en ese movimiento. Media en escenas reales: 3DGS normal con poses ARKit 20,6 dB; su sistema, que añade planos y corrige poses y color, 25,1 dB. RTX 4090. Sin código encontrado.
- **PocketGS** [P]: en iPhone 15, 50 fotos, 4,3 min y menos de 3 GB.
- **Conclusión:** no he encontrado ninguna comparación publicada entre gaussianas y panorámica clásica en un giro. Para mirar desde un punto, la panorámica bien cosida conserva la nitidez de la foto y tarda menos [S razonada]. Gaussianas sí para moverse entre paradas o para la foto 3D como opción lenta. Las mismas poses, color y profundidad que hace falta arreglar para la 360 son las que necesita Brush: ese trabajo sirve para los dos.

### E. Redes para el iPhone

| Red | Tamaño | Licencia | Tiempo | ¿Sirve? |
|---|---|---|---|---|
| XFeat | 6,2 MB (`accelerated_features/weights/xfeat.pt`) | Apache-2.0 | >150 fps VGA en GPU de PC (README); iPhone: sin dato | **Sí**, puntos comunes |
| LighterGlue (con XFeat) | 10,8 MB | Apache-2.0 | sin dato en iPhone | Solo si el vecino más cercano con filtro por giróscopo falla |
| LightGlue | — | Apache-2.0 (SuperPoint, no) | 150 fps con 1024 puntos en RTX 3080 (README) | No hace falta |
| RoMa | ViT-L | MIT | — | Demasiado grande; Tiny RoMa usa XFeat |
| MI-GAN | 5,95 M parámetros | MIT, código y pesos (comprobado) | 72 ms a 512 px en iPhone 17 y 296 ms a 256 px en 14 Pro Max (búsqueda, no medido) | **Sí**, huecos pequeños: pies, detrás de la figura |
| LaMa | 106-187 MB | Apache-2.0 | ~600 MB de RAM (ficha del port) | Si MI-GAN deja fantasmas |
| DAP (profundidad de panorámicas) | DINOv3-Large | CC BY-NC 4.0 en su repositorio | — | No: ya hay LiDAR y PromptDA |

## 3. Proceso recomendado para la 360

**Captura (nueva, sin ARKit durante el giro)**
1. `AVCaptureMultiCamSession`: `.builtInLiDARDepthCamera` + `.builtInUltraWideCamera`, estabilización apagada, más CoreMotion. **Lo primero: comprobar en el iPhone** qué formatos caben (`supportedMultiCamDeviceSets`, `hardwareCost` ≤ 1) y si se puede sacar foto de 12 MP de las dos a la vez. Si no cabe, vídeo de las dos o foto alterna quieto.
2. Bloquear exposición, balance y enfoque de las dos al empezar cada parada; si hay ventana, un segundo disparo corto.
3. 12 disparos por vuelta, cada 30°, automáticos al estar quieto (UW: 90° de lado, 67 % de solape; principal: 57°, 47 % [calc]). Más 1 hacia el techo y 1 hacia el suelo. Pedir que se gire **el móvil sobre sí mismo**, no el brazo.
4. Entre paradas, vídeo de baja resolución de la UW para unirlas; o dejar ARKit para el camino y pausar en cada parada. El tiempo de pausar y recuperar ARKit no lo conozco: hay que medirlo.

**Cálculo**
5. Puntos en la UW (XFeat o esquinas; máximo por celda de 10×10) y en la principal. Buscar solo cerca de donde dice el giróscopo.
6. **Ajuste conjunto.** Incógnitas: pose del par rígido por disparo (6), focal de cada cámara y 2 términos de distorsión comunes a todo el giro, rejilla 5×5 de 1/z por disparo. Las dos cámaras van unidas por la matriz de Apple. Residuo: √(f1·f2)·(dirección medida − dirección del punto de la otra foto llevado con su profundidad). Lejos o sin LiDAR, se reduce solo al ajuste de giro. Robusto Huber: sin límite y luego 2 px. Por etapas y con vuelta atrás, como Hugin.
   **Aceptar si** la mediana en puntos apartados es < 1 px de la esfera; si no, avisar y pedir repetir.
7. Centro = punto de mínima distancia a los ejes de las cámaras (3×3 lineal). Nunca una cámara.
8. Profundidad: LiDAR de cada disparo fundido con esas poses en el TSDF que ya existe; bordes con `cinye` o PromptDA.
9. **Base con la UW**, a 512×256 para decidir: exposición por bloques de 32 px; costura con coste ‖ΔI(p)‖+‖ΔI(q)‖+1 dividido por el gradiente, más el salto de disparidad (τ = 0,05). Para ir rápido, el coste filtrado de Instant 3D en vez del corte de grafo.
10. Multibanda: 6-7 bandas a 8192×4096. Límite: cerrar el borde izquierdo con el derecho antes de hacer las bandas.
11. **Detalle de la principal** sobre la base: colocar con pose + profundidad, corregir con flujo a 384×512, sumar solo la banda alta de luminancia, con la máscara de rechazo de Google. Donde no case, queda la UW: menos nítido, nunca roto.
12. Salida: cubo o teselas hasta ~38 px/°; JPEG de 8192 para compartir. Tierra y cenit que falten: MI-GAN, no difuminado.

**Arreglos al motor de hoy, sin esperar a la captura nueva** (por orden): fotos quietas de 12 MP y exposición bloqueada; pedir segunda vuelta mirando arriba y otra abajo; leer el informe de `align`; centro en el eje; multibanda; coste de color en `reparte`; quitar paradas sin vuelta; 8192.

## 4. Proceso recomendado para la foto 3D

1. **Una foto central manda**: 12 MP o más de la principal, con su LiDAR y PromptDA. Los laterales solo para lo que ella no ve. Desde la vista inicial, el resultado ES la foto.
2. UW a la vez: agranda el fondo y une los laterales. Laterales a ±5-10 cm, 2-3 s.
3. Profundidad de la central: mediana ponderada 5×5 (σ = 0,2 en disparidad), islas < 20 px fuera, saltos llevados al contorno de la máscara.
4. Capas: conectar vecinos salvo donde la disparidad salte > 0,05 (normalizada, como en los artículos); prolongar el fondo 30-50 pasos por detrás.
5. Rellenar lo prolongado: primero con las fotos laterales (tras el mismo ajuste conjunto y con igualado de color), después MI-GAN **en la capa**, nunca en pantalla.
6. Borde de la figura con transparencia (máscara suave de unos píxeles) y color de borde limpio de fondo.
7. Suelo y objetos cercanos, en su capa y a su profundidad: fuera `como_mural` para lo que toca a la figura.
8. Limitar el movimiento a lo que el fondo cubre; empezar con ±6-8° [S, afinar mirando] en vez de hasta 51°.
9. Opción lenta: una gaussiana por píxel en dos capas como inicio de Brush, con los laterales de guía.

## 5. Código y licencias

| Se puede reutilizar (con atribución) | Solo leer, NO copiar | No usar |
|---|---|---|
| OpenCV stitching, Apache-2.0: residuo por rayos, exposición por bloques, coste de costura, multibanda | Hugin y Enblend: GPL | DCSR, ZeDuSR, KeDuSR: sin licencia |
| OpenPano, MIT: derivadas exactas del ajuste | Ideas de los artículos de Hedman, Kopf, Wu: sin código completo | SHARP: pesos solo investigación |
| XFeat y LighterGlue, Apache-2.0 · MI-GAN, MIT · 3D photo inpainting, MIT · NeuLS y Pani, MIT | EfficientLoFTR: licencia propia, sin leer entera | DAP: CC BY-NC |

OpenCV entero no hace falta: son unos cientos de líneas por portar a Rust, con el aviso Apache-2.0.

## 6. Cómo saber si mejora

1. **Error de costura**: a cada lado de cada costura, flujo entre las dos fotos ya proyectadas; mediana y p90 en px de esfera. Es lo que el usuario ve; el LPIPS contra foto apartada, no.
2. Error de cierre de la vuelta en puntos apartados.
3. Giro sintético: radio 0,2 y 0,4 m, 12 y 24 fotos, con el error de pose y el de LiDAR.
4. **Una captura real del usuario**, exportada. Sin ella, elegir qué causa atacar primero es suposición.

## 7. Qué no merece la pena

Mover solo el centro sin afinar poses · más ajuste del relieve por foto o de `COSTURA` · APAP o deformaciones 2D teniendo LiDAR · redes de cosido por parejas · difusión · esferas neuronales por escena en el móvil · RoMa o MASt3R en el iPhone · gaussianas como sustituto de la 360 por ahora · intentar abrir la UW junto a ARKit.

## 8. No comprobado

- Que MultiCam dé fotos de 12 MP de las dos cámaras a la vez en el iPhone 18 Pro Max, y si el LiDAR sale a 768×576 en ese modo.
- Los foros 719837 y 860558 (servidor con 429): solo leí el resumen de búsqueda.
- Tiempos en iPhone de XFeat y de todo este proceso.
- Distorsión residual de las imágenes de ARKit.
- Los artículos de APAP y ZeDuSR (no se dejaron bajar).

## Fuentes

Apple: foros [769604](https://developer.apple.com/forums/thread/769604), [812818](https://developer.apple.com/forums/thread/812818), [831657](https://developer.apple.com/forums/thread/831657), [741815](https://developer.apple.com/forums/thread/741815); [WWDC22 110429](https://developer.apple.com/videos/play/wwdc2022-110429); [extrinsicMatrix](https://developer.apple.com/documentation/avfoundation/avcapturedevice/extrinsicmatrix(from:to:)); [especificaciones iPhone 18 Pro](https://www.apple.com/ca/iphone-18-pro/specs/).
Artículos: [Brown-Lowe](https://www.cs.ubc.ca/~lowe/papers/07brown.pdf), [Casual 3D](https://research.facebook.com/file/557486445501911/casual3d_siggasia_2017.pdf), [Instant 3D](https://research.facebook.com/file/1572092709849149/Instant-3D-Photography.pdf), [One Shot 3D](https://arxiv.org/abs/2008.12298), [Hybrid Zoom](https://arxiv.org/abs/2401.01461), [Neural Light Spheres](https://arxiv.org/abs/2409.17924), [AnyStitch](https://arxiv.org/abs/2611.37898), [LighthouseGS](https://arxiv.org/abs/2507.06109), [PocketGS](https://arxiv.org/abs/2601.17354), [SHARP](https://arxiv.org/abs/2512.10685).

## 2026-12-27 · Quién lo hace mejor, y qué se aprende

| Proyecto | Qué resuelve | Licencia | Qué tomamos |
|---|---|---|---|
| [SHARP](https://github.com/apple/ml-sharp) (Apple, arXiv 2512.10685) | Foto 3D desde una sola foto | Código, propia de Apple; pesos, solo investigación: no van en la app | La idea: una gaussiana por píxel en dos capas, y profundidad que respeta los bordes. Con una foto de MuSHRoom deja enteros a ±10° los monitores negros que nosotros rompemos |
| [SplatGen](https://github.com/SidoPillai/SplatGen) | SHARP en Core ML, en un Mac (5–8 s) | MIT (el modelo, no) | Orden de dibujo y recorte al cuadro de la foto |
| [LingBot-Depth](https://github.com/robbyant/lingbot-depth) | Completar la profundidad en lo negro, cristal y brillante | Apache-2.0 | Por medir |
| [Neural Light Spheres](https://light.princeton.edu/publication/neuls) (arXiv 2409.17924) | 360 con el móvil en la mano y cosas cerca | Por comprobar | Ajustar a la vez poses, distancia y color por parada |
| [UDIS2](https://github.com/nie-lang/UDIS2) (arXiv 2302.08207) | Unir fotos con paralaje | Apache-2.0 | Costuras aprendidas |
