# Alinear las fotos: el nuestro anterior, `ajuste_conjunto` y ZIPP

## 2026-12-25 21:21 UTC · Arreglado con cientos de fotos: 300 en 22 s

**Qué fallaba:** la mitad de las vecinas de cada foto eran las que más solapan. Con muchas fotos casi iguales se unían entre ellas y la deriva quedaba sin corregir.
**Ahora** `elige_parejas` exige que las vecinas estén separadas entre sí y de la foto unos 6° al rodear un objeto (0,2 sumando desplazamiento, en distancias a la
escena, y giro en radianes). Solo completa con las muy parecidas si no hay otras.

| Error de pose (mm), malla como profundidad | Sin alinear | Antes | Ahora | Tiempo ahora |
|---|---|---|---|---|
| Gnomo, 42 fotos | 4,08 | 0,93 | 0,93 | – |
| Gnomo, 126: cada foto 3 veces, con derivas distintas | 4,53 | 3,29 | **0,96** | – |
| Gnomo, 378: cada foto 9 veces | 4,73 | 4,58 | **0,95** | – |
| Recorrido de fotos distintas, 37 | 3,50 | – | 0,91 | 2,3 s |
| Ídem, 131 | 3,93 | – | 1,08 | 8,0 s |
| Ídem, 262 | 4,37 | 1,16 | 1,02 | 20,2 s |
| **Ídem, 300** | – | – | **1,01** | **22,0 s** |

- **No empeora ningún caso:** las cinco escenas de 42 fotos y las dos con fotos malas quedan igual (diferencias de 0,001 mm como mucho), con LiDAR y con malla.
- Con fotos distintas el fallo casi no se notaba (1,16 → 1,02); donde pesaba era con fotos casi repetidas.
- Las 300 caben en el límite de unos 25 s sin tener que ajustar solo un subconjunto. Para eso el Cholesky va por bloques y en paralelo, y al dibujar la malla se
  saltan los trozos que cada foto no ve.
- Son fotos de 1008×756. Con las de 12 MP hay que sumar la lectura, y falta medirlo en el iPhone.

## 2026-12-25 20:10 UTC · Gana `ajuste_conjunto`. Ya está conectado; ZIPP no compensa

**Resultado.** En las cinco escenas con fotos normales, `ajuste_conjunto` con el LiDAR de cada foto deja de 0,29 a 0,54 mm de error de pose sobre el objeto, partiendo de
2,4–5,1. ZIPP deja de 0,42 a 1,30 mm. **`alinear_fotos`, el que usaba la app hasta ahora, puede empeorar mucho las poses** (de 2,9 a 12,4 mm en la pieza).

**Recomendación:** quedarse con `ajuste_conjunto`, también antes de los splats, y no seguir con ZIPP. No hace falta consultar su licencia ni pasarla a Core ML.

### Qué ha cambiado (sin tocar Swift)

- `esc_textura_exportar` y `esc_fotos_alinear` (la de antes de los splats) usan `ajuste_conjunto`. **Mismas funciones, mismos argumentos.**
- La profundidad de cada foto sale de la malla vista desde ella: **no hay que guardar el LiDAR de cada foto**. Con el LiDAR las poses salen de 2 a 3,5 veces
  mejor, pero la textura es prácticamente igual (tabla).
- Si no mejora en sus muestras de control, las poses se quedan como están. Con poses y malla perfectas no las toca; el anterior las estropeaba (26,64 dB
  frente a 21,25).
- Desde Rust: `textura::poses_alineadas` (malla) y `textura::poses_conjuntas` (admite el LiDAR de cada foto). El anterior queda como `poses_por_brillo`, solo
  para comparar.

### Mediciones

Capturas de `pruebas/escaneo_virtual`: 48 fotos de 1008×756, LiDAR simulado, deriva de 3 mm y 0,1°, malla de 5 mm hecha con esa deriva. Se alinean 42 fotos y se
comparan 6 que no se usan. «Error» = cuánto se mueve el objeto visto desde cada foto, tras encajar todas las poses a la vez (mm).

| Error de pose (mm) | Sin alinear | `alinear_fotos` | **Conjunto + LiDAR** | **Conjunto + malla (conectado)** | ZIPP |
|---|---|---|---|---|---|
| Pieza | 2,94 | 12,42 | **0,50** | 0,94 | 0,63 |
| Balde blanco liso | 3,46 | 3,05 | **0,33** | 0,94 | 0,65 |
| Elefante | 2,43 | 8,04 | **0,29** | 0,77 | 0,42 |
| Gnomo | 4,08 | 3,31 | **0,35** | 0,93 | 0,83 |
| Silla en habitación | 5,09 | 3,19 | **0,54** | 1,87 | 1,30 |

| PSNR (dB) · parecido (0–1) en fotos apartadas | Sin alinear | `alinear_fotos` | Conjunto + LiDAR | Conjunto + malla | ZIPP | Exactas |
|---|---|---|---|---|---|---|
| Pieza | 27,24 · 0,497 | 26,13 · 0,344 | 27,57 · 0,601 | 27,55 · 0,593 | 27,54 · 0,596 | 27,45 · 0,588 |
| Balde blanco liso | 25,88 · 0,451 | 25,84 · 0,454 | 26,01 · 0,465 | 25,93 · 0,461 | 25,97 · 0,466 | 26,02 · 0,465 |
| Elefante | 28,81 · 0,522 | 27,29 · 0,468 | 28,95 · 0,541 | 29,00 · 0,538 | 28,95 · 0,544 | 28,42 · 0,515 |
| Gnomo | 28,56 · 0,740 | 28,85 · 0,770 | 29,24 · 0,772 | 29,27 · 0,772 | 29,21 · 0,769 | 28,77 · 0,765 |
| Silla en habitación | 25,58 · 0,506 | 25,99 · 0,534 | 25,99 · 0,552 | 25,93 · 0,545 | 26,00 · 0,549 | 25,92 · 0,538 |

- **Nitidez de la textura** (gradiente frente al de la foto): entre los tres métodos buenos difiere menos de 0,01. Con cualquiera de ellos, el límite ya no es la pose.
- Las poses exactas no dan la mejor textura porque la malla lleva puesta la deriva: encaja mejor con unas poses parecidas a las suyas.
- **Portátil con texto** (`core/tests/textura_texto.rs`): la letra mínima sigue en 1,5 mm. Sin recolocar la cámara, el PSNR sube de 17,52 a 19,59.
- **Tiempo** (4 núcleos, 42 fotos, cuatro escenas sin otros trabajos): conjunto + LiDAR 1,2–1,7 s; conjunto + malla 1,8–3,8 s; `alinear_fotos` 3,4–5,9 s.
- **Con 120 fotos distintas** del portátil: letra mínima 1,5 mm y PSNR 21,33 dB sin recolocar la cámara; el anterior, 17,45; sin alinear, 17,19. La textura completa
  tarda 23,8 s, de ellos 16,2 en alinear e igualar la exposición.
- **Muchas fotos:** el alineado tardaba 9,1 s con 126 y 54 s con 378.
- **Punto débil** (arreglado después, ver arriba): la mitad de las vecinas de cada foto son las que más solapan. Si hay muchas fotos casi iguales, se eligen entre ellas y el resto queda peor
  unido: con las 42 del gnomo repetidas 3 y 9 veces, cada copia con su deriva, el error se queda en 3,3 y 4,6 mm. Con 120 fotos repartidas no pasa.

**Con fotos peores** (exposición ±25 %, viñeteado, desenfoque y ruido), error de pose en mm:

| | Sin alinear | `alinear_fotos` | Conjunto + LiDAR | Conjunto + malla | ZIPP |
|---|---|---|---|---|---|
| Pieza | 2,94 | 11,77 | 0,94 | 1,27 | **0,80** |
| Gnomo | 4,08 | 9,33 | **0,62** | 1,02 | 0,95 |

Es el único caso en que ZIPP gana al mejor nuestro: un 15 %, por debajo del 25 % pedido, y la textura sale igual (0,608 los dos). Con 16 vecinas en vez de 8, ZIPP baja
en la pieza normal de 0,63 a 0,60 mm.

### ZIPP: qué se ha probado

- Código MIT y pesos CC BY-NC 4.0 (43,6 MB, 10,9 millones de parámetros). Los pesos se descargan bien; **no están en el repositorio ni en la app**.
- `pruebas/alineado/zipp_cpu.py` reescribe para CPU su red, el desplazamiento por pareja, la búsqueda s8→s1 y el peso, con su calendario de dos rondas. Comprobado con una foto
  desplazada 7,30 y 2,60 px: mide 7,31 y 2,59.
- El ajuste es propio: tendencia a ARKit (5 mm, 0,3°) y al LiDAR, K fija y Cauchy de 1 px. **No es ZIPP tal cual:** le faltan VGGT-Ω, sus 32 vecinas y la opción de alta resolución.
- Tiempo aquí: 60–77 s para 42 fotos, de ellos 32–46 s la red.
- No se ha estimado el coste en Core ML: solo se pedía si ganaba por más de un 25 %, y solo ha ganado en una de siete pruebas, por un 15 %.

### Lo que falta por saber

- Todo es simulado: sin brillos que cambian con el ángulo, obturador rodante ni fotos reales. ZIPP está entrenada con fotos reales y ahí podría recortar distancia.
- No se ha medido el efecto en los splats, solo que la función usa ya las poses nuevas. No se ha compilado con `--features splat`.
- Tiempo y memoria en el iPhone.

Repetir: `python pruebas/alineado/comparar.py CAPTURA CASO --nucleo libescaner_core.so [--zipp zipp.pt]` y `cargo run --release --example alineado -- CASO nada fotos conjunto conjunto_malla zipp exactas`.
