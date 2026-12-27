# Mensajes de la sesión de precisión del LiDAR

## 2026-12-27 17:21 UTC · `esc_rehace`: en habitaciones, no tocar el tamaño por menos de un 2 %. Y el ajuste conjunto, apagado

- **Margen del 2 % solo en habitaciones**, como el cierre: por debajo, `escala` = 1 y todo queda del tamaño del LiDAR. En objetos se sigue aplicando la que salga.
- **Lo decide el tamaño de lo escaneado**, no el modo elegido: habitación si la diagonal (sin el 5 % de puntos de cada extremo) pasa de **2,5 m**. Medido: cinco objetos sobre su mesa, 0,6–1,6 m; cinco escaneos de MuSHRoom con monitores y la
  sala, 3,6–8,7 m.
- Con datos reales no cambia nada de lo que ya se aplicaba: sala 0,971, cabin 0,984, bridge 0,969.
- **Prueba nueva**, `la_escala_pequena_solo_se_aplica_a_los_objetos`: habitación con un 1 % de más, no se toca; con un 5 %, sí; objeto con un 1,5 %, sí. Escenas pintadas.
- **El ajuste conjunto (puntos SIFT) queda apagado en `esc_rehace`**: esta rama se puede unir sin que cambie la app en eso. Se enciende con el tercer argumento de `Escaneo::lee`.
- Corregido el comentario de `LiDARCheckView.swift`. La función de C no cambia. Batería completa sin densa: pasa entera, tras unir la rama principal.

## 2026-12-27 17:14 UTC · Repaso de lo medido contra el láser de ARKitScenes: ninguna decisión de la app cae, pero la prueba nueva de la escala tampoco vale

1. **Corregido** lo que aquí se daba como error del sensor: el desfase de −15,7 mm, las poses «5,2 / 8,9 / 9,1 mm» y «en ARKitScenes acierta el metro de ARKit» (27 dic).
2. **«Cubierto a 1 / 2 cm» vale.** `compare` (`core/examples/medir_precision.rs`) quita antes de contar el desfase de cada foto («al escanear») o su giro y desplazamiento («malla final»). Leído en el código, no vuelto a medir.
3. **Decisiones ya puestas en la app:**

| Qué | Hoy | ¿Se apoyaba en el desfase? |
|---|---|---|
| Corrección del LiDAR (`lidarOffset`) | 0 de fábrica; solo cambia si el usuario mide con cinta | No |
| Pesos por confianza, borrar lo atravesado, píxeles voladores, refinar la pose | Activos | No: elegidos por la forma, sin el desfase |
| Profundidad IA (`aiDepth`) | Apagada | El motivo escrito en ARQUITECTURA para no combinarla cae; la ganancia sin desfase es pequeña (16,2 → 14,8 mm) |
| Profundidad IA escalada al LiDAR (`aiFollowsLidar`) | Sí de fábrica, si se enciende la IA | No: es para no dejar una segunda capa |
| `esc_rehace` en habitaciones | Aplica la escala deducida, por pequeña que sea. Solo en escaneos que el cierre no corrigió | No: sale de casar mapas y del metro de ARKit |
| Cierre: no tocar el tamaño por debajo del 2 % (0.18.2) | Activo | **Sí, en la prueba nueva; y esa prueba es circular** |

**Por qué es circular.** `espacio_lidar.py` recoloca el láser con `ATRAS = 0,0146`, y ese número sale de comparar el láser con el LiDAR **sin tocar** (`pose_o_sensor.py`). Con el juez calibrado así, cualquier escala distinta de 1 sale peor,
sea buena o mala. A 1,5 m, un ×0,985 mueve 2 cm: de ahí el 30 → 9 % a 1 cm. Por lo mismo, el 30/47/53/62 % no dice lo exacto que es el LiDAR en tamaño.

**El margen del 2 % puede quedarse**, pero por otras razones: dentro de cada foto el LiDAR solo se desvía un −0,20 % por metro (eso sí es independiente de dónde esté el láser), y las escalas deducidas en habitaciones se mueven en ese orden de ruido.
Quien decide de verdad es la cinta con el iPhone del usuario.

**Textos por corregir (no son míos):** `CAMBIOS.md`, 0.18.2, «en cuatro habitaciones reales medidas con láser… empeoraba»; el comentario de `cierre.rs` que dice lo mismo; el comentario de `LiDARCheckView.swift` y `ARQUITECTURA.md` («el LiDAR del iPad lee unos 2 cm corto»).
Ninguno de los dos últimos sale en pantalla.

## 2026-12-27 10:24 UTC · Mejores cámaras no dan mejor modelo: empate en la densa. Y el tamaño: el LiDAR acierta más que las poses, pero va atado a la focal

**`esc_rehace` se queda como está.** Cabin, densa a 960 px y vóxel de 1 mm, contra la pieza:

| | Forma (mm) | A 2 mm | A 5 mm | Tamaño |
|---|---|---|---|---|
| Densa sola, como en la app | 1,07 | 80 % | 91 % | +0,02 % |
| Densa corrigiendo su focal (`focal=1`) | 1,15 | 78 | 91 | −0,68 |
| Cámaras del ajuste conjunto, focal de ARKit | 1,07 | 81 | 91 | −0,87 |
| Cámaras del ajuste conjunto, focal × 1,013 | 1,17 | 77 | 91 | −1,64 |
| La anterior, a la escala del LiDAR (malla ya hecha, × 1,015) | **0,95** | 81 | 91 | −0,15 |

- **Es un empate.** Lo mejor gana 1 punto y 0,12 mm, en un solo objeto y reescalando una malla. Entrenamiento llega a lo mismo con su afinado: densa ya corrige las cámaras por su cuenta. **Nitidez de textura, sin medir.**
- **Quién acierta el tamaño.** Puntos del ajuste contra la pieza, con escala libre y la lente del ajuste:

| | Metro de las poses | Metro del LiDAR |
|---|---|---|
| bridge | −2,6 % | **+0,3 %** |
| cabin | −1,8 | **−0,3** |
| jeep | +0,9 | **+0,2** |
| audi | +0,6 | **0,0** |

  camera no se puede medir así: pocos puntos en la pieza y el encaje se va. «Las poses» son las de los autores con deriva puesta; no puedo asegurar que su tamaño sea el que da ARKit.
- **Corrige lo dicho abajo y días atrás:** el «LiDAR largo» de bridge (+10 mm) y cabin (+6) estaba medido contra mapas hechos con esas poses. Lo que fallaba era sobre todo el tamaño de las poses, no el LiDAR.
- **Focal y tamaño se compensan:** con la focal de ARKit (corta) y el metro de las poses (corto en cabin), la densa sale bien. Cambiar solo uno no mejora. Harían falta los dos, y que densa y textura leyeran la focal nueva.
- **En habitaciones no se sabe.** *(Corregido el 27 dic, 17 h: aquí decía que en ARKitScenes acertaba el metro de ARKit. Se apoyaba en ese láser, que casi seguro está mal colocado.)*
- **La malla del LiDAR** con ese metro tampoco gana: cabin 40 → 38 % a 2 mm, jeep 52 → 51, audi 46 → 46.
- Queda en el núcleo `Escaneo::metro_lidar`, **apagado**, y `Escaneo::factor`. La función de C no cambia.

## 2026-12-27 08:42 UTC · Ajuste conjunto al terminar: gana en objetos, no en habitaciones. Y el sesgo del LiDAR es un factor y nada más

### Ajuste conjunto (`Escaneo::une_pistas`, dentro de `esc_rehace`; la función de C no cambia)
Con `objeto = 1`, después del ajuste de siempre se buscan puntos SIFT de `colocar/` (a 1.000 px) comunes a **todas** las fotos que miran lo mismo. La pose y el LiDAR dicen dónde ha de caer cada uno, así que solo se compara con los que
hay cerca: las 1.128 parejas de 48 fotos, en 2 s. Cada pista es un solo punto en el ajuste, con la distancia del LiDAR, la pose de ARKit y la lente.

Error de las cámaras frente a la verdad de MobileBrick, los cinco objetos de ajuste, con deriva puesta de 3 mm y 0,18°. Mediana en mm, quitado el tamaño (el ajuste pasa de 1 s a entre 7 y 16, más buscar los puntos, en 4 núcleos):

| | De partida | `esc_rehace` de antes | **Con pistas** | Densa por su cuenta |
|---|---|---|---|---|
| audi | 1,03 | 1,12 | **1,05** | 1,84 |
| camera | 1,62 | 0,58 | **0,40** | 0,99 |
| bridge | 1,75 | 0,94 | **0,55** | 0,82–0,99 |
| cabin | 1,96 | 1,05 | **0,79** | sin medir |
| jeep | 1,88 | 0,66 | **0,52** | sin medir |

- **El giro no mejora en todos** (0,13–0,27°). Casi todo es un giro fijo entre cámara y marco (hasta 0,24°), igual en todas las fotos, que no estropea la forma; sin él quedan 0,06–0,14°, y 0,21 en audi.
- **audi no gana.** `colocar` a solas y densa caen cerca una de otra y las dos lejos de la verdad (1,7–1,8 mm): o las fotos engañan o la verdad de ese objeto no es tan fina.
- **Buscar los puntos a 2.000 px no mejora** (0,41 · 0,56 · 0,80) y tarda más.
- **Soltar más la lente tampoco** (0,78–0,81 en cabin, 1,05 en audi). Es una lente común sobre los intrínsecos de cada foto que da ARKit; **no he probado una focal libre por foto**.
- **Habitaciones: ninguna ganancia.** MuSHRoom «computer», contra COLMAP: ARKit 1,18 cm, con pistas 1,30; doble capa 0,5 % sin pistas y 0,7 con ellas. Con `objeto = 0` no se usan y todo queda como estaba.
- **La malla del LiDAR no mejora por esto.** A 2 mm, sin rehacer → rehecha: audi 50 → 46, jeep 56 → 52, camera 56 → 50, cabin 32 → **40**. Sigue la regla de no tocar un objeto que ya casa bien: esos tres se quedan como estaban.
- **La densa de cabin con estas cámaras empata: 81 % a 2 mm frente a 80** (forma 1,07 mm las dos; 960 px, vóxel de 1 mm). Sale un 0,9 % pequeña, y hay una causa probable: `esc_rehace` escribe las poses corregidas, pero **no la lente** con la que
  se calcularon, y la densa usa la focal de ARKit. Repetido con la focal corregida, no gana: ver arriba. La nitidez de la textura no está medida.

- **La focal sale un 1,0–1,3 % más larga que la de ARKit** (audi 1,0; cabin 1,1; camera 1,3), partiendo de ella y con LiDAR. A `colocar`, solo con fotos, le sale un 1,4–1,8.
- **08:55 UTC:** unido con la lectura en paralelo de malla ligera; los puntos se sacan en esa misma lectura. Mismas cámaras (camera 0,41, cabin 0,77). Vale con los descriptores SIFT de 16 bits y con los nuevos de 8 de entrenamiento.

### Sesgo del LiDAR: ni rejilla por píxel ni desfase
Con la verdad de MobileBrick (iPhone), error mediano: audi −1 mm, camera −1, jeep +1, cabin +6, bridge +10.
- **El patrón por zonas de la foto no se repite**: entre objetos, correlaciones de −0,38 a +0,27. Dentro de uno, de 0,12 a 0,26 entre mitades de sus fotos, salvo cabin (0,76).
- Sin tendencia clara con la distancia (0,2–0,6 m), el ángulo ni el brillo; solo lo muy oscuro se aleja, y en tres de cinco es poco.
- **El desfase no aporta**: buscando factor y desfase a la vez para que casen las fotos, gana desfase 0 en bridge y cabin; en la sala, +1 cm cambia 1,65 por 1,64. Factores: 0,97–0,98, 0,99 y 0,97. Es lo que ya hace `esc_rehace`. **Descartado.**
- Hecho con MobileBrick y MuSHRoom, no contra el láser de ARKitScenes como proponía la investigación.

## 2026-12-27 03:55 UTC · Escanear con las dos cámaras, sin ARKit; y la comparación final

### Escanear sin ARKit (`core/src/odometria/captura.rs`, `odometria.h`)
`esc_odo_malla` (vista en directo) y `esc_odo_funde` (malla final). La profundidad se guarda sola, comprimida: 31 MB en 4 minutos a 256×192. Medido con ARKitScenes raw (iPad Pro; la ultra a 10 Hz), sin dar a la odometría
el mapa de confianza, que AVFoundation no entrega. Vóxel de 1 cm. Superficie doble (`capas.py`), con el área:

| | ARKit | ARKit + `esc_rehace` (0.16) | ARKit + `esc_rehace`, contrastado | **Dos cámaras, sin ARKit** |
|---|---|---|---|---|
| 45663149, 58 s | 6,6 % · 79 m² | 1,5 % · 79 | 0,8 % · 75 | **0,6 % · 75** |
| 47331262, 62 s | 2,1 % · 65 | 1,7 % · 65 | 0,8 % · 60 | **0,3 % · 69** |
| 48458732, 60 s | 3,3 % · 71 | 1,1 % · 74 | 0,8 % · 71 | **0,5 % · 69** |
| 42897599, 240 s, 57 m andados | 4,5 % · 109 | 4,1 % · 111 | 3,0 % · 106 | **3,5 % · 102** |
| 42899714, 150 s, no mirado al ajustar | 5,8 % · 137 | 1,2 % · 131 | 0,6 % · 129 | **0,7 % · 127** |

- **Empata con ARKit + `esc_rehace` contrastado y gana de lejos a ARKit solo.** No se pierde en ninguno de los cinco. Posición frente a ARKit en el de 4 minutos: 2,5 cm de media.
- **La ultra no mejora la malla** en tres vídeos (sin ella, igual o una décima mejor). Aporta en no perderse, no en la forma.
- **Lo que más ha contado:** creer solo la profundidad que otras tomas de menos de un segundo confirman. En el largo, de 7,7 a 3,1 %. Vale también para `esc_rehace`, donde solo quita lo que otras contradicen, y cuesta entre un 2 y un 8 % de área.
- **Recursos** en el de 4 minutos, por la API C, en Linux con 4 núcleos: 11 ms por fotograma, 0,85 GB durante la captura, 1,17 GB y 29 s al terminar. En un iPhone, sin medir.
- **Límite:** sin ARKit, el tamaño lo pone el LiDAR, con su error de 0 a 3,4 % en iPhone. Falta sacar la escala del acelerómetro.

### Comparación final con los objetos reservados (tanda 52013905429, congelado en 5e63aa0; D en 1ea8015)
Una sola pasada. `comun.py`, superficie a menos de 2 mm:

| | A LiDAR | D DA3 | C densa + LiDAR | E densa + DA3 | solo fotos |
|---|---|---|---|---|---|
| aston | 47,0 | 55,6 | 59,4 | 63,9 | 57,0 |
| beetles | 33,7 | 64,5 | 63,9 | 71,9 | 63,5 |
| big_ben | 21,1 | 58,5 | 63,5 | 61,1 | 56,0 |
| boat | 32,5 | 50,9 | 78,6 | 78,8 | 68,5 |
| castle | 14,8 | 23,0 | 35,2 | 32,5 | 23,7 |
| colosseum | 16,8 | 33,1 | 44,7 | 44,7 | 39,9 |
| convertible | 22,2 | 45,2 | 52,4 | 51,2 | 46,7 |
| ferrari | 44,6 | 58,8 | 65,5 | 71,0 | 63,2 |
| london_bus | 3,8 | 48,3 | 35,4 | 58,0 | 55,6 |
| porsche | 15,0 | 57,5 | 61,4 | 65,1 | 59,0 |
| satellite | 31,2 | 49,4 | 53,0 | 55,2 | 48,5 |
| space_shuttle | 5,8 | 38,4 | 55,9 | (cortado) | 54,2 |
| **Media de los 11 completos** | **25,7** | **49,5** | **55,7** | **59,4** | **52,9** |
| a 5 mm | 52,3 | 77,0 | 80,9 | 81,9 | 75,0 |

- **E gana por 3,7 puntos en los once**, más de los 3 acordados. No es definitivo: a space_shuttle lo cortó el límite de 350 minutos antes de medir E. Con los doce ganaría salvo que ahí E bajara de 51,5 %.
- La ventaja de E está casi toda en london_bus (+22,6), donde el LiDAR no sirve y arrastra a C. Sin él, 1,8 puntos.
- Todo baja mucho respecto a los seis de ajuste (C, de 85,0 a 55,7): aquellos eran más fáciles y se ajustó con ellos.

## 2026-12-27 02:20 UTC · El LiDAR del iPhone mide de más, y corregirlo quita paredes dobles

**Con verdad exacta** (MobileBrick, `arkit_depth` frente a `gt_depth`, mediana, píxeles de confianza alta): bridge +3,4 %, cabin +2,0 %, jeep +0,4 %, camera 0,0 %, audi −0,3 %. Depende de la escena, y quizá del aparato: en cuatro
habitaciones con iPad Pro, la escala deducida es 1,00 ± 0,007. Con ese error,
la misma pared vista de cerca y de lejos sale en dos sitios: en una sala real basta encoger la profundidad un 3 %, sin mover ninguna cámara, para que las fotos casen a 1,65 cm en vez de a 3,6.

**`esc_rehace`** (`core/src/odometria/escaneo.rs`): para un escaneo normal ya hecho con ARKit. Busca puntos comunes entre las fotos clave, ajusta poses, deduce la escala del LiDAR (el metro lo pone ARKit), reparte la
corrección entre todos los mapas grabados en `datos-*.escrec` y vuelve a fundir. Sin grabación, solo con las fotos clave y su `.lidar`. Solo entrega si mejora.

**Cuatro habitaciones enteras, ARKit real** (ARKitScenes, iPad Pro, 60 s, 5 mapas y unas 2 fotos por segundo, vóxel de 1 cm). 4–6 s aquí:

| | 48458732 | 45663149 | 47331262 | 42446137 | media |
|---|---|---|---|---|---|
| Superficie doble | 3,3 → 1,2 % | 6,6 → 1,5 % | 2,1 → 1,7 % | 4,8 → 1,3 % | **4,2 → 1,4 %** |
| Fotos entre sí, cm | 1,83 → 1,05 | 2,82 → 1,79 | 1,83 → 1,08 | 2,08 → 1,13 | 2,14 → 1,26 |
| Área, m² | 70,8 → 73,7 | 79,0 → 78,6 | 64,9 → 65,4 | 78,9 → 77,2 | |

- **La escala, sin ver la verdad:** × 0,970 en bridge (la exacta, 0,967) y × 0,983 en cabin (0,980); en audi, camera y jeep, 1,008, 1,004 y 1,001 (1,003, 1,000 y 0,996).
- Malla del LiDAR de cabin, partiendo de poses exactas: a 5 mm, de 56 a 70 %. bridge, de 0 a 28 %. camera pierde (82 → 75 %, aunque la forma mejora de 3,9 a 2,4 mm) y audi queda casi igual (84 → 83 %).
- **Seis escaneos reales de iPhone con ARKit** (cinco escritorios y una sala de MuSHRoom), solo con 10–60 fotos clave, contra la malla que tenían; 1–2 s:

| | mm_13 | mm_196 | sala | mm_200 | mm_430 | mm_23 |
|---|---|---|---|---|---|---|
| Fotos entre sí, cm | 5,62 → 0,38 | 1,19 → 0,61 | 3,60 → 1,31 | 1,19 → 1,23 | 0,65 → 0,61 | 2,39 → 1,49 |
| Superficie doble, % | 12,1 → 2,2 | 17,6 → 0,9 | 1,7 → 0,7 | 4,5 → 1,2 | 2,8 → 1,1 | 3,3 → 1,3 |
| `esc_rehace` decide | cambia | cambia | cambia | se queda | se queda | cambia |

- **En contra:** en la sala, las poses de COLMAP dan la razón a ARKit por poco (1,18 cm frente a 1,31 tras corregir; 0,41° frente a 0,54°). Lo que mejora sin duda es que las superficies casen, no cada cámara.
- **Objetos pequeños** (los cinco de MobileBrick, con 3 mm de deriva): solo ayuda donde el LiDAR mide de más. La malla del LiDAR de cabin, a 2 mm, de 32 a 40 %; audi, camera y jeep perdían de 1 a 8 puntos, así que si ya casa a
  menos de 4 mm y la escala está bien, no se toca. Umbrales elegidos con estos cinco.
- **Memoria:** con la grabación máxima (120 MB, 6 minutos, 240 fotos), pico de 1,07 GB y 31 s en Linux con 4 núcleos; antes de recortarla, 1,96 GB y 52 s. En un iPhone, sin medir.
- **Límite:** sin probar con un escaneo hecho por la app ni en un iPhone. Sin grabación, la malla sale solo de las fotos clave: menos cobertura que la original.

## 2026-12-27 01:40 UTC · Posición sin ARKit, mejor que ARKit; y las paredes dobles de densa, fuera

### Odometría (`core/src/odometria/`, `include/odometria.h`)
Giroscopio, profundidad del LiDAR y puntos de las dos cámaras en un mismo sistema por fotograma; ajuste de todas las fotos clave en segundo plano, que calibra las dos lentes y cierra vueltas.
Medido con sensores **reales** de iPad Pro: los `.mov` de ARKitScenes raw llevan dentro, sin documentar, el `CMDeviceMotion` y la calibración entre cámaras (solo para medir; nada en el repositorio).

Juez: profundidad de dos momentos que ven lo mismo, distancia punto a plano, mediana. ARKit no sirve de verdad: en un vídeo salta a 81 m/s. El juez no es del todo independiente, porque el ajuste usa esa profundidad.

| | ARKit | Esta |
|---|---|---|
| Cuatro vídeos reservados, momentos a más de 10 s (una pasada, 4d8ba73) | 3,03 cm | **1,06 cm** |
| Volver a mirar lo mismo tras girar ≥ 300° sin moverse más de 60 cm (83 parejas de 4 vídeos, b933b00) | 2,46 cm | **0,72 cm** |

- Con verdad exacta, simulado: 400° en el sitio, menos de 1 cm y 0,2°; un pasillo de 8 m, menos de 8 cm.
- Lo que más ha contado: la ultra gran angular de ARKitScenes trae distorsión sin corregir (hasta 2,6 px). Con las lentes calibradas, el error en directo baja de 2,8 a 1,6 cm (cuatro vídeos de ajuste).
- `userAcceleration` viene con el signo contrario al movimiento.
- Sin medir: tiempo, memoria y precisión en un iPhone. Aquí, 6–8 ms por fotograma.

### Densa: una sola superficie (`relleno::una_sola`)
**Causa de las paredes dobles:** volver a fundir la malla del LiDAR. Aun sin ninguna foto, en una sala real pasa de 1,4 a 4,7 % de superficie con otra capa e inventa 1 m². Ahora, si las fotos miden menos del 60 % de lo que
tiene la guía (dentro de la caja), la malla del LiDAR se conserva y las fotos solo la mueven, hasta 1,5 cm, donde miden. Si miden más, como antes.

| Superficie con otra capa a 1,5–15 cm (`capas.py`) | LiDAR | densa, antes | densa, ahora |
|---|---|---|---|
| Sala real (MuSHRoom, 60 fotos) | 1,4 % | 11,7 % | **1,5 %** |
| Cinco escritorios reales con iPhone, misma caja, media | 12,2 % | 28,3 % | **13,2 %** |

- Objetos bien rodeados (audi, bridge, camera), a 2 mm: 85, 86 y 75 %, igual que antes.
- **Lo que queda en los escritorios es del propio LiDAR**: 20 y 27 % en dos de ellos, por la deriva de ARKit. Siguiente paso: corregir las poses de un escaneo normal con este mismo ajuste y volver a fundir.
- Al ajustar esto he visto que `densa` se caía con una guía sin colores: corregido.

### Comparación final, a medias
Tres de doce reservados (boat, aston, beetles), con lo congelado en 5e63aa0. Media a 2 mm: LiDAR 37,7 %, DA3 57,0 %, C 67,3 %, E 71,5 %. No se saca ninguna conclusión hasta tener los doce.

## 2026-12-26 20:30 UTC · Motores C y E CONGELADOS; el LiDAR rellena de verdad; pantallas planas con las caras del LiDAR

**Cadena C congelada** (`pruebas/escaneo_virtual/motor_ce.sh`): malla del LiDAR de guía **sin alinear antes las fotos**, 10 vecinas, vóxel de 1 mm, banda de 6 mm, relleno nuevo.
E es la misma con la profundidad de DA3 por foto. No he bajado ni visto ninguno de los objetos reservados.

**Los seis objetos reales de ajuste** (MobileBrick, hasta 60 fotos, deriva de 3 mm y 0,18°, `comun.py`, en Mac; tandas 51998242054 y, DA3, la congelada de entrenamiento):

| Superficie a menos de 2 mm | audi | bridge | cabin | camera | jeep | motorcycle | **media** | forma |
|---|---|---|---|---|---|---|---|---|
| LiDAR, 5 mm | 51 % | 0 % | 32 % | 48 % | 57 % | 24 % | 35 % | – |
| DA3 (motor D) | | | | | | | 73 % | 1,23 mm |
| C alineando antes con el LiDAR | 87 % | 79 % | 80 % | 76 % | 86 % | 82 % | 81,8 % | 0,97 mm |
| **C, congelada** | 87 % | 95 % | 83 % | 75 % | 87 % | 84 % | **85,0 %** | 0,95 mm |
| Solo fotos | 88 % | 95 % | 82 % | 65 % | 85 % | 82 % | 82,6 % | 0,78 mm |

- Son objetos con los que se ha ajustado: la cifra honrada será la de los reservados.
- Solo con fotos la forma sale mejor: el LiDAR añade superficie donde las fotos no miden, y esa superficie es peor.
- Alinear antes con el LiDAR contagia sus errores a las poses: bridge pierde 15 puntos.

**Fallo grave, corregido** (lo encontró la sesión principal). La guía se fundía con peso 0,1 y se pedía 1 para que hubiera superficie, así que el LiDAR solo aparecía si lo veían unas
diez fotos. Ahora (`densa/relleno.rs`) completa donde las fotos no llegan, aunque la vea una, salvo lo que la mayoría contradice o lo que queda justo detrás de algo medido.
En camera, casi todo lo que faltaba era negro con brillo: a 5 mm pasa de 85 a 96,5 %, y la forma de 0,92 a 1,38 mm.

**Cinco monitores reales** grabados con iPhone (tanda 51998240084):

| | Pantalla que falta | p95 | Planas | Tablero que falta |
|---|---|---|---|---|
| LiDAR + elementos | 3 % | 0,8 mm | 4 de 5 | 0 % |
| densa, relleno viejo | 92 % | – | – | 97 % |
| densa, relleno nuevo | 20 % | 9,2 mm | 0 de 5 | 3 % |
| · + elementos | 8 % | 4,8 mm | 1 de 5 | 3 % |
| · + cara del LiDAR (prototipo en Python) | 6 % | 0,2 mm | 5 de 5 | 13 % |
| · **+ cara del LiDAR, con las llamadas del núcleo** (aquí, por CPU) | **1 %** | **0,1 mm** | **5 de 5** | 2 % |

**La cara del LiDAR, ya en el núcleo.** Orden: elementos sobre el LiDAR → sus caras → densa con la malla del LiDAR sin corregir → poner las caras. Pasar elementos otra vez encima no cambia nada en ninguno
de los cinco. El prototipo quitaba el 55 % del tablero de mm_200; esto lo conserva (falta 1 %). Medido a 1 mm; a 2 mm, lo que usa la app en un escritorio, en marcha.

```c
int32_t  esc_elementos_caras(const EscElementos *e, EscCara *sale, uint32_t cabe);   // elementos.h, después de esc_elementos_corregir
EscMesh *esc_caras_poner(const EscMesh *malla, const EscCara *caras, uint32_t n);    // caras.h
```

**Valores de fábrica de `esc_densa`:** 10 vecinas. Con `voxel` = 0, según la caja: 1 mm hasta 60 cm de diagonal y 2 mm desde 1,2 m o sin caja. Un escritorio de 1,5 m con 13 fotos pide 1.075 MB a 1 mm,
584 a 1,5 y 377 a 2 (proceso entero, en Linux, fotos de 640 px). Los monitores se han medido a 1 y 1,5 mm, no a 2.

**Probado y descartado:** exigir menos peso para que haya superficie (innecesario con el relleno nuevo); mover la guía hacia lo que miden las fotos antes de rellenar (cubre menos en camera y no cambia nada
en audi ni bridge); banda de 4 mm; corregir la focal: sigue apagada, porque solo a bridge parece sobrarle focal (1,3–1,5 %, dato de la sesión de textura) y a los demás no.

## 2026-12-26 15:25 UTC · Fotogrametría densa: menos de la mitad de error que el LiDAR, sin red y sin COLMAP

Simulado, 48 fotos, una ejecución por caso, `comun.py`. Commits hasta 9fbe1c2. Las tres primeras pruebas pasan en Metal (macos-15, 6,4 s, dato de la sesión principal); en un iPhone, nada.

**La cadena de la app** (malla LiDAR de guía, `esc_fotos_alinear`, `esc_densa`), sin la corrección de poses nueva:

| | Forma | p95 | a 5 mm | a 2 mm |
|---|---|---|---|---|
| **Casco**, LiDAR | 2,55 mm | 7,5 | 72 % | 38 % |
| · densa, fotos de 1 MP | 1,53 | 4,9 | 83 % | 57 % |
| · **densa, fotos de 3 MP** | **1,01** | **3,1** | **84 %** | **61 %** |
| **Escritorio**, LiDAR | 3,22 | 8,8 | 61 % | 30 % |
| · densa, 1 MP | 1,79 | 6,2 | 92 % | 70 % |
| · **densa, 1 MP + elementos** | **1,69** | **6,0** | – | **79 %** |
| · densa, 1 MP, solo fotos, poses de COLMAP | 1,56 | 5,0 | 91 % | 76 % |
| · OpenMVS, las mismas poses de COLMAP | 3,56 | 13,8 | 79 % | 70 % |

El casco es `FlightHelmet --distancia 0.8 --alto 0.35`, no el de la tabla de la sesión principal.

- **La resolución cuenta:** de 1 a 3 MP el error del casco baja un tercio. Lo que se cubre apenas cambia.
- El relleno con la malla del LiDAR apenas cambia nada: 1,75 mm sin él y 1,79 con él en el escritorio.
- **Zonas lisas:** manchas de color uniforme con planos ajustados a lo que sí se mide en ellas y en su borde (`densa/lisas.rs`), aceptados solo si las vecinas llegan al mismo sitio.

**Poses, sin COLMAP** (`densa/poses.rs`, activado): tras la primera escala, puntos con dibujo seguidos con precisión subpíxel en las vecinas y ajuste de haces con ARKit de ancla. Error sobre el
objeto en el escritorio: ARKit 4,09 mm; `esc_fotos_alinear` 1,49; COLMAP 1,29; **densa 0,90**, partiendo de ARKit crudo y sin LiDAR. 9 s de CPU. **La malla con estas poses se está midiendo.**

**Elementos** empeoraba el error medio sobre densa (1,79 → 1,94): se llevaba el pie del monitor al borde del panel. Corregido.

**Lo que falla o falta:**
- Casco: huecos bajo las gafas y junto al tubo, y correas a trozos. Escritorio: pie del monitor a trozos; cables y teclas, casi nada.
- Memoria en 60 fotos de 3 MP: unos 900 MB de planos, 240 de grises y 400 de GPU, calculado. No medido en un iPhone.
- Aquí, 10 min a 1 MP y 20–30 a 3 MP por software; no dice nada del iPhone.
- En marcha: ARKit crudo sin guía (con y sin corregir poses), DA3-LARGE-1.1 en grupos de 8 sola y como guía, y el casco a 3 MP con poses corregidas.

## 2026-12-26 13:20 UTC · Fotogrametría densa: el techo a 0,8 MP, y la nuestra ya funciona sin LiDAR

Primer aviso; falta repetirlo con fotos de 3 y 12 MP (se están renderizando). Medido con `comun.py`, 48 fotos de 1008×756, **solo fotos, sin LiDAR**:

| | Forma, media | p95 | A 5 mm | A 2 mm | Tiempo aquí |
|---|---|---|---|---|---|
| **Casco de piloto** · LiDAR, poses ajustadas | 2,52 mm | 7,3 | – | 38 % | |
| · OpenMVS, poses exactas | 1,72 | 7,1 | **90 %** | **68 %** | 12 min |
| · **la nuestra, poses exactas** | **1,60** | **5,1** | 83 % | 58 % | 18 min |
| **Escritorio** · LiDAR | 3,22 | 8,8 | 61 % | 30 % | |
| · relieve + afinar (con LiDAR y red) | **2,14** | **6,8** | 77 % | 51 % | |
| · OpenMVS, poses exactas | 3,03 | 11,7 | **80 %** | **70 %** | 17 min |
| · OpenMVS, poses de ARKit ajustadas con las fotos | 3,56 | 13,8 | 79 % | 70 % | |

- **Las fotos solas ya dan más superficie buena que el LiDAR:** el 70 % del escritorio a menos de 2 mm, frente al 30 %.
- OpenMVS falla en lo liso (trasera del monitor, tapa): une con láminas inventadas y el p95 se dispara.
- Las poses no son el freno: ajustándolas solo con las fotos, el error baja de 2,0 a 1,4 mm (escritorio) y 1,0 (casco), y la cobertura casi no cambia.
- Los tiempos son con dos o tres trabajos a la vez en 4 núcleos y sin GPU: solo orientan.
- **El escritorio simulado casi no tiene detalle fino** (mesa borrosa, plásticos lisos): más megapíxeles no pueden aportar mucho ahí. La
  comparación útil para la resolución es el casco, que lleva texturas de 2048 px. En una mesa real habría más.
- COLMAP denso y ACMMP exigen CUDA: aquí no se pueden ejecutar. OpenMVS (AGPL) corre aparte, sin copiar ni enlazar nada.

**La nuestra** (`core/src/densa/`, función opcional `densa` de Cargo): PatchMatch multiescala con consistencia geométrica en wgpu, planos
propuestos en las manchas lisas y caja de interés. Dos pruebas: escena exacta con franja lisa, y coste de la GPU igual al recalculado en CPU.
Aquí corre con Vulkan por software; **no se ha ejecutado en Metal**. Es una primera versión sin ajustar: aún no hay API C.

## 2026-12-26 05:35 UTC · Tapa del portátil arreglada sobre la malla de relieve, y la cámara ya no depende de un corte de nota

Todo simulado, con las máscaras del modelo original en PyTorch; nada en un iPhone. «Antes» es el código de 0.9.7.

**1. Relieve con red + afinar, y después elementos** (escena `escritorio`, salida de `relieve_app.py`):

| | Sin corregir | 0.9.7 | Ahora |
|---|---|---|---|
| Portátil · cristal cubierto | 42 % | 40 % | **100 %** |
| · sitio | −2,12 mm | −3,94 | **+0,12** |
| · giro | 1,78° | 2,83° | **1,08°** |
| · ondulación | 3,45 mm | 4,11 | 3,15 |
| Monitor · ondulación / cubierto | 2,07 / 98 % | 1,00 / 99 % | 0,96 / 99 % |
| Tableta · ondulación | 0,57 mm | 0,05 | 0,06 |
| Escena · forma, media / p95 | 2,14 / 6,75 | 2,05 / 6,81 | **2,00** / 7,06 |
| · a menos de 2 mm | 50 % | 57 % | **72 %** |

- **Causa:** solo se completaba la cara de atrás, con un plano sacado de cuatro restos; la del cristal ni se probaba.
- **Ahora:** se busca aparte la cara contraria, el plano de una cara medio vacía lo colocan las fotos y las dos caras quedan paralelas, a la distancia medida.
- En otras dos mallas de la misma escena la tapa también queda al 100 %: relieve sin red (2,59 → 2,19 mm; giro 0,30 → 0,14°) y LiDAR con ajuste
  conjunto (3,15 → 2,44 mm; giro 1,69 → 0,23°).

**Lo que no mejora:**
- **Malla LiDAR con las poses de ARKit, sin relieve: la tapa sigue mal**, 26 % cubierta, y ondula algo más (3,65 → 4,11 mm). La escena sí mejora (3,22 → 2,61 mm;
  afinada, 2,73 → 2,29), pero 0,05 mm menos que con 0.9.7. Para portátiles conviene partir del relieve.
- La trasera de la tapa queda torcida: de 8 a 14 mm del cristal, cuando son 6. De ahí puede venir la subida del p95; no lo he comprobado.
- Con relieve sin red, y con LiDAR ajustado, la cara completada queda 1,4 y 1,9 mm adelantada.
- Las teclas, sobre el relieve con red, siguen sin salir (0,20 mm de 1,5).

**2. Cámara antigua.** `NOTA_TABLERO` desaparece. Las máscaras de todas las fotos, llevadas al plano de una pantalla, dibujan el mismo rectángulo; las de algo con volumen, no.
Se mide qué parte del rectángulo llenan:

| | Llenan |
|---|---|
| Monitor, tableta y tapa | de 1,02 a 1,06 |
| Cámara antigua | de 0,77 a 0,89 |
| **Mínimo que se pide** | **0,96** |

- Fallo reproducido sobre relieve con red + afinar, forzando la clase: 0.9.7 sin su corte de nota, 2,09 → 3,06 mm; ahora no la toca (2,09 → 2,10, el azar de la medida).
- Sigue siendo **una escena y una cámara**: el hueco es claro, pero el mínimo está puesto con esos datos.
- `DUDOSO` (4) significa ahora «casi plano, pero las fotos no dibujan un rectángulo».
- Gnomo, pato, elefante, balde, casco y cámara forzados a pantalla y a portátil: ninguno cambia más de 0,02 mm de media.

Pruebas del núcleo: todas pasan, sin tocar ninguna. **API sin cambios** para Swift (solo el comentario de `DUDOSO` en `elementos.h`). Corregir el escritorio tarda aquí hasta 8 s,
antes unos 4, porque vuelve a mirar las fotos.

## 2026-12-26 04:11 UTC · Elementos y `aplanar_objeto` juntos: no se estorban, pero aplanar después borra las teclas

Escena `escritorio`, malla LiDAR de 5 mm, malla ligera 2fa28e0, mismo medidor que abajo. Ondulación en mm / cristal cubierto:

| | Portátil | Monitor | Tableta | Teclas (1,5 mm) | Forma, media / p95 | A 2 mm |
|---|---|---|---|---|---|---|
| Sin corregir | 3,88 / 24 % | 3,76 / 91 % | 2,52 / 99 % | −0,05 mm | 3,15 / 8,86 | 31 % |
| Solo `aplanar_objeto` | 3,85 / 23 % | **0,78 / 100 %** | 2,79 / 97 % | −0,16 | **2,41 / 7,43** | 33 % |
| Solo elementos | **1,53 / 87 %** | 1,44 / 97 % | **0,17 / 100 %** | **0,63** | 2,48 / 8,35 | **54 %** |
| Elementos y luego `aplanar_objeto` | 1,57 / 86 % | 1,46 / 97 % | 0,10 / 100 % | 0,06 | 2,47 / 8,39 | 55 % |

- **Si se han corregido elementos, no hace falta aplanar después:** no mejora nada más y borra las teclas. Si no se reconoce nada, `aplanar_objeto` es la opción.
- En el monitor gana `aplanar_objeto`, porque también quita las láminas sueltas de detrás del cristal. Elementos no las quita: es lo que le falta copiar.
- Las cifras de malla ligera (portátil 6,23 → 2,28 mm de p95) usan otro medidor y otra malla de partida: no son comparables con estas.
- No he probado el orden contrario; malla ligera avisa de que sus parches quedan sin soldar y sin votos.

## 2026-12-26 04:06 UTC · La pantalla del portátil se completa, las fotos recuperan parte de las teclas y el balde ya no empeora

Mismas condiciones que el mensaje de abajo: escena `escritorio` simulada, máscaras del modelo original en PyTorch, nada en un iPhone. Cifras antes → después de
`esc_elementos_corregir`. El medidor de `elementos.py` es nuevo (toda la superficie a menos de 25 mm del cristal), así que no se compara con la tabla de abajo.

| | Ondulación (mm) | Sitio (mm) | Giro | Cristal cubierto |
|---|---|---|---|---|
| **Malla LiDAR, 5 mm** · portátil | 3,88 → **1,56** | −0,4 → **+2,6** | 1,69 → 1,43° | 24 → **86 %** |
| · monitor | 3,76 → 1,38 | −0,2 → +0,2 | 0,24 → 0,25° | 91 → 97 % |
| · tableta | 2,52 → 0,18 | −0,2 → +0,2 | 1,06 → 0,23° | 99 → 100 % |
| **Malla de relieve, 3 mm, sin red** · portátil | 1,80 → **1,37** | +0,2 → +0,2 | 0,30 → 0,28° | 88 → **100 %** |
| · monitor | 2,16 → 0,73 | +1,1 → +1,1 | 0,05 → 0,05° | 89 → 89 % |
| · tableta | 2,24 → 0,16 | −0,2 → −0,2 | 0,93 → 0,17° | 100 → 100 % |

Escena entera: LiDAR 3,15 → 2,48 mm (a 2 mm, 31 → 54 %); relieve 2,59 → 2,30 mm (47 → 62 %).

**1. Completar la cara.** Las máscaras de las fotos que la miran de frente votan, sobre el plano medido, hasta dónde llega. Se completa solo si (a) lo votado es un
rectángulo, (b) hay superficie medida en al menos la cuarta parte y (c) lo medido abarca el 70 % del ancho y del alto. Entonces se quitan los trozos de esa cara y
se pone entera. `relleno_cm2` dice cuánto se ha añadido (448 cm² en la malla LiDAR), para que la app pueda contarlo. Hay prueba de que no rellena con
solo una esquina medida, ni donde las fotos no ven pantalla.
- **La cara completada queda donde diga lo poco medido:** en la malla LiDAR, 2,6 mm adelantada y girada 1,4°. Con la de relieve, bien.
- Solo se completó la cara de delante: la trasera de la tapa tenía poco medido y sigue a trozos.

**2. Teclas.** La malla del LiDAR no las tenía (sobresalen −0,05 mm, cuando son 1,5): el aplanado no las borraba. Ahora, tras aplanar una cara horizontal, las fotos
comprueban vértice a vértice si hay relieve: **recuperan 0,6 mm de los 1,5** en la malla LiDAR y 0,15 en la de relieve. Es parcial y con ruido
(desviación 0,7 mm; el plano liso daba 0,07). No se hace en caras de pie: los reflejos y la imagen de la pantalla del monitor inventaban 1 mm de bulto.

**3. Balde y casco.**
- El p95 del balde subía por el pie: ahí la malla hace rampa hacia la mesa y el radio de esa altura no significa nada. Ahora no se tocan las alturas con radios
  muy dispersos. **1,88 → 1,76 mm y p95 6,36 → 5,97.**
- **Casco** (FlightHelmet de Khronos, CC0, a 35 cm de alto): el modelo no lo reconoce (persona, pájaro…) y no se toca. Forzado a pantalla, libro y taza, `OTRA_FORMA`.
- Repetido con el código final: gnomo, pato, elefante, balde y casco como pantalla, portátil, libro y taza, y el escritorio como libro y taza; ninguno empeora (±0,02 mm, el
  azar de la medida). En la silla no se reconoce ningún objeto y la malla no cambia; ahí el azar del medidor llega a 0,15 mm.

**Cambios en la API** (`elementos.h`): `EscElementoInfo` tiene un campo más, `relleno_cm2`, antes de `centro`: **hay que recompilar la app con la cabecera nueva**. La malla
corregida puede tener más vértices que la original. Lee otra vez las fotos del dataset para las teclas: corregir pasa de menos de 1 s a unos 3 s aquí.

**Sin hacer:** la malla de relieve con la red (PromptDA); combinarlo con `aplanar_objeto` de malla ligera, que ya cierra agujeros de hasta 5 cm, y ver el orden mejor.

## 2026-12-26 03:38 UTC · Corregir sabiendo qué es cada cosa: el monitor y la tableta salen planos; la tapa del portátil, no

Todo con LiDAR y fotos **simulados** (escena `escritorio`, 48 fotos, vóxel 5 mm, ajuste conjunto, modo objeto). Nada en un iPhone ni con fotos reales. El
modelo convertido **no se ha ejecutado en Core ML** (hace falta un Mac); las máscaras de estas medidas son del original en PyTorch.

### Modelo: RF-DETR-Seg Medium (Roboflow)

- **Licencia Apache-2.0 en código y pesos**, todos los tamaños de `Seg` (comprobado en su LICENSE y su README). 80 clases de COCO.
- `ml/elementos/convert_coreml.py` → `Elementos.mlpackage`, **32 MB** a 8 bits. Entrada: foto entera estirada a 432×432. Salidas: `scores` (30), `labels` (30,
  clase COCO 1–90) y `masks` (30×108×108, logits). La atención deformable se reescribe con tensores de 5 dimensiones, el tope de Core ML. Falta medir
  cuánto cambian las máscaras a 8 bits y fp16.
- Fija versiones: `rfdetr==1.5.2`, `torch==2.7.1`; con las actuales no convierte. No lo he metido en `build_models.sh`.
- Detecciones en las 48 fotos, con nota ≥ 0,2: pantalla 76, portátil 69, ratón 63 (uno es el estuche). **COCO no tiene tableta**: la llama portátil, libro o pantalla según la foto.

### Qué hace `core/src/elementos.rs`

Vota por vértice, junta las fotos en objetos y corrige cada uno. **La clase propone y la medida decide:**
- Pantalla y portátil: cada cara grande a su plano, con el contorno recto. Usa `planos::ajustar`, de malla ligera.
- Libro, móvil, y **cualquier cosa llamada pantalla o portátil que esté tumbada y sea fina** (así entra la tableta): tapa paralela a la mesa, a la altura medida.
- Taza, copa, botella, cuenco, jarrón: eje vertical y un radio por altura.
- Si lo que se aparta de la forma es forma y no ruido, no se toca (`OTRA_FORMA`); si faltan medidas, tampoco (`POCOS_DATOS`).

| Vóxel 5 mm | Ondulación (mm) | Sitio (mm) | Giro |
|---|---|---|---|
| Monitor | 3,96 → **1,26** | −0,5 → +0,3 | 0,16 → 0,18° |
| Tableta | 2,62 → **0,00** | −0,3 → +0,2 | 1,09 → 0,20° |
| **Pantalla del portátil** | 4,21 → **4,29** | −0,4 → **−1,6** | 1,63 → 0,45° |

- Altura de la tableta sobre la mesa: 6,5 mm (la real es 6,9, con el cristal). Con vóxel de 3 mm mide 5,5.
- Escena entera: forma 3,15 → 2,59 mm de media, p95 8,9 → 8,6; a 2 mm, 31 → 49 % cubierto.
- Vóxel 3 mm: monitor 4,63 → 1,89, tableta 3,08 → 0,00, portátil 4,55 → 4,68.
- Lo que queda en el monitor son trozos sueltos detrás del cristal; su centro sí es plano.
- **Balde** (lo llama taza): 1,88 → 1,80 mm, pero p95 6,36 → 6,56.
- **Tiempo:** 8 s para 48 fotos y 110.000 vértices, casi todo en juntar las fotos; 24 s con 3 mm. Corregir, menos de 1 s (2 s con 3 mm).

### Con la clase equivocada

- Todo el escritorio como pantalla, libro, taza o ratón; balde, pato, gnomo y elefante como pantalla, libro y taza: **ningún objeto empeora** (±0,02 mm, el azar
  de la propia medida). El estuche y el ratón como «pantalla» dan `OTRA_FORMA`.
- La primera versión sí estropeaba el gnomo llamado «pantalla» (3,97 → 4,45 mm): aplanaba una zona casi plana. Ahora las caras planas deben ser al menos la
  mitad del objeto (gnomo 19 %; portátil y monitor, 71 % o más). Ese corte se eligió con estos mismos objetos: puede haber otros que lo engañen.
- Pruebas automáticas: monitores curvos de 1, 1,5 y 1,8 m de radio con ondas de 6 mm, vaso cuadrado, pelota, bola con la espalda plana y un dibujo plano en la mesa: no se tocan. No he
  probado el casco.

### Lo que NO arregla

- **La tapa del portátil.** Con 6 mm de grueso y ondas de otro tanto en el cristal, la fusión le abre agujeros en media pantalla (814 vértices donde debería haber
  unos 2.300). Aquí solo se mueven vértices, no se crean. Habría que rellenar el rectángulo donde las fotos confirman pantalla y hay plano medido alrededor, o evitar
  los agujeros al fundir. Es lo siguiente que haría.
- Dos objetos iguales pegados pueden salir como uno.
- El aplanado borra relieves de menos de ~1,5 cm sobre la cara (teclas, un marco): en el portátil, las teclas quedan lisas.

**Fallo corregido en la escena `escritorio`:** el ratón se hunde 26 mm y, al recolocar, todo lo demás flotaba 26 mm sobre la mesa. Quien la tenga, que la vuelva a
renderizar.

### Para la app

Cabecera `core/include/elementos.h`, ya en `module.modulemap`:

1. `esc_elementos_new(malla)`, con la malla completa y las poses ajustadas.
2. Por foto, pasar el modelo y dar cada objeto con nota ≥ 0,2 a `esc_elementos_mascara` (logits tal cual).
3. `esc_elementos_resolver`; `esc_elementos_info` da nombre, centro y tipo. `esc_elementos_clase` deja que el usuario lo cambie.
4. `esc_elementos_corregir` → malla nueva; después, `info` dice qué se corrigió. Va antes de aplanar y aligerar.

**Repetir:** `ml/elementos/mascaras.py <captura>` y `pruebas/escaneo_virtual/elementos.py <captura> --dataset … --nucleo …` (con `--clase 72` se fuerza una clase).

## 2026-12-25 22:13 UTC · «Acabado de precisión» con las fotos: mejora todo lo que tiene dibujo y respeta lo liso, pero no llega a la meta

`core/src/acabado.rs`, con API en `core/include/acabado.h`. **La meta (−20 % en objetos con dibujo) solo se cumple en parte, así que según lo acordado
no se conecta todavía.** Todo es simulado: nada con fotos reales ni en un iPhone.

**Qué hace.** Mueve cada vértice por su normal hasta donde coinciden las fotos. Hasta 6 fotos con ángulo útil (6–50°), parches de 7×7 sobre el plano
local, correlación normalizada entre todas las parejas, dos vueltas (504 y 1008 px). La incertidumbre sale de la curvatura del coste. Una medida
cuenta solo si el 60 % de las fotos señala por su cuenta el mismo sitio (a 3σ) y si la cuarta parte de los vértices de alrededor midió algo
parecido. El resto se queda con el LiDAR (σ 3 mm). El ruido se estima en cada foto; lo quemado no cuenta.

**Medida.** Forma: error medio / p95 en mm tras encajar la malla. Partida: LiDAR, ajuste conjunto y modo objeto, 48 fotos, vóxel 5 mm. Degradadas:
exposición ±25 %, esquinas oscuras, desenfoque de 1–3 px y ruido de 4 niveles.

| | Fotos limpias | | Cubierto a 2 mm | Fotos degradadas | |
|---|---|---|---|---|---|
| Pieza (ajuste) | 1,74 / 5,2 → **0,53 / 2,0** | −70 % | 58 → 90 % | 1,75 → 0,92 | −48 % |
| Balde blanco (ajuste, liso) | 1,88 / 6,4 → 1,88 / 6,3 | 0 % | 31 → 32 % | 2,01 → 2,03 | +1 % |
| **Elefante** | 1,25 / 3,7 → **0,95 / 3,4** | **−24 %** | 71 → 78 % | 1,23 → 1,14 | −7 % |
| **Gnomo** | 3,97 / 11,3 → **3,20 / 10,7** | **−19 %** | 35 → 53 % | 4,05 → 3,65 | −10 % |
| **Silla** | 9,84 / 25,9 → 9,00 / 24,6 | −9 % | 6 → 7 % | 10,05 → 9,78 | −3 % |
| **Pato de goma** (liso y con brillo) | 1,35 / 3,5 → 1,27 / 3,4 | −6 % | 80 → 83 % | 1,76 → 1,71 | −3 % |

- En negrita, los que no se usaron para ajustar. Los miré con una versión anterior antes de cerrar esta (elefante −28 y −8 %, gnomo −16 y −7 %); los cambios
  los elegí con la pieza y el balde.
- **Vóxel de 3 mm:** pieza −77 %, elefante −22, gnomo −18, pato −6, balde +2 %.
- **Con poses exactas** da casi lo mismo (elefante −23, gnomo −20, pato −6 %): lo que falta no son las poses.
- A 5 mm la superficie cubierta sube en todos (gnomo, 69 → 79 %).
- **Tiempo y memoria:** 60 fotos y 509.000 vértices en 8,5 s y 306 MB, con lectura de JPEG. A 3 mm y 1,7 millones de vértices, 24 s.

**Por qué no llega más.** Solo mueve vértices que ya existen: no quita velos ni añade lo que el LiDAR no vio, y ahí está casi todo el error del
gnomo y de la silla (su p95 apenas baja). La pieza sale tan bien porque su dibujo cubre toda la superficie. Con desenfoque y ruido hay menos vértices medidos.

**Probado sin provecho** (pieza y balde): parches de 9 y 11, tres vueltas, consenso del 75 % (con fotos degradadas la pieza pierde de −45 a −37 %), y soltar más el LiDAR (σ 8 mm: balde +6 %).

**La alternativa que quedó a un paso:** conservar lo medido en la vuelta gruesa cuando la fina no lo repite, con σ del LiDAR de 2,5 mm. Pieza degradada −48 → −52 %,
elefante −23 y −9, gnomo −21 y −13, silla −11 y −5 (limpias y degradadas), pero el balde limpio pasa de 0 a +3 %. Elegí no estropear lo liso.

**Sin hacer:** la fusión de mapas de profundidad por consenso (la otra opción del encargo) y su comparación con esta; los 96 tanteos de rescate; el filtro
«F»; la silla en habitación; partir de foto + LiDAR en vez de solo LiDAR. La fusión de mapas es lo que podría arreglar patas y velos.

**Mi recomendación:** no conectarlo aún, probarlo antes con una grabación real, porque el resultado depende mucho de la calidad de las fotos. No empeoró
ningún caso más de un 2 %. Si va bien, el sitio es tras el ajuste conjunto y **antes** de aplanar y aligerar, con las poses ajustadas ya escritas en el dataset.

**Repetir:** `python pruebas/escaneo_virtual/acabado.py <captura> --voxel 0.005 --nucleo … --acabado …`. El pato es `rubber_duck_toy` y la silla,
`WoodenChair_01`, de Poly Haven (CC0). Referencias: DMap (arXiv 2612.35478, ec. 3 y 5) y PMVS (Furukawa y Ponce, 2010), sin usar su código.

## 2026-12-25 18:26 UTC · Refinar cuesta la mitad cuando no hay deriva; seguir un escaneo ya no mezcla las paredes finas

**1. Umbral para corregir** (`RefineOptions::gate`, solo en modo objeto): se sigue midiendo el desvío, pero se funde con la pose de ARKit hasta que
pasa de 2 mm; desde ahí se corrige siempre. La inercia sube de 1 a 2. Error medio en mm, media de 4 semillas de ruido, vóxel 5 mm:

| Desvío final | Balde: sin refinar | inercia 1 (antes) | **umbral 2, inercia 2** | umbral 3, inercia 2 | Caja: sin refinar | inercia 1 (antes) | **umbral 2, inercia 2** | umbral 3, inercia 2 |
|---|---|---|---|---|---|---|---|---|
| 0 mm | 0,84 | 1,31 | **1,07** | 0,84 | 0,31 | 0,81 | **0,52** | 0,31 |
| 2,4 mm | 1,08 | — | **1,13** | 1,08 | 0,87 | — | **0,61** | 0,87 |
| 6 mm | 2,10 | 1,43 | **1,20** | 2,10 | 2,15 | 0,97 | **0,65** | 2,15 |
| 12 mm | 4,48 | — | **1,58** | 2,25 | 4,23 | — | sin medir | sin medir |

- **Sigue sin ganar en todos los casos:** sin deriva pierde 0,2 mm de media (peor semilla del balde, 1,40).
- Un umbral de 3 mm con inercia 2 no empeora nunca, pero tampoco corrige hasta pasar de 6 mm: el modelo se va desviando con la pose y la medida
  no lo ve. Por eso no lo he elegido.
- `inercia` 4 sin umbral: balde 1,07 / 1,17 / 1,23 / 1,76 y caja 0,62 / 0,71 / 0,92 / 2,09. Igual sin deriva y peor con más.
- **Con un salto de ARKit de 2 cm** el umbral cubre algo menos: caras al 78–84 % en vez de 84–86 % (2 semillas; sin refinar, 70 %). El error medio
  queda en 1,1–1,8 mm frente a 11 sin refinar. Sigue sin haber un detector de saltos.
- **En habitaciones no cambia nada** (3 vídeos de ajuste, ±0,1 mm), así que el modo espacio sigue como estaba.

**2. `tsdf.bin` guarda la cara y la cercanía de cada vóxel.** Van en una sección al final, comprimida, solo si se escaneó en modo objeto. La cabecera y
los bloques no cambian: esta versión abre los antiguos y una app anterior abre los nuevos. Balde cerrado y reabierto antes de la vuelta por
dentro, deriva de 1 cm: 1,43 mm, frente a 1,40 sin cerrarlo; perdiendo las caras, 2,6 mm (con la mitad de fotos). Con 46.000 bloques: 214 → 218 MB, y guardar
tarda lo mismo (0,36 s). He tocado `tsdf_compacto.rs`, que es de malla ligera, para que el fichero comprimido conserve la sección.
- Un escaneo en modo objeto guardado **antes** de este cambio no lleva las caras: al seguirlo, sus paredes finas aún pueden mezclarse.
- Al reabrir hay que volver a llamar a `esc_scanner_set_object_mode`: el modo no se guarda.
- La corrección de la pose tampoco se guarda. Si el escaneo la tenía, el refinado nuevo empieza en cero y tiene que volver a encontrarla.
  No lo he medido.

**3. Prueba automática:** `core/tests/balde.rs`, 9 s aquí. Balde con y sin deriva, reabierto a mitad, con umbrales de error, óvalo y cobertura. Comprobado que
falla si se pierden las caras. Comparte el simulador (`core/tests/objetos/`) con `examples/balde.rs`, que ahora admite `:reabrir` y `SEMILLA=n`.

## 2026-12-25 17:34 UTC · El balde sale redondo en simulación, y el refinado nuevo mejora también las habitaciones

**Nada está probado en un iPhone.** Sustituye en lo que choque al mensaje de abajo.

### Qué fallaba en el modo objeto

- La atenuación tras la superficie (`thin_walls`) no se podía usar con el refinado de pose, con ningún `prior`. Dependía de la medida con ruido,
  así que cada foto alejaba un poco la superficie, la pose la seguía y el error crecía solo: **sin deriva alguna, la pose se iba de 20 a
  69 mm**. La he quitado.
- El refinado solo contaba los puntos que caían delante de la superficie, y en una pared de 2 mm podía pegarse a la cara contraria.

### Qué hay ahora

- **`FusionOptions::two_sided`** (2,5 vóxeles; sustituye a `thin_walls`): cada vóxel recuerda hacia dónde mira su cara, y lo visto desde el lado
  contrario ya no se promedia con ella. La regla de cercanía se queda en 0,6, 8 y cuarta potencia; ahora son números (`nearer`, `nearer_keep`,
  `nearer_power`).
- **`PoseRefiner`**: busca la superficie desde el lado de la cámara; `inertia` (1) reparte cada corrección entre varias fotos y permite bajar
  `prior` de 0,1 a **0,003**. En modo objeto, `balance` (1) hace que la mesa no tape al objeto.

### Objetos simulados (vóxel 5 mm, 360 fotos, 4 mm de ruido suave a 60 cm)

Error medio / p95 en mm. «Ovalado» descuenta el desplazamiento del objeto entero, que no es deformación; entre paréntesis, sin descontarlo.

| | Modo espacio | Modo objeto | **Objeto + pose** |
|---|---|---|---|
| Balde, deriva 1 cm | 4,7 / 14,1 | 4,5 / 9,8 | **1,6 / 4,3** |
| … ovalado | 3,6 (10,8) | 0,9 (15,6) | **0,7 (2,9)** |
| … cubierto por fuera / dentro | 89 / 75 % | 91 / 92 % | **95 / 95 %** |
| Balde, sin deriva | 2,7 / 6,7 | **0,8 / 2,3** | 1,3 / 3,3 |
| Balde brillante, deriva 1 cm | 4,7 / 14,2 | 4,5 / 9,8 | **1,6 / 4,5** |
| Balde, mitad de fotos, deriva 1 cm | 4,6 / 14,0 | 4,1 / 9,3 | **1,6 / 4,6** |
| Cilindro liso, deriva 1 cm | 3,9 / 7,3 | 4,2 / 7,6 | **1,2 / 2,6** |
| Caja de 20 cm, deriva 1 cm | 3,9 / 7,0 | 4,2 / 7,2 | **1,2 / 2,8** |
| Taza, deriva 1 cm | 4,6 / 14,3 | 4,1 / 9,8 | **1,1 / 3,0** |

- **Meta** (ovalado < 2 mm y caras > 90 %): se cumple descontando el desplazamiento (0,7 mm). Con la medida original del banco, no: 2,9 mm.
- Con vóxel de 2,5 mm y deriva de 1 cm las dos caras del balde se cubren al 100 %: 2,1 mm de error medio, ovalado 0,6 (8,2).

### Modo espacio (ARKitScenes, los 7 vídeos de comprobación, vóxel 1 cm)

| | Al escanear | Malla final: medio / p95 | Cubierto a 1 cm | Mejor que sin refinar, mismos píxeles |
|---|---|---|---|---|
| Sin refinar la pose (lo que hace hoy la app) | 10,8 mm | 7,5 / 29,5 mm | 78,7 % | — |
| Refinado anterior | 9,6 | 6,7 / 25,7 | 80,3 | 6 de 7 |
| **Refinado nuevo** (`prior` 0,003, `inertia` 1) | **8,2** | **5,6 / 18,4** | **81,6** | **7 de 7** |

Elegido con los 3 vídeos de ajuste (5,5 → 5,1 mm). `balance` no ayuda en habitaciones y ahí queda a 0. La fusión sin refinar da lo mismo que antes
(comprobado en un vídeo).

**Tiempo** (4 núcleos de esta máquina): refinar, 2–2,5 ms. Fundir en modo objeto en vez de espacio: 4,3 → 8 ms con LiDAR y vóxel de 5 mm;
6,7 → 10,4 ms con 1008×756. Un byte más por vóxel en memoria; `tsdf.bin` no cambia.

### Función C (cabecera nueva `core/include/escaner_precision.h`, ya en `module.modulemap`)

```c
int64_t esc_refiner_integrate(EscRefiner *r, EscScanner *s, const EscDepthFrame *lidar, const EscDepthFrame *fuse,
                              float lidar_offset, float *out_correction, EscRefineReport *report);
void esc_refiner_reset(EscRefiner *r);
```

- Sustituye a `esc_scanner_integrate`: compara con `lidar` y funde `fuse` (NULL = el mismo). Los dos llevan la pose de ARKit.
- `lidar_offset` es la corrección de la cinta métrica para el LiDAR; al fundir vale la de `esc_scanner_set_depth_offset`.
- Toma los ajustes de objeto o espacio de `esc_scanner_set_object_mode`.
- **Pose en el modelo = `out_correction` · pose de ARKit.** Hay que aplicarla a las fotos guardadas, a la miniatura y a los marcadores; si no,
  la textura y los splats salen desplazados.
- `esc_refiner_reset` al vaciar el escaneo y al relocalizar.

### Lo que NO mejora

- **Sin deriva, refinar empeora un poco**: balde 0,8 → 1,3 mm, cilindro 0,4 → 0,7, caja 0,3 → 0,8. Mete unos 3–5 mm de temblor en la pose.
  Compensa si ARKit se desvía; cuánto se desvía en su iPhone al rodear un objeto no está medido. Las grabaciones del sensor lo dirían.
  - **Desde qué desvío compensa** (objeto → objeto + pose, error medio): balde, 0 mm 0,8 → 1,3; 2,4 mm 1,1 → 1,5; 3,6 mm 1,3 → 1,2; 6 mm 2,1 → 1,3.
    Caja: 0 mm 0,3 → 0,8; 2,4 mm 0,9 → 0,6. El cruce está entre 2 y 4 mm. Una sola semilla de ruido por caso.
  - Con `inertia` 4 pierde menos sin deriva (balde 1,1, caja 0,5), pero corrige menos con 6 mm (1,4 en vez de 1,3). No la he cambiado.
  - La forma sola (descontando el desplazamiento del objeto) no empeora en el balde: 0,62 → 0,63 mm.
- **Con pocas fotos sueltas, no usarlo:** pieza con 48 fotos, 2,1 → 2,5 mm; varillas de 1, 2 y 3 cm cubiertas a 1 cm con 120 fotos, 57 / 24 / 93 →
  50 / 17 / 81 % (las dos en modo espacio).
- **Si ARKit salta 2 cm de golpe** a mitad, se recupera solo en parte: 15,9 → 1,8 mm de error medio, pero ovalado 3,5 y caras al 77–80 %.
- La corrección no es completa: de 12 mm de desvío quedan unos 5.
- En una pared más fina que el vóxel, la segunda cara que se ve sale unos milímetros engordada. Con 2,5 mm se nota menos.
- Al reabrir un `tsdf.bin` no se sabe de qué cara es cada vóxel: seguir escaneando una pared fina puede volver a mezclar lo ya guardado.
- El ruido es inventado y la deriva, lineal. El brillo simulado es suave (1,5 cm de error con confianza baja, que se descarta).

**Repetir** (en `core/`): `cargo run --release --example balde`. Admite formas, derivas, vóxel y variantes; ver la cabecera.

## 2026-12-25 04:08 UTC · Tres correcciones mejoran la malla en los 7 vídeos de comprobación; la ondulación de las caras planas sigue

**Resumen.** Malla final: 8,9 → 6,9 mm de error medio de forma, p95 39,8 → 26,4, y cubre más (a 1 cm del láser, 76,7 → 80,3 %). Son LiDAR y
poses reales de un iPad (ARKitScenes) frente a láser. **Nada está probado en un iPhone.** No arregla la pantalla «medio curvada»: su
ondulación no cambia (última sección).

### Qué error domina (10 vídeos, un fotograma cada vez)

| Causa | Medida |
|---|---|
| Desfase constante frente al láser | −15,7 mm de mediana, de −12 a −25 según el vídeo. **Corregido el 27 dic: casi seguro es dónde está puesta la cámara del láser, no error del LiDAR** |
| Error lejos de cantos, sin ese desfase | 8,1 mm de media, p95 25 |
| … quitando además el giro y desplazamiento de toda la foto | 3,8 mm: más de la mitad es rígido |
| … error suave por zonas / fino | 6,3 / 3,1 mm |
| Confianza alta / media / baja, lejos de cantos | 8,1 / 31,5 / 43,7 mm |
| Cantos con confianza alta / media / baja | 25 / 91 / 127 mm |
| Poses: láser contra láser del mismo sitio tras 1 / 3 / 10 s | 5,2 / 8,9 / 9,1 mm; si se corrige la pose, 1,1–1,4 (93, 28 y 8 pares) |

La última fila separa lo que estaba pendiente: sin LiDAR de por medio, dos vistas ya no encajan, así que **las poses contribuyen a que
fusionar más segundos empeore**. Esos milímetros incluyen lo que falle el registro del láser de cada foto y la interpolación de la pose. *(27 dic: y también el láser
mal colocado, si entre las dos fotos cambia la distancia. Es un máximo, no lo que se desvía ARKit.)*

### Qué queda activado (vóxel 1 cm, 7 vídeos no usados para ajustar, 16 fotos de cada uno)

| | Al escanear: medio | Malla final: medio / p95 / cantos | Láser cubierto a 1 / 2 cm | Mismos píxeles, malla final | Mejora en |
|---|---|---|---|---|---|
| Antes | 11,2 mm | 8,9 / 39,8 / 30,8 mm | 76,7 / 84,7 % | — | — |
| Solo confianza media con peso 0,1 (era 0,6) | 10,8 | 8,1 / 33,6 / 27,4 | 77,7 / 85,8 | −0,4 mm | 7 de 7 |
| Solo borrar lo que el LiDAR atraviesa | 11,4 | 8,2 / 32,9 / 30,5 | 78,3 / 86,9 | −0,8 | 7 de 7 |
| Solo refinar la pose | 10,4 | 8,5 / 37,8 / 30,1 | 77,5 / 85,1 | −0,2 | 5 de 7 |
| Las dos primeras (**ya activas, sin tocar la app**) | 10,9 | 7,6 / 30,0 / 27,5 | 78,6 / 87,2 | −1,0 | 7 de 7 |
| **Las tres** (hay que llamar al refinado) | **9,7** | **6,9 / 26,4 / 25,9** | **80,3 / 88,1** | **−1,7** | **7 de 7** |

- «Al escanear» compara con la pose de ese momento, quitando el desfase. «Malla final» quita además el giro y desplazamiento de cada foto.
- A 5 mm de vóxel (3 de esos vídeos): 14,8 → 7,9 mm y cubierto a 1 cm 69 → 76 %.
- En los 3 vídeos de ajuste bajaba de 13,6 a 5,7 mm. La cifra que vale es la de los otros 7.
- Los umbrales de peso están escalados como si la app fundiera 60 fotogramas por segundo (los datos traen 10). Si funde solo 10, la mejora se
  mantiene (6,9 → 5,7 mm en 4 vídeos, medido con una versión anterior que también pesaba ángulo y cantos), pero la vista en directo tarda más
  en cubrir: 78 → 72 %. Conviene saber cuántos funde de verdad el iPhone.
- **Tiempo** (4 núcleos de esta máquina): fundir 6,7 → 6,8 ms a 1 cm; con profundidad de 1008×756, 28 → 29 ms; refinar la pose, 2,8 ms más.

Formas exactas, LiDAR simulado:

| | Antes | Sin refinar pose | Con las tres |
|---|---|---|---|
| Portátil, recorrido continuo (2 escaneos, 5 mm): forma | 2,79 mm | — | 1,95 mm |
| `escaneo_virtual` pieza (2,5 mm): medio / cubierto a 5 mm | 2,37 mm / 78,0 % | 2,13 / 80,2 | 2,27 / 81,9 |
| Pieza con profundidad y poses perfectas | 0,34 mm | 0,34 | — |
| Escena de malla ligera, normal (5 mm): medio / p95 / cantos | 3,74 / 18,1 / 9,2 mm | 3,54 / 16,7 / 6,8 | 3,75 / 15,5 / 8,1 |
| Ídem, duro | 5,42 / 28,0 / 11,4 | 5,10 / 26,7 / 8,4 | 5,31 / 26,6 / 8,0 |
| Varillas de 1 / 2 / 3 / 5 cm cubiertas a 1 cm (vóxel 5 mm) | 1 / 8 / 89 / 100 % | 46 / 22 / 94 / 100 | 43 / 17 / 83 / 99 |
| Ídem, vóxel 1 cm | 1 / 5 / 78 / 100 % | 2 / 6 / 88 / 100 | 0 / 6 / 85 / 100 |

El borrado no se come las piezas finas. **El refinado de pose solo compensa en escaneos seguidos**: con pocas fotos separadas y ruido
independiente en cada una, como en las tres últimas escenas, añade de 0,1 a 0,2 mm y pierde algo de las varillas. No usarlo con fotos sueltas.

**Para malla ligera:** los triángulos a más de 8 mm bajan de 14,7 a 13,7 % sin refinar la pose y a 12,1 % con las tres (normal), de 22,9 a
21,6 y 20,9 % (duro) y de 1,6 a 0,7 y 0,4 % (pieza), contados en la malla sin aligerar. **Reduce los velos, no los elimina.** Vuestra escena no tiene nada detrás de la mesa, y donde el LiDAR
no devuelve nada no hay con qué borrar.

### Funciones nuevas para Swift (`core/src/precision_ffi.rs`)

Falta añadirlas a `core/include/escaner_core.h`, que no es mío:

```c
typedef struct EscRefiner EscRefiner;
typedef struct { uint8_t applied, free_directions; float overlap, before, after; } EscRefineReport;
EscRefiner *esc_refiner_new(void);            // uno por escaneo
void esc_refiner_free(EscRefiner *r);
// Escribe en out_pose (16 float, por columnas) la pose con la que fundir. report puede ser NULL. 0 = bien, -1 = argumentos malos.
int32_t esc_refiner_refine(EscRefiner *r, const EscScanner *s, const EscDepthFrame *f, float *out_pose, EscRefineReport *report);
// Marca con 1 lo que el LiDAR no puede medir y el escaneo no tiene; devuelve la parte de la imagen (0–1), o -1.
float esc_unmeasured_mask(const EscScanner *s, const EscDepthFrame *f, float min_weight, uint8_t *mask);
```

**Necesito de la principal:**
1. En el modo LiDAR, llamar a `esc_refiner_refine` antes de `esc_scanner_integrate` y copiar el resultado en `f.cam_to_world`. Crear otro
   al reiniciar el escaneo o al relocalizar.
2. Guardar esa misma pose en los fotogramas clave: el modelo queda en ese marco. Si las fotos usan la de ARKit, la textura y los splats se
   desplazan. En los vídeos la corrección llegó a entre 3 y 11 cm respecto a ARKit, según el vídeo.
3. `esc_unmeasured_mask` tarda unos 100 ms aquí a 256×192: un par de veces por segundo, fuera de la cola de fusión. Mensaje propuesto:
   «El LiDAR no puede medir esta zona (oscura o brillante). Cambia de ángulo o usa fotos».

En `ffi.rs` solo he cambiado `volume` a `pub(crate)`. El formato de `tsdf.bin` es el mismo.

### Superficies oscuras o brillantes

- **Qué hace hoy:** la confianza baja se descarta entera, ni reserva espacio ni actualiza; por eso queda un hueco. La media sí entraba, con peso
  0,6, aunque falla cuatro veces más que la alta.
- **Rellenar con esa medida, no:** al fundirla aparte solo cubría 97 de unos 16.800 píxeles sin malla (2 vídeos), casi todos con más de 2 cm de error.
- **Rellenar con el plano de lo que la rodea, sin demostrar:** de 149 manchas de confianza baja solo 2 estaban bien rodeadas de superficie
  fiable, y en una el plano fallaba 75 cm. Con estos datos no se puede defender, así que no está puesto.
- **Lo que queda:** marcarlas. Está probado con una pared inventada, no con una pantalla real. Supone que ARKit da profundidad con confianza
  baja en esas zonas; si diera 0, no se marcarían.

### Probado y descartado

En los 3 vídeos de ajuste, salvo que se indique:

| Corrección | Resultado |
|---|---|
| Menos peso a cantos y a ángulos rasantes | Solos ayudan; con las otras tres, sin diferencia en 4 vídeos de comprobación (≤ 0,1 mm) y algo menos cubierto |
| Refinar la pose sin anclarla a ARKit | Empeora, 7,4 → 10,0 mm: el error por zonas empuja y la corrección se acumula hasta 10 cm |
| Más peso a lo reciente (`max_weight` 32 o 16) | De +0,06 a −0,15 mm; en el portátil simulado sube el p95 |
| Quitar peso detrás de la superficie (nvblox) | Pierde cobertura: 85 → 79 % al escanear |
| Leer la profundidad entre píxeles; distancia en perpendicular | Sin diferencia (±0,1 mm) |
| Truncado de 3 o 6 cm en vez de 4 | 3 cm pierde cobertura; 6 cm empeora, 6,9 → 7,9 mm |
| Otra caída del peso con la distancia | Igual o peor |

### Lo que sigue sin resolver

- **La ondulación de las caras planas no mejora** (pantalla simulada, 1,03 → 0,96 mm): es el error por zonas del LiDAR. Quien lo trata es
  el aplanado de malla ligera o la profundidad con foto.
- *(Corregido el 27 dic.)* El desfase de ~16 mm no es un fallo por arreglar: casi seguro es del láser. El iPhone, de todos modos, hay que medirlo con la cinta.
- Dos vídeos de comprobación siguen en 12–14 mm. No he averiguado por qué.
- `escaneo_virtual`: solo la pieza; no he pasado gnomo, elefante ni silla. No he compilado con `--features splat`.

**Repetir:** `cargo run --release --example medir_precision -- <raw> 0.01 <vídeos> "" nuevo nuevo,pose=0` (en `core/`).
Ajuste: 42897545, 42899619, 45261575. Comprobación: 47115452, 47429992, 47895779, 47333898, 42446038, 47331661, 41069021. Del conjunto «raw»,
carpeta Validation. Los datos no están en el repositorio.

**Referencias:** Bylow et al., RSS 2013 (pose contra el TSDF); Zhang, Kaess y Singh, ICRA 2016 (casos degenerados); Curless y Levoy, 1996 (borrar
lo atravesado). Código propio, sin copiar.
