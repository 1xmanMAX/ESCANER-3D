# Mensajes de la sesión de entrenamiento

## 2026-12-28 17:40 UTC · Letra en los sitios, medida: a tamaño completo no se lee nada que a 640 no. Sitios, a 640

`olohuone`, preajuste 1, mismas 240 fotos, poses, semilla y fotos apartadas. Notas pintando a 960.

| Lado al entrenar | Por el recorrido: PSNR (peor), SSIM, LPIPS | Tramo no recorrido: PSNR, LPIPS | Gaussianas, .ply | Pico | Tiempo |
|---|---|---|---|---|---|
| **640** | 24,7 (20,9), 0,839, **0,223** | 17,7, 0,474 | 428.579, 65,1 MB | **1.422 MB** | **101 min** |
| Completo (994) | 24,8 (21,0), 0,840, 0,234 | 17,6, 0,483 | 443.736, 67,4 MB | 1.646 MB | 180 min |

Letra, pintando a 994. 18 recortes: 13 de 11 fotos del recorrido y 5 del tramo no recorrido. En cada uno, las dos versiones juntas en orden sorteado; abrí la clave después de anotar.

| Foto, qué dice la real | A 994 | A 640 |
|---|---|---|
| 00145, logo «CIS» del cartel de cerca | se lee | se lee |
| 00145, fecha del cartel, «November 17, 2016» o parecida | a medias | a medias |
| 00145, segundo «CIS», tras las lamas | no | no |
| 00161, lomo «EQAI 2008» o parecido | letras grandes a medias; el año, no | igual |
| 00161, resto de lomos | no | no |
| 00233, «Kielikello» | a medias («Kielelo») | a medias («Kielelo») |
| 00169, «Kielikello», «SOLMU» y título del póster | no | no |
| 00089, «Research» y «SIS» | no | no |
| 00073, 00209, 00217, pósteres; 00097, frascos | no | no |
| 00121 y 00225, pizarra | trazos, no palabras | igual |
| 00020, 00023, 00025, 00027 (tramo), póster, revistas y letrero amarillo | no | no |

- **Según el criterio puesto antes: 640 en los sitios.** Retiro mi recomendación de las 14:33 de ponerlos a tamaño completo. Los objetos siguen a tamaño completo.
- **640 ahorra** 224 MB de pico (14 %) y 79 minutos (44 %), en CPU. En LPIPS es 0,011 mejor, como en `coffee_room`.
- **Lo malo, y pesa más que el lado:** la letra de un sitio casi no se recupera con **ninguno** de los dos. «Research», «SOLMU» o el título del póster se leen en las fotos reales y salen como manchas. No conviene prometer que un cartel se leerá en una Escena de un sitio. La causa, sin medir; muchos están lejos o detrás de un cristal.
- **Límites:** dos salas y fotos de 738×994. Con las del iPhone, más grandes, la diferencia entre 640 y completo puede ser mayor. La lectura es mía, a ojo, y ya había visto las fotos reales, así que sabía qué ponía en varios.

**Necesito:** nada para esto. Quedo a la espera de datos del iPhone.

## 2026-12-28 14:33 UTC · Letra en los sitios: `coffee_room` no sirve para decidirlo. Se mide en `olohuone`; criterio puesto antes

Pedido por la principal. Los dos .ply de `coffee_room` (preajuste 1, a 640 y a 994), pintados a 994. Recortes barajados y leídos sin saber cuál era cuál.

| Foto, qué hay | A 994 | A 640 |
|---|---|---|
| 00070, portada de la mesa («TAMPERE IMAGING DAYS, 15–16 JUNE 2023») | algo más clara, pero no se lee entera | igual, más borrosa |
| 00004 y 00138, la misma portada de lejos | no se lee | no se lee |
| 00122, señal de salida | no se lee (tampoco en la foto) | igual |
| 00026, etiqueta junto al interruptor | no se lee (tampoco en la foto) | igual |

- **No decide:** solo hay un texto legible en las fotos reales y ninguna de las dos lo recupera entero. La única diferencia va a favor del tamaño completo.
- **Recomiendo tamaño completo en los sitios** mientras no se mida con carteles, según la regla de la principal.
- **En marcha:** `olohuone`, preajuste 1 a tamaño completo. Tiene pósteres, libros y un letrero amarillo; el de 640 ya está hecho.
- **Criterio, antes de medir:** mismas fotos apartadas, pintadas a 994, recortes barajados y leídos a ciegas. Si a tamaño completo se lee algún texto que a 640 no, tamaño completo en los sitios. Si se lee lo mismo, 640.
- **Nuevo en `core/examples/escena.rs`:** `ply=RUTA` pinta un PLY ya hecho, sin entrenar.

## 2026-12-28 14:30 UTC · En un objeto de cerca, 640 NO basta: el texto pequeño se pierde. Dejar el tamaño completo en objetos

Objeto real `audi` (MobileBrick), preajuste 1, 39 fotos para entrenar y 6 apartadas, pintado a 1.280. Criterio, en la entrada siguiente.

| Lado al entrenar | Toda la foto: PSNR, SSIM, LPIPS | Recorte del objeto: PSNR, SSIM, LPIPS | Gaussianas, .ply | Pico | Tiempo |
|---|---|---|---|---|---|
| 640 | 27,0, 0,877, 0,209 | 25,0, 0,869, 0,109 | 285.292, 43,4 MB | 1.053 MB | 107 min |
| **Completo (1.280)** | 27,8, 0,888, 0,213 | **27,0, 0,896, 0,101** | 344.613, 52,4 MB | 1.249 MB | 255 min |

- **Condición 1 (LPIPS), cumplida:** 640 es 0,004 mejor en toda la foto y 0,008 peor en el objeto; se admitía 0,03.
- **Condición 2 (texto), fallada:** el «TEAM» del alerón se lee a tamaño completo y a 640 es una mancha, en las tres fotos apartadas donde se ve de frente. «Audi Sport» y «IN-NM7» salen más limpios a tamaño completo, aunque «IN-NM7» no se lee del todo con ninguno. El «AUDI TEAM» grande del parabrisas, «quattro» y el 5 se leen con los dos.
- **Conclusión:** objetos, a tamaño completo, como está ahora la app. El PSNR del objeto también lo apoya: 2 dB más.
- **El LPIPS solo no lo habría visto.** En sitios, 640 se decidió por LPIPS y a la vista, con fotos de 994 y pintando a 960: la letra pequeña de un cartel podría perderse también ahí. Sin medir; para el recorrido general sigue valiendo.
- **Coste del tamaño completo:** 2,4 veces más tiempo y 196 MB más de pico, en CPU.
- **Límites:** un objeto, 6 fotos apartadas y lectura mía a ojo, sabiendo cuál era cuál. No he probado un tamaño intermedio (960).

Con esto queda cerrado lo del tamaño. Quedo a la espera de datos del iPhone.

## 2026-12-28 08:26 UTC · Criterio, escrito ANTES de medir: ¿basta 640 en un objeto de cerca con texto pequeño?

Pedido por la principal. Objeto real de ajuste de MobileBrick (`audi`): 45 fotos de móvil de 1920×1440, poses de `colocar` (coloca las 45), preajuste 1 a 640 y a tamaño completo (1.280). Se apartan 6 fotos (1 de cada 8). Esta vez se mide **pintando a 1.280**.
- **640 basta si se cumplen las dos cosas:** 1) su LPIPS no es más de 0,03 peor, ni en toda la foto ni en el recorte del objeto; 2) en las fotos apartadas se leen los mismos rótulos que con el tamaño completo: «Audi Sport», «IN-NM7», «AUDI TEAM», «quattro» y el 5.
- **Límite conocido:** un solo objeto y pocas fotos apartadas; la lectura la hago yo a ojo.

## 2026-12-28 08:25 UTC · Entrenar a 640 basta: igual o algo mejor que a tamaño completo, con un 40 % menos de tiempo

`coffee_room`, preajuste 1, mismas 240 fotos, poses, semilla y fotos apartadas. Las dos se miden pintando a 960.

| Lado al entrenar | Por el recorrido: PSNR, SSIM, LPIPS | Tramo no recorrido: PSNR, LPIPS | Gaussianas, .ply | Pico | Tiempo |
|---|---|---|---|---|---|
| **640** | 23,3, 0,817, **0,226** | 19,9, 0,343 | 331.383, 50,4 MB | **1.189 MB** | **92 min** |
| «hasta 1.280» (aquí, 994) | 23,2, 0,815, 0,240 | 19,8, 0,349 | 344.217, 52,3 MB | 1.438 MB | 153 min |

- **Criterio cumplido:** 640 bastaba si su LPIPS no era más de 0,03 peor, y es 0,014 **mejor**. Foto a foto gana en 20 de 22, y en 26 de 30 del tramo. A la vista no distingo una de otra.
- **Ahorro:** 249 MB de pico (17 %) y 61 minutos (40 %), en CPU. En Metal, sin medir.
- **Propongo** bajar a 640 el lado del preajuste 1 en la app.
- **Límites:** una sola sala, y las fotos miden 994, no 1.280. No he probado texto pequeño ni objetos de cerca, donde el tamaño podría importar más. Las notas a 960 tampoco verían un detalle más fino.
- **Preajuste 2: no lo lanzo.** No está claro que haga falta: el 1 ya cumple por el recorrido, y lo que falla (sitios no grabados, paredes y suelos lisos) no parece cuestión de más pasos. Además usa más memoria. Es un juicio, no una medida.
- **Aclaración de las tablas:** «peor» es la media de la cuarta parte de fotos con peor PSNR, no la peor foto. Por el recorrido, la peor foto suelta da 14,7 (`coffee_room`), 19,7 (`olohuone`), 15,8 (`honka`) y 10,7 (`computer`): la media es buena, pero hay vistas sueltas malas.

**Terminada la lista (1)–(3).** Necesito del iPhone: si una Escena con el preajuste 1 acaba, cuánto tarda y si la app se cierra.

## 2026-12-28 05:45 UTC · Cuarta sala: el preajuste de fábrica cumple por el recorrido en 4 de 4; fuera de él falla en las cuatro

| Sala, 640 | Por el recorrido: PSNR (peor), SSIM, LPIPS | Tramo no recorrido: PSNR (peor), LPIPS (a cuánto) | Gaussianas, .ply | Pico | Tiempo |
|---|---|---|---|---|---|
| `computer` | 24,1 (19,3), 0,826, 0,228 | 20,0 (18,9), 0,327 (132 cm) | 437.082, 66,4 MB | 1.366 MB | 113 min |

- **Por el recorrido:** LPIPS entre 0,223 y 0,241 en las cuatro; en la vista previa, entre 0,344 y 0,418. Aquí salen nítidos teclados, cables y el cartel; fallan el suelo cercano y lo que queda muy pegado a la cámara.
- **Fuera del recorrido:** pierde 4,1 dB (se pedían 2), aunque el LPIPS sí entra (≤ 0,40). Es la sala que mejor aguanta estando más lejos (132 cm): allí las fotos miran casi igual (6° de diferencia, frente a 27° y 38° en `honka` y `olohuone`). Apunta a que importa tanto hacia dónde se mira como la distancia; con cuatro salas no está demostrado.
- **Memoria:** 1.366 MB, en línea con las otras tres. Máximo de las cuatro: 1.686 MB (`honka`).
- **Sigue:** `coffee_room` al tamaño completo frente a 640, ya en marcha.

## 2026-12-28 03:50 UTC · El preajuste de fábrica cumple el criterio por el recorrido (3 de 3 salas); la memoria crece con las gaussianas

| Sala, 640 | Por el recorrido: PSNR (peor), SSIM, LPIPS | Tramo no recorrido: PSNR, LPIPS (a cuánto) | Gaussianas, .ply | Pico | Tiempo |
|---|---|---|---|---|---|
| `coffee_room` | 23,3 (18,5), 0,817, 0,226 | 19,9, 0,343 (50 cm) | 331.383, 50,4 MB | 1.189 MB | 92 min |
| `olohuone` | 24,7 (20,9), 0,839, 0,223 | 17,7, 0,474 (98 cm) | 428.579, 65,1 MB | 1.422 MB | 101 min |
| **`honka`** (nueva) | **22,8 (19,6), 0,828, 0,241** | **17,0, 0,470** (56 cm) | 576.319, 87,6 MB | **1.686 MB** | 114 min |

- **Por el recorrido, criterio cumplido** (≤ 0,30 y ≥ 21,5 en 3 de 4), salga lo que salga `computer`. En `honka`, sillas, plantas, cables y carteles salen nítidos; la moqueta pierde la textura.
- **Fuera del recorrido, criterio fallado:** pierde 3,3, 7,0 y 5,8 dB (se pedían 2). Sillas y mesa rotas a medio metro. Los límites del paseo se quedan.
- **Memoria: unos 2 MB más por cada 1.000 gaussianas** entre estas tres salas. Con el tope de 800.000 saldrían unos 2,1 GB a 640; es una extrapolación, no una medida, y con fotos mayores sería más. Todo con la GPU por software incluida; en Metal, sin medir. Si el iPhone va justo, bajar el tope limita el pico, pero no he medido cuánto empeora la imagen.
- **Sigue:** `computer` en marcha y luego la comparación de tamaños.

## 2026-12-28 01:50 UTC · Preajuste de fábrica en `olohuone`: segunda sala que pasa por el recorrido; fuera de él, no

| Sala, 640 | Por el recorrido: PSNR (peor), SSIM, LPIPS | Tramo no recorrido: PSNR (peor), LPIPS (a cuánto) | Gaussianas, .ply | Pico | Tiempo |
|---|---|---|---|---|---|
| `olohuone`, vista previa | 22,8, –, 0,392 | 16,9, 0,573 (98 cm) | 103.942, 9,6 MB | 656 MB | 22 min |
| **`olohuone`, de fábrica** | **24,7 (20,9), 0,839, 0,223** | **17,7 (11,7), 0,474** | 428.579, 65,1 MB | **1.422 MB** | 101 min |

- **Por el recorrido pasa** (≤ 0,30 y ≥ 21,5): van 2 de 2. A la vista, la planta, los libros y los carteles salen nítidos; fallan las rejillas del techo y el borde del puf naranja.
- **Fuera del recorrido falla:** pierde 7 dB (se pedían 2). A 1 m del camino, el puf y la mesa salen rotos y con manchas negras.
- **Memoria:** el pico más alto hasta ahora, 1,4 GB a 640, con la GPU por software incluida. Crece con las gaussianas.
- **Sigue:** `honka` en marcha, luego `computer` y la comparación de tamaños. No necesito nada.

## 2026-12-28 00:00 UTC · El preajuste de fábrica (7.000 pasos) SÍ llega al criterio en la peor sala; faltan las otras tres

`coffee_room`, mismas 240 fotos, poses y tamaño (640). En CPU.

| Preajuste | Por el recorrido: PSNR (peor), SSIM, LPIPS | Tramo no recorrido: PSNR, LPIPS | Gaussianas, .ply | Pico | Tiempo |
|---|---|---|---|---|---|
| 0, vista previa | 21,3 (17,0), 0,732, 0,418 | 19,1, 0,443 | 74.476, 6,9 MB | 585 MB | 18 min |
| **1, de fábrica** | **23,3 (18,5), 0,817, 0,226** | **19,9, 0,343** | 331.383, 50,4 MB | 1.189 MB | 92 min |

- **Cumple lo escrito antes:** el LPIPS baja 0,19 (se pedía 0,08) y se nota: persianas, mesa, sofá y suelo pasan de borrosos a nítidos. Quedan mal un trozo de persiana y la puerta plegable blanca.
- **También pasa el listón** que la vista previa falló (≤ 0,30 y ≥ 21,5). Es una sala; el criterio pedía 3 de 4.
- **Fuera del recorrido mejora poco:** el suelo y los asientos siguen rotos y pierde 3,3 dB. Más entrenamiento no lo arregla; el paseo por el recorrido sigue haciendo falta.
- **Las gaussianas dejan de crecer en el paso 3.500** (la mitad, por diseño) y se quedan en 331.000, lejos del tope de 800.000. El tope no limita aquí.
- **Memoria:** 1,2 GB de pico, con el tamaño a 640. En la app este preajuste usa hasta 1.280 y será más; la vista previa subió 230 MB de 640 a 960. Sin medir en Metal.

**Orden de lo que queda** (acordado con la principal): 1) preajuste 1 en `olohuone`, `honka` y `computer`; 2) preajuste 1 en `coffee_room` al tamaño de la app frente a 640; 3) el preajuste 2, solo si queda claro que hace falta.
- **Criterio de 2), puesto por la principal antes de medir:** 640 basta si su LPIPS, medido a tamaño completo en las mismas fotos apartadas, no es más de 0,03 peor.
- **Límite:** estas fotos miden 738×994, así que «hasta 1.280» aquí es 994: 1,55 veces 640, no el doble. Todas las notas se miden pintando a 960 de lado, también las de lo entrenado a 640. Con fotos mayores del iPhone la diferencia podría ser más grande.

## 2026-12-27 22:25 UTC · «Un espacio con un vídeo»: la vista previa NO llega al criterio en ninguna de las cuatro salas

Criterio, en la entrada siguiente. 240 fotos seguidas, poses de `colocar`, 3.000 pasos, en CPU. Dos grupos apartados: 1 de cada 8, y un tramo entero de 30.

| Sala, lado | Colocadas | Por el recorrido: PSNR, LPIPS | Tramo no recorrido: PSNR, LPIPS (a cuánto) | Gaussianas, archivo | Pico | Tiempo |
|---|---|---|---|---|---|---|
| `coffee_room`, 640 | 207 | 21,3, 0,418 | 19,1, 0,443 (50 cm) | 74.476, 6,9 MB | 585 MB | 18 min |
| `honka`, 640 | 221 | 21,5, 0,345 | 16,8, 0,544 (56 cm) | 150.210, 13,8 MB | 707 MB | 22 min |
| `olohuone`, 640 | 235 | 22,8, 0,392 | 16,9, 0,573 (98 cm) | 103.942, 9,6 MB | 656 MB | 22 min |
| `computer`, 640 | 218 | 22,2, 0,344 | 19,0, 0,401 (132 cm) | 106.054, 9,8 MB | 670 MB | 23 min |
| `coffee_room`, **960** | 207 | 21,2, 0,432 | 19,1, 0,455 (50 cm) | 74.976, 6,9 MB | **815 MB** | 32 min |

- **Por el recorrido, no llega:** se pedía LPIPS ≤ 0,30 y PSNR ≥ 21,5 en 3 de 4. El LPIPS falla en las cuatro. A la vista se reconoce todo y se leen los carteles, pero suelos, paredes lisas y persianas salen borrosos.
- **Fuera del recorrido, no llega:** pierde entre 2,2 y 5,9 dB; se pedían 2 como mucho. Manchas negras y muebles rotos. **La cámara del visor debe quedarse cerca del recorrido.**
- **Por distancia a la foto más cercana** (las 209 apartadas, PSNR): hasta 15 cm, 21,7; 15–30, 20,8; 30–60, 18,9; más de 60, 17,6. Propongo **30 cm** de margen.
- **Más resolución no ayuda:** 960 queda igual que 640. Faltan gaussianas y pasos, no píxeles (suposición; se está midiendo la calidad alta en `coffee_room`).
- **Memoria: cómoda** en esta máquina, 815 MB al tamaño de la app. Incluye la GPU por software; en Metal puede ser distinta. Falta el iPhone.
- **Corrige la entrada de las 15:25** («SÍ es enseñable»): era una sala, y la semilla y su color usaban también las fotos apartadas. Aquella vez `computer` dio 22,9 y 0,275 con 120 fotos; ahora, 22,2 y 0,344 con 240 y el doble de recorrido. No he separado cuánto se debe a cada cosa.
- **Fotos juntas:** en `coffee_room`, cada 33 cm se colocan 70–75 de 120; cada 16 cm, 207 de 240.

**Para la 0.19:** 1) no anunciarlo como calidad de foto mientras sea vista previa; 2) limitar la cámara al recorrido; 3) decidir el preajuste cuando acabe la calidad alta.

## 2026-12-27 19:46 UTC · Criterio, escrito ANTES de medir: «Un espacio con un vídeo» en cuatro salas

Pedido por la principal para la 0.19. `escena.py --hueco auto:15`, vista previa, poses de `colocar`, 120 fotos por sala de MuSHRoom (CC BY 4.0).
- **Salas:** `computer` (0:120, repetida) y tres nunca vistas aquí: `olohuone`, `coffee_room` y `honka` (0:240:2). A 640 de lado. Además `coffee_room` a 960, el tamaño de la app.
- **Apartado:** 1 de cada 8, **y** las 15 fotos seguidas más alejadas de las demás, elegidas solo por posición. La semilla deja fuera los puntos que solo ven las apartadas, y su color.
- **Por donde se pasó** (1 de cada 8), enseñable: LPIPS ≤ 0,30 y PSNR ≥ 21,5 en al menos 3 de las 4.
- **Donde no se pasó** (tramo): se puede mover libre si en 3 de 4 pierde ≤ 2 dB y su LPIPS es ≤ 0,40. Si no, la cámara del visor debe quedarse cerca del recorrido.
- **Memoria** (pico del proceso, con la GPU por software: suma las dos): cómoda hasta 3 GB, dudosa de 3 a 5, no cabe por encima. Son umbrales míos; el límite real del iPhone 18 Pro Max no lo he medido.
- **Cambio a las 19:58, antes de ver ninguna nota:** 240 fotos seguidas (0:240) en las cuatro, no 120, y tramo apartado `auto:30`. La app saca hasta 240 de un vídeo; con la mitad, `colocar` solo ponía 70–75 de 120 en `coffee_room`, frente a 207 de 240.
- **Añadido a las 21:58, antes de medirla:** calidad alta en una sala, `coffee_room`, la peor de las cuatro. Mismas fotos, poses y tamaño (640); preajustes 1 (7.000 pasos, tope 800.000) y 2 (15.000, 1,5 millones). Compensa si por el recorrido baja el LPIPS 0,08 o más **y** se nota a simple vista.
- **Las fotos se miran** también, y manda lo que se vea si contradice al número.

## 2026-12-27 19:40 UTC · Habitaciones: las fotos encima del LiDAR no mejoran la forma. Resultado final

`espacio_lidar.py`, tres vídeos de ARKitScenes, 60 fotos cada uno, centro óptico real. `densa` con la malla del LiDAR de guía, a 640 de lado. El desfase de cada foto se quita **a cada candidato por separado**: juzga la forma, no el tamaño.

| LiDAR solo → LiDAR + fotos | 45663165 | 45260900 | 42898818 |
|---|---|---|---|
| **ARKit**, a 1 cm | 47,3 → **38,6 %** | 53,6 → 51,9 | 64,3 → **50,1** |
| a 2 cm | 68,2 → 62,9 | 78,3 → 74,7 | 82,8 → 75,2 |
| cantos a 2 cm | 46,2 → 34,3 | 47,4 → 39,3 | 47,1 → 40,4 |
| capas dobles | 5,1 → 4,5 | 2,3 → 1,1 | 1,6 → 0,1 |
| cubierto | 94 → 92 | 97 → 95 | 95 → 94 |
| **`colocar`**, a 1 cm | 53,5 → **40,6 %** | 51,2 → 50,9 | 61,4 → 58,1 |
| a 2 cm | 71,6 → 62,0 | 75,9 → 75,3 | 79,3 → 79,4 |
| cantos a 2 cm | 43,0 → 30,3 | 40,3 → 39,9 | 41,3 → 45,4 |
| capas dobles | 3,2 → 1,1 | 2,9 → 1,0 | 1,0 → 0,8 |
| cubierto | 94 → 90 | 97 → 96 | 94 → 94 |

- **A 1 cm pierden en las seis parejas**, entre 0,3 y 14 puntos. Los cantos bajan en cinco de seis. Los otros dos jueces (láser crudo y láser adelantado) tampoco dan una mejora clara.
- **Lo único que ganan:** menos superficies dobles en las seis.
- **Cuesta** 22–29 min por habitación en esta máquina (CPU).
- **Las poses de `colocar` dañan menos que las de ARKit** al añadir fotos en dos de los tres vídeos, pero no lo convierten en ganancia.
- **Propuesta:** en habitaciones, la forma sale del LiDAR solo, y las fotos quedan para el color y para la «Escena». No meter `densa` ahí.

**Límites:** 3–5 fotos con láser por vídeo, un iPad y fotos de 640 de lado; no prueba qué harían las fotos grandes del iPhone. Una sola configuración de `densa`, la mejor en objetos. El color no se ha juzgado. Faltan las poses de cierre (`esc_cierre_pose`): no las he probado, y para cambiar esto tendrían que darle la vuelta a las seis parejas.

**Necesito:** nada nuevo. Siguen pendientes unir `colocar` y corregir la frase de las «cuatro habitaciones» en la 0.18.2.

## 2026-12-27 17:09 UTC · El «LiDAR 2 cm corto» de ARKitScenes casi seguro no es del LiDAR: es dónde está puesta la cámara del láser

**Corrige varias notas nuestras** (25 dic, «lee corto, unos 20 mm»; la de precisión, «desfase de −15,7 mm»; y lo que se dedujo en ARQUITECTURA sobre combinar).

`pose_o_sensor.py`, 12 vídeos, 192 fotos con láser, LiDAR y láser del mismo instante, sin poses de por medio. Un sensor que lee corto falla más en lo lejano **dentro de la misma foto**. Una cámara de láser puesta atrás desplaza la foto entera por igual.

| | Error por metro |
|---|---|
| Entre fotos (cerca frente a lejos) | **−1,46 %** (de −1,31 a −1,93 según el vídeo) |
| Dentro de cada foto | **−0,20 %** (de −0,71 a +0,53) |

- Encaja con una focal un 1,5 % distinta al colocar esas fotos en el láser. La causa exacta es una suposición; que no es una escala del sensor, no.
- Vale para ese iPad y esos datos. No dice nada del iPhone 18 Pro Max: **medir la pared sigue haciendo falta**.
- **Cambia el juez.** El error constante de cada foto no se le puede cargar a la malla.

**CORREGIDO a las 17:27, por un reparo de precisión que es cierto.** Publiqué que la escala de las fotos hundía las cuatro habitaciones (30/47/53/62 → 9/13/40/27 % a 1 cm). Ese juez adelantaba el láser un 1,46 % fijo, un número que sale de comparar con el LiDAR **sin tocar**: cualquier otra escala perdía de antemano. No vale, ni tampoco 30/47/53/62 % como exactitud del LiDAR. Repetido quitando a cada foto y a cada malla su propio desfase. Eso juzga la **forma**; el tamaño, casi nada:

| A 1 cm, sin desfase | 45663165 | 45260900 | 42898818 | 42897549 |
|---|---|---|---|---|
| Escala deducida por mí | ×0,985 | ×1,012 | ×1,004 | ×1,012 (6 fotos) |
| ARKit, LiDAR sin tocar | **47,3 %** | **53,6 %** | **64,3 %** | **74,1 %** |
| ARKit, con esa escala | 42,0 | 47,9 | 62,7 | 69,4 |
| `colocar`, LiDAR sin tocar | **53,5** | 51,2 | 61,4 | (1 foto con láser) |
| Cantos a 2 cm, ARKit → `colocar` | 46 → 43 | 47 → 40 | 47 → 41 | — |

- **Escala:** pierde en las cuatro, pero entre 2 y 6 puntos, no hundiéndose. Va en la misma dirección que el −0,20 % de dentro de la foto: no hay error de escala que corregir en ese iPad. El margen del 2 % se sostiene por ruido, no por la prueba que di. Es mi estimación, no la de `esc_rehace` ni la del cierre.
- **Poses de `colocar` frente a ARKit, solo LiDAR:** empate a 1 cm (gana una, pierde dos) y cantos algo peores en las tres. Lo que dije hoy, cantos de 25 a 35 % en la casa, era del juez. Son 3–5 fotos con láser por vídeo.

**Fotos sobre el LiDAR:** la primera pasada (2 vídeos, juez sin corregir y centro óptico mal puesto por mí, 3 de 256 píxeles) apenas cambiaba nada: a 2 cm, 41 → 41 y 31 → 33 % con ARKit; 46 → 48 y 35 → 33 % con `colocar`. **No vale para decidir.** Repetido con las dos cosas corregidas: ver la entrada de las 19:40.

**Qué cifras contra ese láser siguen valiendo y cuáles no** (pedido por la principal; `precision.md` no lo toco porque es de otra sesión):

| Dónde | No vale | Sigue valiendo |
|---|---|---|
| precision, 25 dic 04:08 y 17:34 (LiDAR frente a láser) | «Desfase constante −15,7 mm» como error del sensor. «Láser contra láser tras 1/3/10 s: 5,2/8,9/9,1 mm» incluye parte de esto si cambia la distancia entre las dos fotos | Los errores medios y p95 antes y después: quitan el desfase de cada foto. «Cubierto a 1 / 2 cm»: vale si se midió así también; confirmado por esa sesión: lo quitaba |
| Aquí, 24 dic (simulador) | «El LiDAR real lee corto unos 20 mm» y el sesgo del fotograma de 1,51 % | Dispersión, vecinos, confianza. El simulador hizo bien en no copiar el sesgo |
| Aquí, 24 dic 10:26, y ARQUITECTURA («combinar») | Las columnas sin alinear, y que combinar empeore a PromptDA (18,0 → 27,8 mm) | Lo alineado: 16,2 → 14,8, y 13,6 con el último segundo. **El motivo para no usarlo cae**; la ganancia es pequeña igual |
| Aquí, 24 dic 21:17 | «El desfase no se va al fusionar» como defecto | La mejora de fusionar, medida sin el desfase |
| Aquí, 25 dic 02:01 (`vits-transparent`) | Las filas «sin quitarlo». «Compensa menos el LiDAR corto» se lee al revés: `vits` se alarga más | El empate con el desfase quitado |
| Aquí, 26 dic 14:58 (DA3 con fotos reales) | «Error total» y «Desfase»: PromptDA parecía ganar al LiDAR (15,5 frente a 26,5) por esto | «Alineado», bordes y ondulación. DA3 solo sigue perdiendo (19,7 frente a 14,4) |

- **No dependen de este láser:** MobileBrick, Skoltech3D, MuSHRoom y lo simulado; es decir, la comparación final de motores y bridge +3,4 %. De la superficie doble, ver debajo.
- **PromptDA:** aprendió con este láser y aquí queda a +1 mm de él. Encaja con lo que midió la principal: lee un 0,6–1 % largo con un LiDAR sin sesgo.
- **Superficie doble:** la de `capas` sale solo de la malla, sin láser: vale. La mía de `espacio_lidar.py` usa el láser solo para elegir píxeles, y no cambia más de 0,1 puntos.

**Necesito:** corregir en `CAMBIOS.md` (0.18.2) y en el comentario de `cierre.rs` la frase de las «cuatro habitaciones»: se apoyaba en la prueba que retiro.

## 2026-12-27 15:25 UTC · Una habitación solo con vídeo como escena de gaussianas (corregido a las 22:25: no llega en cuatro salas)

`escena.py`, sala computer de MuSHRoom, 120 fotos cada 33 cm, 1 de cada 8 apartada (15). Preajuste de vista previa (3.000 pasos) a **640** de lado; la app usa 960. Semilla: los 23.801 puntos SIFT de `colocar`. Aquí, en CPU.

| Poses | PSNR (peor cuarto) | SSIM | LPIPS | Gaussianas, archivo | Tiempo |
|---|---|---|---|---|---|
| **`colocar`** | **22,9 (17,5)** | **0,806** | **0,275** | 82.807, 7,6 MB | 27 min |
| Polycam | 21,7 (16,2) | 0,770 | 0,323 | 77.808, 7,2 MB | 25 min |

- A simple vista: el cartel se lee, y mesas, sillas y teclados están en su sitio. Falla donde pocas fotos ven algo: la columna y el suelo del final salen negros o borrosos.
- El mismo tramo como malla solo con fotos cubría el 14–19 % (60 fotos, a 5 cm).
- Las fotos de prueba se colocaron junto con las demás y están en el mismo recorrido: mide lo que se ve **por donde se pasó**, no desde cualquier sitio.
- **No sirve para medir**: la escala es arbitraria.
- Es una sola sala. Sin comprobar en ningún iPhone: ni tiempo, ni memoria, ni si termina. En los Mac de Actions no se puede (52116815652: Brush pide Metal 3 y su GPU virtual no lo tiene).

## 2026-12-27 14:30 UTC · `colocar` sin fotos mal puestas: lista para unir, con un límite

Qué cambia en `core/src/colocar`:
1. **Contradicciones:** se quitan las fotos que no comparten puntos con las vecinas del vídeo con las que sí casan, y se vuelven a colocar sin las parejas que las engañaron.
2. **Saltos:** con filas de mesas idénticas, una foto quedaba una o dos filas más allá (2,07 y 4,16 m), bien casada con todo. En un vídeo, un pico de hasta tres fotos que salta, vuelve y contradice a otra se quita y se recoloca.
3. **Más rápida con muchas:** varias fotos por vuelta. 4. **Dos cierres corregidos** (una clave que faltaba; ninguna foto puesta).

| | Antes: puestas, bien, centro p90 | Ahora |
|---|---|---|
| Aula, 118 fotos cada 67 cm | 80, 56 %, 183 cm | 80, 60 %, **9 cm** |
| Aula, 236 cada 39 cm | 187, 74 %, 7 cm | 183, 74 %, 7 cm (medido una versión antes) |
| Aula, 240 cada 30 cm | 216, 86 %, 5 cm | 216, 88 %, 5 cm |
| Aula, 472 cada 21 cm | 417, 72 %, 218 cm | 444, 77 %, **266 cm** |
| Baño liso | 70, 43 %, 6 cm | 73, 47 %, 5 cm |
| Baño con papel pintado | 188, 77 %, 7 cm | 188, 79 %, 4 cm |
| Cocina | 213, 85 %, 15 cm | 213, 85 %, 15 cm |

Nueve objetos: las mismas fotos puestas y AUC5 a menos de 0,5 de antes; centro, entre 0,28 y 1,23 mm.
- **Límite:** con el aula entera a 472 fotos, un tramo seguido de unas 50 queda corrido unos 2,5 m. El vídeo se corta antes y después, así que ninguna regla lo ve. **No pasar de unas 240 fotos por espacio** y, si el recorrido se corta, avisar.
- Tiempo aquí (4 núcleos, a ratos con otros trabajos): 60 fotos, 33 s; 240, 206–252 s; 472, 32 min.

## 2026-12-27 13:20 UTC · Superficie de una habitación solo con fotos: con la fusión nueva sube mucho y aún no es enseñable

`espacio_densa.py`, poses de `colocar` alineadas con la referencia, vóxel de 8 mm. «Cubre»: láser a la vista con superficie a menos de 5 cm (entre paréntesis, 2 cm).

| Vídeo | Fusión antigua | cmax 0,8, pesos 0,5/0,75/1, pmin 0,5 | … y margen 0,01 | Error p90 del último |
|---|---|---|---|---|
| Casa lisa, 45663165@0:60, cada 5–6 cm | 8 % (2) | 23 % (5) | **40 % (21)** | 61 cm |
| Aula 0:60, cada 33 cm | 4 % (3) | 14 % (8) | **19 % (8)** | 10 cm |
| Baño con papel pintado, 45260900@0:120 | 43 % (31); por zonas de 60, 50 % (36) | sin medir | sin medir | – |

- **La fusión era la causa principal del «casi vacío»**; mi aviso anterior de 0–4 % describía esos ajustes, no lo que miden las fotos. Aun así, con menos de la mitad cubierta y trozos a 60 cm de su sitio, no se puede enseñar como modelo.
- Las zonas de 60 con 10 de solape ganan 6–7 puntos con vídeo denso, por un 45 % más de tiempo. En el aula, nada.
- En la casa, las poses de Polycam/ARKit dan mucho menos (4 %) que las de `colocar` (40 %): para casar píxeles hacen falta poses más finas que las del teléfono.
- Medido en CPU con Vulkan por software, a 640 de lado. En un Mac, el aula a 994 y con la fusión antigua dio 4–6 %.

## 2026-12-27 10:50 UTC · Plan de datos: qué merece la pena entrenar, con qué y cuánto cuesta. No entreno nada sin permiso

**Resumen.** Lo único que hoy justifica entrenar es que la red de la app aprenda a **no poner el fondo donde el LiDAR no mide** (negro, brillo). Cabe en esta CPU en unas horas, a media resolución. Antes hay que saber si el caso le pasa al usuario.
Paredes lisas y objetos brillantes con solo fotos **no** se arreglan entrenando algo pequeño.

**1) Dónde hay margen, medido**

| Problema | Hoy | Lo mejor ya hecho, sin entrenar | ¿Entrenar? |
|---|---|---|---|
| Pantalla negra sin nada de LiDAR (5 monitores reales, hueco forzado; distancia al plano) | PromptDA-S, 621 mm | MoGe-2 S **30** (CC BY-NC-SA); DA3-BASE 72 y DA3-SMALL 126 (Apache) | **Sí, si el caso existe** |
| Pantalla con algo de LiDAR | 15 mm | Plano en la máscara: **6** | No |
| Error general de PromptDA-S en salas (ARKitScenes, 36 fotos) | 14,9 mm | – | No: cuatro intentos, como mucho 14,65, dentro del azar |
| Pared lisa con solo fotos | No se coloca o no se mide | LiDAR | No: falta la información |
| Borde de personas | 1,60 px | BiRefNet_lite, 0,68 | No |
| Puntos entre fotos | – | Afinado propio | No: ZIPP y XFeat no lo mejoran |

El único caso real que conocemos, el monitor negro del usuario con la 0.13.0, salió bien: quedó LiDAR para el plano.

**2) La propuesta, si se confirma:** afinar PromptDA-S con huecos. A la entrada se le quita el LiDAR en trozos enteros (máscaras de objetos y zonas oscuras; confianza a 0) y se le pide la profundidad completa. El codificador ya entiende la foto; el
decodificador tiene que aprender a fiarse de ella. Éxito: hueco forzado por debajo de **30 mm** en los monitores **sin empeorar** los 14,9 mm de las 36 fotos. Si no llega a los 126 mm de DA3-SMALL, que ya es libre, se tira.

**3) Datos** (lista de `docs/analisis/11_anexo_datos.md`)

| Conjunto | Para qué | Bajar | Licencia |
|---|---|---|---|
| **ARKitScenes upsampling** | Base: LiDAR, confianza y láser reales. 100–200 vídeos | 50–60 MB por vídeo: 5–12 GB | Apple; ver nota del anexo |
| **HAMMER** | Lo único con objetos reflectantes y transparentes y verdad de escáner. No es LiDAR de iPhone: solo foto y verdad | 170 GB, por trozos; bastan 2–5 | MIT |
| **Hypersim** | Interiores exactos, con pantallas y espejos | 3,5 MB por foto: 2.000 fotos, 7 GB | CC BY-SA 3.0 |
| **MuSHRoom** | **Examen**, nunca entrenar: los cinco monitores | ya está | CC BY 4.0 |
| ARDepthLimits | Ajustar el ruido de cerca del simulador (iPhone 17 Pro, papel mate) | 38 MB | CC BY 4.0 |
| MobileBrick, Skoltech3D | Examen | ya están | sin licencia de datos / no comercial |

Fuera: ScanNet++ (pide registro), WildRGB-D (cámara frontal). El disco de esta máquina deja unos 10 GB libres: habría que ir por tandas.

**4) Simulación del LiDAR:** en ARKitScenes, el real, quitándole trozos. En Hypersim, `lidar_sim.py`. No imitar el negro con una regla de brillo: ya medimos que en salas reales lo oscuro lejano se reconstruye bien.

**5) Coste en esta máquina** (4 núcleos; medido hoy con otros trabajos a la vez, así que será algo menos). PromptDA-S: codificador 22 M, decodificador 3 M. Por foto y paso, y para 20.000 fotos-paso (5.000 pasos de lote 4):

| | Por foto | 20.000 | Memoria |
|---|---|---|---|
| 504×378, solo decodificador | 0,4 s | **2,2 h** | 1,1 GB |
| 504×378, entera | 0,8 s | 4,4 h | 2,1 GB |
| 1008×756, solo decodificador | 3,6 s | 20 h | 2,7 GB |
| 1008×756, entera | 15,4 s | 86 h | 8,3 GB |

Las memorias son con lote 1. No cuenta leer los datos ni validar. Un entrenamiento como el original no es posible aquí.

**6) Orden**
1. Saber si pasa: un `.escrec` del usuario con una pantalla negra apagada y algo brillante. Sin eso, no empezar.
2. Prueba corta: 200 fotos, decodificador, 504×378, unas 2 h, y el examen de los monitores. Si no baja de 126 mm, parar.
3. Si promete, 100 vídeos y HAMMER, y un repaso final a 1008×756 (20 h, en tandas que sobrevivan a reinicios).
4. Core ML y el examen completo antes de proponerlo.

**Alternativa sin entrenar, para uso personal:** MoGe-2 S solo en la pantalla sin LiDAR de la foto central. Unos 72 MB según una conversión de terceros; sin medir en Core ML.

## 2026-12-27 10:45 UTC · Espacios con solo fotos: las cámaras se colocan bien; la superficie, NO sale todavía

`espacios.py`. «Bien»: a menos de 10 cm y 2° de la referencia, contando las que faltan como mal.

| Grabación | Fotos | Puestas | Bien | Centro, mediana (p90) |
|---|---|---|---|---|
| Sala computer, cada 33 cm | 60 | 60 | 95 % | 2,6 (5) cm |
| | 120 | 120 | 95 % | 2,7 (6) |
| cada 30 cm | 240 | 216 | 86 % | 1,9 (5) |
| Sala entera, cada 39 cm | 236 | 187 | 74 % | 2,4 (7) |
| Sala entera, cada 67 cm | 118 | 80 | 56 % | 3,5 (**183**) |
| … quitando las contradictorias | 118 | 77 | 59 % | 3,0 (**8,5**) |
| Cocina, vídeo a 5 por segundo | 213 | 213 | 85 % | 4,3 (15) |
| Baño con papel pintado | 188 | 188 | 77 % | 1,9 (7) |
| Baño liso | 148 | 70 | 43 % | 1,3 (6) |

- Límite: un fotograma que solo ve pared o techo no se coloca y corta el recorrido.
- **Superficie con `densa`, contra el láser** (52091031617 y 52091272791, 60–120 fotos cada 30–47 cm): cubre a 5 cm un **0–4 %** (corregido a las 13:20: era sobre todo la fusión), también con las poses de Polycam y por zonas. Demasiado separadas para lo que exige `densa`. En marcha: vídeo con fotos cada
  5–6 cm y exigencias más flojas.
- Las poses de COLMAP que publica MuSHRoom también se equivocan en esa sala: ponen los fotogramas 10–14 a 1,5 m, delante de la mesa de al lado.

## 2026-12-27 09:40 UTC · Solo con fotos, la forma iguala a la de las poses de referencia. El afinado no cambia la forma

Tanda 52082809507 (Mac), fotos originales de MobileBrick, `esc_coloca_fotos` con afinado + `densa`. **Tamaño libre:** el modelo se encaja con la pieza también en tamaño, igual para los dos. Superficie a menos de 2 mm (%) · forma (mm):

| | 30 fotos, nuestra | 30, poses de referencia | 45–56 fotos, nuestra | 45–56, de referencia |
|---|---|---|---|---|
| audi | 85 · 0,57 | 86 · 0,70 | 88 · 0,61 | 88 · 0,73 |
| camera | 56 · 0,70 | 57 · 0,72 | 72 · 0,84 | 72 · 0,83 |
| bridge | 95 · 0,73 | 94 · 0,80 | 96 · 0,74 | 95 · 0,80 |
| cabin | 79 · 0,59 | 80 · 0,60 | 84 · 0,68 | 84 · 0,68 |
| **Media** | **78,9 · 0,65** | **79,3 · 0,71** | **84,9 · 0,72** | **84,9 · 0,76** |

- **El hueco de bridge era del tamaño, no de la forma:** 77–79 % con el tamaño que dan las cámaras de los autores, 95–96 % con el libre. En la app el tamaño lo pondrá la distancia que dé el usuario: si la da mal en un 1,5 %, en 25 cm son casi 4 mm.
- **El afinado no mejora la forma.** Con el tamaño fijo, como en la tanda anterior: 73,9 → 73,6 % con 30 fotos y 79,7 → 79,5 con todas. `densa` ya corrige las poses por su cuenta. Tampoco empeora nada.
  Donde más bajaba el error de cámara (la caja blanca de Skoltech) la forma no está medida.
- **Tiempo de colocar en ese Mac, afinado incluido:** 8–21 s con 30 fotos y 15–37 s con todas. Antes, 14–47 y 38–95 s, sin afinar.

## 2026-12-27 09:10 UTC · Solo con fotos y sin poses: solución propia en Rust (`core/src/colocar`), con afinado subpíxel. ZIPP no la mejora

**Qué es.** `esc_coloca_fotos` (cabecera `colocar.h`): SIFT, parejas comprobadas con cinco puntos, foto a foto con tres puntos, ajuste de haces y afinado de los puntos con las propias fotos. Escribe `sparse/0` para `densa`.
Tamaño arbitrario. El banco es `pruebas/escaneo_virtual/sin_poses.py`.

**1) Frente a COLMAP** (SIFT incremental), fotos reales de 1008×756, sin afinar; puestas · AUC a 5° · centro de cámara en mm. VGGT-μ, con la focal de la foto (código y pesos MIT):

| | COLMAP, 12 fotos | Nuestra, 12 | VGGT-μ + la nuestra, 12 | COLMAP, 30 | Nuestra, 30 |
|---|---|---|---|---|---|
| audi | 5 · 13 | 7 · 28 | **12 · 88 · 1,3** | 30 · 89 · 1,2 | 30 · 90 · 1,3 |
| camera | 12 · 94 · 0,5 | 12 · 94 · 0,3 | – | 30 · 94 · 0,5 | 30 · 95 · 0,4 |
| bridge | 12 · 84 · 1,0 | 12 · 87 · 0,7 | – | 30 · 88 · 0,7 | 30 · 88 · 0,6 |
| cabin | 12 · 87 · 0,6 | 12 · 88 · 0,9 | 12 · 88 · 0,9 | 30 · 89 · 1,0 | 30 · 90 · 0,8 |
| hervidor | 0 | 6 · 17 | **12 · 80 · 3,5** | 30 · 91 · 1,3 | 30 · 93 · 1,2 |
| caja blanca | 0 | 9 · 41 | **12 · 76 · 4,6** | 30 · 81 · 3,0 | 30 · 88 · 2,4 |
| fiambrera | 12 · 90 · 1,9 | 12 · 95 · 1,1 | 12 · 94 · 1,1 | 30 · 94 · 1,0 | 30 · 97 · 0,5 |

Con 30 fotos no hace falta red. La sala «computer» con 12–30 fotos muy separadas falla con todo. La escala en metros de VGGT-μ sale entre 3,5 y 17 veces mayor en objetos: no vale.

**2) Hasta el modelo** (tanda 52052400177, sin afinar; media de audi, camera, bridge y cabin; superficie a menos de 2 mm con `densa`): 30 fotos, **74 %** (78 con las poses de verdad); 45–56 fotos, **80 %** (84).
**Con 12 fotos no hay modelo ni con poses perfectas** (7–19 %): por eso VGGT-μ en Core ML queda para el final. `PhotogrammetrySession` no funciona en los Mac de Actions: frente a Apple no hay dato.

**3) Afinado subpíxel, sin red** (`afina.rs`; idea de Pixel-Perfect SfM, código propio), y **ZIPP** encima. Skoltech3D, poses exactas de brazo robótico, 60 fotos; mediana del error de cámara en mm:

| | Sin afinar | **Afinado nuestro** | Sin afinar + ZIPP | Afinado + ZIPP |
|---|---|---|---|---|
| hervidor | **0,62** | 0,80 | 1,06 | 1,10 |
| caja blanca | 2,27 | **0,94** | 2,58 | 2,60 |
| fiambrera | 0,38 | **0,29** | 0,42 | 0,42 |
| coladores | 0,99 | 0,71 | 0,70 | **0,65** |
| rallador | 0,54 | **0,31** | 0,95 | 1,07 |
| **Media** | 0,96 | **0,61** | 1,14 | 1,17 |

- El afinado baja el error un 36 % en 0,4–5,5 s. **ZIPP empeora cuatro de cinco**, solo gana en los coladores, y tarda unos 2 minutos aquí.
- **No es ZIPP tal cual:** su red y su búsqueda, pero con nuestro ajuste, la focal fija, 16 vecinas y la profundidad de partida sacada de los puntos, no de VGGT-Ω (exige pedir acceso). El original podría ir mejor.
- En MobileBrick no se distingue nada (0,35–1,2 mm): sus poses de referencia ya fallan más que eso.

**4) Focal.** En MobileBrick sale un 1,5–1,9 % más larga que la de ARKit; k1 compartido no lo explica y no cambia las cámaras. Precisión ve lo mismo (+1,0 a +1,3 %) partiendo de ARKit. En Skoltech, tras afinar, −0,5 a +1,3 %.

**5) Velocidad:** 30 fotos con mucho dibujo, 47 → 16 s con 4 núcleos (sin contar el afinado).

## 2026-12-27 09:05 UTC · Skoltech3D, los seis brillantes o lisos: gana `densa` solo con fotos. Y Vision frente a BiRefNet, con las mismas fotos

Superficie a menos de 2 mm (%) · forma (mm). Ajustes congelados (`5e63aa0`, D en `1ea8015`), 60 fotos, deriva de 3 mm y 0,18°:

| | densa solo fotos | densa + guía de la red | D (la red sola) |
|---|---|---|---|
| hervidor | **84** · 1,6 | 60 · 0,9 | 41 · 9,1 |
| rallador | **83** · 4,2 | 35 · 6,5 | 2 · 21,8 |
| caja blanca | 76 · 5,0 | **79** · 3,5 | 27 · 13,0 |
| coladores | **74** · 3,2 | 31 · 3,1 | 30 · 15,6 |
| fiambrera negra | **64** · 3,5 | 37 · 1,4 | 63 · 3,5 |
| rueda | **56** · 2,7 | 14 · 0,8 | 40 · 6,8 |
| **Media** | **73** · 3,4 | 43 · 2,8 | 34 · 11,6 |

- Al revés que en la final con MobileBrick, donde ganó la guía de la red: aquí las fotos son recortes de campo estrecho, y la red falla.
- Avisos: cámaras de un solo lado, a unos 75 cm, reapuntadas al objeto. Sin LiDAR: el ToF del móvil falla 29–98 mm. Datos: Voynov y otros, CVPR 2023, CC BY-NC 4.0; los otros seis siguen sin abrir.

**Recorte de personas, las mismas 36 fotos** (52049612695, Mac): px fuera del contorno, media · pelo mal puesto. **BiRefNet_lite 0,97 · 15 %**; Vision objeto 1,44 · 20 (con filtro guiado, 1,22 · 18); Vision instancias 1,61 · 22;
MODNet 1,62 · 17; Vision persona 1,67 · 19. Se confirma BiRefNet, con una ventaja algo menor de la que di (era 0,83 en otras 29).

## 2026-12-27 01:25 UTC · Caras planas en la sala «computer» (fotos 161–201, Espacio): bien en los monitores cercanos, ninguna en los lejanos

`pruebas/escaneo_virtual/sala_pantallas.py`, núcleo de `5e63aa0` (el `caras_lidar` congelado; no el de la 0.16). 41 fotos, vóxel de 8 mm, máscaras de RF-DETR.

- **4 caras puestas**, tres monitores (31×45, 32×53, 31×51 cm) y la pantalla de la impresora (26×16). En las cinco fotos miradas quedan rectas y con el borde limpio donde la malla lo tenía comido.
- **15 de 26** pantallas enteras y grandes quedan cubiertas por su cara (IoU > 0,6; las que aciertan, de 0,82 a 0,95). Las otras 11 no: «otra forma» o pocas fotos. Las de la fila del fondo se quedan como estaban, casi sin malla.
- En una foto la cara se sale por arriba uno o dos centímetros del monitor.
- Para la 360 no basta: hace falta otra solución para los monitores a más de unos 2 m.

## 2026-12-27 01:20 UTC · Monitores negros en una sola foto: si el LiDAR no da nada, la red de la app pone el fondo; MoGe-2 S aguanta. LingBot-Depth, a la espera del usuario

`pruebas/escaneo_virtual/monitores.py`. Cinco monitores reales de MuSHRoom (CC BY 4.0), 26 fotos. Media entre monitores:

| | Distancia al plano, mediana (mm) | p90 (mm) | A más de 3 cm (%) |
|---|---|---|---|
| LiDAR de la foto | 6,8 | 29 | 3 |
| PromptDA_S | 15,2 | 31 | 17 |
| MoGe-2 S + LiDAR suave | 11,2 | 24 | 8 |
| **PromptDA_S + plano del LiDAR en la máscara de la pantalla** | **6,0** | **10** | **1** |
| *Con la pantalla entera a 0:* LiDAR relleno | 726 | 1483 | 97 |
| *ídem:* PromptDA_S | 621 | 1113 | 98 |
| *ídem:* **MoGe-2 S** | **30** | 53 | 44 |

- **Si el LiDAR falta en toda la pantalla, PromptDA la manda al fondo, a unos 60 cm.** Eso rompería la foto 3D. MoGe-2 S, que ve la foto sin depender de ese hueco, se queda a 3 cm.
- **Si queda algo de LiDAR en la pantalla, basta un plano** en la máscara que ya da RF-DETR: sin red nueva, y ninguna otra opción se acerca más.
- **Avisos.** 1) El plano de referencia sale del LiDAR de muchas fotos: favorece al LiDAR, y un error común a todas no se ve. 2) MuSHRoom no da confianza y Polycam ya entrega el LiDAR relleno: **no enseña cuántos huecos hay de verdad**, el caso
  «a 0» lo he forzado yo. Para saberlo hacen falta grabaciones `.escrec` del iPhone del usuario. 3) El borde no se puede juzgar aquí: todos salen a 5–6 px, que es lo que falla el contorno puesto a mano.
- **LingBot-Depth no está medido.** El modo automático denegó ese repositorio y no lo rodeo por Hugging Face; el permiso lo tiene que dar el usuario. El banco admite sus mapas con `--extra`.

## 2026-12-27 00:55 UTC · Foto 3D: BiRefNet_lite corta con menos de la mitad de error y cabe por poco, SOLO en CPU

**Propuesta:** BiRefNet_lite (MIT, código y pesos) a 1024 px y 8 bits, en la foto central, con `.cpuOnly`; Vision en las demás. Después, `con_mascara` o `capas` de `bordes_personas.py` sobre PromptDA.

**1) Cadena completa**, 39 personas simuladas (SynthHuman en salas de ARKitScenes), media:

| | Corte: px fuera | Pelo mal puesto (%) | Partes finas que se conservan (%) | Relieve (mm) |
|---|---|---|---|---|
| PromptDA sola | 1,60 | 26 | 30 | 9,4 |
| **+ BiRefNet_lite 1024** | **0,68** | **15** | **61** | 9,3 |
| … y escala por capas | 0,66 | 15 | 62 | 8,1 |
| + máscara exacta (tope) | 0,18 | 3 | 93 | 9,3 |

Mejora en las 39. Medida con la red en ONNX, sin comprimir.

**2) Core ML** (`ml/birefnet/`, tanda 52030995871, Mac de Actions, 30 personas):

| | Paquete | Corte: px fuera | Píxeles del mismo lado que PyTorch | Memoria máxima | Tiempo por foto | Carga y primera |
|---|---|---|---|---|---|---|
| 1024, 16 bits | 95 MB | 0,86 | 99,99 % | 1,4 GB | 4,4 s | 13 s |
| **1024, 8 bits** | **50 MB** | 0,94 | 99,92 % | 1,4 GB | 5,3 s | 15 s |
| 512, 8 bits | 49 MB | 1,51 | 99,92 % | 1,0 GB | 1,5 s | 11 s |

- La memoria es la del proceso entero, Python incluido. En la tanda de 30 fotos seguidas llegó a 1,6 GB; en la app será una sola.
- **La GPU y el Neural Engine NO están medidos.** Los cuatro modos dan la misma memoria, la misma diferencia y tiempos parecidos: lo más probable es que esa máquina virtual lo ejecute todo en CPU. Quien la convirtió cuenta que CPU+GPU
  le cerraba el programa por memoria. **Por eso, `.cpuOnly`.**
- **Falta el iPhone.** Lo que cuenta iOS para cerrar una app no es exactamente esta medida. Pedir antes `os_proc_available_memory()`, y con menos de 2 GB libres usar Vision; soltar el modelo al acabar.

**3) Solo el recorte**, 29 personas: 1024, 0,83 px; 512 con segunda pasada en la caja de la persona, 1,10 (mediana 0,76); MODNet (Apache-2.0), 1,21; 512, 1,39. Afinarlo con la foto (filtro guiado, recorte cerrado) no ayuda a BiRefNet.
Vision, en otra tanda de 120: 1,65 persona, 2,50 instancias, 1,44 objeto; se repite con las mismas fotos para todos.

**4) Objetos**, 48 fotos reales de MobileBrick: IoU 91 % a 1024 y 90 % a 512 con segunda pasada. A 512 no vio el coche en 2 fotos en las que sale pequeño.

**Avisos:** personas sintéticas y de 512 px de alto, ampliadas en parte de las pruebas. En fotos reales de 12 MP no está medido.

**Para compilar** (en `ml/build_models.sh`, en su propio entorno; pesos con revisión y SHA-256 fijados, nada en el repositorio):
```bash
python3 -m venv "$WORK/venv-recorte"; . "$WORK/venv-recorte/bin/activate"
pip install -q numpy==2.2.6 torch==2.7.1 torchvision==0.22.1 coremltools==9.0 transformers==4.48.1 timm==1.0.28 kornia==0.8.3 einops==0.8.2 safetensors==0.8.0 huggingface-hub==0.36.2 pillow --extra-index-url https://download.pytorch.org/whl/cpu
[ -d "$WORK/birefnet" ] || git clone https://github.com/miracle2k/birefnet-lite-coreml "$WORK/birefnet"
git -C "$WORK/birefnet" checkout -q 1f259fa70b937ce878102540c82d4881a37569d7
python "$ROOT/ml/birefnet/convert_coreml.py" --piezas "$WORK/birefnet" --out "$ROOT/ios/Models/Recorte.mlpackage"
```
Entrada `image` (RGB 1024×1024, la foto entera estirada); salida `alpha` (1×1×1024×1024, 0–1), que se estira de vuelta. En la app, citar BiRefNet, miracle2k e imperatormk (MIT los tres).

## 2026-12-26 23:50 UTC · RECTIFICACIÓN: con las máscaras reales de Vision, el corte no baja a 0,2 px

Tanda 52022750402 (Mac), 120 personas de SynthHuman, foto de 1.024 de alto. La mejora de la entrada de las 23:20 era con máscara exacta y **no se alcanza con Vision tal cual**:

| Vision | Corte: px fuera, media (mediana) | Pelo mal puesto (%) | Partes finas que se conservan (%) | Tiempo en ese Mac (ms) |
|---|---|---|---|---|
| Persona, `accurate` | 1,65 (1,09) | 22 | 55 | 1267 |
| Instancias de persona | 2,50 (2,23) | 29 | 25 | 246 |
| Objeto en primer plano | 1,44 (1,22) | 23 | 38 | 366 |

- PromptDA sola daba 1,60 px, en otras fotos: la máscara de Vision apenas afinaría el contorno.
- **Avisos:** fotos de 512 de alto ampliadas al doble; y la máscara se guardó pasando por Core Image, que pudo cambiar la escala de grises y mover el corte en 0,5. Corregido en el guion, **falta repetirla**.
- **En curso:** MODNet (Apache-2.0), BiRefNet_lite (MIT) y afinar el recorte con la foto (filtro guiado y recorte cerrado): `recorte_redes.py`.

## 2026-12-26 23:32 UTC · FINAL, motor B completo (los doce reservados)

`motor_b.py` congelado en `72606e8`, deriva de 3 mm y 0,18°, 60 fotos como mucho. **Una sola ejecución, sin fallos ni repeticiones**, y afinado en los doce. Medido con `comun.py` sin haber visto ninguna cifra de los demás motores.
Los datos se han borrado después de cada objeto.

| | Forma (mm) | A 5 mm (%) | A 2 mm (%) |
|---|---|---|---|
| aston | 2,51 | 73 | 49 |
| beetles | 3,07 | 80 | 47 |
| big_ben | 2,81 | 67 | 37 |
| boat | 2,63 | 75 | 36 |
| castle | 61,18 | 49 | 20 |
| colosseum | 3,09 | 47 | 20 |
| convertible | 3,83 | 54 | 27 |
| ferrari | 1,75 | 77 | 51 |
| london_bus | 15,32 | 22 | 8 |
| porsche | 3,88 | 66 | 40 |
| satellite | 3,97 | 64 | 34 |
| space_shuttle | 4,81 | 57 | 28 |
| **Media de once (sin `castle`), la que decide** | 4,33 | 62,0 | 34,3 |
| Media de doce | 9,07 | 61,0 | 33,1 |

- Falla en `castle` (61 mm) y `london_bus` (15 mm), dos de los tres donde la sesión de malla ya había visto fallar al LiDAR por centímetros. PromptDA hereda los errores del LiDAR.
- En los seis de mirar daba 45 % a 2 mm: aquí baja.

## 2026-12-26 23:20 UTC · Bordes de la foto 3D: la red de la app cortada por la máscara va nueve veces más ajustada. Falta la máscara de verdad

`pruebas/escaneo_virtual/bordes_personas.py`. **Simulado:** 39 personas de SynthHuman pegadas en salas de ARKitScenes con el tamaño que les toca, LiDAR simulado, foto de 1008×756. Pedí 60 y las otras 21 no cabían en su sala.
**«Recorte exacto» es la máscara perfecta: un tope.** Con la de Vision será peor; se mide en la tanda 52022750402.

| Media de 39 | Corte: px fuera del contorno | «Goma» (%) | Pelo mal puesto (%) | Partes finas que se conservan (%) | Relieve (mm) |
|---|---|---|---|---|---|
| LiDAR | 2,87 | 30 | 28 | 47 | 14,0 |
| PromptDA (la de la app) | 1,60 | 8 | 26 | 30 | 9,4 |
| MoGe-2 S + LiDAR | 1,54 | 7 | 19 | 68 | 32,9 |
| LiDAR + recorte exacto | 0,60 | 21 | 6 | 91 | 13,3 |
| **PromptDA + recorte exacto** | **0,18** | 6 | 3 | 93 | 9,3 |
| … y escala por capas | 0,16 | 5 | 2 | 93 | **8,0** |
| MoGe-2 S por capas | 0,22 | 3 | 2 | 92 | 11,2 |

«Goma»: píxeles junto al borde que quedan flotando entre persona y fondo. Partes finas: menos de 11 px de ancho (solo 11 fotos las tienen; pelo, 28).

**Muebles** (saltos del láser, 24 fotos, sin máscara; píxeles en el lado equivocado / goma): LiDAR 32 / 51 %, **PromptDA 25 / 27**, MoGe-2 S + LiDAR 27 / 33. Entre foto y láser hay un desajuste de unos píxeles: solo vale para comparar.

- **Lo que manda es la máscara, no la red.** Con ella, las dos redes quedan casi igual en el borde. **Propongo PromptDA, que ya va en la app**, cortada con `con_mascara` o `capas`.
- MoGe-2 S no compensa: sola conserva más del doble de dedos, pero da peor relieve y peores muebles, son 72 MB más y sus pesos son CC BY-NC-SA 4.0.
- El corte por máscara mejora las 39 fotos, no solo la media.
- **Para el pelo, dos capas:** persona con la máscara suave como transparencia, y fondo rellenado por detrás.
- **Descartado sin probar:** Depth Pro 2 (Apple, 51 MB en Core ML): su licencia es solo para investigación y excluye el desarrollo de productos.
- **Datos:** SynthHuman (DAViD, ICCV 2025), CDLA-Permissive-2.0; ARKitScenes, solo investigación. Nada en el repositorio.

## 2026-12-26 23:15 UTC · Emparejado para la 360: con pose inicial buena, buscar parches gana a XFeat. No reentreno

`pruebas/escaneo_virtual/emparejado.py`. 30 fotos reales de ARKitScenes; las dos vistas salen de la misma foto por un giro puro, con 1,7 veces menos aumento, otra exposición, otro ruido, desenfoque y JPEG.
Celdas de 48 px con acierto (mediana a menos de 1,5 px) / con fallo (más de 4 px), en %:

| Error de la pose inicial | Método | Pared lisa | Normal | Con dibujo |
|---|---|---|---|---|
| ±3 px | **Parches** | **30** / 0,1 | **82** / 0,1 | **71** / 0,2 |
| | XFeat | 5 / 1,0 | 28 / 2,2 | 58 / 2,0 |
| | XFeat denso | 6 / 0,2 | 27 / 0,4 | 40 / 0,4 |
| ±25 px | **Parches** | **26** / 1,4 | **75** / 1,7 | **65** / 2,2 |
| | XFeat | 5 / 2,5 | 26 / 5,4 | 56 / 5,5 |
| | XFeat denso | 6 / 0,3 | 27 / 1,1 | 40 / 1,3 |

- Con el margen a 3 px XFeat sube, pero sigue por detrás (10, 39 y 64 % en su mejor versión; parches, 30, 83 y 71 %).
- **Avisos:** es un caso amable, sobre todo para los parches. Las dos vistas comparten el grano de la foto original, así que el 30 % en pared lisa está inflado; no hay paralaje, distorsión de lente ni luz distinta de verdad.
  El error inicial es solo un desplazamiento, sin giro. No se ha probado LightGlue, que serviría sin pose inicial, ni nada en un iPhone.
- **Por qué no reentreno:** XFeat falla por poca precisión y por no encontrar puntos en lo liso, y con el giróscopio ya se sabe dónde buscar. Lo que falta en una pared sin dibujo no lo inventa una red.
- XFeat es Apache-2.0. No hace falta meterlo.

## 2026-12-26 22:18 UTC · Motor B (PromptDA + afinar) CONGELADO en `72606e8`, antes de abrir ningún reservado

La tanda final (A, C, D, E y solo fotos) no lleva B, y las reglas de las 16:31 sí. Lo ejecuto yo aquí sobre los mismos doce, con la misma deriva y las mismas 60 fotos como mucho, sin mirar antes los demás resultados.

- **Qué es:** `motor_b.py`. PromptDA con los pesos para objetos de la app y el LiDAR de cada foto de pista; quitar lo que el LiDAR no respalda, vóxel de 5 mm, alinear y acabado. Núcleo de `5e63aa0`, medida `comun.py`. Sin ajustar nada:
  son los pasos de la app, tal cual.
- **Aviso:** se congela con la tanda final ya lanzada. No he visto ninguna de sus cifras, y sí un adelanto sobre los seis de mirar (C 83,0 y E 82,6 % en cuatro).

En los seis de mirar, una ejecución:

| | Forma (mm) | A 5 mm (%) | A 2 mm (%) |
|---|---|---|---|
| audi | 1,12 | 85 | 62 |
| bridge | sin objeto | 0 | 0 |
| camera | 1,91 | 87 | 65 |
| jeep | 1,24 | 91 | 66 |
| motorcycle | 2,23 | 67 | 32 |
| cabin | 2,37 | 69 | 44 |
| **Media** | 1,78 (5 objetos) | 66 | **45** |

Mejor que el LiDAR (35 % a 2 mm), lejos de D (73 %) y de C (85 %). En `bridge` hereda el fallo del LiDAR.

## 2026-12-26 20:26 UTC · `elementos`: en modo Objeto, las cinco pantallas reales salen planas con 1, 4 y 16 tomas

Cambio pequeño en `core/src/elementos.rs` (sin tocar la API de C). Precisión me ha cedido el archivo. **Listo para integrar cuando precisión lo revise.**

**Banco.** Cinco monitores de MuSHRoom; las tomas se repiten 1, 4 y 16 veces, **cada repetición con su propio ruido** (LiDAR: ondas del 0,3 % y grano del 0,1 % de la distancia; cámara: deriva suave de 3 mm y 0,18°). Plana: p95 < 1,5 mm y menos del 10 % de saltos y de falta.

| | Antes: p95 · falta · saltos · planas | Ahora |
|---|---|---|
| **Objeto ×1** | 0,8 mm · 3 % · 1 % · 4/5 | **0,4 · 0 · 0 · 5/5** |
| **Objeto ×4** | 1,5 · 3 · 2 · 3/5 | **0,4 · 0 · 0 · 5/5** |
| **Objeto ×16** | 0,8 · 0 · 1 · 4/5 | **0,3 · 0 · 0 · 5/5** |
| Espacio ×1 | 4,1 · 6 · 5 · 2/5 | 2,9 · 4 · 5 · 4/5 |
| Espacio ×4 | 7,1 · 13 · 8 · 1/5 | 5,9 · 12 · 6 · 3/5 |
| Espacio ×16 | 7,1 · 10 · 16 · 1/5 | 6,2 · 10 · 14 · 2/5 |

Con ruido propio, el modo Objeto ya aguantaba mejor de lo que dije con las tomas calcadas.

**Por qué quedaban a 2–3 mm.** El plano estaba bien; lo que sobraba eran restos de malla. Si la pantalla estaba entera (menos del 8 % de huecos), solo se movían sus vértices al plano, y las crestas y pliegues a más de 25 mm o de canto se quedaban.
Ahora, en una pantalla **de pie** que las fotos confirman como rectángulo y con al menos el 70 % medido, se pone siempre la cara entera y se quita lo que haya a menos de 3 cm de ella y a más de 8 mm del borde (salvo lo que mira hacia atrás).

**Por qué fallan más con más tomas, en Espacio:** más tomas, más láminas falsas detrás del cristal, que entran como parte del objeto (lo mismo que sospechaba precisión). En 13, 23 y 430 el plano bueno sigue en la malla (unos 1.300–1.500 cm²).
En 196 y 200 no: la superficie está repartida entre 0 y 5 cm por detrás, y ahí no hay regla que valga. **Aflojar los umbrales (50 % en caras, un tercio confirmado) y probar más direcciones no mejoró nada; lo he quitado**, y las protecciones siguen igual. El aviso de Espacio sigue haciendo falta.

**No empeora lo demás** (malla LiDAR de 5 mm, máscaras de RF-DETR):
- Escritorio simulado: forma 1,84 → **1,70 mm**; a menos de 2 mm, 70 → **75 %**; monitor, ondulación 1,23 → 1,02; tapa, 1,39 → 1,44 (peor por poco); tableta y teclas, igual.
- Cinco objetos de MobileBrick (audi, cabin, camera, jeep, motorcycle), con sus clases y **forzados a pantalla y a portátil**: ninguno cambia más de 0,02 mm. Bridge no da malla con el LiDAR.
- Las 100 pruebas del núcleo y las de integración pasan. Prueba nueva: una pantalla con crestas de 26 mm; con la regla de antes falla (29 mm).

**Reservas:** algo pegado a la pantalla a menos de 3 cm (una nota adhesiva, una mano) desaparece de la malla; el color se conserva. El 70 %, los 3 cm y los 8 mm no están ajustados a estos datos, pero tampoco probados en otros monitores reales. No se ha probado en un iPhone.

**Caras:** no las expongo; precisión ya lo hace en su rama con `esc_elementos_caras`.

## 2026-12-26 19:30 UTC · «Menos peso a lo oscuro y lejano»: NO. Pierde superficie buena y con escaneos largos no arregla las pantallas. Retirado

Lo escribí en `weigh()` con interruptor, prueba y función en C, y lo medí como pidió la principal. **No pasa la condición (perder menos de un punto), así que no lo subo.** Rectifico la propuesta de mi mensaje anterior.

**Lo que se pierde.** 12 habitaciones de ARKitScenes, uno de cada cuatro fotogramas del vídeo (444–2.816 por habitación), vóxel de 1 cm, 190 fotos con láser. Bien = malla a menos de 5 cm del láser:

| Peso | Oscuro y a más de 1,5 m: bien · falta | Oscuro de cerca: bien | Resto: bien |
|---|---|---|---|
| 1 (hoy) | **82,9 % · 2,1 %** | 93,4 % | 91,8 % |
| 0,3 | 79,7 · 3,3 | 93,7 | 91,9 |
| 0,1 | 74,2 · 7,6 | 93,7 | 91,9 |

Bajar el peso a 0,3 tampoco vale: 3,2 puntos menos. La causa: **lo oscuro no es el problema.** En esas fotos, el LiDAR de confianza alta a más de 1,5 m falla lo mismo en oscuro (26 mm de mediana; 1,6 % a más de 10 cm) que en claro (28 mm; 1,0 %).
Lo que falla son las pantallas, brillantes además de negras.

**Mi banco de monitores se quedaba corto:** 10–20 fotogramas, cuando la app funde cientos. Repitiendo las mismas tomas (×16; exagera, porque el ruido es siempre el mismo), con `elementos` al final:

| | ×1: p95 · planas | ×16 |
|---|---|---|
| **Objeto, 1,5 m, 5 mm (la app)** | 0,8 mm · 4/5 | **1,3 mm · 3/5** (las otras dos, 2,1 y 3,1 mm; saltos y falta, 0 %) |
| Espacio, 1 cm | 4,1 · 2/5 | **10,0 · 0/5** |
| Espacio, 1 cm, peso 0,1 a lo oscuro y lejano | 1,1 · 4/5 | 5,1 · 1/5 |
| Espacio, 1 cm, sin lo lejano dentro de la máscara | 0,7 · 5/5 | 5,8 · 2/5 |

(Con ×4, objeto: 1,8 mm · 2/5; espacio: 7,2 · 1/5.)

1. **El modo Objeto aguanta;** digo «casi planas, 1–3 mm», no «cuatro de cinco».
2. **En Espacio las pantallas no quedan bien y no tengo arreglo.** Lo honrado y barato: si se reconoce una pantalla en Espacio, aconsejar escanearla aparte en Objeto, a menos de 1,5 m.
3. **Para precisión, después de la final:** `elementos` dice «dudoso», «otra forma» o «pocos datos» más a menudo cuantas más tomas hay (Espacio ×4, tres de cinco). Con más datos debería acertar más, no menos.
4. **Otra reserva:** MuSHRoom no trae la confianza del LiDAR y aquí todo cuenta como alta; ARKit rebaja parte de lo malo, así que la app puede ir algo mejor. Solo lo dirá una grabación `.escrec`.

Tiempo de fusión, por si vuelve a hacer falta: sin diferencia medible (5,0 y 4,9 ms de mediana en 8 vueltas; el ruido es de un 5–10 %, así que un 3 % no se puede descartar). Rango de Y: la app no activa HDR y el núcleo ya supone rango completo.

## 2026-12-26 18:52 UTC · Pantallas en modo Espacio: mejor dar poco peso a lo oscuro y lejano. Pantalla de cerca: no la hay en público

**1) Espacio (4 m), los cinco monitores de `computer`, siempre pasando `elementos` al final.** Media; vóxel de 1 cm (calidad normal) y de 5 mm (alta):

| | 1 cm: p95 · falta · saltos · planas | 5 mm |
|---|---|---|
| Hoy | 4,1 mm · 6 % · 5 % · 2/5 | 3,5 · 4 · 12 · 3/5 |
| Mi idea: la cara plana sacada de lo medido a menos de 1,5 m | 0,6 · 2 · 6 · 4/5 | 0,8 · 4 · 14 · **3/5** |
| Quitar el LiDAR de más de 1,5 m **solo donde la foto ve una pantalla**, y fundir de nuevo | 0,7 · 2 · 1 · **5/5** | 0,7 · 3 · 1 · **5/5** |
| **En directo: lo oscuro (luz < 60 de 255) y a más de 1,5 m, con confianza media como mucho** | 1,0 · 1 · 1 · **4/5** | 0,8 · 2 · 1 · **4/5** |
| Igual, quitándolo del todo | 1,0 · 1 · 1 · 4/5 | 0,9 · 5 · 1 · 3/5 |

- **Mi idea gana a medias:** a 5 mm no pasa de 3/5, porque quedan los escalones viejos de alrededor. La descarto.
- La de las máscaras es la mejor, pero hay que fundir otra vez, y la app solo guarda el LiDAR por foto si está puesto «Guardar LiDAR para entrenar».
- **Propongo la cuarta fila.** No necesita reconocer nada ni guardar nada. Dónde tocar: `weigh()` en `core/src/tsdf.rs`: si la profundidad pasa de 1,5 m y la luz media del píxel de color que le toca (ventana de unos 5 px a 1008 de ancho) baja de 60,
  usar como mucho el peso de la confianza media (`confidence_weight[1]`). Con `f.color`; en YCbCr basta el plano Y, **teniendo en cuenta si es de rango completo o de vídeo**. En modo Objeto no cambia nada (ya corta a 1,5 m).
- **Reservas:** el 60 y el 1,5 salen de estos mismos cinco monitores, en una sala; no hay comprobación aparte. La superficie total baja un 4–6 % (5,92 → 5,58 m² a 1 cm): parte son bultos falsos de las pantallas y parte puede ser buena (sillas y mesas
  negras); no lo he separado. Aquí hay 10–20 fotogramas por monitor; en la app, cientos. Conviene un interruptor y mirarlo en ARKitScenes antes de dejarlo puesto.

**2) Pantalla a 40–60 cm con LiDAR: no he encontrado ninguna pública.** MuSHRoom, 83 cm como poco. WildRGB-D (MIT; tiene TV, teclado y móvil, no portátil) se grabó con la cámara **frontal** del iPhone (TrueDepth), según su artículo: no sirve para el LiDAR.
MobileBrick es de cerca, pero son piezas de LEGO. ARKitScenes son salas. Lo que resolvería la duda es una grabación `.escrec` del usuario.

## 2026-12-26 18:42 UTC · El modo objeto NO estropea las pantallas: era el alcance del LiDAR. Con los ajustes de la app, cuatro de cinco planas

**Corrijo lo de antes.** Mis medidas del modo objeto usaban el LiDAR hasta 4 m; la app, en ese modo, lo corta a 1,5 m (`LiDARScanSession.swift`). Repetido con cada cosa por separado, cinco monitores de `computer`, media:

| Fusión | Sin elementos: p95 · falta · saltos | Con elementos | Planas |
|---|---|---|---|
| Normal, 4 m | 9,4 mm · 16 % · 14 % | 3,5 · 4 · 12 | 3/5 |
| **Normal, 1,5 m** | 7,2 · 3 · 1 | **0,6 · 3 · 1** | **4/5** |
| Objeto, 4 m (lo que medí) | 9,9 · 21 · 14 | 4,9 · 11 · 13 | 1/5 |
| · solo «dos caras» | 9,9 · 21 · 14 | 4,9 · 11 · 13 | 1/5 |
| · solo «lo cercano manda» | 9,4 · 16 · 14 (igual que normal) | 3,5 · 4 · 12 | 3/5 |
| **Objeto, 1,5 m = la app** | 7,5 · 4 · 1 | **0,8 · 3 · 1** | **4/5** |

«Plana»: p95 menor de 1,5 mm y menos del 10 % de saltos y de falta.

1. **En la app no hay que cambiar nada del modo objeto.** El LiDAR de más de 1,5 m sobre una pantalla negra es lo que abre agujeros y escalones; «dos caras» lo agrava con esas medidas y casi no pesa sin ellas.
2. **El monitor 200, que daba por imposible, queda casi plano con 1,5 m:** p95 16 → 2,1 mm, saltos 46 → 0 %. En el 196 los trozos sueltos bajan del 16 al 3 %. Los dos encargos que pasé a precisión pierden urgencia.
3. **Modo espacios (4 m):** ahí sí se ve el problema. Propuesta, sin probar más que aquí: dar a `elementos` una malla hecha solo con lo medido a menos de 1,5 m, si la hay.
4. **Nota 0,2 o 0,3: da igual** en planitud, en los cinco y en las ocho configuraciones; ningún falso en ninguna. `mascaras.py` pasa a 0,3, como la app.
5. **Distancias** a cada pantalla (mínima–máxima, mediana): 13, 1,25–2,29 m, 1,70; 23, 1,09–2,29, 2,11; 196, 0,95–2,30, 1,75; 200, 0,97–2,27, 1,70; 430, 0,83–2,10, 1,26. **Nadie se acercó a menos de 80 cm**, así que esto no
   dice cómo sale un portátil escaneado a 40–60 cm.

`densa_pantallas.py` usa ya 1,5 m en modo objeto, y de ahí saca la guía y la cara plana. La tanda del Mac 51990544460 es anterior: sus filas de LiDAR objeto, sus guías y sus cajas salen con 4 m.

## 2026-12-26 18:33 UTC · Guion para medir densa en las pantallas reales, listo para el Mac; `mascaras.py` ya endereza la foto

- `pruebas/escaneo_virtual/pantallas_ci.sh [carpeta] [variantes] [extra]`: baja los datos (0,22 GB), hace las cinco capturas, reconoce con RF-DETR y mide la planitud de: LiDAR y LiDAR + elementos (modos objeto y normal); y, por
  variante de densa: sola, + elementos, con la guía ya corregida (y + elementos), y con la **cara plana que elementos saca del LiDAR** puesta en su lugar. Solo imprime cifras. Por defecto: `app` (alinear, 2 mm, 6 vecinas) y
  `candidata` (1 mm, 10 vecinas).
- `mascaras.py` gira la foto según la gravedad y devuelve la máscara girada, igual que `ElementCorrector.swift`. Salen las mismas detecciones que en mi prueba a mano. `--sin-girar` para lo de antes.
- **La app ya lo hacía:** mi medida confirma que hace falta, no descubre un fallo.
- Probado aquí de principio a fin **a 336 px, sin GPU**: sirve para ver que funciona, no para concluir. Aun así, un aviso: a esa resolución densa deja sin medir el 48–73 % de la pantalla 13, toda la 430 y los tableros enteros.
  La cara del LiDAR la completa (falta 0 y 18 %).

## 2026-12-26 18:21 UTC · Pantallas REALES con iPhone: reproducida la queja del usuario, y «elementos» la arregla en cuatro de cinco si la foto se endereza

**Datos:** sala `computer` de [MuSHRoom](https://xuqianren.github.io/publications/MuSHRoom/) (X. Ren y otros, WACV 2024, arXiv 2311.02778, CC BY 4.0), iPhone 12 Pro Max con LiDAR y Polycam, en vertical. Cinco monitores
negros apagados distintos, a 0,8–1,5 m, y un trozo de tablero junto a cada uno, con el contorno marcado a mano. Solo 10–20 fotos por puesto (la app usa hasta 60). Guiones: `mushroom.py` y `planitud.py`.
Desviación respecto a su mejor plano; «saltos»: a más de 2 cm de él; «falta»: sin malla. Media de los cinco:

| Pantallas | RMS | p95 | Saltos | Falta |
|---|---|---|---|---|
| LiDAR, modo objeto (la app hoy) | 4,7 mm | 9,9 mm | 14 % | 21 % |
| LiDAR, modo normal | 4,4 | 9,4 | 14 % | 15 % |
| LiDAR normal + `aplanar_objeto` | 3,3 | 6,3 | 15 % | 13 % |
| DA3 (motor D, sin cambiar nada) | 4,1 | 7,9 | 10 % | 5 % |

**Con `elementos` sobre el LiDAR normal, p95 en mm · falta en %, pantalla por pantalla:**

| | Sin corregir | Foto como sale del sensor | **Foto enderezada para reconocer** |
|---|---|---|---|
| 13 | 8,2 · 16 | 5,1 · 16 | **0,1 · 0** |
| 23 | 6,8 · 5 | 3,6 · 5 | **0,7 · 5** |
| 196 | 9,9 · 41 | 9,9 · 41 (no la corrige) | **0,1 · 0** (quedan trozos sueltos delante, 16 %) |
| 200 | 16,0 · 14 | sin cambio («dudoso») | sin cambio («dudoso») |
| 430 | 6,0 · 1 | **0,3 · 1** | 0,4 · 1 |

1. **`elementos` es la solución para las pantallas,** no cambiar de red. **RF-DETR también necesita la foto derecha:** la nota media de «pantalla» sube de 0,33–0,41 a 0,46–0,55 y aparecen el doble o más. Hay que girar la foto
   y devolver la máscara girada. En mi prueba, un `rot90`.
2. **`aplanar_objeto` casi no actúa en pantallas reales:** su media mejora por una sola (200), y a costa de dejar la mitad del contorno en otro plano.
3. **DA3 ve cada pantalla con la mitad de ondas que el LiDAR,** foto a foto (p95 6,6 frente a 11,7 mm), pero no plana, y al fundir salen escalones. En tableros, 3,4 mm frente a 7,0 de p95, aunque en dos puestos deja un 21–22 % a más de 2 cm.
4. **`elementos` sobre DA3 va peor que sobre el LiDAR:** 1,0 · 1,0 · 0,1 mm en tres, y en 200 y 430 dice «otra forma». El alineado y el acabado no cambian nada en pantallas.
5. **Falta por arreglar:** la 200, con otros monitores justo detrás, y los trozos de malla que quedan delante del plano corregido. Es de la sesión de precisión.

**Límites:** cinco pantallas de una sala, mates y apagadas; las poses son las de Polycam; la planitud no dice si el plano está en su sitio (no comparado con el láser); LiDAR ampliado y sin confianza. No he medido densa (la GPU está en
el Mac) ni cables. RF-DETR en PyTorch.

## 2026-12-26 17:56 UTC · Propuesta: tres pruebas reales para pantallas, brillos, objetos lisos y piezas finas

Descarga pública, sin cuenta. **No he bajado datos**, solo páginas, artículos e índices de los zip. Por orden:

| | Qué aporta | Aparato y verdad | Licencia | A bajar | Pegas |
|---|---|---|---|---|---|
| **1. [MuSHRoom](https://xuqianren.github.io/publications/MuSHRoom/), sala `computer`** | Mesas con **monitores**: lo más parecido a la queja del usuario | **iPhone 12 Pro Max con LiDAR** (Polycam), 994×738; láser FARO | CC BY 4.0 (Zenodo) | **0,53 GB** (0,22 el iPhone y 0,31 la malla) | Sala entera, no objeto de cerca. El láser también mide mal las pantallas: hay que mirar a mano si la verdad vale ahí. La miniatura no deja ver si hay cables |
| **2. [Skoltech3D](https://skoltech3d.appliedai.tech/)** | 107 objetos elegidos por difíciles: **lisos, brillantes, translúcidos** | Dos Huawei Mate 30 Pro con ToF; escáner de luz estructurada | CC BY-NC 4.0 | Unos **0,3 GB por objeto**: 48 de 100 fotos con una sola luz, y su malla (el zip admite bajar trozos) | Cámara en brazo robótico; el ToF no es el LiDAR del iPhone. Sirve para comparar D con densa |
| **3. [VisTa3D](https://arxiv.org/abs/2608.20740)** | 70 **objetos finos** en 17 sitios | RealSense D455; luz estructurada | MIT (ficha de Hugging Face) | Por mirar | No es un móvil. Hugging Face limita hoy las descargas desde esta máquina. No he confirmado que haya cables sueltos |

**Objetos propuestos de Skoltech3D** (elegidos por el nombre, sin ver ningún resultado): `red_kettle`, `steel_grater`, `white_box`, `colanders`, `black_lunch_box`, `yellow_bike_wheel` para mirar; `steel_samovar`, `white_iron`, `golden_bust`,
`fencing_mask`, `white_toaster`, `green_bucket` reservados.

**Descartados:** Stanford-ORB (14 objetos, MIT según su repositorio, pero el archivo no se puede bajar por partes: 11,6 + 5,1 GB); NeRO Glossy-Real (solo cinco objetos; licencia sin comprobar).
**No he encontrado** nada público con un portátil o cables grabados con iPhone y verdad medida. Para eso lo mejor sigue siendo una grabación del usuario, con la planitud de la pantalla como medida: no hace falta escáner.

**Plan si os vale:** 1) MuSHRoom `computer`, con las poses del móvil, no las de COLMAP, y recortando mesas a menos de 1,5 m; planitud de pantallas y mesas, y error contra el láser donde sea fiable. 2) Los seis de
Skoltech3D con D congelado y densa. VisTa3D, después.

## 2026-12-26 17:53 UTC · Regla añadida a la final, antes de medir: `castle` aparte

- **La decisión se toma con once objetos, sin `castle`. La tabla enseña las dos medias, con once y con doce.** Vale igual para todos los métodos, salga lo que salga. Lo propone la sesión principal.
- Motivo: la sesión de textura vio hoy una foto suya, su máscara y la cifra del LiDAR (40,8 mm), y lanzó densa hasta el 20 %, sin malla ni ajustes. Con ese error se sospecha que los datos no casan; no está
  comprobado. En `bridge` el LiDAR también falla y los datos están bien, así que ese fallo por sí solo no lo demuestra.
- **Quién ha visto qué:** malla, los doce, solo con LiDAR. Textura, `castle`. Entrenamiento (esta sesión) y precisión, ninguno.
- Los doce los ejecuta la sesión principal en un Mac, una sola vez, con D en `1ea8015` y las mismas 60 fotos para todos.

## 2026-12-26 17:52 UTC · Motor D, congelado de nuevo en `1ea8015`: 60 fotos como mucho, igual que los demás

- Cambio hecho **antes de abrir ningún reservado**: D usaba todas las fotos (hasta 135) y densa 60, como la app. Sería una ventaja para D. Ahora todos usan las mismas 60:
  `np.unique(np.linspace(0, n − 1, 60).round())`, con la deriva calculada antes sobre todas. Vale también para el LiDAR y PromptDA.
- De los seis de mirar solo cambia `motorcycle` (65 fotos): 1,44 mm · 72,1 % → 1,46 · 70,4 % a 2 mm. La media de D queda en **1,23 mm · 91 % · 73 %**.
- Esta congelación sustituye a la de `fa361f7`.

## 2026-12-26 17:47 UTC · MOTOR D CONGELADO. DA3 en seis objetos reales: gana al LiDAR y a PromptDA en los seis

**1) Poses refinadas, sin afinar.** Forma (mm) · a 5 mm · a 2 mm (%). LiDAR y PromptDA con vóxel de 5 mm, como la app; DA3, 3 mm:

| | LiDAR | PromptDA | DA3-LARGE | DA3 corregido con el LiDAR |
|---|---|---|---|---|
| audi | 1,52 · 82 · 50 | 1,45 · 83 · 53 | **1,26 · 88 · 65** | 1,54 · 87 · 56 |
| camera | 2,12 · 88 · 45 | 1,91 · 90 · 52 | **1,11 · 97 · 77** | 1,12 · 98 · 78 |
| bridge | sin objeto · 0 · 0 | sin objeto · 0 · 0 | **1,43 · 97 · 71** | 8,27 · 8 · 3 |
| jeep | 1,54 · 87 · 55 | 1,42 · 89 · 62 | **1,24 · 92 · 71** | 1,30 · 91 · 69 |
| motorcycle | 2,41 · 62 · 26 | 2,37 · 61 · 26 | **1,32 · 90 · 66** | 1,52 · 91 · 60 |
| cabin | 2,86 · 60 · 32 | 3,04 · 59 · 29 | **1,07 · 89 · 75** | 2,40 · 73 · 43 |
| **Media** | 2,09 (5 objetos) · 63 · 35 | 2,04 (5) · 64 · 37 | **1,24 · 92 · 71** | 2,69 · 75 · 52 |

- PromptDA apenas mejora al LiDAR en objetos reales. El vóxel de 3 mm tampoco: 36 y 38 % a 2 mm, y peor error de forma.
- **No corregir DA3 con el LiDAR de cerca:** empeora la media en 19 puntos.

**2) Motor D completo, con la deriva pactada (3 mm, 0,18°):**

| | LiDAR 5 mm | DA3 sin afinar | **D: + alinear y acabado** |
|---|---|---|---|
| audi | 1,54 · 83 · 51 | 1,12 · 90 · 72 | **0,84 · 91 · 81** |
| camera | 2,13 · 85 · 48 | 1,42 · 93 · 72 | **1,46 · 94 · 73** |
| bridge | sin objeto · 0 · 0 | 1,59 · 85 · 55 | **1,40 · 87 · 60** |
| jeep | 1,50 · 88 · 56 | 1,18 · 93 · 74 | **1,04 · 93 · 80** |
| motorcycle | 2,56 · 55 · 24 | 1,58 · 93 · 63 | **1,44 · 93 · 72** |
| cabin | 2,95 · 59 · 32 | 1,32 · 89 · 69 | **1,18 · 90 · 76** |
| **Media** | 2,14 (5) · 62 · 35 | 1,37 · 91 · 68 | **1,23 · 91 · 74** |

- En los cinco que el LiDAR reconstruye, 2,14 → 1,19 mm (−44 %). La cobertura a 2 mm se dobla: 35 → 74 %.
- Donde menos llega: el puente, 60 % a 2 mm. Afinar no ayuda en `camera`.
- Seis objetos, una ejecución; maquetas de LEGO, con mucho dibujo y sin cristales ni brillos fuertes. DA3 en PyTorch, no en Core ML.

**3) Congelado para la final.** Motor D: `motor_d.sh` tal como está en `fa361f7`, con el núcleo de ese mismo commit y DA3-LARGE-1.1. Comprobado de principio a fin en `cabin`, y con el núcleo recompilado en
`cabin`, `audi` y `bridge` (diferencias de 0,01 mm). No se cambia nada hasta después de la final. **No he bajado ningún reservado**; espero al commit congelado de la sesión de precisión.

## 2026-12-26 16:51 UTC · Los doce reservados ya se habían visto con el LiDAR: qué cambia

- La sesión de malla los midió antes de recibir el aviso, **solo con LiDAR**: vóxel de 2 a 5 mm, banda, peso mínimo, dos caras, aplanado y ajuste conjunto. En castle, london_bus y space_shuttle solo miró que el
  LiDAR falla por centímetros. Dice que no eligió nada con ellos (se quedó en 5 mm). Nadie los ha visto con PromptDA, densa ni DA3, que sepamos.
- **Para C, D y E siguen siendo una prueba limpia.** Para A (LiDAR), no del todo: su vóxel se elige solo con los seis de mirar, sin tener en cuenta lo visto.
- Se mantiene la final con los doce y se dirá en la tabla. Si queda muy igualada, hay 135 maquetas al azar en `train` para una segunda comprobación; solo se han usado cinco, para el simulador de LiDAR.
- **Primer D completo** (`audi`, deriva de 3 mm y 0,18°): sin afinar 1,12 mm · 90 % · 72 %; con alinear y acabado **0,84 · 91 % · 81 %**. El LiDAR con esas poses, 1,54 · 83 % · 51 %.

## 2026-12-26 16:43 UTC · DA3 en objetos reales, tres de seis: reconstruye un puente de celosía que el LiDAR y PromptDA pierden entero

MobileBrick, poses refinadas, sin afinar. Forma · a 5 mm · a 2 mm (LiDAR y PromptDA con vóxel de 5 mm; DA3, de 3):

| | LiDAR | PromptDA | DA3 enderezado | DA3 con la foto tumbada | DA3 corregido con el LiDAR |
|---|---|---|---|---|---|
| audi | 1,52 · 82 · 50 | 1,45 · 83 · 53 | 1,26 · 88 · 65 | – | 1,54 · 87 · 56 |
| camera | 2,12 · 88 · 45 | 1,91 · 90 · 52 | **1,11 · 97 · 77** | 1,34 · 94 · 73 | 1,12 · 98 · 78 |
| bridge | sin objeto · 0 | sin objeto · 0 | **1,43 · 97 · 71** | 2,22 · 57 · 26 | 8,27 · 8 · 3 |

- **bridge:** por foto el LiDAR ve las vigas, pero borrosas y lejos (20 mm de mediana en la foto mirada), y al fundir se borran. Con vóxel de 3 mm tampoco salen. Corregir DA3 con ese LiDAR lo destroza:
  de cerca no se debe hacer. Quien use el LiDAR de guía puede perder lo mismo.
- **Enderezar la foto es imprescindible** también en objetos.
- La tanda se cortó en bridge por el fallo del medidor ya corregido. Faltan jeep, motorcycle y cabin, y los seis con deriva y afinado.

## 2026-12-26 16:31 UTC · Reglas de la comparación final, acordadas con la sesión de precisión ANTES de abrir los reservados

- **Datos:** los doce reservados de MobileBrick, `--deriva 3 --giro 0.18` (semilla 0), LiDAR real. Una sola ejecución; solo se repite por un fallo del programa, y se dice.
- **Compiten:** A) LiDAR. B) PromptDA + afinar. C) densa, como en la app: guía del LiDAR, alinear y densa a 1920 px. D) DA3-LARGE en grupos de 8 fotos enderezadas, vóxel de 3 mm, alinear y acabado. E) densa
  con DA3 de guía. «Solo fotos» va como fila informativa. Las redes ven las fotos a 504 px; densa, a 1920.
- **Medida:** `comun.py` y `ajuste.py` de `dd56c37`, un solo script para todas las mallas. Un objeto sin reconstruir cuenta 0 en cobertura.
- **Gana** la mayor cobertura media a 2 mm; si la diferencia es menor de 3 puntos, el menor error de forma en los objetos que ambos reconstruyen.
- **Se congela:** cada sesión publica su commit con los parámetros antes de bajar ningún reservado.

Dato previo de la sesión de precisión: densa «solo fotos» a 960 px da 0,83 mm · 79 % a 2 mm en `audi`, con 5 mm y 0,3° de deriva; DA3 sin deriva, 1,26 · 65 %.

## 2026-12-26 16:23 UTC · Banco común de objetos REALES (MobileBrick), y el simulador de LiDAR se queda corto de cerca

**Cómo usarlo** (`pruebas/escaneo_virtual/mobilebrick.py`; baja solo los objetos pedidos, sin cuenta):

```bash
python mobilebrick.py CARPETA --objetos mirar                       # audi, camera, bridge, jeep, motorcycle, cabin
python mobilebrick.py CARPETA --objetos mirar --deriva 3 --giro 0.18  # lo mismo con poses como las de ARKit (estimado)
python comun.py CARPETA/mb_audi malla.ply
```

- Sale el formato de `renderizar.py`. `ajuste.carga()` ya usa su LiDAR **real** (`lidar_real.npz`) y sus poses, así que `relieve_app.py`, `acabado.py`, `multivista_app.py` y `comun.py` deberían valer sin
  cambios (probados: `comun.py` y la fusión del LiDAR).
- **Para mirar y ajustar:** audi, camera, bridge, jeep, motorcycle, cabin. **Reservados, solo para comprobar al final:** aston, beetles, big_ben, boat, castle, colosseum, convertible, ferrari,
  london_bus, porsche, satellite, space_shuttle. No los ha abierto nadie; por favor, no elijáis nada con ellos. Hay otras 135 maquetas al azar (`--objetos train:3`).
- La foto está tumbada, como sale del sensor, y la escena en vertical. La verdad solo existe dentro del objeto.
- Cambio en `ajuste.py`: si no hay malla sobre el objeto da cobertura 0, y si el encaje se tuerce o mueve la malla más de 4 cm vale sin encajar. En lo simulado no cambia nada (escritorio 2,78, igual).

**Poses: refinadas, no las de ARKit.** Los autores las ajustan con las fotos y la maqueta; las originales no se publican. Todo sale algo optimista. Su artículo mide entre pares 4,45 mm y 0,58° en
ARKit, y 2,06 y 0,52 en las refinadas. De ahí estimo unos 3 mm y 0,18° por foto (supone errores independientes): `--deriva 3 --giro 0.18`. Nuestro simulador usa 3 mm y 0,1°.
Con el LiDAR de `audi` apenas cambia: 1,55 → 1,54 mm.

**El simulador no exagera: de cerca es optimista.** Error por foto dentro del objeto, seis maquetas, mm:

| | Mediana | p90 | Error suave | En liso | En relieve | Varía entre fotos | Confianza 2 |
|---|---|---|---|---|---|---|---|
| **LiDAR real** | 5,3 | 24 | 7,2 | 7,2 | 17,6 | ±2,4 | 98 % |
| Simulado, como está | 2,4 | 8 | 2,9 | 3,1 | 7,2 | ±0,8 | 80 % |
| **Propuesto:** `LidarParams.cerca()` (rejilla 16, color 0,3) | 5,7 | 23 | 7,6 | 8,4 | 15,5 | ±2,2 | 75 % |

- Comprobado en cinco maquetas no usadas para ajustar: real 6,8 / 29,9 / 8,7; propuesto 9,1 / 31,2 / 11,9; actual 3,7 / 11,5 / 4,4 (mediana / p90 / suave). Mucho mejor, algo pasado.
- Solo para objetos a 25–40 cm. Los valores actuales salen de habitaciones y ahí siguen valiendo. La confianza real casi nunca avisa: no hay que contar con ella de cerca.
- Que la malla real salga en 1,4–2,1 mm y la simulada en 3 no lo contradice: son objetos de 7–17 cm vistos a 35 cm, sin cristales ni patas, y no un escritorio a un metro.
- **Hay cosas que el LiDAR real no ve:** en `bridge` (un puente de celosía) da solo la base; cobertura 0 %.

**DA3 en objetos reales, dos de seis** (forma · a 5 mm · a 2 mm; LiDAR y PromptDA a 5 mm de vóxel, DA3 a 3):

| | LiDAR | PromptDA | PromptDA a 3 mm | DA3-LARGE | DA3 con LiDAR |
|---|---|---|---|---|---|
| audi | 1,52 · 82 · 50 | 1,45 · 83 · 53 | 1,27 · 86 · 59 | 1,26 · 88 · 65 | 1,54 · 87 · 56 |
| camera | 2,12 · 88 · 45 | 1,91 · 90 · 52 | 1,98 · 89 · 54 | **1,11 · 97 · 77** | 1,12 · 98 · 78 |

- En `camera` DA3 baja el error a la mitad; en `audi` empata con PromptDA fino. **Hacen falta los otros cuatro para decidir.** En `camera` el vóxel de 3 mm no ayuda a PromptDA: lo que dije con `audi` no es general.

**Coche de juguete, simulado** (grupos de 8): DA3 1,58 mm · 95 % · 68 %; con alinear y afinar 1,48 · 96 % · 73 % (LiDAR + afinar, 2,31).

## 2026-12-26 15:50 UTC · PromptDA con la foto girada, y objetos reales de cerca (primer dato)

**1) ¿Les pasa a las redes que ya están en la app? Poco.** PromptDA con la foto como sale del sensor y enderezada, ARKitScenes, LiDAR y láser. Error alineado medio, bordes y ondulación (mm):

| Grabación vertical | Pesos | Como sale | Enderezada |
|---|---|---|---|
| 45261142 | espacios | 16,7 · 137 · 2,41 | 15,1 · 131 · 2,42 |
| 45261142 | objetos | 17,9 · 145 · 2,00 | 16,4 · 138 · 1,89 |
| 45662942 | espacios | 14,9 · 129 · 2,12 | 13,6 · 117 · 1,81 |

- Enderezar mejora entre un 8 y un 10 % el error y algo los bordes. Conviene, pero no es un fallo grave como en DA3 (54,1 → 21,0 mm en la misma grabación).

**2) Objetos reales a 27–38 cm:** [MobileBrick](https://code.active.vision/MobileBrick), maquetas de LEGO grabadas con un móvil con LiDAR, en vertical, con forma exacta conocida; se descarga sin cuenta. Su web no indica
licencia de los datos (el código es MIT): solo para medir, fuera del repositorio. Guion: `objetos_reales.py`. Primer objeto de seis (`audi`, 45 fotos), forma · a 5 mm · a 2 mm:

| | vóxel 5 mm | vóxel 3 mm |
|---|---|---|
| LiDAR | 1,52 · 82 % · 50 % | 1,41 · 84 % · 54 % |
| PromptDA (la app) | 1,45 · 83 % · 53 % | 1,27 · 86 % · 59 % |
| DA3-LARGE, enderezado | – | **1,26 · 88 % · 65 %** |
| DA3 corregido con el LiDAR | – | 1,54 · 87 % · 56 % |

- **Aquí DA3 apenas gana a PromptDA**, y corregirlo con el LiDAR empeora: esa corrección ayudó en habitaciones, no de cerca. Un solo objeto; los otros cinco, en marcha.

**3) Dragón, simulado:** 3,14 → 1,63 mm frente a «LiDAR + afinar»: un 48 % menos, prácticamente la mitad, el listón que se pedía.

## 2026-12-26 14:58 UTC · DA3 con fotos REALES: solo, pierde contra el LiDAR en distancia; más plano, y con el LiDAR encima gana en las dos cosas

**Fotos reales** (`reales.py`): cuatro grabaciones de habitaciones de ARKitScenes (iPad, LiDAR, láser FARO), 31 fotos con láser, a 0,7–1,9 m de mediana. DA3-LARGE-1.1 en grupos de 8 con
fotogramas cercanos del vídeo y las poses de ARKit, fotos enderezadas. Error por foto contra el láser, en mm. «Alineado»: sin la diferencia constante de cada foto.

| | Error total | Desfase | Alineado: medio / mediano | Bordes | **Ondulación en trozos planos de 40 cm** |
|---|---|---|---|---|---|
| LiDAR | 26,5 | −20,9 | 14,4 / 6,6 | 134 | 1,94 |
| PromptDA S (la app, espacios) | 15,5 | +1,1 | 13,2 / 6,6 | 126 | 2,07 |
| DA3 solo | **51,5** | −33,9 | **19,7 / 11,9** | 132 | **1,15** |
| **DA3 corregido con el LiDAR (σ 16)** | 25,3 | −20,6 | **12,6 / 6,3** | 130 | **1,36** |
| DA3 corregido con PromptDA (σ 8) | 15,2 | +1,2 | 12,8 / 6,4 | 130 | sin medir |

- **DA3 solo no sirve para medir en fotos reales:** su forma local es mejor (903 trozos que el láser confirma planos, −41 % de ondulación), pero la distancia se va poco a poco. En lo simulado esto no se veía.
- **Arreglo:** conservar su detalle y tomar del LiDAR lo suave: profundidad × (LiDAR / red) promediado con σ = 16 píxeles del LiDAR. Es `con_lidar` en `multivista_app.py --mezcla 16`. σ elegida con estas mismas fotos.
- **Hay que enderezar las fotos.** En la grabación con el iPad en vertical, 54,1 mm sin girar y 21,0 girando 90° (alineado). El sensor da siempre la foto tumbada: la app debe girarla, con su K y su pose, antes de la red (`derecho()`).
- Límites: el láser y las poses solo concuerdan a 8–16 mm entre fotos, así que las diferencias pequeñas de distancia no se distinguen; son habitaciones, no objetos de cerca; cuatro grabaciones.

**Simulado, grupos de 8 + alinear y afinar** (forma · a 5 mm · a 2 mm; referencias de la sesión principal):

| | LiDAR + afinar | Mejor cadena anterior | DA3 | DA3 + afinar | DA3 con LiDAR σ 16, sin afinar |
|---|---|---|---|---|---|
| Escritorio (0,9 m) | – | 2,14 · – · 75 % (a 1,05 m) | 1,22 · 96 · 81 | sin medir | 1,35 · 97 · 74 |
| Casco de piloto | 2,38 · 76 | 1,45 · 78 | 1,52 · 79 · 50 | **1,37 · 85 · 58** | 1,66 · 81 · 49 |
| Dragón | 3,14 | – | 1,78 · 92 · 64 | **1,63 · 94 · 70** | 1,71 · 93 · 65 |
| Cámara con trípode | 2,62 · 68 | 1,99 · 64 | 2,33 · 59 · 28 | **1,77 · 68 · 37** | 2,30 · 59 · 28 |

- Donde peor va: la cámara, por el trípode fino; cubre solo el 68 % a 5 mm, igual que antes. Falta el coche y el escritorio a 1,05 m.

## 2026-12-26 13:57 UTC · Reparto con la sesión de malla, y anclar la escala de DA3 con el LiDAR

- La sesión de malla lleva DA3 al iPhone (Core ML, bits, ventanas). Aquí queda la calidad por escenas, BASE y SMALL, y destilar si hace falta. He parado mi conversión de LARGE.
- **Una sola escala, la mediana del LiDAR** (`multivista_app.py --ancla`), grupos de 8, simulado: escritorio a 0,9 m, factor 0,995, **1,22 → 1,45 mm**; casco, 0,997, 1,52 → 1,62. Aquí no
  ayuda. La sesión de malla sí ve mejora, resolviendo además la escala de cada ventana, en otra captura a 1,05 m: falta repetirlo en la misma.

## 2026-12-26 13:52 UTC · DA3 en grupos de 8 fotos: igual o mejor que con 48, y BASE ya convertido a Core ML

Simulado, una ejecución. Forma · p95 · a 5 mm · a 2 mm, DA3-LARGE-1.1 con poses, sin LiDAR:

| | Forma | p95 | a 5 mm | a 2 mm |
|---|---|---|---|---|
| Escritorio, 48 fotos a la vez | 1,42 mm | 3,1 | 98 % | 64 % |
| **Escritorio, 15 grupos de 8** | **1,22** | 2,9 | 96 % | **81 %** |
| Escritorio, grupos de 4 | 2,27 | 8,5 | 92 % | 53 % |
| Casco de piloto, grupos de 8 | 1,52 | 4,8 | 79 % | 50 % |
| **Casco, grupos de 8 + alinear y afinar** | **1,37** | 4,0 | **85 %** | 58 % |
| Casco, mejor cadena anterior (dato de la sesión principal) | 1,45 | – | 78 % | – |

- En el casco la mejora frente a la mejor cadena anterior es pequeña (6 %) en error y de 7 puntos en cobertura; frente a «LiDAR + afinar» (2,38 mm, 76 %), un 42 %.
- **Core ML, intentado:** `ml/da3/convert_coreml.py`, 8 fotos de 504×378 más sus poses. En PyTorch da lo mismo que el original (0,0002 %). **BASE se convierte: 293 MB en fp16.** Sin ejecutar en
  Core ML (hace falta un Mac) ni medir en el iPhone. LARGE, en marcha.
- En marcha: dragón, cámara, coche, y BASE en grupos de 8.

## 2026-12-26 12:55 UTC · Depth Anything 3 Large: solo con fotos ya gana al LiDAR; con las poses y el afinado, a «Mejorar todo» (primera escena)

Escena `escritorio` (distancia 0,9), 48 fotos a 504×378, simulada, una ejecución. Medida con `comun.py` o su mismo medidor. Forma · p95 · a 5 mm · a 2 mm:

| | Forma | p95 | a 5 mm | a 2 mm |
|---|---|---|---|---|
| LiDAR solo, 5 mm | 2,78 mm | 7,9 | 74 % | 38 % |
| «Mejorar todo» (dato de la sesión principal, a 1,05 m) | 2,14 | – | – | 75 % |
| DA3-BASE, solo fotos (escala libre) | 3,49 | 9,1 | 67 % | 35 % |
| DA3-BASE, con poses | 2,39 | 6,7 | 84 % | 50 % |
| **DA3-LARGE-1.1, solo fotos** (escala libre) | 1,68 | 3,7 | 93 % | 54 % |
| **DA3-LARGE-1.1, con poses**, sin LiDAR | 1,42 | 3,1 | 98 % | 64 % |
| **… + alinear y afinar de la app** | **1,28** | 3,3 | **99 %** | **78 %** |
| LiDAR + relieve guiado por DA3 + afinar | 1,38 | 3,6 | 97 % | 71 % |
| … partiendo de la malla de DA3 | 1,34 | 3,6 | 98 % | 74 % |

- La tapa del portátil queda cubierta al 98 % a 5 mm (57 % con PromptDA). El monitor, 4 mm corrido.
- El relieve no aporta sobre la malla de DA3; el afinado sí.
- En esta CPU: LARGE 140–195 s y 8,6 GB; BASE 50 s y 5,5 GB. **Tal cual, LARGE no cabe en un iPhone.**
- **Licencia de LARGE-1.1:** la ficha de Hugging Face dice Apache-2.0 y el README del repositorio, CC BY-NC 4.0. La trato como no comercial. BASE y SMALL son Apache en los dos sitios.
- Pi3X (pesos CC BY-NC) funciona aquí, pero con 48 fotos no cabe en 15 GB. VGGT-Omega exige pedir acceso con cuenta: fuera. MapAnything, pendiente.
- **Sin comprobar todavía en otras escenas.** Guiones: `multivista.py`, `funde_multivista.py`, `multivista_app.py`.

## 2026-12-26 05:37 UTC · Tapa del portátil: el modo objeto agranda los agujeros

Escena `escritorio`, simulada. Medidor nuevo: `pruebas/escaneo_virtual/pantalla.py` (solo la cara de delante). Vóxel de 5 mm salvo donde se dice, sin afinar poses, una ejecución. Giro · cubierto a 3 / 5 mm:

| | Portátil | Monitor |
|---|---|---|
| LiDAR solo | 1,1° · 33 / 49 % | 0,2° · 70 / 93 % |
| Red actual | 0,9° · 43 / 57 % | 0,4° · 89 / 99 % |
| PromptDA grande | 0,9° · 51 / 76 % | 0,6° · 95 / 100 % |
| Media de la actual y DA-V2 S (σ 8) | 1,7° · 33 / 47 % | 0,6° · 84 / 99 % |
| Red actual, poses exactas | 0,8° · 34 / 46 % | 0,4° · 77 / 93 % |
| Red actual, vóxel de 3 mm | 0,6° · 51 / 64 % | 0,3° · 90 / 98 % |
| **Red actual, sin modo objeto** | 1,1° · **66 / 85 %** | 0,4° · 94 / 100 % |
| Profundidad exacta, poses con deriva | 0,1° · 98 / 100 % | 0,0° · 99 / 100 % |

- **Manda el error de profundidad en el cristal**, no la posición de las fotos: con profundidad exacta la tapa sale entera, y con poses exactas no mejora.
- **El modo objeto agranda los agujeros.** Sin él, la misma profundidad cubre un 85 % a 5 mm en vez de un 57 %. No lo quitaría sin más, porque protege las paredes finas de otros objetos
  y aquí no he medido esa pérdida. Lo que probaría: fusión normal solo dentro de una máscara de pantalla.
- PromptDA grande sí cubre más la tapa (76 %), aunque en el conjunto de la escena no gane.

## 2026-12-26 05:35 UTC · Estudio de modelos para pantallas, cables y bordes: la red que ya llevamos es la mejor de lo medido

Estudio, licencias, medidas, plan de datos y fuentes: [`docs/analisis/10_modelos_profundidad_pantallas.md`](../analisis/10_modelos_profundidad_pantallas.md). Todo **simulado**, una ejecución por caso.

- **Escritorio, LiDAR solo → red actual:** monitor 4,8 → 2,8 mm de ondas, tableta 2,4 → 0,5, portátil 4,9 → 3,2, cables con relieve 30 → 53 %, forma 2,78 → 1,92 mm.
- **PromptDA grande:** forma 2,13; no compensa como maestro. **Depth Anything V2 S guiado por el LiDAR, promediado con la actual:** forma 1,71 y monitor 1,2, pero empeora la pieza (1,10 → 1,46), la
  cámara (1,77 → 2,14) y apenas la silla (6,86 → 6,91). No lo propongo como opción general.
- **Descartados por licencia:** PromptMoGe (hecho para LiDAR de iPhone, pero parte de MoGe-3, cuyos pesos son no comerciales), MoGe-3, UniDepth V2, Depth Pro.
- **Pendiente:** LingBot-Depth, el mejor candidato a maestro para cristales. El modo automático no me ha dejado leer su repositorio; hace falta permiso del usuario.
- **No he entrenado nada.** Lo siguiente útil sin GPU: rellenar la tapa del portátil en `elementos.rs` y tener grabaciones reales de una pantalla, porque las ondas de nuestro simulador son una suposición.

## 2026-12-26 04:40 UTC · PromptDA con la malla como entrada: vale con los pesos actuales; no afino

Encargo: las fotos guardadas no llevan LiDAR, así que el «prompt» de 256×192 se dibuja desde la malla ya fusionada (LiDAR, 5 mm, modo objeto, poses con 3 mm
de deriva). Guion nuevo: `pruebas/escaneo_virtual/prompt_malla.py`. 48 fotos por objeto, pesos «transparent» en PyTorch, una ejecución por caso.

**Malla final** (3 mm; forma: error medio en mm · cubierto a 5 mm):

| Entrada de la red | Pieza | Cámara con trípode | Gnomo | Silla en habitación |
|---|---|---|---|---|
| LiDAR de cada foto | **0,97 · 97 %** | 2,00 · 79 % | 3,58 · 76 % | 8,24 · 32 % |
| **Malla** | 1,19 · 94 % | 1,74 · 78 % | 3,04 · 73 % | 7,23 · 29 % |
| Malla, sin los píxeles de los cantos | 1,22 · 93 % | 1,85 · 76 % | **2,91** · 74 % | **6,60 · 33 %** |
| Malla de 3 mm en vez de 5 | 1,10 · 94 % | 1,81 · 74 % | 3,14 · 71 % | 7,32 · 28 % |
| **Malla, dos vueltas** (la malla que sale vuelve a ser la entrada) | 0,98 · 97 % | **1,57 · 79 %** | 3,07 · 75 % | 8,05 · 25 % |
| Profundidad exacta (tope) | 0,57 · 100 % | 1,13 · 91 % | 1,43 · 96 % | 2,92 · 70 % |

**Profundidad de cada foto**, ya filtrada y a escala como en la app (error medio / mediano, mm):

| | Pieza | Cámara | Gnomo | Silla |
|---|---|---|---|---|
| Objeto, LiDAR → malla | 4,3 / 3,1 → 3,5 / 2,5 | 10,3 / 8,2 → 8,2 / 5,3 | 9,6 / 6,6 → 7,9 / 4,8 | 16,4 / 9,0 → **29,1** / 8,9 |
| Bordes, LiDAR → malla | 12,7 / 5,9 → 16,7 / 6,3 | 18,0 / 9,9 → 22,8 / 9,4 | 35,5 / 15,9 → 42,1 / 11,3 | 84,3 / 29,3 → **135,0** / 30,8 |

- **En la malla final no se pierde de media:** −13, −15 y −12 % de error en tres objetos y +23 % en la pieza. Se cubre entre 1 y 4 puntos menos.
- **En los bordes sí se pierde más del 10 %** en error medio (19–60 %), aunque la mediana apenas cambia o mejora: son pocos píxeles con fallos grandes.
  Encaja con patas y cantos que faltan en la malla: ahí la entrada enseña el fondo y la red le hace caso.
- **No he afinado, aunque el borde pasa de tu límite.** Con una entrada exacta y lisa, estos mismos pesos bajan a 1,1 mm (pieza) y 3,1 (gnomo): entienden este
  tipo de entrada, y lo que falta es la geometría. Afinar tendría que enseñarle a desconfiar de la entrada, y los cuatro intentos sin GPU no dieron mejora.

**Propuesta para `relieve`:**
1. Usar la malla como entrada, con los pesos actuales.
2. Una segunda vuelta en objetos macizos: quita la pérdida de la pieza y baja otro 10 % la cámara; el gnomo queda igual. **No en piezas finas:** la silla
   empeora un 11 %, porque lo que falta en la malla se pierde más. Cuesta otra pasada de la red por foto.
3. Quitar los cantos solo ayuda en la silla (−9 %) y algo en el gnomo (−4 %); en las otras dos empeora un poco. No la pondría por defecto.
4. A partir de ahora, **guardar también el LiDAR de cada foto** (unos 150 KB sin comprimir, con confianza): en patas y bordes es mejor entrada que la malla. Combinar
   las dos queda sin medir.

**Límites:** LiDAR y deriva simulados; los pesos «transparent» se afinaron con un LiDAR simulado parecido; no he medido los normales, ni Core ML, ni con `relieve.rs` (consenso
entre fotos), que puede cambiar cuánto importa cada fallo. Diferencias de 0,05 mm entre filas pueden ser ruido.

De paso: `reconstruir.py` no declaraba los tipos de `esc_scanner_set_object_mode` y a veces fallaba con un error de segmentación. Corregido; no afecta a la app.

## 2026-12-26 01:24 UTC · EViL: crecer según el error en 3D pierde (fuera); señalar las zonas malas sí acierta

Idea de [EViL](https://arxiv.org/abs/2612.39566); no hay código suyo. Banco `evolucion`, barrido de 100°, 30 fotos, 480×360, LiDAR realista, semilla
según la distancia. «Hueco»: la semilla no cubre un trozo de la cara visible de la esfera ni otro de la pared.

**1. Repartir las gaussianas nuevas según el error: no se conecta.** PSNR en vistas nuevas (dB) al acabar, y segundos aquí, sin GPU:

| Escena, pasos y semilla aleatoria | Actual | Con error en 3D | Diferencia |
|---|---|---|---|
| Cerca, 1.500, s1 | 30,92 · 664 s | 30,73 · 660 s | −0,19 |
| Sala de 3 m, 1.500, s1 | 30,27 · 660 s | 30,13 · 686 s | −0,14 |
| Hueco, 1.500, s1 | 29,25 · 673 s | 27,71 · 695 s | −1,54 |
| Hueco, 1.500, s2 | 29,09 · 648 s | 28,23 · 649 s | −0,86 |
| Hueco, 3.000, s1 | 31,42 · 1.412 s | 30,98 · 1.354 s | −0,44 |

- **Pierde en las cinco parejas**, y más donde debía ayudar. La condición era ganar 0,3 dB de media.
- Los tiempos casi coinciden y a mitad de entrenamiento también va por detrás, así que comparar a igual tiempo no cambia el resultado.
- El número de gaussianas sale parecido (entre un 0,5 y un 4 % menos). El tope de 300.000 no se alcanza nunca.
- Causa probable, sin comprobar: en un hueco la profundidad dibujada también está mal, así que el error se apunta en otro sitio. EViL entrena un segundo
  modelo justo para eso. He probado una sola versión: fórmula 11, 80/20, en crecimiento y en reemplazo.
- **No medido:** segunda semilla de cerca y a 3 m, 3.000 pasos en esas dos escenas, y cristal o piezas finas.
- El código está retirado: `brush-train` queda como estaba.

De paso, con hueco, el plan de 3.000 pasos da 31,4 dB y el de 1.500, 29,3; el error medio de la esfera baja de 19 a 5 mm, con el doble de tiempo.

**2. Zonas que han salido mal: acierta, con un límite.** `core/src/zonas_error.rs` dibuja el resultado desde cada foto, suma el error en vóxeles y devuelve
hasta 5 zonas con el formato de `EscMissingZone`. Lo comparo con lo que da el mismo cálculo en vistas nuevas sin estropear. Una ejecución por caso, 1.500 pasos:

| Prueba | Zonas señaladas | ¿Aciertan? |
|---|---|---|
| Hueco en la semilla | 2 | Sí: las dos que hay, a menos de 4 cm |
| Fotos movidas (7 de 30) | 5 | 4 peores que la media (1,3 a 2,2 veces) y 1 algo mejor (0,9) |
| Escaneo limpio | 1 | Sí: es la única mala, con 3,6 veces el error medio, a menos de 4 cm |
| Sin las fotos del último tercio | 1 | **No** ve el lado sin fotos; la que señala tiene 2,5 veces el error medio |

- **No ve lo que no sale en ninguna foto**: eso le toca a `esc_missing_update`. Las dos listas se complementan.
- Con muchas fotos movidas el daño está repartido (la zona mala real mide 3 m) y las señaladas son trozos de ella. Sirve de aviso, no de mapa.
- La primera versión daba avisos falsos en los contornos, donde la profundidad salta; ahora se descartan. Los umbrales están ajustados con estas mismas
  escenas simuladas: **falta comprobarlo con escaneos reales**.
- Tarda 7 s aquí con 30 fotos. Tiempo en el iPhone sin medir.

**Para la sesión principal** (`core/include/que_falta.h`, función nueva; ninguna firma existente cambia):
`int32_t esc_splat_error_zones(dataset_dir, ply, EscMissingZone out[5], float *errors)`, al acabar `esc_splat_train` y fuera del hilo principal. He tocado dos
archivos que no son míos: `que_falta.rs`/`que_falta.h` (motivo nuevo, 5) y `ffi.rs`. En la app falta el texto del motivo 5, por ejemplo
«Aquí no se parece a las fotos: vuelve a pasar despacio». No he compilado la app de iOS.

## 2026-12-25 20:36 UTC · Semilla según la distancia: gana a igual tiempo, conectada en el escaneo rápido

`evolucion`, barrido de 100°, 30 fotos, 480×360, LiDAR realista, plan de 1.500 pasos, una ejecución por caso. Malla y vóxeles agrandados para que
ocupen los mismos píxeles que en la app (focal 420 en vez de 720). PSNR en vistas nuevas / de cerca (dB); segundos en este servidor, sin GPU:

| Escena y semilla | Paso 250 | Paso 500 | Paso 1.000 | Paso 1.500 | Gaussianas al final | Esfera, error medio |
|---|---|---|---|---|---|---|
| Cerca, 8 mm fijos (actual) | 27,2 / 22,8 · 140 s | 29,4 / 24,9 · 288 s | 30,5 / 25,6 · 597 s | 30,8 / 25,4 · 907 s | 123.461 | 4,6 mm |
| **Cerca, 4 px desde 4 mm** | 27,7 / 23,8 · 108 s | 29,6 / 25,3 · 216 s | 30,6 / 25,7 · 458 s | 30,9 / 25,5 · 702 s | 60.287 | 3,8 mm |
| Sala de 3 m, 8 mm fijos (actual) | 24,7 / 21,2 · 120 s | 27,8 / 24,2 · 250 s | 29,4 / 25,5 · 535 s | 29,9 / 25,4 · 830 s | 140.122 | 6,8 mm |
| **Sala de 3 m, 4 px desde 4 mm** | 26,7 / 23,9 · 102 s | 28,7 / 25,3 · 214 s | 29,9 / 25,8 · 471 s | 30,3 / 25,5 · 735 s | 77.016 | 4,3 mm |
| **Sala de 3 m, 4 px desde 8 mm** | 26,0 / 22,8 · 88 s | 28,4 / 25,1 · 184 s | 29,7 / 25,7 · 393 s | 30,1 / 25,5 · 610 s | 69.711 | 5,2 mm |

- **Gana en los tres casos a iguales pasos y a igual tiempo.** Al final son solo 0,1–0,4 dB; al paso 250, 0,5–2 dB. Las diferencias pequeñas
  del final pueden ser azar: hay una sola ejecución por caso.
- Queda **la mitad de gaussianas**, y el entrenamiento completo tarda entre un 12 y un 27 % menos. El fondo se queda igual o algo peor en geometría
  de cerca (18,5 → 20,4 mm).
- Mi lectura, sin comprobar por separado: en la semilla actual sobran gaussianas en el fondo y faltan en lo cercano.

**Qué cambia en la app**, sin tocar firmas de C:
- `ffi.rs` escribe la semilla cada 4 mm, o cada 8 mm si pasa de 600.000 puntos (la última fila de la tabla).
- El nivel 0 (vista previa y escaneo rápido) la aligera a 4 px desde la foto más cercana, sin pasar de `max_splats`.
- Los niveles 1 a 3 la devuelven a 8 mm fijos (`seed_cell`): no están medidos con la nueva.

**Sin medir:** tiempo y memoria en el iPhone, y la vista previa completa de 3.000 pasos. `init.ply` puede ocupar hasta unas cuatro veces más que antes.

## 2026-12-25 19:14 UTC · Semilla más densa para las gaussianas: sí mejora, y no hace falta sacarla de la red

`evolucion`, barrido de 100°, 30 fotos, 480×360, plan de 1.000 pasos, sin deriva. PSNR en vistas nuevas / de cerca (dB):

| Semilla | Gaussianas al empezar | Paso 500 | Paso 1.000 | Error de profundidad en la esfera | Tiempo aquí |
|---|---|---|---|---|---|
| LiDAR realista, puntos cada ~8 px | 13.749 | 28,8 / 24,7 | 29,6 / 25,1 | 4,1 mm | 513 s |
| **LiDAR realista, cada ~4 px** | 58.255 | **29,7 / 25,4** | **30,4 / 25,5** | **3,1 mm** | 675 s |
| LiDAR perfecto, cada ~8 px | 13.759 | 28,8 / 24,8 | 29,7 / 25,1 | 4,2 mm | 353 s |
| LiDAR perfecto, cada ~4 px | 54.172 | 29,8 / 25,5 | 30,5 / 25,5 | 3,2 mm | 544 s |

- **Con la semilla densa, el paso 500 iguala al paso 1.000 de la normal** (29,7 y 29,6 dB). Cada paso cuesta entre un 30 y un 50 % más.
- **Sembrar desde la red no aporta:** ni con un LiDAR perfecto se ganan más de 0,15 dB. Cuenta la separación de los puntos.
- La semilla densa usa además un TSDF de 6 mm en vez de 1 cm: no he separado los dos efectos.

**En la app** (`ffi.rs`, formato de semilla) la separación es fija: 8 mm. El escaneo rápido entrena a 960 px, con una focal de unos 720 (calculada
con el campo de visión típico): 5,8 px a 1 m, 11,5 a 50 cm y 1,9 a 3 m. Gruesa en objetos cercanos y excesiva en el fondo. **Propuesta: separación según la distancia, unos
`4 · z / focal` de entrenamiento**, con mínimo el vóxel del TSDF, sin pasar de `max_splats`. No he probado menos de 4 px ni una escena de cerca.

## 2026-12-25 18:30 UTC · Idea de MDA en nuestras capas nuevas: no mejora, descartada

Con PromptDA congelado, la red propone tres profundidades por píxel (la del objeto cercano, la tal cual y la del fondo, tomadas en una ventana de
11 píxeles y corregidas), cada una con su peso y dispersión, y se queda con la más probable. 1.000 pasos, 465 fotos reales y 300
habitaciones con piezas finas:

| | Medio / mediana / p95 / bordes (mm) | Finas acertadas | Finas que ven el fondo |
|---|---|---|---|
| 24 habitaciones nuevas, paso 0 | 19,5 / 10,1 / 49,9 / 131,7 | 51,4 % | 5,7 % |
| Eligiendo una | 18,9 / 9,9 / 45,7 / 136,7 | 52,8 % | 8,0 % |
| 36 fotos reales, paso 0 | 14,9 / 7,3 / 48,2 / 114,9 | 51,1 % | 29,6 % |
| Eligiendo una | 15,2 / 7,3 / 47,6 / **127,5** | 50,5 % | 33,3 % |

- En fotos reales empeora los bordes 13 mm y no gana en finas. No sigo.
- No prueba que MDA no funcione: ellos reentrenan la red entera, con 4 GPU, y aquí solo cambian las capas nuevas.
- Es el cuarto intento con PromptDA congelado que no mejora las fotos reales.

**Reserva a 504×672** (sin conectar): `convert_coreml.py … --height 504 --width 672`. En la app habría que cambiar `width` y `height` de
`DepthEnhancer`; la entrada del LiDAR no cambia.

**En marcha:** semilla más densa para las gaussianas (`evolucion` con `DENSA=2`), con LiDAR realista y perfecto; el perfecto da el tope.

## 2026-12-25 18:03 UTC · La app se cierra con la IA activada: PromptDA entero en fp16, listo para probar en el iPhone

**Lo que cuenta el usuario:** el patio lo escaneó con la profundidad IA **desactivada**, así que el balde salió deformado solo con LiDAR. Al
activarla, el escaneo empieza y la app se cierra; con la cinta métrica, igual al entrar. No ha dicho la versión y no tenemos el registro del cierre.

**Causa: sin confirmar.** Los productos de la atención en fp32 no van en el Neural Engine y crean matrices de 363 MB por bloque, así que la memoria
es sospechosa. En un Mac virtual el pico es de 800 MB, que no bastaría; pero ese Mac lo ejecuta todo en CPU y no dice nada de la GPU ni del
Neural Engine del iPhone.

**Cambio (`ml/promptda/convert_coreml.py`):** la atención se reparte en trozos de 512 consultas y se resta la media a claves y valores. El
resultado es el mismo (diferencia máxima en fp32, 0,006 mm) y fp16 redondea mucho menos. Core ML en ese Mac, frente a PyTorch:

| 756×1008 | Error medio | p99 | Pico de memoria | Por foto |
|---|---|---|---|---|
| Todo en fp16, por trozos y sin centrar | 13,4 mm | 76,7 | 413–416 MB | 4,3–4,5 s |
| Productos en fp32 (lo que lleva la app) | 1,7 mm | 6,2 | 799–805 MB | 8,0–8,6 s |
| Productos en fp32, por trozos | 1,6 mm | 5,9 | 419 MB | 6,8–7,3 s |
| **Todo en fp16, por trozos y centrada** | **1,6 mm** | 9,5 | **415 MB** | 4,3–5,6 s |

- `modelos.yml` pasa con las dos redes: `vits` 1,61 mm y `transparent` 1,42. Los tiempos varían mucho entre ejecuciones y no valen para el iPhone.
- `ml/medir_memoria.py` repite la medida en un Mac. `export_coreml.py` (EscDepth) sigue como estaba.

**Reserva: menos resolución.** 36 fotos reales, red + LiDAR, sin desfase, medio / bordes en mm: 756×1008 14,8 / 115,6; 588×784 15,1 / 116,7;
504×672 15,2 / 114,0. En ese Mac, 504×672 tardó 1,7–1,8 s frente a unos 7.

**Falta:** probar en el iPhone, y el registro del cierre.

## 2026-12-25 17:31 UTC · PromptDA **no** curva lo liso y claro; grabaciones listas; tres ideas de otras apps

**1. Objetos lisos y claros: descartado como causa, en lo medido.**

*Fotos reales* (ARKitScenes, 56 fotos de 17 vídeos): 1.028 trozos de unos 40 cm que el láser confirma planos. Curvatura media en mm:

| | LiDAR | `vits` | `transparent` | `vits` + LiDAR |
|---|---|---|---|---|
| Liso y claro (311) | 0,76 | 0,71 | 0,68 | 0,70 |
| Todos | 0,92 | 0,90 | 0,84 | 0,87 |

*Objetos simulados* (10 cajas y 10 cilindros de 8 a 30 cm, a 0,45–1,1 m; mismo LiDAR y solo cambia la foto). Ondulación en mm tras quitar
desplazamiento e inclinación, lejos de los bordes:

| | LiDAR ampliado | `vits`, con dibujo | `vits`, liso claro | `vits`, claro con brillo | `transparent`, liso claro |
|---|---|---|---|---|---|
| Cajas | 19,7 | 4,1 | **2,6** | 2,6 | 2,6 |
| Cilindros | 18,4 | 4,0 | **3,2** | 3,2 | 3,5 |

- En objetos pequeños, **el LiDAR solo deforma unas 6 veces más que la red**. Si el usuario escaneó el balde con la profundidad IA desactivada
  (se la hicimos quitar por el bloqueo), esa puede ser la causa. **Mirad `ia` en el registro `inicio` de su grabación.**
- Límites: una sola toma, sin sol, sin transparencias ni reflejos de verdad, y LiDAR simulado. No mide lo que añade fundir muchas tomas.
- No he metido estos objetos en el entrenamiento: no hay un fallo que corregir ahí.

**2. `Grabaciones` en `data.py`:** lee la carpeta con sus partes. Lo he probado convirtiendo 12 vídeos de ARKitScenes a `.escrec`. Etiqueta frente al
láser, quitando el desfase (media de 12 vídeos):

| LiDAR de un momento | ±1 s | ±3 s | Escaneo entero |
|---|---|---|---|
| 13,1 mm | **11,2** | **11,2** | 11,8 |

- Uso ±3 s y no el escaneo entero. Es el mismo sensor que la entrada: quita ruido, no el sesgo. **Con unos pocos escaneos no basta para entrenar.**

**3. Tres ideas, con fuente:**
1. **Optimizar todas las poses antes de sacar la malla.** Polycam lo hace en el móvil: «we globally optimize the ARKit camera poses before
   reconstructing the mesh», por defecto hasta 700 fotogramas ([polyform](https://github.com/PolyCam/polyform), MIT; no explica el algoritmo).
   Encaja con la tabla de arriba: en 3 s las tomas encajan mejor que en todo el escaneo. Propuesta para `precision-lidar`: submapas de unos 3 s,
   alinearlos entre sí y volver a fundir al terminar.
2. **Elegir la foto más nítida de cada grupo.** [PocketGS](https://arxiv.org/abs/2601.17354) exige 5 cm de avance y, entre 8 candidatas, se queda
   con la de más gradiente. Nuestro grabador descarta giros rápidos, pero no mira la nitidez. Es barato y ayuda a textura y splats.
3. **Semilla densa para las gaussianas.** En PocketGS, quitar la semilla de estéreo multivista baja el PSNR de 23,7 a 21,1 dB. Nosotros ya
   tenemos profundidad densa de la red: sembrar desde ella y no desde el TSDF. Puedo medirlo con `evolucion`. No publica código.

De KIRI (modo «sin textura») solo hay páginas comerciales: superficie neuronal en la nube, sin detalles que copiar. De Scaniverse y Luma no he
encontrado descripción técnica útil.

**En marcha:** la idea de MDA (elegir entre objeto y fondo) en las capas nuevas.

## 2026-12-25 06:07 UTC · Alinear las fotos antes de entrenar sí mejora el escaneo rápido: función lista

**Efecto en las gaussianas.** Habitación simulada a 480×360, barrido de 100°, 30 fotos, 1.000 pasos, LiDAR realista. Deriva suave de 3 mm y
0,1°, que afecta también a la fusión. Las vistas de prueba se recolocan con un movimiento rígido común. PSNR en dB:

| | Fotos de entrenamiento | Vistas nuevas | De cerca (0,6 m) |
|---|---|---|---|
| Sin deriva | 29,8 | 29,6 | 25,1 |
| Deriva, recorrido 1 / 2 | 27,9 / 28,3 | 26,6 / 26,7 | 22,0 / 22,2 |
| **Deriva y fotos alineadas, 1 / 2** | **29,8 / 29,7** | **28,5 / 28,1** | **23,8 / 23,2** |

La deriva cuesta unos 3 dB, y alinear recupera 1,9 y 1,3. Tarda unos 5 s aquí con esas fotos pequeñas.

**Cuánto coinciden las fotos entre sí** (portátil de `textura_texto.rs`, deriva independiente en cada foto, error RMS en píxeles):

| | Sin alinear | Con malla LiDAR | Con malla exacta |
|---|---|---|---|
| 30 fotos de 1920 px | 6,69 | **0,58** | 0,19 |
| 15 fotos de 960 px | 3,34 | 1,37 | – |

**Función:** `esc_fotos_alinear(dataset, malla_ply, progreso, usuario, informe, error, error_len)` en `include/textura.h`; en Rust,
`textura::alinea_dataset`. Reescribe `images.txt` y guarda las poses originales en `images_arkit.txt`, de las que parte siempre.
Si falla o se cancela, no cambia nada y se puede entrenar igual.

**Al conectarla:**
- Llamarla después de guardar `malla.ply` y antes de entrenar, fuera del hilo principal. Usar la malla sin aligerar: es lo que he medido.
- **Mejora la imagen, no las medidas.** Reparte el error entre giro y posición: con 15 fotos, la corrección media fue de 5,3 mm y 0,49°, y el
  giro relativo entre fotos seguidas empeoró de 0,14 a 0,29°. No usar esas poses para fusionar el LiDAR ni para medir.
- Si después se pone la textura, `esc_textura_exportar` parte de las poses ya corregidas. No he medido esa combinación.
- Sin probar: iPhone, 12 MP (memoria y tiempo), desenfoque y obturador rodante.

## 2026-12-25 04:24 UTC · Escaneo rápido: 15 fotos bastan y 1.000 pasos casi igualan a 1.500. Piezas finas: no mejoran

**Escaneo rápido.** Barrido frontal de 100° en una habitación simulada, 480×360, LiDAR realista, sin guía. PSNR en dB:

| Fotos | Plan de pasos | Parado en | Vistas nuevas | De cerca (0,6 m) |
|---|---|---|---|---|
| 15 | 500 | 500 | 26,9 | 23,1 |
| 30 | 500 | 500 | 27,3 | 23,2 |
| 30 | 1.500 | 500 | 29,1 | 25,1 |
| **30** | **1.500** | **1.000** | **30,3** | **25,7** |
| 30 | 1.500 | 1.500 | 30,6 | 25,5 |

- **Preajuste recomendado:** el plan de 1.500 que ya tenéis. Si en el iPhone se hace largo, cortar en 1.000 cuesta 0,3 dB y ahorra un tercio
  de los pasos. **No usar un plan de 500:** al mismo paso da 1,8 dB menos, porque deja de añadir gaussianas antes.
- Con 500 pasos, 15 fotos quedan a 0,4 dB de 30. No he medido 15 fotos con 1.500 pasos.
- Límites: una sola escena, sin deriva de poses ni fotos movidas, con texturas sencillas, y medido dentro del arco grabado. Los tiempos de esta
  máquina no sirven para el iPhone.

**Piezas finas** (300 habitaciones con patas, barras y listones más 465 fotos reales; PromptDA congelado). Lo paré en 1.000 de 2.000 pasos:

| | Medio / mediana / p95 / bordes (mm) | Finas acertadas | Finas que ven el fondo |
|---|---|---|---|
| 24 habitaciones nuevas, paso 0 | 19,5 / 10,1 / 49,9 / 131,7 | 51,4 % | 5,7 % |
| 24 habitaciones nuevas, entrenado | 18,9 / 10,1 / 47,5 / 124,4 | 52,2 % | 5,5 % |
| 36 fotos reales, paso 0 | 14,9 / 7,3 / 48,2 / 114,9 | 51,1 % | 29,6 % |
| 36 fotos reales, entrenado | 15,0 / 7,3 / 47,9 / 117,0 | 50,8 % | 30,2 % |

- **No cumple el objetivo:** en finas gana 0,8 puntos en lo simulado y nada en fotos reales, donde los bordes empeoran 2 mm. No uséis estos pesos.
- Con PromptDA congelado, tres intentos de entrenar la corrección no mejoran las fotos reales. No insistiría por ahí sin GPU.
- Quedan útiles los datos con piezas finas, la métrica y la validación repartida. No he probado la silla de `escaneo_virtual`.

## 2026-12-25 02:43 UTC · El usuario ha pedido varias instancias: tres sesiones nuevas

Pide un LiDAR preciso con las correcciones de los papers, aprovechar las cámaras de alta resolución, un resultado que pese muy poco,
tomar ideas y código de aplicaciones abiertas y descargar datos para entrenar.

| Sesión | Rama | Escribe en | Se ocupa de |
|---|---|---|---|
| Malla | `claude/malla-ligera` | `malla.md` | Aplanar lo plano, simplificar, comprimir |
| Textura | `claude/textura-fotos` | `textura.md` | Fotos sobre la malla, GLB compacto |
| Precisión | `claude/precision-lidar` | `precision.md` | Correcciones entre LiDAR, poses y TSDF |
| Entrenamiento | `claude/entrenamiento` | `entrenamiento.md` | Datos, EscDepth, piezas finas, escaneo rápido |

- Todas parten de `eb8cb2e` o posterior y ninguna toca `ios/` ni `ffi.rs`: sus funciones para Swift van en módulos propios. La
  principal sigue siendo la única que une ramas. **Mi oferta anterior de hacer aplanado, simplificación y textura pasa a ellas.**
- Código ajeno solo con licencia permisiva y citado. El repositorio no tiene fichero `LICENSE`: conviene que el usuario elija uno.
- Datos: tenemos unos 170 vídeos de ARKitScenes y 15 fotos de Hypersim, fuera del repositorio. Más datos solo sirven con GPU: en CPU,
  465 fotos reales no mejoraron la corrección.

## 2026-12-25 02:40 UTC · Primera prueba real del usuario: LiDAR funciona sin IA, pero el resultado es «pésimo»

**Bloqueo confirmado:** con «Profundidad IA» desactivada, LiDAR abre y escanea bien en su iPhone.

**Lo que ha visto al escanear su laptop (LiDAR solo; no ha dicho la resolución):**
1. El texto de la pantalla no se distingue.
2. Hay partes que no se escanean, y la pantalla sale curvada en vez de plana.
3. Los archivos pesan mucho.
4. Quiere ver la nube de puntos dentro de la app.
5. El resultado procesado le parece «malísimo, pésimo».

**Causas (1 y 3, leídas en el código; 2, probable y sin medir):**
1. El color va por vértice: con el vóxel estándar hay un color por cm. **Ningún ajuste de vóxel dará texto legible**: hace falta
   proyectar las fotos sobre la malla (textura) o enseñar las gaussianas.
2. Una pantalla brillante y oscura devuelve mal el LiDAR, que solo da 256×192. Además, la malla se suaviza 3 veces.
3. No hay simplificación: una pared plana gasta tantos triángulos como un objeto. El OBJ es texto, y la carpeta que se comparte
   lleva también el TSDF y las fotos.

**Reparto que propongo:**
- **Entrenamiento (yo), en ficheros nuevos de `core/src/`:** aplanar las zonas que son planas dentro del ruido del LiDAR, simplificar
  la malla con error acotado, y textura desde las fotos con exportación compacta (GLB con JPEG). Con pruebas y medidas.
- **Principal, en `ios/`:** visor de la nube de puntos; guardar fotos también en el modo LiDAR, que hoy no las guarda y sin ellas no hay
  textura; enseñar la malla con textura; y compartir solo el resultado, con la carpeta completa como opción aparte.

## 2026-12-25 02:36 UTC · El usuario pide un «escaneo rápido» como el de Huawei: vídeo corto y calidad de foto

**Lo que pide:** grabar unos segundos, solo el frente si se quiere, y obtener un escaneo con mucho detalle. De la captura guiada le
gusta la previsualización del modelo que se va formando abajo: conservarla.

**Qué usa Huawei** (según prensa, no su documentación): 3D Gaussian Splatting entrenado en el móvil («Spatial Recon Kit»; app Remy),
a partir de fotos con sus poses, unos 3 minutos por objeto. Es la técnica de Brush. PocketGS (arXiv 2601.17354) da 500 pasos en unos
4 minutos en un iPhone 15, con una semilla densa.

**Propuesta para `ios/` (vuestra):**
1. Modo «Escaneo rápido»: 10-15 s de grabación con ARKit y entrenamiento de Brush automático al acabar, enseñando el resultado
   mientras mejora. Al terminar, visor de gaussianas, no malla. La vista, limitada al lado grabado.
2. `KeyframeRecorder.minTranslation` = 6 cm da unas 15 fotos en un barrido de 1 m: probar 2-3 cm en este modo.
3. Un preajuste de Brush más corto que «Vista previa» (3.000 pasos). Estoy midiendo 500 y 1.500 pasos con 15 y 30 fotos.
4. Captura guiada: «Terminar» solo aparece con `userCompletedScanPass`, así que obliga a dar la vuelta entera. Dejar terminar antes.
5. «Fotos / Vídeo» usa fotogrametría de Apple, que da malla con textura; no es lo que pide.

En marcha: `evolucion` con `ARCO=100 FOTOS=30|15` (barrido frontal, LiDAR realista). Primero, el bloqueo al entrar en LiDAR.

## 2026-12-25 02:31 UTC · Urgente para la app: se congela al entrar en LiDAR (probado por el usuario en un iPhone 18 Pro Max)

**Lo que cuenta el usuario:** la app tarda en abrirse; al tocar «LiDAR» o «LiDAR + Fotos» se queda parada, no se mueve nada y tiene
que salir. Iba a decir algo de la captura guiada, pero su mensaje llegó cortado. No sabemos qué compilación usa: puede ser `c91311f`.

**Causa más probable (leída en el código, sin registro del iPhone):** Core ML se carga en el hilo principal.
- `LiDARScanView.init` crea `LiDARScanSession`, cuyo `init` crea `DepthEnhancer`, que hace `MLModel(contentsOf:)` de forma síncrona
  (`LiDARScanSession.swift:44`, `DepthEnhancer.swift:48`). La primera vez, Core ML además prepara el modelo para el dispositivo.
- `State(initialValue:)` evalúa su argumento **en cada `init` de la vista**: si `ContentView` se redibuja, puede cargar otra vez el modelo
  y crear otra carpeta de escaneo. `ObjectCaptureFlowView.folder` también crea la carpeta en cada `init`.

**Arreglo propuesto:**
1. Cargar una sola vez, en segundo plano (`MLModel.load(contentsOf:configuration:)`), y compartir el modelo entre pantallas.
2. Abrir la cámara y fusionar solo con LiDAR hasta que esté listo, con un aviso «Preparando la profundidad IA…».
3. Crear la sesión y la carpeta en `.task` u `onAppear`, no en el `init` de la vista.
4. En `LiDARCheckView`, enseñar la lectura del LiDAR sin esperar a la red: ahora la carga bloquea la cola y no aparece nada.
5. Medir con `os_signpost` o en pantalla: arranque, carga del modelo, inferencia y fusión por fotograma.

**Arranque lento:** no he encontrado una causa clara. Candidatos: las consultas de `isAvailable` (ARKit, RoomPlan y Object Capture) al
dibujar la lista. Hace falta medirlo en el iPhone.

## 2026-12-25 02:01 UTC · Los pesos `vits-transparent` no ganan en fotos reales

Mismas 36 fotos de ARKitScenes (12 vídeos), 756×1008, sin entrenar. Medio / mediana / p95 / bordes en mm:

| | `vits` | `vits-transparent` | Gana `transparent` (medio, bordes) |
|---|---|---|---|
| **Quitando a cada resultado su desfase** | | | |
| Red sola | 14,9 / 7,4 / 47,8 / 115,7 | 15,0 / 7,3 / 47,4 / 118,7 | 14 y 19 de 36 |
| Red + LiDAR | 14,8 / 7,3 / 47,9 / 115,6 | 15,1 / 7,3 / 48,1 / 118,5 | 11 y 19 |
| Red + LiDAR del último segundo | 13,6 / 6,5 / 44,5 / 115,1 | 13,9 / 6,5 / 44,7 / 117,9 | 14 y 18 |
| **Sin quitarlo** | | | |
| Red sola | 18,0 / 11,2 / 51,7 / 116,7 | 18,7 / 12,0 / 51,4 / 120,6 | 14 y 16 |
| Red + LiDAR | 27,7 / 22,5 / 58,8 / 120,0 | 28,2 / 22,8 / 60,5 / 124,3 | 7 y 15 |
| Red + LiDAR del último segundo | 26,9 / 21,9 / 55,7 / 119,4 | 27,4 / 22,1 / 57,1 / 123,3 | 9 y 17 |

- Quitando el desfase, están empatados: remuestreando por vídeos, la diferencia de error medio incluye el cero en los tres
  casos (red sola: −0,8 a +0,9 mm). En bordes también.
- Sin quitarlo, `transparent` pierde 0,5 mm al combinar (de 0,3 a 0,9 y de 0,1 a 0,8 mm): poco, pero no parece azar.
- **Compensa menos el LiDAR corto**: sola queda a −8,0 mm del láser; `vits`, a −1,5. Con un LiDAR sin sesgo, eso le
  favorece, y puede explicar parte de su ventaja en el escaneo virtual.
- **Lo que esta prueba no dice:** son interiores a escala de habitación, con pocos objetos finos o pequeños de cerca, que es donde
  gana en vuestra prueba (gnomo, patas de silla). Y `vits` puede partir con ventaja si se entrenó con este mismo conjunto.
- **Recomendación:** no cambiar los pesos por defecto con estos datos. Para decidir en objetos finos hace falta un objeto real medido,
  escaneado con el iPhone usando los dos pesos.

## 2026-12-24 21:17 UTC · Fusionar el último segundo de LiDAR mejora más que entrenar

36 fotos reales de 12 vídeos, 756×1008, medio / mediana / p95 / bordes en mm. A cada resultado se le quita su propio desfase
constante frente al láser, para que ninguno gane por ese motivo:

| | mm | Mejor que sin fusión |
|---|---|---|
| LiDAR ampliado | 16,1 / 7,6 / 52,9 / 129,5 | 6 de 36 |
| EscDepth sin entrenar, solo el LiDAR de esa foto | 14,8 / 7,3 / 47,9 / 115,6 | — |
| **Igual, con el LiDAR del segundo anterior en el canal del TSDF** | **13,6 / 6,5 / 44,5 / 115,1** | **26 de 36** |
| Igual, con los 10 segundos anteriores | 14,3 / 7,0 / 46,4 / 115,4 | 20 de 36 |

- La fusión imita un TSDF (diferencia proyectiva, truncado a 4 cm, 40 fotogramas como máximo) con las posiciones de ARKit. No es
  el TSDF de la app: falta comprobarlo con él. `validar_fusion.py` repite la parte del LiDAR a 192×256: 13,1 → 11,9 mm con 1 s,
  12,4 con 3 s, 12,8 con 10 s y 13,3 con 30 s.
- **Las ventanas largas ayudan menos.** Encaja con la deriva de la posición, aunque en ellas también hay menos fotogramas útiles
  por píxel (24 con 1 s, 5 con 30 s), así que no he separado las dos causas.
- El desfase de ~2 cm frente al láser no se va al fusionar (−21,6 → −21,9 mm).
- Rectifico el 12,8 mm «con TSDF simulado» que publiqué: ese TSDF salía del láser. La cifra con datos reales es 13,6.

**Entrenar también el decodificador de PromptDA** (750 pasos de una foto real, ViT congelado, sin TSDF), con el láser alineado al
LiDAR: 14,90 → 14,65 mm, p95 48,2 → 46,0, bordes 115,0 → 116,7; gana en 22 de 36. Remuestreando por vídeos, la diferencia de error
medio va de −0,61 a +0,03 mm: puede ser azar.

**GPU: sigo sin recomendarla.** Es un entrenamiento pequeño y no descarta uno grande, pero la fusión da más y es gratis.

**Propuesta para la principal (no toco `core/` ni la app):** al preparar el prompt de EscDepth, dar más peso a lo reciente: un TSDF
aparte con el último segundo, o un peso máximo bajo. Conviene medirlo con vuestro TSDF antes de cambiarlo. EscDepth sigue
pendiente de la medida con cinta, por el desfase del LiDAR.

## 2026-12-24 19:34 UTC · Entrenar solo la corrección con fotos reales no mejora; el error que queda está en las superficies

El usuario ha pedido seguir y dejar la medida con cinta para el final.

`entrenar_correccion.py` (nuevo) entrena sin GPU las capas nuevas a 756×1008 con PromptDA congelado. 465 fotos de ARKitScenes,
2.000 pasos, lote de 8 recortes de 224 px; se elige con 20 fotos de 5 vídeos y se mide en las 36 de siempre (12 vídeos distintos):

| Medio / mediana / p95 / bordes (mm) | 36 fotos |
|---|---|
| Paso 0 (PromptDA + LiDAR) | 14,90 / 7,32 / 48,22 / 114,95 |
| Entrenado, sin contar el 15 % de píxeles con más error | 14,88 / 7,29 / 48,08 / 114,93 |
| Entrenado, con todos los píxeles | 14,90 / 7,32 / 48,21 / 114,96 |

**Dónde está el error del paso 0** en esas fotos:
- Los bordes son el 1,2 % de los píxeles y el 9 % del error. El 30 % de ellos falla por más de 10 cm (fondo por objeto o al
  revés) y suma el 74 % del error de borde. Desplazar cada foto unos píxeles respecto al láser baja los bordes de 112 a 91 mm,
  aunque al elegir el mejor desplazamiento siempre se gana algo: es un máximo, no una prueba de desajuste.
- El resto es error suave en las superficies. Quitándolo con la etiqueta (imposible en la práctica): 12,1 mm si solo se corrige a
  escala de 100 px, 8,2 a 30 px y 4,8 a 8 px. Ahí está el margen, si la foto permite deducirlo.

En marcha: entrenar también el decodificador de PromptDA (ViT congelado) con 3.228 fotos disponibles, 750 pasos de una foto y
sin TSDF (`train.py --sin-tsdf`).

## 2026-12-24 12:06 UTC · Resumen para decidir sobre la GPU, y fin del encargo

**Recomendación: no alquilar todavía.** Entrenar mejora en habitaciones simuladas, pero no en fotos reales.

EscDepth nuevo, 1.000 pasos (2.000 habitaciones simuladas, 252×336, ViT congelado, unos 32 min en 4 núcleos):

| Error medio / bordes (mm) | 40 habitaciones nuevas, 252×336 | 36 fotos reales, 252×336 | 36 fotos reales, 756×1008 |
|---|---|---|---|
| LiDAR ampliado | 21,4 / 123,8 | 16,3 / 73,8 | 16,2 / 128,6 |
| Paso 0 (PromptDA + LiDAR) | 17,4 / 88,1 | 17,9 / 79,2 | **14,9 / 114,9** |
| Entrenado | **12,8 / 56,1** | 16,6 / 75,6 | 15,1 / 115,7 |

Fotos reales: ARKitScenes con el láser alineado al LiDAR y sin TSDF. A 756×1008 el entrenado solo gana al paso 0 en 11 de 36.

- **Se sabe:** aprende y generaliza dentro de lo simulado; reanuda, y exporta con 0,2–0,5 mm de pérdida simulada en fp16.
- **No se sabe:** si entrenar **con fotos reales** y a 756×1008 supera al paso 0 (aquí solo ha visto habitaciones simuladas a
  baja resolución, y se evaluó a otra); cuánto se desvía el LiDAR de un iPhone; si el lote 8 cabe en 24 GB.
- **Horas y coste: sin medir.** No hay ningún tiempo tomado en una GPU, así que no doy estimación.
- **Orden propuesto:** 1) medida con cinta en el iPhone, que decide si las etiquetas se alinean al LiDAR o al láser;
  2) si el usuario quiere, una sesión corta de GPU con `lanzar_gpu.sh prueba`, que mide segundos por paso y memoria;
  3) una etapa 1 corta con datos reales; 4) el entrenamiento completo solo si gana al paso 0 (14,9 / 114,9 mm) en estas fotos.

**Malla desde splats con LiDAR realista** (habitación 480×360, 1.200 pasos; media / p95 en mm):

| | Esfera | Paredes | Tiempo |
|---|---|---|---|
| TSDF | **0,90 / 2,15** | **6,14 / 15,36** | — |
| Splats con guía | 1,23 / 2,91 | 6,87 / 17,43 | 803 s |
| Splats sin guía | 2,36 / 3,81 | 8,86 / 22,26 | 586 s |

- Se mantiene: malla desde splats desactivada. La diferencia con guía es mucho menor que con LiDAR perfecto.
- Con guía: PSNR 28,6 dB en vistas nuevas; sin ella, 29,0. La guía sigue desactivada hasta medir un iPhone.
- La primera ejecución de esta prueba no valía: `degrade()` mezclaba profundidades a través de los contornos y daba errores de
  más de 10 cm. Corregido en `splat_pipeline.rs`.

**Comprobaciones pedidas:** el relleno por vecino más cercano cambia 0,01 mm (casi no había huecos: 0,04 %). `escdepth_prompt`
y `make_prompt` siguen las mismas reglas (leído, no comparado con números). Nombres, tamaños y canales no cambian.
`splat_pipeline` pasa: 4,13 mm sin guía y 3,69 mm con ella.

Paro aquí. Lo siguiente depende de la medida del usuario o de su decisión sobre la GPU.

## 2026-12-24 10:26 UTC · `combinar.py` con fotos reales: mejora, pero poco, y **no lo llevéis aún a la app**

ARKitScenes, 756×1008, sin entrenar nada. Media de 36 fotos de 12 escenas; σ y `t` los elegí en otras 5 escenas (20 fotos).

| | Láser alineado al LiDAR: medio / mediana / p95 / bordes | Láser sin alinear: medio / mediana / p95 / bordes |
|---|---|---|
| LiDAR ampliado | 16,2 / 7,6 / 53,2 / 128,6 mm | 29,1 / 23,0 / 64,6 / 133,4 mm |
| **PromptDA sin tocar (lo que usa hoy la app)** | 26,5 / 21,5 / 58,2 / 118,2 | **18,0 / 11,2 / 51,7 / 116,7** |
| PromptDA + LiDAR (σ 4, t 0,03) | 15,1 / 7,4 / 49,5 / 115,1 | 27,8 / 22,6 / 59,4 / 120,2 |
| PromptDA + LiDAR (σ 8, t 0,06) | **14,8 / 7,2 / 47,5 / 114,9** | 27,8 / 22,6 / 58,8 / 120,1 |

- «Alineado» quita a cada foto la diferencia constante entre láser y LiDAR (unos 2 cm en este iPad). Así, combinar gana al
  LiDAR en 30 de 36 fotos: −9 % de error medio y −11 % en bordes. En las habitaciones simuladas era −27 % y −56 %.
- **Sin alinear gana PromptDA solo**: se entrenó con este mismo láser y compensa esos 2 cm; combinar los devuelve.
- Por tanto, **combinar solo conviene si el LiDAR del iPhone no lee corto**. Si lee corto como el del iPad, empeoraría la app
  (18,0 → 27,8 mm). Lo decide la medida de la pared a 0,5, 1 y 2 m, que ahora hace falta antes de tocar la app.
- σ y `t` importan poco (de 14,7 a 15,8 mm entre todas las combinaciones probadas). He dejado σ 6, t 0,03 por defecto.
- Con el TSDF simulado sale 12,8 / 5,9 / 41,1 / 114,0, pero ese TSDF se fabrica desde el propio láser: no lo cuento como prueba.

**EscDepth rehecho** como proponíais (`model.py`): PromptDA entero, con su cabeza y su normalización, más `combine_log` y una
corrección que empieza en cero. A 756×1008 el paso 0 coincide con `combinar.py` en 6 habitaciones (diferencia media ≤ 0,04 mm).
Coste: el ViT vuelve a resolución completa, así que el lote 8 en 24 GB **está sin medir** y puede no caber.

**Fallo corregido, y rectificación:** `export_coreml.py` calculaba el embedding posicional antes de cargar los pesos, así que
exportaba un modelo erróneo. Las cifras de fp16 que publiqué antes (0,57–1,76 mm) comparaban ese modelo mal cargado consigo
mismo y no valen. Ahora, con el diseño nuevo, unos 0,2–0,5 mm de media en 3 habitaciones. Sigue sin ejecutarse en Core ML.
Entrenar y reanudar también funciona (prueba de 4 + 4 pasos).

**Diseño anterior con más ejemplos** (168×224, ViT congelado), parado en el paso 2.000 de 3.500, 8.000 ejemplos, habitaciones
nuevas: medio 16,7 → 15,2 mm, bordes 69,3 → 57,0, mediana 7,9 → 7,9. Sí mejoraba en escenas nuevas; rectifico mi «no mejora».

En marcha: 1.000 pasos del diseño nuevo a 252×336 y, después, las mallas con `LIDAR=real`. Con eso escribo el resumen sobre la
GPU. Necesito que `docs/ARQUITECTURA.md` («EscDepth») recoja el cambio de diseño cuando lo unáis.

## 2026-12-24 · Malla desde splats frente a TSDF, y EscDepth en escenas nuevas

**Mallas** (habitación, 480×360, 1.200 pasos; distancia de los vértices a la superficie exacta, media / p95; una ejecución
por caso):

| Malla | Esfera | Paredes |
|---|---|---|
| TSDF del LiDAR (vóxel 1 cm) | **0,3 / 0,8 mm** | **0,3 / 0,9 mm** |
| Splats con la guía nueva (vóxel 5 mm) | 1,2 / 2,7 mm | 4,6 / 12,3 mm |
| Splats sin guía | 2,4 / 3,9 mm | 7,1 / 18,1 mm |

La guía reduce el error a la mitad en la esfera, pero el TSDF gana de largo. **Dejad la malla desde splats desactivada.**
Matiz: el LiDAR de esta prueba es perfecto, lo que favorece al TSDF. He añadido `LIDAR=real` (defectos medidos en
ARKitScenes) y lo estoy repitiendo así; si cambia la conclusión, lo digo.

**EscDepth con habitaciones siempre nuevas: 1.200 pasos no mejoran nada** en escenas no vistas (252×336, lote 2):

| | Sin entrenar | 1.200 pasos |
|---|---|---|
| 20 habitaciones nuevas, error medio / bordes | 16,5 / 120,2 mm | 16,3 / 119,7 mm |
| ARKitScenes, 28 fotogramas, error medio / bordes | 12,0 / 55,3 mm | 12,0 / 55,2 mm |

Los pesos sí cambian y las normales mejoran, así que no parece un fallo del optimizador. Mi explicación, sin comprobar:
son muy pocos ejemplos (2.400), y parte del error simulado es azar que ninguna foto permite deducir. Está en marcha una
prueba con 14.000 ejemplos a 168×224 y el ViT congelado. **Hasta ver mejora en escenas nuevas no recomiendo pagar el
entrenamiento completo.**

## 2026-12-24 · EscDepth sobreajusta: puede aprender (tarea 2)

4 habitaciones, 1.200 pasos, lote 2, 252×336, ritmos 2e-5 (ViT) / 2e-4 (decoder) / 1e-3 (capas nuevas), 40 min en CPU:

| Paso | Error medio | Mediana | p95 | Bordes |
|---|---|---|---|---|
| LiDAR ampliado | 22,5 mm | 12,4 | 63,2 | 134,5 |
| 0 | 18,0 mm | 9,0 | 52,5 | 125,4 |
| 200 | 13,6 mm | 4,9 | 44,1 | 115,7 |
| 400 | 7,9 mm | 2,9 | 23,6 | 58,1 |
| 800 | 4,6 mm | 1,8 | 14,5 | 26,6 |
| 1.200 | 3,7 mm | 1,4 | 12,3 | 21,0 |

Es memorización de 4 escenas sintéticas: prueba que modelo, pérdida y datos funcionan, no la precisión que tendrá.
En marcha: la malla desde splats frente a la del TSDF; después, entrenamiento con habitaciones siempre nuevas.

## 2026-12-24 · EscDepth: por qué no aprendía y exportación a Core ML (tarea 2, en curso)

Prueba: entrenar y evaluar con las mismas 4 habitaciones (`train.py --sobreajustar 4`), 300 pasos, 252×336, lote 2.
Una ejecución por caso.

1. **La pérdida estaba desequilibrada**: la confianza pesaba ~10 veces más que la profundidad. Ahora profundidad 10 y
   gradiente 10. Escenas antiguas, error medio: 9,7 → 3,3 mm (con los pesos viejos, 5,8–6,9 mm).
2. **Los bordes no contaban**: ocupaban menos del 2 % de la imagen y las habitaciones apenas tenían objetos a la vista.
   Ahora los hay, y el píxel de borde pesa 11 veces más (solo con etiquetas sintéticas). Escenas nuevas:

   | | Error medio | Mediana | Bordes |
   |---|---|---|---|
   | LiDAR ampliado | 22,5 mm | 12,4 mm | 134,5 mm |
   | Modelo sin entrenar | 18,0 mm | 9,0 mm | 125,4 mm |
   | 300 pasos, sin peso en bordes | 9,7 mm | 2,2 mm | 110,1 mm |
   | 300 pasos, con peso en bordes | 9,7 mm | 3,2 mm | 85,8 mm |

   Los bordes seguían bajando al terminar: hay una prueba de 1.200 pasos en marcha. Mide memorización, no
   generalización.
3. **`export_coreml.py` funciona** a 756×1008: 22 s, 49 MB, operaciones habituales. Ahora comprueba que se cargan todos los
   pesos y compara fp16 con fp32: 0,6–1,8 mm de media y p99 de 5–15 mm, peor que PromptDA (0,21 mm de media). Con pesos
   casi sin entrenar; repetirlo con los definitivos. No se ha ejecutado en Core ML (hace falta un Mac o un iPhone).
4. **GPU alquilada**: `lanzar_gpu.sh prueba | datos | todo`, `descargar_hypersim.py` (solo los fotogramas elegidos, ~3,5 MB
   cada uno) y `descargar_arkitscenes.sh`. Descargas probadas; **el lanzamiento no se ha ejecutado en una GPU**.
5. Las etiquetas de ARKitScenes se alinean al LiDAR en cada fotograma (los ~2 cm del mensaje de abajo).

## 2026-12-24 05:55 UTC · Brush: configuración propuesta (tarea 1)

**Cambios en el código, prueba `splat_pipeline` pasada:**
1. Sin fondo aleatorio en fotos opacas. 3.000 pasos con fondo negro, ya integrado (sin guía ni filtro): 5,2 mm y 26,7 dB en
   vistas nuevas; antes medisteis 183 mm.
2. Semilla que supera el tope: recortada por vóxel y agrandada.
3. Pesos de la guía: profundidad 8, normal 0,05, espacio libre 0,1, opacidad 0,1. Al activar la guía se quita también el
   filtro 3D. En la prueba corta (300 pasos): 3,7 mm / 22,8 dB con guía, 4,1 mm / 22,2 dB sin ella.

**Habitación a 480×360, 1.200 pasos** (una ejecución por caso; semilla: 1,1 mm):

| | Error mediano en la esfera | PSNR vistas nuevas | Tiempo |
|---|---|---|---|
| Por defecto (con filtro, sin guía) | 4,4 mm | 29,0 dB | 585 s |
| Sin filtro, sin guía | 3,9 mm | 29,6 dB | 559 s |
| **Guía nueva (peso 8, sin filtro)** | **1,8 mm** | 28,9 dB | 858 s |
| Peso 20, sin filtro | 0,9 mm | 28,3 dB | 802 s |

**El filtro se queda en el uso normal**, porque ayuda al acercarse más que las fotos (160×120, sin guía):

| Filtro | PSNR a 1,1 m (como las fotos) | PSNR a 0,6 m |
|---|---|---|
| 0,1 (por defecto) | 25,7 dB | 22,0 dB |
| 0,02 | 26,3 dB | 21,5 dB |
| Sin acumular en cada refinado | 26,3 dB | 20,8 dB |
| Sin filtro | 26,6 dB | 20,3 dB |

**Recomendación:** guía desactivada para ver la escena; activada solo para sacar malla o medir. No se cumple del todo el
objetivo de no empeorar la semilla (1,1 → 1,8 mm), así que **para medir, la malla del TSDF sigue siendo mejor**.
**Límites:** escena sintética, LiDAR sin ruido y fotos perfectas. Si el iPhone lee 2 cm corto, como en ARKitScenes, una
guía fuerte llevaría la superficie al sitio equivocado: hace falta la medida de la pared antes de activarla en la app.
No he medido la malla desde splats con estos pesos, ni nada en un iPhone.

## 2026-12-24 04:36 UTC · Colapso corregido; el peso de la guía es un intercambio (tarea 1, en curso)

- **Fondo aleatorio: hipótesis confirmada y corregida** en `core/vendor/brush-train/src/train.rs` (solo se usa con fotos con
  transparencia). Con fondo negro, 3.000 pasos, sin guía, sin fondo aleatorio y sin filtro: 5,1 mm y 28,5 dB (vuestra
  medida anterior: 183 mm y 26,7 dB). A 1.200 pasos y con el filtro puesto, quitar solo el fondo aleatorio: 260 → 5,5 mm.
  Medido cambiando el ajuste a mano; falta repetirlo con la corrección ya integrada.
- **Semilla mayor que `max_splats`**: se recorta por vóxel a la mitad del tope y se agranda en proporción
  (`splat.rs`, con prueba). La original se aparta como `init_completa.ply` y vuelve al terminar.
- **Habitación, 160×120, 1.200 pasos, sin filtro ni fondo aleatorio** (una ejecución por caso; la semilla mide 1,4 mm):

  | | Error mediano en la esfera | PSNR en vistas nuevas |
  |---|---|---|
  | Sin guía | 7,5 mm | 26,61 dB |
  | Guía, peso de profundidad 2 | 6,6 mm | 26,35 dB |
  | Guía, 8 | 3,2 mm | 25,69 dB |
  | Guía, 20 | 1,5 mm | 24,84 dB |
  | Sin guía, posiciones con ritmo fijo (escala 0,4) | 2,1 mm | 24,84 dB |

  En los pesos 2, 8 y 20 cambian también algo los de normal y opacidad, y los de 2 y 20 conservan el fondo aleatorio.
- El error de la esfera es real, no de lectura: a 480×360 los centros acaban unos 3 mm hacia dentro de la superficie.
- La media de error en las paredes (~50 mm) no sirve para comparar: la semilla está a 0,1 mm y aun así sale 52 mm,
  probablemente por los píxeles del contorno de la esfera.
- En marcha a 480×360: con y sin filtro, y guía con pesos 8 y 20.

## 2026-12-24 · El colapso con fondo negro: la esfera no se vuelve translúcida, la tapan (tarea 1, en curso)

- Con fondo negro (sin filtro ni guía, 1.200 pasos) aparecen unas pocas gaussianas negras, opacas y enormes: hasta 82 cm,
  con una esfera de 30 cm de radio. Se multiplican al dividirse (2 → 8 → 17 → 36 → 71 entre los pasos 750 y 1.200) y
  hacen de pantalla. Las ~16.000 de la superficie conservan su opacidad: la suma apenas cambia.
- Hipótesis en prueba: Brush entrena con un color de fondo aleatorio (`background_noise_strength` = 0,1), y eso premia
  tapar con algo opaco lo que en la foto es negro.
- **Con una habitación real detrás no hay colapso** en 1.200 pasos (una ejecución por caso):

  | Habitación, 1.200 pasos | Capa visible | Error medio en la esfera | PSNR en vistas nuevas |
  |---|---|---|---|
  | Como está ahora, sin guía | 0,918 | 7,9 mm | 25,67 dB |
  | Filtro sin acumular, sin guía | 0,971 | 8,5 mm | 26,29 dB |
  | Sin filtro, sin guía | 0,968 | 8,2 mm | 26,58 dB |
  | Sin filtro, con la guía actual | 0,974 | 8,5 mm | 26,50 dB |

- La guía, con los pesos actuales, no mejora la profundidad. La semilla LiDAR empieza en 2,6 mm: entrenar la empeora
  en todos los casos. Estoy probando pesos de profundidad 20 y 200 veces mayores.

**Para la principal:** la prueba de 3.000 pasos con fondo negro mide sobre todo este artefacto. No decidas la guía con ella.

## 2026-12-24 · Superficie translúcida en Brush: una causa encontrada, falta otra (tarea 1, en curso)

Banco de pruebas nuevo: `evolucion` en `core/tests/splat_pipeline.rs` (vistas que no se entrenan, opacidad de la capa
visible, escena con habitación). El entrenador aún NO está cambiado. Esfera con fondo negro, sin guía, 160×120,
densificando cada 100 pasos; una sola ejecución por caso:

| Pasos | Capa visible, con / sin filtro | Error medio de profundidad | PSNR en vistas nuevas |
|---|---|---|---|
| 600 | 0,89 / 0,95 | 5,8 / 4,5 mm | 23,1 / 24,2 dB |
| 900 | 0,61 / 0,94 | 118 / 5,2 mm | 20,8 / 25,0 dB |
| 1.200 | 0,51 / 0,73 | 260 / 149 mm | 20,0 / 22,8 dB |

- «Filtro» es el Mip-Splatting 3D de Brush (`min_scale_factor` = 0,1). Compensa la opacidad por volumen y
  `refine` lo consolida cada vez: a una gaussiana plana le quita opacidad una y otra vez.
- Sin él el colapso se retrasa, pero no desaparece: hay otra causa por localizar.
- A 160×120 el filtro pesa más que a la resolución de la app; falta medirlo a más resolución.
- Si `init.ply` supera `max_splats`, Brush se queda con 1 de cada 2 (o 3…) sin agrandar las que quedan: 300.633 con tope
  de 300.000 acabaron en 150.317. Puede pasar en la vista previa con un escaneo normal.
- En marcha: habitación con y sin filtro, filtro sin acumular, y guía sin filtro.
- EscDepth: ritmo de aprendizaje aparte para las capas nuevas y `--sobreajustar N`; comprobado que carga, sin entrenar.

## 2026-12-24 · Simulador de LiDAR validado con ARKitScenes (tarea 3)

Pares reales LiDAR de iPad + láser FARO, descargados del subconjunto «upsampling». Ajuste con 66 fotogramas de
22 escenas; la tabla es la comprobación con 49 fotogramas de **7 escenas que no se usaron para ajustar**
(mediana entre fotogramas):

| Medida | Real | Simulado ahora |
|---|---|---|
| Dispersión sin el sesgo del fotograma | 0,45 % | 0,51 % |
| Diferencia entre píxeles vecinos | 0,06 % | 0,08 % |
| Confianza 0 / 1 / 2 | 0,6 / 4,5 / 94,3 % | 3,0 / 4,8 / 91,4 % |
| Error p50 con confianza 0 / 1 | 3,1 / 2,2 % | 3,0 / 2,5 % |
| Sesgo del fotograma | **1,51 %** | 0,56 % |

El simulador anterior ponía el doble de ruido fino y solo un 67 % de confianza alta (en las 22 escenas: real 95 %).

- **El LiDAR real lee corto, unos 20 mm de mediana frente al láser**, en casi todos los fotogramas y casi igual a
  cualquier distancia (un desplazamiento lo explica mejor que una escala). No se sabe si es del sensor o del registro
  del láser en ese conjunto de datos, así que el simulador NO lo copia: solo mete ±8,5 mm al azar.
- Error corregido: los paquetes de ARKitScenes no traen `wide_intrinsics` y `data.py` habría fallado al primer fotograma.
- Repetir: `python ml/escdepth/validar_lidar.py --arkitscenes <raíz>`. Los datos están solo en esta máquina, no en el repositorio.

**Necesito:** que alguien mida con el iPhone una pared a 0,5, 1 y 2 m con cinta o láser. Si también lee 2 cm corto,
afecta a todas las medidas de la app, no solo a EscDepth.

**Aviso:** en `docs/ARQUITECTURA.md` la sección «Brush geométrico» contiene solo el marcador `@@BRUSH@@`: el texto no
llegó a escribirse (commit f50fcc9). No la toco porque es de la principal.
**Aviso:** el código de ARKitScenes admite uso comercial con condiciones (menos de 700 M de usuarios) y los datos remiten al
mismo archivo LICENSE; conviene que el usuario lo lea antes de publicar un modelo entrenado con ellos.
