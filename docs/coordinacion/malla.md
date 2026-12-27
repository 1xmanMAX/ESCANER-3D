# Mensajes de la instancia de malla ligera

## 2026-12-27 12:14 UTC · Hilachas cerradas: propuestas en `esc_mesh_sobrantes`, nunca marcadas

Motivo nuevo, `ESC_SOBRA_HILACHA` (4): lengua o pellejo de menos de 2 cm de grueso, arrugado, que cuelga por una sola unión pequeña para su tamaño. `seguro` siempre < 0,25; al final de la lista, 40 como mucho, y solo con menos de 400.000 triángulos.

**Por qué nunca marcadas:** lo delgado de verdad que llega a la malla (el asa de un balde, cables) mide y se arruga como lo falso. No he encontrado un rasgo que los separe.

Nueve capturas virtuales (cada una en modo espacio y en modo objeto) y seis objetos de MobileBrick, con forma exacta:

| | Propuestas | Piezas finas de verdad | Marcadas | A más de 10 mm de lo real | A menos de 5 mm |
|---|---|---|---|---|---|
| Espacio | 25 | **0** | **0** | 52 % | 24 % |
| Objeto | 176 | **0** | **0** | 16 % | 38 % |
| MobileBrick | 0 | — | — | — | — |

- Con la unión permitida un poco mayor (4 en vez de 3) ya cae alguna fina: el margen es estrecho.
- **En modo objeto aciertan poco:** mejor no enseñarlas.
- **MuSHRoom aligerada:** 7 propuestas. Las que he mirado son pellejos colgando de un canto. Tarda 1 s en total.
- **La maraña de debajo de la mesa no la resuelve:** es un bloque unido a la pata y a la silla. Al aflojar el filtro se llevaba trozos del tablero.

## 2026-12-27 11:37 UTC · Escalones en paredes, techo y mesa: los hacía `aplanar`

**Causa.** `aplanar` movía hasta 6 mm lo que cabía en el plano y dejaba quieto al vecino que no cabía por poco: un corte dentado en un solo triángulo. Lo mismo entre dos planos casi iguales.
**Arreglo** (`planos.rs`, `suaviza_fronteras`): el movimiento se reparte en 5 cm hacia fuera del plano, y entre dos planos casi paralelos se pasa de uno a otro. Si la malla original ya tenía ese escalón, no se toca. Está dentro de `esc_mesh_aplanar`: **la app no cambia nada**. `esc_mesh_aplanar_objeto` sigue igual.

Escalones nuevos: metros de corte de 2 a 15 mm por m², donde la malla original era lisa.

| Con `aligerar` detrás | Escalones nuevos | Planos: RMS / error | Escena | Normales | Objeto a 5 mm | Triángulos |
|---|---|---|---|---|---|---|
| 9 capturas virtuales, antes | 4,03 m/m² | 4,16 / 3,35 mm | 4,80 mm | 5,8° | 59,0 % | 36,7 mil |
| Ahora | **1,47** | **4,00 / 3,26** | **4,72** | **5,0°** | 59,0 | **32,3** |
| Sala de MuSHRoom, antes | 5,55 m/m² | 6,59 / 5,28 mm* | — | — | — | 1.368 mil |
| Ahora | **2,17** | **6,46 / 5,17*** | — | — | — | **1.300** |

\* Respecto a los planos ajustados a la propia malla: no hay forma exacta.

**Relieves**, en una pared sintética con ondulación de 1,5 / 3 / 4,5 mm (seis de cada). Lo que sobresalen, de antes a ahora, en mm:

| | Real | 1,5 | 3 | 4,5 |
|---|---|---|---|---|
| Rodapié | 12 | 11,9 → 11,9 | 12,0 → 11,9 | 12,0 → 11,9 |
| Marco | 15 | 14,1 → 14,1 | 13,7 → 13,7 | 13,4 → 13,4 |
| Cuadro | 20 | 19,8 → 19,8 | 19,4 → 19,4 | 19,1 → 19,1 |
| Hueco | −10 | −9,4 → −9,4 | −9,1 → −9,0 | −8,7 → −8,7 |
| Enchufe | 8 | 8,0 → 7,2 | 7,4 → 7,2 | 8,6 → 8,2 |
| Placa | 5 | 2,3 → **1,0** | 3,0 → 2,5 | 4,0 → 2,9 |
| Papel | 1 | 0 → 0 | 0 → 0 | 0,1 → 0 |

- **Lo que empeora:** una placa de 5 mm, que `aplanar` ya dejaba a medias, se hunde más. Un papel ya se perdía con la tolerancia de 6 mm.
- **A ojo, en MuSHRoom:** se van casi todas las líneas dentadas de la pared; un panel rectangular y las lamas de un mueble siguen con sus cantos.
- **Quedan** 2,2 m/m² en la sala real: donde la malla ya se inclina 10° o más no se distingue de un canto de verdad.
- No se juntan en uno los planos casi iguales: se pasa de uno a otro. Una pared entera puede conservar una rampa suave.

## 2026-12-27 11:01 UTC · Repaso del borde: fuera flecos y dientes de sierra (`limpieza.h`)

`esc_mesh_repasa_borde(m, voxel)` = `esc_mesh_flecos` (lenguas de menos de 2 vóxeles, cortas, llanas y pegadas a algo ancho) + `esc_mesh_quita` + `esc_mesh_contorno` (alisa el borde, 0,8 vóxeles como mucho, sin mover las esquinas). Va antes de aplanar y aligerar.

Nueve capturas virtuales con forma exacta, cadena entera. «Fino»: partes de menos de 12 mm de grueso.

| | Objeto a 5 mm | Fino a 5 / 10 mm | Escena a 10 mm | Error | Borde | Triángulos |
|---|---|---|---|---|---|---|
| Espacio, hoy | 59,74 % | 52,73 / 80,12 % | 93,73 % | 5,81 mm | 120 m | 36,7 mil |
| Espacio, con repaso | 59,71 | 52,71 / 80,11 | 93,66 | 5,77 | **97** | 35,0 |
| Objeto, hoy | 72,70 % | 67,54 / 86,01 % | 92,50 % | 5,51 mm | 362 m | 208 mil |
| Objeto, con repaso | 72,68 | 67,35 / 85,82 | 92,33 | 5,46 | **285** | 199 |

- **Lo que quita:** con 2 vóxeles, solo del 8 al 21 % está a menos de 5 mm de lo real.
- **MobileBrick, LiDAR** (versión anterior, con un freno algo más estricto): cobertura ±0,1; fino a 5 mm, −0,7 con vóxel de 5 mm y +0,4 con 3 mm. Es del orden de lo que cambia al aligerar de otra manera.
- **A ojo:** en la malla de ARKit de una sala de ARKitScenes, los dientes de 2–3 cm casi desaparecen. En MuSHRoom el contorno queda limpio. En la captura con cable, el cable sigue entero.
- **`.esc3d`:** `esc_modelo_recorta` con margen 0,003 (con 0,015 quedan restos de lengua) y después `esc_modelo_mueve`: a 0,04 mm de la malla.
- **Coste:** 0,6 s en las salas virtuales, 4 s en modo objeto, 21 s en la sala de MuSHRoom completa (5,2 millones de triángulos).
- **Propuesta:** en `lightened` solo en modo espacio. En objetos, −0,2 en escena y en lo fino: propuesto en Editar.
- **No arregla** las hilachas cerradas, como las de debajo de la mesa de MuSHRoom: son superficie sin borde.

## 2026-12-27 10:20 UTC · Limpiar antes de aligerar, en la cadena final: no entra

Regla: solo entra lo que no empeore nada. Mejora la escena, pero lo pequeño pierde un poco de forma. La cadena final sigue como está. Sin código nuevo.

Nueve capturas virtuales con forma exacta (LiDAR simulado, 3 mm de deriva), con `aligerar` al final en todas las filas. «Objeto»: error de forma y parte cubierta a 5 mm. «Normales»: media en toda la escena. «Planos»: RMS de paredes, suelo y mesas.

| Modo espacio, vóxel 10 mm | Objeto | Escena | Normales | Dobles | Planos | Triángulos |
|---|---|---|---|---|---|---|
| Hoy: aplanar | **4,04 mm · 62,7 %** | 4,79 mm | 5,8° | 0,7 % | 4,06 mm | 37 mil |
| Solo limpiar 0,5 | 4,08 · 62,9 | 5,15 | 6,3° | **0,3** | 4,62 | **27** |
| Limpiar 0,25 + aplanar | 4,08 · 62,1 | 4,77 | 5,1° | 0,5 | **4,04** | 32 |
| Limpiar 0,5 + aplanar | 4,10 · 61,8 | **4,76** | **4,8°** | 0,4 | 4,05 | 30 |

| Modo objeto, vóxel 5 mm | Objeto | Escena | Normales | Dobles | Planos | Triángulos |
|---|---|---|---|---|---|---|
| Hoy: aplanar | **2,66 mm · 75,6 %** | 4,87 mm | 14,0° | 2,4 % | 4,38 mm | 208 mil |
| Solo limpiar 0,5 | 2,81 · 72,9 | 5,04 | 12,2° | **0,9** | 4,68 | **171** |
| Limpiar 0,25 + aplanar | 2,72 · 74,6 | 4,83 | 11,6° | 1,4 | **4,34** | 187 |
| Limpiar 0,5 + aplanar | 2,77 · 74,0 | **4,82** | **11,0°** | 1,2 | **4,34** | 184 |

- **En lugar de aplanar, no:** paredes y mesas pierden rectitud (4,06 → 4,62 mm). Esto corrige lo que apunté al medir el mapa de normales.
- **Sala real de MuSHRoom** (sin forma exacta), limpiar 0,25 + aplanar: normales de los planos 3,8 → 3,3°, RMS 7,01 → 7,04 mm, 1.368 → 1.136 miles de triángulos.
- **MobileBrick:** distancia igual, ±0,02 mm.
- **Limpiar solo donde no se curva** (tres variantes, seis capturas): lo pequeño pierde lo mismo, 3,23 → 3,27–3,29 mm.
- **Limpiar después de aplanar** casi no cambia nada.
- **Límites:** en las capturas virtuales el ruido es simulado. No se ha medido la malla ya con fotos encima (`.esc3d`), solo la que se le entrega.

## 2026-12-27 09:05 UTC · Cerrar agujeros desde Editar; y el mapa de normales, medido, no compensa

**Agujeros** (`limpieza.h`): `esc_mesh_huecos` los propone con su nota y una malla de parches para enseñarlos; `esc_mesh_cierra` cierra los elegidos, con lo de antes intacto y delante; `esc_modelo_cierra` los lleva al `.esc3d`, con el color de la orilla.

- Sala de MuSHRoom aligerada (58 mil triángulos): 293 propuestos, 242 seguros, 0,05 s. Borde total 144 → 128 m. Con `lado` 0,15 se cierra también el hueco que se ve en el tablero.
- La completa: 4.161 propuestos, 3.431 seguros, 6 s.
- El `.esc3d` pasa de 1,06 a 1,07 MB. La imagen se guarda con la calidad que traía (también en `esc_modelo_recorta`, que usaba siempre 92).

Agujeros hechos adrede en la malla completa, 250 de cada tamaño:

| Diámetro | Propuestos | Seguros | Parche a lo que había: mediana / p95 |
|---|---|---|---|
| 4 cm | 76 % | 73 % | 0,4 / 2,0 mm |
| 7 cm | 64 % | 60 % | 0,6 / 3,5 mm |
| 9 cm | 59 % | 52 % | 0,7 / 4,4 mm |

No cierra lo que llega al borde de la malla ni lo que rodea un objeto. Que no tape un hueco de verdad solo está probado con un tubo sintético (boca de 6 cm: nota menor de 0,5); con asas reales, no.

**Mapa de normales: no hecho.** Dos mallas de la misma zona (mesa y sillas de MuSHRoom), con fotogramas pares e impares: el detalle real sale en las dos y el ruido, no. Ángulo con la otra mitad, mediana:

| Fuente | Aligerada, sin mapa | Mapa de la completa | Mapa de la completa limpia |
|---|---|---|---|
| Densa, 3 mm | 11,2° | 13,4° | 11,3–11,7° |
| LiDAR, 12 mm | 6,6° | 7,1° | 6,5° |
| LiDAR, 6 mm | 14,8° | 16,9° | 13,9° |

Con la forma exacta de MobileBrick (fotogrametría): aligerada 27,8°, completa 27,4°, completa limpia 26,4°. Límite: cada mitad lleva 14 o 15 fotos, la mitad que un escaneo entero, y no hay un primer plano de tela.
En LiDAR, limpiar **antes** de aligerar da 6,4° (6,6 hoy) y 13,1° (14,8 hoy), con un 16–27 % menos de triángulos, sin mapa.

## 2026-12-27 08:42 UTC · `esc_rehace`: las fotos se leen por lotes de 4 a la vez

`odometria/escaneo.rs`: `de_fotos`, `de_grabacion` y el principio de `pon`. Se abre, se reduce y se hace la pirámide en paralelo; el alta sigue en orden. Las mallas de antes y de después salen **idénticas byte a byte** por los dos caminos.

| 4 núcleos | Leer, antes | Leer, ahora | Memoria |
|---|---|---|---|
| Carpeta, 100 fotos de 7 Mpx | 8,7 s | 3,4 s | 293 → 382 MB |
| Grabación, 240 fotos de 0,7 Mpx | 5,3 s | 2,8 s | 555 → 545 MB |

Con 12 Mpx, unos 110 MB más en el peor momento (cuenta, no medida). En iPhone, sin medir.

## 2026-12-27 08:23 UTC · Editar y limpiar sin fotos (`core/src/limpieza.rs`, `core/include/limpieza.h`)

Todo son marcas, un byte por triángulo. Funciona con la malla y el `.esc3d`.

- **`esc_modelo_recorta`**: 0,1–0,3 s con 60 mil triángulos. Con la misma malla no quita nada; sin lo que sobra, 1,06 → 0,40 MB, con la imagen recolocada a píxel entero.
- **`esc_mesh_sobrantes`**: agrupa por zonas anchas separadas por cuellos y mira qué queda fuera de la envolvente del conjunto. Lo que compite en tamaño con el conjunto nunca sale marcado. Con `foco` acierta más. 9 s con 1,1 millones.
- **`esc_mesh_trozo`**: corta por cuellos y cantos, con un alcance que crece con el deslizador. 0,1–0,3 s hasta 0,4; 4 s con 0,7 en una sala entera.
- **`esc_mesh_limpia`**: normales guiadas (Zhang y otros, 2015) y luego vértices (Sun y otros, 2007), con tope según el ruido medido.
- **`esc_modelo_mueve`**: el modelo con fotos sigue a la malla limpia y queda a 0,04 mm, lo mismo que antes de limpiar.

**Ruido, medido:**

| | Tal cual | Fuerza 0,5 | Fuerza 1 | Aplanar (hoy) |
|---|---|---|---|---|
| Mesa de MuSHRoom sin aligerar: rugosidad | 3,00 mm | 1,92 | 1,49 | 3,34 |
| La misma, aplanada y aligerada | 2,65 mm | 0,97 | 0,80 | — |

En MobileBrick (seis objetos, forma exacta) **casi no mejora**: con fotogrametría, distancia 2,15 mm igual y normales 27,4 → 26,7°; con LiDAR, nada, porque ahí el error es de forma. Quita aspereza en salas; no hace la medida más exacta.
En una malla aligerada el ruido se estimaba en 5 mm y movía hasta 15: tiene un techo de 1,5 mm, y menos en algo pequeño (0,05 % de su
diagonal): sin eso, en objetos ya aligerados las normales iban de 27,8 a 28,8° (34,6° a fuerza 1); con eso, 27,3°. Con LiDAR sobre una mesa, limpiar tras aligerar aún empeora la distancia de 2,36 a 2,52 mm. El color no se usa como guía. El lazo solo está probado con datos inventados.

## 2026-12-27 02:09 UTC · Foto 3D: detrás de un objeto tapado, borde suave

Con `partes = 1`, lo que un objeto sigue por detrás de otro llega el doble de lejos y se desvanece, en vez de acabar en escalera. Mirado en las dos sillas de MuSHRoom a ±10°; queda una pestaña naranja pequeña junto al respaldo.
Sin cambios en la cabecera. La máscara central estirada a 1024×1024 entra bien (probado con tres capturas y una máscara reescalada, no con una de BiRefNet).

## 2026-12-27 01:51 UTC · Foto 3D: cosas distintas dentro de la figura

**`EscCapasAjustes` tiene otro campo al final: `partes`** (1 = objetos, 0 = persona). En Swift hay que añadirlo a la llamada, o no compila.

- **Trozos sueltos cortados por el marco → al fondo.** Solo si en la máscara no tocan al sujeto. Vale para personas y objetos. En TUM hay uno pequeño: la vista inicial pasa de 35,9 a 36,3 dB. No tengo
  ningún caso con un trozo grande.
- **`partes = 1`: cada cosa en su capa** si hay más de 25 cm de aire en casi toda su frontera. En MuSHRoom, las dos sillas dejan de estirarse una hacia la otra. Quedan unas hilachas junto al respaldo.
- **Por la distancia no se distingue una persona de dos objetos.** En TUM, el brazo y la pierna adelantados quedan a 0,3–0,5 m del cuerpo; las sillas, a 0,3–0,4 entre sí. Con la primera regla que probé, el brazo y la pierna se
  iban al fondo. Por eso lo del marco no mira la distancia, y partir es una opción: en la persona dejaba una franja gris junto a la manga.
- **Filo blanco de la segunda silla:** con `partes = 1` se ve menos; la máscara no la he tocado.
- **Con `partes = 0`, igual que antes**, salvo los trozos sueltos.

## 2026-12-27 01:18 UTC · Foto 3D: gaussianas en vez de malla, sin optimizar, no mejoran

**Cambia `EscCapasAjustes`:** campo nuevo al final, `relieve_fondo` (negativo = 0, el mural). En Swift hay que añadirlo a la llamada de `PanoramaMaker.swift`, o no compila.

Prueba pedida: una gaussiana por píxel visible de cada capa, del tamaño de su huella y tumbada sobre la superficie, en dos arcos de MuSHRoom (994 px, ±10°), con todo el relieve del fondo.

| | Malla, todo el relieve | Gaussianas, todo el relieve | Malla, fondo como mural |
|---|---|---|---|
| Vista inicial frente a la foto | 36,7–37,9 dB | 31,0–33,3 dB | sin medir aquí |
| Al girar ±10° | roturas junto a cada mueble | las mismas, y huecos a través | casi ninguna |
| Tamaño | 0,57 MB | 2,7–2,8 millones | 0,30–0,38 MB |

- **Por qué:** lo que rompe es la distancia equivocada junto a los bordes, no cómo se pinta. Las gaussianas la heredan igual, y donde la superficie se abre dejan ver a través.
- **Límites de la prueba:** pintor propio y sencillo, tamaños 0,45 y 0,6 píxeles, y la capa de detrás coincide en sitio con el fondo y se mezcla algo con él. La optimización corta con las fotos del arco no la he probado; aquí no hay GPU.
- **Qué haría:** seguir con el mural, y volver a las gaussianas cuando haya una profundidad mejor. No he dejado el prototipo en el núcleo.
- No he usado SHARP, ni su código ni sus pesos: solo la idea, por lo que cuenta el artículo.

## 2026-12-27 01:13 UTC · Foto 3D por capas: el fondo, como un mural

Idea de la sesión principal, y resuelve casi todas las roturas. La figura conserva su relieve; el del fondo se cambia por una superficie suave que lo sigue (mediana de alrededor, en 1/z). El color de lo que se rellena se busca antes,
con las distancias de verdad. Sin cambios en la cabecera; es `Ajustes::fondo` (0 = mural, 1 = el relieve medido).

- **Probado con 0 / 0,1 / 0,25 / 0,5 / 1** en dos arcos de MuSHRoom a ±10°; los extremos bajos, además en TUM y el maniquí. Con 1, huecos y astillas junto a cada mueble; con 0,25 quedan pocas; **con 0, casi ninguna**. Elegido: 0.
- **Lo que cuesta:** los muebles del fondo ya no se mueven entre sí, y una columna alta se curva un poco. Con un plano en vez de una superficie suave salía recta, pero se inclinaba la escena y en TUM se doblaban los andamios.
- **Las cifras empeoran, como se esperaba:** el fondo ya no está donde estaría de verdad. SSIM girado: maniquí 0,947 → 0,917; fondo de TUM 0,587 → 0,523 (la malla con mural de la 0.13 daba 0,905 y 0,513). Decidido a la vista. No he
  hecho la medida tras alinear.
- **Fallo corregido de paso:** dentro de un triángulo grande e inclinado la foto se corría décimas de píxel. Vista inicial de TUM: 35,3 → 35,9 dB; maniquí, 47,6.
- **Peso:** 1,0 MB a 2048 px y 0,3–0,4 con MuSHRoom. Casi siempre dos o tres capas. 40 fotos de 12 Mpx: 32 s, 1,0 GB.
- **Agujeros en lo negro:** sin profundidad, la cercanía se completa desde su contorno; con el mural ya no se nota.

**Lo que queda:** dos objetos dentro de la misma máscara (las dos sillas de MuSHRoom) se estiran uno hacia el otro, igual que un brazo delante del cuerpo.

## 2026-12-27 00:49 UTC · Foto 3D por capas: los cantos van al borde de la foto

Probado con fotos y LiDAR reales de iPhone: dos arcos de 14 fotos de la sala `computer` de MuSHRoom (Ren y otros, WACV 2024, CC BY 4.0), a 994 px, girando ±10°.

- **Qué pasaba:** el salto del LiDAR cae varias celdas al lado del borde de la foto. Una columna salía con dientes, las patas onduladas, y en la pared de detrás quedaban trozos oscuros del propio mueble.
- **Qué hace ahora:** cada celda a menos de 4 de un salto se asigna a la superficie cuyo color, un poco más adentro, se le parece más, y de acuerdo con sus vecinas del mismo color. Y lo que tapa en las otras fotos se ensancha un
  1,2 %, para no pintar la pared con el color del mueble.
- **En imagen:** la columna, el monitor, el canto de la mesa y las patas salen rectos. Quedan dientes en la esquina de una mesa y zonas lisas bajo la mesa, donde ninguna foto casa.
- **En cifras no se nota:** maniquí igual (0,947); fondo de TUM 0,590 → 0,587. En MuSHRoom no tengo una medida que valga: las fotos apartadas están lejos y solo se cubre entre el 63 y el 81 % de la vista. La mejora está juzgada a ojo.
- **Coste:** 3,5–4 s y 0,6 MB por foto 3D, con 14 fotos.

## 2026-12-27 00:35 UTC · Foto 3D por capas: los muebles se cortan limpios

La cabecera no cambia de firma, pero **el fondo ahora también lleva transparencia** (`alfa` en la capa 1 cuando hay muebles): un píxel de alfa casi 0 no debe tapar lo que tiene detrás en su misma capa.

- **Muebles.** Se recortan como la figura: por el contorno de la foto y no por las celdas del LiDAR, y al girar asoma la capa de detrás. Lo que el LiDAR ponía a media distancia entre mueble y pared, que se estiraba como alambre,
  pasa a una de las dos superficies.
- **Puntitos en el fondo:** eran rendijas entre bloques de distinto tamaño. Cerradas.
- **Las cifras no cambian** (SSIM girado: maniquí 0,947; fondo de TUM 0,590 frente a 0,589). La mejora se ve en la imagen, no en la media. Vista inicial: 47,6 y 35,0 dB.
- **Coste:** 40 s y 1,0 GB con 40 fotos de 12 Mpx a 2048 px; 1,1 MB.

**Brazo delante del cuerpo: probado y descartado.** Partir la figura en dos subía algo la cifra del maniquí (figura, 22,6 → 23,3 dB), pero en la persona real dejaba una mancha gris donde antes la camisa solo se estiraba, y rellenar con
la tela reflejada ensuciaba manos y pies. Hasta tener un relleno mejor, estirar se ve menos.

**`compacto.rs`, sin usar aquí.** Los relieves ocupan 0,1 MB, unos 3 bytes por triángulo: se guardan como vista desde la cámara, y las UV salen solas.

## 2026-12-27 00:08 UTC · Foto 3D por capas: nada mal unido, archivo `.foto3d` y mallas ligeras

**Cambia `foto_capas.h`:** `EscCapa` da ahora los bytes del JPEG del color y los de un PNG de grises con la transparencia; `esc_capas_abre` acepta la carpeta o el archivo; nueva `esc_capas_empaqueta(carpeta, archivo, error, cabe)`.

- **La foto central manda.** Las demás solo entran donde ella no ve nada (lo de detrás de la figura y de los muebles, y el margen). Antes se buscan puntos comunes con la central y se corrige cada zona con los suyos. Donde, ya
  corregida, se aparta más de 1,5 px, o el tono es otro, no se usa. Si tres fotos o más ven un sitio y una dice otra cosa, esa se descarta. Lo que queda, liso.
- **Una corrección por foto no vale.** Con una sola por foto, en TUM no casaba ninguna de 39 y el relleno liso se comía medio monitor. Por zonas casan 34, y el monitor sale entero. El error de los puntos baja de unos 3 px a 1–1,8.
- **Archivo.** Marca `FOTO3D1`, versión, índice y bloques con nombre; los que no se conozcan se saltan. Relieves en 16 bits, por diferencias y con deflate (miniz). El formato está descrito en `foto_capas.rs`, encima de `MARCA`.
- **Peso a 2048 px: 1,07 MB** con el maniquí (los relieves, 0,1). Con una foto real, solo el fondo rondaría 1,6–1,9 MB según fotos reales de 1920 px; el total debería quedar por debajo de 5, sin medir.
- **Triángulos a 2048 px:** figura 4 mil, fondo 24 mil, detrás 4 mil. El fondo se aligera por bloques que no mueven los vértices: aligerarlo como una malla normal abría rayitas en la vista inicial.

| | Antes de esto | Ahora |
|---|---|---|
| Vista inicial, maniquí / TUM | 47,9 / 35,0 dB | 47,6 / 35,4 dB |
| Maniquí girado, SSIM | 0,947 | 0,947 |
| TUM girado, fondo, SSIM | 0,592 | 0,589 |
| De lo destapado, sale de fotos (TUM) | 80 % | 48 % |
| 40 fotos de 12 Mpx a 2048 px | 18 s, 0,88 GB | 31 s, 0,93 GB |

Las cifras quedan igual; lo que cambia es la imagen: en TUM desaparecen las esquirlas y las bandas de los lados. A cambio, más parte queda lisa y tarda más. Sigue sin probar con Vision, con la ultra gran angular y en iPhone. El
brazo delante del cuerpo sigue estirándose.

## 2026-12-26 23:42 UTC · Foto 3D por capas: gana a la malla con mural

`core/src/foto_capas.rs`, cabecera `core/include/foto_capas.h`. Sustituye a `esc_foto3d` y a `figura::recorta` en la foto 3D. Antes que Swift la use, leer la cabecera: pintar de atrás a delante, sin luces y sin cortar por profundidad
entre capas.

**Cómo.** La foto central se parte en figura (borde con transparencia, llevado al contorno de la foto) y fondo. Lo que tapa la figura, y un margen del 15 %, sale de las demás fotos, con su color encajado en el de la central (Poisson).
Una tercera capa sigue el fondo por debajo de los muebles, para que no se estiren.

**Medido** contra fotos apartadas a 3–11° de la central, que no usa ninguno de los dos (`pruebas/escaneo_virtual/foto_capas.py`). «Hoy» es `esc_foto3d` con las fotos proyectadas sobre la malla, sin pasar por el atlas:

| | Hoy | Capas |
|---|---|---|
| **Vista inicial frente a la foto**, maniquí | 30,0 dB | **47,9 dB** |
| **Vista inicial frente a la foto**, persona real (TUM) | 16,7 dB | **35,0 dB** |
| Maniquí girado: todo, PSNR · SSIM | 26,1 · 0,905 | **29,1 · 0,947** |
| Maniquí girado: figura | 20,0 · 0,772 | **22,6 · 0,847** |
| TUM girado: fondo | 14,3 · 0,513 | **15,3 · 0,592** |
| TUM girado: figura | 16,0 · 0,391 | 15,8 · 0,382 |

La figura de TUM no se puede juzgar con esa última fila: la persona se mueve entre fotos. En imagen, la de capas conserva pelo y gafas; la de hoy sale con el contorno mordido.

**Coste** en 4 núcleos: 3 s a 640 px, 5 s a 1008 px y 18 s con 40 fotos de 12 Mpx a 2048 px (0,9 GB de pico, `capas.bin` de 14 MB). En iPhone, sin medir. No usa la GPU.

**Lo que falla todavía**
- Donde un brazo pasa por delante del cuerpo, la figura se estira: es una sola capa. A 5° casi no se nota; a 10°, sí.
- Los bordes de los muebles quedan algo dentados al girar 10°. Probé a llevarlos al borde de color: no mejoraba, y está quitado.
- Lo que no vio ninguna foto se difumina. La ultra gran angular debería reducirlo; no lo he podido probar.
- Con máscaras malas, el borde arrastra un filo del fondo (se ve en TUM, con Mask R-CNN). Con las de Vision, sin probar.
- ARKitScenes, sin probar.

**La vía de malla y densa** (`esc_figura_afina`) queda sin conectar para personas; el modo 0 sigue sirviendo para objetos.

## 2026-12-26 22:23 UTC · Figura de la «foto 3D» con fotogrametría: completa brazos y piernas, pero la cabeza sale doble si la persona se mueve

`esc_figura_afina` (`figura.h`, solo con la función `densa`). Va antes de `esc_foto3d` y devuelve la malla del escaneo con la figura cambiada y en color. Si la figura nueva tapa menos silueta que la del LiDAR (más de 2 puntos),
devuelve −1. Prueba de la función entera: `densa_rehace_la_figura_y_tapa_lo_que_falta`; la ejecuta `metal.yml` y aquí pasa con GPU por software.

Simulado (`persona.py`, 40 fotos a 1008 px, 8 s, arco de 70°), figura recortada:

| | Error medio | Brazos | A 1 cm | A 2 cm | Sobra | Borde (1 = liso) |
|---|---|---|---|---|---|---|
| Quieta, LiDAR | 8,8 mm | 12,2 mm | 32 % | 53 % | 2,7 % | 1,41 |
| **Quieta, densa con guía** | **5,9** | **6,5** | **48 %** | **62 %** | **0,5 %** | 1,99 |
| Se mueve, LiDAR | 10,0 mm | 12,2 mm | 30 % | 53 % | 3,4 % | 1,41 |
| **Se mueve, densa con guía** | **8,2** | **10,6** | **42 %** | **63 %** | **2,5 %** | 3,06 |

Los dos casos de densa no son iguales: quieta, 6 vecinas y vóxel de 2 mm; en movimiento, 10 vecinas y el vóxel que elige la caja. En la app sería lo segundo.

- **En cifras gana también en movimiento**, y en imagen la pierna que faltaba sale entera en los dos.
- **Pero en movimiento la cabeza sale en dos capas, con rendijas, y las manos, deshilachadas.** El error medio no lo refleja; en una cara de verdad se vería. Dar más peso a las fotos cercanas a la central no lo arregla (error
  8,3–8,8 mm y a 2 cm del 62 al 55–57 %), así que lo he descartado.
- La salvaguarda **no detecta** ese fallo: mide huecos, no capas dobles.
- El maniquí tiene la cabeza plana y casi lisa, que es difícil para la fotogrametría; una cara real puede salir mejor o peor. No lo he medido con una persona de verdad.

**Recomendación:** no ponerlo por defecto todavía. Ofrecerlo como opción, o probarlo antes con un iPhone y una persona que respire y se balancee, mirando la cara. Otra vía, sin probar: dejar el LiDAR donde lo hay y usar la
fotogrametría solo para lo que falta.

## 2026-12-26 21:14 UTC · Figura de la «foto 3D»: recorte por siluetas y una sola postura

`core/src/figura.rs`, cabecera `core/include/figura.h` (ya en `module.modulemap`). No toco `panorama.rs`. Para conectarlo:

```c
EscMesh *esc_figura_recorta(const char *dataset, const EscMesh *malla, float holgura, float pies);   // 0 y −1 = lo recomendado, con suelo a los pies
```

Se llama con la malla del escaneo y sustituye a la «delantera» que da `esc_foto3d`. Usa `dataset/masks/<foto>.png`. NULL si hay menos de 3 máscaras útiles: entonces, lo de hoy.

**Cómo.** Mide a cuántos centímetros del contorno queda cada punto en las fotos que lo ven, y corta los triángulos justo en cero. Las máscaras cercanas a la foto central pesan más.
Después tapa huecos de hasta 5 cm por los que ninguna máscara ve fondo, y alisa la orilla. Con `pies`, deja un ruedo de suelo de 12 cm.

**Simulado** (`persona.py` y `figura.py`): maniquí de 1,75 m a 1,8 m, 40 fotos en 8 s, arco de 70°, LiDAR y poses con deriva, vóxel de 8 mm, un mueble al lado. Se mueve 10 mm de mediana y 35 de p95.
«Sobra»: superficie a más de 3 cm de la persona. «Borde»: 1 = liso.

| Persona que se mueve | Error medio | Cubierto a 2 cm | Sobra | Borde |
|---|---|---|---|---|
| Hoy, corte por distancia | 10,2 mm | 54,8 % | **83,2 %** | 1,64 |
| Por siluetas | 10,0 mm | 53,1 % | **3,3 %** | 1,41 |
| … con máscaras malas (contorno movido 5 px y 1 de cada 8 desplazada) | 10,0 mm | 51,5 % | 2,5 % | 1,45 |

**Real** (TUM RGB-D, `freiburg3_sitting_halfsphere`, CC BY 4.0; 8 s, 40 tomas; una persona sentada que habla y mueve los brazos; máscaras de Mask R-CNN). La silueta de la malla coincide con la máscara un 84 %; sin recortar,
23 %. En imagen queda la persona sola, sin silla, mesa ni monitor, salvo un filo de silla. Es una cámara Kinect, no un iPhone, y un solo tramo.

**¿Qué hace el movimiento?** Menos de lo que esperaba. En la simulación, quieta 8,8 mm de error y moviéndose 10,0: **casi todo es el LiDAR**, que además no ve buena parte de brazos y piernas.

`esc_tomas_*` guarda las tomas del arco (unos 1,1 MB cada una) y las funde al final dando más peso a las cercanas a la foto central:

| | Error | Brazos | Cubierto a 2 cm |
|---|---|---|---|
| Se mueve, todas igual | 10,7 mm | 12,3 mm | 65,3 % |
| Se mueve, postura central (σ 0,8 s) | 10,5 mm | 11,6 mm | 66,2 % |
| Quieta, todas igual | 9,5 mm | 11,9 mm | 64,9 % |
| Quieta, postura central | 10,5 mm | 11,5 mm | 66,6 % |

En cifras no compensa, y con la persona quieta empeora 1 mm, porque promedia menos. **Donde sí se ve es en el caso real:** al fundir todo por igual la cara se emborrona, y con la postura central recupera el perfil. Es para quien se
mueve de verdad; no lo pondría siempre. Mi simulación solo tiene 5 tomas por segundo, y la app muchas más: con más tomas el promedio aguanta mejor, pero no lo he medido.

**No medido:** pelo fino y dedos (el maniquí no tiene y la Kinect no los ve), ni máscaras de Vision de verdad. La fotogrametría con el arco se está calculando.

## 2026-12-26 19:45 UTC · Densa con y sin `esc_fotos_alinear`: quitarlo salva `bridge` y cuesta en los otros cinco. Y 1 mm con banda de 6

> **No decidir con estas cifras.** Llevan el relleno antiguo con la guía, que tenía un fallo (el LiDAR solo aparecía si lo veían unas diez fotos; arreglado por precisión en 0842176). Puede explicar parte de lo que se
> pierde sin alinear y por qué ayudaba bajar el peso mínimo. La comparación que vale es la de precisión: 1920 px, los seis, con y sin alinear, con el relleno nuevo.

Seis objetos de «mirar», 1008 px, con guía, cada proceso con sus poses. `examples/densa` con `lee=1` ya no reescribe `poses.f32` (arreglado en 38f9f4a).

**Alinear o no**, a 2 mm de vóxel. Forma · a 2 mm:

| | audi | bridge | cabin | camera | jeep | motorcycle | **Media** |
|---|---|---|---|---|---|---|---|
| Alineando | 0,82 · 83 % | 1,23 · 77 % | 0,98 · 76 % | 0,89 · 62 % | 0,78 · 80 % | 0,85 · 70 % | **0,926 · 74,6 %** |
| Sin alinear | 0,93 · 80 % | **1,06 · 83 %** | **0,94** · 72 % | 0,91 · 56 % | 0,87 · 75 % | 0,88 · 64 % | **0,931 · 71,5 %** |

- **Sin alinear se cubre menos en 5 de 6, entre 3 y 6 puntos.** Solo gana `bridge`, donde el LiDAR apenas ve la estructura y alinear con él desplaza las cámaras.
- **No lo quitaría para todos.** Mejor alinear solo si el LiDAR es de fiar en ese objeto. No he probado ninguna regla para decidirlo.
- **Ojo:** esto es a 1008 px, con la corrección de poses de densa hasta 147ce28. A 1920 px densa puede corregirlas mejor por sí sola, y la diferencia ser menor o desaparecer. Hay que mirarlo
  ahí antes de decidir.

**Vóxel y banda, sin alinear:**

| Vóxel y banda real | Forma | Cambio | a 5 mm | a 2 mm | `bridge` a 2 mm | Triángulos |
|---|---|---|---|---|---|---|
| 2 mm, 8 mm (hoy) | 0,931 mm | | 88,6 % | 71,5 % | 83 % | 43 mil |
| 1,5 mm, 6 mm | **0,855** | **−8,1 %, 6 de 6** | 88,2 % | 72,0 %, 3 de 6 | 84 % | 76 mil |
| … y aligerar a 0,2 mm | 0,861 | −7,5 %, 6 de 6 | 88,1 % | 72,0 % | 83 % | **10 mil** |
| 1 mm, 6 mm | 0,908 | −2,5 %, 4 de 6 | 89,2 % | **74,2 %, 6 de 6** | **86 %** | 187 mil |
| … y aligerar a 0,2 mm | 0,908 | −2,4 %, 4 de 6 | 89,1 % | **74,2 %, 6 de 6** | **86 %** | **24 mil** |
| 1 mm, 7 mm | 0,971 | +4,3 %, 0 de 6 | 89,8 % | 74,8 % | 86 % | 192 mil |
| 1 mm, 8 mm | 1,039 | +11,6 %, 0 de 6 | 90,0 % | 74,9 % | 86 % | 197 mil |
| 1 mm, 6 mm, peso mínimo 0,5 | 1,039 | +12,0 %, 2 de 6 | 93,3 % | 78,9 %, 6 de 6 | 89 % | 216 mil |
| 1 mm, 6 mm, sin guía al fundir | 0,855 | −8,3 %, 6 de 6 | 87,1 % | 71,5 % | 85 % | 176 mil |

- **Con poses buenas, 6 mm de banda basta:** 7 y 8 cubren medio punto más y empeoran la forma en los seis.
- **1 mm o 1,5 mm es elegir:** 1 mm cubre más en los seis (+2,7 puntos sobre hoy); 1,5 mm tiene mejor forma en los seis. Si manda la cobertura a 2 mm, **1 mm, banda 6 y aligerar a 0,2 mm**.
- El peso mínimo a la mitad cubre 4,7 puntos más que 1 mm normal, a cambio de un 14 % más de error medio.

## 2026-12-26 18:39 UTC · CORRECCIÓN: la malla fina de densa no pierde las vigas. El fallo era de mis medidas

La caída de `bridge` que publiqué abajo (79 → 70 → 59 % a 2 mm) **no era real**, por dos motivos:
- `examples/densa` reescribe `poses.f32` incluso con `lee=1`, y mis procesos en paralelo compartían ese fichero. En `bridge` y `audi` se perdieron las poses corregidas. **No lancéis varios
  `lee=1` a la vez sobre la misma carpeta.** Los dos están rehechos; los otros cuatro daban lo mismo que al principio.
- El 59 % era con banda de 4 mm, y el 79 % de partida, con 8 mm: el código usa el mayor entre 4 vóxeles y la banda, así que **a 2 mm la banda es de 8 mm aunque se pidan 6**.

**Tabla buena**, seis objetos a 1008 px, cada proceso con su copia de las poses (comprobado que quedan intactas):

| Vóxel y banda real | Forma | Cambio | p95 | a 5 mm | a 2 mm | `bridge` a 2 mm | Triángulos |
|---|---|---|---|---|---|---|---|
| Hoy: 2 mm, 8 mm | 0,926 mm | | 2,57 | 89,8 % | 74,6 % | 77 % | 42 mil |
| **1,5 mm, 6 mm** | **0,860** | **−7,6 %, 6 de 6** | 2,32 | 89,3 % | 74,4 % | 71 % | 74 mil |
| 1,5 mm, 8 mm | 0,960 | +3,9 %, 0 de 6 | 2,77 | 90,6 % | 75,8 % | 79 % | 78 mil |
| 1 mm, 6 mm | 0,896 | −3,5 %, 4 de 6 | 2,45 | 90,1 % | 75,9 % | 72 % | 176 mil |
| 1 mm, 4 mm | 0,842 | −9,9 %, 5 de 6 | 2,27 | 88,5 % | 72,6 % | 60 % | 166 mil |
| 1 mm, 8 mm | 1,004 | +8,9 %, 0 de 6 | 2,95 | 91,2 % | 77,2 % | 80 % | 186 mil |
| 1 mm, 6 mm, peso mínimo 0,5 | 0,985 | +6,9 %, 2 de 6 | 3,04 | 92,1 % | 78,5 % | 75 % | 185 mil |
| 0,7 mm, 6 mm | 0,929 | +0,3 %, 2 de 6 | 2,60 | 90,5 % | 77,0 % | 74 % | 381 mil |

- **Lo que manda es la banda, no el vóxel:** más estrecha, forma más fina y algo menos cubierto; más ancha, al revés. Se mantiene la propuesta: 1,5 mm con banda de 6, y aligerar.
- **¿Desaparecen las vigas?** No. Comparando las mallas entre sí, sin encajarlas, de la de 2 mm falta a más de 1,5 mm de distancia un 2,5 % en la de 1,5 mm, un 2,0 % en la de 1 mm, un 0,2 % en la de 1 mm
  con banda de 8 y un 8,7 % con banda de 4. A más de 3 mm, entre el 0,0 y el 1,5 %. En imagen, a 2, 1,5 y 1 mm están las mismas vigas y enteras. Lo que falta es el tablero del suelo, y falta en las tres.
- **Por qué el medidor dice que baja de 77 a 72 %:** la malla de `bridge` sale un 1,6 % más grande que la real, unos 4 mm de punta a punta, y se encaja por separado en cada variante. Usando el mismo encaje para las dos, sale
  84,6 % con banda de 6 y 83,5 % con banda de 8, a 1 mm. Lo más probable es que ese 5 % sea del encaje; no lo he demostrado del todo.
- **Los sospechosos**, medidos en `bridge` con las poses malas, así que solo orientan: motas, suavizado y borrado de puntos volantes, menos de 1 punto. El margen entre las dos caras de una pieza fina (2,5 vóxeles) daba 1,3
  puntos; con las poses buenas, 0,6, y **mejora los seis un poco: −3,9 % en vez de −3,5 % a 1 mm.** `split_sides` no aporta.
- **El freno en `bridge` es la escala**, no la fusión. Ahí es donde miraría.

## 2026-12-26 17:57 UTC · Malla final de densa: fundir a 1,5 mm y aligerar. Cerrar huecos no cambia las cifras

> **CORREGIDO en el mensaje de arriba:** las filas de `bridge` y `audi` de esta tabla se midieron con las poses estropeadas, y la banda no era la misma en todas. No uséis estas cifras.

Los seis objetos reales de «mirar», 48 fotos a **1008 px** (no a 1920, como la app), deriva de 3 mm y 0,18°, guía del LiDAR. Se mide una vez y se repite solo la fusión (`lee=1 poses=0`).
Medidor de `objetos_reales.py`. Media de los seis; el cambio, media de lo que cambia cada uno:

| Fusión | Forma | p95 | a 5 mm | a 2 mm | Triángulos |
|---|---|---|---|---|---|
| Hoy, 2 mm | 0,919 mm | 2,56 | 90,0 % | 74,8 % | 42 mil |
| **1,5 mm** | **0,852 (−7,7 %, mejor en 6 de 6)** | 2,30 | 89,3 % | 74,0 % | 73 mil |
| 1,5 mm y `esc_mesh_aligerar` a 0,2 mm | 0,857 (−7,2 %, 6 de 6) | 2,32 | 89,1 % | 73,9 % | **8 mil** |
| 1,5 mm y aligerar a 0,5 mm | 0,862 (−6,6 %, 6 de 6) | 2,32 | 89,2 % | 74,0 % | 4 mil |
| 1 mm, banda 4 mm | 0,840 (−9,5 %, 5 de 6) | 2,26 | 88,5 % | 72,3 % | 166 mil |
| 1 mm, banda 4 mm, peso mínimo 0,5 | 0,915 (−0,9 %, 3 de 6) | 2,71 | 90,5 % | 75,1 % | 174 mil |
| Hoy, aligerado a 0,5 mm | 0,928 (+1,0 %) | 2,60 | 89,8 % | 74,9 % | 3 mil |

- **Propuesta: `voxel` 0,0015 (la banda de 6 mm no se toca) y después `esc_mesh_aligerar` con `error_max` 0,0002.** Menos error y cinco veces menos triángulos que hoy.
- **Lo que cuesta:** casi un punto de cobertura a 2 mm, casi todo en `bridge` (79 → 70 %), que es fino. Con 1 mm cae a 59 %. En los otros cinco cambia entre −1 y +2 puntos.
- El vóxel más fino gana en parte porque exige más medidas por vóxel y deja fuera lo dudoso: con el peso mínimo a la mitad, la ganancia desaparece.
- **Falta comprobarlo a 1920 px.** Con fotos más grandes hay más medidas por vóxel, y el mejor tamaño puede ser menor.

**Cerrar huecos** (`core/src/huecos.rs`; `Ajustes.huecos`, apagado; `huecos=0.01` en el ejemplo). Tapa agujeros de hasta ese tamaño siguiendo la curva de alrededor, si no son el contorno de un trozo suelto
y si no hay dos fotos o más que vean algo detrás. Con 1 cm, sumando los seis:

| | Agujeros pequeños | Cerrados | Se ve algo detrás | Añadido a menos de 2 mm de la verdad | Forma | a 2 mm |
|---|---|---|---|---|---|---|
| 2 mm, con guía | 171 | 98 | 18 | 80 % | +0,007 mm | +0,0 |
| 2 mm, sin guía en la fusión | 152 | 93 | 16 | 80 % | +0,002 | +0,2 |
| 1,5 mm, con guía | 279 | 164 | 10 | 81 % | −0,002 | +0,3 |

- **Es una mejora de aspecto, no de cifras**, y una quinta parte de lo que añade queda a más de 2 mm. Entre el 28 y el 38 % de los agujeros no se toca: lo de alrededor no dice qué va dentro, o no son agujeros.
- «Sin guía en la fusión» no es «solo fotos» de verdad: las profundidades se buscaron con la guía.
- No he mirado las mallas en imagen ni he ejecutado las pruebas propias de `densa`, que piden GPU.

## 2026-12-26 16:42 UTC · LiDAR real de cerca: la fusión no es el freno. Y Depth Anything 3, medida y lista

### Vóxel y fusión del LiDAR en modo objeto, con objetos reales

MobileBrick, LiDAR de un móvil a unos 30–45 cm, poses de sus autores, hasta 60 fotogramas. **Ningún ajuste da un salto; dejaría los 5 mm de hoy.** Elegido con siete objetos
y comprobado con otros siete. Cambio del error de forma (mediana por objeto; menos es mejor):

| | Para elegir | Comprobación | Cubierto a 5 mm (comprobación) |
|---|---|---|---|
| Hoy, 5 mm | 2,23 mm | 3,86 mm | 57 % |
| 3 mm | +9,1 % | +6,2 % | 58 % |
| 5 mm con `split_sides` | +0,5 % | +0,7 % | 57 % |
| 5 mm con `aplanar_objeto` | +0,1 % | +0,2 % | 57 % |
| 5 mm, peso mínimo 4 en vez de 0,5 | −2,7 % | −7,2 % | 54 % |
| 4 mm, banda 12 mm, peso 2 y ajuste conjunto | sin medir | −9,7 % | 57 % |

- **Los 3 mm ganaban en `audi` (1,52 → 1,41), pero no en general:** peor en 5 de 7 objetos, en las dos mitades.
- El peso mínimo quita superficie vista pocas veces. **El 4 no se puede llevar tal cual a la app**, que funde muchos más fotogramas; habría que probarlo con una grabación suya.
- **Dónde está el error:** cambiando por la verdad solo el interior de lo que mide el LiDAR, baja un 45 %; solo el borde, un 8 %; quitando el sesgo de cada foto, un 1,5 %. Para mejorar
  «Solo LiDAR» hay que corregir la medida, no la fusión. En los 5 objetos que miré, el LiDAR se desvía entre −4 y +9 mm de mediana.
- **Salvedades:** entre los siete para elegir hay cuatro que el banco común reserva para el final (`beetles`, `boat`, `convertible`, `ferrari`): no los había visto marcados. Fuera quedan `castle`,
  `bridge`, `london_bus` y `space_shuttle`, donde el LiDAR falla por centímetros. Medidor propio con el encaje acotado (2 cm y 3°), porque el común se escapa en algunos: mis cifras no son exactamente las suyas.

### Depth Anything 3 en el iPhone (`ml/da3`, `core/src/multivista.rs`)

`esc_multivista` hace toda la cadena (ventanas de 8 fotos, escalas, consenso, ajuste conjunto y fusión a 3 mm). Simulado, 48 fotos, 8 bits, una ejecución. Forma · a 5 mm · a 2 mm:

| | Escritorio | FlightHelmet a 45 cm |
|---|---|---|
| LiDAR | 3,20 mm · 62 % · 30 % | 3,29 mm · 63 % · 30 % |
| LARGE-1.1, con guía | **1,07 · 96 % · 86 %** | 2,21 · 82 % · 42 % |
| … y `esc_acabado` | 1,16 · 96 % · 84 % | **1,57 · 88 % · 60 %** |
| LARGE-1.1, sin LiDAR en ningún paso | 1,32 · 96 % · 80 % | 1,79 · 84 % · 51 % |
| BASE, con guía | 1,49 · 93 % · 70 % | sin medir |
| … y `esc_acabado` | 1,44 · 95 % · 75 % | sin medir |

- **Lo que lo consigue es unir bien las ventanas:** con LARGE, de 2,36 a 1,08 mm (escalas resueltas juntas y ajuste conjunto). No se pierde nada frente a las 48 fotos de golpe (1,15).
- **El afinado no siempre ayuda:** mejora el casco con guía y empeora el escritorio con LARGE.
- En el casco con guía el ajuste conjunto no se aplicó, y salió peor que sin guía (2,21 frente a 1,79). Sin investigar.
- Bits: 8 no pierden nada (1,42 frente a 1,42 en BASE; 1,10 frente a 1,08 en LARGE). A 4 bits LARGE cae a 1,70, peor que BASE.
- Mac de CI (dato de la sesión principal, versión sin girar): pico de 505 MB en LARGE y 376 en BASE. Tiempos en un iPhone, sin medir.
- Fotos tumbadas: dos funciones por modelo, «apaisada» y «vertical». BASE ocupa 138 MB con las dos. En el escritorio simulado en vertical, 1,83 mm, con un cuarto menos de encuadre.
- El 0,7 % de escala que se va en Core ML **no** es por fp16 (0,04 %). Los pesos de 8 bits explican algo más de la mitad (0,39 %); el resto, sin localizar.
- **No medido:** `esc_multivista` con objetos reales, dragón, cámara y coche, menos ventanas, y `elementos` encima. Lo dejé al cambiar la prioridad.
- Licencia de LARGE-1.1: la ficha dice Apache-2.0 y el README del proyecto, CC BY-NC 4.0. Se trata como no comercial.

## 2026-12-26 12:58 UTC · Techo de la malla final: cambiar el TSDF no da el salto; el error está en la profundidad

**Ninguna de las superficies globales probadas baja el error a la mitad, ni con LiDAR ni con profundidad exacta. No he implementado ninguna en Rust.** Lo que
sí lo baja a la mitad, con el TSDF de ahora, es una profundidad con la mitad de error.

Error medio de forma en mm (medida de `ajuste.py`, la misma que `comun.py`) y superficie a menos de 2 mm. FlightHelmet a 45 cm en habitación. «Exacta»: 1 mm de ruido y poses reales.

| | Escritorio, LiDAR | Casco, LiDAR | Escritorio, exacta | Casco, exacta |
|---|---|---|---|---|
| **TSDF de hoy, 5 mm** | 3,20 · 30 % | 3,28 · 30 % | 0,75 · 96 % | 0,76 · 76 % |
| TSDF, 3 mm | 3,59 · 30 % | 3,61 · 30 % | 0,63 · 98 % | 0,60 · 80 % |
| Poisson (Open3D, recortado a lo medido) | 4,05 · 34 % | 3,55 · 29 % | **0,58** · 95 % | **0,56** · 83 % |
| Delaunay y corte mínimo (COLMAP) | 4,25 · 31 % | 3,98 · 32 % | 0,68 · 98 % | 0,84 · 82 % |
| Delaunay y corte mínimo (OpenMVS) | 3,59 · 35 % | 3,98 · 32 % | sin medir (más de 100 s) | 1,20 · 83 % |
| OpenMVS sobre los puntos del TSDF | **2,91** · 34 % | 3,29 · 30 % | sin medir | sin medir |
| COLMAP sobre los puntos del TSDF | 3,00 · 33 % | 3,35 · 30 % | 0,68 · 98 % | 1,11 · 79 % |
| *La malla real, medida contra sí misma* | *0,50 · 99 %* | *0,38 · 100 %* | *0,50 · 99 %* | *0,38 · 100 %* |

- **La última fila es el suelo del medidor.** Con profundidad exacta, al TSDF de 3 mm le sobran 0,13 mm en el escritorio y 0,22 en el casco. Esa cifra no puede
  bajar a la mitad ni con una malla perfecta. No reproduzco el 1,03 mm del casco: con mis condiciones me salen 0,76 a 5 mm y 0,60 a 3 mm.
- **Con LiDAR, un promedio ideal tampoco llega.** Promediar en cada punto real todo lo que ven las fotos da 3,44 mm en el escritorio (sin encajar la forma).
- **Cantos y aspecto.** Distancia mediana a los cantos vivos, y desvío de la dirección de la superficie en lo liso:

| | Escritorio, LiDAR | Casco, LiDAR | Escritorio, exacta | Casco, exacta |
|---|---|---|---|---|
| TSDF, 5 mm | 2,3 mm · 17° | 5,3 mm · 19° | 0,9 mm · 3° | 1,5 mm · 9° |
| TSDF, 3 mm | 2,2 mm · 20° | 5,4 mm · 19° | 0,8 mm · 2° | 1,2 mm · 6° |
| Mejor referencia en cantos | 2,1 mm · 24° | 4,8 mm · 27° | 0,8 mm · 6° | 1,1 mm · 14° |

  (No cuento «free-space support» de OpenMVS, que roza más los cantos pero destroza la forma: 28 mm en el escritorio.) El TSDF sí redondea, pero unas décimas.

**De dónde sale el error con LiDAR** (TSDF, 5 mm):

| | Escritorio | Casco |
|---|---|---|
| Como hoy | 3,20 | 3,28 |
| Con poses exactas | 3,22 | 3,33 |
| Profundidad exacta, poses con deriva | 0,83 | 0,94 |
| Profundidad exacta a 256×192 | 0,86 | 0,82 |
| **Error del LiDAR a la mitad** | **1,77** | **1,86** |
| Error del LiDAR a la cuarta parte | 1,24 | 1,32 |

Ni las poses ni la resolución: es la ondulación por zonas y los puntos separados del propio LiDAR. **Ese ruido es un supuesto de `lidar_sim.py`** (0,5 % de la
distancia, por zonas), no una medida de un iPhone. Todo lo de esta tabla depende de él.

**Recomendación:**
1. No sustituir el TSDF. Poner el esfuerzo en la profundidad: estéreo multivista o red con las fotos, anclada al LiDAR. Meta: la mitad del error del LiDAR.
2. Con esa profundidad, bajar el vóxel final a 3 mm: casco, de 0,76 a 0,60 mm. Con LiDAR solo, 3 mm empeora.
3. En el modo solo LiDAR, lo único que ha movido la cifra es suponer formas: aplanar da 2,35 mm y, con lados, 2,08. No llega a la mitad (1,60).
4. Medir el ruido de un iPhone real contra una pared y una caja conocidas, antes de seguir afinando contra uno supuesto.

**Lo que no he probado:** dual contouring con normales, los métodos de los dos últimos años (solo hice dos búsquedas, sin encontrar código que comparar) ni los programas con
otros ajustes. Tampoco dragón, cámara ni coche, porque no hay ganador que comprobar. Por lo de arriba, no espero que cambien la conclusión con LiDAR; en cantos con
profundidad exacta, dual contouring podría ganar décimas.

Se repite con `pruebas/escaneo_virtual/superficies.py` (malladores) y `cantos.py` (cantos, direcciones y suelo del medidor). COLMAP es BSD; OpenMVS es AGPL y solo se ha
ejecutado, sin copiar nada.

## 2026-12-26 06:19 UTC · `esc_mesh_aplanar_objeto` ya no estropea dragón ni cascos

Reproducido el fallo que encontró la sesión principal (dragón y DamagedHelmet) y arreglado. Misma función y mismos parámetros. **Los cables con relieve están sin
medir**: hace falta la red PromptDA, que no tengo aquí. Habría que repetir `zonas.py` antes de activarlo.

Error medio de forma (LiDAR solo, 5 mm, 3 mm de deriva):

| | Sin aplanar | Antes | Ahora |
|---|---|---|---|
| Dragón | 3,55 mm | 4,52 (+27,3 %) | 3,54 (−0,3 %) |
| DamagedHelmet | 2,68 mm | 3,19 (+19,0 %) | 2,68 (−0,1 %) |
| FlightHelmet en habitación (reservado para el final) | 3,28 mm | sin medir | 3,27 (−0,2 %) |
| Escritorio | 3,20 mm | 2,35 (−26,4 %) | 2,35 (−26,4 %) |
| Balde | 1,76 mm | 1,67 (−5,1 %) | 1,76 (+0,2 %): **pierde la mejora** |
| Pato · elefante · gnomo · casco | | −0,1 · −0,3 · 0,0 · +0,4 % | igual |

FlightHelmet es el mismo modelo que «casco», a otra escala y en una habitación: como prueba final vale menos que un modelo nuevo.

- **Causa 1:** tomaba el costado del dragón y del casco por una pantalla y además le tapaba los huecos. Ahora una pantalla tiene que llenar el 90 % de su
  rectángulo (las reales, 92–100 %; dragón, 88 %; casco, 81 %) y ondular 3,5 mm como mucho (reales, 2,5–2,8; falsas, 4,2). El margen sale de pocas pantallas.
- **Causa 2 (cables):** lo que sobresalía se apartaba del plano, pero después se recogía como vértice suelto. Prueba nueva con un cable de 5 mm: antes conservaba
  357 de 562 vértices altos; ahora, más del 90 %.
- Portátil y tableta siguen como en el mensaje de abajo: solo se aplana el monitor, y el portátil si se activan los lados. Para los dos, mejor `elementos.rs`.

## 2026-12-26 05:42 UTC · Paredes finas por lados, apagado: menos agujeros y mejor forma, pero no llega a la meta en `escritorio`

**Meta cumplida a medias.** En `escritorio`, el modo objeto baja de 13,6 a **9,4 %** de huecos; el modo espacio tiene **9,0 %**. Faltan 0,4 puntos. En las demás
no empeora ni los huecos ni el error medio de forma. Empeoran otras cosas, marcadas abajo.

**Desde Swift**, si se quiere probar (cabecera `escaner_malla.h`), después de `esc_scanner_set_object_mode`, que lo apaga, y antes de escanear:

```swift
esc_scanner_set_split_sides(scanner, 1)
```

En Rust, `FusionOptions { split_sides: true, ..FusionOptions::object() }`. Apagado en todas las configuraciones.

LiDAR solo, 5 mm, 3 mm de deriva. Se repite con `pruebas/escaneo_virtual/huecos.py <capturas> --nucleo …`. Mide los huecos a su manera: **no se comparan con el
21,4 y el 16,1 % de `bordes.rs`**, que no he ejecutado porque está en `claude/textura-fotos`. Tiempos en 4 núcleos, nada en un iPhone.

| | Huecos: espacio | objeto | **lados** | Forma: objeto → lados | p95 | ms por fotograma | Memoria |
|---|---|---|---|---|---|---|---|
| Escritorio | 9,0 % | 13,6 % | **9,4 %** | 3,19 → 2,77 mm (−13,2 %) | −5,1 % | 20,7 → 29,2 | 313 → 319 MB |
| Balde | 6,5 % | 21,2 % | **6,7 %** | 1,76 → 1,73 mm (−1,6 %) | **+9,7 %** | 9,3 → 15,3 | 109 → 113 MB |
| Elefante | 8,3 % | 8,7 % | **8,6 %** | 1,55 → 1,52 mm (−1,5 %) | +1,9 % | 7,2 → 8,2 | 74,6 → 74,9 MB |
| Gnomo | 5,3 % | 5,5 % | **5,3 %** | 4,07 → 3,97 mm (−2,5 %) | −1,7 % | 21,5 → 26,1 | 127 → 128 MB |
| Casco | 7,4 % | 7,9 % | **7,4 %** | 3,04 → 2,98 mm (−2,1 %) | −0,2 % | 14,9 → 17,7 | 113 → 114 MB |
| Pato | 2,7 % | 2,8 % | **2,6 %** | 1,34 → 1,33 mm (−1,2 %) | −2,4 % | 9,1 → 10,2 | 88,8 → 89,3 MB |

Los umbrales se han elegido mirando estas mismas capturas, sobre todo escritorio, balde y elefante; gnomo, casco y pato solo entraron en la comparación final.

**Peor que ahora:**
- **Tiempo:** entre un 12 y un 21 % más en lo macizo, un 41 % en el escritorio y un 65 % en el balde. Sacar la malla, de 0,50 a 0,74 s en el escritorio.
- **Se ve más el revés** de alguna cara: del 4,6 al 7,4 % en el balde, del 1,7 al 2,2 % en el escritorio, del 0,9 al 2,0 % en el elefante.
- Balde: p95 de 5,34 a 5,86 mm. Elefante: error de sitio +2,6 %, por encima del 2 %.
- **No se guarda en `tsdf.bin`:** al reabrir un escaneo se pierde. Tampoco lo usa la malla en directo ni la extracción por teselas.

**Cómo** (`core/src/caras.rs`; idea de «Directional TSDF», Splietker y Behnke, 2019, implementación propia). El volumen normal promedia los dos lados. Solo donde se
contradicen (más de 140°) se guarda además lo de cada lado. Al sacar la malla se quitan las caras a más de 3 mm de lo que vio su lado, se cosen las que faltan
y vuelve lo quitado que nadie sustituyó.

**Descartado:** sustituir la zona entera por las dos caras (escritorio 8,7 %, pero elefante del 8,7 al 14,0 %); añadir sin quitar sobre el promedio (escritorio 8,8 %,
pero la forma del balde pasa de 1,76 a 3,52 mm). Los dos volúmenes completos no los he probado.

### Aplanado con la escena `escritorio` corregida: solo funcionaba en el monitor

p95 de la ondulación, en mm. La última columna es `esc_mesh_aplanar_objeto` sobre la malla con lados:

| | Sin aplanar | `aplanar_objeto` | Lados y `aplanar_objeto` |
|---|---|---|---|
| Portátil | 6,31 | 6,31 (no lo toca) | **2,77** |
| Monitor | 7,04 | **0,62** | **0,17** |
| Tableta | 4,83 | 5,19 (no mejora) | 5,15 (no mejora) |

Error de forma de la escena: 3,20 → 2,35 mm, y 2,08 con lados. El giro del plano del portátil empeora con lados: de 2,09 a 3,41°. **La tableta apoyada en la mesa
sigue sin resolver.** La cifra de antes salía bien porque flotaba. No he repetido `zonas.py`.

**Recomendación:** probar en el iPhone solo en modo objeto, mirando el tiempo por fotograma, antes de encenderlo.

## 2026-12-26 04:03 UTC · Pantallas planas en modo objeto sin estropear lo curvo: `esc_mesh_aplanar_objeto`

**Desde Swift**, en `RustScanner.lightened(textured:object:)`, donde ahora `object` da `nil`:

```swift
let flat = object ? esc_mesh_aplanar_objeto(handle, EscPlanosParams(tolerancia: 0, angulo: 0, lado_minimo: 0), nil)
                  : esc_mesh_aplanar(handle, planes, nil)
```

El resto sigue igual: después, `esc_mesh_aligerar`. Cabecera `core/include/escaner_malla.h`. Se repite con
`pruebas/escaneo_virtual/aplanado.py <capturas> --nucleo …`. LiDAR solo, 5 mm, 3 mm de deriva; el ondulado de los cristales es el supuesto de
`cristal()` en `ajuste.py`. Nada en un iPhone.

> **CORRECCIÓN: la tabla de `escritorio` que sigue no vale.** Se midió con la escena defectuosa, en la que todo flotaba 26 mm. En la corregida
> solo se aplana el monitor. Cifras buenas en el mensaje de arriba. En lo curvo fallaba con otros modelos: ver el mensaje de arriba del todo.

**Escena `escritorio`** (RMS y p95 al mejor plano; posición de ese plano respecto al real):

| | Ondulación RMS | p95 | Plano a | Giro | Error medio |
|---|---|---|---|---|---|
| Portátil | 3,18 → 1,11 mm | 6,23 → 2,28 | 0,65 → 1,13 mm | 1,16 → 0,96° | 2,78 → 1,55 mm |
| Monitor | 3,41 → 1,43 mm | 6,82 → **0,56** | 0,28 → 0,02 mm | 0,79 → 0,62° | 2,86 → 1,06 mm |
| Tableta | 2,90 → 1,03 mm | 5,44 → **0,63** | 0,39 → 0,73 mm | 1,37 → 1,50° | 2,48 → 1,29 mm |

Con `esc_mesh_aplanar` a 6 mm casi no cambian (p95 de 6,23, 6,78 y 5,44). La escena entera pasa de 4,03 a 2,81 mm de error de forma.
El RMS que queda en el monitor son restos entre la cara de delante y la de atrás, que no se ven.

**Lo curvo** (error de forma; límite pedido, +2 %):

| | Sin aplanar | Aplanado | Solo aligerar | Aplanar y aligerar |
|---|---|---|---|---|
| Balde | 1,76 mm | −4,8 % | −0,6 % | −6,2 % |
| Pato | 1,34 mm | 0,0 % | +7,3 % | +7,1 % |
| Elefante | 1,55 mm | −0,7 % | +3,9 % | +3,6 % |
| Gnomo (sin usar para ajustar) | 4,07 mm | +0,1 % | +1,4 % | +1,7 % |
| Casco (sin usar para ajustar) | 3,04 mm | +0,2 % | +1,3 % | +1,3 % |

El pato y el elefante pierden un 4–7 % **por aligerar, que la app ya hace**, no por aplanar. En piezas pequeñas convendría `error_max` 0,0005; no lo he medido.

**Cómo.** Primero los planos de siempre, sin lo que sobresale más de 3 veces su ruido (cables). Luego, planos grandes en celdas de 2,5 cm, con 14 mm de
tolerancia. Se aceptan si llenan un rectángulo de 13 cm o más y su error ondula en vez de seguir una forma suave. Ahí se tapan los agujeros de
hasta 5 cm. Tarda 0,3–2,8 s en 4 núcleos (hasta 1,9 millones de triángulos).

**Límites:**
- **La tapa del portátil llega de la fusión como un colador**: sus dos caras distan 6 mm y ondulan otro tanto. Aquí se reconstruye tapando agujeros, y el
  contorno queda dentado. Mejorarlo de verdad toca a la fusión o al borde rectangular de `elementos.rs`.
- **Un hueco real de menos de 5 cm en una superficie ondulada se taparía.** En una sin ondas (reja, marco) no se tapa nada.
- Un móvil (7 cm de ancho) es demasiado pequeño para tratarlo como pantalla.
- El umbral que separa una pantalla de un lomo suave tiene poco margen: 0,69 la tableta, 0,83 el pato, corte en 0,76. Un monitor de 1 m de radio sigue
  curvo en la prueba, pero solo está probado con una rejilla.
- No uso las fotos ni su color: con la forma ha bastado en esta escena.

## 2026-12-25 21:36 UTC · `esc_object_seed` y `esc_object_cut`, con la interfaz pedida

Cabecera `core/include/objeto.h`, ya en `module.modulemap`; código en `core/src/recorte.rs`. Es lo del mensaje siguiente con la interfaz de la pantalla, más la
semilla y los toques en «esto no». **Gana o iguala a `esc_object_segment` en las cinco escenas, así que se puede conectar**, con la salvedad de MobileSAM.

| Escena | Vóxel | Semilla: parte suya | Semilla: parte del objeto | Recorte solo con las fotos que la ven | Si las máscaras unen dos cosas en todas las fotos | … y un toque en «esto no» |
|---|---|---|---|---|---|---|
| Balde solo | 5 / 10 mm | 100 / 100 % | 10 / 11 % | 99,9 / 99,9 (24 y 24 fotos) | | |
| Balde y pared | 5 / 10 mm | 100 / 100 % | 13 / 3 % | 94,4 / 98,4 (23 y 23) | | |
| Balde y caja | 5 / 10 mm | 100 / 100 % | 14 / 14 % | 97,9 / 97,4 (22 y 22) | 52,1 / 52,4 | **63,9** / 91,0 |
| Taza y libro | 5 / 10 mm | 100 / 100 % | 4 / 11 % | 99,7 / 98,0 (12 y 15) | 46,3 / 47,5 | 99,1 / 97,0 |
| Balde con asa | 5 / 10 mm | 100 / 100 % | 13 / 12 % | 99,6 / 97,6 (24 y 24) | | |

Las dos últimas columnas son el peor caso: MobileSAM marcando siempre los dos objetos. Las máscaras son simuladas.

Para la pantalla:
- **La semilla es solo un trozo, entre el 3 y el 14 % del objeto. No uséis su caja tal cual como caja del objeto en MobileSAM:** le diría que es así de pequeño.
  Mejor solo el punto, o hacer dos vueltas: semilla → máscaras → `esc_object_cut` → `esc_object_prompts` con esa malla → máscaras → recorte final.
- `scene` tiene que ser la malla sin aligerar: votan los vértices, y una cara grande casi no tiene. Puede estar recortada; con `volume` se sabe qué tapa a qué.
- Máscara vacía o sin guardar: no vota. Hay prueba con PNG en disco, una vacía y otra que falta.
- `agreement` es cuánto coincide cada foto con las demás; con fotos buenas ronda 0,6–0,9, porque unas ven el interior y otras no. No es una nota de calidad.
- Los toques de `exclude` se aplican al final. Con el balde y la caja a 5 mm solo mejoran a medias.
- Dependencia nueva: `png` (MIT/Apache-2.0).

## 2026-12-25 21:11 UTC · «Quedarse solo con el objeto»: votar con las máscaras sube de 50 a 97–100 % cuando el objeto toca otro

Datos simulados, máscaras simuladas; nada en un iPhone ni con MobileSAM. Se repite con `examples/recorte.rs` (1,5 min). Código en
`core/src/recorte.rs`, cabecera `core/include/recorte.h` (ya en `module.modulemap`). De GAIN-GS solo se han tomado ideas; no se ha copiado código.

**Los fallos eran reales.** Intersección / unión (IoU) en 3D contra la verdad, en %, ponderada por área; 24 fotos salvo la última columna:

| Escena | Vóxel | Actual (`object::segment`) | Nuevo, sin máscaras | Máscaras perfectas | Bordes corridos 5 px | 20 % de fotos mal | Las dos cosas | Las dos, 8 fotos |
|---|---|---|---|---|---|---|---|---|
| Balde solo | 5 mm | 98,0 | 99,3 | 99,9 | 99,9 | 99,9 | 99,9 | 99,7 |
| | 10 mm | 96,0 | 98,5 | 99,9 | 99,9 | 99,9 | 99,9 | 99,5 |
| Balde pegado a la pared | 5 mm | **nada** | 97,2 | 94,4 | 94,2 | 94,7 | 94,3 | 95,7 |
| | 10 mm | **nada** | 96,1 | 98,3 | 98,4 | 98,2 | 97,7 | 97,9 |
| Balde tocando una caja | 5 mm | **51,7** (los une) | 82,8 | 97,9 | 97,9 | 98,0 | 98,0 | 95,9 |
| | 10 mm | **51,5** (los une) | 57,9 | 97,4 | 97,3 | 97,5 | 97,2 | 95,7 |
| Taza sobre un libro | 5 mm | **50,1** (los une) | 46,4 | 99,7 | 99,7 | 99,8 | 99,7 | 99,3 |
| | 10 mm | **65,2** (los une) | 47,9 | 99,8 | 97,7 | 99,4 | 97,0 | 97,8 |
| Balde con asa | 5 mm | 98,1 | 99,4 | 99,6 | 98,8 | 99,5 | 98,5 | 97,8 |
| | 10 mm | 96,2 | 98,4 | 97,6 | 97,4 | 97,6 | 97,3 | 97,1 |

Fotos «mal»: máscara invertida, corrida 80 px, media foto, engordada 60 px o un tercio de la foto. Quedan 19 fotos de 24, y con la caja 18: ahí descarta también una buena.
Tiempo con 24 fotos: 0,1–0,4 s a 1 cm y 0,4–1,0 s a 5 mm (600.000 triángulos), en 4 núcleos.

**Cómo funciona.** Cada foto vota los vértices que ve según la profundidad de la malla, con más peso de frente y de cerca y casi nada en el contorno.
Se descartan las fotos que no están de acuerdo con las demás, sin contar su propio voto. Lo no visto toma la etiqueta más cercana por la malla, y cruzar
un rincón cuesta hasta 30 veces más. **No hace falta red por escena.** El recorte sin máscaras quita suelo y paredes (planos que llegan a más de 40 cm).

**Uso** (después de tocar el objeto):
1. `esc_recorte_new(malla completa)` y `esc_recorte_aproximado(r, tap)`. En lugar de `esc_object_segment`, o solo cuando devuelva NULL.
2. Con esa malla, `esc_object_prompts` y MobileSAM como ahora; cada máscara, además de guardarse, a `esc_recorte_mascara(r, dataset, nombre, …)`.
3. `esc_recorte_resolver(r, tap, &info)` da la malla recortada; `esc_recorte_splats(r, entrada, salida, 0.03)`, las gaussianas;
   `esc_recorte_puntos`, la etiqueta de puntos sueltos.
4. Opcional: repetir 2 y 3 con la malla del paso 3, que da cajas mejores.

**Recomendación: conectarlo para el balde junto a la pared, donde hoy no sale nada. Para objetos que se tocan, comprobar antes una cosa:**
- **La tabla supone que MobileSAM acierta en la mayoría de las fotos, y ahí es donde puede fallar.** Si el primer recorte une el balde y la caja, la caja
  que se le pasa a MobileSAM abarca los dos, y puede devolver los dos en todas las fotos. Un error que se repite no lo arregla ninguna votación.
  Habría que pedirle esas máscaras con el punto tocado sin caja, o con una caja más pequeña. No lo he podido medir aquí.

**Otros límites:**
- Junto a la pared, a 5 mm, votar (94 %) queda algo por debajo del recorte sin máscaras (97 %): falta parte de lo que la pared no deja ver.
- El recorte sin máscaras no separa objetos que se tocan.
- Sin gaussianas reales no he medido `esc_recorte_splats`: usa la misma etiqueta que la malla, y lo que esté a más de `reach` se descarta.

## 2026-12-25 18:33 UTC · «Qué falta»: 21 de 22 huecos encontrados y ninguna falsa alarma en objetos enteros

Datos simulados (balde, caja y taza sobre un suelo, 5 y 10 mm, con ruido y deriva); nada en un iPhone. Se repite con
`examples/que_falta.rs` (unos 3 minutos). Código en `core/src/que_falta.rs`; cabecera `core/include/que_falta.h`, ya en `module.modulemap`:

```c
EscMissing *esc_missing_new(void);
void esc_missing_free(EscMissing *m);
int32_t esc_missing_update(EscMissing *m, const EscScanner *s, const float *camera, const EscMissingOptions *options, EscMissingResult *out);
```

`options`: `{centro, radius 1.0, min_weight 0.5, max_blocks 1000}`. Devuelve hasta 5 zonas (centro, normal, desde dónde mirar, tamaño, motivo),
la parte cubierta y los bloques pendientes. Una vez por segundo, en la cola de fusión, pasando la pose de la cámara (OpenCV).

| | Resultado |
|---|---|
| Huecos reales de más de 5 cm encontrados | 21 de 22 |
| Avisos de «falta» sin nada real cerca | 1 de 33 (un parche de 5 cm que sí quité, casi tapado al fundir) |
| Avisos de «falta» en los 9 escaneos enteros | 0 |
| Tiempo por llamada (4 núcleos) | mediana 8,0 ms, p95 12,3, peor 16,8 |

- El que no ve: la taza sin un lado, a 5 mm y con 5 mm de deriva. **Por debajo de 4 cm no avisa nunca**, y en una taza eso es medio objeto.
- El tiempo cumple los 10 ms en mediana, no siempre. Bajar `max_blocks` lo recorta a cambio de tardar más llamadas en ponerse al día.
- **El porcentaje es orientativo**, con hasta 12 puntos de error en estas pruebas. Balde sin un lado: 84–89 % frente a 81–83 % real; caja sin un
  lado: 62–64 % frente a 74 % a 5 mm, y 79 % frente a 75 % a 1 cm.
  Es −1 si no hay un objeto separado de las paredes. No cuenta la base.
- El tamaño también es aproximado, sobre todo a 1 cm; el centro y desde dónde mirar sí apuntan al sitio.
- Los motivos «lejos» y «refilón» se deducen de la cámara en cada llamada, sin comprobar si algo tapa la zona. **No he medido sus aciertos**, solo
  que salen de 0 a 4 por escaneo.
- En una habitación solo se buscan huecos rodeados de superficie, y no está medido.

## 2026-12-25 17:26 UTC · Miniatura por trozos en 3–4 ms y aplanado que respeta baldes y esferas

Todo medido en esta máquina de 4 núcleos con datos simulados; nada en un iPhone. Parte de `e1876ba`.

**1. Miniatura en directo** (`core/src/preview_groups.rs`, `preview_ffi.rs`, cabecera `core/include/preview.h`, ya en `module.modulemap`):

```c
EscPreview *esc_preview_new(void);
void esc_preview_free(EscPreview *p);
int32_t esc_preview_update(EscPreview *p, const EscScanner *s, const EscPreviewOptions *options, EscPreviewChanges *out);
int32_t esc_preview_group(const EscPreview *p, uint32_t i, EscPreviewGroup *out);     // i < updated
int32_t esc_preview_removed(const EscPreview *p, uint32_t i, int32_t key[3]);          // i < removed
```

El contador de cambios lo lleva `EscPreview` por dentro: Swift no tiene que guardarlo. Un nodo de SceneKit por `key`: primero se quitan los
que desaparecen y luego se sustituye entero cada grupo cambiado. Con 28.704 bloques (habitación de 5×4 m a 1 cm, 1,6 millones de triángulos):

| | Mediana | Peor |
|---|---|---|
| `esc_scanner_preview` completa (una medida, sin recorte por radio) | 112 ms | |
| Por trozos, sin límites, cada 5 fotogramas | 13,3 ms | 23,2 ms |
| 150.000 triángulos, 24 grupos por llamada | 3,0–3,5 ms | 5,3 ms |
| 150.000 triángulos, 48 grupos por llamada, cada fotograma | 4,3 ms | 7,2 ms |

- **Usad `max_groups` 24–48 y llamad en cada fotograma o cada dos.** Sin ese tope no se cumplen los 10 ms: cada 5 fotogramas cambian unos 120
  grupos. Con él, lo cercano sale antes y lo demás espera; mientras se gira rápido hay cientos de grupos pendientes (se ven con su malla
  anterior), y con la cámara quieta se pone al día.
- El tiempo es solo el del núcleo: falta sumar crear la geometría en SceneKit.
- Lo incremental da los mismos triángulos, normales y colores que `extract_mesh`, bit a bit, en 40 fotogramas con borrado (`carve`) y tras `reset`.
- `max_triangles` es aproximado: con cambios pendientes puede pasarse (161.214 en el peor caso medido); al día, no.
- Dos grupos vecinos con distinto detalle pueden dejar una rendija en la junta. Con el mismo detalle, no.
- La calidad usa el peso y, si está apuntada, la mejor distancia. **`near` solo se rellena con `nearer_wins` (modo objeto)**; en espacios queda el peso,
  que ya cae con la distancia.
- En `tsdf.rs` he añadido `changes`, `stamps`, `id` y `Block::nearest`; en `surface_nets.rs`, visibilidad y `cells_of`. La fusión no cambia.

**2. Aplanar sin estropear curvas** (`planos.rs`, misma función y parámetros). El ruido tapaba la curva en las posiciones; ahora también se mira
cuánto gira la normal de lado a lado de la zona.

| Balde Ø22–30 cm, fusión de espacios, tolerancia 6 mm | Sin aplanar | Antes | Ahora |
|---|---|---|---|
| Ovalado a 5 mm, sin deriva | 0,48 mm | 2,19 | 0,48 |
| Ovalado a 5 mm, deriva 5 mm | 4,67 mm | 6,04 | 4,67 |

- **A 1 cm no he podido reproducir el 7,3 mm**: con `examples/balde.rs` y el código de `e1876ba` me sale 0,69 mm antes y después de aplanar. Si os sigue
  pasando, decidme con qué parámetros. Con la fusión de objetos, donde la app ya no aplana, aún queda algo a 5 mm: 0,76 → 1,16.
- Prueba nueva con balde, cilindros y esferas de 8 cm a 1 m, a 5 y 10 mm, dos tolerancias y tres ruidos: no se mueve ni un vértice. Con el criterio
  antiguo fallaban 18 de los 96 casos.
- Portátil, mesa y pantalla: mismas cifras que en el mensaje anterior. Lo que se pierde: a una caja de 10×16 cm con deriva le queda una cara sin aplanar
  (error p95 de 5,9 a 7,1 mm).
- `examples/aplanado.rs` repite la tabla de formas; `examples/miniatura.rs`, la de tiempos.

**3. Valla de chapa: no lo he hecho.** Sin un escaneo real, o una medida del tamaño de las ondas, no sabría distinguir la ondulación del LiDAR de la
propia chapa. Hoy se puede probar subiendo `tolerancia` a 0,010–0,012, que en el portátil simulado no empeoró las curvas, pero borra
relieves de ese tamaño.

## 2026-12-25 03:30 UTC · Lo plano sale plano y la malla pesa entre 2 y 6 veces menos; el TSDF, la mitad sin pérdida

Todo es LiDAR **simulado** (60 fotogramas, un portátil sobre una mesa con una taza y una pelota). Nada está probado en un iPhone.
Se repite con `pruebas/malla_ligera/medir.py`. Commit: el que añade este mensaje.

**Funciones para Swift** (`#include` ya puesto en `module.modulemap`; cabecera `core/include/escaner_malla.h`):

```c
EscMesh *esc_mesh_aplanar(const EscMesh *m, EscPlanosParams params, uint32_t *planos);   // {tolerancia, angulo, lado_minimo}
EscMesh *esc_mesh_aligerar(const EscMesh *m, EscLigeraParams params);                    // {error_max, color_max, triangulos, angulo_canto}
int64_t esc_tsdf_comprimir(const char *tsdf, const char *salida, uint8_t perdida);
int64_t esc_tsdf_descomprimir(const char *comprimido, const char *salida);
```

Orden recomendado: `esc_scanner_extract_mesh(…, 3)` → `esc_mesh_remove_loose` → `aplanar({0.006, 0, 0})` → `aligerar({0.001, 0, 0, 40})`.
Si la malla va a llevar textura, `color_max = -1`. Con fotos (PromptDA), `tolerancia = 0` (4 mm).

| Vóxel, ruido | Malla | Error medio / p95 (mm) | Ondulación pantalla / reposamanos / teclado / mesa (mm) | Cantos | Triángulos | PLY | Tiempo |
|---|---|---|---|---|---|---|---|
| 5 mm, normal | hoy | 3,74 / 18,1 | 1,03 / 0,45 / 0,30 / 0,63 | 9,2 | 118.398 | 3,16 MB | |
| | aplanada y ligera | 3,43 / 17,9 | 0,58 / 0,00 / 0,00 / 0,01 | 8,5 | 11.826 | 0,56 MB | 0,8 s |
| | ídem sin mirar color | 3,40 / 17,7 | 0,57 / 0,00 / 0,00 / 0,01 | 8,5 | 9.072 | 0,47 MB | 0,5 s |
| 5 mm, duro | hoy | 5,42 / 28,0 | 0,95 / 0,35 / 0,62 / 0,74 | 11,4 | 135.772 | 3,61 MB | |
| | aplanada y ligera | 4,97 / 27,7 | 0,33 / 0,01 / 0,00 / 0,01 | 10,5 | 17.457 | 0,88 MB | 0,8 s |
| 2,5 mm, normal | hoy | 5,23 / 27,9 | 1,03 / 0,40 / 0,36 / 0,66 | 7,8 | 594.330 | 15,7 MB | |
| | aplanada y ligera | 4,95 / 27,8 | 0,62 / 0,02 / 0,00 / 0,01 | 7,7 | 69.372 | 3,61 MB | 2,8 s |
| 2,5 mm, duro | hoy | 8,32 / 33,3 | 1,03 / 0,40 / 0,68 / 0,96 | 9,3 | 855.818 | 22,4 MB | |
| | aplanada y ligera | 8,13 / 33,4 | 0,39 / 0,02 / 0,00 / 0,38 | 9,3 | 175.551 | 10,0 MB | 3,3 s |
| 10 mm, normal | hoy | 4,31 / 18,5 | 1,33 / 0,42 / 0,25 / 0,76 | 9,8 | 27.256 | 0,73 MB | |
| | aplanada y ligera | 4,04 / 18,5 | 0,84 / 0,00 / 0,00 / 0,00 | 8,7 | 3.137 | 0,12 MB | 0,5 s |
| 5 mm, sin ruido | hoy | 0,69 / 6,3 | 0,10 / 0,02 / 0,15 / 0,02 | 2,3 | 94.346 | 2,51 MB | |
| | aplanada y ligera | 0,68 / 6,3 | 0,00 / 0,01 / 0,00 / 0,01 | 1,9 | 3.272 | 0,11 MB | 0,8 s |

«Normal»: LiDAR por defecto del simulador y 3 mm de deriva. «Duro»: parámetros al azar en cada foto, con desplazamientos de σ 8,5 mm.
Los tiempos son de esta máquina de 4 núcleos, con otras pruebas a la vez.

**Lo curvo no se toca:** cilindros y esferas de 8 cm a 4 m de radio, con ruido: 0 planos, 0,00 mm. Un trozo curvo se reconoce porque
una forma de segundo grado explica su separación al plano (≥ 0,77; en planos escaneados, ≤ 0,56). Aligerar sí le añade ~0,1 mm a la taza y la pelota.

**El suavizado de 3 pasadas no es el culpable:** aleja los cantos entre 0,02 y 0,18 mm y casi no cambia la ondulación. Dejadlo en 3.

**Pesos hoy → propuesta** (vóxel 5 mm, normal): OBJ 10,4 → 1,9 MB; PLY 3,2 → 0,6 MB; `tsdf.bin` 12,3 → 5,5 MB idéntico al octeto, o
3,6 MB redondeando (mueve la malla 0,01 mm de media). A 2,5 mm: 67,8 → 31,7 o 20,4 MB. Propongo:
- Compartir solo el modelo final (GLB) hecho desde la malla ligera; OBJ y PLY, a petición. Nunca el TSDF.
- Guardar el TSDF comprimido con pérdida y borrar `tsdf.bin` después de comprobar que el comprimido se abre. Hay que descomprimir
  antes de `esc_scanner_load`, `esc_splat_train` y las secciones de proyecto.
- `malla.ply` en disco sin aligerar: la usan el ICP y la semilla de los splats, que esperan vértices repartidos.

**Lo que no mejora o se pierde:**
- El error medio baja poco (2–9 %) porque lo dominan los bordes rotos, no las caras. **Entre el 42 y el 52 % de los triángulos finales
  están a más de 8 mm de cualquier superficie real**: velos en las siluetas. Por eso el caso duro a 2,5 mm sigue pesando 10 MB.
- La pantalla queda en 0,3–0,6 mm por lo mismo (su borde se dobla), y el plano entero sale inclinado o desplazado lo que diga el LiDAR:
  aplanar quita la ondulación, no el sesgo.
- Un relieve menor que la tolerancia desaparece. Medido con un libro sobre la mesa: con 6 mm de tolerancia se conservan escalones de 5 mm o
  más y se borran los de 4 o menos. Las teclas (1,2 mm) se pierden, aunque el LiDAR tampoco las veía. Una tapa abombada unos
  milímetros y con cantos marcados saldría plana.
- Las partes sin escanear siguen sin escanear: aquí no se rellenan huecos.

**Comparado con meshoptimizer** (MIT, por su paquete de Rust `meshopt` 0.6, mismas mallas, 1 mm, sin color): a 5 mm sale igual de ligera, 9.228
triángulos frente a 9.162, y es entre 2 y 4 veces más rápido, pero su límite es una media: algún vértice queda a 15,6 mm (aquí, 3,6; en el borde se
admite media arista). A 2,5 mm meshoptimizer baja más, 28.999 frente a 60.289, con máximo de 9,8 mm frente a 4,9. No he copiado código suyo.

**Necesito (no lo toco yo):**
1. **De quien lleve `tsdf.rs` o la entrada del LiDAR: no integrar píxeles junto a un salto de profundidad.** Es lo que más falta hace. Probado
   desde fuera, borrando los píxeles con un salto > 5 % en una ventana de 3×3 o 5×5: los cantos bajan de 8,5 a 4,6 / 3,4 mm (duro: 10,5 a 5,0 / 4,1)
   y la pantalla de 0,57 a 0,44 / 0,26. No reduce los triángulos sueltos, y el error medio sube un poco (3,40 → 3,57). Hay que comprobar
   que no se coma piezas finas.
2. **De la principal:** llamar a las dos funciones al terminar el escaneo (`LiDARScanSession.finish`) y al exportar en `MeshViewer`.
3. **De la instancia del GLB:** partid de `aligerar` con `color_max = -1`; el parámetro `triangulos` fija un máximo si lo necesitáis.

He tocado fuera de mis ficheros: `lib.rs` (3 líneas), `module.modulemap` (1) y `Cargo.toml` (`miniz_oxide`, deflate en Rust puro, MIT).
Pasan las 53 pruebas del núcleo sin la función `splat`; `cargo check` para iOS sin `splat` también pasa. Con `splat` no lo he compilado.
