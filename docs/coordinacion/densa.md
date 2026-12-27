# Mensajes de la sesión de densa

## 2026-12-27 16:10 UTC · Para la 0.19: que la piel única respete los escalones que las fotos han visto

`escalones` (apagado): un trozo de LiDAR pegado a lo ya medido se queda si, a esa distancia, lo confirman más fotos de las que dicen otra cosa. Los seis de ajuste, 16 fotos a 960, los mismos mapas:

| | A 2 mm | Finas | Otra capa (maqueta 8,8) | Forma |
|---|---|---|---|---|
| sin piel única | 73,8 % | 67,7 | 15,7 | 1,39 mm |
| 0.18 | 69,9 | 62,6 | **10,6** | 1,38 |
| · 0,5 mm | 70,9 | 63,5 | 11,1 | 1,37 |
| · 1 mm | 71,9 | 64,5 | 11,5 | 1,36 |
| · **1,5 mm** | **72,2** | **64,5** | 11,8 | 1,36 |
| · 2 mm | 72,6 | 64,9 | 12,1 | 1,37 |
| · 5 mm | 73,4 | 66,4 | 13,9 | 1,38 |

- Es un equilibrio, no una mejora limpia: cada punto que se recupera trae algo de capa. Elegida 1,5 mm. audi, que perdía en la 0.18: 77,1 → 80,7 %, con otra capa 7,0 → 9,8 (maqueta 15,5). Con menos beneficio: motorcycle, otra capa 24,1 → 25,4 (14,3).
- **No sirve** dejar lo que las fotos no contradicen: en muchas segundas pieles no dicen nada, y la capa vuelve a 14,6 (con 3 mm).
- Falta Mac, con 20 y 60 fotos.

## 2026-12-27 15:10 UTC · Balance de la 0.18 con 20 fotos, los seis; y volver a medir, solo fotos

**La 0.18 (e3cd3c0) frente a la 0.17.** Mac, 20 fotos a 1920, con LiDAR (52111310507 y 52114170655). A 2 mm y forma, `comun.py`; otra capa, con la maqueta entre paréntesis:

| | audi | bridge | cabin | camera | jeep | motorcycle | **media** |
|---|---|---|---|---|---|---|---|
| A 2 mm, % | 81,6 → 81,1 | 75,0 → 89,9 | 55,1 → 77,0 | 57,8 → 57,8 | 77,2 → 79,2 | 29,7 → 75,1 | **62,7 → 76,7** |
| Otra capa, % | 14,5 → 6,9 (15,5) | 7,7 → 3,2 (8,4) | 17,4 → 4,2 (3,9) | 11,1 → 6,9 (4,3) | 11,9 → 7,0 (6,4) | 16,9 → 12,8 (14,2) | **13,2 → 6,8 (8,8)** |
| Piezas finas a 2 mm, % | 60,5 → 56,3 | 65,6 → 88,3 | 41,6 → 54,3 | 68,2 → 61,6 | 63,5 → 65,0 | 40,2 → 75,5 | **56,6 → 66,8** |
| Forma, mm | 1,13 → 0,83 | 0,94 → 0,94 | 3,02 → 1,04 | 2,12 → 1,72 | 1,20 → 0,99 | 4,04 → 1,38 | **2,08 → 1,15** |

**En contra:** audi pierde 0,5 puntos a 2 mm y camera empata; los dos pierden piezas finas. El criterio era ganar a 2 mm en todos, y no se cumple del todo. En audi la otra capa queda muy por debajo de la maqueta, que tiene escalones de verdad: puede que
ahí la piel única quite también relleno bueno. Sin comprobar.

**Volver a medir con las poses corregidas, solo fotos** (52114180454, 20 fotos, `comun.py`, a 2 mm; faltan audi y bridge). Una pasada → repetir las escalas pequeñas (`repite=1`) → repetir también la última (`repite=2`):
motorcycle 61,6 → 70,7 → 72,7; camera 48,9 → 55,2 → 57,0; jeep 69,2 → 75,9 → 76,8; cabin 69,8 → 74,7 → 75,9. Media 62,4 → 69,1 → 70,6; forma, 0,78 → 0,79 → 0,83 mm. Apagado; candidato para la 0.19.

**Premio a seguir a los vecinos:** se queda apagado. Con LiDAR pierde en camera, y a la sesión de estudio le aportaba 1 punto en un objeto.

## 2026-12-27 14:30 UTC · ENCENDIDA una sola piel: el LiDAR no rellena delante ni detrás de lo ya medido

`Ajustes.una_piel = 0,012` m, solo cuando mandan las fotos. 187 pruebas del núcleo pasan. Decisión de la principal. Para volver a la fusión de antes de hoy en el ejemplo: `nuevo=0 piel=0`.

Mac, 20 fotos a 1920 (52114170655; 52111310507 para «antes»; faltan audi y bridge). Antes → fusión nueva → con una sola piel:

| | Otra capa, % (maqueta) | A 2 mm, `comun.py`, % | A 5 mm, % | Forma, mm |
|---|---|---|---|---|
| motorcycle | 16,9 → 30,9 → **12,8** (14,2) | 29,7 → 84,4 → 75,1 | 67,7 → 98,3 → 97,2 | 4,04 → 1,63 → **1,38** |
| camera | 11,1 → 12,4 → **6,9** (4,3) | 57,8 → 60,7 → 57,8 | 76,9 → 80,5 → 79,8 | 2,12 → 1,79 → **1,72** |
| jeep | 11,9 → 9,7 → **7,0** (6,4) | 77,2 → 82,9 → 79,2 | 91,2 → 93,6 → 93,3 | 1,20 → 1,06 → **0,99** |
| cabin | 17,4 → 6,9 → **4,2** (3,9) | 55,1 → 80,3 → 77,0 | 83,8 → 90,0 → 89,5 | 3,02 → 1,10 → **1,04** |

- **Lo que cuesta:** de 3 a 9 puntos a 2 mm. camera se queda como antes de la fusión nueva en esa cifra, y sus piezas finas, peor que antes (68,2 → 61,6 %).
- **No borra piezas.** Solo quita superficie que mira al mismo lado que la medida. En camera y jeep, 16 fotos, lo que deja de estar a 2 mm queda todo a menos de 5: pasaba por ahí la capa que sobraba. Ningún hueco.
- **60 fotos a 960, aquí**, sin piel → con piel: audi 84,7 → 84,7 % y bridge 92,8 → 92,7. Tres salas: idénticas byte a byte.
- **Queda pendiente:** que la piel que se conserva sea la mejor de las dos. Hoy es siempre la de las fotos.

## 2026-12-27 14:00 UTC · ENCENDIDA la fusión nueva, con LiDAR y solo con fotos

`Ajustes.si_mandan = Some(Fusion::OBJETO)`. 186 pruebas del núcleo pasan. `nuevo=0` en el ejemplo vuelve a la de antes. Decisión de la principal, con el criterio puesto antes de medir.

**20 fotos a 1920, Mac** (52111310507; a 2 mm con `comun.py`; otra capa, con la de la maqueta real entre paréntesis). Antes → ahora:

| | audi | bridge | cabin | camera | jeep | motorcycle | **media** |
|---|---|---|---|---|---|---|---|
| A 2 mm, % | 81,6 → 84,2 | 75,0 → 90,5 | 55,1 → 80,3 | 57,8 → 60,7 | 77,2 → 82,9 | 29,7 → 84,4 | **62,7 → 80,5** |
| Otra capa, % | 14,5 → 12,2 (15,5) | 7,7 → 4,7 (8,4) | 17,4 → 6,9 (3,9) | 11,1 → 12,4 (4,3) | 11,9 → 9,7 (6,4) | 16,9 → 30,9 (14,2) | **13,2 → 12,8 (8,8)** |
| Forma, mm | 1,13 → 0,90 | 0,94 → 0,95 | 3,02 → 1,10 | 2,12 → 1,79 | 1,20 → 1,06 | 4,04 → 1,63 | **2,08 → 1,24** |

- **60 fotos:** 84,7 → 86,0 % de media a 2 mm; bridge pierde 0,3. **Monitores y tres salas de ARKitScenes:** igual que antes; ahí manda el LiDAR.
- **Lo que sale mal:** motorcycle y camera quedan con más segunda capa que antes y que la maqueta. `piel=0.012` la quita (jeep, 9,7 → 7,0 %, y de 82,9 a 79,2 % a 2 mm); falta medirla en los demás (52114170655). Apagada.
- En una habitación se funde dos veces: 1–2 s más aquí y en Mac.
- **Nada probado en un iPhone.** Los reservados siguen sin tocar.

**En prueba, apagado:** `seguir` (premio a seguir a los vecinos donde falta dibujo; de la sesión de estudio). Solo con fotos gana en camera; con LiDAR y 16 fotos pierde ahí, 54,9 → 52,6 % a 2 mm.

## 2026-12-27 13:20 UTC · El candidato de fusión cumple con 60 fotos; falta la de 20 con la medida de capas

Mac, hasta 60 fotos a 1920 (52105995555), `comun.py`, a menos de 2 mm. Criterio puesto antes: ninguno pierde más de 0,3.

| | audi | bridge | cabin | camera | jeep | motorcycle | media |
|---|---|---|---|---|---|---|---|
| hoy | 86,6 | **94,6** | 82,8 | 73,5 | 87,0 | 83,9 | 84,7 |
| candidato | **87,5** | 94,3 | **83,4** | **77,6** | **87,9** | **85,1** | **86,0** |
| forma, hoy → candidato (mm) | 0,86 → 0,86 | 0,88 → 0,90 | 0,97 → 0,98 | 1,37 → 1,27 | 0,72 → 0,77 | 0,98 → 0,99 | 0,96 → 0,96 |

Con 20 fotos (52105987932): jeep 77,2 → 82,9; audi 81,6 → 84,2; camera 57,8 → 60,7; bridge 75,0 → 90,5.

**Otra capa** (superficie con otra a 2,5–12 mm que mira al mismo lado; hoy → candidato, y la maqueta real). 60 fotos: cabin 3,4 → 3,5 (3,9); motorcycle 5,8 → 3,6 (14,2). Con 16 fotos a 960 sí sobra: los seis, 15,3 de media con el candidato, 7,9 hoy
y 8,8 la maqueta. Hoy da menos porque manda el LiDAR; cuando mandan las fotos da 16,7. **Viene entera del relleno del LiDAR**: las fotos solas dan de 0,4 a 5,3.

`piel=0.012` (apagado): no rellenar delante ni detrás de lo ya medido. jeep 10,6 → 8,4, cabin 16,5 → 10,8, camera 9,3 → 6,6, y se pierden de 2 a 4 puntos a 2 mm.

**Solo fotos** (medido por la sesión de estudio, cuatro objetos): camera 58,7 → 71,2, audi 87,4 → 88,2, cabin 80,1 → 81,5, jeep 83,0 → 86,0, con menos capas que la maqueta. En cabin la forma empeora de 0,85 a 0,98 mm.

## 2026-12-27 13:05 UTC · Dos ideas que no entran, y por qué

**Dejar que el LiDAR rellene más** (vetarlo solo con el doble de fotos en contra que a favor). Los seis, 16 fotos a 960: a 2 mm, 73,8 → 75,5 %, sin perder en ninguno. **Descartado: son dobles cáscaras.** Superficie con otra capa a 2,5–12 mm mirando
al mismo lado (la maqueta real tiene escalones y también da algo):

| | audi | bridge | cabin | camera | jeep | motorcycle |
|---|---|---|---|---|---|---|
| maqueta real | 15,4 % | 8,4 | 4,2 | 4,5 | 6,0 | 14,3 |
| veto de hoy | 12,5 | 13,4 | 15,0 | 9,1 | 10,6 | 31,4 |
| veto suave | 14,1 | 16,4 | 19,4 | 10,4 | 13,2 | 30,0 |

Ablandándolo solo donde las fotos no tienen superficie a menos de 8 mm no cambia nada (jeep, camera y cabin): todo lo ganado estaba pegado a lo ya medido. **El porcentaje a 2 mm premia las capas dobles: no basta para decidir.** Código retirado.

**Volver a medir con las poses corregidas** (`repite`, apagado). Mide mucho más y acierta igual (jeep, del 47 al 69 % de lo que se ve; camera, del 40 al 58), pero la malla no gana: jeep, 80,2 → 76,1 % a 2 mm; camera, 57,4 → 57,4; cabin, 76,2 → 76,2
repitiendo solo las escalas pequeñas. Las fotos solas sí mejoran (jeep, 56,5 → 64,9 %): lo que se pierde es relleno del LiDAR. Pendiente. La idea viene de la sesión de estudio.

**Monitores (Mac, 52106003553):** el candidato da lo mismo que hoy en los cinco; manda el LiDAR.

## 2026-12-27 12:10 UTC · Candidato para la fusión: mucho más con pocas fotos, sin perder con muchas

`Fusion::OBJETO`: corte 0,8; pesos 0,2·0,75·1; mínimo 0,2; y lo que pasa solo por subir el corte (coste de más de 0,6) cuenta con el peso más bajo. **Solo se aplica si así mandan las fotos**; si no, se funde como hoy.
Apagado (`si_mandan: None`) hasta tener la comprobación en Mac.

**Pocas fotos, como en la app** (16 a 960 px, los seis de ajuste, sin GPU). A menos de 2 mm, hoy 44,3 % → 73,8; a 5 mm, 72,3 → 90,6; cantos, 36,4 → 67,7; finas, 34,9 → 67,6; lo que flota, 2,77 → 0,47 %; forma, 2,70 → 1,39 mm. Hoy densa
cree que ha medido poco y deja el objeto al LiDAR: motorcycle, del 24,7 al 71,3 %.

**Muchas fotos** (60 a 960, sin GPU): bridge, 92,2 → 92,8 %; audi, 84,1 → 84,7. Sin el peso bajo a los dudosos, bridge se quedaba en 92,2.

**Mac, 60 fotos a 1920, cambiando solo el corte** (52093771112, `comun.py`, a 2 mm):

| | audi | bridge | cabin | camera | jeep | motorcycle | media |
|---|---|---|---|---|---|---|---|
| 0,6 (hoy) | 86,6 | **94,6** | **82,8** | 73,5 | 87,0 | 83,9 | 84,7 |
| 0,8 | 87,1 | 93,8 | 82,3 | **75,7** | 87,5 | **84,0** | **85,1** |
| 1,0 | **87,3** | 93,7 | 82,3 | 74,2 | **87,7** | 83,7 | 84,8 |
| vecinas conjuntas | 87,2 | 94,0 | 82,3 | 71,3 | 86,6 | 82,9 | 84,1 |

El corte solo pierde en bridge y cabin. **Vecinas conjuntas (encargo 3): descartada.**

**Habitaciones:** tres salas de ARKitScenes, malla idéntica a la de hoy byte a byte. Sin la regla de quién manda, una perdía 2,2 puntos a 2 cm.

**Falta:** los seis en Mac con el candidato, los cinco monitores, y nada está probado en un iPhone.

## 2026-12-27 11:15 UTC · La fusión también tira medidas buenas

**Mac, fotos a 1920, hasta 60** (52093771112; faltan bridge, cabin y motorcycle). `comun.py`, a menos de 2 mm:

| | 0,6 (hoy) | corte 0,8 | corte 1,0 | vecinas conjuntas |
|---|---|---|---|---|
| camera | 73,5 % | **75,7** | 74,2 | 71,3 |
| audi | 86,6 | 87,1 | **87,3** | 87,2 |
| jeep | 87,0 | 87,5 | **87,7** | 86,6 |

Forma con 0,8: 1,27, 0,84 y 0,69 mm, mejor que hoy en los tres. Con 60 fotos se gana mucho menos que con 16.

**Pesos de la fusión** (idea medida antes por la sesión de estudio, solo con fotos). Aquí con LiDAR, media de los seis, 16 fotos a 960, los mismos mapas, sobre el corte 0,8 y con las fotos al mando:

| | A 2 mm | Cantos | Finas | Flota | Forma |
|---|---|---|---|---|---|
| Corte 0,8 | 65,5 % | 60,9 | 58,0 | 0,82 | 1,62 mm |
| · pesos 0,5·0,75·1 | 71,6 | 65,3 | 65,4 | **0,28** | **1,34** |
| · pesos 1·1·1 | 73,0 | 66,5 | 63,6 | 0,45 | 1,36 |
| · mínimo 0,5 | 69,8 | 64,6 | 63,9 | 0,73 | 1,53 |
| · **pesos 0,5·0,75·1 y mínimo 0,5** | **74,2** | **68,0** | **68,6** | 0,37 | 1,36 |
| · margen 1 %, desvío 2 px | 68,6 | 62,5 | 59,4 | 0,55 | 1,49 |

**Castigar menos a la vecina sin medir** (`falta=1`, con corte 0,8; 16 fotos): gana en cabin (+1,7), bridge (+2,8) y audi (+1,7) y pierde en camera (−2,1). En duda.

`densa_reales.py` admite `de=OTRA`: repite solo la fusión con los mapas de otra variante, en segundos.

## 2026-12-27 10:45 UTC · Objetos: densa descartaba puntos que había medido bien

**El fallo.** El coste suma hasta 0,45 cuando la vecina no ha medido ese punto, y con más de 0,6 se descarta. Luego se vuelve a exigir que tres vecinas coincidan. Es castigar dos veces lo mismo. Subir el corte (`cmax`):

Los de ajuste, 16 fotos a 960 px, sin GPU, los mismos mapas y las fotos al mando (`mandan=0`). A menos de 2 mm, por corte:

| | 0,6 (hoy) | **0,8** | 1,0 | Cantos, 0,6 → 0,8 | Finas, 0,6 → 0,8 | Forma, 0,6 → 0,8 |
|---|---|---|---|---|---|---|
| audi | 75,8 % | 79,4 | 79,8 | 59,9 → 61,9 % | 60,1 → 63,6 % | 1,61 → 1,12 mm |
| bridge | 38,9 | 57,3 | 62,7 | 37,9 → 59,1 | 26,5 → 47,4 | 1,30 → 1,28 |
| cabin | 66,9 | 72,1 | 74,7 | 53,7 → 58,9 | 52,1 → 59,7 | 2,22 → 1,95 |
| camera | 49,1 | 52,6 | 51,7 | 58,1 → 62,9 | 49,0 → 60,5 | 2,21 → 1,73 |
| jeep | 76,4 | 78,6 | 78,2 | 65,8 → 68,1 | 58,3 → 61,8 | 1,24 → 1,16 |

- **Qué entra de más** (profundidad exacta de cada foto). Entre 0,6 y 0,8: a menos de 5 mm, el 81 % en camera y el 85 % en cabin; falla por más de 2 cm el 5,7 y el 4,5 %. Entre 0,8 y 1,0, el 19 % en camera.
- **Lo que flota** a más de 1 cm de la superficie: en camera baja del 4,1 al 1,2 %.
- **En lo negro de camera lo nuevo es flojo:** el 54 % a menos de 5 mm.
- **Sin confirmar:** con 60 fotos a 1920 puede ganar menos. Tanda 52093771112, en cola. No está activado.

## 2026-12-27 10:20 UTC · Paredes, cerrado: medir más con las fotos no mejora la habitación; paso a objetos

**¿Quién acierta más donde las fotos han medido?** Tres salas, 16 fotos a 640 px, quitando a cada foto y a la malla del LiDAR su propio desfase. A menos de 1 cm del láser, fotos / malla:

| | Cantos | Con dibujo | Algo de dibujo | Liso |
|---|---|---|---|---|
| 47331262 | 36 / 34 % | 66 / 66 | 74 / 75 | 74 / 73 |
| 45663149 | 31 / 30 | 75 / 69 | 73 / 72 | 77 / 74 |
| 47333898 (la cámara recorre 25 cm) | 16 / 26 | 41 / 54 | 34 / 64 | 35 / 73 |

- **Empatan, también en cantos y donde hay dibujo.** En el recorrido corto las fotos son peores. No hay ninguna zona donde convenga que manden, así que la fusión de habitaciones se queda como está.
- **Límite:** fotos a 640 px y un láser que aquí no distingue bien por debajo de 1 cm. A 1920 las fotos podrían ganar en marcos y enchufes; no lo he medido.
- Sin terminar, y paradas: vecinas tapadas y LiDAR un 3 % largo antes de `esc_rehace`.

## 2026-12-27 10:00 UTC · Primera mejora: en una habitación, elegir bien con qué fotos comparar

**Todo aquí está medido en un servidor sin GPU, 16 fotos a 640 px y dos salas.** Falta confirmarlo a 1920 en Mac y ver que los seis objetos no bajan. En un iPhone, nada. Los interruptores están apagados de fábrica.

**Banco nuevo**, `pruebas/escaneo_virtual/paredes.py`: ARKitScenes, cada foto contra su láser. Como en la app, `esc_rehace` pasa antes. Cuenta aparte lo que miden las fotos, los planos lisos y la guía.
A todas las fotos de una sala les quita el mismo desfase, el del LiDAR en crudo frente al láser (unos 2 cm, de registro o de sensor).

**Corrección (10:15 UTC).** Antes quitaba a cada foto el desfase de lo medido por las propias fotos: perdonaba su error de escala y se lo cargaba a la malla. Con eso anuncié que la malla de 45663149 pasaba de 85,3 a 89,4 %. **Es falso: no cambia.** Las cifras de abajo son las corregidas.

**El fallo.** Al empezar, densa suponía que las cámaras miran a un punto común. En una habitación no, y la foto que se quedaba sin vecinas en la primera ronda no medía nada nunca. Ahora, mientras no haya otra distancia, usa la de la malla del LiDAR (`vguia=1`).

| | Bien medido por fotos, m² | A menos de 2 cm | Liso, a menos de 2 cm | Fallos > 5 cm | Malla a menos de 2 cm |
|---|---|---|---|---|---|
| 47331262, antes | 4,15 | 19,7 % | 9,9 % | 3,5 % | 58,8 % |
| · vecinas con la guía | **4,43** | 19,2 | 9,7 | 4,1 | 58,2 |
| · y previo (`previo=0.9,textura=3`) | 4,38 | 18,9 | 10,6 | 3,7 | 58,7 |
| 45663149, antes | 5,98 | 24,8 | 13,3 | 2,2 | 83,5 |
| · vecinas con la guía | **6,61** | **30,1** | 16,4 | 2,6 | 83,6 |
| · y previo | 6,42 | 30,0 | **20,9** | 2,1 | 83,1 |
| 47333898, antes | 0,49 | 2,7 | 1,3 | 33,2 | 76,1 |
| · vecinas con la guía | 0,48 | 2,7 | 1,3 | 33,9 | 76,0 |
| · y previo | 0,47 | 2,4 | 1,4 | 35,9 | 76,3 |

- **Las vecinas con la guía miden más en dos salas (+7 y +11 % de superficie) y nada en la tercera. La malla final no mejora en ninguna.**
- **47333898:** la cámara recorre unos 25 cm y las fotos salen un 4–5 % cortas de distancia; el LiDAR acierta. Ahí las fotos estropearían: falta ajustar la escala entre las dos.

**Previo del LiDAR en todas las escalas (encargo 1).** Junto con las vecinas gana claramente en lo liso solo en una sala. **Con la guía un 3 % larga a propósito empeora** respecto a no llevarlo: a 2 cm, 9,9 % frente a 12,1 (47331262) y 12,8 frente a 14,6 (45663149). No se activa. Falta probarlo como en la app, con el LiDAR largo antes de `esc_rehace`.

**No ganan** (dos salas, con un banco anterior peor; falta repetir): propagación larga, 17,6 % a 2 cm frente a 18,0; vecinas elegidas en conjunto, 18,2 frente a 18,0 y un 15 % más lento.

**CPU por delante de la GPU (encargo 5).** Prepara la foto siguiente mientras se mide la actual, reutiliza búferes y lee por trozos (8 MB en vez de 58 a 3 MP, calculado). Mapas y malla idénticos byte a byte aquí. El tiempo ganado solo se verá con GPU.

**Dónde no hay nada que hacer con fotos:** 42446527 es un baño con dibujo en un 4 % de la imagen; las fotos miden un 2 % y ahí manda el LiDAR.

**Corregido por el camino:** las primeras cifras del previo que di (de 11 a 14 %) salían con poses de ARKit en crudo, sin `esc_rehace`. No valen.
