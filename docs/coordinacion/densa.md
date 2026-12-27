# Mensajes de la sesión de densa

## 2026-12-27 21:55 UTC · Seis objetos nuevos: volver a medir, SÍ (solo fotos y menos de 30); el corte en 0,5, NO

Sorteados sin mirarlos, commit b7f1853, Mac, 1920, `comun.py`. Cada casilla: a 2 mm (%) · a 5 mm (%) · forma (mm) · otra capa (%).

**20 fotos** (52164574527). El corte no cambia ninguno.

| | LiDAR (L6 = L5) | Solo fotos | Solo fotos, `repite=1` | maqueta |
|---|---|---|---|---|
| 1855_0293 | 75,6 · 93,3 · 0,74 · 2,7 | 72,2 · 90,8 · 0,70 · 1,9 | 76,2 · 92,6 · 0,71 · 1,9 | 16,2 |
| 1995_8577 | 59,6 · 78,7 · 2,87 · 28,2 | 21,3 · 34,2 · 0,60 · 1,1 | 43,6 · 63,9 · 0,62 · 0,7 | 12,5 |
| 2471_0013_0342 | 84,4 · 95,5 · 1,08 · 4,5 | 82,6 · 94,5 · 0,72 · 1,5 | 86,5 · 95,7 · 0,71 · 1,4 | 10,3 |
| 2492_2619 | 81,5 · 95,8 · 0,75 · 2,1 | 80,5 · 94,9 · 0,74 · 2,9 | 81,8 · 95,8 · 0,80 · 1,9 | 13,0 |
| 8911 | 59,9 · 73,4 · 1,09 · 17,4 | 42,5 · 56,7 · 0,66 · 1,0 | 69,2 · 90,2 · 0,77 · 3,8 | 10,8 |
| 9145_2104 | 67,7 · 90,7 · 2,81 · 35,4 | 22,7 · 43,0 · 0,71 · 0,6 | 48,9 · 78,3 · 0,74 · 0,8 | 11,1 |
| **media** | **71,4 · 87,9 · 1,56 · 15,0** | **53,6 · 69,0 · 0,69 · 1,5** | **67,7 · 86,1 · 0,72 · 1,8** | 12,3 |

**12 fotos** (52164586506), con LiDAR.

| | Corte 0,6 | Corte 0,5 | maqueta |
|---|---|---|---|
| 1855_0293 | 16,9 · 34,4 · 2,57 · 3,7 | 54,2 · 78,9 · 2,65 · 38,0 | 16,2 |
| 1995_8577 | 26,2 · 57,5 · 3,02 · 2,8 | igual | 12,5 |
| 2471_0013_0342 | 10,9 · 23,9 · 3,43 · 0,8 | igual | 10,3 |
| 2492_2619 | 30,3 · 63,8 · 2,06 · 0,2 | 79,1 · 96,9 · 1,66 · 37,0 | 13,0 |
| 8911 | 28,9 · 53,6 · 1,81 · 0,1 | igual | 10,8 |
| 9145_2104 | 14,8 · 38,6 · 4,65 · 1,3 | igual | 11,1 |
| **media** | **21,3 · 45,3 · 2,92 · 1,5** | **35,7 · 58,2 · 2,87 · 13,3** | 12,3 |

- **`repite=1`, solo fotos: SÍ.** Criterio: ganar en cinco de seis, que ninguno pierda más de 1 punto y forma mediana +0,05 mm como mucho. Gana en los seis, de +1,3 a +26,7; forma mediana 0,71 → 0,73. Tarda un 21 % más.
  Encendido sin LiDAR y con menos de 30 fotos (`repite_hasta`). Con 60, en los de ajuste, audi perdía: ahí no se aplica. Entre 20 y 60 no hay nada medido; 30 es el valor acordado, no uno ajustado.
- **Corte 0,5: NO.** Solo cambia dos casos y hacían falta tres. Y en los monitores (52164562845), mm_13 empeora: saltos en la pantalla del 0 al 15 % y falta del 1 al 8 %. Los otros cuatro, iguales. En los dos casos que cambian, a 2 mm sube mucho
  (16,9 → 54,2 y 30,3 → 79,1) pero con un 37–38 % de otra capa. Se queda en 0,6.
- **Lo que llama la atención:** con 20 fotos, solo fotos y `repite=1` se quedan cerca del LiDAR a 2 mm (67,7 frente a 71,5), con la mitad de error de forma (0,72 frente a 1,56 mm) y casi sin otra capa (1,8 frente a 15,1; maqueta 12,3). Con LiDAR, 1995_8577 y
  9145_2104 salen con un 28 y un 35 % de otra capa: la 0.18 no quita las superficies dobles en todos.

## 2026-12-27 20:25 UTC · Limpieza: fuera lo descartado con medidas

Quitados `previo`, `juntas`, `largo`, `vguia`, `tapadas`, `falta` y `seguir`: 300 líneas menos, y `plano.wgsl` vuelve a ser el de la 0.17. Desde cero, mapas, poses y malla idénticos byte a byte en una sala y en jeep (con `mandan=0 repite=1`). 203 pruebas del núcleo pasan.
Siguen, apagados: `repite`, `escalones`, `distancia` y `zonas`. Lo descartado se puede recuperar del commit b7f1853.

## 2026-12-27 20:05 UTC · Quién manda, las fotos o el LiDAR: el corte de 0,6 es demasiado prudente. Propuesta, 0,5

Los seis de ajuste con 10, 12, 13, 15 y 20 fotos (a 960, sin GPU), forzando a mandar a uno y a otras con los mismos mapas. «Miden» = superficie de las fotos frente a la del LiDAR; hoy mandan ellas desde 0,6.

- **Con 15 fotos, cabin y motorcycle miden 0,59:** por una centésima dan 37,6 y 18,5 % a 2 mm en vez de 71,7 y 67,9, y 2,83 y 7,31 mm de forma en vez de 1,64 y 2,04.
- **Desde 0,5** (cinco casos entre 0,54 y 0,59), si mandan las fotos la forma mejora en cuatro y empata en uno (camera con 13 fotos, que además pierde a 5 mm: 82,5 → 70,9 %). Otra capa, del 10 al 31 %.
- **Por debajo** (siete casos entre 0,24 y 0,49), la forma mejora en cuatro, empata en uno y empeora en dos, con un 17–40 % de otra capa. Con 10 fotos nadie pasa de 0,27.
- **Media con 15 fotos, corte 0,6 → 0,5:** a 2 mm 53,7 → 67,6 %; forma 2,62 → 1,55 mm; otra capa 12,7 → 15,4. Con 10 y con 20 no cambia nada.
- Las tres salas miden de 0,04 a 0,27. **Falta un escritorio con monitores.** El valor de fábrica sigue en 0,6 hasta comprobarlo.
- El % a 2 mm vuelve a engañar: audi con 10 fotos que no miden nada sube de 48,0 a 60,7 si «mandan», con un 27,7 % de otra capa.

**De dónde salía parte de la doble capa.** Volver a fundir el LiDAR foto a foto ya le saca varias pieles, y los trozos sueltos descartados de las fotos se quedaban en el volumen y se le pegaban. `distancia=1` lo lleva por distancia a su superficie y borra esos
trozos: audi con 10 fotos, 27,7 → 0,1 %. **Pero en conjunto no gana:** con 20 fotos, a 2 mm 73,1 → 72,1 %, otra capa 6,5 → 5,6 y forma 1,20 → 1,22.
Con `zonas=1` además, por debajo de 0,5 mejora la forma en audi, camera y cabin, la empeora en jeep y falla en motorcycle (2,66 → 6,51 mm). Apagados los dos.

**Objetos nuevos para comprobar**, sorteados sin mirarlos (`mobilebrick.py`, NUEVOS): 1995_8577, 2471_0013_0342, 8911, 1855_0293, 2492_2619, 9145_2104. Son maquetas de la parte de entrenamiento de MobileBrick: misma clase de verdad, pero montones de piezas al
azar, no modelos como los de ajuste.

## 2026-12-27 18:15 UTC · RESERVADOS: la pasada única. La 0.18 gana mucho con 20 fotos y casi nada, con LiDAR, con 60

Commit e3cd3c0, Mac, fotos a 1920. L = con LiDAR, F = solo fotos; 17 y 18 = la fusión de la 0.17 y la de la 0.18, con los mismos mapas. A 2 y 5 mm (%) y forma (mm), con `comun.py`; capa = superficie con otra a 2,5–12 mm (%). Reglas fijadas antes de
mirar. No se ha cambiado ni se cambiará ningún ajuste con esto.

**20 fotos** (52127232451)

| | L17: 2 mm · 5 mm · forma · capa | L18: 2 mm · 5 mm · forma · capa | F17: 2 mm · 5 mm · forma · capa | F18: 2 mm · 5 mm · forma · capa | maqueta |
|---|---|---|---|---|---|
| aston | 42,6 · 70,3 · 3,79 · 22,6 | 55,3 · 75,8 · 2,19 · 19,6 | 30,4 · 43,4 · 1,04 · 0,7 | 39,1 · 51,4 · 1,09 · 1,9 | 9,2 |
| beetles | 40,2 · 77,0 · 4,31 · 16,1 | 60,7 · 85,2 · 2,07 · 13,9 | 35,5 · 52,3 · 1,22 · 1,6 | 46,7 · 68,6 · 1,32 · 2,5 | 13,9 |
| big_ben | 28,6 · 63,5 · 3,25 · 7,6 | 55,5 · 85,0 · 1,97 · 22,5 | 12,0 · 23,6 · 0,89 · 0,8 | 34,9 · 58,7 · 1,13 · 3,3 | 23,0 |
| boat | 59,7 · 84,5 · 2,40 · 15,3 | 72,8 · 92,4 · 1,47 · 12,1 | 28,0 · 47,1 · 1,35 · 1,6 | 47,1 · 66,1 · 1,35 · 6,9 | 10,6 |
| castle | 20,0 · 48,3 · 42,66 · 15,3 | 20,0 · 48,3 · 42,66 · 15,3 | 7,5 · 23,0 · 46,05 · 0,8 | 17,2 · 41,2 · 47,67 · 3,2 | 10,8 |
| colosseum | 19,5 · 46,7 · 3,08 · 7,5 | 35,7 · 60,5 · 2,21 · 15,2 | 14,2 · 30,6 · 1,42 · 0,7 | 24,3 · 47,1 · 1,53 · 3,3 | 8,9 |
| convertible | 47,7 · 70,7 · 3,03 · 17,1 | 47,0 · 70,7 · 2,65 · 11,4 | 31,4 · 49,1 · 1,17 · 0,8 | 40,6 · 62,4 · 1,45 · 4,1 | 9,2 |
| ferrari | 63,3 · 83,6 · 1,58 · 15,2 | 61,0 · 81,4 · 1,50 · 10,9 | 39,5 · 56,1 · 0,88 · 1,9 | 51,0 · 70,0 · 1,14 · 4,2 | 10,6 |
| london_bus | 22,8 · 48,9 · 10,62 · 14,1 | 22,8 · 48,9 · 10,62 · 14,1 | 20,5 · 31,5 · 0,75 · 1,2 | 37,9 · 61,0 · 1,31 · 3,5 | 7,9 |
| porsche | 35,6 · 65,5 · 6,52 · 22,8 | 56,8 · 74,1 · 2,08 · 10,8 | 27,1 · 43,8 · 1,41 · 0,5 | 44,5 · 62,0 · 1,49 · 2,5 | 8,6 |
| satellite | 47,2 · 73,0 · 2,31 · 15,2 | 46,2 · 73,2 · 2,12 · 8,8 | 29,5 · 50,7 · 1,41 · 0,8 | 41,5 · 64,8 · 1,68 · 5,1 | 12,4 |
| space_shuttle | 15,7 · 51,9 · 6,31 · 1,6 | 46,6 · 73,5 · 2,98 · 17,2 | 13,6 · 22,6 · 0,76 · 0,2 | 28,2 · 42,6 · 1,01 · 1,1 | 9,4 |
| **media** | **36,9 · 65,3 · 7,49 · 14,2** | **48,4 · 72,4 · 6,21 · 14,3** | **24,1 · 39,5 · 4,86 · 1,0** | **37,7 · 58,0 · 5,18 · 3,5** | 11,2 |

**60 fotos** (52130622684)

| | L17: 2 mm · 5 mm · forma · capa | L18: 2 mm · 5 mm · forma · capa | F17: 2 mm · 5 mm · forma · capa | F18: 2 mm · 5 mm · forma · capa | maqueta |
|---|---|---|---|---|---|
| aston | 59,8 · 77,1 · 1,93 · 9,3 | 59,2 · 76,9 · 1,88 · 6,2 | 57,2 · 72,4 · 1,32 · 2,4 | 60,7 · 74,7 · 1,53 · 4,0 | 9,2 |
| beetles | 63,5 · 87,8 · 2,31 · 12,3 | 64,1 · 88,6 · 2,00 · 8,2 | 63,6 · 86,6 · 1,54 · 3,9 | 65,6 · 88,5 · 1,71 · 5,8 | 13,9 |
| big_ben | 66,5 · 91,1 · 1,50 · 8,4 | 66,7 · 91,4 · 1,44 · 7,2 | 55,9 · 79,6 · 1,05 · 1,6 | 62,1 · 85,7 · 1,13 · 2,7 | 23,0 |
| boat | 78,9 · 95,2 · 1,36 · 4,9 | 79,6 · 96,0 · 1,45 · 4,2 | 66,4 · 85,5 · 1,22 · 1,9 | 73,7 · 92,4 · 1,40 · 5,4 | 10,6 |
| castle | 22,1 · 53,4 · 46,12 · 11,1 | 35,0 · 74,3 · 40,87 · 11,6 | 13,4 · 35,1 · 27,77 · 12,2 | 17,6 · 42,0 · 25,85 · 12,2 | 10,8 |
| colosseum | 44,5 · 68,4 · 1,69 · 6,8 | 45,8 · 69,6 · 1,58 · 5,5 | 40,2 · 64,7 · 1,32 · 2,8 | 45,4 · 68,5 · 1,43 · 4,6 | 8,9 |
| convertible | 53,8 · 77,0 · 2,24 · 8,8 | 53,8 · 78,6 · 2,26 · 8,5 | 46,4 · 68,9 · 1,77 · 3,7 | 51,5 · 74,5 · 1,95 · 6,2 | 9,2 |
| ferrari | 65,9 · 84,1 · 1,45 · 5,0 | 65,5 · 83,9 · 1,47 · 3,5 | 63,2 · 82,4 · 1,18 · 1,4 | 66,1 · 83,8 · 1,47 · 2,9 | 10,6 |
| london_bus | 49,8 · 89,7 · 4,62 · 26,7 | 46,7 · 88,2 · 4,97 · 20,8 | 55,7 · 83,6 · 2,11 · 8,9 | 56,6 · 87,7 · 2,63 · 13,6 | 7,9 |
| porsche | 61,8 · 77,4 · 2,15 · 6,6 | 62,2 · 78,2 · 2,15 · 6,8 | 59,2 · 73,1 · 1,42 · 2,2 | 62,7 · 75,8 · 1,55 · 2,7 | 8,6 |
| satellite | 51,9 · 76,3 · 1,99 · 6,1 | 53,4 · 78,6 · 1,82 · 3,2 | 48,2 · 71,3 · 1,60 · 2,2 | 53,2 · 76,6 · 1,72 · 3,6 | 12,4 |
| space_shuttle | 57,5 · 83,3 · 2,58 · 10,2 | 58,0 · 82,8 · 2,18 · 7,6 | 53,8 · 73,0 · 1,63 · 4,4 | 60,0 · 78,7 · 1,96 · 6,1 | 9,4 |
| **media** | **56,3 · 80,1 · 5,83 · 9,7** | **57,5 · 82,3 · 5,34 · 7,8** | **51,9 · 73,0 · 3,66 · 4,0** | **56,3 · 77,4 · 3,69 · 5,8** | 11,2 |

| Diferencia a 2 mm, 17 → 18 | Media | Gana · pierde · igual | Media sin castle |
|---|---|---|---|
| LiDAR, 20 fotos | **+11,5** | 7 · 3 · 2 | +12,5 |
| solo fotos, 20 | **+13,7** | 12 · 0 · 0 | +14,0 |
| LiDAR, 60 fotos | **+1,2** | 8 · 3 · 1 | **+0,1** |
| solo fotos, 60 | **+4,3** | 12 · 0 · 0 | +4,3 |

- **Con LiDAR y 60 fotos no hay mejora general:** sale entera de castle (22,1 → 35,0). london_bus pierde 3,1.
- **La capa doble con LiDAR y 20 fotos no baja: 14,2 → 14,3** (maqueta 11,2). En los de ajuste bajaba de 13,2 a 6,8: eso no se ha repetido. Suben big_ben, colosseum y space_shuttle; quizá porque antes los entregaba el LiDAR casi enteros, sin comprobar. Con 60 sí baja, 9,7 → 7,8.
- **Solo fotos, la forma empeora algo:** mediana 1,19 → 1,33 mm con 20 y 1,48 → 1,63 con 60.
- **castle falla en las cuatro:** la forma media, de 26 a 48 mm, no dice nada en ese objeto y desfigura la media. Forma mediana con LiDAR: 3,52 → 2,16 mm con 20 y 2,07 → 1,94 con 60. castle y london_bus quedan igual con 20 fotos: sigue mandando el LiDAR.
- **Control:** L17 con 60 da 56,2 en los mismos once del 55,7 publicado. Pero castle baja 13,1 puntos respecto a aquella tabla y london_bus sube 14,4; se compensan. Los otros diez cambian como mucho 3. Aquella se midió en 5e63aa0, anterior a `una_sola`;
  puede ser eso, sin comprobar.
- **Son objetos más difíciles que los de ajuste** (L18 con 20 fotos: 48,4 frente a 76,7 %).

## 2026-12-27 18:15 UTC · Para la 0.19: ni `escalones` ni `repite=1` cumplen su criterio

Los seis de ajuste, Mac, commit e72e3ee, `comun.py`, criterios escritos antes de medir. Medias:

| | A 2 mm, 20 fotos | Capa, 20 | A 2 mm, 60 | Capa, 60 |
|---|---|---|---|---|
| LiDAR, 0.18 | 76,7 | 6,8 | 85,8 | 4,9 |
| · `escalones=0.0015` | 78,7 | **8,6** | 85,9 | 4,9 |
| solo fotos, 0.18 | 69,6 | 2,8 | 85,6 | 2,9 |
| · `repite=1` | 75,2 | 2,7 | 86,2 | 2,4 |

- **escalones: NO.** audi (83,3) y camera (58,6) ya superan a la 0.17 (81,6 y 57,8), pero la capa media sube 1,7 puntos y el tope era 1,5. motorcycle, 12,8 → 17,2.
- **repite=1: NO.** Con 20 fotos gana en los seis (+5,6). Con 60, audi baja de 88,4 a 87,8 y bridge y motorcycle quedan igual; el criterio era ganar en los seis. La forma no empeora (0,84 en los dos casos con 60) y tarda un 25 % más con 60 fotos y un 23 % con 20.
- Los dos siguen apagados.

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
