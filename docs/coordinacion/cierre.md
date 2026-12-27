# Cierre en directo: que al volver no salga una segunda capa

## 2026-12-27 · La escala: no aplicarla por debajo del 2 %

**Aplicarla desde 0,5 %, como en 8faaaa4 y cc2a153, empeora las habitaciones.** Entrenamiento tenía razón. Con 2 % no se aplica en ninguna de las nuestras, y por encima corrige de verdad.

`pruebas/cierre_escala.py`: malla y poses del cierre contra las fotos del láser de ARKitScenes, superficie a menos de 1 / 2 cm. Los seis primeros vídeos con láser de los que ya tenía (en 42897599 sale 1,008 y no se ha juzgado).
«Puesto»: el láser corrido como en `pose_o_sensor.py`. **Ese juez favorece la escala 1**, porque la colocación sale de comparar con el LiDAR sin escalar. «Libre»: cada foto del láser se encaja sola con cada malla; no favorece a ninguna, pero apenas distingue.

| Vídeo | Escala deducida | Puesto, sin escala | Puesto, con ella | Libre, sin escala | Libre, con ella |
|---|---|---|---|---|---|
| 45663149 | 0,995 | **69,5** / 93,0 % | 57,3 / 90,1 | **81,2** / 95,4 | 79,8 / 94,6 |
| 47332911 | 1,007 | **84,3** / 95,8 | 69,4 / 95,5 | 92,7 / 98,2 | **93,4** / 98,3 |
| 41069021 | 0,996 | 57,5 / 86,6 | **60,8** / 87,8 | **86,9** / 95,5 | 86,5 / 95,3 |
| 47895364 | 0,997 | **91,4** / 98,9 | 88,2 / 98,7 | **95,5** / 99,2 | 95,0 / 99,1 |
| 45261133 | 0,994 | **83,7** / 97,8 | 61,1 / 92,8 | **90,1** / 98,3 | 85,9 / 97,2 |
| 47895350 | 0,997 | 71,8 / 90,8 | **72,8** / 90,8 | **89,7** / 97,1 | 89,1 / 97,0 |
| **Media** | | **76,4** / 93,8 | 68,3 / 92,6 | **89,4** / 97,3 | 88,3 / 96,9 |
| Media, solo si pasa del 2 % | | | **76,4** / 93,8 | | **89,4** / 97,3 |

**Ese juez es circular** (lo vio precisión): el 1,46 % sale de comparar con el LiDAR sin escalar. «Libre» tampoco es del todo neutral, porque usa la misma cifra para la focal. Lo que sigue no depende de dónde esté el láser, y dice lo mismo
(`pruebas/cierre_mitades.py`):

*¿Se repite?* La escala con cada mitad del recorrido, 11 habitaciones (el ajuste es común, así que las mitades no son del todo independientes):

| | 45663149 | 47332911 | 41069021 | 41254402 | 41254262 | 47430471 | 47334368 | 47895364 | 45261133 | 47895350 | 42897599 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Todo | 0,995 | 1,007 | 0,996 | 1,004 | 1,007 | 1,006 | 0,999 | 0,997 | 0,994 | 0,997 | 1,008 |
| 1.ª mitad | 0,999 | 1,007 | 1,003 | 0,995 | 1,005 | 1,004 | 1,002 | 0,994 | 1,002 | 0,993 | 1,006 |
| 2.ª mitad | 0,990 | 1,011 | 0,983 | 1,012 | 1,011 | 1,009 | 0,998 | 1,005 | 0,990 | 1,005 | 1,009 |

Se separan un 0,9 % de media y hasta un 2,0 %; solo en 5 de 11 coinciden a menos de 0,7 %. **Lo que sale aquí es ruido.** Con el LiDAR alargado un 3 % (exacta, 0,971): 0,971 y 0,958, 0,981 y 0,980, 0,978 y 0,957. Se ve en las dos mitades.

*Error del LiDAR por metro dentro de cada foto del láser* (0 = escala buena):

| | 45663149 | 47332911 | 41069021 | 45261133 | 47895364 | 42897599 | 47895350 | media sin signo |
|---|---|---|---|---|---|---|---|---|
| Sin tocar | +0,25 % | +0,22 | +0,53 | −0,29 | −0,26 | +0,35 | −0,01 | **0,27 %** |
| Con la escala deducida | −0,19 | +0,79 | +0,19 | −0,84 | −0,51 | +1,07 | −0,26 | 0,55 % |

El LiDAR de ese iPad ya mide bien; mi escala dobla el error y solo acerca la pendiente a 0 en dos de siete.

**¿Y por encima del 2 %?** En estas habitaciones no hay ningún caso real: el LiDAR de ese iPad mide bien. Alargándolo un 3 % a propósito en tres (45663149, 47332911, 41069021), aplicarla sube de 11,9 / 26,9 a **63,8 / 91,9 %** («puesto») y de 83,4 / 94,3 a
**87,4 / 96,1 %** («libre»).

**LiDAR real de iPhone con forma exacta**, los objetos de ajuste de MobileBrick (poses de sus autores con deriva añadida, de 3 y de 25 mm):

| | bridge | cabin | jeep | camera | audi | motorcycle |
|---|---|---|---|---|---|---|
| Exacta (mediana, confianza alta) | 0,963 | 0,979 | 0,993 | 1,000 | 1,003 | 0,971 |
| Deducida, 3 mm | 0,973 | 0,986 | 0,996 | 0,998 | 1,006 | 0,992 |
| Deducida, 25 mm | – | 0,981 | 1,000 | 1,009 | 1,010 | 0,982 |

- Se equivoca en un 1 % o menos, salvo en motorcycle: se queda corta un 1–2 % y no llegaría al umbral. En ninguno pasa del 2 % sin que el LiDAR mida de más de verdad. Por eso el umbral del 2 %: deja escapar algún
  caso, pero no estropea ninguno de los medidos. Son seis objetos, no habitaciones, y a este modo el cierre no se aplica en la app.
- **Además, cada mitad del recorrido debe pasar del 1 % hacia el mismo lado** (`escala_de`; para la 0.19). En cuatro habitaciones: tal cual, 0,996, 1,004, 0,995 y 1,007, sin aplicar; con el LiDAR alargado un 3 %, 0,969, 0,974, 0,966 y
  0,977 (exacta, 0,971), las cuatro aplicadas. Con menos de diez tramos de 40 cm en cada mitad no se aplica. `vista` da siempre la deducida.
- **No probado:** una habitación real con un iPhone cuyo LiDAR mida de más. Ahí se decide de verdad.

## 2026-12-27 · `esc_cierre_*` (`core/src/cierre.rs`, `core/include/cierre.h`)

**Para qué.** Con ARKit, al moverse mucho y volver a una zona, la posición ha derivado unos centímetros y lo nuevo se funde al lado de lo viejo. `esc_rehace` lo arregla al terminar; esto, mientras se escanea.
Sustituye a `esc_refiner_integrate` en espacios. **Nada está probado en un iPhone:** todo son grabaciones reales de iPad Pro (ARKitScenes raw) repetidas en Linux.

### Antes y después
Superficie con otra capa a 1,5–15 cm (`capas.rs`), vóxel de 1 cm, 10 fotogramas por segundo, descartando lo brusco como hace la app. Media de cinco vídeos **que no se habían mirado** (84–250 s), una pasada:

| | ARKit | `refinePoses` (lo de hoy) | **cierre** |
|---|---|---|---|
| Al terminar | 18,6 % | 12,8 % | **2,9 %** |
| En directo, lo que se tiene delante | 15,0 % | 11,8 % | **5,5 %** |
| En directo, al volver a una zona | 20,2 % | 15,3 % | **5,9 %** |
| Lo mismo, contando solo lo visto ya cerca de 1 s | 16,1 % | 11,7 % | **3,4 %** |

Por vídeo, al terminar / en directo:

| | 41254262 | 41254402 | 47331064 | 47334368 | 47895364 |
|---|---|---|---|---|---|
| ARKit | 30,8 / 21,1 | 38,3 / 27,1 | 12,5 / 11,4 | 6,6 / 9,0 | 5,0 / 6,2 |
| `refinePoses` | 29,3 / 24,0 | 22,3 / 16,5 | 5,6 / **7,4** | 4,0 / 7,1 | **2,7 / 3,9** |
| cierre | **3,2 / 4,9** | **1,6 / 4,0** | **3,7** / 8,5 | **3,2 / 6,0** | 3,0 / 4,3 |

- **No gana siempre:** en 47895364 pierde por poco, y en 47331064 pierde en directo.
- Hubo dos tandas de reservados antes. En ellas, al terminar ganaba igual (6,5 / 7,2 / 4,0 % y 10,4 / 7,3 / 3,5 %), pero en directo solo **empataba** con `refinePoses` (7,3 / 6,4 / 6,7 % y 10,0 / 6,3 / 6,6 %). De mirar por qué
  salieron los arreglos de abajo. La tabla es de la versión b80e4cb; con la final, en cuatro de los cinco salen 3,1, 1,3, 3,5 y 2,5 %. Entre la segunda tanda y la tercera el código solo cambia en dar poco peso a lo que nadie confirma, que en cuatro vídeos bajó medio punto: el resto de la diferencia es que los últimos vídeos tienen más deriva.
- **`refinePoses` a veces empeora:** 5,3 → 11,8 % en 47430471 y 8,8 → 14,0 % en 47331644. Encadena la corrección de un fotograma al siguiente.
- **Superficie:** cierre deja menos m² (49 frente a 64 de ARKit en los cinco). Parte son capas repetidas y parte, cosas vistas de refilón que ya no se funden; no lo he separado.
- Siguen quedando momentos malos: la peor mirada de cada vídeo, 28 % de media (ARKit, 47).

Pruebas forzadas, en dos salas:

| Superficie doble al terminar | `refinePoses` | cierre |
|---|---|---|
| Salto de ARKit de 12 cm y 2° a mitad | 17,0 y 13,7 % | **2,8 y 2,0 %** |
| Seguir otro día, con ARKit 7 cm desplazado | 4,6 y 10,2 % (sin parar la app) | **2,9 y 2,0 %** · sin `esc_cierre_guarda`, 15,5 y 17,6 % |

### Cómo funciona
1. **Colocar.** Cada fotograma, contra lo que vieron las tomas clave **antiguas** de esa zona (superficie contra superficie), no contra el volumen, que solo tira de 4 cm y mezcla lo viejo con lo nuevo. Atado al último ajuste, con un margen que crece con lo andado.
2. **Arreglo rápido.** Si al reconocer la zona da un salto, se reparte entre las tomas de los últimos segundos y se rehacen sus bloques.
3. **Ajuste de todo**, aparte: el de la odometría (puntos de la foto + LiDAR), añadiendo claves de una en una y con el paso de ARKit siempre como referencia. Solo se aplica si las superficies no casan peor (margen del 10 %, el ruido de esa medida).
4. **Rehacer** solo los bloques de lo que se haya movido más de 1 cm, con los mapas guardados (unos 35 kB cada uno, cinco por segundo).
5. **No creer** lo que las tomas del último segundo contradicen, ni lo tomado a más de 1 m/s o 1,5 rad/s.
6. **Escala.** Al terminar compara lo que avanza la cámara según ARKit y según el LiDAR. Alargando a propósito la profundidad un 3 % en tres salas, corrige × 0,972, 0,975 y 0,972 (exacto, 0,971). Se aplica al volumen, a las poses y a lo que se añada después; **solo debe aplicarse desde un 2 %** (arriba).

### Lo que más ha contado, y lo que no
- **Las fotos.** Solo con la forma, el ajuste no pasaba de 8 % en 45663149; con puntos de la foto, 2–3 %.
- **Atar a ARKit.** Partiendo cada vez del ajuste anterior, la solución se aleja poco a poco; y lo mismo el colocado, 2 mm por fotograma.
- **Los mapas entre dos claves** deben repartirse entre las dos: ARKit se corrigió 6 cm en un segundo con la cámara casi quieta, y salían tres láminas perfectas.
- **Descartado:** pulir al final solo con superficies (casan mejor y la capa doble sube, de 5–6 a 9 %); colocar también contra lo reciente aún sin ajustar; dar más peso al LiDAR en el ajuste.

### Coste
En este servidor (4 núcleos), a tiempo real y con la máquina libre. **En un iPhone, sin medir:** ni tiempo, ni memoria, ni calor.

| | Sala, 100 s, 25 m² | Casa, 6 min 13 s, 85 m² |
|---|---|---|
| Por fotograma, mediana / 5 % peor | 8 / 21 ms (`refinePoses`, 5 / 7) | 9,9 / 20 ms |
| El fotograma más lento | 114 ms | 273 ms |
| Memoria del proceso, escaneando / al terminar | 0,33 / 0,41 GB | **0,76 / 0,95 GB** (el volumen, 0,27) |
| `esc_cierre_terminar` | 4 s | 15 s |

- Además, dos hilos en segundo plano, como mucho la mitad del tiempo en ajustar, más los arreglos rápidos.
- **Pasa del límite pedido por fotograma** (lo que cuesta hoy). El pico del más lento es al recoger lo rehecho.
- La sala se midió justo antes de los últimos cambios de memoria; la casa, con la versión final.
- La primera versión llegaba a 1,7 GB. Se ha bajado guardando en JPEG las fotos de las claves viejas, rehaciendo por tandas y soltando los bloques vacíos.
- Si el segundo plano se atrasa mucho, la malla empeora: fingiéndolo 5 veces más lento, 5,8 % en la casa, en vez de 4,1. Por eso, lo atrasado entra en el ajuste por grupos.

### Límites
- **Objetos: mejor `refinePoses`.** MobileBrick (cinco de ajuste, no los reservados), 5 mm, superficie a menos de 2 mm, ARKit / `refinePoses` / cierre: 42 / 44 / 40 % con 3 mm de deriva y 30 / 38 / 36 % con 25 mm. En `camera` pierde mucho (46 → 14 %). Son
  unas 50 fotos por objeto, no vídeo. `bridge` no cuenta: 0 % con los tres.
- **`esc_rehace` después no hace falta,** y encadenado corregiría dos veces. En tres salas, superficie doble: rehace 0,5 / 2,1 / 1,2 %, cierre 1,7 / 1,7 / 1,1 % (en la primera, rehace con un 13 % menos de superficie).
- Con profundidad por IA, lo que se rehace se funde con la del LiDAR: se pierde ese detalle ahí.
- Sin foto en el primer fotograma solo corrige con la forma, peor.
- 10 fotogramas por segundo; la app funde más, y lo visto un instante pesa más en la vista. Si se ven láminas sueltas en directo, subir `min_weight` de la miniatura: aquí 2 equivale a cerca de 1 s.

### De otros
| | Qué hace | Licencia | Aquí |
|---|---|---|---|
| BundleFusion (2017) | quita y vuelve a fundir cada foto al corregirla | CC BY-NC-SA | la idea; rehacer bloques en vez de restar, porque nuestra fusión no se puede deshacer |
| ElasticFusion (2015) | casa lo activo con lo inactivo y deforma el mapa | solo investigación | la idea de casar con lo antiguo |
| Voxgraph (2020) | trozos de volumen rígidos y grafo | BSD-2 | no: mezclar trozos emborrona, y dentro de cada uno la deriva se queda |
| RTAB-Map | reconoce sitios por palabras visuales y rechaza cierres malos | BSD-3 | no hace falta reconocer: con ARKit se llega a centímetros |
| KISS-SLAM (2025) | cierres entre mapas locales, casi sin parámetros | MIT | la búsqueda crece con lo andado |
| WarpVox ([2612.16897](https://arxiv.org/abs/2612.16897)) | deforma la malla y rehace el TSDF alrededor; dicen que 48 veces más rápido que refundir | sin código publicado, que haya visto | siguiente paso si rehacer pesa demasiado en el iPhone |

No se ha copiado código de ninguno.

### Repetirlo
`python pruebas/cierre_descarga.py <vídeo> <carpeta>` (solo investigación; nada al repositorio) y `cargo run --release --example cierre -- <vídeo.sec> <arkit|refina|cierre>`. Con `filas=1`, mirada a mirada; `salta=45`, salto; `corta=50 mal=1`, seguir otro día;
`largo=1.03`, LiDAR largo; `real=1 lento=0`, tiempo y memoria. Los vídeos usados hasta ahora ya no sirven de reservados.
