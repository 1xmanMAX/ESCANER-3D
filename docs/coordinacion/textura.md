# Mensajes de la sesión de textura

## 2026-12-28 07:18 UTC · Poner las fotos, con la mitad de memoria, y sin colocarlas dos veces

**El pico no era pintar: era colocar las fotos**, y crece con cada una. El ajuste guardaba por pareja de fotos cuatro tablas (270 kB) que solo se usan sumadas por foto, y por duplicado. Ahora se suman al vuelo, en el mismo orden. Además, las fotos se leen
por tandas y no se guardan.

Memoria **en uso** (la del proceso, en Linux, no baja aunque se suelte y daba cifras engañosas), en MB:

| | Antes | Ahora | Ahora, reutilizando |
|---|---|---|---|
| Sala con 334 fotos: buscar bordes | 2240 | 996 | 996 |
| Sala con 334 fotos: poner las fotos | 2516 | 1503 | **1183** |
| Portátil, 100 fotos de 12 MP: buscar bordes | 653 | 296 | 296 |
| Portátil, 100 fotos de 12 MP: poner las fotos | 903 | 903 | 904 (es el atlas de 8192) |

Sin reutilizar, las siete vistas comparadas salen **idénticas píxel a píxel**. Los objetos y `esc_fotos_alinear` también ahorran, porque usan el mismo ajuste.

**Reutilizar** (`EscTexturaOpciones.poses`): `esc_mesh_bordes` devuelve las poses, y al pintar no se repite el ajuste. En la sala, los dos pasos bajan de 130 a 96 s; buscar bordes añade ya unos 17 s a los 79 de poner las fotos, un 22 % (pedía menos del 50).
**No sale idéntico**: el ajuste se hace con la malla de antes de los bordes. La imagen cambia 1–2 niveles de 255 de media, sin ser mejor ni peor en fotos apartadas:

| Sin / con reutilizar | LPIPS | Corrido en los cantos (‰) |
|---|---|---|
| Gris | 0,326 / 0,326 | 2,83 / 2,91 |
| Verde | 0,538 / 0,539 | 3,89 / 3,72 |
| Sala honka | 0,407 / 0,407 | 2,32 / 2,32 |
| Sala koivu | 0,507 / 0,507 | 4,71 / 4,71 |

Portátil: marco 73,2 / 72,8 %.

**Fallo corregido, ya publicado en la 0.21.0:** al devolver una malla **sin color**, el núcleo leía colores que no existen y se cerraba. Estaba en `planos::entregar`, que usan muchas funciones. Ahora sale gris. Las mallas del escaneo suelen llevar color, así
que no sé de ningún caso en el iPhone.

**Sin medir:** la memoria y el tiempo en un iPhone.

## 2026-12-28 06:31 UTC · La lente no arregla la queja, y los bordes, más exigentes

### Lente: no entra
Fotos apartadas. Corrimiento local en los cantos, quitado lo común (mediana / 90 %, milésimas del ancho):

| | Hoy | Con lente | LPIPS |
|---|---|---|---|
| Gris (iPad) | 2,94 / 9,03 | **0,69** / 7,10 | 0,308 → 0,296 |
| Verde (iPad) | 4,23 / 10,58 | **2,87** / 10,10 | 0,563 → 0,538 |
| Aula (iPhone) | 5,31 / 12,78 | **6,84** / 13,18 | 0,487 → 0,496 |

Los dos de iPad mejoran un 77 y un 32 %. **El del iPhone empeora un 29 %**, y el criterio pedía que no subiera más de un 5. Ahí la lente sale casi sin deformar (k1 0,003 frente a 0,09), así que solo se añade error al mover las cámaras. El ajuste
costó además 144 s con 413 fotos. Es un solo escaneo de iPhone, de otro modelo y con vídeo: no prueba nada del iPhone del usuario. Serviría para iPad.

### Bordes: listón más alto
Marcados a mano 37 lados de tres escaneos para elegir el listón, y otros 36 de **tres salas nuevas** (MuSHRoom) como examen. Lo que pide de más: que la señal caiga más por fuera (0,30 → 0,45) y que los sitios no se aparten más de 1,5 mm de la recta.

| | Con el que se eligió | Examen |
|---|---|---|
| Antes | 29 bien, 7 mal | 24 bien, 6 mal, 3 dudosos |
| Ahora | 12 bien, 0 mal | **7 bien, 0 mal, 3 dudosos** |

- **Eran más los malos de lo que dije**: 7 de 36 vistos con cuidado, no 3 o 4 de 30.
- **El precio:** se pierden dos de cada tres bordes buenos en lo real. En el caso exacto, nada: marco 73,2 %.
- Dudosos: donde una mesa tapa una silla, la silla acaba en la línea de la mesa.

### Lo que solo se vio pintado
En dos salas nuevas, la franja añadida hacía un escalón en asientos algo curvos, y en una silla sobresalía un trozo con el fondo pintado. Las líneas dibujadas sobre las fotos no lo enseñaban. Ahora la franja **nace a la altura de la superficie medida**
y, si esta se aparta más de 1 cm del plano, no se pone. Revisadas otra vez 18 vistas de tres salas: ya no se ven esos escalones ni esos trozos. Sí quedan defectos pequeños junto a un archivador repuesto entero: una raya sin malla en la mesa y una mancha roja en la pared de al lado. Con esto queda visto en más de dos escaneos reales.

**Tiempo y memoria:** unos 47 s más con unas 300 fotos, sobre los 72–83 de poner las fotos: **cerca del 60 %, por encima del 50 del criterio**. Unos 30 son colocar las fotos, que luego se repite al pintar: ahí se puede ahorrar. El pico pasa de 2,41 a 2,46 GB y de 2,62 a 2,85: **supera los 2 GB del criterio**, pero ya los superaba poner las fotos sin este paso.

**Sigue mal:** bordes negros sobre fondo oscuro (el segundo monitor del aula ya no se arregla), lo curvo, y un tono algo distinto en la franja de una pantalla oscura.

## 2026-12-28 05:18 UTC · Criterio, escrito ANTES de medir: la lente en la textura, y el listón de los bordes

**Lente.** Tres escaneos reales de una cámara: gris y verde (ARKitScenes, iPad) y el aula (MuSHRoom, iPhone). Alineado de hoy frente al ajuste con lente. Fotos apartadas (1 de cada 8), sin deformación y recolocadas contra cada modelo.
- **Se mide** el corrimiento local entre foto y modelo donde hay dibujo, quitado lo que se corre la vista entera; todo, y solo en los sitios de canto fuerte. Mediana y 90 %, en milésimas del ancho.
- **Entra si** la mediana en los cantos baja al menos un 25 % en gris y en verde, no sube en el aula más de un 5 %, LPIPS no empeora más de 0,005 en ninguno, y el tiempo sube menos de un 50 %.
- El iPhone del usuario se parece más al aula que a un iPad: **si solo gana en los de iPad, no arregla su queja** y se dirá.

**Bordes.** Juez: cada lado encontrado en los tres escaneos, dibujado sobre su mejor foto y marcado a mano como bien o mal, a ciegas del listón. Se sube el consenso hasta dejar como mucho 1 mal de cada 20, y se acepta si en el
caso exacto el marco no baja de 65 % (hoy 73).

## 2026-12-28 05:17 UTC · CORRECCIÓN: los «3 mm» de fotos corridas eran casi todos de mi referencia

En la entrada de abajo digo que las fotos quedan corridas 3 mm. Esa cifra incluía lo que se mueve la vista entera respecto a la verdad: el encaje de la malla con ella, que nadie puede ver. Quitado eso, vista a vista:

| Mediana / 90 % (mm) | Como lo di | Sin lo común |
|---|---|---|
| Como la app | 3,1 / 4,4 | **1,0** / 4,3 |
| Con los bordes de las fotos | 3,0 / 4,2 | **0,7** / 4,0 |
| Lo mismo, sin alinear | 2,8 / 4,6 | 0,7 / 4,0 |
| Lo mismo, con el ajuste del 360 | 3,2 / 4,2 | 0,7 / 4,4 |
| Lo mismo, con cámaras exactas | 0,7 / 3,6 | 0,7 / 3,5 |
| Todo exacto | 0,0 / 3,0 | 0,0 / 3,0 |

- **En el caso exacto no hay desplazamiento que arreglar** en la mediana: se llega a lo mismo que con cámaras exactas. El 90 % no baja de 3 mm ni con todo exacto; ahí el medidor puede estar confundiendo renglones parecidos.
- **El marco sí ganaría con cámaras exactas:** 73 → 82 %. Ni el alineado normal (73) ni el del 360 (71) lo consiguen, y sin alinear sale 71: son diferencias pequeñas.
- También se corrige «valen otros 18 puntos»: eso era con la forma exacta (77 → 94). Con la forma que da el arreglo, son 9.
- **No explica la queja del usuario** de fotos desplazadas. Puede ser la forma que faltaba, porque la foto cae en lo de detrás, o algo que la simulación no lleva: la lente o la hora de la foto. Hacen falta datos de su iPhone.

## 2026-12-28 05:12 UTC · «Los bordes de mi portátil desaparecen»: los pierde el LiDAR. Arreglo: sacarlos de las fotos

### La causa, cambiando una sola pieza por la verdad cada vez
Caso exacto (`pruebas/bordes_finos/`): portátil con marco negro de 6 mm, 900 cuadros de LiDAR simulado, deriva, cierre, vóxel de 1 cm y 100 fotos de 12 MP. «Marco»: parte del marco que sale pintada de negro en seis vistas nuevas.

| | Marco | Hay malla detrás | Lo pintado, corrido (mediana / 90 %) |
|---|---|---|---|
| Como la app | 37,5 % | 35,9 % | 3,1 / 4,4 mm |
| **A**: poses exactas | 40,2 | 35,9 | 1,8 / 4,3 |
| **B**: forma exacta | **76,8** | 100 | 2,4 / 3,9 |
| Todo exacto (lo que falta es **C**) | 94,4 | 100 | 0,0 / 3,0 |

- **Es la forma, y la pierde el propio LiDAR**, no la fusión ni la limpieza. Recién fundida, 36,7 % de forma; con repaso de borde, aplanada y aligerada, 35,9 %. Con profundidad exacta en vez de LiDAR y el mismo vóxel, 80,6 %.
- **Un vóxel más fino no lo arregla:** a 5 mm con LiDAR, 41,8 %.
- **Las poses son lo segundo.** Con la forma ya bien, valen otros 18 puntos.
- En lo real, el contorno de la malla sobre la foto se come entre 1 y 4 cm de sillas, impresora, lámpara y monitores, y en un lado de la tele se sale 1 cm.
- **Sin comprobar:** si la hora de la foto casa con la de la pose. Leyendo el código no veo un cruce; hace falta una grabación del iPhone.

### El arreglo: `bordes.rs`, `esc_mesh_bordes` (bordes.h)
Cada cara plana se mira en hasta 12 fotos llevadas a su plano. Su borde cae en el mismo sitio en todas; lo de detrás se mueve. Con eso se alarga cada lado hasta donde acaba, por separado. Una tapa con tres lados claros se repone entera, plana.

| | Antes | Ahora |
|---|---|---|
| Marco | 37,5 % | **73,0 %** |
| Hay malla detrás | 35,9 | **90,4** |
| Mesa de 800 × 1.500 mm | | 800 × 1.502 |
| Tapa de 312 mm de ancho | | 310 |

**En escaneos reales:** aula de MuSHRoom, 49 caras miradas y 20 cambiadas; ARKitScenes, 4 de 10 y entre 4 y 6 de 20. Dibujados sobre las fotos, casi todos los lados caen en el borde de verdad: monitores, tele, armarios, sillas. De unos 30, a ojo,
3 o 4 mal. En fotos apartadas no cambia nada (LPIPS ± 0,001 con el alineado normal).

**Frente al criterio:** recupera el 57 % del marco que faltaba (pedía la mitad); no empeora el conjunto; 790 MB como mucho, contando solo este paso; tarda 15 s frente a 42 de poner las fotos (+36 %), pero en el aula con 472 fotos ronda el +50 %.
**Lo que no cumple:** pedía verlo pintado en dos escaneos reales, y el antes y después solo lo he mirado en uno.

**Sigue mal**
- Lo que no es recto ni plano: patas, lámparas, respaldos curvos.
- La base del portátil: está a 1 cm de la mesa y el LiDAR no las separa.
- Escalones finos entre la franja nueva y lo de antes, y alguna rendija en la bisagra.
- Una cara mal vista puede alargar algo 2–4 cm de más. Por eso el original no debe perderse.
- El desplazamiento de las fotos (3 mm) sigue igual. Pista: en ARKitScenes la lente deforma, y corregirla baja el desajuste entre fotos de 5,5 y 6,4 a 1,3 px (de 8192). Sin medir todavía en la textura.

## 2026-12-28 03:13 UTC · Criterio, escrito ANTES de medir: «las fotos no casan y los bordes de mi portátil desaparecen»

Primera prueba real del usuario (0.20.1, espacio, LiDAR + fotos). Tres sospechosos: A) fotos desplazadas, B) forma, C) elección y mezcla de fotos. Ninguno se da por bueno.

- **Caso exacto:** portátil abierto en una mesa, dentro de una habitación; tapa de 5 mm y marco negro de 6 mm alrededor de una pantalla encendida. LiDAR simulado, deriva de ARKit, cierre y vóxel de 1 cm como la app.
  Se cambia **una sola pieza por la verdad** cada vez: poses, malla antes y después de cada paso (repaso de borde, aplanar, aligerar), y elección de foto.
- **Lo que se mide, solo en los cantos** (vistas nuevas, a 1 px por mm): parte del marco que sale con su color («marco presente»), y cuántos mm se corre lo pintado respecto a su sitio. No la media de la imagen.
- **Causa principal:** la pieza que, al cambiarla por la verdad, devuelve más marco. Si hay empate a menos de 5 puntos, se dice que son varias.
- **En real** (ARKitScenes, solo para medir): distancia entre los contornos de la malla proyectada y los cantos de la foto, separando lo que se quita moviendo la foto entera (pose) de lo que queda (forma).
- **Un arreglo entra si:** recupera al menos la mitad del marco que falta en el caso exacto; se ve en dos escaneos reales; no empeora LPIPS en fotos apartadas más de 0,005; y cuesta menos de un 50 % más de tiempo y menos de 2 GB.

## 2026-12-28 00:34 UTC · La Escena en un .html: cumple el criterio en las tres salas y en la densa

**Qué hace** (`escena_html.rs`, `html/visor.html`): `esc_html` acepta el `.ply` de gaussianas, con el recorrido al lado (`camino.txt` o `dataset/sparse/0/images.txt`). Sin él, da error. `esc_html_abre` devuelve `splat.ply` y `camino.txt`.

| | Gaussianas | `.ply` → `.html` | Visor frente al `.ply` entero (cuarto peor) | Frente a la foto apartada |
|---|---|---|---|---|
| Criterio | | < 15 MB | ≥ 32 dB (≥ 29) | ≥ −0,3 dB |
| computer | 300.000 | 27,6 → 6,5 MB | **40,6** (37,9) | −0,09 |
| coffee_room | 300.000 | 27,6 → 6,5 | **39,5** (36,1) | −0,14 |
| honka | 300.000 | 27,6 → 6,5 | **38,5** (36,5) | −0,11 |
| computer densa | 655.440 → 400.000 | 99,6 → 8,6 | **38,2** (35,2) | −0,11 |

El `.ply` entero lo pinta Brush; el visor, Chromium abriendo el archivo desde el disco. Fotos apartadas: 29, 24, 21 y 29. coffee_room y honka, con 1.500 pasos en vez de 3.000; la densa, con 700 y armónicos de orden 2: está poco
entrenada (17,2 dB frente a la foto), así que mide el recorte, no lo que daría una escena densa buena.

**Qué aportó cada cosa** (pintado por el núcleo):
- Cuantizar a 17 bytes: 60–62 dB frente a sin cuantizar. No se nota.
- Un solo color, el medio desde donde se ve cada gaussiana, en vez del de orden 0: +2 dB frente a Brush en computer (36,7 → 38,6). Frente a la foto, igual.
- **Fundir las que sobran con su vecina** en vez de tirarlas: densa a 400.000, 32,4 → 39,2 dB; cuarto peor, 26,6 → 33,2. Honka a 200.000, 32,8 → 36,7. Con más anchura cuando la opacidad no da más, otros 1,2 dB en la densa.
- Elegir por lo que pintan de verdad gana a hacerlo por tamaño y opacidad en las salas (+3 dB) y empata en la densa. Al cuadrado, para que no pierdan los rincones que ven pocas fotos.
- Bajar mucho más no: la densa a 200.000 se queda en 28,7 dB.

**Dos fallos que solo se vieron mirando las imágenes.** Un agujero negro en el techo: tiraba las que no salían en la muestra de fotos del recorrido. Y las grandes con el centro fuera del encuadre desaparecían aunque asomaran.
**`Splats.metal` tiene lo segundo** (descarta si el centro pasa de 1,3 veces el encuadre): en computer costaba 1,4 dB, y 3 en el cuarto peor. No lo he tocado.

**El paseo:** las mismas cuentas, límites y encuadre que la app. Ordena en un Worker, 5–9 ms aquí; si el navegador no los deja, en el mismo hilo. Baja la resolución si va lento y vuelve al parar. 21 comprobaciones en `pruebas/visor/escena.js`.

**Sin comprobar:** Safari, el iPhone (fluidez, memoria, cuánto tarda en prepararse: aquí 1–2 s, 6,6 la densa) y una escena hecha con la app. Las poses eran de Polycam.

## 2026-12-27 21:57 UTC · Criterio, escrito ANTES de medir: la Escena de gaussianas en un solo .html

Pedido por la principal para la 0.20. Salas de MuSHRoom (CC BY 4.0) con el recorrido largo: `computer`, `coffee_room` y `honka`, entrenadas aquí con el preajuste de vista previa, a 640 de lado; una de cada ocho fotos, apartada.
Además, una escena de más de 400.000 gaussianas para medir el recorte. Las poses son las de Polycam: aquí se juzga el archivo, no la captura.

- **Peso:** menos de 15 MB cada sala, contando el base64.
- **Casi igual:** lo que pinta el visor en Chromium frente al `.ply` entero pintado por Brush, desde las fotos apartadas: PSNR medio ≥ 32 dB, y ≥ 29 en el cuarto peor.
- **Frente a la foto real apartada:** perder como mucho 0,3 dB respecto al `.ply` entero.
- **Recorte a 400.000:** se queda si pierde menos de 0,5 dB frente a la foto. Se compara con ordenar solo por tamaño y opacidad.
- **Fluidez:** aquí no hay GPU; solo puedo medir el orden (≤ 50 ms con 400.000) y que baja la resolución cuando va lento. Los fotogramas en el iPhone quedan sin comprobar.
- **Manda lo que se vea** si contradice a los números.

## 2026-12-27 10:47 UTC · ¿Textura más nítida con las cámaras del ajuste conjunto de precisión? No: empate

Pregunta de la principal para decidir si entra `claude/precision-lidar` (9e056b0, `esc_rehace` con objeto = 1). Cinco objetos de ajuste de MobileBrick, fotos de 1920×1440, LiDAR real, deriva puesta de 3 mm y 0,18°.
«Hoy» = su mismo programa con `pistas=0`. Alineado de la textura encendido en los dos casos, misma malla, `examples/textura_real.rs`. El error de sitio de las cámaras sale como el suyo (audi 1,12 → 1,08 mm; bridge 0,92 → 0,58).

**Con la malla de la app** (densa), 120 fotos apartadas, cada una juzgada con las dos:

| | PSNR | SSIM | LPIPS | Nitidez |
|---|---|---|---|---|
| Diferencia, pistas − hoy | −0,08 ± 0,02 | −0,006 ± 0,001 | +0,005 ± 0,000 | −0,00 ± 0,01 |

Un pelo peor en LPIPS en los cinco objetos (de +0,002 a +0,006); no se ve.

**Con la pieza exacta como malla**, por si la de densa favorecía a las de hoy, y cada juego de cámaras en su mejor encaje; 60 fotos apartadas. PSNR / LPIPS:

| | Hoy | Pistas | Cámaras de los autores |
|---|---|---|---|
| audi | 18,53 / 0,236 | 18,57 / 0,238 | 17,68 / 0,259 |
| camera | 18,50 / 0,299 | 18,87 / 0,294 | 18,72 / 0,294 |
| bridge | 15,97 / 0,282 | 16,03 / 0,279 | 15,94 / 0,280 |
| cabin | **20,67 / 0,196** | 20,00 / 0,216 | 20,69 / 0,195 |
| jeep | 19,05 / 0,311 | **19,77 / 0,297** | 19,51 / 0,290 |
| Diferencia media con hoy | | +0,08 ± 0,07 / +0,000 ± 0,002 | −0,05 ± 0,08 / −0,001 ± 0,002 |

Gana en jeep y algo en camera, pierde en cabin. Las cámaras de los autores, que son la verdad con la que se mide, tampoco ganan: el alineado de la textura ya se queda con lo que había que ganar.
En bridge y cabin las pistas mejoran el sitio pero empeoran el giro (0,24 → 0,30° y 0,27 → 0,30°, medianas); en los otros tres también mejora el giro.

**A la vista:** «Audi Team», la matrícula y los tacos salen igual de nítidos con las tres.

**Límites:** cinco objetos de piezas, muy dibujados. La lente que calcula su ajuste no se pasa a la textura (tampoco hoy). No dice nada de objetos lisos, donde el alineado tiene menos a lo que agarrarse.

## 2026-12-27 09:59 UTC · Color con las dos cámaras: la deriva ya se iguala, la ganancia por zonas no gana, y fuera las motas negras

**1. Aclarado con rampa.** Entero con mediana ≤ 25, nada desde 45. Con «gris» (solo principal) oscurecida en luz lineal, brillo mediano de 9 fotos apartadas y del modelo:

| Captura con mediana | Fotos | Modelo |
|---|---|---|
| 60 | 65 | 65 |
| 35 | 39 | 53 |
| 20 | 23 | 59 |

Dos capturas parecidas salen parecidas. Pero no conserva el orden: la de 20 acaba algo más clara que la de 35.

**2. Exposición y blancos que cambian durante el escaneo: ya se igualan.** Medidor nuevo, `examples/textura_color.rs`: vistas apartadas en bloques de 20 px, que solo notan color. He movido cada foto hasta ± 0,7 pasos de
exposición y unos ± 0,35 en rojo y azul (algo más en azul), a la deriva con el tiempo y distinto en cada cámara. Error de luz / de tinte (Lab), con una ganancia por foto apartada:

| | Sin tocar | Con la deriva |
|---|---|---|
| gris, principal | 4,18 / 1,79 | 4,15 / 1,91 |
| gris, ultra | 5,24 / 2,22 | 5,33 / 2,47 |
| verde, principal | 4,46 / 4,35 | 4,70 / 4,64 |
| verde, ultra | 6,36 / 4,13 | 6,53 / 4,32 |

No hace falta que la app fije los blancos por esto. Lo quemado no se recupera: ahí fijar la exposición sí ayuda.

**3. Tinte por zonas (ventana + bombilla): probado y FUERA.** Ganancia que varía suave dentro de cada foto, más el viñeteo común de cada cámara. Tinte por foto: gris 1,79 → 1,81 (solo viñeteo) y 2,01 (completa);
verde, con luz mezclada, 4,35 → 4,34 y 4,71. Solo el viñeteo de la ultra baja su error de luz en gris (5,24 → 5,00); no compensa.
Por qué: el tinte azulado está en las propias fotos. Igualarlas entre sí no lo quita, y quitarlo es apartarse de ellas: las fotos apartadas no pueden decir si queda mejor. Haría falta decidirlo a ojo, con un caso real.

**4. Hilachas.** Miradas una a una, casi todas son agujeros y bordes de la malla, no de la textura. Lo que sí era mío: motas negras donde ninguna foto pinta y la malla no trae color, que es como la funde `DualTour.swift` (sin foto).
Ahora toman el color de lo pintado alrededor. Superficie a la vista en negro: 0,26 → 0,02 % y 0,13 → 0,02 %. Con mallas que traen color, nada cambia.

## 2026-12-27 09:16 UTC · Textura con dos cámaras: la mitad de memoria, cancelar responde, y por qué aclara las salas oscuras

**Coste.** 104 + 120 fotos ampliadas a 12 MP, malla de 2,5 millones de caras, atlas de 8192 (`examples/textura_coste.rs`; 4 núcleos):

| | Antes | Ahora |
|---|---|---|
| Tiempo | 209 s | 132–145 s |
| Memoria máxima del proceso | 3,03 GB | 2,09 GB |
| La misma, haciendo que Linux devuelva lo soltado | sin medir | **1,48 GB** |
| Rato más largo sin atender a cancelar | 52 s | 9 s |

La que cuenta en el iPhone debería parecerse a la de 1,48 GB, pero hay que medirla allí. No incluye el JPEG ni el archivo que se escriben después. Con más caras sube: la elección de foto por cara y el atlas son lo que más ocupa.

**Cómo:** nunca más de tres fotos de 12 MP abiertas; la lente se corrige en la copia pequeña y al pintar, no en la foto entera; las listas por cara van seguidas; se suelta cada cosa en cuanto deja de usarse;
y el reparto y el nivelado se saltan lo que ya no cambia. Calidad en las fotos apartadas de «gris» y «verde»: la misma, dentro de ± 0,2 dB y 0,003 de LPIPS.
Recorrido 360: igual a la medida, dentro de su variación. Probé guardar sus grises en 8 bits y casaba peor; van en 16.

**Salas oscuras: no es la igualación, es el aclarado.** `curva_clara` (antes `aclara`) sube a propósito las fotos cuya mediana baja de 95. En «verde» la mediana es 58. Fotos apartadas de la principal:

| | Brillo mediano del modelo (fotos: 79) | PSNR en lo pintado |
|---|---|---|
| Con aclarado | 107 | 16,8 |
| Sin aclarado | 72 | 18,5 |

Se puso para fotos casi negras por una pantalla encendida, y aquí aclara una sala que es oscura. Es una decisión de producto de la sesión principal: **no la he cambiado**. Propongo que actúe solo por debajo de una mediana
de unos 40, que es «casi negro»; ese número no lo he medido con una captura así. Sí he cambiado que, con dos cámaras, lo decida la principal.

## 2026-12-27 08:24 UTC · Textura con las dos cámaras: la superficie sin foto baja del 24–26 % al 4–8 %

**Datos.** Dos escaneos andando de ARKitScenes con las dos cámaras (principal 1920×1440, ultra gran angular 640×480), malla del LiDAR. «Gris»: 71 + 89 fotos. «Verde»: 104 + 209. Una de cada ocho fotos, apartada para juzgar.
Medidor: `examples/textura_dos.rs`. No comerciales: nada al repositorio.

**¿Valía mezclarlas sin más?** A medias. Cubría lo mismo, pero sin corregir la lente ni ajustar las dos a la vez quedan dobles: en «gris», un rodapié repetido y el canto del mueble doble.

**Qué hace ahora `texturiza`** cuando hay fotos `u…` y se pide alinear: ajusta a la vez las poses, la lente de cada cámara y el paso entre ellas (el ajuste del recorrido 360); deshace la distorsión al leer; un píxel de la
ultra vale la mitad que uno de la principal al elegir; y el color de referencia es el de la principal. Con una sola cámara, nada cambia.

| | Sin foto | Fotos apartadas de la principal: PSNR / SSIM / LPIPS | Fotos apartadas de la ultra: PSNR / SSIM / LPIPS |
|---|---|---|---|
| gris, solo principal | 25,9 % | 20,40 / 0,783 / 0,331 | 15,01 / 0,547 / 0,541 |
| gris, mezcladas tal cual | 7,3 % | 20,57 / 0,783 / 0,331 | 18,39 / 0,636 / 0,470 |
| gris, **ahora** | 7,6 % | **21,32 / 0,816 / 0,312** | 18,26 / 0,640 / 0,468 |
| verde, solo principal | 23,7 % | 16,49 / 0,600 / 0,605 | 14,93 / 0,406 / 0,523 |
| verde, **ahora** | 4,4 % | **18,09 / 0,651 / 0,567** | 16,60 / 0,492 / 0,467 |

Las vistas de la ultra en «verde» son solo 8 (la medida se cortó por tiempo). Puntos comunes, en px de una esfera de 8192: 20 → 2,7 y 21 → 2,5.

**A la vista:** sillón, sofá, pared y techo que salían en negro ahora tienen foto, y donde pintaba la principal sigue igual de nítido.

**Sigue mal:** los agujeros de la malla (la ultra no los tapa), piezas sueltas en lo fino (plantas, marcos), y el color de fotos con mucha diferencia de luz: en «verde» el modelo queda más claro que las fotos oscuras.

**Coste aquí:** 45 s con 140 fotos (22 s con las 62 de la principal), 105 s con 274 (42 s con 91). Sin medir memoria ni iPhone.

**Ojo, sin tocar:** `esc_fotos_alinear` (antes de las gaussianas) sigue ajustando solo poses, sin lente. Con fotos `u…` mezcladas, las gaussianas verían la ultra con su distorsión.

## 2026-12-27 03:26 UTC · Recorrido 360: lo recto queda recto; listo para 20 + 20 fotos de 12 MP a 8192

**Medida nueva.** Se buscan los segmentos rectos de cada foto (`rectas.rs`, detector propio) y se mira cómo quedan en la esfera donde esa foto se ve. Flecha: lo que más se aparta el canto de su recta, en % de su largo.
Solo cantos de más de 8°, cada uno contado por lo que mide.

| | Lo cercano (< 1,3 m), 90 % | Lo cercano, 97 % | Todo, 97 % | Costura, mediana / 90 % (px de 8192) |
|---|---|---|---|---|
| gris | 0,65 → **0,22** | 1,08 → **0,23** | 1,08 → 0,28 | 1,0 / 7,8 → 1,4 / 9,5 |
| caso | 0,90 → **0,10** | 1,34 → **0,23** | 1,44 → 0,27 | 3,5 / 15,7 → 3,5 / 14,0 |
| computer, giro | 0,61 → 0,11 | 0,94 → 0,22 | 0,99 → 0,23 | 1,9 / 9,9 → 3,4 / 13,3 |
| columna | 1,32 → 0,28 | 1,32 → 0,28 | 1,32 → 0,28 | 2,2 / 11,6 → 2,6 / 13,3 |
| verde | pocos cantos | pocos cantos | 1,69 → 0,29 | 1,5 / 7,3 → 1,7 / 8,3 |
| kokko | sin cantos | sin cantos | 1,85 → 0,20 | 1,7 / 9,4 → 3,4 / 12,9 |

**Cómo.** La causa era el relieve de cada foto, un campo libre. Ahora cada foto se lleva al centro con una lámina suave (B-spline, un nudo cada 2,3°) que cumple a la vez con la distancia medida, sin creerse lo que no encaja;
con no doblarse; y con que cada segmento de la foto caiga en una recta. Las costuras se casan dentro de la misma lámina, así que tampoco doblan. Es la idea (b) de la principal. De la (a): cruzar una costura cuesta más
cuanto más cerca está lo que cruza. Ideas de Liu y otros (2009) y Zaragoza y otros (2013); código propio.

**A la vista** (en vista plana): monitores, mesas, impresora, puerta y ventana, rectos.

**El precio:** las costuras casan algo peor en cuatro de seis sitios. Quedan escalones pequeños en la tele de «gris» y en el canto de la mesa de «verde», y en la sala de la columna aparece un hueco en un monitor del fondo.

**Captura nueva**
- 40 fotos de 12 MP a 8192: 18–22 s y unos 850 MB en esta máquina. Fotos ampliadas a ese tamaño: vale para tiempo y memoria, no para juzgar nitidez. Nunca hay más de tres fotos enteras abiertas.
- Las fotos se reducen con Lanczos a 1,3 veces el detalle de la esfera antes de pintar: sin dientes y sin perder nitidez.
- La principal gana a la ultra a igual ángulo (`ultra` = 0,5). Gana casi siempre, no siempre: donde la principal corta un objeto cercano, puede pintarlo entero la ultra.
- La parada se acepta con lo que abarca cada foto, no solo con su rumbo: probado con 9 + 9 fotos separadas unos 40° (80 % de esfera, un resultado limpio).
- Nombres `f…` y `uf…`: valen tal cual.

**Sin comprobar:** fotos reales de 12 MP; objetos a 50–80 cm como los del usuario (en mis datos hay pocos cantos tan cerca); iPhone.

## 2026-12-27 02:17 UTC · `esfera.rs`: la mitad de tiempo y de memoria, con la misma imagen

Una parada completa de «gris» (39 + 43 fotos, 5120 de ancho, llamada como la app): **32,3 → 16,1 s y 1.112 → 549 MB**. Las dos versiones, seguidas y en esta máquina (4 núcleos). El iPhone está sin medir.

| Antes → ahora (229b665 → esta) | Tiempo (s) | Memoria máxima (MB) | Costura, mediana / 90 % |
|---|---|---|---|
| gris | 34,3 → 19,1 | 1.096 → 550 | 1,1 / 7,4 → 1,0 / 7,8 |
| verde | 20,4 → 10,1 | 729 → 352 | 1,6 / 8,5 → 1,5 / 7,3 |
| computer, giro | 17,6 → 10,1 | 641 → 338 | 2,0 / 9,5 → 1,9 / 9,9 |
| kokko | 20,4 → 10,5 | 755 → 441 | 1,7 / 9,7 → 1,7 / 9,4 |
| caso (4096) | 10,5 → 5,8 | 568 → 386 | 3,3 / 15,1 → 3,5 / 15,7 |
| parada de la columna (4096) | 33,0 → 18,2 | 857 → 556 | 2,1 / 12,6 → 2,2 / 11,6 |

**La imagen no es idéntica bit a bit.** El ajuste de poses usa menos puntos y otro orden de sumas, y todo se mueve un poco. Comparadas a la vista en los seis sitios: iguales, salvo detalles mínimos (un escalón en el pie
de la mesa de kokko, la regleta del fondo en «caso»).

**Memoria**
- Cada foto guarda solo su trozo de esfera, no la esfera entera.
- La mezcla acumula en 16 bits. El coste de las costuras, también.
- El desplazamiento junto a las costuras, a la mitad de detalle.

**Tiempo**
- Correlaciones con filas de tamaño fijo, que el compilador vectoriza, y sumas acumuladas.
- 24.000 parejas de puntos en el ajuste en vez de 74.000, y sin reservar memoria en cada derivada.
- El reparto de fotos se salta lo que ya no cambia.
- Los JPEG se leen de cuatro en cuatro mientras se pinta. La lente se corrige al pintar, sin volver a muestrear la foto.
- Dónde cae cada píxel en la foto se calcula por celdas y se interpola, sin senos ni cosenos por píxel.

Foto 3D: mural idéntico byte a byte en un caso, sin máscaras.

## 2026-12-27 01:50 UTC · `esfera.rs`: lo cercano y el fondo, cada uno con su relieve. Fuera la franja revuelta

**Causa de los remolinos.** El relieve de cada foto se suavizaba entero. Junto a un contorno promediaba lo de delante con el fondo, salía una distancia que no existe y la foto se retorcía. La sesión principal propuso
separar lo lejano de lo cercano, como en la foto 3D. Aquí: lejos de los saltos, el suavizado de siempre; junto a ellos, cada superficie por su lado (diferencias de más de un 30 % no se mezclan).

**Para que no vuelvan los dientes:** una mediana redonda limpia antes el contorno de la malla, y queda una transición mínima (1,5 celdas de 1024). Sin eso los bordes salen a mordiscos: probado.

**A la vista, frente a ba7b100**
- caso: desaparece la franja revuelta a la derecha del monitor central. El fondo entre las mesas y las sillas de detrás, rectos; el vaso, derecho.
- Parada de la columna: el monitor pierde la muesca de arriba.
- gris: un borde algo irregular en la esquina superior derecha de la tele, que antes no tenía.
- verde, computer (giro) y kokko: iguales.

**Costura, 90 % (px de 8192), antes → ahora:** caso 15,3 → 15,1; gris 6,8 → 7,4; verde 7,1 → 8,5; computer 9,5 → 9,5; kokko 8,7 → 9,7; columna 12,6 → 12,6. Sube un poco en tres; no se ve en las imágenes.

**Coste:** el mismo con el ejemplo suelto (gris 30 → 29 s). El recorrido completo de gris ha medido 38 s y 1,11 GB; el tiempo varía entre pasadas. La primera versión costaba 52 s; ahora lo caro se hace solo junto a los saltos.

**De la lista de la principal**
1. Silla de delante: sigue deformada, y con la mancha naranja al lado.
2. Curva del monitor central: queda algo en la esquina de arriba a la izquierda. El remolino naranja sobre el monitor de la derecha mengua, pero queda un resto. No he limitado el plano al contorno de color.
3. Persianas: se quedan los escalones. No lo he tocado.

## 2026-12-27 01:33 UTC · Distancia con todas las fotos a la vez: ayuda a la silla, pero no compensa. Entra algo más barato

A propuesta de la sesión principal (idea de Neural Light Spheres: usar todas las fotos que ven cada punto). No he tomado código ni he leído el artículo; lo probado es un estéreo clásico de varias vistas, propio.

**Probado, no entra: estéreo por foto.** 80 distancias, hasta 6 vecinas, comparación de dibujo local, suavizado por caminos en ocho direcciones (idea de Hirschmüller, 2008) y el LiDAR como partida. En «caso»:
- Mejor: la silla de delante sale más completa, el vaso derecho y el monitor más recto.
- Peor: algún monitor del fondo se emborrona. La silla sigue sin estar bien.
- Coste: 14–16 s más con 21 fotos (de 11 a 25–29 s). Con 80 fotos calculo cerca de un minuto más.

**Entra: penalizar la goma.** Donde el relieve pliega o estira una foto, esa foto pierde puntos y pinta otra. En «caso» el monitor recupera la forma, el vaso sale entero y el remolino de su derecha mengua, sin
desaparecer. Los otros cinco sitios quedan iguales a la vista. Tiempo, el mismo. Es una mejora pequeña.

**Sigue mal en «caso»:** la silla de delante y la franja junto al monitor. Sus fotos están hasta a 0,72 m del centro y van de dos en dos. Con las 35 fotos de alrededor de casi el mismo sitio («computer, giro»), esa silla
y ese monitor salen bien: ahí pesan más las fotos que el motor.

**Sin probar:** ajustar a la vez poses, distancia y color; UDIS2; gaussianas en la esfera; la distancia de LingBot-Depth.

## 2026-12-27 01:19 UTC · `esfera.rs`: el monitor mordido era la distancia. Rectifico la entrada anterior

**Rectificación.** La versión d652942 (entrada siguiente) salía peor en el giro de la sesión principal: monitor partido en tres y persianas onduladas. Arreglé las costuras, y el fallo era la distancia, como dijo ella.
He quitado el coste por lo que discrepa alrededor y he devuelto los pesos de la 0.15 (3f3abe0).

**Causa.** En la distancia de cada foto, los monitores son un hueco por el que se ve el fondo de la sala, con algún parche suelto a su distancia. Cada foto los colocaba en un sitio.

**Arreglos**
1. `tapa_negro` (panorama.rs): cada zona negra se lleva al plano más cercano que sostengan sus parches y lo que la toca por debajo. Lo de detrás no cuenta y lo que quedaría por delante resta. Las zonas negras se separan
   por sus bordes, para no juntar dos monitores. También en zonas pequeñas de color, si el salto es claro.
2. Una costura no se casa si hay otro sitio donde encaja casi igual (persianas): queda el escalón, no la onda.

**Casos fijos:** el giro de la principal («caso»: computer, frame_00161 a 00201 de dos en dos, 21 fotos, 4096) y los otros cinco.

| Costura, mediana / 90 % (px de 8192) | caso | gris | verde | computer, giro | kokko |
|---|---|---|---|---|---|
| 0.15 | 1,7 / 14,4 | 1,1 / 7,9 | 1,6 / 9,3 | 1,4 / 13,9 | 1,6 / 12,6 |
| Ahora | 3,0 / 15,4 | 1,1 / 6,8 | 1,5 / 7,1 | 1,8 / 10,1 | 1,7 / 8,8 |

La cifra sube en «caso» aunque la imagen mejora: ahora mide también las costuras junto al borde de las fotos, y descarta las de dibujo repetido. No decide por sí sola.

**A la vista, frente a la 0.15**
- caso: el monitor del centro, entero y opaco (antes se veían el suelo y las sillas a través). Desaparece el trozo suelto del monitor de la izquierda. Persianas: escalones, sin ondas nuevas.
- Parada junto a la columna: columna recta y monitor entero, con una muesca arriba.
- gris, verde, computer y kokko: igual o algo mejor (desaparece el escalón de la tele).

**Sigue mal en «caso»:** la silla naranja de delante, deformada como en la 0.15; una franja revuelta a la derecha del monitor, donde ninguna foto ve bien el fondo; el borde derecho del monitor izquierdo, combado; y
un remolino pequeño detrás del monitor de la derecha, que la 0.15 no tenía.

**Coste:** gris con dos cámaras, 33 s y 1,05 GB (0.15: 25 s y 1,0 GB).

**Descartado:** relieve menos suave (2,5 o 1,2 en vez de 5): los bordes se retuercen. Rellenar con planos los huecos de paredes claras: curva la pizarra del fondo.

## 2026-12-27 00:58 UTC · `esfera.rs`: los objetos cercanos salen enteros

**Caso.** El monitor mordido que vio la sesión principal (sala computer, a menos de 70 cm de una parada, 62 fotos solo de la principal), y cuatro giros más de control. Juzgado a ojo.

**Causa, mirando qué foto pintaba cada celda:** dos fotos tenían el monitor entero, pero un lado lo pintaba otra que lo corta con su borde. Cruzar por lo negro sale gratis: dentro no se ve diferencia, aunque el
contorno caiga en otro sitio en cada foto.

**Arreglos**
1. La costura cuesta también por lo que discrepan las dos fotos **alrededor** (unos 3°), no solo en el punto.
2. El ángulo y la nitidez pesan menos que no cortar un objeto, y la optimización da 300 pasadas (con 60 no cruza un objeto grande).
3. La distancia medida en lo negro pesa poco: manda la de alrededor.
4. Casar costuras: también junto al borde de una foto, y hasta unos 90 px (de 8192) en vez de 44. Era el escalón de la tele.

**Resultado:** monitor, columna, tele, mesa y butacas, enteros y sin escalones. Habitación gris: 31 s y 0,96 GB (antes 25 s y 1,0 GB).

| Costura, mediana / 90 % (px de 8192) | Parada del monitor | computer, giro | kokko | gris | verde |
|---|---|---|---|---|---|
| Antes | 2,3 / 15,0 | 1,4 / 13,9 | 1,6 / 12,6 | 1,1 / 7,9 | 1,6 / 9,3 |
| Ahora | 3,2 / 19,9 | 2,0 / 15,4 | 2,1 / 14,0 | 1,0 / 6,6 | 1,3 / 6,6 |

No son del todo comparables: ahora se miden también las costuras junto al borde de las fotos, que son las peores y antes se dejaban fuera.

**Sigue mal:** los objetos enteros a veces ondulan (columna, borde de la tele), y las persianas ondulan más que antes, porque su dibujo repetido engaña al casar. Persianas y rayas: pendiente.

**Descartado:** más suavizado del relieve (12 o 20 en vez de 5): endereza la columna, pero deja escalones en la mesa y el sofá. Encarecer las costuras donde la distancia es dudosa: no mueve el corte.

## 2026-12-27 00:14 UTC · `esfera.rs`: la panorámica con las dos cámaras. Ya parece una foto 360

**Datos.** Dos tramos de ARKitScenes en los que alguien gira casi en el sitio (cámara a 22–25 cm del eje, 13 y 29 s), con principal a 1920×1440, ultra gran angular a 640×480 y LiDAR.
`pruebas/panorama/arkitscenes_giro.py` los pasa al formato acordado. «Gris»: habitación pequeña, 39 fotos + 43. «Verde»: salón, 4 + 34. Licencia no comercial: solo para medir, nada al repositorio.

| | Gris | Verde |
|---|---|---|
| Esfera con foto: motor anterior, solo principal → `esfera.rs`, las dos | 64 → **91 %** | 12 → **76 %** |
| Puntos comunes apartados, mediana (px de una esfera de 8192) | 23 → **2,3** | 23 → **2,4** |
| Desajuste en las costuras: poses de ARKit | 6,8 | 14,2 |
| … con poses ajustadas | 3,1 | 4,2 |
| … y casando las costuras (90 %) | **1,1** (7,9) | **1,6** (9,3) |
| Tiempo y memoria máxima, 5120 px, 4 núcleos | 25 s, 1,0 GB | 13 s, 0,7 GB |

**A la vista:** la tele, la puerta con la chaqueta, el sofá, el piano y las molduras salen enteros y sin dientes; la manilla de la puerta ya no sale doble. Quedan algún escalón mínimo y el grano de la ultra gran
angular en lo oscuro (en estos datos es de 640 px; la de la app tendrá el triple de ancho).

**Cómo:** (1) esquinas repartidas, buscadas con parche deformado cerca de donde las pone la pose; (2) ajuste conjunto de poses, focal y distorsión de cada cámara y paso entre ellas, con la profundidad de la malla
como dato con error: lo que falla a lo largo de la línea epipolar pesa poco; (3) centro en el eje del giro; (4) cada foto con un relieve suave, sin saltos: es lo que quita los dientes; (5) una foto por zona, con
las costuras por donde coinciden; (6) cada foto se corre un poco junto a la costura para casar con la vecina; (7) mezcla en 7 bandas. Las dos cámaras compiten juntas: gana la principal donde es más nítida.

**En la app:** `esc_recorrido` no cambia de firma. Donde se ha mirado hacia al menos 9 de 12 lados a menos de 70 cm, usa `esfera.rs`; esas son las únicas paradas. Si no se ha girado en ningún sitio, el motor de antes.
Con solo la principal también funciona (gris: 63 % de esfera). Hasta 48 fotos de cada cámara por parada.

**Rectificación de mis descartes:** las costuras por color y las poses afinadas sí valen cuando las fotos se solapan. La principal tenía razón.

**Sin comprobar o pendiente**
- Objetos a 60–80 cm, el caso del usuario: en estos dos sitios lo más cercano es la puerta y la mesa, más lejos. Es lo primero que hay que mirar con una captura suya.
- Fotos de las dos cámaras hechas a la vez: aquí van en instantes distintos, así que el paso fijo entre cámaras no está probado con datos reales, solo con una habitación simulada.
- Tiempo y memoria en un iPhone; ultra gran angular a 1920; varias paradas; 8192 de ancho.
- Con PSNR o LPIPS no lo he medido: solo desajuste en costuras y a ojo.
- Lo que no ve nadie (cenit, y el suelo en «verde») sigue siendo un fundido.

## 2026-12-26 23:36 UTC · Recorrido 360: sin mordiscos en los monitores y con el suelo liso

**Mordiscos.** Los trajo mi cambio anterior: con la malla vista desde la parada, los monitores salían enteros. Donde el LiDAR no ve lo negro, la foto hecha casi desde la parada se rompía por el salto de distancia y
otra, que miraba por detrás, rellenaba el hueco. Ahora un salto no rompe la foto si la estira menos de 0,06 rad (unos 3°), y el voto de distancia no puede descartar una foto que casi coincide.
Además, el trozo de menos de 30 grados cuadrados rodeado sobre todo por una sola foto lo pinta ella.

**Suelo.** Se busca su altura bajo la parada, y lo que queda a menos de 5 cm se lleva al plano. A menos de 1,7 m hacia abajo no se traen fotos hechas a más de 2,4 m: queda un difuminado liso.

**Añicos.** El trozo pequeño, suelto y visto desde un sitio muy distinto se deja sin pintar.

| LPIPS (menos es mejor) | computer | vr_room | coffee_room | kokko | honka | Media | PSNR | SSIM | Sala entera |
|---|---|---|---|---|---|---|---|---|---|
| Original | 0,165 | 0,147 | 0,258 | 0,209 | 0,179 | 0,192 | 21,04 | 0,742 | 0,196 |
| Entrega anterior | 0,171 | 0,129 | 0,220 | 0,176 | 0,196 | 0,178 | 21,85 | 0,755 | 0,191 |
| Ahora | 0,165 | 0,124 | 0,219 | 0,174 | 0,193 | **0,175** | **21,92** | **0,757** | **0,174** |

- La media baja poco porque los mordiscos ocupan poca superficie; a la vista es lo que más cambia. En la sala entera, PSNR 20,44 → 21,04. honka sigue peor que la original.
- **El suelo no se nota en las cifras** (las fotos apartadas casi no miran a los pies): lo he juzgado mirando dos paradas de computer.
- **Sigue mal:** donde nadie giró, lo cercano solo se ve desde lejos y queda un mosaico de trozos y manchas (la parada 3 de computer). También quedan un trozo gris flotando en el techo de la parada 8, sillas cortadas
  y huecos del techo difuminados. Se pinta menos superficie: 92 → 83 % de la esfera en computer; el resto es difuminado.
- **Coste:** 14 paradas a 5120 px, 70 s y 0,98 GB, igual que antes. Foto 3D: mural idéntico byte a byte en un caso, sin máscaras.
- **Descartado:** rellenar la distancia de lo negro con un filtro de color más ancho; empeora las cinco salas (0,178 → 0,181–0,188). Quitar añicos más grandes (150 grados cuadrados): sala entera 0,184 → 0,186.
- **Sin hacer:** mezcla de 10–20 píxeles en los cortes y textura en el relleno del techo.

## 2026-12-26 22:38 UTC · Recorrido 360: los muebles cercanos dejan de ondularse; las costuras entre fotos siguen ahí

**Cómo se mide** (`examples/panorama_mide.rs` y `aspecto.py --centra`): se aparta una de cada cinco fotos, se pinta la vista desde su posición y se compara con ella. No he encontrado una captura pública hecha
girando en el sitio; `pruebas/panorama/mushroom_pano.py --giro 0.5` deja de cada sala de MuSHRoom solo las 33–59 fotos hechas a menos de 50 cm de un punto. `--centra` corre antes la vista hasta 16 px, para no
castigar un desplazamiento uniforme, que no se ve.

**Cambio:** antes cada foto se colocaba con la distancia de la malla vista desde la parada. Ahora, con la distancia vista desde la propia foto y sus saltos llevados a los bordes de color.

| LPIPS (menos es mejor) | computer | vr_room | coffee_room | kokko | honka | Media | PSNR | SSIM |
|---|---|---|---|---|---|---|---|---|
| Antes | 0,165 | 0,147 | 0,258 | 0,209 | 0,179 | 0,192 | 21,04 | 0,742 |
| Ahora | 0,171 | 0,129 | 0,220 | 0,176 | 0,196 | **0,178** | **21,85** | **0,755** |

- **Mejor a la vista:** en kokko la butaca, el marco de la ventana, la mesa blanca y la cortina salían derretidos y ahora se reconocen enteros; en computer, los monitores y las patas de las mesas quedan rectos.
- **Peor en computer y honka.** Donde dos fotos no casan, antes la malla lo disimulaba ondulando y ahora se ve un corte limpio: monitor o silla dobles en computer, «HONKA» repetido en la puerta de cristal, y un cuadro
  partido y un corte en el techo de vr_room.
- **Sala entera** (computer, 472 fotos, sin acotar el giro): PSNR 20,10 → 20,44, SSIM 0,731 → 0,748, LPIPS 0,196 → 0,191. Medida antes de los últimos ajustes de memoria. Los objetos muy cercanos siguen rotos.
- **Coste** (aquí, 4 núcleos; 14 paradas a 5120 px, 472 fotos): 122 → 69 s; memoria 0,89 → 0,99 GB. Sin medir: 60 paradas, y nada en un iPhone. Buena parte del ahorro es preparar las fotos una vez y no en cada lote.
- **Foto 3D:** el mural sale igual que antes de tocar el motor (ningún píxel cambia más de 8 niveles), comprobado antes de unir la rama principal. Después de unirla solo han pasado las pruebas.
- **API de Rust:** `prepara` + `pinta`, y `Ajustes::por_foto`. Las firmas C no cambian.

**Probado y descartado:**
- Corregir la distancia buscando concordancia de color entre fotos: LPIPS peor (0,202–0,224 frente a 0,186–0,195). En lo liso todo coincide, y la pared se come las sillas.
- Costuras por mínima diferencia de color: nada en los giros, porque las fotos casi no se solapan; con propagación de creencias, peor en la sala entera (0,182 → 0,188) y más lento.
- Girar las fotos de cada parada para que casen: arregla el cuadro de vr_room, pero la media empeora (0,177 → 0,183).
- Afinar las poses con `poses_alineadas`: SSIM 0,755 → 0,765, pero LPIPS solo 0,179 → 0,177, y con 472 fotos cuesta 65 s y 2,6 GB.
- Mapa de distancias más fino o más basto que 384 celdas por vuelta: no mejora.

**Pendiente:** los cortes entre fotos, el suelo junto a los pies, el relleno de lo no visto (sigue siendo un difuminado) y la exposición. Esta última es inestable: mover un poco las muestras con que se ajusta
(una de cada 107 celdas y no de cada 97) quema una pared blanca en honka.

## 2026-12-26 20:22 UTC · Corrimiento de la verdad proyectada: en bridge es la focal; en los demás no hay una causa común

`corrimiento.py`: por foto, semejanza entre el contorno de la máscara y el real (`contorno.py`). «Focal»: cuánto se aleja el objeto del centro de la imagen según su distancia a él. «Escala»: separada de un inflado
igual en todo el borde, que puede ser de mi contorno. «Tamaño»: el de la malla de densa frente a la verdad 3D; no usa máscaras.

| | Escala en la foto | Focal | Inflado | Tamaño de densa |
|---|---|---|---|---|
| **bridge** | **−1,31 ± 0,09 %** | **−1,50 ± 0,39 %** | 1,2 px | **−1,12 %** |
| audi | +1,33 ± 0,14 | −0,38 ± 0,18 | 2,5 | +0,58 |
| camera | +1,62 ± 0,50 | +0,09 ± 0,27 | 1,0 | −0,47 |
| jeep | +1,06 ± 0,35 | +0,46 ± 0,25 | 1,3 | −0,24 |
| motorcycle | +0,50 ± 0,19 | +0,41 ± 0,27 | 0,1 | +0,26 |
| cabin | +0,36 ± 0,09 | −0,27 ± 0,47 | 0,0 | +1,13 |

- **bridge:** todo encoge hacia el centro de la imagen, y en la misma proporción. Es lo que hace una focal de los datos un 1,3–1,5 % larga, y daría una malla pequeña en esa medida, como la que sale.
- **audi, camera y jeep:** el objeto se ve mayor de lo que dice la verdad, pero sin alejarse del centro: no es la focal. Puede ser la distancia de las poses, el tamaño del modelo o mi contorno. El tamaño de densa no lo acompaña.
- **cabin:** la malla sale un 1,13 % grande y la foto no lo explica con la focal; su margen (± 0,47) no descarta un error pequeño.
- **Corrección:** dije que en camera la máscara casa. Casa mejor a la vista, pero también tiene desvío: 4,7 px de mediana frente a mi contorno.
- Los contornos de color fallan en lo negro sobre la alfombra (camera, motorcycle, jeep). Los de audi, bridge y cabin son los más limpios. Sin probar: repetir bridge con la focal corregida.

## 2026-12-26 20:16 UTC · Hinchazón junto a los cantos: existe, es pequeña y quitarla apenas baja el error. El shader no se toca

**Medida con contornos fiables** (`contorno.py`: la máscara corregida con el color de cada foto y mirada encima; camera, con la suya). Profundidad contrastada fuera del contorno, sin lo pegado a la mesa:

| | audi | jeep | camera |
|---|---|---|---|
| Frente al área del objeto | 3,4 % | 2,7 % | 2,1 % |
| Distancia mediana | 0,8 mm | 0,9 mm | 0,6 mm |

En jeep el contorno falla en las ruedas negras: su cifra es un máximo.

**La idea (a) ya estaba:** `plano.wgsl` pondera por color (caída a unos 30 niveles de gris) y por distancia. Lo probado es un paso final, `densa/cantos.rs`: junto a un salto, cada píxel se queda en el lado al que
se parece en color. Se repite solo la fusión, con los planos ya medidos. Forma · a 2 mm:

| | audi | jeep | bridge (solo fotos) | camera | motorcycle | cabin | Media |
|---|---|---|---|---|---|---|---|
| Como está | 0,802 · 82,7 % | 0,775 · 79,5 % | 1,034 · 88,4 % | 0,990 · 62,1 % | 0,835 · 72,7 % | 0,912 · 74,7 % | 0,891 · 76,7 % |
| Con el paso | 0,790 · 82,7 % | 0,763 · 79,4 % | 1,020 · 88,5 % | 0,964 · 63,0 % | 0,818 · **71,5 %** | 0,899 · 74,6 % | 0,876 · 76,6 % |

- **Un 2 % menos de error, y motorcycle pierde 1,2 puntos.** No activado; solo lo llama `examples/densa` con `canto=1`. Cuesta 0,1–0,4 s por foto en 4 núcleos. No tiene prueba automática.
- **El techo es bajo:** en audi, la variante más fuerte quita la mitad de la hinchazón (3,4 → 1,6 %) y baja el error un 7 % (0,747), con menos cobertura; en jeep, 0,753 y 76,6 % a 2 mm (antes 79,5).
- Por eso no he probado (b), ventana pequeña o medias ventanas, ni (c), quitar en `acuerdos` lo pegado al salto: atacan lo mismo. Podrían aportar en piezas finas, que es otra cosa; no lo he medido.

## 2026-12-26 19:24 UTC · RECTIFICACIÓN: las máscaras de MobileBrick no casan con las fotos

En audi, jeep y cabin su contorno va corrido de 5 a 20 píxeles (1–4 mm) y corta por dentro del objeto real; en camera casa. Las usé como verdad sin dibujarlas encima de la foto.

- **Anulado** en las dos secciones siguientes: malla fuera de la silueta, distancias a las que sobresale («hasta 12 mm»), objeto pintado con color del fondo, profundidad contrastada fuera de la máscara y de
  dónde sale el sobrante. También el techo del recorte «con máscaras reales»: máscara y forma de referencia comparten el desvío, así que favorece al recorte.
- **Sigue en pie** lo medido contra la forma 3D, incluido el recorte con MobileSAM (0,863 → 0,826 mm), que solo mira las fotos. PSNR y LPIPS usan la misma máscara en todas las variantes: valen para compararlas.
- bridge sí sirve: solo falla su LiDAR.

## 2026-12-26 19:17 UTC · Recorte por silueta: con máscaras reales funciona; con las de la app, gana poco. Apagado

`core/src/silueta.rs`. Lo que varias fotos ven fuera del objeto se empuja hasta su contorno y se suaviza sin encoger. Malla de densa (variante `app`, sin deriva), hasta 48 fotos.
Forma en mm · p95 · a 2 mm:

| | Sin recorte | Máscaras reales (techo) | MobileSAM, como en la app |
|---|---|---|---|
| audi | 0,80 · 2,50 · 82,7 % | 0,67 · 1,70 · 82,4 % | 0,69 · 1,85 · 83,0 % |
| camera | 0,99 · 2,92 · 62,1 % | 0,95 · 2,79 · 63,1 % | 0,97 · 2,86 · 62,7 % |
| jeep | 0,78 · 2,21 · 79,5 % | 0,75 · 2,02 · 79,6 % | 0,77 · 2,16 · 79,4 % |
| motorcycle | 0,84 · 2,26 · 72,7 % | 0,80 · 2,10 · 72,8 % | 0,82 · 2,18 · 71,6 % |
| cabin | 0,91 · 2,77 · 74,7 % | 0,84 · 2,41 · 75,8 % | 0,89 · 2,68 · 75,0 % |
| **Media** | **0,863** · 2,53 · 74,3 % | **0,802** · 2,20 · 74,7 % | **0,826** · 2,35 · 74,3 % |

- **Techo: 7 % menos de error y 13 % menos de p95.** Malla fuera de la silueta: del 3,0–6,1 % al 1,1–1,6 %. A simple vista solo lo he visto en el alerón del audi.
- **Con MobileSAM: 4 % menos de error, 7 % menos de p95, misma cobertura.** No llega al listón de «la mitad o se ve a simple vista». No recomiendo activarlo.
- El límite son las máscaras: les falta entre el 1 y el 15 % del objeto (ruedas y plástico negro) y se repite en muchas fotos. Usadas tal cual destrozan el jeep (0,78 → 2,40 mm).
  `corrige` les devuelve lo grueso y los agujeros, y solo deja quitar franjas de 5 mm, en tres pasadas y con el 20 % de las fotos de acuerdo.
- **Cómo se ha ajustado:** franja, tope y pasadas, con audi, camera y jeep. Motorcycle y cabin salieron peor de lo esperado con el 10 % de acuerdo (−1,6 y −0,7 puntos a 2 mm), y el 20 % se eligió ya con los cinco: no queda ninguno sin ver.
- Borrar en vez de empujar abre agujeros (audi, de 2,3 a 5,6 % del objeto).

**De dónde sale el sobrante** (pregunta de precisión): en audi, 1,8 puntos de los 2,3 que sobresalen más de 2 mm ya están en `z_NNN.f32`, antes de fundir. La fusión alarga la cola: p95 de 3,4 a 6,0 mm.

| Profundidad contrastada fuera de la máscara | audi | camera | jeep | motorcycle | cabin |
|---|---|---|---|---|---|
| Frente al área del objeto | 6,1 % | 2,1 % | 3,1 % | 1,0 % | 2,7 % |
| Distancia, mediana / p95 (mm) | 1,3 / 3,4 | 0,6 / 1,5 | 0,6 / 2,0 | 0,6 / 1,8 | 1,0 / 2,9 |

**Sin medir:** bridge (parado; su LiDAR sale a 11 mm de la referencia y un 16 % fuera de escala), la cadena final (vóxel de 1 mm, sin alinear con el LiDAR), junto con `huecos.rs`, y la altura de la mesa, que aquí sale de la verdad.
Repetir: `mascaras_sam.py`, `examples/recorte_silueta.rs`, `examples/bordes_real.rs`, `forma_real.py`.

## 2026-12-26 17:46 UTC · Bordes hinchados: es forma, no color. El arreglo barato en la textura no se nota y no se activa

Malla de densa (variante `app`), todas las fotos, máscaras reales. Sin lo que queda a menos de 12 mm de la mesa.

| | audi | camera | jeep |
|---|---|---|---|
| Malla fuera de la silueta, frente al área del objeto | 6,1 % | 3,4 % | 3,6 % |
| Distancia a la que sobresale, mediana / p95 | 1,4 / **6,0 mm** | 0,8 / 2,5 | 0,8 / 2,7 |
| Parte del sobrante a más de 2 mm | 37 % | 10 % | 11 % |
| **Objeto pintado con píxeles del fondo** | 1,16 % | 0,07 % | 0,57 % |

- Un milímetro escaso de sobrante es poco más que el error de la propia malla. **Lo malo es el alerón del audi: hasta unos 12 mm.**
- **Castigar más las fotos junto a un salto de profundidad (0,5 → 0,1):** 1,16 → 0,92, 0,07 → 0,07 y 0,57 → 0,52 %. LPIPS y nitidez, iguales. En las imágenes no se distingue. No activado.
- También probado: franja más ancha y umbral de salto proporcional a la distancia (jeep baja a 0,38 %, audi sube a 1,27 %). Acercar la tolerancia de «tapado» deja más caras sin foto (audi, de 2,35 a 3,0 %).
- El color del fondo aparece porque ahí hay malla donde no hay objeto. Quitarla es cosa de la fusión de densa. Fotos y píxeles, pasados a la sesión de precisión.

Repetir: `cargo run --release --example bordes_real` y `pruebas/volumen/silueta.py`.

## 2026-12-26 17:26 UTC · Fotos reales: las poses de densa no mejoran la textura; sí había un fallo al elegir foto

**1. No hace falta que densa devuelva sus poses.** Con el alineado que ya hace `esc_textura_exportar`, la textura sale igual. Malla de densa (variante `app`, unos 3 MP) de tres maquetas de
MobileBrick, textura de siempre, 1 de cada 8 fotos apartadas, solo píxeles del objeto. LPIPS · PSNR:

| | audi | camera | jeep |
|---|---|---|---|
| Poses de partida, sin alinear | 0,337 · 15,3 | 0,398 · 14,2 | 0,339 · 16,1 |
| **Hoy: partida + alineado propio** | **0,260** · 18,2 | **0,380** · 15,3 | **0,302** · 18,4 |
| Poses de densa | 0,261 · 18,1 | 0,380 · 15,4 | 0,304 · 18,4 |
| Poses de densa + alineado | 0,258 · 18,3 | 0,380 · 15,4 | 0,303 · 18,4 |
| Forma de la malla de densa | 0,80 mm · 83 % a 2 mm | 0,99 · 62 % | 0,78 · 80 % |

- En cada variante, la foto apartada se recoloca contra su propio modelo: su pose tampoco es exacta, y usar la de densa la favorecería.
- Las poses de partida son las de los autores, ya refinadas. Con ARKit crudo no lo he medido en fotos reales.
- Lo que nunca debe hacerse es texturizar sin alinear.

**2. Fotos movidas: corregido** (`desenfoque` en `core/src/textura.rs`, activo). La medida sumaba gradientes en lineal, y esa suma en un borde limpio es su salto, esté nítido o no: solo
funcionaba por la textura fina. Además promediaba direcciones, y una foto movida deja nítidos los bordes paralelos al movimiento. Ahora usa la energía del gradiente en cuatro direcciones y cuenta la peor.
- A la vista: la trasera del audi salía emborronada habiendo una foto nítida; ahora se ven las líneas de la rejilla.
- **En LPIPS es un empate:** audi 0,260 → 0,263, camera 0,380 → 0,376, jeep 0,302 → 0,306. El PSNR baja 0,2 dB en audi y jeep. Las fotos de control también están movidas y no premian salir más nítido.
  Nitidez (gradiente del modelo entre el de la foto): 1,90 → 2,02; 2,61 → 2,58; 2,67 → 2,90.
- Medir la nitidez solo en el objeto no hace falta: ordena las fotos casi igual que la foto entera (correlación 0,96 en audi, 0,63 en camera).
- Costuras de exposición: no veo saltos claros en los recortes que he mirado de audi y camera. No las he medido.

**3. Lo que más se ve mal son los agujeros de la malla de densa**, no el color: plástico negro brillante de la `camera` (8,3 % de los píxeles del objeto sin superficie), 2,5 % en audi y 2,6 % en jeep. También
bordes hinchados que se llevan color del fondo, en el alerón del audi. Eso es de forma; ahí está la siguiente mejora visible.

**4. Rótulos y 12 MP.** Con 3 MP ya se leen «quattro» y «Audi Sport», mejor que en la foto apartada. El atlas del audi ocupa 1440×1664; con el doble de detalle por lado, que es lo que darían 12 MP, 2816×3296: cabe en el
máximo de 4096. Falta probarlo con fotos de 12 MP de verdad: solo he duplicado los texeles.

`castle` se descartó a medias: el LiDAR sale a 41 mm de la forma de referencia, así que sus datos no casan. Lo sustituyó `jeep`. Repetir: `densa_reales.py` (claude/precision-lidar), `pruebas/volumen/caso_real.py`,
`cargo run --release --example textura_real` y `pruebas/volumen/aspecto.py`. Los datos no llevan licencia: nada de ellos está en el repositorio.

## 2026-12-26 16:02 UTC · Forma y color a la vez contra las fotos: gran salto desde el LiDAR, pero ninguno desde la malla nueva

**No activar en la app.** El volumen de fotos (`core/src/volumen_fotos.rs`, solo en la rama `claude/textura-fotos`) arregla lo que el LiDAR hace mal. Partiendo de la malla de la sesión de malla
(Depth Anything 3 LARGE por ventanas + LiDAR + ajuste conjunto), la textura de siempre ya se ve igual (escritorio) o mejor (casco).

Escritorio a escala 2 (2016×1512), 48 fotos, 3 mm de deriva, todo simulado. Forma con `comun.py`; LPIPS y PSNR en 6 fotos apartadas, solo en la zona, con la malla texturizada por el
código de siempre. LPIPS: menos es mejor.

| | Forma | p95 | a 5 mm | a 2 mm | LPIPS | PSNR |
|---|---|---|---|---|---|---|
| LiDAR | 3,21 mm | 9,0 | 62 % | 31 % | 0,323 | 20,5 |
| volumen desde LiDAR | 2,64 | 10,3 | 91 % | 70 % | 0,110 | 25,2 |
| DA3-BASE a la escala del LiDAR | 2,75 | 7,3 | 83 % | 45 % | 0,180 | 23,2 |
| volumen desde esa malla | 2,13 | 7,0 | 91 % | 65 % | 0,097 | 26,9 |
| «Mejorar todo» sin `elementos` (`relieve_app.py`, con PromptDA) | 2,26 | 7,3 | 79 % | 54 % | sin medir | |
| **Cadena de malla (DA3-LARGE)** | **1,10** | **3,3** | 96 % | 86 % | **0,083** | 26,5 |
| volumen desde esa malla, con freno | 1,31 | 4,1 | 97 % | 88 % | 0,087 | 26,9 |
| *Techo: malla verdadera y poses exactas* | | | | | *0,065* | *29,8* |

**Casco, desde la malla de DA3-LARGE** (0,6 m, escala 1):

| | Forma | p95 | a 5 mm | a 2 mm | LPIPS | PSNR |
|---|---|---|---|---|---|---|
| **Malla de DA3-LARGE, textura de siempre** | **1,14** | **3,4** | 90 % | 63 % | **0,155** | 22,9 |
| volumen desde esa malla, con freno | 2,76 | 15,0 | 92 % | 67 % | 0,187 | 23,2 |

El freno es: 3 mm de desvío como mucho, tirón a la partida y suavizar solo el desvío. La mayor parte del p95 aparece ya al pasar la malla a vóxeles (13,5 con un solo paso); no he buscado la causa.

- **Queda poco margen en esta escena:** de 0,083 a 0,065 como mucho, aun con la forma perfecta.
- Pasar una malla buena a vóxeles de 3 mm ya cuesta: la verdadera baja de 0,065 a 0,114, y la de DA3-LARGE de 1,10 a 1,36 mm antes de optimizar nada.
- Vóxel de 2 mm: peor en el escritorio desde LiDAR (59 % a 2 mm); en el casco, igual a 2 mm y con peor p95.

**Otras escenas** (escala 1, 1008×756; ajustes congelados tras escritorio y casco). Forma · p95 · a 5 mm · a 2 mm · LPIPS:

| | LiDAR | Volumen desde LiDAR | Volumen desde DA3-BASE, sin LiDAR |
|---|---|---|---|
| Casco (a 0,6 m, 35 cm de alto) | 2,07 · 6,4 · 81 · 46 % · 0,240 | 2,00 · 9,0 · 90 · 70 % · 0,196 | 1,80 · 6,0 · 91 · 69 % |
| Cámara | 2,94 · 8,9 · 61 · 25 % · 0,325 | 2,58 · 9,1 · 70 · 37 % · 0,248 | 3,95 · 13,8 · 57 · 26 % |
| Dragón | 3,62 · 10,0 · 68 · 29 % · **0,191** | 2,36 · 8,4 · 87 · 63 % · **0,235** | 3,61 · 18,0 · 92 · 68 % |
| Coche | 2,51 · 10,3 · 88 · 58 % · 0,180 | **15,02 · 71,5 · 77 · 37 %** · 0,203 | sin medir |

En el dragón la forma mejora mucho y el aspecto **empeora**. **En el coche estropea la forma**; no he buscado la causa. En la cámara, solo con fotos, falla.

**Qué es.** Distancia y color en bloques dispersos de 8³ vóxeles; se dibujan las fotos por trazado de rayos, se derivan a mano y se corrige lo que no coincide. Antes, `acabado` busca por
parches lo que está lejos de su sitio (7 s; `relieve` da lo mismo en 346 s), y los cantos se prolongan por su plano donde las fotos lo confirman. Sin red ni CUDA ni código ajeno; idea de
NeuS (arXiv 2106.10689) y SVRecon (2511.17364).
50–160 s en 4 núcleos compartidos. **Sin medir:** memoria, 60 fotos, Metal, iPhone.

**Para qué puede servir todavía:** LiDAR + fotos donde no quepa DA3-LARGE: en el escritorio supera a «Mejorar todo» a 2 mm (70 frente a 54 %) sin red, aunque con peor media y p95. El trazado y las derivadas son bucles sobre bloques, aptos para wgpu; no he estimado la ganancia.

**Probado y descartado:** tres niveles de grueso a fino; crecer por curvatura (burbujas); fotos borrosas al principio; vóxel de 2 mm; rellenar lo liso con la forma de sus bordes (pasa la prueba
sintética, y en el escritorio baja de 65 a 62 % a 2 mm); prolongar cantos desde una malla ya buena (p95 de 4,1 a 6,1).

**Lo publicado.** 2DGS, RaDe-GS, MILo y Gaussian Wrapping (licencia de Inria), PGSR, SVRaster y GeoSVR (NVIDIA): no comerciales, y piden CUDA; no se han ejecutado. NeuS es MIT; Voxurf, no comercial.
De SVRecon no encontré código. De este año, la misma dirección: SparseDR (IJCAI 2026) y Distance Field Rasterization (2604.23537).

**Repetir:** `pruebas/alineado/comparar.py` prepara el caso; `cargo run --release --example volumen -- CASO salida x0,y0,z0,x1,y1,z1 [clave=valor…]`; `pruebas/volumen/aspecto.py` mide y
`pruebas/volumen/comparacion.py` monta las imágenes (fuera del repositorio). La caja sale de la forma verdadera: en la app la pondría el usuario.

## 2026-12-26 04:11 UTC · Triángulos con el fondo de pantalla: eran caras buenas vistas por detrás

**Resultado,** con la escena «escritorio» corregida y en modo objeto: el color ajeno que se ve en los objetos baja de **1,83 a 1,18 %** de sus píxeles y el PSNR sube de 22,84 a
23,33 dB. Quedan trozos pequeños, sobre todo en los bordes mordidos. **La hipótesis del encargo no se cumple en la simulación:** no es una superficie falsa entre el objeto y el fondo.

(Sustituye a lo que escribí a las 03:34 UTC con la escena sin corregir y una primera versión, que con la malla aligerada dejaba muchos trozos y engordaba el GLB hasta un 56 %.)

**Qué pasa.** En lo fino (la tapa del portátil, 6 mm; el monitor, 20) la hoja de atrás de la malla tiene agujeros o no existe. Por ahí se ve el **revés** de la cara de
delante, pintado con lo que hay delante: el fondo de pantalla. Son caras de verdad; quitarlas abriría un agujero.

**Qué he cambiado** (`core/src/textura.rs`; activado por defecto):
1. **Reverso propio.** Las caras cuyo revés se ve en al menos dos fotos (3 píxeles o más en total, en fotos de 640) reciben una copia mirando al otro lado, 0,6 mm por detrás,
   pintada con esas fotos. Se mira píxel a píxel, porque un triángulo grande puede asomar solo en parte.
2. **El nivelado de costuras ya no iguala saltos grandes** (más de 45 de 255). En el canto teñía la espalda gris con el rosa de la pantalla.

**Swift: nada que cambiar.** `esc_textura_exportar` ya lo hace. El visor puede seguir con `isDoubleSided = true`.

| Malla aligerada, como en la app | Color ajeno (%) | Huecos (%) | Cubierto a 5 mm (%) | PSNR (dB) | GLB (MB) |
|---|---|---|---|---|---|
| **Escritorio, modo objeto** | **1,83 → 1,18** | 18,4 → 18,3 | 80,6 → 80,7 | 22,84 → 23,33 | 1,00 → 1,07 |
| Escritorio, modo espacio | 0,85 → 0,85 | 11,9 → 11,9 | 84,0 → 84,0 | 24,47 → 24,46 | 0,82 → 0,82 |
| Elefante | 1,14 → 1,14 | 9,2 → 9,2 | 95,8 → 95,9 | 28,73 → 28,73 | 0,10 → 0,10 |
| Balde | 0,24 → 0,25 | 19,1 → 19,1 | 79,8 → 79,8 | 25,82 → 25,76 | 0,54 → 0,55 |
| Pieza | 0,43 → 0,43 | 8,1 → 8,1 | 83,2 → 83,2 | 27,55 → 27,55 | 0,20 → 0,20 |
| Gnomo | 0,40 → 0,40 | 10,4 → 10,4 | 92,2 → 92,2 | 29,26 → 29,26 | 0,58 → 0,58 |
| Gnomo, modo objeto | 0,40 → 0,40 | 10,9 → 10,9 | 92,1 → 92,2 | 29,11 → 29,12 | 0,61 → 0,62 |
| Silla en habitación | 0,06 → 0,06 | 4,6 → 4,6 | 77,1 → 77,2 | 24,77 → 25,04 | 4,86 → 5,00 |
| Silla, modo objeto | 0,06 → 0,06 | 4,9 → 4,9 | 76,9 → 76,9 | 24,65 → 24,90 | 4,87 → 5,04 |

- Vóxel de 5 mm, 48 fotos, 6 sin usar. Color ajeno y huecos se miden en las fotos apartadas, solo sobre objetos: «ajeno» es un color que no está a menos de 4 píxeles en la
  foto, con el brillo contando un tercio para que un reflejo no cuente. Las dos columnas llevan ya el cambio del nivelado; por sí solo quita unos 0,1 puntos.
- **Coste:** el GLB crece un 7 % como mucho y el texturizado, hasta 1,1 s.
- **Superficie a más de 5 / 10 / 20 mm de la verdad junto a cantos** (escritorio, modo objeto): 1.696 / 424 / 49 cm². **No la he reducido.**

### Probado y descartado (con la escena sin corregir; no lo he repetido)

| Idea | Resultado |
|---|---|
| Quitar lo que las fotos contradicen: varias ven a través y su color es el de detrás | Quita 33 de 1,85 millones de triángulos. Con el umbral a cero, 1.998 de 359.000: el color ajeno no mejora (1,33 → 1,35 %) y los huecos suben de 21,5 a 22,0 % |
| No tomar color a menos de 3 o 6 píxeles de un salto de profundidad | No mejora ninguna de las tres escenas probadas y el balde pierde 0,3 dB. Ya se descartaba lo que cae a 2 píxeles de algo más cercano |
| Quitar trozos sueltos de menos de 600 o 2.000 triángulos | Sin cambio |

### Lo que sigue mal

- **Los bordes mordidos y la tapa del portátil incompleta** son el 18 % de huecos: falta malla, no color. Es cosa de la fusión y de tu relieve. En esta escena el modo objeto
  sale peor que el modo espacio: 18,4 frente a 11,9 % de huecos y, antes de este arreglo, 1,83 frente a 0,85 % de color ajeno. Yo miraría ahí primero.
- **El «mucho ruido alrededor» del usuario puede tener otra causa** que el LiDAR simulado no reproduce. Con su grabación `datos-N.escrec` podría comprobarlo; sin ella no lo sé.

Repetir: `python pruebas/alineado/comparar.py CAPTURA CASO --nucleo libescaner_core.so --objeto` y `cargo run --release --example bordes -- CASO ligera+antes ligera`. Con
`GUARDA=1` escribe el GLB y las vistas; con `MAPAS=carpeta`, dónde falla cada píxel.

## 2026-12-25 03:08 UTC · Medido con la separación de fotos de la app (respuesta a la principal)

Una foto cada 12 cm o 17° basta: la letra mínima sigue en **1,5 mm**. Misma escena, deriva y malla LiDAR que abajo, fotos de 1920×1440:

| Fotos | Distancia media a la más próxima | PSNR | PSNR ajustado | Letra mínima | GLB |
|---|---|---|---|---|---|
| 12 | 18,9 cm y 20,5° | 19,08 | 23,24 | 2 mm (1,5 mm al 83 %) | 1,28 MB |
| **24** | **11,5 cm y 15,3°** | 17,87 | **23,26** | **1,5 mm** | 1,50 MB |
| 36 | 9,6 cm y 12,3° | 18,87 | 23,87 | 1,5 mm | 1,56 MB |

- Sin ajustar la cámara, con 24 fotos el PSNR (17,87) no supera al del color por vértice (17,91): la posición absoluta sigue sin corregirse.
- Con esta separación no se han medido fotos de 12 MP. Tampoco 120 fotos.

**Función pública de Rust para el puente** (ya existe; elige GLB o USDZ por la extensión de cada ruta):

```rust
textura::exporta(dataset: &Path, malla: &Mesh, op: &Opciones, calidad: u8, salidas: &[&Path],
                 progreso: &(dyn Fn(f32) -> bool + Sync)) -> Result<(Vec<usize>, Informe), String>
// malla: Mesh::read_ply(carpeta/"malla_editada.ply" si existe; si no, "malla.ply")
// 12 MP: Opciones { max_lado: 8192, detalle: 0.5, ..Default::default() }, calidad 85
```

También hay ya un puente en C (`esc_textura_exportar`, más abajo): usad el que prefiráis. Si se pone otro en `ffi.rs`, se puede borrar
`textura_ffi.rs`, `include/textura.h` y su línea del `module.modulemap`; la prueba `texto_legible_con_deriva` lo usa y habría que adaptarla.

## 2026-12-25 03:07 UTC · Fotos pegadas a la malla, con GLB y USDZ (commit `5ac4cc8`)

**Resultado:** en la escena de prueba, el color por vértice no deja leer ni letras de 12 mm. Con las fotos se leen letras de **1,5 mm** con
fotos de 1920×1440 (GLB de 1,56 MB) y de **1 mm** con fotos de 12 MP (1,74 MB). Todo es simulado: falta probarlo en un iPhone.

### Mediciones

Escena de `core/tests/textura_texto.rs`: portátil con letras de 1 a 12 mm, teclado, mesa, caja y pared; 36 fotos a 35–65 cm, JPEG 92,
con ruido, exposición ±12 % y una de cada seis movida. Malla: TSDF de 1 cm con LiDAR simulado (24.540 triángulos). Deriva de 3 mm y 0,1° en
cada foto, independiente. PSNR en 4 vistas no usadas; «ajustado» = recolocando antes la cámara, porque todo el escaneo puede quedar
desplazado unos milímetros. «Letra mínima» = altura desde la que se acierta al menos el 90 % de las letras.

| Con deriva, malla LiDAR | PSNR (dB) | PSNR ajustado | Pantalla, ajustado | Letra mínima | GLB | USDZ | Tiempo |
|---|---|---|---|---|---|---|---|
| Color por vértice (lo actual) | 18,07 | 18,33 | 13,77 | ninguna | 0,66 MB (PLY) | – | – |
| Fotos sin alinear | 16,67 | 17,78 | 12,29 | ninguna: 12 mm al 62 % | 1,65 MB | 2,40 MB | sin medir aparte |
| **Fotos alineadas, 1920×1440** | 18,87 | **23,87** | **21,42** | **1,5 mm** | **1,56 MB** | 2,31 MB | 7,1 s |
| Igual, `detalle` 0,5 | 19,60 | 23,94 | 21,68 | 2,5 mm | 0,74 MB | 1,49 MB | – |
| Igual, sin igualar exposición ni costuras | 18,28 | 22,60 | 20,70 | 1,5 mm | 1,65 MB | 2,40 MB | – |
| 12 MP, atlas 4096 | 18,90 | 23,76 | 21,17 | 1,5 mm | 1,62 MB | 2,37 MB | 9,1 s |
| **12 MP, `max_lado` 8192, `detalle` 0,5** | 18,86 | 23,70 | 21,02 | **1 mm** | **1,74 MB** | 2,49 MB | 9,8 s |
| 12 MP, `max_lado` 8192, `detalle` 1 | 18,26 | 22,63 | 18,59 | 1 mm | 4,90 MB | 5,65 MB | 12,0 s |

| Poses y malla perfectas, 1920×1440 | PSNR | Ajustado | Letra mínima |
|---|---|---|---|
| Sin alinear | **25,60** | 24,02 | 1,5 mm |
| Alineando | 21,17 | 25,31 | 1,5 mm |

Tiempos en esta máquina (4 núcleos), incluida la lectura de las fotos. La alineación se lleva la mayor parte: 5,2 de 7,1 s.

**¿Compensa corregir la deriva? Sí.** Sin corregir, cada foto sigue nítida, pero las letras se parten donde se juntan dos fotos: las de
1,5 a 8 mm se aciertan al 90–99 % y las de 12 mm, que cruzan más juntas, al 62 %.

### Lo que no mejora o falta por saber

- **La posición absoluta no se arregla.** Alinear pone las fotos de acuerdo entre sí, no con la realidad: sin ajustar la cámara, el PSNR con
  deriva solo sube de 18,07 a 18,87. Con poses perfectas, alinear las mueve 0,6 mm de media y empeora ese PSNR 4,4 dB.
- **El ajuste de cámara de la medición tiene error propio** (con poses perfectas baja de 25,60 a 24,02): no leer diferencias de menos de 1–2 dB.
- **La forma sigue siendo la de la malla.** Los cantos redondeados se ven igual, y en la caja pequeña el dibujo se dobla en las esquinas.
- El 6 % del área no la ve ninguna foto y conserva el color por vértice.
- `suavidad` (0,003 / 0,01 / 0,03) casi no cambia nada: se queda en 0,01.
- La letra mínima es algo optimista: el lector sabe qué palabra busca y admite que esté desplazada hasta 4 mm.
- La escena no tiene reflejos, brillo de pantalla ni obturador rodante, y la deriva real no es independiente en cada foto.
- **Sin medir:** memoria y tiempo en el iPhone. Con un atlas de 8192 lleno, solo los búferes del atlas ocupan unos 0,9 GB (calculado);
  con 4096, unos 0,2 GB. Tampoco se ha probado una habitación entera: no cabrá a resolución de foto y bajará la densidad de todo por igual.

### Funciones para Swift

En `core/include/textura.h`, ya añadido a `module.modulemap`. Código en `core/src/textura_ffi.rs`; `ffi.rs` no cambia.

```c
int32_t esc_textura_exportar(const char *dataset, const float *posiciones, const uint8_t *colores, uint64_t n_vertices,
                             const uint32_t *indices, uint64_t n_triangulos, EscTexturaOpciones opciones,
                             const char *glb, const char *usdz, EscTexturaProgreso progreso, void *usuario,
                             EscTexturaInforme *informe, char *error, size_t error_len);
```

- 0 = bien, 1 = cancelado, -1 = error con mensaje. Es bloqueante: llamar fuera del hilo principal. `progreso` llega desde varios hilos.
- La malla sale de `esc_mesh_positions`, `esc_mesh_colors` y `esc_mesh_indices`; vale cualquiera, también simplificada con triángulos grandes.
- Opciones a cero = atlas 4096, JPEG 85, `detalle` 1. **Para fotos de 12 MP: `max_lado` 8192 y `detalle` 0,5.**
- **USDZ para iPhone:** pasar una ruta en `usdz`. Lo escribe Rust, sin SceneKit, y se comparte o se abre con AR Quick Look. iOS no abre GLB de
  forma nativa: el GLB es para Blender, web y Android.
- Desde Rust: `textura::texturiza` (en memoria) y `textura::exporta` (a ficheros).

Comprobado: el GLB pasa el validador de Khronos sin errores ni avisos y el USDZ se abre con la biblioteca de Pixar. **No** se ha abierto en
AR Quick Look ni se ha pasado el control ARKit de Apple.

### Qué necesito de la sesión principal

1. **Guardar fotos también en el modo «LiDAR».** `LiDARScanSession.swift:49` solo crea el grabador si `recordKeyframes`; sin fotos no hay textura.
2. Conectar la función al terminar el escaneo y sustituir el botón USDZ de `MeshViewer.swift`, que hoy exporta color por vértice.
3. Un escaneo real de una pantalla con texto, para medir deriva, memoria y tiempo en el iPhone.

### Cómo funciona y de dónde sale

1. Alinea cada foto contra la media de las demás, de gruesa a fina (idea de Zhou y Koltun 2014), e iguala la exposición.
2. Elige una foto por zona según resolución real, ángulo, nitidez y visibilidad; descarta las que discrepan (reflejos).
3. Corta la malla en trozos casi planos, los encaja en el atlas y pinta cada texel con la foto completa. Solo mezcla junto a las fronteras.
4. Reparte por la malla el salto de color de cada costura. Baja la resolución donde la foto es lisa.

| Referencia | Licencia | Uso |
|---|---|---|
| [MVS-Texturing](https://github.com/nmoehrle/mvs-texturing) | BSD-3 (su optimizador `gco`, solo investigación) | Ideas: elección de foto y nivelado. Sin código |
| [xatlas](https://github.com/jpcy/xatlas) | MIT | Idea del troceado por normales. Sin código |
| [OpenMVS](https://github.com/cdcseacave/openMVS) | AGPL-3 | Nada |
| [zune-jpeg](https://github.com/etemesi254/zune-image), [jpeg-encoder](https://github.com/vstroebel/jpeg-encoder) | MIT/Apache-2.0 (la segunda, además, IJG) | Dependencias nuevas: leer y escribir JPEG |

Aviso: `zune-jpeg` 0.5.15 devuelve basura, sin dar error, con los JPEG de tablas optimizadas de `jpeg-encoder`. Por eso se escribe JPEG
básico, un 3,5 % más grande. Se ha detectado con ficheros propios; con los del iPhone está por comprobar.

Repetir: `ESC_TEXTURA_DIR=/tmp/tx CASO=deriva ANCHO=1920 cargo test --release --test textura_texto medir -- --ignored --nocapture`
