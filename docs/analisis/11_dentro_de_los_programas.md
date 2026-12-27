# Dentro de los programas de reconstrucción 3D: qué paso marca la diferencia

27-12-2026. Programas ejecutados aquí, con nuestras mismas fotos y poses, cambiando **un solo paso cada vez**. Lo leído y no medido está en los anexos: [empresas](11_anexo_empresas.md), [datos](11_anexo_datos.md) y [redes](11_anexo_redes.md).

## En corto

- **Lo que nos separaba de OpenMVS con solo fotos eran dos cosas nuestras, y las dos se suman.** Tirábamos superficie buena al fundir y medíamos mientras las poses aún se movían. En `camera`, el peor objeto: de 58,7 a 76,7 % de superficie a menos de 2 mm. OpenMVS da 77,1 %, con 2,5 veces más error de forma.
- **Colocar las fotos no es el problema.** COLMAP y GLOMAP quedan donde nuestro motor, a unas centésimas de milímetro.
- **Las mallas de tetraedros (OpenMVS, AliceVision) no miden más: tapan.** Con los mismos mapas, nuestra fusión tiene menos de la mitad del error.
- **Refinar la malla con las fotos** (OpenMVS) no aportó nada en este objeto.

## Cambios, por beneficio y esfuerzo

| # | Cambio | Medida nuestra (solo fotos, % a 2 mm) | Precio | Dónde | Licencia |
|---|---|---|---|---|---|
| 1 | **Fusión nueva**: no descartar por parecido lo que las vecinas confirman, y que cuente con poco peso | `camera` 58,7→71,2 · `jeep` 83,0→86,0 · `cabin` 80,1→81,5 · `audi` 87,4→88,2 | Forma entre 0,01 y 0,13 mm peor; en `cabin`, el área a más de 5 mm pasa de 0,6 a 1,6 % | `core/src/densa/mod.rs` (`Fusion::OBJETO`, de «Paredes») | Nuestro |
| 2 | **Volver a medir con las poses corregidas** | *(midiéndose)* | Casi el doble de tiempo. Con LiDAR empeoraba (80,2→76,1, medido por «Paredes»): solo sin guía | `densa/mod.rs` (`repite`, ya escrito, apagado) | Nuestro |
| 3 | **Premiar los planos que siguen a sus vecinos**, solo donde falta dibujo | *(midiéndose)* | – | `densa/plano.wgsl` | Nuestro; idea publicada |
| 4 | **LiDAR como relleno**: solo a más de 2,5 cm de lo medido con fotos, y con las poses corregidas antes | Sin medir. Es lo que documenta Pix4D para iPhone | – | `densa/relleno.rs` | Idea pública |
| 5 | **Escala del LiDAR de cerca**: +1,0 % largo entre 12 y 74 cm, según ARDepthLimits (un solo iPhone 17 Pro) | Sin medir en nuestro aparato; hace falta una pieza conocida | Una prueba del usuario | Calibración | Datos CC BY 4.0 |

**No copiar, con datos:** el mallado de AliceVision, el refinado de malla de OpenMVS, el parche menor, más vueltas de búsqueda y los filtros de fusión aún más sueltos (dan segundas capas).

## 1. Cómo se ha medido

- Objetos de ajuste de MobileBrick: `camera`, `audi`, `cabin` y `jeep`, 1008×756, poses con la deriva de siempre. La verdad es el modelo exacto de las piezas. Los reservados no se han tocado.
- Todo pasa por `comun.py`. Además se mira **lo que flota** (malla a más de 5 mm del modelo) y las **segundas capas** (otra superficie a 2,5–12 mm mirando al mismo lado, frente a las que tiene el propio modelo). Hace falta: el porcentaje a 2 mm sube también con cáscaras dobles.
- Todo en procesador, así que los tiempos no son los del iPhone.
- Son pocos objetos. Donde pone «un objeto», no es una regla general.

## 2. Un paso cada vez (`camera`, solo fotos)

| Mapas de profundidad | Fusión y malla | a 2 mm | a 5 mm | Forma | Flota |
|---|---|---|---|---|---|
| Nuestros | Nuestra, como estaba | 58,7 % | 73,6 % | 0,83 mm | 0,5 % |
| Nuestros | Nuestra, nueva | 71,2 % | 86,3 % | 0,90 mm | 0,9 % |
| Nuestros, poses corregidas antes | Nuestra, como estaba | 71,0 % | 85,0 % | 0,87 mm | 1,4 % |
| **Nuestros, poses corregidas antes** | **Nuestra, nueva** | **76,7 %** | **88,3 %** | **0,93 mm** | 1,5 % |
| Nuestros | OpenMVS | 74,3 % | 89,1 % | 2,54 mm | – |
| Nuestros | AliceVision | 64,3 % | 79,0 % | 2,69 mm | – |
| OpenMVS | Nuestra, como estaba | 72,3 % | 87,7 % | 0,79 mm | – |
| OpenMVS | OpenMVS | 77,1 % | 88,8 % | 2,40 mm | 17,5 % |
| OpenMVS | OpenMVS + refinado | 75,9 % | 88,8 % | 2,35 mm | – |

Con «nuestra, como estaba», los mapas de OpenMVS entraron sin nuestro filtro de parecido: su confianza no es comparable con la nuestra. MVE completo (otro objeto, `cabin`, con las poses exactas): 78,6 % a 2 mm y 2,29 mm de forma.

### Los filtros de la fusión, uno a uno

`coste_max` = 0,6 estaba así desde la primera versión y nunca se había barrido. Descarta un punto si las fotos no se parecen lo bastante, aunque varias vecinas midan lo mismo. Donde falta dibujo, el parecido siempre es bajo.

| Cambio (`camera`) | a 2 mm | Forma | Segundas capas (modelo: 4,3) |
|---|---|---|---|
| Ninguno | 58,7 % | 0,83 mm | 1,7 % |
| `coste_max` 1 | 68,7 % | 0,89 mm | 3,0 % |
| y pesos 1·1·1 | 72,3 % | 0,96 mm | 4,5 % |
| y además margen 0,01, desvío 2 y peso mínimo 0,2 | 75,5 % | 1,11 mm | **6,0 %**: descartado |
| La versión de «Paredes» | 71,2 % | 0,90 mm | 3,7 % |

### Los mapas, píxel a píxel

Parte de los píxeles del objeto a menos de 2 mm de la profundidad exacta (`camera`, 27 fotos de 53):

| | Todo | Liso | Medio | Con dibujo |
|---|---|---|---|---|
| Nuestros | 54,9 % | 52,4 % | 42,8 % | 59,9 % |
| Nuestros, poses corregidas antes | **60,4 %** | **55,4 %** | **50,2 %** | 65,2 % |
| OpenMVS | 56,1 % | 20,5 % | 48,9 % | **67,0 %** |

OpenMVS casi no mide lo liso: solo tiene dato en el 38 % de esos píxeles. Lo demás lo cierra la malla, y de ahí su error de forma.

Ajustes de búsqueda probados con 20 fotos (partida: 58,6 %):

| Cambio | Todo | Liso | Con dibujo |
|---|---|---|---|
| Ninguno | 58,6 | 55,0 | 63,2 |
| Parche 9×9 en vez de 11×11 | 57,2 | 49,7 | 63,0 |
| Más vueltas (8 y 6) | 58,7 | 54,6 | 63,3 |
| 2 vecinas en vez de 3 / 5 en vez de 3 | 57,3 / 58,7 | 54,9 / 53,6 | 61,9 / 63,4 |
| Menos peso a la consistencia (0,05) | 56,0 | 55,4 | 61,3 |
| Premio a seguir a los 4 vecinos | 58,8 | 62,8 | 62,4 |

## 3. Colocar las fotos

Error medio de cámara con la escala encajada, y tiempo, a 1008 px:

| Objeto | Nuestro | COLMAP | GLOMAP |
|---|---|---|---|
| `camera` | 1,34 mm · 194 s | 1,33 · 354 s | 1,33 · 353 s |
| `audi` | 2,02 · 83 s | 1,98 · 69 s | 2,00 · 67 s |
| `cabin` | 0,89 · 97 s | 0,92 · 57 s | 0,93 · 59 s |
| `jeep` | 1,59 · 131 s | 1,60 · 228 s | sin medir |

Los tres colocan todas las fotos. Que coincidan tanto sugiere que ese milímetro o dos sea de las poses de referencia, no de los programas.

## 4. Una sala

*(midiéndose)*

## 5. Motores completos que caben en el iPhone

| Motor | Licencia | ¿Sin CUDA? | Qué costaría | Opinión |
|---|---|---|---|---|
| **COLMAP + GLOMAP** (colocar) | BSD-3 | Sí | Hecho: `scripts/build-colmap-ios.sh`. 37 MB de biblioteca; un ejecutable con ella, 12,2 MB | *(midiéndose)* |
| **MVE** (colocar, profundidad y malla FSSR) | BSD-3, salvo `sceneupgrade` (GPL-3, fuera) | Sí, entero | Poco: pide libjpeg, libpng y libtiff, sustituibles. Sin mantenimiento activo que hayamos visto | **El mejor candidato** a segundo motor completo |
| **AliceVision** (Meshroom) | MPL-2.0 | Colocar y mallar, sí; **la profundidad, solo CUDA** | Alto: Boost, OpenImageIO, Geogram, CoinUtils, Clp, LEMON, Assimp, Alembic… | No: lo que podríamos usar no gana al nuestro |
| **OpenMVS** | **AGPL-3.0** | Sí | Medio | Enlazarlo obligaría a publicar la app entera bajo AGPL, e incluso así encaja mal con las condiciones de la App Store. Solo para comparar en el ordenador. Lectura nuestra, no consejo legal |
| **OpenMVG** (colocar) | MPL-2.0 | Sí | Medio | No aporta sobre COLMAP |
| **PoissonRecon** (malla) | MIT | Sí | Bajo | Cierra huecos inventando; como opción, no de fábrica |

De las redes de emparejado, `sift-lightglue` de COLMAP (45,8 MB) no se ha metido: no hemos encontrado una licencia clara de ese fichero. LoMa (MIT y Apache) es la alternativa con licencia declarada.

## 6. Lo que no se ha hecho

- hloc, Pixel-Perfect SfM, Open3D y una red multivista reciente no se han ejecutado. Los tres primeros tocan sobre todo la colocación, que no es lo que falla.
- La densa de COLMAP pide CUDA; no se ha probado.
- Negro, brillo y piezas finas no tienen aquí una prueba propia: ningún conjunto público junta LiDAR de iPhone, escáner fiable y esos materiales. Hace falta grabarlo.
- Fuera por decisión del usuario pendiente: ScanNet++ v2 (pide registro).
