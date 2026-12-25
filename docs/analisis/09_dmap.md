# DMap: qué hace y qué versión nos sirve con LiDAR

Repositorio [cvg/dmap](https://github.com/cvg/dmap) (ETH, Google y Microsoft, 2026). Código Apache-2.0. Los pesos no permiten uso
comercial, así que no se pueden usar. Es solo para CUDA (`reconstruct.py:707` se niega sin ella).

Leído: `pipeline` (parejas, reconstrucción, escena, presets), `ba` entero, la profundidad con poses fijas (`depth`), las
fórmulas y la política de región de confianza de `dsolve`. Del emparejador, la estructura y qué entrega. Del generador de
código para GPU, solo qué calcula. No se ha ejecutado nada de DMap.

Rutas abreviadas: `P/` = `src/dmap/pipeline/`, `B/` = `src/dmap/ba/`, `D/` = `src/dmap/depth/`, `S/` = `dsolve/src/dsolve/`.

## En una página

1. Una red (LoopMap, Pi4 o VGGT-Ω) da poses, focal, profundidad y su confianza de una pasada.
2. Con esa geometría se eligen parejas de fotos.
3. Otra red empareja cada píxel de una foto con las otras. Una tercera (la de RoMa) afina el emparejamiento.
4. Un ajuste denso corrige a la vez poses, cámaras y **una profundidad por celda de cada foto**.
5. Opcional: con las poses fijas se resuelve la profundidad con su incertidumbre, se mezcla con la de la red y se funde.

Lo que hace preciso el resultado es el paso 4: la profundidad no se da por buena, se mueve junto con las poses. Es justo lo que
le falta a `alinear_fotos.rs`, que corrige poses contra una malla fija. Si la malla está deformada, la pose se adapta a ella.

## Flujo de datos

| Etapa | Entrada → salida | Dónde |
|---|---|---|
| Red principal | fotos → pose cámara→mundo, K, profundidad, confianza, rasgos | `P/scene.py:792` |
| Parejas | geometría inicial → (origen, destino) | `P/edges.py:783` |
| Emparejado | rasgos → destino en [−1, 1] y certeza por celda | `matcher/decode.py` |
| Afinado | pasos 4, 2 y 1 sobre la foto | `matcher/refiner.py`, `config.py:64` |
| Filtro de ida y vuelta | borra lo que no regresa a menos de 3 px | `P/edges.py:86` |
| Ajuste | emparejamientos + profundidad inicial → poses, K, profundidad | `S/dense/_problem.py:89` |
| Registro | fotos con pocas coincidencias buenas, fuera | `P/reconstruct.py:371` |

El ajuste usa una celda de cada 4 píxeles del lienzo del emparejador (`config.py:63`), con las coordenadas en píxeles de la foto original.

## Incógnitas

- **Pose** cámara→mundo, con perturbación por la derecha: R ← R·Exp(ω), t ← t + R·τ (`S/geometry/manifolds.py:334`).
- **Cámara**: una focal compartida por defecto. En el uso normal también centro óptico y distorsión.
- **Profundidad**: el *inverso* α = 1/z de cada celda de la foto de origen, a lo largo del rayo de su píxel, con α ≥ 1e-6
  (`_problem.py:133`). En el ajuste conjunto el paso es aditivo en α. El *logaritmo* de α solo se usa en la fase con poses fijas
  (`B/presets.py:196`). Es un matiz que se suele contar mal.
- **Escala** logarítmica s de cada foto, para la profundidad de la red.

Cada punto pertenece a una sola foto. No hay puntos 3D compartidos: si dos fotos ven lo mismo, hay dos profundidades, y las
une que cada una proyecta en la otra. Por eso la matriz de profundidades es diagonal y eliminarla es barato.

## Residuos

**Reproyección** (`S/factors/objectives/reprojection.py:195`), por celda y foto destino, en píxeles:

    X = R_ts·rayo(u) + α·t_ts          r = π(X) − u_emparejado

- Se usa el punto homogéneo (rayo + α·t), que no se dispara cuando α → 0.
- Vale si z de origen > 1e-3, z de destino > 1e-4 y cae dentro de la foto (`S/dense/_options.py:74`).
- Peso: certeza / número de parejas de la foto de origen (`_problem.py:154`). Certeza menor de 0,05 → 0 (`B/presets.py:110`).

**Tendencia de profundidad** (`depth_prior.py:66`): r = −log(z_red) − s − log(α). Peso: la confianza dividida por su mediana
y limitada a 5 (`B/inputs.py:49` y `:920`). Cauchy de 0,3 (`_options.py:24`): muy floja, solo manda donde no hay parejas. Con s libre, corrige la
forma y no la escala.

No hay término de brillo ni término entre las profundidades de dos fotos. Todo entra por los emparejamientos de la red.

## Pesos robustos y etapas

Cauchy: ρ(s) = a²·log(1 + s/a²), peso 1/(1 + s/a²) (`S/factors/loss.py:381`). Con tope: a partir de él, coste constante y peso 0
(`loss.py:408`).

| Etapa | Escala | Tope | Vueltas |
|---|---|---|---|
| Piloto | 2 px | sin tope | 20 |
| 2 | 0,5 px | 10 px | 20 |
| 3 | 0,5 px | 5 px | 40 |

Constantes en `config.py:86` y `_options.py:80`. Los bancos de pruebas del artículo usan solo Cauchy de 2 px y 20 vueltas.

Detalles que importan:
- Una observación no válida **cuesta el techo**, ρ(25a²) o el tope (`loss.py:393`). Si costara 0, al ajuste le saldría a cuenta
  sacar puntos de la foto.
- Cada etapa empieza la región de confianza de cero, desde la solución anterior (`_options.py:101`).
- Con centro óptico o distorsión libres, 5 vueltas con el centro fijo y luego todo (`B/presets.py:121`).

## Cómo se resuelve

- Levenberg-Marquardt copiado en comportamiento de Ceres: radio inicial 1e4, acepta si la bajada real es > 1e-3 de la prevista, 5
  pasos malos seguidos y para, sin parar por mejora pequeña (`_options.py:33`).
- Al aceptar, radio / max(1/3, 1 − (2ρ − 1)³). Al rechazar, radio / v y v se dobla (`S/solver/trust_region.py`, `_decide`).
- Escala de Jacobi fija por etapa: s = 1 + √h (`S/solver/lm.py:30`).
- Amortiguación aparte para la profundidad, 1e-4 (`config.py:93`).
- Schur: cada α se elimina con un escalar, 1/(h + 1e-12) (`lm.py:16`). Queda un sistema denso de poses y cámaras.
- Cholesky de 64 bits. Desde 1.024 incógnitas (`S/solver/linear.py`), factor de 32 bits con dos correcciones, y vuelta a 64
  bits si el error relativo pasa de 1e-14.
- Un paso que lleva a un punto con derivadas no finitas se deshace (`trust_region.py`, `undo`).

**Referencia fija (gauge).** Primera pose clavada, y en el modo «con escala» también una componente de la distancia
(`B/presets.py:133`). Por defecto, solo la pose (`config.py:92`). Es una referencia arbitraria: DMap no sabe metros.

## Cómo elige parejas

`LeverageRule` (`P/edges.py:747`):
1. Solape: 12×16 puntos de i llevados a j. Cuenta el que cae dentro y con la misma profundidad al 10 % (`edges.py:493`).
2. «Resistencia efectiva» de cada pareja en el grafo: alta si es de las pocas que unen dos zonas (`edges.py:692`).
3. Muestrea 12 por foto (`config.py:60`), con ruido de Gumbel sobre el logaritmo de esa nota, en los dos sentidos.
4. Une los grupos sueltos con las parejas de más solape (`edges.py:602`).
5. Tras emparejar, borra las parejas con menos de 16 celdas buenas, pero deja al menos una por foto (`config.py:53`).

En vídeo: 30 fotos ancla repartidas, todas entre sí; el resto, con sus 8 anclas más próximas y ±2 en el tiempo
(`P/view_graph.py`).

## Profundidad con poses fijas e incertidumbre

- Cada celda es un problema suelto con su propia región de confianza, 40 vueltas (`B/presets.py:180`). El resultado no depende
  de cómo se repartan en lotes.
- Devuelve la curvatura en log-profundidad, H, y la suma de residuos B. σ = 1/√H es **condicionada a las poses**: no incluye
  su error (`S/runtime/solution.py:176`).
- Calibrado sin verdad: 100.000 píxeles, 4 vecinas cada uno, se comparan profundidades entre fotos y se ajusta una ley de
  potencias que hace que las diferencias normalizadas tengan desviación 1 (`D/calibrate.py:98` y `:317`).
- Escala de la red por foto: mediana de log(z) − log(z_red) donde σ < 1 % (`D/prior_scale.py`).
- Mezcla píxel a píxel, por mínimos cuadrados robustos con esos pesos, 5 vueltas (`D/blend.py:84`).
- Fusión por rayos (`D/kernels.py:91`): se queda con las 4 estimaciones más seguras, puerta de 3σ entre 5 y 25 %, descarta
  rasantes (coseno < 0,2) y lecturas con saltos > 2 %. Un píxel sin apoyo prueba 96 profundidades. Nada se mueve más de 0,3 en
  logaritmo (`D/fusion.py:46`).

## Cuando algo falla

- Fuera las fotos que no quedan unidas: primero por certeza > 0,75 en al menos 1/16 de las celdas, luego por celdas que
  reproyectan a menos del tope (`P/reconstruct.py:54`, `:191`, `:371`).
- Avisa y separa cámaras si las focales previstas difieren más del 15 % (zoom).
- Obturador rodante: repite el ajuste con 0, 25, 35… hasta 65 ms y se queda con el de menor coste (`B/presets.py:16`).
- Las funciones se niegan con un mensaje concreto en vez de seguir con datos malos.
- No hay ninguna comprobación de que el resultado sea mejor que el inicio con datos apartados.

## Qué sustituye a cada parte en el iPhone

| DMap | Nosotros |
|---|---|
| Poses y K de la red | ARKit (milímetros, 0,1°) y K de cada foto. K queda fija |
| Profundidad de la red, sin metros | LiDAR métrico con confianza, o PromptDA a su escala |
| Emparejador + afinado en GPU | Partimos a pocos píxeles: basta el gradiente de la foto, de gruesa a fina |
| Una α por celda | Rejilla de 13×10 correcciones: el error del LiDAR es suave, y así pesa mucho menos |
| Escala s por foto | Va dentro de la rejilla, con tendencia a 0 |
| Primera pose clavada | Tendencia de todas las poses a ARKit, y de las rejillas al LiDAR |
| Filtro de ida y vuelta | Misma superficie (tope geométrico), normales compatibles y sin cantos |
| Resistencia efectiva | Mitad por solape, mitad las más separadas con solape > 30 %, y puentes |
| Techo para lo no válido | Igual |
| — | Muestras de control: si el acuerdo no sube, no se aplica nada |

## Nuestra versión: `core/src/ajuste_conjunto.rs`

**Modelo.** La profundidad de la foto i es D_i(u)·exp(c_i(u)), con c_i bilineal en 13×10 nodos. Unas 1.900 muestras por foto: de
cada bloque de 5×5 píxeles, el de más gradiente que no toque un canto.

**Residuos**, de i a cada vecina j y al revés:
- Geométrico: s·z·(log z − log D_j(u') − c_j(u')), distancia punto-plano. s sale de la normal de j. Ruido: 1 mm + 0,25 % de z.
- Brillo normalizado (menos su media local, entre su contraste local). No nota exposición ni viñeteado. Se apaga si las dos
  fotos miran con más de 53° de diferencia.
- Tendencias: pose a ARKit (5 mm, 0,3°), nodos a 0 (1 %, menos fuerza donde el LiDAR se fía poco) y a sus vecinos (0,6 %).

**Referencia.** La escala la fijan el LiDAR y las posiciones de ARKit; el sitio y el giro globales, solo la tendencia a ARKit. Un error
común a todas las poses o a todo el LiDAR no se puede ver ni corregir.

**Etapas**: foto a 126 px (solo poses), 252 px y 504 px (poses y rejillas). Cauchy de 3, 2 y 1,5 veces el ruido con topes de 15, 8 y 6.

**Solución.** El término geométrico toca las rejillas de *dos* fotos, así que, a diferencia de DMap, la matriz de profundidades
no es diagonal por foto. Se elimina con Schur una versión que sí lo es (doblando la parte geométrica, para que siga siendo
definida positiva), y ese sistema acelera un gradiente conjugado sobre el exacto.

## Qué da, medido

Capturas virtuales con verdad exacta (`pruebas/escaneo_virtual/ajuste.py`): 48 fotos, deriva de 3 mm y 0,1°, LiDAR simulado. Ajustado con la
pieza y la silla en habitación; el resto no se usó para elegir pesos. La única excepción es el umbral de aceptación, que bajó del 2 al
1 % al ver que en el elefante rechazaba una corrección buena. «Forma» es el error de la malla tras encajarla en la verdad con
un giro y un desplazamiento. Orden: como está / solo poses / poses y profundidad / poses exactas.

| LiDAR solo | Objeto visto desde cada foto (mm) | Forma, media (mm) | Forma, p95 (mm) |
|---|---|---|---|
| Pieza (ajuste) | 2,89 / 0,90 / **0,37** / 0 | 1,77 / 1,80 / **1,70** / 1,78 | 4,95 / 5,01 / 4,95 / 4,98 |
| Silla en habitación (ajuste) | 5,07 / 1,46 / **0,57** / 0 | 5,08 / **4,96** / 4,98 / 5,08 | 14,5 / 13,7 / 13,8 / 14,2 |
| Elefante | 2,41 / 0,65 / **0,26** / 0 | 1,16 / **1,06** / 1,07 / 1,07 | 3,38 / 3,22 / 3,23 / 3,26 |
| Gnomo | 3,77 / 1,26 / **0,41** / 0 | 3,94 / **3,71** / 3,74 / 3,65 | 13,7 / 11,6 / 11,7 / 11,6 |
| Silla | 5,07 / 1,48 / **0,65** / 0 | 5,81 / 5,87 / **5,63** / 5,91 | 18,6 / 18,7 / 18,1 / 19,3 |
| Balde blanco | 2,98 / 0,99 / **0,59** / 0 | 3,69 / 3,61 / **3,58** / 3,70 | 8,3 / 7,6 / 8,1 / 7,6 |

| Foto + LiDAR | Objeto visto desde cada foto (mm) | Forma, media (mm) | Forma, p95 (mm) |
|---|---|---|---|
| Pieza (ajuste) | 2,89 / 1,47 / **0,76** / 0 | 0,99 / 1,11 / **0,95** / 0,99 | 2,6 / 2,7 / 2,5 / 2,5 |
| Silla en habitación (ajuste) | 5,07 / 2,86 / **0,88** / 0 | 4,03 / 4,10 / **3,94** / 3,95 | 11,4 / 11,8 / 12,0 / 11,3 |
| Elefante | 2,41 / 0,77 / **0,51** / 0 | 1,04 / 1,00 / **0,98** / 0,98 | 3,1 / 3,0 / 3,0 / 2,9 |
| Gnomo | 3,77 / 1,36 / **0,40** / 0 | 3,35 / **2,97** / 3,10 / 3,01 | 11,6 / 9,4 / 9,6 / 9,3 |
| Silla | 5,07 / 2,11 / **0,76** / 0 | 7,22 / 7,02 / **6,25** / 6,47 | 25,6 / 24,4 / 21,2 / 22,7 |
| Balde blanco | 2,98 / 1,36 / **0,63** / 0 | **3,09** / 3,36 / 3,18 / 3,08 | 8,1 / 7,5 / 7,9 / 7,5 |

- **Gana con claridad en las poses**: de 3,8 a 9,4 veces menos error, y siempre mejor que corregir solo poses. También baja el error suave de
  la profundidad: del 0,48-0,52 al 0,28-0,35 % con LiDAR y del 0,40-0,45 al 0,15-0,23 % con la red.
- **En la malla casi no se nota.** La forma mejora entre un 2 y un 13 % en 11 de 12 casos y empeora un 3 % en el balde con la red.
  Las poses *exactas* tampoco la arreglan: aquí el error de la malla viene de cantos redondeados y huecos del LiDAR, y fundir 48
  fotos ya promedia el error suave, que el simulador hace independiente en cada una.
- La superficie cubierta a 5 mm baja con LiDAR en la silla en habitación (41,3 → 39,2 %) y el gnomo (78,7 → 75,5 %); a 2 mm, en el gnomo (46,2 → 42,9 % y 48,4 → 47,0 %) y en el balde con la red (35,3 → 33,8 %).
- **Con 8 mm de deriva sí se nota en la forma**: elefante 1,46 → 1,07 mm, gnomo 4,37 → 3,71. Pero solo poses da lo mismo (1,05 y 3,70).
- Con fotos peores (exposición ±25 %, viñeteado, desenfoque y ruido) sigue ganando: pieza 2,89 → 0,76, silla en habitación 5,07 → 0,88,
  gnomo 3,77 → 0,72, balde 2,98 → 0,79 mm (LiDAR).
- Si el LiDAR tiene un error pegado a la superficie (4 mm, igual en todas las fotos; es una hipótesis), corrige poco: forma 2,35 →
  2,12 en la pieza, 4,39 → 4,07 en el gnomo y **3,80 → 3,83 en el balde**. Una pared blanca sin dibujo no da paralaje.
- Sin el término de brillo empeora mucho: 7,5 mm en la pieza, 13 en la silla. El geométrico solo no basta.
- Tiempo del ajuste: 0,9-4,8 s para 48 fotos con 4 núcleos compartidos, más 0,7-1 s de preparar las fotos.

**Conclusión.** Sirve para alinear fotos (textura y splats) y para derivas grandes. **No es la solución del balde deformado.** El
error que queda allí está en la profundidad de cantos y zonas lisas, que este ajuste no ve.

## Sin probar

- Nada se ha medido con un iPhone ni con fotos reales: brillos que cambian con el ángulo, enfoque, obturador rodante.
- No se ha comparado con `alinear_fotos.rs`, ni medido el efecto en la textura o los splats.
- Solo ajusta fotos clave. Para aprovecharlo hay que guardar su profundidad y volver a fundir, y repartir la corrección entre los
  fotogramas intermedios si también se funden.
- El sistema de poses es denso: el coste crece con el cubo del número de fotos. Medido con 48, no con cientos.

## Artículo (arXiv 2612.35478): qué falta por aprovechar

- **Hecho:** el ajuste conjunto de poses y profundidad (`ajuste_conjunto.rs`), que coloca las fotos.
- **En marcha:** su parte densa (3.4 y anexos B y C): una profundidad por píxel medida con las fotos, con su incertidumbre, y fusión por consenso
  (apoya la vecina que coincide dentro de 3 sigmas; mediana ponderada de las más seguras). Es lo que puede mejorar la forma donde hay
  dibujo; donde no lo hay debe seguir mandando el LiDAR.
- **Pendiente de grabaciones reales:** el obturador rodante. En TUM RGB-D su versión con esa corrección queda en 1,0-1,1 cm de error de trayectoria.
