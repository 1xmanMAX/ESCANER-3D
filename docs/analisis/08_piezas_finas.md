# Piezas finas y LiDAR de móvil: trabajos revisados (diciembre de 2026)

| Trabajo | Qué aporta | Estado para la app |
|---|---|---|
| [PromptDA «Small-Transparent»](https://huggingface.co/depth-anything/prompt-depth-anything-vits-transparent) | Nuestro modelo, afinado con LiDAR de iPhone simulado; Apache-2.0 | **En uso para objetos**; en habitaciones reales empata con el normal |
| [PromptDepthAnything++](https://arxiv.org/abs/2412.14015) | Admite puntos de profundidad con cualquier patrón | Código y pesos anunciados, sin publicar |
| [FlowSplat](https://arxiv.org/abs/2611.41893) | Gaussianas a partir de 2-12 fotos con pose | Sin código. 7-22 GB en una B200, fotos de 256×448 |
| [AGS-Mesh](https://arxiv.org/abs/2411.19271) | Filtra la profundidad del iPhone por acuerdo de normales (10°) para guiar el splat | Candidato para la guía de Brush |
| [TSDF direccional](https://arxiv.org/abs/1908.05146) | Seis distancias por vóxel: las dos caras de una pieza no se pisan | Más del doble de lento, y aquí falla la profundidad, no la fusión |
| [CurveFusion](https://arxiv.org/abs/2107.05284) | Esqueletos para cables y patas, buscando lo que el TSDF no explica | Segundos por bloque: posible paso final |
| [SwiftNDC](https://arxiv.org/abs/2602.22565) | Corrige la profundidad de cada foto y la filtra por reproyección entre fotos | Candidato: usa varias fotos, que es lo que falta |
| [M2Depth](https://arxiv.org/abs/2608.20788), [MetricAnything](https://arxiv.org/abs/2601.22054) | Estéreo con previo monocular; modelo métrico general | El segundo es demasiado grande (326 M parámetros o más) |

Los cuatro trabajos de profundidad (PromptDepthAnything++, SwiftNDC, M2Depth y MetricAnything) no miden piezas de menos de
5 cm. Slender3D (AAAI-26) trata justo de esto, pero su web no dejó leerlo.

Siguiente paso propuesto: contrastar la profundidad entre fotos vecinas antes de fusionar, para que una pata vista por unas
fotos no la borren otras.
