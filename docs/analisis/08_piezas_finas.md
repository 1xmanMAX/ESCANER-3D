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

## Enlaces revisados el 2026-12-25

| Trabajo | Qué aporta | Estado para la app |
|---|---|---|
| [MDA](https://biansy000.github.io/mda-site/) | La red propone 4 profundidades por píxel y elige una, en vez de promediar objeto y fondo: menos píxeles voladores | Modelo de 1.360 M parámetros, inviable. La cabeza de salida sí se podría llevar a PromptDA-S, con entrenamiento en GPU. No arregla lo que la red no ve |
| [ZIPP](https://github.com/xth430/zipp) | Afina poses y puntos en segundos | Código MIT; pesos CC BY-NC; CUDA. Medido y descartado: `ajuste_conjunto` con LiDAR gana en las cinco escenas simuladas (docs/coordinacion/alineado.md) |
| [GAIN-GS](https://github.com/SaintExup3ry/GAIN-GS) | A qué objeto pertenece cada gaussiana, también las tapadas | No mejora la forma. Licencia de Inria, no comercial: solo ideas. Parte de 30.000 pasos con CUDA y de máscaras ya hechas. En evaluación: votar la malla con las máscaras de las fotos para recortar un objeto que toca a otro |
| [EViL](https://fhahlbohm.github.io/evil/) ([artículo](https://arxiv.org/abs/2612.39566)) | Coloca gaussianas donde el error 3D es mayor: +0,4 dB (Mip-NeRF 360) y +1,1 dB (Zip-NeRF) sobre 3DGS-MCMC | Apache-2.0, pero CUDA y casi el doble de lento, porque entrena un segundo modelo para localizar el error. En prueba, versión propia: llevar el error a 3D con la profundidad que ya tenemos y acumularlo en vóxeles. También serviría para señalar qué volver a escanear |
