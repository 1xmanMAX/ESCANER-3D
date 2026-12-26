# Escaneo virtual

Modelos 3D conocidos → «fotos» y profundidad exacta con Blender → LiDAR simulado (`ml/escdepth/lidar_sim.py`) →
el mismo núcleo Rust de la app → error en mm contra el original.

```bash
pip install bpy numpy pillow scipy                       # Blender, Python 3.13
python renderizar.py pieza capturas/pieza --distancia 0.6
(cd ../../core && cargo rustc --release --lib --crate-type cdylib)
python reconstruir.py capturas/pieza --voxel 0.0025 --nucleo ../../core/target/release/libescaner_core.so \
  --promptda-repo PromptDA --ckpt prompt-depth-anything-vits-transparent.ckpt
python comparar.py capturas/pieza --foto 3
```

48 fotos por objeto. Silla, gnomo y elefante son de Poly Haven (CC0); la pieza la modela `renderizar.py`.

| Error medio (mm) | Pieza 30 cm | Gnomo 60 cm | Elefante 11 cm | Silla en habitación |
|---|---|---|---|---|
| LiDAR solo | 2,35 | 6,63 | 1,77 | 8,23 |
| PromptDA como estaba | 4,07 | 49,36 | 1,99 | 10,49 |
| + quitar lo que el LiDAR no respalda | 3,22 | 10,05 | 1,85 | 10,17 |
| + alineado al LiDAR | **1,91** | 7,83 | **1,64** | **5,60** |
| + pesos «transparent» (la app los usa para objetos) | 1,99 | **5,89** | 1,67 | **4,64** |
| Profundidad y poses perfectas (límite del núcleo) | 0,34 | 0,70 | 0,63 | 1,43 |

Con la fusión de docs/coordinacion/precision.md (2026-12-25), error medio en mm y superficie cubierta a 1 cm:

| | Pieza | Gnomo | Elefante | Silla en habitación | Silla al aire libre |
|---|---|---|---|---|---|
| LiDAR solo | 2,13 · 98 % | 4,75 · 95 % | 1,83 · 100 % | 6,12 · 50 % | 6,27 · 56 % |
| PromptDA alineado | 1,59 · 100 % | 4,50 · 94 % | 1,67 · 100 % | 4,49 · 69 % | **6,34** · 72 % |
| + confianza del LiDAR | 1,56 · 100 % | 3,93 · 96 % | 1,76 · 100 % | 4,35 · 76 % | 7,45 · 71 % |
| **0.9.0: + sin píxeles voladores, LiDAR solo** | 2,12 · 98 % | 4,39 · 95 % | 1,85 · 100 % | 5,20 · 60 % | 5,91 · 63 % |
| **0.9.0: foto + LiDAR** | **1,55 · 100 %** | **3,92 · 96 %** | 1,77 · 100 % | **4,30 · 76 %** | 7,44 · 71 % |

- Candidato sin incluir: rescatar profundidad de la red cuando al menos 3 de 8 fotos vecinas la apoyan y más del doble de las que ven a
  través. Sube las patas de la silla del 57 al 73 % a 1 cm, pero está medido sin la confianza del LiDAR y no en la app.
- «Alineado al LiDAR» exige hacer antes «Comprobar el LiDAR con una cinta métrica»: aquí el LiDAR simulado no tiene error
  constante; el real puede tenerlo.
- Con los pesos «transparent» el gnomo pasa de cubrir a 5 mm el 40 al 75 %, y la silla a 1 cm del 63 al 70 %. Se afinaron con un
  LiDAR simulado parecido al de aquí, que puede favorecerlos: en 36 fotos reales de habitaciones empatan con los normales (14,9 y
  15,0 mm) y pierden algo en bordes. Por eso la app lleva los dos: objetos (vóxel de 5 mm o menos) y espacios.
- Las piezas finas aún se pierden en parte. En lo que mide menos de 5 cm, los pesos anteriores acertaban el 27 % de los píxeles y
  veían el fondo en el 40 %. Con profundidad perfecta y deriva de poses se recupera el 99 %: falla la entrada, no la fusión.
- Probado y descartado: creer menos «aquí no hay nada» junto a los bordes. Salva patas (hasta el 80 %), pero engorda los objetos
  pequeños (elefante 1,67 → 2,09 mm) y no pasa la prueba de la esfera.
- No subir el peso mínimo de la malla para quitar motas: con 1,5 desaparecían las paredes de la habitación.
- Límites: ruido del LiDAR y deriva de poses (3 mm, 0,1°) simulados; PromptDA en PyTorch, no en Core ML; 48 fotos sueltas, no un
  escaneo continuo. No sustituye a probar con un iPhone.

## Modelos complejos (2026-12-26)

Modelos de muestra de Khronos que no se habían usado para nada, en habitación, 48 fotos, 3 mm de deriva. Forma: error medio en mm · cubierto a 5 mm.
`complejos.py` (0.9.1 y 0.9.4) y `relieve_app.py` (los pasos de la app; la red es PromptDA en PyTorch).

| | 0.9.1 | 0.9.4 | + afinar | IA y fotos + afinar |
|---|---|---|---|---|
| Casco de piloto | 3,50 · 64 % | 3,29 · 63 % | 2,38 · 76 % | **1,45 · 78 %** |
| Cámara con trípode | 3,85 · 59 % | 2,94 · 60 % | 2,62 · 68 % | **1,99** · 64 % |
| Dragón | 4,14 · 61 % | 3,63 · 68 % | 3,14 · 74 % | – |
| Coche de juguete | 2,60 · 76 % | 2,52 · 88 % | 2,31 · 91 % | – |
| Casco futurista | 3,61 · 72 % | 2,67 · 74 % | 1,98 · 81 % | – |

- **Con poses exactas el error es casi el mismo** (casco de piloto 3,22 y 3,23): el límite es la profundidad del LiDAR, no la alineación.
- Vóxel de 3 mm: cubre algo más, pero el error medio sube en cuatro de los cinco. No va por defecto.
- Relieve (`relieve.py`, con el LiDAR de cada foto como entrada de la red): ajustado con el casco de piloto. Frente a «LiDAR + afinar»: 2,27 → 1,33;
  sin usar para ajustar, cámara 2,57 → 1,50, dragón 3,01 → 1,91 y coche 2,13 → 1,29. En la cámara y el coche cubría algo menos.
- Peso de la guía suelta 0,03 → 0,06, elegido después con la cámara: 1,50 → 1,65 mm, y de 64 a 68 % cubierto. Falta repetirlo en los demás.

### Aplanar en modo objeto y corregir por objetos (2026-12-26)

| Error de forma medio (mm), malla del LiDAR | Antes | `aplanar_objeto` | `elementos` |
|---|---|---|---|
| Escritorio | 3,20 | 2,35 | **2,24** |
| Dragón | 3,62 | **5,43** (empeora) | 3,62 |
| Casco futurista | 2,68 | 3,01 (empeora) | 2,67 |
| Casco de piloto | 3,29 | 3,30 | 3,30 |
| Coche | 2,51 | 2,46 | 2,52 |

- `aplanar_objeto` no se activa: además aplasta los cables (con relieve, del 64 al 37 %).
- `elementos` confundía la cámara antigua (seguridad 0,63) con una pantalla y la empeoraba de 1,99 a 2,83 mm. Ahora pide que las máscaras dibujen un
  rectángulo sobre el plano (pantallas, 1,02 o más; la cámara, 0,89 como mucho; mínimo 0,96) y no la toca.
- Tras `relieve` + afinar, `elementos` ya arregla la tapa del portátil (del 42 al 100 % cubierto, giro de 1,8 a 1,1°). Sobre la malla del LiDAR con poses de
  ARKit, no (26 %).
