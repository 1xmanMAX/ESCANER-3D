# Laboratorio: repetir escaneos reales y elegir configuración

## 2026-12-25 18:08 UTC · Listo para recibir grabaciones. Probado solo con grabaciones inventadas

**Resultado:** en 8 casos con verdad conocida, sin tocar la nota y con el núcleo ya unido a la principal, la configuración elegida queda de media a **0,06 mm**
de la mejor posible; la de la app, a 0,69 mm; una al azar, a 1,37 mm. En 6 de los 8 acierta la mejor y en uno (portátil, 5 mm) elige algo peor que la app
(1,03 frente a 0,95 mm). Con el núcleo anterior la ventaja era mucho menor. No cambiar un ajuste por una sola grabación ni por menos de un 15 % de nota.

```bash
cd core
cargo run --release --example laboratorio -- CARPETA_DEL_ESCANEO [OTRA …] [--salida DIR] [--ia DIR] [--fotos N] \
    [--config "nombre:voxel=0.005,objeto=1,prior=0.01"]…
cargo run --release --example laboratorio -- sintetico DIR              # escenas inventadas
cargo run --release --example laboratorio -- validar mesa 20 3          # notas contra error real: escena, deriva en mm, semilla
```

- **Entrada:** la carpeta con `datos-1.escrec`, `datos-2.escrec`…, o los ficheros en cualquier orden. Tolera el final cortado, registros
  estropeados y partes ilegibles, y lo dice.
- **Salida:** `tabla.csv`, y la malla (`.ply`) y el `.glb` con fotos de la mejor. Con varias grabaciones, también el puesto medio de cada configuración.
- Sin `--config` prueba la de la app y unas 17 variaciones de una en una (3 más con `--ia`). Claves: `voxel`, `objeto`, `caras` (`two_sided`), `cerca`
  (`nearer`), `refina` (0/1), `prior`, `inercia`, `conf` (baja/media/alta), `voladores`, `borrar`, `alcance`, `ia`, `alinear_ia`, `suaviza`. Lo que no se indica queda como en la app.
- **`--ia DIR`:** un `.npy` por registro `lidar`, en metros, `float32` o `float64` de (alto, ancho). El número del nombre es la posición del registro contando
  desde 0 en todo el escaneo (`00000.npy`). Se trata como en la app: `reject_unsupported` y, salvo `alinear_ia=0`, `align_to_lidar`.
- **Privacidad:** la carpeta de salida se crea con un `.gitignore` que lo ignora todo, y el del repositorio excluye `*.escrec`. Aun así, sacarla del repositorio.

## Cómo puntúa

Aparta 1 de cada 8 fotogramas LiDAR y no los funde. La malla se compara con ellos:

**nota = (falta + sobra) / 2 + 0,3 × % de superficie doble.** En milímetros; menos es mejor.

| Columna | Qué mide | Su trampa |
|---|---|---|
| `falta_mm` | De lo medido (solo confianza alta) a la malla. Donde no hay malla a menos de 3 cm cuenta 30 mm: **borrar lo difícil no gana** | Una malla rugosa o con varias capas siempre tiene algo cerca |
| `sobra_mm` | De la malla a lo medido; 30 mm donde el LiDAR ve a través | Usa también la confianza media: en cantos y rasantes solo hay esa |
| `cerca_mm`, `lejos_mm` | `falta` hasta 1 m y más allá | Lejos manda el ruido del propio fotograma apartado |
| `bruto_mm` | Lo mismo sin promediar ni recolocar | Mezcla ruido, deriva y forma |
| `cobertura_pct` | Parte de lo medido con malla a menos de 3 cm | La sube una malla gorda |
| `sin_comprobar_pct` | Malla que ningún fotograma apartado ve | De eso no se sabe nada |
| `dobles_pct` | Otra capa que mira al mismo lado a entre 1 y 3 cm. Las dos caras de una tabla no cuentan | Un vóxel grande no puede dibujarlas |
| `rugosidad_mm`, `bordes_m_por_m2`, `motas_pct` | Relieve fino, borde abierto, trozos sueltos | Los mejora alisar, un vóxel grande o escanear poco |
| `foto` | Parecido (0–1) de fotos apartadas con la malla texturizada; solo las N mejores (5) | En superficies lisas no dice nada. No entra en la nota: avisa si contradice |

- **El ruido se cancela** promediando con signo lo que varios fotogramas ven en el mismo sitio (celdas de 1,5 cm en objetos, 4 cm en espacios).
- **Cada fotograma apartado se recoloca antes** (hasta 5 cm y 3°): si no, la deriva taparía la forma.
- **En modo objeto solo cuenta lo que se rodea:** una esfera donde se cruzan los ejes de las cámaras. Si no, mandaban el suelo y lo lejano.

**Lo que no puede ver ninguna nota:** un LiDAR que lee corto o largo, una deriva lenta que deforma todo a la vez, y si la red inventa algo donde el
LiDAR tampoco mide. Con `--ia` hay además un sesgo: el juez es el LiDAR, así que premia a la red por parecerse a él, no por acertar donde él falla.

## Comprobación con verdad conocida

### Con el núcleo actual (0.9.2, modo objeto nuevo y pose corregida). Nada se ajustó con estos casos

| Caso | Elige | Su error | La mejor | Su error | App | Orden |
|---|---|---|---|---|---|---|
| Balde, 5 mm | solo confianza alta | 1,17 | la misma | 1,17 | 3,20 | 0,81 |
| Balde, 20 mm | solo confianza alta | 1,35 | la misma | 1,35 | 4,16 | 0,80 |
| Mesa, 5 mm | objeto 3 mm | 0,34 | la misma | 0,34 | 0,41 | 0,21 |
| Mesa, 20 mm | objeto 3 mm | 0,39 | la misma | 0,39 | 0,51 | 0,54 |
| Portátil, 5 mm | solo confianza alta | **1,03** | objeto 3 mm | 0,71 | 0,95 | 0,48 |
| Portátil, 20 mm | confianza 0,25/0,6/1 | 0,96 | objeto 3 mm | 0,77 | 0,98 | 0,68 |
| Rincón, 5 mm | con voladores | 1,57 | la misma | 1,57 | 1,60 | 0,93 |
| Rincón, 20 mm | con voladores | 1,70 | la misma | 1,70 | 1,73 | 0,87 |

**Pistas para la app, solo de estas escenas** (error real de la app → con el cambio, en mm):
- **Vóxel de 3 mm en modo objeto:** gana en los seis casos de objetos: balde 3,20 → 1,52 y 4,16 → 2,89; mesa 0,41 → 0,34 y 0,51 → 0,39; portátil 0,95 → 0,71 y 0,98 → 0,77.
- **Descartar la confianza media:** arregla el balde (3,20 → 1,17 y 4,16 → 1,35), pero empeora algo los otros seis casos (como mucho 0,35 mm).
- **Mantener el filtro de píxeles voladores:** sin él, el balde pasa a 9 mm. En el rincón quitarlo solo gana 0,03 mm.
- **Corregir la pose:** con 20 mm de deriva mejora los cuatro casos; con 5 mm empeora el balde (2,74 → 3,20) y no cambia casi nada en el resto.

Conviene confirmarlo con grabaciones reales antes de cambiar nada.

### Con el núcleo anterior (de aquí salió el peso de las capas dobles)

Balde (el de `examples/balde.rs`), mesa con objetos, portátil y rincón de una habitación. 200 fotogramas, ruido suave por zonas, parte fija del
sensor, píxeles voladores, confianza y deriva de 5, 10 o 20 mm. 16 configuraciones en cada caso. «Orden» es la correlación de
Spearman entre la nota y el error real: 1 = mismo orden. Error real en mm, en los dos sentidos y con el mismo tope.

| Caso | Elige | Su error | La mejor | Su error | App | Orden |
|---|---|---|---|---|---|---|
| Balde, 10 mm (ajuste) | alcance 1 m | 1,56 | la misma | 1,56 | 2,19 | 0,85 |
| Mesa, 10 mm (ajuste) | espacio 5 mm + pose 0.01 | 0,44 | espacio 5 mm | 0,42 | 0,82 | 0,75 |
| Portátil, 10 mm (ajuste) | solo confianza alta | 0,86 | pose 0.03 | 0,70 | 0,83 | 0,59 |
| Rincón, 10 mm (ajuste) | con voladores | 1,67 | pose 0.003 | 1,58 | 1,69 | 0,68 |
| Balde, 5 mm | alcance 1 m | 1,56 | la misma | 1,56 | 1,99 | 0,87 |
| Balde, 20 mm | espacio 5 mm | **7,05** | alcance 1 m | 6,05 | 6,79 | 0,46 |
| Mesa, 5 mm | espacio 5 mm + pose 0.01 | 0,50 | espacio 5 mm | 0,43 | 0,78 | 0,76 |
| Mesa, 20 mm | espacio 5 mm + pose 0.01 | 1,21 | espacio 5 mm | 0,82 | 1,82 | 0,54 |
| Portátil, 5 mm | solo confianza alta | **0,83** | pose 0.1 | 0,56 | 0,59 | 0,71 |
| Portátil, 20 mm | pose 0.1 | 0,97 | pose 0.03 | 0,96 | 1,09 | 0,54 |
| Rincón, 5 mm | con voladores | 1,60 | la misma | 1,60 | 1,61 | 0,96 |
| Rincón, 20 mm | con voladores | 1,98 | pose 0.01 | 1,75 | 2,02 | 0,77 |

- **«App» aquí funde hasta 4 m**, como antes de la 0.9.2. El laboratorio ya usa 1,5 m en modo objeto.
- El peso de las capas dobles se eligió con los cuatro casos de ajuste. En los otros ocho el orden medio no cambia (0,70 con y sin él), pero la
  elegida queda más cerca de la mejor: 0,24 mm en vez de 0,45. Sin él, en el rincón ganaba el vóxel de 5 mm copiando el ruido.
- **Fallo conocido:** «espacio 5 mm» dibuja la pared del balde 1 cm más gruesa por dentro y la nota lo castiga poco, porque a cambio cubre más. En objetos de
  pared fina, mirar la malla.
- **Repetido con la lista definitiva** (app a 1,5 m) en dos de los ocho: en el portátil a 20 mm elige la mejor (0,91 mm; la app, 1,06). En la mesa a
  5 mm elige «pose 0.1», 0,81 mm, **algo peor que la app** (0,77) y que la mejor, «espacio 5 mm» (0,43), que queda segunda por solo un 8 % de nota.
- **La nota de las fotos va por libre:** en la mesa pone primera a la mejor (orden 0,52), pero en el portátil a 20 mm no ordena nada (−0,06) y prefiere el vóxel
  de 10 mm, la peor de todas. Por eso no entra en la nota.

**Tiempo** en esta máquina (4 núcleos, 200 fotogramas): unos 65 s por objeto con todas las configuraciones y varios minutos una habitación. La nota de las fotos
añade unos 20 s por configuración, y el GLB final unos 20 s.

## Ficheros

- `core/src/grabacion.rs`: lector y escritor de `.escrec`, y lector de `.npy`. `core/src/notas.rs`: las notas.
- `core/examples/laboratorio/`: programa y escenas inventadas. `tsdf.rs` e `ios/` no se han tocado.

**Fallo de la textura encontrado y corregido** (`atlas.rs`): con una malla muy fragmentada (vóxel de 3 mm sin aligerar, 90.000 trozos de atlas), los márgenes no
cabían y la textura salía vacía o no terminaba. Ahora esos trozos llevan menos margen y, si hace falta, el atlas crece por encima de `max_lado`. La app aligera
la malla antes, así que no es probable que le pasara.
