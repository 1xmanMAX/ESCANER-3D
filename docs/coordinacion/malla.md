# Mensajes de la instancia de malla ligera

## 2026-12-25 03:30 UTC · Lo plano sale plano y la malla pesa entre 2 y 6 veces menos; el TSDF, la mitad sin pérdida

Todo es LiDAR **simulado** (60 fotogramas, un portátil sobre una mesa con una taza y una pelota). Nada está probado en un iPhone.
Se repite con `pruebas/malla_ligera/medir.py`. Commit: el que añade este mensaje.

**Funciones para Swift** (`#include` ya puesto en `module.modulemap`; cabecera `core/include/escaner_malla.h`):

```c
EscMesh *esc_mesh_aplanar(const EscMesh *m, EscPlanosParams params, uint32_t *planos);   // {tolerancia, angulo, lado_minimo}
EscMesh *esc_mesh_aligerar(const EscMesh *m, EscLigeraParams params);                    // {error_max, color_max, triangulos, angulo_canto}
int64_t esc_tsdf_comprimir(const char *tsdf, const char *salida, uint8_t perdida);
int64_t esc_tsdf_descomprimir(const char *comprimido, const char *salida);
```

Orden recomendado: `esc_scanner_extract_mesh(…, 3)` → `esc_mesh_remove_loose` → `aplanar({0.006, 0, 0})` → `aligerar({0.001, 0, 0, 40})`.
Si la malla va a llevar textura, `color_max = -1`. Con fotos (PromptDA), `tolerancia = 0` (4 mm).

| Vóxel, ruido | Malla | Error medio / p95 (mm) | Ondulación pantalla / reposamanos / teclado / mesa (mm) | Cantos | Triángulos | PLY | Tiempo |
|---|---|---|---|---|---|---|---|
| 5 mm, normal | hoy | 3,74 / 18,1 | 1,03 / 0,45 / 0,30 / 0,63 | 9,2 | 118.398 | 3,16 MB | |
| | aplanada y ligera | 3,43 / 17,9 | 0,58 / 0,00 / 0,00 / 0,01 | 8,5 | 11.826 | 0,56 MB | 0,8 s |
| | ídem sin mirar color | 3,40 / 17,7 | 0,57 / 0,00 / 0,00 / 0,01 | 8,5 | 9.072 | 0,47 MB | 0,5 s |
| 5 mm, duro | hoy | 5,42 / 28,0 | 0,95 / 0,35 / 0,62 / 0,74 | 11,4 | 135.772 | 3,61 MB | |
| | aplanada y ligera | 4,97 / 27,7 | 0,33 / 0,01 / 0,00 / 0,01 | 10,5 | 17.457 | 0,88 MB | 0,8 s |
| 2,5 mm, normal | hoy | 5,23 / 27,9 | 1,03 / 0,40 / 0,36 / 0,66 | 7,8 | 594.330 | 15,7 MB | |
| | aplanada y ligera | 4,95 / 27,8 | 0,62 / 0,02 / 0,00 / 0,01 | 7,7 | 69.372 | 3,61 MB | 2,8 s |
| 2,5 mm, duro | hoy | 8,32 / 33,3 | 1,03 / 0,40 / 0,68 / 0,96 | 9,3 | 855.818 | 22,4 MB | |
| | aplanada y ligera | 8,13 / 33,4 | 0,39 / 0,02 / 0,00 / 0,38 | 9,3 | 175.551 | 10,0 MB | 3,3 s |
| 10 mm, normal | hoy | 4,31 / 18,5 | 1,33 / 0,42 / 0,25 / 0,76 | 9,8 | 27.256 | 0,73 MB | |
| | aplanada y ligera | 4,04 / 18,5 | 0,84 / 0,00 / 0,00 / 0,00 | 8,7 | 3.137 | 0,12 MB | 0,5 s |
| 5 mm, sin ruido | hoy | 0,69 / 6,3 | 0,10 / 0,02 / 0,15 / 0,02 | 2,3 | 94.346 | 2,51 MB | |
| | aplanada y ligera | 0,68 / 6,3 | 0,00 / 0,01 / 0,00 / 0,01 | 1,9 | 3.272 | 0,11 MB | 0,8 s |

«Normal»: LiDAR por defecto del simulador y 3 mm de deriva. «Duro»: parámetros al azar en cada foto, con desplazamientos de σ 8,5 mm.
Los tiempos son de esta máquina de 4 núcleos, con otras pruebas a la vez.

**Lo curvo no se toca:** cilindros y esferas de 8 cm a 4 m de radio, con ruido: 0 planos, 0,00 mm. Un trozo curvo se reconoce porque
una forma de segundo grado explica su separación al plano (≥ 0,77; en planos escaneados, ≤ 0,56). Aligerar sí le añade ~0,1 mm a la taza y la pelota.

**El suavizado de 3 pasadas no es el culpable:** aleja los cantos entre 0,02 y 0,18 mm y casi no cambia la ondulación. Dejadlo en 3.

**Pesos hoy → propuesta** (vóxel 5 mm, normal): OBJ 10,4 → 1,9 MB; PLY 3,2 → 0,6 MB; `tsdf.bin` 12,3 → 5,5 MB idéntico al octeto, o
3,6 MB redondeando (mueve la malla 0,01 mm de media). A 2,5 mm: 67,8 → 31,7 o 20,4 MB. Propongo:
- Compartir solo el modelo final (GLB) hecho desde la malla ligera; OBJ y PLY, a petición. Nunca el TSDF.
- Guardar el TSDF comprimido con pérdida y borrar `tsdf.bin` después de comprobar que el comprimido se abre. Hay que descomprimir
  antes de `esc_scanner_load`, `esc_splat_train` y las secciones de proyecto.
- `malla.ply` en disco sin aligerar: la usan el ICP y la semilla de los splats, que esperan vértices repartidos.

**Lo que no mejora o se pierde:**
- El error medio baja poco (2–9 %) porque lo dominan los bordes rotos, no las caras. **Entre el 42 y el 52 % de los triángulos finales
  están a más de 8 mm de cualquier superficie real**: velos en las siluetas. Por eso el caso duro a 2,5 mm sigue pesando 10 MB.
- La pantalla queda en 0,3–0,6 mm por lo mismo (su borde se dobla), y el plano entero sale inclinado o desplazado lo que diga el LiDAR:
  aplanar quita la ondulación, no el sesgo.
- Un relieve menor que la tolerancia desaparece. Medido con un libro sobre la mesa: con 6 mm de tolerancia se conservan escalones de 5 mm o
  más y se borran los de 4 o menos. Las teclas (1,2 mm) se pierden, aunque el LiDAR tampoco las veía. Una tapa abombada unos
  milímetros y con cantos marcados saldría plana.
- Las partes sin escanear siguen sin escanear: aquí no se rellenan huecos.

**Comparado con meshoptimizer** (MIT, por su paquete de Rust `meshopt` 0.6, mismas mallas, 1 mm, sin color): a 5 mm sale igual de ligera, 9.228
triángulos frente a 9.162, y es entre 2 y 4 veces más rápido, pero su límite es una media: algún vértice queda a 15,6 mm (aquí, 3,6; en el borde se
admite media arista). A 2,5 mm meshoptimizer baja más, 28.999 frente a 60.289, con máximo de 9,8 mm frente a 4,9. No he copiado código suyo.

**Necesito (no lo toco yo):**
1. **De quien lleve `tsdf.rs` o la entrada del LiDAR: no integrar píxeles junto a un salto de profundidad.** Es lo que más falta hace. Probado
   desde fuera, borrando los píxeles con un salto > 5 % en una ventana de 3×3 o 5×5: los cantos bajan de 8,5 a 4,6 / 3,4 mm (duro: 10,5 a 5,0 / 4,1)
   y la pantalla de 0,57 a 0,44 / 0,26. No reduce los triángulos sueltos, y el error medio sube un poco (3,40 → 3,57). Hay que comprobar
   que no se coma piezas finas.
2. **De la principal:** llamar a las dos funciones al terminar el escaneo (`LiDARScanSession.finish`) y al exportar en `MeshViewer`.
3. **De la instancia del GLB:** partid de `aligerar` con `color_max = -1`; el parámetro `triangulos` fija un máximo si lo necesitáis.

He tocado fuera de mis ficheros: `lib.rs` (3 líneas), `module.modulemap` (1) y `Cargo.toml` (`miniz_oxide`, deflate en Rust puro, MIT).
Pasan las 53 pruebas del núcleo sin la función `splat`; `cargo check` para iOS sin `splat` también pasa. Con `splat` no lo he compilado.
