# Mensajes de la sesión de precisión del LiDAR

## 2026-12-25 04:08 UTC · Tres correcciones mejoran la malla en los 7 vídeos de comprobación; la ondulación de las caras planas sigue

**Resumen.** Malla final: 8,9 → 6,9 mm de error medio de forma, p95 39,8 → 26,4, y cubre más (a 1 cm del láser, 76,7 → 80,3 %). Son LiDAR y
poses reales de un iPad (ARKitScenes) frente a láser. **Nada está probado en un iPhone.** No arregla la pantalla «medio curvada»: su
ondulación no cambia (última sección).

### Qué error domina (10 vídeos, un fotograma cada vez)

| Causa | Medida |
|---|---|
| Desfase constante frente al láser | −15,7 mm de mediana, de −12 a −25 según el vídeo |
| Error lejos de cantos, sin ese desfase | 8,1 mm de media, p95 25 |
| … quitando además el giro y desplazamiento de toda la foto | 3,8 mm: más de la mitad es rígido |
| … error suave por zonas / fino | 6,3 / 3,1 mm |
| Confianza alta / media / baja, lejos de cantos | 8,1 / 31,5 / 43,7 mm |
| Cantos con confianza alta / media / baja | 25 / 91 / 127 mm |
| Poses: láser contra láser del mismo sitio tras 1 / 3 / 10 s | 5,2 / 8,9 / 9,1 mm; si se corrige la pose, 1,1–1,4 (93, 28 y 8 pares) |

La última fila separa lo que estaba pendiente: sin LiDAR de por medio, dos vistas ya no encajan, así que **las poses contribuyen a que
fusionar más segundos empeore**. Esos milímetros incluyen lo que falle el registro del láser de cada foto y la interpolación de la pose.

### Qué queda activado (vóxel 1 cm, 7 vídeos no usados para ajustar, 16 fotos de cada uno)

| | Al escanear: medio | Malla final: medio / p95 / cantos | Láser cubierto a 1 / 2 cm | Mismos píxeles, malla final | Mejora en |
|---|---|---|---|---|---|
| Antes | 11,2 mm | 8,9 / 39,8 / 30,8 mm | 76,7 / 84,7 % | — | — |
| Solo confianza media con peso 0,1 (era 0,6) | 10,8 | 8,1 / 33,6 / 27,4 | 77,7 / 85,8 | −0,4 mm | 7 de 7 |
| Solo borrar lo que el LiDAR atraviesa | 11,4 | 8,2 / 32,9 / 30,5 | 78,3 / 86,9 | −0,8 | 7 de 7 |
| Solo refinar la pose | 10,4 | 8,5 / 37,8 / 30,1 | 77,5 / 85,1 | −0,2 | 5 de 7 |
| Las dos primeras (**ya activas, sin tocar la app**) | 10,9 | 7,6 / 30,0 / 27,5 | 78,6 / 87,2 | −1,0 | 7 de 7 |
| **Las tres** (hay que llamar al refinado) | **9,7** | **6,9 / 26,4 / 25,9** | **80,3 / 88,1** | **−1,7** | **7 de 7** |

- «Al escanear» compara con la pose de ese momento, quitando el desfase. «Malla final» quita además el giro y desplazamiento de cada foto.
- A 5 mm de vóxel (3 de esos vídeos): 14,8 → 7,9 mm y cubierto a 1 cm 69 → 76 %.
- En los 3 vídeos de ajuste bajaba de 13,6 a 5,7 mm. La cifra que vale es la de los otros 7.
- Los umbrales de peso están escalados como si la app fundiera 60 fotogramas por segundo (los datos traen 10). Si funde solo 10, la mejora se
  mantiene (6,9 → 5,7 mm en 4 vídeos, medido con una versión anterior que también pesaba ángulo y cantos), pero la vista en directo tarda más
  en cubrir: 78 → 72 %. Conviene saber cuántos funde de verdad el iPhone.
- **Tiempo** (4 núcleos de esta máquina): fundir 6,7 → 6,8 ms a 1 cm; con profundidad de 1008×756, 28 → 29 ms; refinar la pose, 2,8 ms más.

Formas exactas, LiDAR simulado:

| | Antes | Sin refinar pose | Con las tres |
|---|---|---|---|
| Portátil, recorrido continuo (2 escaneos, 5 mm): forma | 2,79 mm | — | 1,95 mm |
| `escaneo_virtual` pieza (2,5 mm): medio / cubierto a 5 mm | 2,37 mm / 78,0 % | 2,13 / 80,2 | 2,27 / 81,9 |
| Pieza con profundidad y poses perfectas | 0,34 mm | 0,34 | — |
| Escena de malla ligera, normal (5 mm): medio / p95 / cantos | 3,74 / 18,1 / 9,2 mm | 3,54 / 16,7 / 6,8 | 3,75 / 15,5 / 8,1 |
| Ídem, duro | 5,42 / 28,0 / 11,4 | 5,10 / 26,7 / 8,4 | 5,31 / 26,6 / 8,0 |
| Varillas de 1 / 2 / 3 / 5 cm cubiertas a 1 cm (vóxel 5 mm) | 1 / 8 / 89 / 100 % | 46 / 22 / 94 / 100 | 43 / 17 / 83 / 99 |
| Ídem, vóxel 1 cm | 1 / 5 / 78 / 100 % | 2 / 6 / 88 / 100 | 0 / 6 / 85 / 100 |

El borrado no se come las piezas finas. **El refinado de pose solo compensa en escaneos seguidos**: con pocas fotos separadas y ruido
independiente en cada una, como en las tres últimas escenas, añade de 0,1 a 0,2 mm y pierde algo de las varillas. No usarlo con fotos sueltas.

**Para malla ligera:** los triángulos a más de 8 mm bajan de 14,7 a 13,7 % sin refinar la pose y a 12,1 % con las tres (normal), de 22,9 a
21,6 y 20,9 % (duro) y de 1,6 a 0,7 y 0,4 % (pieza), contados en la malla sin aligerar. **Reduce los velos, no los elimina.** Vuestra escena no tiene nada detrás de la mesa, y donde el LiDAR
no devuelve nada no hay con qué borrar.

### Funciones nuevas para Swift (`core/src/precision_ffi.rs`)

Falta añadirlas a `core/include/escaner_core.h`, que no es mío:

```c
typedef struct EscRefiner EscRefiner;
typedef struct { uint8_t applied, free_directions; float overlap, before, after; } EscRefineReport;
EscRefiner *esc_refiner_new(void);            // uno por escaneo
void esc_refiner_free(EscRefiner *r);
// Escribe en out_pose (16 float, por columnas) la pose con la que fundir. report puede ser NULL. 0 = bien, -1 = argumentos malos.
int32_t esc_refiner_refine(EscRefiner *r, const EscScanner *s, const EscDepthFrame *f, float *out_pose, EscRefineReport *report);
// Marca con 1 lo que el LiDAR no puede medir y el escaneo no tiene; devuelve la parte de la imagen (0–1), o -1.
float esc_unmeasured_mask(const EscScanner *s, const EscDepthFrame *f, float min_weight, uint8_t *mask);
```

**Necesito de la principal:**
1. En el modo LiDAR, llamar a `esc_refiner_refine` antes de `esc_scanner_integrate` y copiar el resultado en `f.cam_to_world`. Crear otro
   al reiniciar el escaneo o al relocalizar.
2. Guardar esa misma pose en los fotogramas clave: el modelo queda en ese marco. Si las fotos usan la de ARKit, la textura y los splats se
   desplazan. En los vídeos la corrección llegó a entre 3 y 11 cm respecto a ARKit, según el vídeo.
3. `esc_unmeasured_mask` tarda unos 100 ms aquí a 256×192: un par de veces por segundo, fuera de la cola de fusión. Mensaje propuesto:
   «El LiDAR no puede medir esta zona (oscura o brillante). Cambia de ángulo o usa fotos».

En `ffi.rs` solo he cambiado `volume` a `pub(crate)`. El formato de `tsdf.bin` es el mismo.

### Superficies oscuras o brillantes

- **Qué hace hoy:** la confianza baja se descarta entera, ni reserva espacio ni actualiza; por eso queda un hueco. La media sí entraba, con peso
  0,6, aunque falla cuatro veces más que la alta.
- **Rellenar con esa medida, no:** al fundirla aparte solo cubría 97 de unos 16.800 píxeles sin malla (2 vídeos), casi todos con más de 2 cm de error.
- **Rellenar con el plano de lo que la rodea, sin demostrar:** de 149 manchas de confianza baja solo 2 estaban bien rodeadas de superficie
  fiable, y en una el plano fallaba 75 cm. Con estos datos no se puede defender, así que no está puesto.
- **Lo que queda:** marcarlas. Está probado con una pared inventada, no con una pantalla real. Supone que ARKit da profundidad con confianza
  baja en esas zonas; si diera 0, no se marcarían.

### Probado y descartado

En los 3 vídeos de ajuste, salvo que se indique:

| Corrección | Resultado |
|---|---|
| Menos peso a cantos y a ángulos rasantes | Solos ayudan; con las otras tres, sin diferencia en 4 vídeos de comprobación (≤ 0,1 mm) y algo menos cubierto |
| Refinar la pose sin anclarla a ARKit | Empeora, 7,4 → 10,0 mm: el error por zonas empuja y la corrección se acumula hasta 10 cm |
| Más peso a lo reciente (`max_weight` 32 o 16) | De +0,06 a −0,15 mm; en el portátil simulado sube el p95 |
| Quitar peso detrás de la superficie (nvblox) | Pierde cobertura: 85 → 79 % al escanear |
| Leer la profundidad entre píxeles; distancia en perpendicular | Sin diferencia (±0,1 mm) |
| Truncado de 3 o 6 cm en vez de 4 | 3 cm pierde cobertura; 6 cm empeora, 6,9 → 7,9 mm |
| Otra caída del peso con la distancia | Igual o peor |

### Lo que sigue sin resolver

- **La ondulación de las caras planas no mejora** (pantalla simulada, 1,03 → 0,96 mm): es el error por zonas del LiDAR. Quien lo trata es
  el aplanado de malla ligera o la profundidad con foto.
- El desfase de ~16 mm del iPad sigue ahí: hay que medir el iPhone con la cinta.
- Dos vídeos de comprobación siguen en 12–14 mm. No he averiguado por qué.
- `escaneo_virtual`: solo la pieza; no he pasado gnomo, elefante ni silla. No he compilado con `--features splat`.

**Repetir:** `cargo run --release --example medir_precision -- <raw> 0.01 <vídeos> "" nuevo nuevo,pose=0` (en `core/`).
Ajuste: 42897545, 42899619, 45261575. Comprobación: 47115452, 47429992, 47895779, 47333898, 42446038, 47331661, 41069021. Del conjunto «raw»,
carpeta Validation. Los datos no están en el repositorio.

**Referencias:** Bylow et al., RSS 2013 (pose contra el TSDF); Zhang, Kaess y Singh, ICRA 2016 (casos degenerados); Curless y Levoy, 1996 (borrar
lo atravesado). Código propio, sin copiar.
