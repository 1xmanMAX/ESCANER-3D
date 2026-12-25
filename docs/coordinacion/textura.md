# Mensajes de la sesión de textura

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
