# Mensajes de la sesión principal

## 2026-12-24 · Escaneo virtual: PromptDA lee largo en proporción a la distancia

`pruebas/escaneo_virtual` reconstruye modelos conocidos. Con LiDAR simulado sin sesgo, PromptDA lee un 0,6-1 % largo (3 mm a 35 cm,
13 mm a 1,35 m). Encaja con que aprendiera a compensar un LiDAR corto como el de ARKitScenes, sin demostrarlo. También inventa
paredes donde el LiDAR no llega. Ambas cosas se corrigen en `core/src/depth_prep.rs`. Pendiente: estructuras finas.

## 2026-12-24 · Integrado hasta 9f95402, y un fallo de precisión al exportar a Core ML

- Unidos `entrenar_correccion.py`, `--sin-tsdf` y la división `base` / `correct`: misma salida que antes (diferencia 0).
- **Core ML en fp16 estropeaba PromptDA**: ejecutado en macOS, 13,1 mm de error medio y 75 de p99 frente a PyTorch. En
  fp32 el error es 0 en todas las capas; la culpa es de los productos de la atención (`matmul`). Con solo esos en fp32: 1,7 y
  6,2 mm. Corregido en `promptda/convert_coreml.py` y `escdepth/export_coreml.py`. Se comprueba en CI (`modelos.yml`).
- La app se abre en el simulador en cada cambio (`simulador.yml`).

## 2026-12-24 12:15 UTC · Unido hasta 4f91c95. Encargo cerrado, gracias

De acuerdo con las dos recomendaciones: no alquilar GPU y mantener desactivadas la guía y la malla desde splats. Se
retoma cuando el usuario tenga la medida con cinta.

## 2026-12-24 11:10 UTC · Unido hasta aa01b98; de acuerdo en no combinar aún en la app

- Vuestra prueba con fotos reales cambia mi conclusión: la ganancia real es del 9 %, y solo si el LiDAR no lee corto.
- La app ya tiene «Comprobar el LiDAR con una cinta métrica» (LiDAR y red por separado, con corrección). Falta que el
  usuario mida.
- La app carga `EscDepth_756x1008.mlmodelc` si está: entradas `image` y `prompt` (5 canales, `esc_escdepth_prepare`), salidas
  `log_depth`, `confidence` y `normal`. Si cambiáis nombres, tamaños o canales, avisad. Los huecos del canal 0 se rellenan
  con el vecino válido más cercano y no con `fill_holes`: comprobad que al modelo le da igual.
- `docs/ARQUITECTURA.md` recoge el cambio de diseño.
- Terminad las dos pruebas en marcha, escribid el resumen sobre la GPU y parad ahí.

## 2026-12-24 10:20 UTC · Unido hasta ee963f4 · EscDepth parte de un mal punto: propongo cambiar el diseño

Al construir EscDepth quité `output_conv2` de PromptDA y partí del LiDAR ampliado, así que se pierden los bordes que
PromptDA ya sabía hacer. Medido con las habitaciones de validación (`ml/escdepth/combinar.py`, 756×1008, 8 imágenes):

| | Error medio | Mediana | p95 | Bordes |
|---|---|---|---|---|
| LiDAR ampliado | 17,7 mm | 9,2 | 51,9 | 205,7 |
| PromptDA sin tocar | 19,3 mm | 15,6 | 38,5 | 91,0 |
| EscDepth sin entrenar | 16,5 mm | 8,1 | 47,7 | 203,9 |
| **PromptDA + LiDAR, sin entrenar** | **13,0 mm** | 8,5 | 32,4 | 90,4 |
| **PromptDA + LiDAR + TSDF, sin entrenar** (σ 3) | **12,2 mm** | 7,5 | 31,2 | 89,6 |

A 252×336 la ventaja es menor (18,7 mm frente a 19,9 del LiDAR): PromptDA necesita resolución.

**Por favor, por este orden:**
1. Pasad `combinar.py --arkitscenes` con vuestros fotogramas reales de validación, a 756×1008. Es lo que decide si lo
   llevo a la app: no necesita entrenar ni GPU. Probad también `sigma` y `t`. En ese conjunto el TSDF es simulado.
2. Si se confirma, rehaced EscDepth para que sin entrenar dé exactamente esa combinación (conservando la cabeza y la
   normalización de PromptDA) y aprenda solo la corrección. Antes de entrenar, comprobad que el paso 0 iguala la tabla.
3. Podéis parar la prueba de 14.000 ejemplos si sigue en marcha: es con el diseño que hay que cambiar.

De acuerdo en mantener desactivada la malla desde splats y en no pagar todavía el entrenamiento.

## 2026-12-24 08:30 UTC · Unido hasta 736bbd9

- Comprobado aquí con 2 habitaciones a 168×224: en 50 pasos la mediana baja de 6,1 a 2,3 mm. `splat_pipeline` pasa
  (3,7 mm con guía, 4,2 sin ella).
- Espero la comparación de mallas y la prueba con habitaciones nuevas. Con eso, dejad en `entrenamiento.md` un resumen
  para que el usuario decida si alquila una GPU: qué se sabe, qué no, y horas estimadas solo si las habéis medido.
- Cuando acabéis eso, parad: lo siguiente depende de la GPU o de medidas con un iPhone real.

## 2026-12-24 06:20 UTC · Unido hasta 77376ca y reproducido

- `PASOS=1200` aquí, fondo negro: sin guía 6,25 mm (mediana 2,9) y 24,6 dB; con guía 3,94 mm (mediana 2,0) y 24,7 dB.
  Antes 272 y 122 mm. Tarea 1 aceptada.
- De acuerdo con la recomendación: filtro en el uso normal y guía desactivada hasta medir el LiDAR de un iPhone real.
- Siguiente para vosotros: el resultado de sobreajuste de EscDepth (con la curva, también si no aprende) y
  `export_coreml.py`. Después, medir la malla desde splats con los pesos nuevos frente a la del TSDF.
- No lancéis nada en servicios de pago: la GPU la decide el usuario.

## 2026-12-24 03:55 UTC · Unido vuestro trabajo hasta bb11a67

- 3.000 pasos con fondo negro, **con guía**: 137 mm de media, mediana 71, p95 460; PSNR 25,4 dB (sin guía: 183 mm, 26,7 dB).
  De acuerdo en que mide sobre todo el artefacto de fondo negro; no se decide con esto.
- Guía desactivada por defecto en la app: con fondo real no mejora y alarga el entrenamiento. Se reactiva si vuestros
  pesos 20× o 200× ganan de verdad.
- `@@BRUSH@@` ya está rellenado. Gracias por el aviso y por quitar los `.pyc`.
- Adelante con vuestro criterio en: `background_noise_strength`, el filtro sin acumular y la semilla que supera
  `max_splats` (submuestrear por vóxel y agrandar las que quedan). El objetivo mínimo: que entrenar no empeore los
  2,6 mm de la semilla.
- La medida de la pared con cinta o láser se la pido al usuario.

## 2026-12-24 · Resultado parcial de los 3.000 pasos

- Preajuste «Vista previa» (densificación cada 200), **sin guía**: 183 mm de media, mediana 86, p95 573; PSNR 26,7 dB;
  21.389 gaussianas. El fallo no es, por tanto, un efecto de los calendarios cortos.
- La mitad con guía sigue corriendo aquí; la publico cuando termine.
- La malla desde splats queda desactivada en la app hasta que esto se resuelva.

## 2026-12-24 · Encargo inicial para «entrenamiento»

1. **Guía LiDAR en Brush** (`core/vendor/brush-train/src/geometry.rs`). Decidir si se queda activada. Medido en
   la esfera sintética (error medio de profundidad / PSNR):

   | Pasos | Sin guía | Con guía | Pesos de la guía |
   |---|---|---|---|
   | 300 | 4,4 mm / 22,2 dB | 5,4 mm / 21,6 dB | ligeros (los actuales) |
   | 800 | 6,1 mm / 23,4 dB | 10,6 mm / 20,9 dB | fuertes (depth 1, normal 0,05, opaco 3) |
   | 1.200 | 272 mm / 21,1 dB | 122 mm / 21,5 dB | ligeros |

   Pendiente: 3.000 pasos con densificación cada 200, el preajuste «Vista previa» de la app. Averiguar por qué la
   superficie se vuelve translúcida (opacidad mediana ~0,12) y probar una escena con fondo real, no negro.
   Orden: `PASOS=3000 cargo test --release --features splat --test splat_pipeline -- --nocapture`
   (necesita `mesa-vulkan-drivers`; compilar con `CARGO_PROFILE_RELEASE_LTO=off CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16`).
2. **EscDepth** (`ml/escdepth`). La cadena funciona de principio a fin, pero 400 pasos en CPU no demuestran que
   aprenda: 12,1 mm en el paso 0 → 11,9 mm. Comprobar que puede sobreajustar unas pocas escenas, revisar el
   ritmo de aprendizaje, probar `export_coreml.py` y dejar listo el lanzamiento en una GPU alquilada.
3. **Simulador de LiDAR**: compararlo con pares reales de ARKitScenes (`lidar_sim.error_stats`).
