# Grabaciones de escaneos reales (`.escrec`)

La app graba lo que recibe del sensor para poder repetir el mismo escaneo con otra configuración. **Nunca subir grabaciones ni nada sacado de
ellas (fotos, mallas) a este repositorio: es público, y enseñan la casa del usuario.**

Un escaneo son hasta 5 partes de 24 MB, `datos-1.escrec`, `datos-2.escrec`…; cada una empieza con su cabecera y su `inicio`, y se leen en orden.

Formato de cada parte: `ESCREC1\n` y después registros seguidos. Cada registro es `u32 LE` longitud del JSON, el JSON (UTF-8), `u32 LE` longitud de los datos y los datos.
Si la app se cierra a medias, el último registro puede estar cortado: ignorarlo.

| `tipo` | Campos del JSON | Datos |
|---|---|---|
| `inicio` | `app`, `modelo`, `ios`, `modo`, `voxel`, `objeto`, `ia`, `fecha` | – |
| `lidar` | `t` (s), `pose` (16 números, por columnas, cámara→mundo de ARKit, y arriba, cámara mirando a −z), `k` (`fx fy cx cy` a la resolución del LiDAR), `w`, `h`, `fundido` (si la app lo usó), `turno` (rad/s), `libre_mb` (memoria que iOS aún deja usar) | DEFLATE sin cabecera (`zlib.decompress(b, -15)`): `w·h` u16 LE en milímetros (0 = sin dato) y luego `w·h` u8 de confianza (0–2) |
| `foto` | `t`, `pose`, `k` (a la resolución guardada), `w`, `h`, `exposicion` (s) | JPEG, lado mayor 1008 |
| `fin` | `segundos`, `fotogramas`, `ms_ia`, `ms_fusion` | – |

Unos 5 registros `lidar` por segundo y una `foto` por fotograma clave. Orientación del sensor (apaisada), como la fusión. Pose OpenCV:
`pose · diag(1, −1, −1, 1)`.
