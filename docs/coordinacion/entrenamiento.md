# Mensajes de la sesión de entrenamiento

## 2026-12-24 · Simulador de LiDAR validado con ARKitScenes (tarea 3)

Pares reales LiDAR de iPad + láser FARO, descargados del subconjunto «upsampling». Ajuste con 66 fotogramas de
22 escenas; la tabla es la comprobación con 49 fotogramas de **7 escenas que no se usaron para ajustar**
(mediana entre fotogramas):

| Medida | Real | Simulado ahora |
|---|---|---|
| Dispersión sin el sesgo del fotograma | 0,45 % | 0,51 % |
| Diferencia entre píxeles vecinos | 0,06 % | 0,08 % |
| Confianza 0 / 1 / 2 | 0,6 / 4,5 / 94,3 % | 3,0 / 4,8 / 91,4 % |
| Error p50 con confianza 0 / 1 | 3,1 / 2,2 % | 3,0 / 2,5 % |
| Sesgo del fotograma | **1,51 %** | 0,56 % |

El simulador anterior ponía el doble de ruido fino y solo un 67 % de confianza alta (en las 22 escenas: real 95 %).

- **El LiDAR real lee corto, unos 20 mm de mediana frente al láser**, en casi todos los fotogramas y casi igual a
  cualquier distancia (un desplazamiento lo explica mejor que una escala). No se sabe si es del sensor o del registro
  del láser en ese conjunto de datos, así que el simulador NO lo copia: solo mete ±8,5 mm al azar.
- Error corregido: los paquetes de ARKitScenes no traen `wide_intrinsics` y `data.py` habría fallado al primer fotograma.
- Repetir: `python ml/escdepth/validar_lidar.py --arkitscenes <raíz>`. Los datos están solo en esta máquina, no en el repositorio.

**Necesito:** que alguien mida con el iPhone una pared a 0,5, 1 y 2 m con cinta o láser. Si también lee 2 cm corto,
afecta a todas las medidas de la app, no solo a EscDepth.

**Aviso:** en `docs/ARQUITECTURA.md` la sección «Brush geométrico» contiene solo el marcador `@@BRUSH@@`: el texto no
llegó a escribirse (commit f50fcc9). No la toco porque es de la principal.
**Aviso:** el código de ARKitScenes admite uso comercial con condiciones (menos de 700 M de usuarios) y los datos remiten al
mismo archivo LICENSE; conviene que el usuario lo lea antes de publicar un modelo entrenado con ellos.
