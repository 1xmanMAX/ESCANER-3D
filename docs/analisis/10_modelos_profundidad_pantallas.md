# 10 — ¿Hay un modelo de profundidad mejor para pantallas, piezas finas y bordes?

Diciembre de 2026. Motivo: en una prueba real, las pantallas salen onduladas y los cables y una tableta quedan pegados a la mesa. Licencias leídas en la ficha
de Hugging Face de cada modelo salvo donde se diga. «No comprobado» quiere decir justo eso.

## Modelos

| Modelo | Tamaño | Código / pesos | Lo que publica | iPhone | ¿Sirve? |
|---|---|---|---|---|---|
| **PromptDA ViT-S** (normal y «transparent») | 25 M | Apache / Apache | Es el que usamos | Ya convertido | **Sí, sigue siendo la base** |
| PromptDA ViT-L | 340 M | Apache / Apache; parte de DA-V2 grande, que es no comercial: aclararlo antes de usarlo | ARKitScenes, AbsRel 1,34 (tabla de PriorDA) | No cabe con holgura; sin convertir | Medido abajo: gana poco |
| **LingBot-Depth v0.5** | ~300 M | Apache / Apache (ficha). Sus datos dicen Apache en la cabecera y CC BY-NC-SA en el texto | iBims «fácil», RMSE 0,175 frente a 0,298 de PromptDA; en otra prueba, agarra cajas transparentes que el sensor no ve | Demasiado grande; hay versiones de terceros no comprobadas | **El candidato a maestro para cristales. Sin medir** (ver abajo) |
| PromptMoGe A / B | base MoGe-3 ViT-L | MIT según su autor, pero los pesos de MoGe-3 son **CC BY-NC-SA** | ARKitScenes, AbsRel 1,38 y 1,42 %; PromptDA-L, 1,49 %. 129–152 ms en un iPad Pro M5 | Ya en Core ML y Metal | El más parecido a lo nuestro, pero **descartado por licencia** |
| MoGe-3 ViT-L / G | 370 M / 1.250 M | MIT / **CC BY-NC-SA** (cambió) | El mejor en detalle local de su tabla; en bordes no: F1 de 16,0 (L) y 17,3 (G), y InfiniDepth llega a 19,3 | No | No, por licencia. La idea (refinar en 3D disperso) sí se puede estudiar |
| Prior Depth Anything S / B | 25 M + 97 M / 98 M + 97 M | Apache / Apache; la B parte de DA-V2 B, no comercial | ARKitScenes, AbsRel **2,09 / 1,94**: peor que PromptDA-L (1,34) | No comprobado | No: pierde con LiDAR de iPhone |
| Any2Full S | 25 M + 9 M | No comprobado | iBims, AbsRel 0,009; PriorDA 0,011 | No comprobado | Solo hemos leído el artículo |
| LDCM | ViT-B | No comprobado | Mejor que PromptDA con puntos dispersos; no es nuestro caso | No | No |
| Depth Anything V2 S | 25 M | Apache / Apache (B y L: no comercial) | Sin escala métrica | Sí, versión oficial de Apple | Medido abajo, guiado por el LiDAR |
| Depth Anything 3 S, B, Mono-L, Metric-L | S 80 M, Mono-L 350 M | Apache / Apache (Large y Giant: no comercial) | F1 de bordes 6,6 (el Large, en la tabla de MoGe-3): bordes flojos | S y B convertidos por terceros | No es lo que necesitamos; sin medir |
| Depth Pro | 952 M | Pesos con licencia de investigación de Apple | F1 de bordes 16,3 | No | No, por licencia |
| UniDepth V2 | desde ViT-S | **CC BY-NC** | F1 de bordes 14,5 | No comprobado | No, por licencia |

Las cifras de artículos distintos no se comparan entre sí: cambian el recorte y la resolución.

**Bloqueado:** el modo automático de esta sesión no ha permitido leer los repositorios `robbyant/lingbot-depth` y `sergmister/PromptMoGe`. El segundo da igual, por la licencia.
Para medir LingBot-Depth hace falta que el usuario lo autorice.

## Medida en «escritorio»

48 fotos, LiDAR y fotos **simulados**, 3 mm de deriva, vóxel de 5 mm, modo objeto, sin afinar poses, una ejecución por caso. Las ondas del LiDAR en los cristales son una
suposición nuestra. Guiones: `pruebas/escaneo_virtual/modelos.py` y `zonas.py`. Ondas: desviación respecto al plano, en mm.

| | Portátil | Monitor | Tableta | Alto de la tableta (real 6,7) | Cables con relieve | Forma, media · a 2 mm | s por foto en esta CPU |
|---|---|---|---|---|---|---|---|
| LiDAR solo | 4,9 | 4,8 | 2,4 | 8,2 | 30 % | 2,78 · 38 % | – |
| **Red actual, «transparent»** | 3,2 | 2,8 | 0,5 | 7,7 | 53 % | 1,92 · 52 % | 3,3 |
| Red actual, pesos normales | 3,5 | 3,8 | 0,6 | 8,1 | 58 % | 2,23 · 40 % | 3,3 |
| PromptDA ViT-L | 3,4 | 2,3 | 0,3 | 7,7 | 51 % | 2,13 · 41 % | 21,9 |
| DA-V2 S guiado (σ 4) | 3,6 | 1,5 | 0,4 | 9,0 | 61 % | 1,81 · 55 % | 1,6 |
| DA-V2 S guiado (σ 8) | 3,9 | 1,6 | 0,4 | 11,9 | 55 % | 2,06 · 46 % | 1,6 |
| Media de la actual y DA-V2 S (σ 4) | 3,4 | 1,6 | 0,5 | 8,6 | 61 % | 1,75 · 54 % | 4,9 |
| Media de la actual y DA-V2 S (σ 8) | 3,5 | **1,2** | **0,3** | 10,1 | **62 %** | **1,71 · 56 %** | 4,9 |

«Guiado»: DA-V2 da la forma, sin escala; una recta por zonas entre su disparidad y la del LiDAR le pone los metros. σ es el tamaño de la zona en píxeles del LiDAR.

**La mezcla no aguanta en otras escenas.** Forma media de la malla, en mm:

| | LiDAR | Red actual | DA-V2 S guiado (σ 4) | Media (σ 4) | Media (σ 8) |
|---|---|---|---|---|---|
| Pieza | 1,84 | **1,10** | 1,68 | 1,37 | 1,46 |
| Cámara con trípode | 3,35 | **1,77** | 2,21 | 1,86 | 2,14 |
| Silla en habitación | 8,49 | **6,86** | 7,50 | 7,00 | 6,91 |

### La tapa del portátil

Medidor nuevo: `pruebas/escaneo_virtual/pantalla.py` (solo la cara de delante). Vóxel de 5 mm salvo donde se dice, sin afinar poses, una ejecución. Giro · cubierto a 3 / 5 mm:

| | Portátil | Monitor |
|---|---|---|
| LiDAR solo | 1,1° · 33 / 49 % | 0,2° · 70 / 93 % |
| Red actual | 0,9° · 43 / 57 % | 0,4° · 89 / 99 % |
| PromptDA grande | 0,9° · 51 / 76 % | 0,6° · 95 / 100 % |
| Media de la actual y DA-V2 S (σ 8) | 1,7° · 33 / 47 % | 0,6° · 84 / 99 % |
| Red actual, poses exactas | 0,8° · 34 / 46 % | 0,4° · 77 / 93 % |
| Red actual, vóxel de 3 mm | 0,6° · 51 / 64 % | 0,3° · 90 / 98 % |
| **Red actual, sin modo objeto** | 1,1° · **66 / 85 %** | 0,4° · 94 / 100 % |
| Profundidad exacta, poses con deriva | 0,1° · 98 / 100 % | 0,0° · 99 / 100 % |

- **Manda el error de profundidad en el cristal**, no la posición de las fotos: con profundidad exacta la tapa sale entera, y con poses exactas no mejora.
- **El modo objeto agranda los agujeros.** Sin él, la misma profundidad cubre un 85 % a 5 mm en vez de un 57 %. No lo quitaría sin más, porque protege las paredes finas de otros objetos
  y aquí no he medido esa pérdida. Lo que probaría: fusión normal solo dentro de una máscara de pantalla.
- PromptDA grande sí cubre más la tapa (76 %), aunque en el conjunto de la escena no gane.

## Conclusiones

1. **La red que ya llevamos es la mejor de lo medido como opción general.** Frente a LiDAR solo baja el error de forma entre un 19 y un 47 % en las cuatro escenas. Activarla
   da más que cambiar de modelo.
2. **PromptDA grande no vale como maestro:** alisa algo más las pantallas, pero la malla no mejora (2,13 frente a 1,92) y los cables tampoco. La excepción es la tapa
   del portátil, que cubre más.
3. **DA-V2 S guiado ayuda en el monitor** (2,8 → 1,2–1,6 mm) y empeora el resto. Solo tendría sentido dentro de una máscara de pantalla, y `elementos.rs` ya deja el monitor en
   1,26 y la tableta en 0. No compensa cargar otra red.
4. **Nada arregla la pantalla del portátil** (3,2 mm en el mejor caso). Coincide con lo que vio la sesión de precisión: la fusión la agujerea, sobre todo en modo objeto.

## Plan de datos y entrenamiento

1. **Primero, sin entrenar:** usar la red actual y rellenar el rectángulo de la tapa del portátil en `elementos.rs` donde haya plano medido alrededor.
2. **Medir la realidad.** Nuestras ondas en cristales son inventadas. Hacen falta 2 o 3 grabaciones del usuario de una pantalla plana, encendida y apagada, para saber cuánto y cómo falla su
   LiDAR. Se quedan fuera del repositorio.
3. **Datos:**
   - Escenas propias de Blender como `escritorio`: pantallas, tabletas, cables de 2 a 8 mm, patas, vidrio. Verdad exacta y sin problemas de licencia. Es la parte principal.
   - HAMMER (objetos brillantes y transparentes; su web dice MIT y uso comercial permitido; falta leer el fichero de licencia).
   - Hypersim (CC BY-SA 3.0): salas completas. ARKitScenes, solo para validar mientras no se aclare su licencia.
   - Los datos de LingBot-Depth, no: su licencia se contradice.
4. **Entrenamiento:** PromptDA ViT-S completo, partiendo de «transparent», con el LiDAR simulado corregido según el punto 2. La pérdida, L1 y gradiente, con más peso en bordes y piezas finas, y
   planitud dentro de las pantallas. Como referencia, «transparent» fueron 10.000 pasos más con HAMMER. LingBot-Depth como maestro, solo si se mide y gana.
5. **Se acepta solo si** mejora en las cuatro escenas de aquí y no empeora las 36 fotos reales de ARKitScenes.
6. **Sin GPU no se puede hacer bien.** Los cuatro intentos en CPU, con la red congelada, no mejoraron las fotos reales; no he lanzado un quinto. Alquilar o no una GPU lo decide el usuario, y
   antes conviene hacer los puntos 1 y 2.

## Fuentes

- Fichas: [PromptDA-L](https://huggingface.co/depth-anything/prompt-depth-anything-vitl), [PromptDA-S transparent](https://huggingface.co/depth-anything/prompt-depth-anything-vits-transparent),
  [LingBot-Depth v0.5](https://huggingface.co/robbyant/lingbot-depth-pretrain-vitl-14-v0.5), [sus datos](https://huggingface.co/datasets/robbyant/mdm_depth), [PromptMoGe](https://huggingface.co/sergmister/PromptMoGe),
  [aviso de licencia de MoGe-3](https://huggingface.co/Ruicheng/moge-3-vitl), [PriorDA](https://huggingface.co/Rain729/Prior-Depth-Anything), [DA-V2 S](https://huggingface.co/depth-anything/Depth-Anything-V2-Small-hf),
  [DA3 Mono-L](https://huggingface.co/depth-anything/DA3MONO-LARGE), [Depth Pro](https://huggingface.co/apple/DepthPro).
- Artículos: [LingBot-Depth](https://arxiv.org/abs/2601.17895), [PriorDA](https://arxiv.org/abs/2505.10565), [MoGe-3](https://arxiv.org/abs/2607.17967), [Any2Full](https://arxiv.org/abs/2603.05711),
  [LDCM](https://arxiv.org/abs/2605.30115), [PromptDA](https://arxiv.org/abs/2412.14015).
- [HAMMER](https://www.github.com/Junggy/HAMMER-dataset) y su [web](https://campar.in.tum.de/public_datasets/2022_arxiv_jung); [Hypersim](https://github.com/apple/ml-hypersim).
