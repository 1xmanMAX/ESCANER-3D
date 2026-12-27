# Pesos de las redes útiles para reconstrucción 3D

27-12-2026. Solo lectura: no se ha descargado ningún peso ni ejecutado código ajeno. Completa los informes 01, 02, 08, 10 y `investigacion_2026-12-27.md`.

**Cómo leer las tablas**
- **MB** = tamaño del fichero publicado, leído hoy en la API de Hugging Face (HF) o en cabeceras HTTP. **M** = millones de parámetros. «≈» = calculado por nosotros a partir del fichero (MB ÷ 4, suponiendo fp32).
- **[m]** = lo sé del artículo, pero no lo he vuelto a comprobar hoy. **[i01], [i02]** = leído en el código por esos informes. Sin marca = leído hoy.
- **Core ML** = siempre estimación, nunca medida: M × 2 bytes (fp16) más activaciones. «Holgado» < 0,5 GB; «justo» 1–3 GB; «no» > 3 GB o más de lo que una app puede reservar con comodidad. El límite real por app en el 18 Pro Max no consta.
- **NC** = no comercial. Una licencia NC no prohíbe por sí misma un uso personal, pero sí ata la app si un día se vende o se distribuye con fines comerciales. Esa decisión es del usuario; aquí solo se señala.

## 1. Lo más importante

1. **LoMa (abril de 2026) no estaba en nuestros informes y cambia el apartado de emparejado.** Es el sucesor de LightGlue, código MIT y Apache, ya está en COLMAP en ONNX, y su README anuncia pesos entrenados solo con datos de licencia comercial. La versión B64 ocupa 51,5 MB en total.
2. **Tres redes tienen licencias que se contradicen entre GitHub y HF** (DA3-LARGE-1.1, Pi3 y EfficientLoFTR). Hasta que se aclare, vale la más estricta.
3. **MoGe-2 ya no es libre:** los pesos pasaron a CC BY-NC-SA, no solo los de MoGe-3.
4. **VGGT-μ es MIT, pero no «limpia»:** su codificador sigue la licencia DINOv3 y se entrenó destilando VGGT-Ω, cuya licencia es de investigación no comercial.
5. **CDM: código Apache, pesos NC.** Fácil de confundir si solo se mira el repositorio.

## 2. Puntos y emparejado

### Arquitectura, tamaño y entrenamiento

| Red | Arquitectura | M / MB | Datos | Pérdidas | ¿Código de entrenamiento? |
|---|---|---|---|---|---|
| ALIKED n16rot / n32 | CNN pequeña con convolución deformable y descriptor disperso deformable | ≈0,7 / 2,7 · ≈1 / 3,9 (ONNX 3,0 y 4,2) | MegaDepth + homografías | Suma ponderada de cuatro: reproyección, pico (dispersión), NRE disperso y fiabilidad; valores de los pesos sin comprobar | **No**: el autor dice que no puede publicarlo; remite al de ALIKE |
| LightGlue (ALIKED) | Transformer de 9 capas, atención propia y cruzada, con parada temprana | ≈11,4 / 45,8 (ONNX) | Homografías y luego MegaDepth | Log-verosimilitud de la asignación en cada capa [m] | Sí, en glue-factory [m] |
| DISK | U-Net con detector y descriptor densos | ≈1,1 / 4,4 | MegaDepth [m] | Refuerzo (gradiente de política) [m] | Sí [m] |
| XFeat | CNN mínima de 64 canales y refinado semidenso | ≈1,5 / 6,2; emparejador LighterGlue, 10,8 | MegaDepth + deformaciones de COCO | α·dual-softmax + β·fiabilidad + γ·fino + δ·puntos; valores no leídos | **Sí** |
| **LoMa B64 / B128** | Detector + descriptor DeDoDe-B + emparejador tipo LightGlue | – / 51,5 · 127,5 | Mezcla grande (ver abajo) | Descriptor: dual-softmax; emparejador: como LightGlue | **Sí**, guion para MegaDepth |
| LoMa B / L / G | Igual, con descriptor DeDoDe-G (DINOv2) | – / 757,9 · 900,2 · 1.467,4 | Ídem | Ídem | Sí |
| DeDoDe v2 | Detector y descriptor separados | detector L ≈14,6 / 58,5; descriptor B en ONNX 53,8 | MegaDepth | Descriptor: dual-softmax | Sí |
| RoMa | DINOv2 ViT-L congelado + CNN fina; emparejado denso | ≈111 / 445,6 **más** DINOv2-L ≈304 / 1.217,6 | MegaDepth (outdoor); ScanNet (indoor) [m] | Grueso por clasificación, fino por regresión robusta [m] | Sí [m] |
| Tiny RoMa | XFeat + refinado | ≈2,8 / 11,4 | MegaDepth [m] | Como RoMa [m] | Sí [m] |
| RoMa v2 | DINOv3 + refinadores; da covarianza por píxel | – / 1.095,9 | Mezcla: MegaDepth, AerialMD, BlendedMVS, MapFree, ScanNet++ v2, Hypersim, TartanAir v2, FlyingThings3D, UnrealStereo4K, VKITTI2 | Sin comprobar | No consta |
| LoFTR | CNN + transformer, semidenso | ≈11,6 / no leído [m] | MegaDepth o ScanNet [m] | Focal gruesa + L2 fina [m] | Sí [m] |
| EfficientLoFTR | LoFTR con atención agregada | 16,05 / 64,3 | MegaDepth; el autor avisa de que en interiores puede flojear | Sin comprobar | **Sí** |
| MatchAnything (ELoFTR) | La misma red, preentrenada con muchas modalidades | 16,05 / 64,3 | Unos 800 millones de pares, según su ficha | Sin comprobar | Sin comprobar |
| DKM v3 | ResNet-50 + procesos gaussianos, denso | ≈72 / 289,8 | MegaDepth (outdoor); con sintéticos la otra | Sin comprobar | Sí [m] |
| UFM Base / Refine | Transformer de imagen a flujo y covisibilidad | 428 / 1.713 · 478 / 1.911 | Mezcla de flujo y vista ancha | Sin comprobar | Sin comprobar |

Datos de LoMa: ScanNet++, BlendedMVS, Map-Free, Hypersim, MegaScenes, MegaDepth, AerialMD, TartanAir v2, Mapillary, Aria Synthetic, CO3Dv2, SpatialVID, MegaSynth y otros.

### Licencias y paso al iPhone

| Red | Código | Pesos | Límite por los datos | ONNX / Core ML publicados | Core ML en 12 GB (estimación) |
|---|---|---|---|---|---|
| ALIKED | [BSD-3](https://github.com/Shiaoming/ALIKED/blob/main/LICENSE) | En el mismo repositorio, sin licencia aparte | MegaDepth: CC BY 4.0; las fotos originales tienen las suyas ([web](https://www.cs.cornell.edu/projects/megadepth/)) | ONNX de COLMAP / no encontrado | Holgado. **Estorba la convolución deformable**: reescribirla con `grid_sample`; y el número variable de puntos |
| LightGlue | [Apache](https://github.com/cvg/LightGlue/blob/main/LICENSE) | **Apache, dicho expresamente**; la de SuperPoint es restrictiva | Ídem | [ONNX](https://github.com/fabio-sim/LightGlue-ONNX) y COLMAP / no encontrado | Holgado. Fijar el número de puntos y rellenar; quitar la parada temprana |
| DISK | [Apache](https://github.com/cvlab-epfl/disk/blob/master/LICENSE.txt) | En el repositorio; LightGlue confirma que es Apache | Ídem | ONNX con LightGlue-ONNX [m] | Holgado; U-Net densa, lenta a resolución completa |
| XFeat | [Apache](https://github.com/verlab/accelerated_features/blob/main/LICENSE) | En el repositorio, sin licencia aparte | MegaDepth y COCO | Su README lo tenía pendiente | **La más fácil**: convoluciones normales |
| LoMa | [MIT](https://github.com/davnords/LoMa); emparejador Apache | No separa los pesos normales. **Anuncia pesos solo con datos de uso comercial** (26-9-2026) | Los normales usan datos con límites propios (p. ej. ScanNet++) | **ONNX en COLMAP** / no encontrado | B64 y B128, holgado; mismos cambios que LightGlue. La G, justo |
| DeDoDe | [MIT](https://github.com/Parskatt/DeDoDe) | **MIT, dicho expresamente**; DINOv2, Apache | MegaDepth | [ONNX](https://github.com/fabio-sim/DeDoDe-ONNX-TensorRT) | Holgado la B |
| RoMa | [MIT](https://github.com/Parskatt/RoMa); DINOv2 Apache | No separa | La «indoor» depende de ScanNet | No consta | ≈0,83 GB + activaciones: justo. Estorban el proceso gaussiano (inversión de matriz) y la correlación local |
| RoMa v2 | [MIT](https://github.com/Parskatt/romav2) | **DINOv3 tiene licencia propia** | Mezcla con datos de uso limitado | No consta | Justo; mismas pegas |
| LoFTR | [Apache](https://github.com/zju3dv/LoFTR) | No separa | ScanNet la de interiores | No comprobado | Holgado; atención sobre muchos elementos |
| EfficientLoFTR | **[PRL v1.0](https://github.com/zju3dv/EfficientLoFTR/blob/main/LICENSE)** (2026): personal, libre; empresa o proyecto, **con registro previo** | [Ficha HF](https://huggingface.co/zju-community/efficientloftr): Apache. **Contradicción** | MegaDepth | No comprobado | Holgado |
| DKM | [MIT solo para lo entrenado con MegaDepth](https://github.com/Parskatt/DKM/blob/main/LICENSE) | La entrenada con sintéticos **no es MIT** (datos NC) | Sí | No consta | Holgado en memoria; proceso gaussiano |
| UFM | [BSD-3](https://github.com/UniFlowMatch/UFM) | **NC**: README dice BY-NC-SA, [HF](https://huggingface.co/infinity1096/UFM-Base) BY-NC | Sí, es el motivo que dan | No consta | ≈0,86 GB + activaciones: justo |

### Lo que traen hloc, Pixel-Perfect SfM y COLMAP 4

- **[hloc](https://github.com/cvg/Hierarchical-Localization)** (Apache): envuelve redes ajenas; cada una conserva su licencia, y SuperPoint y SuperGlue son restrictivas. LoMa tiene un [fork](https://github.com/davnords/Hierarchical-Localization) con integración.
- **[Pixel-Perfect SfM](https://github.com/cvg/pixel-perfect-sfm)** (Apache): por defecto usa S2DNet para los mapas densos. Tamaño y licencia de sus pesos: no comprobados. Pide GPU para extraerlos. La idea útil es el ajuste sobre rasgos, no la red.
- **[COLMAP](https://github.com/colmap/colmap)** (BSD-3 el programa; no dice nada de las redes). Ficheros que descarga, según `feature/resources.h`:

| ONNX | MB |
|---|---|
| aliked-n16rot / aliked-n32 | 3,0 / 4,2 |
| aliked-lightglue / sift-lightglue | 45,8 / 45,8 |
| loma_detector / loma_matcher_B | 26,2 / 48,4 |
| loma_descriptor_dedode_b / dedode_g / dedode_g_bf16 | 53,8 / 1.294,9 / 690,2 |

`sift-lightglue` interesa si ya usamos SIFT: mejora el emparejado sin cambiar de puntos.

## 3. Poses directas

| Red | Arquitectura | M / MB | Datos | Pérdidas | ¿Entrenamiento? |
|---|---|---|---|---|---|
| **VGGT-μ** | DINOv3 ViT-B/16 y **un solo par** de bloques (por foto y global) en bucle; poses por pares con incertidumbre | 120 / 483,6 | Muchos conjuntos 3D con cámara conocida (tabla 10 del artículo) | Cámara: λcam 0,05 × [pose 1 · focal 0,5 · NLL 1 · confianza 1] + 0,05 × escala; más destilación de rasgos de VGGT-Ω | **Sí**, ejemplo con MegaDepth |
| VGGT-1B y Commercial | DINOv2 + 24 pares de atención por foto y global; cabezas DPT | 1.257 / 5.026 | Mezcla grande | Confianza (α 0,2) + gradiente multiescala + cámara [i02] | Sí |
| VGGT-Ω | Sucesora, con atención más barata; también hay tamaños no publicados | ≈1.144 / 4.577 | No leído | No leído | Sin comprobar |
| Pi3 / Pi3X | Sin foto de referencia, equivariante | 959 / 3.835 · 1.360 / 5.440 | Mezcla | Puntos + normales; cámara por pares, traslación ×100, total 0,1 [i02] | Sí, rama `training` |
| MapAnything (Apache) | Transformer que acepta poses, cámara y profundidad; salida métrica | 1.228 / 4.914 | Subconjunto con licencia libre | Regresión robusta por confianza + máscara 0,03 + normales y gradiente [i02] | **Sí**, con guion propio para la versión Apache |
| DA3 Small | DINOv2 ViT-S; predice profundidad y rayos | **34,3** / 137,2 | Solo datos académicos públicos | Profundidad, rayos, puntos, gradiente y normales [i01] | No [i01] |
| DA3 Base | ViT-B | **135,4** / 541,5 | Ídem | Ídem | No |
| DA3 Large 1.1 | ViT-L | 410,9 / 1.643,8 | Ídem | Ídem | No |
| DA3 Giant 1.1 | ViT-g; añade gaussianas | 1.356 / 5.423 | Ídem | Ídem | No |
| MASt3R | CroCo ViT-L + dos decodificadores ViT-B; pares | ≈689 / 2.754,7 | Muchos, varios NC | Puntos con confianza (α 0,2) + 0,075 × InfoNCE [i02] | Sí |

| Red | Código | Pesos | Límite por los datos u origen | ONNX / Core ML | Core ML en 12 GB (estimación) |
|---|---|---|---|---|---|
| **VGGT-μ** | [MIT](https://github.com/davnords/vggt-mu/blob/main/LICENSE) | MIT; codificador con [licencia DINOv3](https://ai.meta.com/resources/models-and-libraries/dinov3-license/) | **Destilada de VGGT-Ω, que es NC**. El README no comenta si afecta | No consta | ≈0,24 GB + activaciones: cabe. Su dato: 5,3 GB de VRAM con 500 fotos; con 20–60 a 256 px, bastante menos. Fijar el número de fotos; el promediado de poses, en Rust |
| VGGT-1B-Commercial | [Licencia VGGT](https://github.com/facebookresearch/vggt/blob/main/LICENSE.txt): uso comercial, no militar | [Propia, con solicitud de acceso](https://huggingface.co/facebook/VGGT-1B-Commercial); la 1B normal es BY-NC | Política de uso aceptable | No comprobado | ≈2,5 GB + atención global: no |
| VGGT-Ω | No leído | [Investigación NC, con solicitud](https://huggingface.co/facebook/VGGT-Omega) | – | – | ≈2,3 GB: no |
| Pi3 | [BSD](https://github.com/yyfz/Pi3) | **README: BY-NC para Pi3 y Pi3X; [HF de Pi3](https://huggingface.co/yyfz233/Pi3): BSD-2.** Contradicción | Sí, lo dan como motivo | No comprobado | ≈1,9–2,7 GB: no |
| MapAnything | [Apache](https://github.com/facebookresearch/map-anything) | [Apache](https://huggingface.co/facebook/map-anything-apache); la normal, BY-NC | La versión Apache se separó precisamente por los datos | No comprobado | ≈2,5 GB: no. Sirve en un ordenador |
| DA3 Small y Base | [Apache](https://github.com/ByteDance-Seed/Depth-Anything-3) | Apache en [HF](https://huggingface.co/depth-anything/DA3-BASE) y README | No los detalla | **Core ML de terceros**: [Small](https://huggingface.co/mlboydaisuke/Depth-Anything-3-Small-CoreML), [Base](https://huggingface.co/mlboydaisuke/Depth-Anything-3-Base-CoreML) (233 MB), a 504 | Holgado con pocas fotos |
| DA3 Large 1.1 | Apache | **[HF](https://huggingface.co/depth-anything/DA3-LARGE-1.1): Apache; README: BY-NC.** Contradicción | – | [Core ML de terceros](https://huggingface.co/sdkv2/DA3-LARGE-CoreML), marcado NC | ≈0,82 GB + activaciones: justo |
| DA3 Giant 1.1 | Apache | [BY-NC](https://huggingface.co/depth-anything/DA3-GIANT-1.1) | – | – | ≈2,7 GB: no |
| MASt3R | [BY-NC-SA](https://github.com/naver/mast3r/blob/main/LICENSE) | BY-NC-SA, más las licencias de sus datos ([aviso](https://github.com/naver/mast3r/blob/main/CHECKPOINTS_NOTICE)) | Sí, varias | No comprobado | ≈1,4 GB: justo y por pares |

**Más nuevas de 2026, solo localizadas:** [VGG-T³](https://research.nvidia.com/labs/dvl/projects/vgg-ttt) (NVIDIA, parte de los pesos de VGGT, así que hereda su límite) y [UniT](https://arxiv.org/html/2605.21131). Licencia y pesos: no constan. Ninguna es pequeña, que sepamos.

## 4. Profundidad multivista con poses

| Red | Arquitectura | M / MB | Datos | Pérdidas | Código / pesos | Core ML (estimación) |
|---|---|---|---|---|---|---|
| **DA3 Base con poses** | Ver apartado 3; condicionada por cámara | 135,4 / 541,5 | Académicos públicos | Ver apartado 3 | Apache / Apache | Cabe, y es la única libre y ya convertida |
| MVSAnywhere | Volumen de coste adaptable + pista monocular de DA-V2 | – / «hero» 2.420,6; «dot» 815,8 (el fichero puede llevar más que la red) | Solo sintéticos; codificador de DA-V2 | Profundidad log + gradiente + normales, a peso 1 | [**Niantic, NC, patente pendiente**](https://github.com/nianticlabs/mvsanywhere/blob/main/LICENSE); entrenamiento publicado | Posible en memoria; estorba deformar rasgos en 5D |
| SimpleRecon | CNN 2D con volumen de coste y metadatos | No leído | ScanNet [m] | No leído | [Niantic, NC, patente pendiente](https://github.com/nianticlabs/simplerecon/blob/main/LICENSE) | Cabría, pero descartada por licencia |
| DoubleTake | SimpleRecon + malla previa como pista | No leído | No leído | No leído | [Niantic, patente pendiente](https://github.com/nianticlabs/doubletake/blob/main/LICENSE) | La idea (usar la malla ya hecha como pista) se puede estudiar |
| MVSFormer++ | DINOv2 + volumen de coste 3D en cascada | Pesos en OneDrive; tamaño no leído | DTU y BlendedMVS [m] | No leído | [Apache](https://github.com/maybeLx/MVSFormerPlusPlus/blob/main/LICENSE) / no consta aparte | Mala: convoluciones 3D y volumen grande |
| DriveMVS (2026) | MVSAnywhere + pista de LiDAR disperso | ViT-B; no leído | Sintéticos | No leído | [Investigación NC](https://huggingface.co/SunQihao/DriveMVS) | No, y es para coches. **Idea útil:** une poses y LiDAR en una red |

Conclusión: no hay una red multivista con poses que sea libre, pequeña y mejor que DA3. Nuestra `densa` clásica con el LiDAR como pista sigue teniendo sentido.

## 5. Profundidad con LiDAR de pista

«Prior Depth Anything» y «PriorDA» son la misma red.

| Red | Arquitectura | M / MB | Datos | Pérdidas | ¿Entrenamiento? |
|---|---|---|---|---|---|
| **PromptDA S y «transparent»** | DINOv2 ViT-S + DPT; el LiDAR entra en cuatro niveles | ≈25 / 100,4 | Sintético + ScanNet++; «transparent», 10.000 pasos más con HAMMER [i01, 10] | L1 + λ·gradiente sobre profundidad nítida de apoyo [i01] | No |
| PromptDA L | Igual con ViT-L | ≈340 / 1.360,4 | Ídem | Ídem | No |
| PriorDA S / B 1.1 | Alineado por vecinos cercanos + DA-V2 condicionada | ≈25 / 99,8 · ≈98 / 390,6, **más** otra DA-V2 congelada (99,2–1.341) | Hypersim y vKITTI | Logarítmica invariante a escala | Sin comprobar |
| OMNI-DC v1.1 | Red de gradientes + integrador; usa DA-V2 L | 420,7 / 1.683 | Mezcla sintética | L1 + 0,5·Laplace + 2·gradiente | Sí |
| Marigold-DC | Marigold guiada en cada imagen, sin entrenar | 866 la U-Net / 1.732 en fp16, más VAE y texto | Los de Marigold | Ajuste a los puntos durante la difusión | No hace falta |
| CDM (D435, etc.) | Dos ViT-L, color y profundidad, + DPT | – / 5.468,6 | ByteCameraDepth y sintético con ruido aprendido | L1 en el modelo de ruido; el resto no leído | Sin comprobar |

| Red | Código | Pesos | Límite por los datos u origen | Conversión | Core ML (estimación) |
|---|---|---|---|---|---|
| **PromptDA S** | [Apache](https://github.com/DepthAnything/PromptDA) | [Apache](https://huggingface.co/depth-anything/prompt-depth-anything-vits-transparent) | ScanNet++ tiene condiciones propias; HAMMER dice MIT y uso comercial | Ya la tenemos | **En uso**; ≈0,05 GB en fp16 |
| PromptDA L | Apache | Apache, aunque parte de DA-V2 L (BY-NC) | Origen NC | No consta | ≈0,68 GB: justo |
| PriorDA | [Apache](https://github.com/SpatialVision/Prior-Depth-Anything) | [Apache](https://huggingface.co/Rain729/Prior-Depth-Anything) para todo, **incluidas copias de DA-V2 B y L, que en origen son BY-NC** | Usar solo S + S | No consta | S + S, holgado; vecinos cercanos, fuera de la red |
| OMNI-DC | [BSD-3](https://github.com/princeton-vl/OMNI-DC) | [**Sin licencia en la ficha**](https://huggingface.co/zuoym15/OMNI-DC); necesita DA-V2 L, BY-NC | Sí, por DA-V2 L | No consta | ≈0,84 GB; el integrador iterativo no pasa a Core ML |
| Marigold-DC | [Apache](https://github.com/prs-eth/Marigold-DC) | Marigold [1.0: Apache](https://huggingface.co/prs-eth/marigold-depth-v1-0) · [1.1: OpenRAIL++](https://huggingface.co/prs-eth/marigold-depth-v1-1) | – | No consta | No: decenas de pasos **con gradiente**, que Core ML no hace |
| CDM | [Apache](https://github.com/ByteDance-Seed/manip-as-in-sim-suite) | [**BY-NC**](https://huggingface.co/depth-anything/camera-depth-model-d435) | Un modelo por cámara; **ninguno del LiDAR del iPhone** encontrado | No consta | Demasiado grande |

De CDM merece copiarse la **idea**: aprender el ruido del sensor real (huecos y valores) y usarlo para ensuciar datos sintéticos. Encaja con el punto 2 del plan del informe 10.

## 6. Normales

| Red | Arquitectura | M / MB | Datos y pérdidas | ¿Entrenamiento? | Código / pesos | Conversión y Core ML (estimación) |
|---|---|---|---|---|---|---|
| **Metric3D v2 S** | DINOv2 ViT-S + DPT + 4 pasos recurrentes; profundidad y normales | ≈37,5 / 150,1 (L ≈412 / 1.648; g 5.511) | Unos 16 M de fotos; mezcla de VNL, secuencia, planos, normales… [i01] | **Sí** | [BSD-2](https://github.com/YvanYin/Metric3D/blob/main/LICENSE) / no la separa: [una ficha](https://huggingface.co/zachL1/Metric3D) BSD-2, [otra](https://huggingface.co/JUGGHM/Metric3D) sin licencia | [ONNX](https://huggingface.co/onnx-community/metric3d-vit-small), 75,8 MB en fp16 (CC0 puesta por quien convirtió). Holgado; desenrollar el bucle y sustituir `unfold` |
| MoGe-2 S / B / L normal | DINOv2 + cuello y cabezas convolucionales | ≈35 / 140,6 · ≈105 / 419,1 · ≈331 / 1.323,8 | Geometría afín global y local 1, bordes 1, normales 0,1, máscara 0,1 [i01] | Sí [i01] | [MIT](https://github.com/microsoft/MoGe) / **[BY-NC-SA](https://huggingface.co/microsoft/moge-2-vits-normal)** | ONNX oficial; [Core ML de tercero](https://huggingface.co/ebowwa/moge-2-vits-normal-coreml), 71,8 MB, probado en Mac. Técnicamente la mejor para el iPhone |
| DSINE | CNN + rayo por píxel + refinado por vecinos | Google Drive; tamaño no leído | Angular, γ 0,8 por paso [i01] | Sin comprobar | [**Imperial College, NC**](https://github.com/baegwangbin/DSINE/blob/main/LICENSE), código y pesos | Cabría; refinado por vecinos incómodo |
| StableNormal | Stable Diffusion + dos ControlNet, varios pasos | U-Net 1.732 fp16 + 729 + 750 | No leído | No leído | [Apache](https://github.com/Stable-X/StableNormal) / [Apache](https://huggingface.co/Stable-X/stable-normal-v0-1) | ≈4 GB: no |
| Lotus normal D / G | Stable Diffusion en un solo paso | 868 / 3.470, más texto y VAE | No leído | **Sí** | [Apache](https://github.com/EnVision-Research/Lotus) / [Apache](https://huggingface.co/jingheya/lotus-normal-d-v1-1) | ≈1,9 GB con VAE: justo. Un paso y texto fijo: posible, lento |
| Marigold normales 1.1 | Difusión en varios pasos | 866 / 1.732 fp16 | No leído | No leído | Apache / [OpenRAIL++](https://huggingface.co/prs-eth/marigold-normals-v1-1) | ≈1,9 GB, varios pasos: solo maestro |

Libre y pequeña solo queda Metric3D v2 S. Como maestras en un ordenador, Lotus D es la más simple.

## 7. Negro, brillo y transparente

| Red | Qué es | Código / pesos | Estado |
|---|---|---|---|
| **PromptDA S «transparent»** | La que usamos | Apache / Apache | La única pequeña, libre y pensada para LiDAR de iPhone |
| DKT ([2512.23705](https://arxiv.org/abs/2512.23705)) | Difusión de vídeo con LoRA; 1,32 M de fotogramas sintéticos (TransPhy3D) | No constan | Demasiado grande. Interesa su **receta de datos** en Blender |
| SeeClear ([2603.19547](https://arxiv.org/abs/2603.19547)) | Vuelve opaco el objeto transparente y luego usa cualquier red de profundidad | No constan | Difusión: solo fuera del teléfono |
| MDA ([2606.02552](https://arxiv.org/abs/2606.02552)) | Varias profundidades por píxel; en vidrio, cara de delante y de detrás | No constan | La cabeza de salida es portable; ver informe 08 |
| [GridDepth](https://huggingface.co/agnoie/GridDepth) | Completado para vidrio en mesa (ClearGrasp, LIDF); 248 MB + 2,2 + 2,2 | «other» | Reproducción de un particular; no la usaría |
| LingBot-Depth | Mencionada; excluida por encargo | – | – |

**Negro mate:** no he encontrado ninguna red dedicada. Es falta de retorno del LiDAR: se simula quitándolo en zonas oscuras al entrenar, y se avisa en la app.

## 8. Planos y pantallas

| Red | Arquitectura | M / MB | Código / pesos | Core ML (estimación) |
|---|---|---|---|---|
| **SAM 2.1 tiny** | Hiera; máscara a partir de un toque o un rectángulo | 39 / 156 | Apache / [Apache](https://huggingface.co/facebook/sam2.1-hiera-tiny) | **[Core ML oficial de Apple](https://huggingface.co/apple/coreml-sam2.1-tiny)**: 67,1 + 10,2 + 2,1 MB. Holgado. No sabe qué es una pantalla: hay que darle la pista |
| SegFormer B0 (ADE20K) | Transformer jerárquico ligero, 150 clases | 3,75 / 15 | [«other», licencia de NVIDIA](https://huggingface.co/nvidia/segformer-b0-finetuned-ade-512-512), por leer | Holgado. ADE20K incluye pantallas [m]; revisar la licencia |
| [PixelwisePlanarity](https://github.com/alpayozkan/PixelwisePlanarity) (2026) | MoGe-2 L + 4 cabezas; planaridad por píxel | 335,6 / no leído | MIT / dice MIT, **pero parte de MoGe-2, hoy BY-NC-SA** | ≈0,67 GB: justo. Entrenada con Hypersim y ScanNet++ |
| [ZeroPlane](https://github.com/jcliu0428/ZeroPlane) | Transformer por consultas; una versión usa el codificador de DUSt3R | No leído | MIT / no los separa; DUSt3R es NC | Justo |
| [PlaneRecTR](https://github.com/SJingjia/PlaneRecTR) | Mask2Former con parámetros de plano | No leído | Apache / no los separa; ScanNet | ≈0,1–0,3 GB; atención deformable incómoda |
| SAM 3 | Segmenta por texto («pantalla») | 860 / 3.440 | [Propia, con solicitud](https://huggingface.co/facebook/sam3) | ≈1,7 GB: justo; solo para etiquetar datos |

Propuesta: los planos ya salen del LiDAR. Para pantallas, proyectar en la foto el rectángulo que halla `elementos.rs`, dárselo a SAM 2.1 tiny y rellenar dentro. No requiere entrenar.

## 9. Correcciones a los informes existentes

1. **Informe 10, DA3 Small «80 M»:** el fichero tiene **34,3 M** (137 MB). El 0,08B sale del README. La Base tiene 135,4 M, no 120.
2. **Informe 10, «DA3 Large: no comercial»:** la ficha de la 1.1 dice Apache y el README dice BY-NC. Seguir tratándola como NC, pero anotar la contradicción. La Large antigua está retirada por un fallo de entrenamiento.
3. **Informes 01 y 10, MoGe:** MoGe-2 también es ya BY-NC-SA, y sus pesos se han mudado a `microsoft/`. Los enlaces a `Ruicheng/moge-2-*` están vacíos.
4. **Investigación del 27-12, VGGT-μ «MIT / MIT»:** falta decir que destila de VGGT-Ω (NC). El tamaño queda confirmado: 483,6 MB, unos 242 en fp16.
5. **Investigación del 27-12, puntos comunes:** añadir LoMa. ALIKED + LightGlue, confirmado: 3,0 + 45,8 MB. ALIKED no se puede reentrenar con código oficial.
6. **Investigación del 27-12, «VGGT-1B fuera por licencia»:** existe la versión comercial; lo que la descarta es el tamaño y pedir acceso.
7. **Informe 02, MASt3R «~690 M (estimación)»:** confirmado por el fichero (≈689 M).
8. **Informe 10, PriorDA «Apache»:** el paquete incluye copias de DA-V2 B y L, que son BY-NC en origen.

## 10. No confirmado

- **Los pesos «comerciales» de LoMa:** la página de la publicación no se pudo abrir (403). Falta el nombre del fichero, qué tamaños hay y si son los que usa COLMAP. **Mirarlo antes de elegirlos.**
- Si los pesos ONNX de COLMAP tienen licencia propia: `LICENSE` solo cubre el programa.
- Tamaños de DSINE, MVSFormer++, SimpleRecon, ZeroPlane, PlaneRecTR, LoFTR y S2DNet.
- Pesos numéricos de las pérdidas de ALIKED, XFeat, RoMa v2, UFM y EfficientLoFTR.
- Pesos y licencia de DKT, SeeClear, MDA, VGG-T³ y UniT.
- Conversión a Core ML de ALIKED, LightGlue, XFeat o LoMa: una búsqueda, sin resultados. No prueba que no exista.
- Todo lo de Core ML es estimación; ninguna red nueva se ha convertido ni medido en el teléfono.
- Las búsquedas de novedades de 2026 fueron pocas: puede faltar alguna red.
