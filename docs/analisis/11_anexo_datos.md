# Datos públicos con LiDAR de iPhone/iPad y verdad fiable
27-12-2026. Solo lectura. Descargado: unos 40 MB (un zip de Zenodo) y trozos de índices de zip. No he creado cuentas ni aceptado nada.
**Cómo leerlo.** [V] = lo he comprobado yo (cabecera HTTP, índice del zip o fichero de licencia). [R] = lo dice su web o artículo. [B] = solo lo vi en un resumen de buscador, sin abrir la fuente. «No lo dicen» = no aparece donde he mirado. Las licencias son lectura mía, no consejo legal.

## Lo esencial
1. No he encontrado ningún conjunto con LiDAR de iPhone + escáner de precisión + objetos negros, brillantes o finos. **Ese hueco sigue abierto**; lo cubre mejor una grabación propia.
2. Dos novedades útiles sin cuenta: **ARDepthLimits** (iPhone 17 Pro, 9–74 cm, verdad independiente) y **LaMAR en bruto** (iPad/iPhone con confianza y trayectoria del propio aparato, más nubes NavVis).
3. **ARDepthLimits contradice el «LiDAR lee corto»** de nuestras notas: a 12–74 cm lee ~1 % LARGO. Ver más abajo.

## Tabla A · Se baja sin cuenta ni pedir acceso
| Conjunto | Aparato y LiDAR | Confianza / poses ARKit sin refinar | Verdad y precisión | Contenido | Total / mínimo útil | Licencia de los DATOS | Para qué |
|---|---|---|---|---|---|---|---|
| **ARDepthLimits 0.5** (2026) | iPhone 17 Pro, iOS 27; mapa 256×144 en formato 4K, **un solo píxel por fotograma** [V] | Sí / sí [R] | Cuadrado impreso de 50,22 mm visto por la cámara, más cinta de acero. Cuadrado medido a ±0,1 mm por extremo | Papel mate blanco y negro, 86–741 mm, inclinado 1–66° | **38 MB** | CC BY 4.0; código MIT [R] | Calibrar escala, ruido y confianza de cerca |
| **ARKitScenes** | iPad Pro, 256×192 | Sí / trayectoria `lowres_wide.traj`; si va refinada, no lo dicen | Láser FARO proyectado a 1920×1440; precisión: no lo dicen en su documentación | Salas | `3dod` 623 GB; raw: no lo dicen / **49 MB** por vídeo de upsampling | Apple, ver nota 1 | Entrenar y comprobar salas |
| **LaMAR raw** | iPad Pro e iPhone, 256×192 [V] | **Sí / sí, las del aparato** [V: `trajectories.txt`; R: ARKit] | Nubes y malla NavVis; precisión: no la he encontrado | Edificios grandes (CAB, HGE, LIN) | Total no lo dicen / **95 MB** la sesión más corta con profundidad; escáner 7–11 GB por sesión | **CC BY-SA 4.0** [V] | Deriva y cierre de bucles con poses reales |
| **MobileBrick** | Móvil de Apple con ARKit; mapa de baja resolución | Sí / no: poses procesadas | Forma exacta de LEGO (CAD) | 135 secuencias + 18 de examen | **13,1 GB** / por objeto, con rangos | **No la dicen para los datos**; MIT en el repositorio [V] | Objetos de cerca (ya en uso) |
| **MuSHRoom** | iPhone 12 Pro Max, Polycam | No / hay poses del móvil y de COLMAP | Malla y nube FARO | 10 salas | 56 GB iPhone + 3,9 GB verdad / **ver nota 2** | **CC BY 4.0** [V] | Mesas y monitores |
| **CroCoDL** | iPhone/iPad | No comprobado | Láser NavVis VLX [B] | Edificios y exterior | `ARCHE_D2` 29 GB; `-raw` 151 GB [V] | **No la dicen** en las fichas | Como LaMAR, peor licencia |
| **DTTD-Mobile** | iPhone 14 Pro; sensor 256×192, **guardado a 1920×1440** [V] | El artículo dice que sí; no la vi en el índice / OptiTrack | **No vale como verdad fina**: los modelos se hicieron con Polycam y el LiDAR del iPhone, retocados en Blender [R] | 18 objetos (latas, cajas, rotuladores), 100 escenas | 14 GB / una escena, con rangos | **MIT** [V] | Solo seguimiento con poses OptiTrack |
| **iLAUT** (bosque) | iPad Pro 2020, **solo nubes** | No / no | Escáner móvil ZEB Horizon, no trípode | 21 parcelas | 26 GB / 1,1 GB las nubes iPad | CC BY 4.0 [V] | Casi nada: sin mapas de profundidad |
| **Stack-LAUT** (madera) | iPad, solo nubes | No / no | RIEGL y Geoslam | Pilas de troncos | 8,1 GB / 0,41 GB iPad + 3,9 GB RIEGL | CC BY 4.0 [V] | Comparar nubes acabadas |
| **Erland y Gaulton 2026** | iPhone 12 Pro Max y 15 Pro, 40 escaneos cada uno, solo `.las` [V] | No / no | Cajas; 13 escaneos ZEB Horizon. Medidas de las cajas: no están en la ficha | Cajas a 0,01–1 m y más | **65 MB** | CC BY-NC 4.0 [V] | Diferencias entre modelos de iPhone |
| **Dolmen Wadi al-Hasab** | iPhone 13 Pro Max, Scaniverse, solo nube | No / no | Leica C10, **de 2013**: 13 años antes; ICP 2,7 cm | Monumento | 3,2 GB | CC BY 4.0 [V] | No sirve para precisión |
| **Apple_Lidar** (Zenodo 5115276) | iPad, LiDAR **suavizado** | No lo dicen | **Sin verdad** | RGB-D | 0,72 GB | CC BY 4.0 [V] | Imitar el sensor, no medirlo |
| **prml-vslam-record3d** | Record3D; aparato no lo dicen | Sin mirar | **Sin verdad** en la ficha | 8 escenas | 11,8 GB / 0,44 GB | CC0 [V] | Probar un lector `.r3d` |

### Sin LiDAR de iPhone, pero útiles para entrenar o simular (sin cuenta)
| Conjunto | Qué es | Tamaño | Licencia |
|---|---|---|---|
| **HAMMER** | L515, D435 y ToF Lucid; verdad de escáner y render; reflectante y transparente; 13 escenas | 170,5 GB en un zip; admite rangos [V] | MIT, «free to use for commercial purposes» [R] |
| **Hypersim** | Interiores sintéticos, verdad exacta | 1,9 TB; `ai_001_001.zip` 2,2 GB [V] | CC BY-SA 3.0 [R] |
| **DIODE** | Interior y exterior con láser | val 2,8 GB [V]; train 81 GB | MIT [R] |
| **ETH3D** | Láser + réflex | `courtyard` 0,5 GB [V] | CC BY 4.0 [R] |
| **VisTa3D** | D455 + luz estructurada, objetos finos; giroscopio y acelerómetro | **Al menos 22 GB**: la lista se cortó en 100.000 ficheros | MIT [V] |
| **NAVI** | Objetos con modelo 3D; sin LiDAR | 31 GB (v1.5) [V] | No la encontré en su README |
| **LingBot `mdm_depth`** | 3 M de pares RGB-D reales y simulados; no iPhone, según su ficha | No lo miré | Apache 2.0 (etiqueta) [V] |
| **WildRGB-D** | iPhone; según nuestras notas, cámara frontal: no es LiDAR | 3,37 TB; por categorías | MIT en el repositorio [V] |
| **ProcTHOR** | Casas sintéticas (generador) | No lo miré | Apache 2.0 en el código [V] |
| **CO3D** | Objetos en vídeo, sin LiDAR | 5,5 TB; subconjunto 8,9 GB | CC BY-NC 4.0 [V] |
| **ClearPose / TransCG** | Transparentes con cámaras RGB-D, no iPhone | No comprobado | MIT / CC BY-NC-SA 4.0 [V] |
| **Stanford-ORB** | Objetos brillantes escaneados, sin LiDAR | No lo miré | No la encontré |

**Nota 1 · ARKitScenes.** [LICENSE](https://github.com/apple/ARKitScenes/blob/main/LICENSE), [V]. Da dos permisos: uno no comercial y otro comercial si había menos de 700 millones de usuarios al mes antes de agosto de 2024. Hay que conservar el aviso al redistribuirlo entero y no usar el nombre de Apple para promocionar. El texto habla de «Apple Software»; el README remite a ese mismo fichero para usar los datos. Contradice dos notas nuestras que ponen «solo investigación» (`entrenamiento.md:140`) y «no comercial» (`textura.md:165`).
**Nota 2 · MuSHRoom.** Los zips de Zenodo que he listado son de 3,4–9,4 GB por sala, más 0,22–0,68 GB de malla. Nuestras notas dicen 0,22 GB para el iPhone de `computer`: será otro registro o una bajada parcial; no lo he aclarado. Poses de COLMAP aparte, 0,38 GB (13986996).

## Órdenes de descarga
```bash
# ARDepthLimits (bajado y abierto)
curl -L -o ardl.zip "https://zenodo.org/api/records/24572625/files/ARDepthLimits-0.5.zip/content"
# ARKitScenes: un vídeo de upsampling (LiDAR, confianza, láser y foto), 49 MB
A=https://docs-assets.developer.apple.com/ml-research/datasets/arkitscenes/v1
curl -O $A/upsampling/Validation/41069021.zip
# ARKitScenes raw por piezas: 47333462 -> lowres_depth 88 MB, confidence 3,6 MB, ultrawide 246 MB, .mov 527 MB
curl -O $A/raw/Training/47333462/lowres_depth.zip
python3 download_data.py raw --split Training --video_id 47333462 --download_dir D \
  --raw_dataset_assets lowres_depth confidence lowres_wide.traj     # guion del repositorio; no ejecutado
# LaMAR: sesión corta con profundidad, 95 MB; lista de cuáles la traen en metadata_phone.json
curl -O https://cvg-data.inf.ethz.ch/lamar/raw/HGE/sessions/ios_2022-01-18_17.45.22.zip
# MobileBrick: 13,1 GB, el servidor admite rangos (ya lo hace mobilebrick.py)
https://www.robots.ox.ac.uk/~victor/data/MobileBrick/MobileBrick_Mar23.zip
# MuSHRoom: registros 10151161 y 10154510 (iPhone), 10222321 (verdad)
curl -L -o computer.tgz "https://zenodo.org/api/records/10222321/files/computer_mesh_pd.tar.gz/content"
# DTTD-Mobile
https://huggingface.co/datasets/ZixunH/DTTD2-IPhone/resolve/main/DTTD-Mobile.zip
# HAMMER: 170 GB, usar rangos
https://www.campar.in.tum.de/public_datasets/2022_arxiv_jung/_dataset_processed.zip
```
Zenodo: iLAUT 5070671 · Stack-LAUT 14609648 · Erland 21651753 · Dolmen 22749488 · Apple_Lidar 5115276 · Record3D 20591352.
Algunos ficheros de ARKitScenes dan 403 porque no existen para ese vídeo (`highres_depth` de 47333462): el láser solo cubre una parte.
Hugging Face limitó por IP a mitad de la comprobación y pidió cuenta. No la usé: esos conjuntos pueden fallar a ratos.

## Tabla B · Cuenta, formulario o condiciones (solo apuntado; no he pedido nada)
| Conjunto | Lo que ofrece | Verdad | Tamaño | Condiciones |
|---|---|---|---|---|
| **ScanNet++ v2** | iPhone, `depth.bin` 256×192, IMU y **poses ARKit** (`pose_intrinsic_imu.json`), más `aligned_poses` llevadas a la malla. Confianza: su documentación no la menciona | Láser FARO Focus Premium, malla y nube; 1006 escenas | 1,5 TB por defecto; mínimo por escena: no lo dicen | Registro. Solo investigación y enseñanza sin lucro; prohíbe el uso comercial [B: [condiciones](https://scannetpp.mlsg.cit.tum.de/scannetpp/static/scannetpp-terms-of-use.pdf)] |
| **DTC** (Meta) | Unos 2.000 modelos 3D; secuencias con Aria, no iPhone | Luz estructurada, «millimeter-level» [R] | No lo miré | CC BY-SA modificada: no vender el material ni meterlo en un producto en venta. Usarlo es aceptar |
| **Replica** | Salas reconstruidas, sin iPhone | La propia malla | No lo miré | [Research Terms](https://github.com/facebookresearch/Replica-Dataset/blob/main/LICENSE) propias |
| **OmniObject3D** | Objetos escaneados, sin LiDAR de iPhone | Escáner 3D | 1,2 TB comprimido | CC BY 4.0, por `openxlab` (creo que pide cuenta; sin comprobar) |
| **DyCheck iPhone** | LiDAR de iPhone en escenas con movimiento, Record3D | **Sin láser** | No lo dicen | Apache 2.0; está en Google Drive, acceso sin probar |

**Aviso.** En Hugging Face hay copias de ScanNet++ iPhone sin registro ni licencia (`qitaoz/ScanNetpp_iphone`, 48 GB). Las condiciones originales restringen el reparto: **no conviene usarlas**.

## Sin confirmar o descartado
- **3RScan:** su web respondió 502; no lo he comprobado. Que yo sepa usa Tango, no iPhone.
- **Tanks and Temples:** web abierta; licencia y descarga sin leer. Sin LiDAR de iPhone.
- **SmartPortraits:** la verdad es una Azure Kinect y son personas. Licencia de los datos no encontrada (la CC BY-NC-SA que aparece es la del artículo).
- **IndoorTraj:** ninguna fuente encontrada. **RealityScan y ClearGrasp:** sin comprobar.
- **Vegetación con iPhone (22017998):** acceso restringido y CC BY-NC-ND.
- **Mobile-LIO (arXiv 2611.30166):** no es un conjunto nuevo; mide siete grabaciones de ScanNet++.

## Lo que dice ARDepthLimits (leído de sus tablas; un solo iPhone 17 Pro)
- **Escala:** el LiDAR lee más largo que la cámara, +1,0 % ± 0,23, y también frente a la cinta (0,9 % ± 0,4), a 12–74 cm. A 50 cm son unos 5 mm.
- **Por sesión y color:** blanco +1,03 % y +0,78 %; negro +1,06 % y +0,53 %. En papel mate, el negro no cambia mucho.
- **Ruido en el tiempo, todo quieto y confianza alta:** desviación de 0,25–0,33 mm entre 125 y 750 mm. Es repetibilidad, no exactitud.
- **Confianza alta:** desde unos 107–113 mm en octubre; en noviembre, en blanco, desde unos 147 mm. No es un umbral fijo.
- **Contraste:** nuestras notas sobre ARKitScenes dan ~20 mm CORTO a distancia de sala, con iPad de 2020. Aparato, distancia y método son distintos: **no aplicar una corrección única**. Conviene medir el teléfono del usuario; su app y su hoja impresa son abiertas (código MIT).
- **Límites:** un teléfono, papel mate, un píxel. No dice nada de brillo, bordes ni piezas finas.
- **Otro dato:** Mobile-LIO da 1,8–2,3 cm de error mediano por debajo de 3 m frente a láser, y 20–54 cm a 5–7 m [R].

## Simuladores de LiDAR de iPhone
| Fuente | Fórmula y parámetros | Código y licencia |
|---|---|---|
| **PromptDA** ([2412.14015](https://arxiv.org/html/2412.14015v3)) | Verdad reducida a 192×256; muestreo en rejilla deformada con paso 7; el resto se rellena con KNN pesado por parecido RGB. Número de vecinos, deformación y pesos: no los vi en el texto principal (hay suplemento) | Apache 2.0, **pero el simulador no está**: en el repositorio solo hay inferencia [V] |
| **MapAnything** | No imita al iPhone: con probabilidad 0,5 quita el 90 % de los píxeles válidos (`sparse_depth_prob`, `sparsification_removal_percent`) | Código Apache 2.0 [V] |
| **LingBot-Depth** ([2601.17895](https://arxiv.org/html/2601.17895v1)) | No imita al iPhone: estéreo simulado con SGM y ocultación del 60–90 % de los trozos de profundidad; los trozos mixtos se ocultan con probabilidad 0,75 | Apache 2.0; no encontré el simulador en el repositorio [V] |
| **ARKitScenes upsampling** | No simula: pares reales LiDAR + láser | Los datos de la tabla A |
| **SPAD real** ([2612.00730](https://arxiv.org/html/2612.00730)) | Rejilla nativa 116×92 en iPhone 15 Pro y 200×150 en iPad Pro 2020; ARKit entrega 256×192. Agrupa la profundidad de referencia por celda | Código: no lo miré |

**Idea para el nuestro:** bajar primero a ~116×92 y luego subir a 256×192 guiado por la foto, en vez de ir directo a 256×192; añadir un sesgo de escala por aparato (p. ej. ±1 %) y otro fijo. Es propuesta mía, sin probar; validarla con pares reales de ARKitScenes.

## Orden recomendado
1. **ARDepthLimits (38 MB):** hoy; ajusta el simulador de cerca.
2. **ARKitScenes upsampling:** seguir; es lo único sin cuenta con LiDAR + confianza + láser denso por fotograma.
3. **LaMAR raw:** empezar por la sesión de 95 MB; pasar a un escáner (7–11 GB) solo si sirve. Falta saber cómo casa cada sesión en bruto con el láser.
4. **MobileBrick:** seguir como examen de objetos; pedir a los autores la licencia de los datos si se fuera a publicar algo.
5. **MuSHRoom:** seguir para mesas y monitores; la licencia más clara.
6. **ScanNet++ v2:** el mejor en salas, pero pide registro y no admite uso comercial. Lo decide el usuario.
