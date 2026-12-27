# Cómo procesan por dentro los programas comerciales de fotogrametría y escaneo

Fecha: 27-12-2026. Solo información pública; sin descompilar, sin cuentas, sin enviar datos.

**Cómo leer las marcas**
- **[L]** página abierta y leída. **[B]** solo visto en el extracto del buscador; no abrí la página: compruébalo antes de citarlo.
- **⚠️ sin confirmar**: solo fuentes secundarias. **[I]** deducción mía, no lo dice la empresa.
- «**No encontrado**» = no apareció en esta búsqueda, que fue corta. **No equivale** a «no lo publican». No puedo afirmar «no lo publican» de ninguno, porque no revisé los manuales completos.

## 0. Lo más importante: cómo pesan el láser frente a las fotos

| Producto | Qué dice su documentación | Consecuencia |
|---|---|---|
| **PIX4Dmatic + PIX4Dcatch** (el caso más parecido: iPhone con LiDAR) | (a) Los mapas de profundidad entran ya en la **calibración**, activado por defecto [L][P1]. (b) La postura de ARKit deriva; las fotos recalculan la postura y con ella se recolocan los LiDAR [L][P2]. (c) Al fundir hay un parámetro **Distance**: «distancia mínima de un punto de profundidad a la nube densa para fundirlo», 0–0,5 m, **por defecto 0,025 m** [L][P3] | [I] Mandan las fotos donde existen; el LiDAR entra donde no hay punto fotográfico a menos de 2,5 cm. Es relleno, no promedio |
| **Metashape 2.3** | `Lock Transform` activado: el láser no se mueve y es la **referencia**. Desactivado: se ajusta. Grupo `Fixed`: se mueve en bloque sin deformarse. Malla con fuente «Laser Scans + Depth maps» [L][M1] | Tres estados claros: fijo, bloque rígido, libre. No encontré ningún peso numérico láser/foto |
| **Metashape 1.7 (manual)** | El láser se casa con las fotos por **imagen** (panorama esférico o mapa de intensidad). Después, los mapas de profundidad de las fotos «se funden» con la profundidad del láser [L][M2] | El láser se trata como una cámara más que trae profundidad. La fórmula de fusión no aparece ahí |
| **RealityScan / RealityCapture** | Registro del láser «Exact» conserva las posturas importadas: solo en respuestas del foro [B] ⚠️ [R4]. Oficial: *position/orientation prior hardness*, «cuanto mayor, más cerca queda de la postura previa» [L][R1] | Precisión y dureza separadas. No encontrado: peso láser/foto en el mallado |
| **iTwin Capture** | Importa y alinea fotos, vídeo y nubes [L][B1] | Reparto láser/foto: no encontrado |
| **Apple Object Capture** | El LiDAR añade puntos y el modelo sale de la **nube fundida**; mejora los objetos de poca textura [L][A2] | Pesos: no encontrado en la charla |
| **ReCap** | Dos caminos separados: «scan project» y «photo project» [L][D1] | Fusión automática láser+foto: no encontrada |

Aviso: en un usuario del foro de Epic, el láser ya registrado se desplazaba al añadir fotos [L][R5]. Es un caso aislado, pero muestra por qué hace falta un «fijar» explícito y comprobable.

## 1. Origen del motor

| Producto | Origen y fechas | Estado |
|---|---|---|
| **ReCap / ReCap Photo** | Realviz: activos comprados en mayo de 2008 [B][D2]. Alice Labs: otoño de 2011 [L][D3]. Allpoint Systems: anunciada en enero de 2013 (registro automático de nubes) [L][D3] | Prensa del sector; la nota de Autodesk dio error 403 |
| — ¿usa Acute3D? | Prensa de 2015: Autodesk tenía **derechos perpetuos** sobre tecnología de Acute3D y la había modificado; por eso la compra por Bentley no le afectaba [B][D4] | ⚠️ sin confirmar. No sé si el ReCap Photo actual aún la lleva |
| — ¿Skycatch / 3DR? | No encontré nada que lo respalde | **No darlo por bueno** |
| **RealityScan** | Capturing Reality (cofundadores Michal Jancosek y Martin Bujnak) pasó a Epic; anuncio del 9-3-2021 [B][R2] | Nota oficial localizada, no abierta (403) |
| — cambio de nombre | RealityCapture pasa a RealityScan 2.0 en junio de 2025 [B][R3] | ⚠️ (Wikipedia). La ayuda sí se titula ya «RealityScan Help» [L][R1] |
| **Metashape** | Desarrollado y firmado por Agisoft LLC [L][M2] | Licencias de terceros: no encontrado |
| **Pix4D** | Christoph Strecha como fundador venía en el encargo; no lo comprobé | Pendiente |
| **iTwin Capture** | Acute3D (Smart3DCapture; fundada en 2011 por Jean-Philippe Pons y Renaud Keriven), comprada por Bentley: anuncio del 10-2-2015 [B][B2] | Varias publicaciones coinciden; nota original no abierta |
| **Polycam** | Motor propio o ajeno: no encontrado. «Photo Mode usa Apple Object Capture en la nube» [B][Y2] | ⚠️ y es de su lanzamiento; puede estar anticuado |
| **Scaniverse** | La ficha de App Store sale hoy a nombre de Niantic Spatial [B][S1] | Fecha de compra y separación: sin confirmar |
| **KIRI Engine** | Modo sin rasgos: «Neural Surface Reconstruction» (NSR), malla a partir de campos de radiancia [L][K1] | Motor de su Photo Scan: no encontrado |
| **Matterport** | Cámara propia Pro3 con lidar [L][T1] | Compra por CoStar: sin comprobar |
| **Apple** | API `PhotogrammetrySession` en RealityKit [L][A1] | Motor propio; detalle interno no encontrado |

## 2. Pasos del proceso y formatos

| Producto | Proceso | Entrada → salida |
|---|---|---|
| **Metashape** [L][M2] | Puntos comunes → ajuste en bloque → mapas de profundidad por pares → mapa combinado por cámara (lo redundante filtra errores) → nube con filtro y confianza → malla → textura | Fotos, E57, PTX, LAS/LAZ, PTS → OBJ, PLY, E57, GeoTIFF… |
| **RealityScan** [L][R1][R6] | Rasgos → alineación en *componentes* → (borrador: solapamiento y reducción de imagen propios, ajuste final opcional) → modelo → textura | Fotos y LiDAR → malla; la 2.1 añade mallado selectivo por clases LiDAR y exporta profundidad, máscaras, normales y COLMAP |
| **PIX4Dmatic** [L][P1] | Calibrar → nube de profundidad → densificar → **fundir** → malla → DSM → ortofoto | `Image.jpg` + `DepthMap.tiff` + `Confidence.tiff` → LAS y otros |
| **ReCap** [L][D1] | Escáner: importar → indexar → RCS/RCP → limpiar. Fotos: revisar → nube → malla | Nativos de escáner y E57 → RCS/RCP; fotos → malla, nube, ortofoto [D5] |
| **iTwin Capture** [L][B1] | Importar → aerotriangulación → reconstruir → verificar y retocar | Imágenes, vídeo, nubes → mallas, splats y otros |
| **Apple** [L][A1] | Carpeta de imágenes → sesión → petición con nivel de detalle | HEIC con profundidad y gravedad, máscara opcional → USDZ, USDA, OBJ |
| **Polycam** [L][Y1] | Captura → proceso en móvil o nube → plano o malla | → OBJ, DAE, FBX, STL, DXF, PLY, ESX |
| **Scaniverse** [L][S1] | Captura → splat o malla; unión de varios barridos en un sitio | → SPZ, PLY, GLB, FBX |
| **KIRI** [L][K1][K2] | Fotos o vídeo → servidor → malla | Formatos: no revisados |
| **Matterport** [L][T1] | Captura → gemelo digital | → E57 y otros; pasos internos no encontrados |

## 3. Qué han publicado

**Artículos**
- **Acute3D/Bentley.** Vu, Labatut, Pons y Keriven, «High Accuracy and Visibility-Consistent Dense Multiview Stereo», IEEE TPAMI 34(5), 889–901, 2012, DOI 10.1109/TPAMI.2011.172 [B][X1]. Nube casi densa → corte mínimo s-t con visibilidad (quita atípicos y da la superficie inicial) → refinado variacional de la malla contra las fotos. Dos de los autores (Pons y Keriven) fundaron Acute3D. Que el producto actual siga ese algoritmo es [I].
- **Capturing Reality.** Jancosek y Pajdla, «Exploiting Visibility Information in Surface Reconstruction to Preserve Weakly Supported Surfaces» [B][X2]. Recupera superficies con pocos puntos usando los rayos de visión: el espacio vacío observado delata la pared. Es la publicación más útil para paredes lisas. Que RealityScan lo use hoy es [I].
- **Pix4D (Strecha).** Solo confirmé que su banco de pruebas multivista sirve para medir el trabajo de Vu et al. [B][X1]. Sus artículos de precisión: pendientes.

**Patentes: ninguna comprobada.** Google Patents devolvió 503 y FreePatentsOnline no respondió. De memoria, **sin verificar**: US 8.879.828 y US 10.848.731, de Matterport, sobre captura y alineado de escenas 3D. No las uses hasta leer titular y reivindicaciones. Para las demás empresas no tengo ningún número.

**Charlas.** Apple WWDC21, sesión 10076 [L][A1], y WWDC23, sesión 10191 [L][A2].

## 4. Aparato o nube

| Producto | En el aparato / equipo propio | En la nube |
|---|---|---|
| ReCap Photo | Edición. Un foro de Autodesk dice que no hay reconstrucción local [B][D6] | Reconstrucción [L][D1]; hasta 2000 imágenes aéreas desde 2023 [L][D7] |
| iTwin Capture | Engine en equipo propio [L][B1] | Cloud Services, opcional [L][B1] |
| PIX4Dcatch / matic | El móvil capta imagen, profundidad y confianza; matic procesa después [L][P1] | PIX4Dcloud existe; reparto no revisado |
| Metashape | Todo local o en red propia [L][M2] | Opción en nube: no revisada |
| RealityScan (escritorio) | Alineación con GPU en el PC [L][R1] | App móvil: no revisada |
| Polycam | Modo Space con LiDAR, sin conexión [B][Y3]; espacios sin LiDAR: móvil (rápido) o nube (máximo detalle) [L][Y1] | Object, 360 y splats [B][Y3] |
| Scaniverse | Splats ilimitados en el teléfono [L][S1]; «cerca de un minuto» en 2024 [B][S2] | Desde el nuevo servicio, splats y sitios multiusuario [L][S1] |
| KIRI | Captura | Fotos y vídeos se suben y se procesan en servidor [L][K2] |
| Apple | Desde 2023, captura **y** reconstrucción en iOS [L][A2]; antes, en Mac [A1] | Ninguna descrita en las charlas |
| Matterport | — | No encontrado |

## 5. Control de calidad

**Umbrales que Pix4D sí publica** (informe de PIX4Dmapper) [L][P4]:

| Indicador | Verde | Amarillo | Rojo |
|---|---|---|---|
| Imágenes calibradas | >95 % en un bloque | 60–95 %, o >95 % en varios bloques | <60 % |
| Cambio de focal al optimizar | <5 % | 5–20 % | >20 % |
| Coincidencias por imagen (escala >1/4) | >1000 | 100–1000 | <100 |
| Coincidencias por imagen (escala ≤1/4) | >100 | 50–100 | <50 |
| Error en puntos de control | <2×GSD | >2×GSD, o sin puntos | >4×GSD |
| Solapamiento por píxel (mapa) | >5 imágenes | bajo | bajo |

Muestra además error de reproyección medio, incertidumbre de posición y giro de cada cámara, error por eje de puntos de control y de comprobación, y error de longitud en barras de escala. GSD = tamaño real de un píxel en el objeto.

| Producto | Control de calidad |
|---|---|
| **Metashape** [L][M2] | Punto de **control** ajusta; punto de **comprobación** solo valida (casilla activada o no). RMS en XY, Z, total y píxeles. Barras de escala también divididas en control y comprobación, incluso entre cámaras. Calidad de imagen <0,5: recomienda desactivarla. Confianza de punto = nº de mapas de profundidad que lo apoyan. El error se pondera por la escala a la que se detectó el rasgo |
| **RealityScan** [L][R1] | Recomienda reproyección máxima de 3 px y solapamiento >60 %; «Low» si es <20 %. Precisión editable de puntos y distancias definidas |
| **ReCap Photo** [L][D5][D7] | Puntos de control, GSD automático, PPK/RTK e informe de precisión; umbrales no encontrados |
| **iTwin Capture** [L][B1] | Puntos de control, retoque y verificación; umbrales no encontrados |
| **Apple** [L][A2] | Dial de captura por zonas; elige solo tomas nítidas y bien expuestas; sin informe métrico en lo leído |
| **Polycam, Scaniverse, KIRI, Matterport** | Informe de error con puntos de comprobación: no encontrado |

## 6. Casos difíciles

| Caso | Qué dicen |
|---|---|
| **Pared lisa** | Pix4D: la nube fundida es más completa donde la textura es homogénea [L][P1]. Apple: el LiDAR recupera asiento y respaldo de una silla sin textura [L][A2]. Metashape: evitar objetos sin textura y escenas del todo planas [L][M2]. Polycam: placa de yeso recién pintada, sin textura suficiente para fotos [L][Y1]. RealityScan: sensibilidad «Ultra» capta más en textura débil, pero mete puntos de ruido [L][R1] |
| **Brillos y transparencias** | Metashape: evitar; si no, cielo nublado [L][M2]. Apple: evitar incluso con LiDAR [L][A2]; difuminar la luz [L][A1]. Pix4D: usar profundidad para tapar los huecos de zonas reflectantes [L][P3]. KIRI: asegura resolverlos con NSR [L][K1]; es publicidad, sin cifras de error |
| **Negro** | No encontré ninguna indicación específica |
| **Piezas finas** | Apple: evitar estructuras muy finas [L][A2]. Metashape: un filtro de profundidad fuerte puede borrarlas; para malla usa «Mild» por defecto [L][M2] |
| **Huecos** | Metashape separa: sin interpolar (solo lo medido), interpolado (por defecto) y extrapolado (sin huecos) [L][M2] |

Contradicción útil: Pix4D propone LiDAR para zonas reflectantes y Apple desaconseja esos objetos aun con LiDAR. [I] Regla prudente: en brillos, aceptar el LiDAR solo con confianza alta y coherencia entre varias vistas, y marcarlo como dudoso.

## 7. Qué copiar (por orden)

1. **Corregir la postura antes de fundir**: ajustar con fotos + profundidad y recolocar después cada mapa LiDAR. [P2]
2. **Fusión por relleno**: foto primero; LiDAR si no hay punto fotográfico cerca. Empezar en 2,5 cm y calibrar con piezas medidas. [P3]
3. **Guardar los datos crudos**: imagen, profundidad y confianza por toma. [P1]
4. **Tres estados para un escaneo**: fijo, bloque rígido, libre. Comprobar al final que lo fijo no se movió. [M1]
5. **Precisión y dureza separadas** en las posturas previas. [R1]
6. **Control ≠ comprobación**, también con distancias de cinta métrica: unas ajustan, otras solo examinan. [M2]
7. **Semáforo con umbrales escritos**, tomando los de Pix4D como arranque; están pensados sobre todo para mapeo, así que hay que recalibrarlos. [P4]
8. **Confianza por punto** según cuántas vistas lo apoyan. [M2]
9. **Captura guiada**: rechazar borrosas y enseñar qué zonas faltan. [A2]
10. **Medido e inventado por separado**: hueco rellenado, en otro color; filtro suave si hay piezas finas. [M2]

Para más adelante: visibilidad con corte mínimo para paredes con pocos puntos [X1][X2]. Los artículos describen el método; antes de reutilizar código o de publicar una app habría que mirar licencias y patentes, que aquí no pude comprobar.

## 8. Lagunas

- Patentes de todas las empresas; motor actual de ReCap Photo; origen Skycatch/3DR.
- Peso numérico láser/foto en RealityScan, Metashape, iTwin Capture y Apple.
- Manual técnico de iTwin Capture, artículos de Strecha, ayuda de Polycam (403), proceso interno de Matterport.
- El manual de Metashape leído es el **1.7 (2021)**, desde la copia de una universidad: el PDF de agisoft.com no descargó. Lo de láser sí está contrastado con la ayuda oficial de la 2.3 (sept. 2026); lo demás puede haber cambiado.
- El informe de Pix4D es de PIX4Dmapper; no comprobé que matic use los mismos umbrales.

## Fuentes

- [P1] https://support.pix4d.com/hc/en-us/articles/4414523101073
- [P2] https://www.pix4d.com/blog/pix4dmatic-fusion-lidar-photogrammetry-point-clouds
- [P3] https://support.pix4d.com/hc/en-us/articles/4407691070097
- [P4] https://support.pix4d.com/hc/en-us/articles/202558679
- [M1] https://agisoft.freshdesk.com/support/solutions/articles/31000168474
- [M2] https://moodle2.units.it/pluginfile.php/401624/mod_resource/content/0/metashape-pro_1_7_en.pdf (flujo láser 1.7–1.8, oficial: https://agisoft.freshdesk.com/support/solutions/articles/31000159101)
- [R1] https://rshelp.capturingreality.com/en-US/appbasics/alignsettings.htm
- [R2] https://www.epicgames.com/site/en-US/news/capturing-reality-is-now-part-of-epic-games
- [R3] https://en.wikipedia.org/wiki/RealityCapture
- [R4] https://forums.unrealengine.com/t/how-to-merge-align-2-laser-scan-components-imported-with-an-exact-registration/2418588
- [R5] https://forums.unrealengine.com/t/keeping-my-lidar-scans-fixed-when-aligning-images/2484436
- [R6] https://dev.epicgames.com/documentation/realityscan/realityscan-2-1
- [B1] https://www.bentley.com/en/products/itwin-capture-modeler/
- [B2] https://lidarmag.com/2015/02/11/bentley-acquires-acute3d-to-advance-reality-modeling/
- [D1] https://help.autodesk.com/cloudhelp/ENU/Reality-Capture/files/Getting_Started/about_reality_capture.html
- [D2] https://digitalproduction.com/2008/05/07/autodesk-uebernimmt-die-aktiva-von-realviz-dem-entwickler-von-software-zur-bearbeitung-bildbasierte/
- [D3] https://www.geoweeknews.com/articles/autodesk-acquires-allpoint-systems/
- [D4] https://schnitgercorp.com/2015/02/10/bentley-acquires-maker-of-123d-catch-technology/ (atribución probable: el buscador mezcló varias fuentes y esta no se dejó abrir)
- [D5] https://aps.autodesk.com/reality-capture-api
- [D6] https://forums.autodesk.com/t5/recap-forum/why-can-t-i-calculate-photos-locally-in-recap-photo/m-p/7515202
- [D7] https://help.autodesk.com/cloudhelp/ENU/RealityCapture-New/files/WN_Archive/WN_Archive_2023/WN_Additional_Updates_23.html
- [Y1] https://poly.cam/blog/lidar-vs-photogrammetry-which-3d-scanning-method-is-right-for-you y https://apps.apple.com/us/app/polycam-3d-scanner-modeling/id1532482376
- [Y2] https://www.hackster.io/news/polycam-launches-photo-mode-brings-high-accuracy-3d-scanning-to-all-iphones-cb12b94afba2 (atribución probable, no abierta)
- [Y3] https://learn.poly.cam/hc/en-us/articles/30549172696084
- [S1] https://apps.apple.com/us/app/scaniverse-3d-scanner/id1541433223
- [S2] https://nianticlabs.com/news/scaniverse4
- [K1] https://www.kiriengine.app/features/featureless-object-scan
- [K2] https://www.kiriengine.app/faq/how-does-kiri-engine-process-the-files
- [T1] https://matterport.com/
- [A1] https://developer.apple.com/videos/play/wwdc2021/10076/
- [A2] https://developer.apple.com/videos/play/wwdc2023/10191/
- [X1] https://hal.science/hal-00712178 (abierta, sin texto útil; datos del extracto del buscador)
- [X2] título visto en el extracto del buscador, sin enlace directo recuperado; la dirección que probé, https://www.hindawi.com/journals/isrn/2014/798595/, es de memoria y dio 403
