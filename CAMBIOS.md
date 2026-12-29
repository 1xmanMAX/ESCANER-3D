# Cambios

## 0.23.0 (en preparación)

- **Crear la escena de un sitio, más rápido:** en calidad Estándar trabaja con las fotos más pequeñas. En dos salas se ve y se lee lo mismo, y en el ordenador tarda alrededor de un 40 % menos.
- **TestFlight:** proceso para compilar con Xcode 26, firmar y subir (docs/TESTFLIGHT.md).

## 0.22.0 (2026-12-28)

- **Poner las fotos, con la mitad de memoria:** en una sala con 334 fotos, de 2,5 a 1,2 GB en el ordenador, y una cuarta parte más rápido. La imagen sale igual de bien.
- **Corregido un cierre** con modelos sin color al limpiar, simplificar o buscar bordes.

## 0.21.1 (2026-12-28)

- **Bordes finos, sin inventar:** la 0.21.0 alargaba mal alrededor de uno de cada cinco bordes en escaneos reales. Ahora exige más acuerdo entre las fotos: en tres salas nuevas, 7 bien, 3 dudosos y ninguno mal. A cambio, se
  quedan sin arreglar dos de cada tres de los que antes salían bien. En el portátil de prueba no se pierde nada: se ve el 73 % del marco.

## 0.21.0 (2026-12-28)

- **Las fotos se ponen una sola vez:** al volver a abrir un escaneo se ve el modelo ya hecho. Si se sale a mitad, sigue en segundo plano mientras la app esté abierta, y solo se repite si cambia la forma o se pide en «Más › Volver a poner las fotos».
- **Bordes finos en los espacios:** el LiDAR pierde de 1 a 4 cm en el canto de un portátil, una pantalla o una mesa. Ahora las fotos dicen dónde acaba cada cara plana. En una prueba con un portátil de marco
  de 6 mm, el marco que se ve pasa del 38 al 73 %. Solo cambia el modelo con fotos: «Medir» sigue usando lo que vio el LiDAR. Se quita en Laboratorio.
- **Informe:** apunta si la posición de cada foto casa con el seguimiento, para poder corregir las fotos corridas.

## 0.20.1 (2026-12-28)

- **Escenas sin huecos en los bordes:** el visor de la app dejaba de pintar las manchas grandes cuando su centro quedaba fuera de la pantalla, aunque asomaran.
- **Escena compartida sin agujeros:** al aligerar una escena grande se tiraban manchas que hacían falta, y podía quedar un hueco negro. Ahora se funden con las de al lado. En cuatro escenas de prueba
  pesa entre 6,5 y 8,6 MB.

## 0.20.0 (2026-12-27)

- **Pasear por una escena:** al abrir la escena de un sitio, un deslizador lleva por donde pasó el iPhone y se mira alrededor con el dedo. Así no se sale de lo grabado, que es donde se ve bien. «Girar» vuelve
  a la vista de siempre; los objetos se abren girando.
- **Compartir una escena como página web:** un solo `.html`, con el paseo dentro, que se abre en cualquier navegador y en la propia app. Una sala de 300.000 manchas pasa de 28 a 6 MB y se ve casi igual.
- **La escena no se pierde:** la de un escaneo con LiDAR tiene su botón «Escena» en el resultado, y la hecha solo con fotos ya se guarda en la biblioteca.
- **Crear una escena:** textos sin jerga, y dice cómo grabar para que salga bien.

## 0.19.0 (2026-12-27)

- **Solo fotos con menos de 30 fotos: más completo.** La app mide dos veces, la segunda con las cámaras ya corregidas. En seis objetos nuevos, elegidos por sorteo, con 20 fotos la superficie a menos
  de 2 mm sube del 54 al 68 % de media y ganan los seis. Tarda alrededor de un 20 % más.
- **Lo que sigue saliendo mal:** con LiDAR y unas 20 fotos todavía puede quedar superficie doble en algunos objetos (dos de esos seis, un 28 y un 35 %). Con unas 60 fotos hay menos.
- **Tamaño de los espacios:** el LiDAR solo se corrige si las dos mitades del recorrido ven, cada una por su cuenta, el mismo error.
- **Comparar todas las fotos entre sí:** en una habitación avisa de que suele dar peor forma que el LiDAR solo. En tres habitaciones reales, la superficie a menos de 1 cm bajó entre 2 y 14 puntos.

## 0.18.2 (2026-12-27)

- **Medidas de los espacios:** la 0.18 cambiaba el tamaño del modelo aunque dedujera que el LiDAR medía de más o de menos solo medio punto. Una corrección tan pequeña no se distingue del
  ruido, así que ahora solo se corrige a partir de un 2 %. En siete habitaciones reales lo deducido se quedó siempre por debajo de un 1 %. El informe apunta lo deducido y lo aplicado.

## 0.18.1 (2026-12-27)

- **Escaneos largos de un espacio:** corregir el recorrido gasta la mitad de memoria (de 1,7 a menos de 1 GB en uno de 6 minutos, en el ordenador). El informe apunta cuánto
  tarda y cuánto ocupa en tu iPhone.
- **COLMAP en «Probar otros motores»:** el programa abierto de referencia, compilado para el iPhone, coloca las fotos y nuestro motor mide la forma. En un Mac, con 24 fotos, tarda
  unos 2 minutos frente a los 15 segundos del nuestro.
- **Escena con calidad de foto:** si el iPhone no tiene lo que hace falta, lo dice en vez de cerrarse.

## 0.18.0 (2026-12-27)

- **Objetos mucho más completos con pocas fotos:** se tiraban puntos que las fotos habían medido bien, y mandaba el LiDAR, que es menos fino. En seis objetos reales con 20 fotos, la
  superficie a menos de 2 mm sube del 63 al 77 % de media, y el error baja de 2,1 a 1,2 mm. Con 60 fotos, del 85 al 86 %. Vale también para «Solo fotos».
  En doce objetos que no se usaron para ajustar nada: con 20 fotos, del 37 al 48 % con LiDAR y del 24 al 38 % solo con fotos; con 60, del 56 al 57 % y del 52 al 56 %.
- **Objetos sin segunda piel:** el LiDAR ya no rellena a unos milímetros de lo que han medido las fotos. En los mismos seis objetos, la superficie doble
  baja del 13 al 7 %. En dos de ellos se pierde algo de lo más fino. En los doce objetos nuevos, con 20 fotos no baja (14 %); con 60, del 10 al 8 %.
- **Sin segunda capa al volver a una zona, mientras escaneas un espacio:** la app reconoce que ha vuelto, corrige todo el recorrido en segundo plano y rehace solo lo que se ha
  movido. En cinco lugares reales que no se usaron para ajustarlo, la superficie doble al terminar baja del 13 al 3 % de media, y
  la que se ve al volver a una zona, del 15 al 6 %.
  El LiDAR suele medir algo de más: se deduce cuánto y se corrige.
  «Añadir más datos» recuerda el recorrido, para que lo nuevo no salga en otra capa.
- **Paredes, techos y mesas sin escalones:** al enderezar una pared, la parte corregida se une con la de al lado poco a poco, en vez de con un corte. En pruebas con la forma exacta,
  los escalones bajan a un tercio y el error también baja.
- **Bordes limpios en los espacios:** donde acaba lo escaneado ya no quedan flecos ni dientes de sierra.
- **Solo fotos:** las fotos que no encajan con sus vecinas, por ejemplo entre mesas iguales, se detectan y se recolocan o se dejan fuera.
- **Tamaño real en «Solo fotos»:** en Medir, toca los dos extremos de algo que hayas medido y escribe cuánto mide. El modelo entero pasa a su tamaño.
- **Solo fotos:** si el motor de Apple falla con un objeto, se prueba también con el nuestro. Para una habitación se avisa: hoy, sin LiDAR, sale casi vacía.
- **Espacio con las dos cámaras** (Crear › Otras formas), a prueba: la principal y la gran angular fotografían a la vez mientras escanea el LiDAR, sin ARKit. En dos salas de
  prueba, la superficie que se queda sin foto baja del 26 al 8 % y del 24 al 4 %; la forma sale igual que con el escaneo normal.
- **Cerrar agujeros** (Editar): la app propone los que puede cerrar siguiendo la superficie, de 5 a 20 cm; se tocan para ponerlos o quitarlos, y se puede deshacer.
- **Poner las fotos sobre el modelo**, con la mitad de memoria y un tercio menos de tiempo en escaneos grandes, y sin aclarar las habitaciones oscuras.
- **Corregir la posición al terminar**, más rápido: las fotos se leen en paralelo.

## 0.17.0 (2026-12-27)

- **Un solo formato para compartir:** «Compartir» envía siempre un `.html` que se ve en cualquier navegador y que la propia app vuelve a abrir (Biblioteca › Abrir un archivo
  compartido). USDZ, GLB, OBJ y los demás siguen en «Más».
- **Editar** (botón nuevo en el resultado): la app busca lo que sobra (motas, trozos sueltos, lo visto por un hueco) y lo marca en naranja; también se puede tocar un trozo o
  rodearlo con el dedo. «Limpiar» alisa el ruido sin redondear los cantos (en una mesa real, de 3,0 a 1,9 mm
  de aspereza; no hace las medidas más exactas). Todo se puede deshacer, y vale también cuando ya no quedan las fotos.
- **El núcleo se compila para el A14 o posterior** (antes, para un procesador genérico de 2013), y el informe de cada escaneo apunta cuánto tarda, cuánta memoria usa y cuánto
  calienta cada paso en tu iPhone.
- **Fotos más nítidas en los escaneos:** la app cuenta también lo que se mueve el iPhone de lado (de cerca, lo que más borra la foto), espera al momento más quieto y limita la
  exposición.
- **Captura guiada de Apple:** muestra sus avisos, guía tres vueltas y permite girar el objeto. Sus fotos se colocan además con nuestro motor, así que «Mejorar» afina también esos modelos.
- **Al terminar se borra lo pesado** de los escaneos nuevos (Ajustes › Espacio): al volver a la biblioteca queda la versión final, comprobada antes.
- **Probar otros motores** (Crear › Solo fotos): las mismas fotos con nuestro motor nuevo, que las coloca sin ARKit ni LiDAR, con el de Apple o con los dos, y se compara tiempo,
  memoria y resultado. El modo normal no cambia.
- **Solo fotos, también con las del carrete:** se aprovecha la posición que calcula Apple para pasar nuestra fotogrametría y poner el color a resolución completa.
- **Compartir como página web:** un solo archivo `.html` con el modelo, la Foto 3D o el recorrido 360 dentro. Se abre en cualquier navegador reciente, sin conexión y sin
  instalar nada: se gira, se acerca y, en un recorrido, se avanza con flechas. Usa WebGL 2, propio y sin bibliotecas; WebGPU no funciona al abrir un archivo del disco.
- **Recorrido 360 con fotos de verdad y completo:** aparecen 20 puntos que cubren toda la esfera; al apuntar a cada uno y parar, el iPhone hace a la vez una foto con la
  principal y otra con la gran angular, con todo su procesado y enfocando cada vez, en lugar de usar fotogramas de vídeo. Si falta alguno, avisa. Sale a 8192 píxeles.
- **Guardar solo la versión final** («Más»): deja el modelo con fotos y una malla ligera para medir, y borra fotos, volumen y grabación. En tres escaneos reales, de unos 200 MB a
  1–2 MB. Antes comprueba que el modelo está entero; pide confirmación.
- **Recorrido 360: lo recto sale recto.** Pantallas, tabletas y cantos cercanos ya no se doblan: cada foto se coloca respetando sus líneas rectas. La curvatura de los cantos a
  menos de 1,3 m baja de alrededor del 1,2 al 0,25 % de su largo.
- **Recorrido 360 en la mitad de tiempo y memoria.**
- Foto 3D: donde un objeto sigue por detrás de otro, el borde se difumina en vez de acabar en escalera.

## 0.16.0 (en preparación)

- **Menos paredes dobles, también las que causaba ARKit:** al terminar un escaneo con LiDAR y fotos, la app corrige por dónde se movió el iPhone y vuelve a fundir lo medido. En
  cuatro habitaciones reales, la superficie con doble capa baja del 4,2 al 1,4 % de media. Solo se cambia si mejora y cubre lo mismo. Sirve también para escaneos
  anteriores que conserven sus datos: botón «Mejorar».
- **Medidas más exactas:** el LiDAR del iPhone mide hasta un 5 % de más según la escena; se deduce con las fotos y se corrige.
- **Foto 3D con varias cosas en primer plano:** cada objeto va en su capa y ya no se estiran entre sí; lo que corta el borde de la foto pasa al fondo. A las personas no se
  las parte.
- **Recorrido 360: los monitores negros cercanos salen enteros.** Lo negro toma la distancia del plano que lo rodea antes de unir las fotos, y las costuras no se casan en
  dibujos repetidos, como unas persianas.
- **Recorrido 360: avisa si te separas del punto de giro** más de 40 cm, porque ahí lo cercano deja de casar.

## 0.15.0 (en preparación)

- **Foto 3D con el fondo como un mural:** la persona o el objeto conserva su relieve y el fondo va sobre una superficie suave. Mesas, monitores y cables ya no se rompen al
  girar, el giro sube de 6° a 8° y el archivo pesa la mitad (0,3 MB en una prueba con fotos pequeñas).
- **Pantallas negras en la Foto 3D y el 360:** se reconocen y se les pone su plano antes de pintar, porque el LiDAR no mide bien lo negro.
- **Todo se ve a pantalla completa, como una foto en el iPhone:** modelos, fotos 3D, recorridos 360 y escenas comparten el mismo visor. Al tocar, aparecen o se esconden
  los botones, a los lados: a la izquierda, cómo verlo; a la derecha, qué hacer con ello. Lo técnico está en «Más».
- **Foto 3D con mejor contorno:** la foto principal se recorta con BiRefNet_lite, que en personas simuladas deja el borde a 0,7 píxeles en lugar de 1,6. Añade 50 MB. Si no
  hay memoria libre, se usa el recorte de Apple.

## 0.14.0 (en preparación)

- **Foto 3D rehecha desde cero:** la foto principal se ve tal cual, con la figura en relieve delante y el fondo completo detrás. Las demás fotos solo rellenan lo tapado, y
  si no encajan se descartan. Ocupa un solo archivo, `.foto3d` (0,6 MB en una prueba con fotos de baja resolución). Las antiguas se pueden rehacer, y un botón
  borra las fotos de origen.
- **Recorrido 360 con motor nuevo:** las fotos de cada giro se ajustan entre sí por puntos comunes, se cortan por donde coinciden y se mezclan en varias bandas. En dos
  giros reales, el desajuste en las costuras baja de 6,8 a 1,1 y de 14,2 a 1,6 píxeles.
- **Recorrido 360 con las dos cámaras a la vez:** la ultra gran angular abarca y la principal pone el detalle; la posición la calcula la app con el giroscopio, el LiDAR y
  los puntos comunes, sin ARKit. Hacia el techo y el suelo bastan cuatro fotos. Sin probar en un iPhone: el botón «Una cámara» vuelve al modo anterior.
- **Los modelos con fotos ocupan unas seis veces menos:** se guardan en un formato propio, `.esc3d`. Un escaneo real de 237 000 triángulos pasa de 22,8 a 3,65 MB sin
  perder triángulos. Para compartir se convierte a USDZ o GLB en el momento.
- **Los escaneos oscuros se aclaran:** con una pantalla encendida delante, el iPhone baja la exposición y el resto salía casi negro.

## 0.13.1 (sin publicar)

- **Habitaciones sin paredes dobles:** en un espacio la forma es la del LiDAR y las fotos solo ponen el color. La mejora con fotos de la 0.13.0 pasaba la superficie
  con doble capa del 1,5 al 10,7 % en una sala real. En los objetos, el cambio se rechaza si aparecen capas dobles o más ruido.
- **Recorrido 360 sin zonas vacías por sorpresa:** cada tramo se marca solo cuando hay foto, se puede girar unas cinco veces más rápido y se piden tres vueltas.
- **Objetos que se pueden rodear:** primero, la captura guiada de Apple; su modelo se puede medir, recortar y exportar.
- **Laboratorio › Grabar con dos cámaras:** principal, ultra gran angular y LiDAR a la vez, con la posición calculada por la app. De ahí saldrán el 360 y la Foto 3D nuevos.

## 0.13.0 (sin publicar)

- **Foto 3D (nuevo):** enmarca a una persona o un objeto, pulsa y muévete un poco a los lados. Lo de delante queda en 3D con sus fotos; el fondo, detrás como un
  mural con relieve. Se gira arrastrando o moviendo el iPhone, y no deja llegar a lo que no se escaneó. Se puede compartir como vídeo.
- **Recorrido 360 (nuevo):** gira en un sitio, camina y vuelve a girar; luego se recorre como en Street View, con flechas y un plano. Lo que no se fotografió desde un
  punto se rellena con fotos hechas desde otros, colocadas gracias al LiDAR. Cada punto es también una foto 360 estándar que se puede compartir.
- **Interfaz por lo que quieres hacer:** escanear un objeto, escanear un espacio, Foto 3D o Recorrido 360. Lo que mejora la calidad va ya puesto y arranca solo al terminar;
  lo técnico y experimental está en Ajustes › Laboratorio.
- **La mejora de calidad ya no borra pantallas negras ni mesas lisas:** donde las fotos no pueden medir, se queda lo que midió el LiDAR.
- El modelo se pinta con las fotos más nítidas: ahora se detectan las movidas.

## 0.12.0 (sin publicar)

- **«Máxima calidad»:** la fotogrametría propia pasa a ser el botón recomendado, ahora corrigiendo ella misma la posición de las fotos y enderezando después
  pantallas y libros. **Con fotos y LiDAR reales** (un coche de LEGO grabado con un móvil, forma exacta conocida): 0,84 mm de error frente a 1,52 del LiDAR, y del 50
  al 83 % de la superficie a menos de 2 mm. En una GPU de Apple, cerca de 1 s por foto. Un solo objeto real medido.
- **Con el iPhone en vertical**, el reconocimiento de objetos recibe las fotos derechas; antes le llegaban tumbadas.
- Corregir objetos ya no estira el pie de un monitor.
- Preparada, pero sin incluir: Depth Anything 3 en Core ML, con las fotos en vertical u horizontal. En ese mismo objeto real da 1,26 mm y ocupa 600 MB más.

## 0.11.0 (sin publicar)

- **Fotogrametría propia a alta resolución (experimental):** botón «Rehacer con fotogrametría propia» en LiDAR + fotos y en Solo fotos. Compara las fotos entre sí
  en la GPU, sin IA. En el escritorio simulado, solo con fotos de 0,8 MP y poses ajustadas aparte: 1,56 mm frente a 3,22 del LiDAR, y del 30 al 76 % de la superficie
  a menos de 2 mm. Probada en la GPU de un Mac, no en un iPhone. Si la de Apple falla en Solo fotos, se usa esta.

## 0.10.0 (sin publicar)

- **Tres modos: LiDAR + fotos, solo fotos y solo LiDAR.**
- **Solo fotos, nuevo de principio a fin:** la app dispara sola a resolución completa mientras rodeas el objeto y enseña qué lados faltan. La forma la saca la
  fotogrametría de Apple; las medidas, el movimiento del iPhone; y el color, las fotos sin reducir. También con fotos o un vídeo que ya tengas (sin medidas).
  Luego se puede medir, recortar, afinar o crear una escena, como en los demás. Sin comparar con cifras: Apple no deja ejecutarla en nuestros equipos de prueba.
- **Solo LiDAR** ya no guarda fotos: más rápido y ligero, con color aproximado.

## 0.9.8 (sin publicar)

- **Mesas y pantallas más rectas al escanear un objeto, sin tocar ningún botón.** En el escritorio simulado, el error medio baja de 3,20 a 2,35 mm, y ni el
  dragón ni los cascos ni el coche empeoran. La tapa del portátil necesita además «Mejorar todo».
- **«Mejorar todo» (experimental):** vuelve a medir con IA y fotos y después corrige cada objeto reconocido. En el escritorio simulado, la superficie con menos
  de 2 mm de error pasa del 51 al 75 % respecto a solo volver a medir, y la pantalla del portátil queda completa, plana y sin girar. Antes, juntar los dos pasos la torcía.

- **«Piezas finas sin agujeros» (experimental, apagado):** guarda por separado las dos caras de lo fino. Un balde simulado pasa del 21 al 7 % de huecos. Empeora
  «Mejorar todo» (de 2,13 a 2,36 mm en el escritorio), así que no va por defecto.

## 0.9.7 (sin publicar)

- **«Reconocer objetos y corregirlos» (experimental):** sabe qué es una pantalla, un portátil, un libro o una taza y corrige cada uno según su forma, si las
  medidas lo apoyan y las fotos se ponen de acuerdo. En un escritorio simulado, el error medio baja de 3,2 a 2,2 mm; las ondas de la pantalla del portátil,
  de 3,1 a 1,6, y su superficie cubierta sube del 30 al 100 % (parte es deducida, y la app dice cuánta). Dragón, coche y cascos: no los toca.
- **Menos restos de la imagen de una pantalla en sus bordes:** la parte de atrás se pinta con las fotos que la ven. En el escritorio simulado, el color que no
  toca baja de 1,83 a 1,18 %. Lo que queda viene de agujeros en la tapa.
- «Volver a medir con IA y fotos» deja menos huecos en piezas finas.

## 0.9.6 (sin publicar)

- **Interfaz nueva** con tres pestañas: Biblioteca (miniaturas, búsqueda, nombres), Escanear (métodos y zona de experimentales) y Ajustes.
- **Informe automático de cada escaneo**: avisos de movimiento, luz, seguimiento, partes que faltan, memoria… y sitio para decir qué ha fallado. Se
  envía junto a los datos del escaneo, o todos los informes a la vez desde Ajustes (sin fotos).
- **«Volver a medir con IA y fotos» (experimental):** al terminar un objeto, la IA mide cada foto y solo se queda lo que coincide desde varios ángulos.
- Al crear una escena con calidad de foto, se señalan las zonas que no se parecen a las fotos.

## 0.9.5 (sin publicar)

- **«Afinar la forma con las fotos» ** botón en el resultado, con vuelta atrás. En objetos simulados y fotos nítidas, entre un 6 y un 70 % menos
  de error; en un balde blanco, igual. Con fotos malas ayuda menos. No arregla huecos ni patas finas.
  Probado después con cinco modelos complejos que no se habían usado (cascos, cámara con trípode, dragón, coche): mejora los cinco, de un 8 a un 27 %.
- «Esto no» cuenta también en la votación de las fotos, y el recorte sin fotos separa mejor lo que se toca.

## 0.9.4 (sin publicar)

- **Fotos bien colocadas también con muchas fotos** casi iguales alrededor de un objeto: con 378, el error baja de 4,6 a 0,95 mm (simulado).
- **Quedarse solo con un objeto:** en «Medir y recortar», pestaña «Objeto», se toca y las fotos votan qué partes son suyas, aunque toque la pared u
  otra cosa. Si sobra algo, se toca y se quita. Se puede deshacer. En escenas simuladas con recortes simulados, un balde pegado a la pared pasa de no
  reconocerse a un 94 % de acierto, y uno que toca una caja, de 52 a 98 %.
- Escaneo rápido y vista previa: la escena se ve mejor antes y usa la mitad de gaussianas (simulado, sin medir en un iPhone).

## 0.9.3 (sin publicar)

- **«Qué falta»** en modo objeto: marca en rojo los huecos en la miniatura y dice hacia dónde moverse. En baldes, cajas y tazas simulados encuentra
  21 de 22 huecos de más de 5 cm, con 1 aviso falso de 33. No ve huecos de menos de 4 cm.
- **Fotos mejor colocadas** sobre el modelo y antes de crear las escenas con calidad de foto. El método anterior podía empeorarlas en escenas con poco
  dibujo (pieza simulada: de 2,9 a 12,4 mm). El nuevo mejora las cinco escenas simuladas: de 2,4–5,1 mm a 0,8–1,9 mm.
- La posición solo se corrige a partir de 2 mm de desvío: sin desvío empeora menos (balde simulado, de 1,3 a 1,1 mm).
- Un escaneo de objeto guardado conserva las dos caras de las paredes finas, y al añadir datos se mantiene la corrección de posición.

## 0.9.2 (sin publicar)

Sale de una prueba real en un iPhone 18 Pro Max: un balde salía deformado y las superficies lisas, curvadas.

- **Modo «Objeto»** (por defecto) y modo «Espacio». En un balde simulado de pared fina, sin errores de posición, el modo de antes conservaba el
  9 % de la cara interior, porque lo visto por dentro y por fuera se anulaba; ahora, más del 90 %. En objetos ya no se
  enderezan planos y el vóxel nunca pasa de 5 mm. Solo se funde lo que está a menos de 1,5 m.
- **Acercarse mejora de verdad:** una pasada mucho más cercana sustituye a la lejana.
- **Miniatura en directo** de la reconstrucción propia. Rojo: poco visto; verde: bien visto. Se toca para ampliarla.
- **Añadir más datos:** si al ver el resultado falta algo, vuelve atrás y sigue sobre el mismo escaneo.
- **IA con la mitad de memoria** (415 MB en vez de 800, misma precisión en un Mac virtual), por si era la causa de que la app se cerrara al activarla. Sin
  confirmar en un iPhone, así que viene apagada. Si vuelve a cerrarse, la app la apaga sola, ofrece probar en otro procesador y guarda el informe para enviarlo.
- **Grabar datos para mejorar la app:** cada escaneo guarda lo que mide el sensor y se puede enviar con «Enviar datos del escaneo».
- **La posición se corrige mientras escaneas**, comparando cada fotograma con lo ya escaneado; las fotos usan la misma corrección. En el balde simulado
  con 1 cm de deriva, el error baja de 4,7 a 1,6 mm; en 7 vídeos reales de habitaciones (ARKitScenes) mejora los 7, de 7,5 a 5,6 mm de media. Si
  ARKit no se desvía, empeora unos 0,5 mm. Se puede apagar en Ajustes.

## 0.9.1 (sin publicar)

- Escaneo rápido y Gaussian Splatting más nítidos: antes de entrenar se alinean las fotos entre sí. En simulación, con una deriva de 3 mm,
  recupera entre 1,3 y 1,9 dB de los 3 que se pierden. Añade unos segundos.

## 0.9.0

Primera versión publicada. **Es una beta:** compila, pasa las pruebas y abre todas sus pantallas en el simulador, pero este `.ipa` no se ha
probado todavía en un iPhone.

**Instalar:** hace falta iOS 17 y, para los modos con LiDAR, un iPhone o iPad Pro. Descarga el `.ipa` y ábrelo con Sideloadly, AltStore o
SideStore usando tu Apple ID. Después, en el iPhone: Ajustes → General → VPN y gestión de dispositivos → confiar, y Privacidad y seguridad →
Modo de desarrollador. Con un Apple ID gratuito hay que renovar la firma cada 7 días.

**Escanear**
- Escaneo rápido: 12 segundos de grabación, aunque sea solo de frente, y se ve cómo mejora la escena.
- LiDAR en tiempo real, con profundidad por IA (foto + LiDAR) y modelos distintos para objetos y espacios.
- LiDAR + fotos para Gaussian Splatting, captura guiada de Apple, habitaciones, fotos o vídeo, y generación con IA.
- Proyectos por secciones y jornadas, puntos de control, marcadores imprimibles y exportación LAS georreferenciada.
- Consejos al escanear, y recuperación del escaneo si la app se cierra.

**Resultado**
- Las fotos se pegan solas sobre el modelo.
- Superficies planas más rectas y archivos más ligeros; se comparte en USDZ y GLB, además de OBJ, PLY y LAS.
- Medir distancias, áreas y volúmenes; recortar; ver la nube de puntos.

**Respecto a las versiones de prueba**
- Corregido el bloqueo al entrar en LiDAR y el enfoque que se quedaba fijo al abrir la cámara.
- Más precisión, menos superficies falsas y menos huecos (docs/coordinacion/precision.md).
- Bordes más limpios: se descartan los puntos que el LiDAR inventa entre un objeto y su fondo.
- Escaneo más rápido: fundir cada fotograma cuesta entre 2 y 6 veces menos y sacar la malla entre 3 y 8 (medido en un ordenador).
- Error medio con modelos 3D conocidos, foto + LiDAR simulado: 1,6 mm en una pieza de 30 cm, 1,8 en un elefante de 11 cm, 3,9 en un gnomo
  de 60 cm y 4,3 en una silla dentro de una habitación (pruebas/escaneo_virtual).

**Límites conocidos**
- Las piezas de menos de 5 cm, como patas de silla, salen incompletas. Las pantallas brillantes y lo muy oscuro dejan huecos.
- Velocidad, calor y memoria sin medir en el iPhone: hay una «Prueba de velocidad» en la app.
- La generación con IA necesita tu clave de Gemini; el servidor 3D propio es opcional y su motor no se ha probado.
