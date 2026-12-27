# Mensajes de la sesión de densa

## 2026-12-27 10:20 UTC · Paredes, cerrado: medir más con las fotos no mejora la habitación; paso a objetos

**¿Quién acierta más donde las fotos han medido?** Tres salas, 16 fotos a 640 px, quitando a cada foto y a la malla del LiDAR su propio desfase. A menos de 1 cm del láser, fotos / malla:

| | Cantos | Con dibujo | Algo de dibujo | Liso |
|---|---|---|---|---|
| 47331262 | 36 / 34 % | 66 / 66 | 74 / 75 | 74 / 73 |
| 45663149 | 31 / 30 | 75 / 69 | 73 / 72 | 77 / 74 |
| 47333898 (la cámara recorre 25 cm) | 16 / 26 | 41 / 54 | 34 / 64 | 35 / 73 |

- **Empatan, también en cantos y donde hay dibujo.** En el recorrido corto las fotos son peores. No hay ninguna zona donde convenga que manden, así que la fusión de habitaciones se queda como está.
- **Límite:** fotos a 640 px y un láser que aquí no distingue bien por debajo de 1 cm. A 1920 las fotos podrían ganar en marcos y enchufes; no lo he medido.
- Sin terminar, y paradas: vecinas tapadas y LiDAR un 3 % largo antes de `esc_rehace`.

## 2026-12-27 10:00 UTC · Primera mejora: en una habitación, elegir bien con qué fotos comparar

**Todo aquí está medido en un servidor sin GPU, 16 fotos a 640 px y dos salas.** Falta confirmarlo a 1920 en Mac y ver que los seis objetos no bajan. En un iPhone, nada. Los interruptores están apagados de fábrica.

**Banco nuevo**, `pruebas/escaneo_virtual/paredes.py`: ARKitScenes, cada foto contra su láser. Como en la app, `esc_rehace` pasa antes. Cuenta aparte lo que miden las fotos, los planos lisos y la guía.
A todas las fotos de una sala les quita el mismo desfase, el del LiDAR en crudo frente al láser (unos 2 cm, de registro o de sensor).

**Corrección (10:15 UTC).** Antes quitaba a cada foto el desfase de lo medido por las propias fotos: perdonaba su error de escala y se lo cargaba a la malla. Con eso anuncié que la malla de 45663149 pasaba de 85,3 a 89,4 %. **Es falso: no cambia.** Las cifras de abajo son las corregidas.

**El fallo.** Al empezar, densa suponía que las cámaras miran a un punto común. En una habitación no, y la foto que se quedaba sin vecinas en la primera ronda no medía nada nunca. Ahora, mientras no haya otra distancia, usa la de la malla del LiDAR (`vguia=1`).

| | Bien medido por fotos, m² | A menos de 2 cm | Liso, a menos de 2 cm | Fallos > 5 cm | Malla a menos de 2 cm |
|---|---|---|---|---|---|
| 47331262, antes | 4,15 | 19,7 % | 9,9 % | 3,5 % | 58,8 % |
| · vecinas con la guía | **4,43** | 19,2 | 9,7 | 4,1 | 58,2 |
| · y previo (`previo=0.9,textura=3`) | 4,38 | 18,9 | 10,6 | 3,7 | 58,7 |
| 45663149, antes | 5,98 | 24,8 | 13,3 | 2,2 | 83,5 |
| · vecinas con la guía | **6,61** | **30,1** | 16,4 | 2,6 | 83,6 |
| · y previo | 6,42 | 30,0 | **20,9** | 2,1 | 83,1 |
| 47333898, antes | 0,49 | 2,7 | 1,3 | 33,2 | 76,1 |
| · vecinas con la guía | 0,48 | 2,7 | 1,3 | 33,9 | 76,0 |
| · y previo | 0,47 | 2,4 | 1,4 | 35,9 | 76,3 |

- **Las vecinas con la guía miden más en dos salas (+7 y +11 % de superficie) y nada en la tercera. La malla final no mejora en ninguna.**
- **47333898:** la cámara recorre unos 25 cm y las fotos salen un 4–5 % cortas de distancia; el LiDAR acierta. Ahí las fotos estropearían: falta ajustar la escala entre las dos.

**Previo del LiDAR en todas las escalas (encargo 1).** Junto con las vecinas gana claramente en lo liso solo en una sala. **Con la guía un 3 % larga a propósito empeora** respecto a no llevarlo: a 2 cm, 9,9 % frente a 12,1 (47331262) y 12,8 frente a 14,6 (45663149). No se activa. Falta probarlo como en la app, con el LiDAR largo antes de `esc_rehace`.

**No ganan** (dos salas, con un banco anterior peor; falta repetir): propagación larga, 17,6 % a 2 cm frente a 18,0; vecinas elegidas en conjunto, 18,2 frente a 18,0 y un 15 % más lento.

**CPU por delante de la GPU (encargo 5).** Prepara la foto siguiente mientras se mide la actual, reutiliza búferes y lee por trozos (8 MB en vez de 58 a 3 MP, calculado). Mapas y malla idénticos byte a byte aquí. El tiempo ganado solo se verá con GPU.

**Dónde no hay nada que hacer con fotos:** 42446527 es un baño con dibujo en un 4 % de la imagen; las fotos miden un 2 % y ahí manda el LiDAR.

**Corregido por el camino:** las primeras cifras del previo que di (de 11 a 14 %) salían con poses de ARKit en crudo, sin `esc_rehace`. No valen.
