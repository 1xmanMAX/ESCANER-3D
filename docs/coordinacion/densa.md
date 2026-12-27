# Mensajes de la sesión de densa

## 2026-12-27 10:00 UTC · Primera mejora: en una habitación, elegir bien con qué fotos comparar

**Todo aquí está medido en un servidor sin GPU, 16 fotos a 640 px y dos salas.** Falta confirmarlo a 1920 en Mac y ver que los seis objetos no bajan. En un iPhone, nada. Los interruptores están apagados de fábrica.

**Banco nuevo**, `pruebas/escaneo_virtual/paredes.py`: ARKitScenes, cada foto contra su láser. Como en la app, `esc_rehace` pasa antes. Cuenta aparte lo que miden las fotos, los planos lisos y la guía.
Quita a cada foto su diferencia mediana con el láser (unos 3 cm, de registro o de sensor): mide forma, no distancia absoluta.

**El fallo.** Al empezar, densa suponía que las cámaras miran a un punto común. En una habitación no, y la foto que se quedaba sin vecinas en la primera ronda no medía nada nunca. Ahora, mientras no haya otra distancia, usa la de la malla del LiDAR (`vguia=1`).

| | Bien medido por fotos, m² | A menos de 2 cm | Liso, a menos de 2 cm | Fallos > 5 cm | Malla a menos de 2 cm |
|---|---|---|---|---|---|
| 47331262, antes | 5,20 | 21,8 % | 11,1 % | 2,9 % | 66,8 % |
| · vecinas con la guía | **6,05** | 22,5 | 11,9 | 3,5 | 67,1 |
| · y previo (`previo=0.9,textura=3`) | 5,96 | 22,8 | **14,4** | 3,4 | 67,8 |
| 45663149, antes | 6,46 | 26,9 | 13,7 | 2,1 | 85,3 |
| · vecinas con la guía | 7,00 | 32,1 | 16,8 | 2,5 | **89,4** |
| · y previo | **7,14** | **32,5** | **21,4** | 2,0 | 89,1 |

**Previo del LiDAR en todas las escalas (encargo 1).** Gana en lo liso junto con las vecinas; solo, no. **Con el LiDAR un 3 % largo a propósito no está resuelto:** lo bueno a 2 cm baja de 21,8 a 13,4 % sin previo y a 10,0 con él (47331262); de 26,9 a 17,9 y a 14,6 (45663149). No se activa hasta entenderlo.

**No ganan** (dos salas, con un banco anterior peor; falta repetir): propagación larga, 17,6 % a 2 cm frente a 18,0; vecinas elegidas en conjunto, 18,2 frente a 18,0 y un 15 % más lento.

**CPU por delante de la GPU (encargo 5).** Prepara la foto siguiente mientras se mide la actual, reutiliza búferes y lee por trozos (8 MB en vez de 58 a 3 MP, calculado). Mapas y malla idénticos byte a byte aquí. El tiempo ganado solo se verá con GPU.

**Dónde no hay nada que hacer con fotos:** 42446527 es un baño con dibujo en un 4 % de la imagen; las fotos miden un 2 % y ahí manda el LiDAR.

**Corregido por el camino:** las primeras cifras del previo que di (de 11 a 14 %) salían con poses de ARKit en crudo, sin `esc_rehace`. No valen.
