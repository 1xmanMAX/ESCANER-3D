# Investigación del 27-12-2026

Solo lectura: nada de esto está medido por nosotros salvo que se diga. Cifras de los artículos enlazados.

## A. Reconstruir solo con fotos, sin poses
Orden propuesto: fotos y focal EXIF → poses iniciales → vecinas → puntos comunes → ajuste conjunto propio → `densa`.

| Pieza | Candidato | Licencia (código / pesos) | Por qué |
|---|---|---|---|
| Poses iniciales | [VGGT-μ](https://github.com/davnords/vggt-mu), 120 M | MIT / MIT; codificador con licencia DINOv3 | Pose y focal; ~240 MB en fp16 (cálculo). ETH3D a 1/3/5°: 9/34/49 sola, 83/93/96 tras correspondencias y ajuste. Sin probar con objetos pequeños ni en Core ML |
| Puntos comunes | [ALIKED](https://github.com/Shiaoming/ALIKED) + [LightGlue](https://github.com/cvg/LightGlue), 3 + 46 MB | BSD-3 / Apache | ONNX publicados por COLMAP |
| Respaldo | [DA3-Base](https://github.com/ByteDance-Seed/Depth-Anything-3) | Apache / Apache | Ya convertida aquí, pero con poses de entrada |
| Referencia gratis | `PhotogrammetrySession`, petición [`.poses`](https://developer.apple.com/documentation/realitykit/photogrammetrysession/request/poses) | Apple | Medir primero: sus poses podrían ir directas a `densa` |

Para portar (con atribución): VGGT-μ `solver.py` y `reconstruction/refinement.py`; COLMAP (BSD-3) `sfm/global_mapper.cc` y `estimators/view_graph_calibration.cc`.
Fuera por tamaño o licencia no comercial: VGGT-1B/Ω, Pi3, MASt3R, CUT3R; MapAnything-Apache es libre, pero ~2,5 GB.

## B. Menos ruido y más precisión, sin red
1. **Campo de corrección del LiDAR en el ajuste:** z' = z·(1+a+ΣBₖ(u,v)cₖ) + b + w₁γ² + w₂γ⁴. Un solo factor de escala no basta: en diez escenas de iPhone con láser mide de menos 0–2 cm, casi
   constante ([Jang 2026](https://arxiv.org/abs/2611.30166)); en los LEGO, de más hasta un 3,4 %. Antes de programar: ¿se repite el patrón por píxel?
2. **Lo visto por huecos:** f(trozo) = rayos que cruzan un hueco de una pared antes de llegar / rayos que llegan; se propone si f > 0,9 y está al otro lado (propio).
3. **TSDF con varianza y vistas efectivas:** N_ef = N/(1+(N−1)ρ); superficie según σ/√N_ef (idea de [PSDF](https://arxiv.org/abs/1807.11034)).
4. **Planos globales en el ajuste:** Σλ_min(Sₖ(T)) ([Zhou 2023](https://arxiv.org/abs/2211.11542)), con regularidad solo si los datos lo admiten.
5. **Fusión variacional por foto** (LiDAR + densa + normales): 0,762 mm frente a 0,914 y 1,300 en datos simulados ([2026](https://arxiv.org/abs/2602.07444)).
6. **TGV de normales** en la malla: con datos reales gana poco (6,79 → 6,19°; [Liu 2021](https://arxiv.org/abs/2101.02322)).

Descartado: Poisson global, gaussianas para la forma, pesos por ángulo, TGV exacto (horas por malla).
