# Malla ligera

Un portátil abierto sobre una mesa, con una taza y una pelota, definido con fórmulas: la distancia a la superficie real es exacta.
Se escanea con LiDAR simulado (`ml/escdepth/lidar_sim.py`) y el núcleo de la app, y se mide la malla antes y después de
`esc_mesh_aplanar` y `esc_mesh_aligerar`. Uso en `medir.py`; resultados en `docs/coordinacion/malla.md`.

- `medio` / `p95`: distancia de la malla a lo real (mm), con los restos sueltos del contorno incluidos.
- `ondulación`: RMS de cada cara respecto a su mejor plano, sin los 12 mm del borde.
- `cantos`: distancia de los cantos reales a la malla. `cubierto`: superficie visible con malla a menos de 5 mm.
