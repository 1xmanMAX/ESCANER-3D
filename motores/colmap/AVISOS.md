# COLMAP dentro de la app: qué lleva y con qué licencia

Aquí solo hay código nuestro: el puente, los sustitutos y la receta. El de los demás se baja al compilar, con versión y suma fijadas en `scripts/build-colmap-ios.sh`. La app tiene que enseñar estos avisos junto a los demás.

| Pieza | Versión | Licencia | Para qué |
|---|---|---|---|
| [COLMAP](https://github.com/colmap/colmap), con GLOMAP dentro | 4.2.1 | BSD-3-Clause, ETH Zurich y UNC Chapel Hill | Colocar las fotos |
| [VLFeat](https://github.com/colmap/colmap/tree/4.2.1/src/thirdparty/VLFeat) (viene en COLMAP) | – | BSD-2-Clause | Puntos SIFT |
| [Ceres Solver](https://github.com/ceres-solver/ceres-solver) | 2.2.0 | BSD-3-Clause, Google | Ajuste de haces |
| [Eigen](https://gitlab.com/libeigen/eigen) | 3.4.0 | MPL-2.0, sin modificar; compilado con `EIGEN_MPL2_ONLY` | Matrices |
| [PoseLib](https://github.com/PoseLib/PoseLib) | fa7280fe | BSD-3-Clause | Pose con pocos puntos |
| [glog](https://github.com/google/glog) | 0.7.1 | BSD-3-Clause, Google | Mensajes |
| [Boost](https://www.boost.org) (solo cabeceras) | 1.90.0 | BSL-1.0 | Tablas y grafos |
| [stb_image](https://github.com/nothings/stb) | 21866938 | MIT o dominio público | Leer JPEG |
| SQLite | la de iOS | Dominio público | Base de datos en memoria |

**Fuera a propósito:** SiftGPU (solo uso no comercial), LSD (AGPL), CGAL (GPL) y CHOLMOD supernodal (GPL). En lugar de CHOLMOD se usa el LDLT de Eigen, que es el respaldo que ya trae COLMAP (`sustitutos/colmap/optim/sparse_cholesky.h`).
