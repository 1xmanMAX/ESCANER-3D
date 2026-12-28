// Bordes rectos desde las fotos (core/src/bordes.rs). El LiDAR pierde entre 1 y 4 cm en el canto de una pantalla, una mesa o un armario; las fotos dicen dónde acaba.
#ifndef ESC_BORDES_H
#define ESC_BORDES_H
#include "escaner_core.h"
#include "textura.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    uint32_t miradas, cambiadas, lados; // caras planas miradas, las que han cambiado, y lados encontrados
    float movido_mm;                    // lo que se han movido esos lados, de media
} EscBordesInforme;
// malla: la del escaneo, SIN aligerar ni aplanar, en los ejes de las poses de `dataset` (que no cambian). Devuelve la malla con esos bordes puestos, para
// aligerarla y ponerle las fotos después; NULL si no hay nada que cambiar, se cancela (progreso devuelve 0) o faltan datos: entonces vale la que había.
// Se libera con esc_mesh_free. Bloqueante, desde cualquier hilo. progreso, informe y poses pueden ser NULL.
// *poses: las de las fotos, ya ajustadas, para EscTexturaOpciones.poses; también cuando devuelve NULL porque no hay bordes que cambiar. NULL si no se llegó a ajustar.
EscMesh *esc_mesh_bordes(const char *dataset, const EscMesh *malla, EscTexturaProgreso progreso, void *usuario, EscBordesInforme *informe, EscPosesFotos **poses);
#ifdef __cplusplus
}
#endif
#endif
