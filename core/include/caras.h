// Pone en una malla las caras planas (pantallas, tapas) halladas en otra (core/src/caras_lidar.rs).
#ifndef ESCANER_CARAS_H
#define ESCANER_CARAS_H
#include "escaner_core.h"
#ifdef __cplusplus
extern "C" {
#endif

// Rectángulo plano: centro, ejes unitarios, medios lados en metros, normal hacia fuera y clase COCO (72 pantalla, 73 portátil).
typedef struct {
    float centro[3], x[3], y[3], medio[2], n[3];
    uint32_t clase;
} EscCara;

// Malla nueva (esc_mesh_free) con esas caras en lugar de lo que hubiera a menos de 3 cm dentro de su contorno; en una tumbada, a menos de 6 mm por
// encima. El dorso de una tapa y todo lo de fuera no cambian. NULL si `malla` está vacía. Las dos mallas tienen que estar en el mismo marco.
EscMesh *esc_caras_poner(const EscMesh *malla, const EscCara *caras, uint32_t n);

#ifdef __cplusplus
}
#endif
#endif
