// Antes de borrar lo que sirvió para hacer un escaneo: ¿vale ya su versión final? (core/src/version_final.rs)
#ifndef ESCANER_VERSION_FINAL_H
#define ESCANER_VERSION_FINAL_H
#include "escaner_core.h"
#ifdef __cplusplus
extern "C" {
#endif

// Vuelve a leer del disco el .esc3d y lo compara con `malla`, la de trabajo en el mismo marco. Bloqueante, fuera del hilo principal.
// 1 = está entero, su foto abre y cubre el 99 % de la malla: se puede borrar lo demás. 0 = no vale: no borrar nada. -1 = no se ha podido leer: tampoco.
// `cubierto` (puede ser NULL): qué parte de la malla cubre, 0–1.
int32_t esc_final_vale(const char *modelo, const EscMesh *malla, float *cubierto);

#ifdef __cplusplus
}
#endif
#endif
