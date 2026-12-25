// Quedarse solo con el objeto: las máscaras de las fotos votan sobre la malla (core/src/recorte.rs).
#ifndef ESCANER_RECORTE_H
#define ESCANER_RECORTE_H
#include "escaner_core.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscRecorte EscRecorte;

typedef struct {
    uint32_t photos, photos_used; // votadas y tenidas en cuenta: las que no están de acuerdo con las demás se descartan
    float decided;                // parte de los vértices que decidieron las fotos
} EscRecorteInfo;

// `m`: malla completa del escaneo, sin aligerar. NULL si está vacía.
EscRecorte *esc_recorte_new(const EscMesh *m);
void esc_recorte_free(EscRecorte *r);
// Primer recorte sin máscaras, para pedirlas con esc_object_prompts. Sirve pegado a una pared; no separa dos objetos que se
// tocan. NULL si se tocó el suelo o una pared. Liberar con esc_mesh_free.
EscMesh *esc_recorte_aproximado(const EscRecorte *r, const float tap[3]);
// Una por foto, con el nombre que tiene en el dataset. `mask` != 0 = objeto; de cualquier tamaño con la proporción de la foto.
// 1 = cuenta; 0 = máscara vacía o nada a la vista; -1 = error.
int32_t esc_recorte_mascara(EscRecorte *r, const char *dataset, const char *name, const uint8_t *mask, uint32_t width, uint32_t height);
// Malla del objeto. `tap` e `info` pueden ser NULL. NULL si no sale nada. Liberar con esc_mesh_free.
EscMesh *esc_recorte_resolver(EscRecorte *r, const float *tap, EscRecorteInfo *info);
// Después de resolver. `reach`: a cuánto de la malla como mucho (m), 0.03. 0, o -1.
int32_t esc_recorte_puntos(const EscRecorte *r, const float *points, uint32_t count, float reach, uint8_t *labels);
// Copia de un PLY de gaussianas solo con las del objeto. Cuántas quedan, o -1.
int64_t esc_recorte_splats(const EscRecorte *r, const char *input, const char *output, float reach);

#ifdef __cplusplus
}
#endif
#endif
