// Quedarse solo con un objeto tocado, con las máscaras de las fotos (core/src/recorte.rs).
#ifndef ESCANER_OBJETO_H
#define ESCANER_OBJETO_H
#include "escaner_core.h"

#ifdef __cplusplus
extern "C" {
#endif

// Semilla para pedir las máscaras: trozo que seguro es del objeto tocado, aunque toque una pared u otra cosa; puede no ser el
// objeto entero. NULL solo si se toca suelo o pared.
EscMesh *esc_object_seed(const EscMesh *scene, const float tap[3], float voxel_size, float max_radius);

// Vota con las máscaras (PNG gris, mismo nombre que la foto, 0 = fuera) de masks_dir. Las que faltan o están vacías no votan.
// `scene`: sin aligerar, con sus vértices repartidos; puede estar ya recortada. `volume` (NULL si no hay) dice qué tapa a qué
// aunque no esté en `scene`. exclude: toques en «esto no» (3 float cada uno). keep: 1 por vértice de scene, puede ser NULL.
// photos_used y agreement (0–1) pueden ser NULL. NULL si no hay votos suficientes.
EscMesh *esc_object_cut(const EscMesh *scene, const EscScanner *volume, const float tap[3], const char *dataset_dir, const char *masks_dir,
                        const float *exclude, uint32_t exclude_count, uint8_t *keep, uint32_t *photos_used, float *agreement);

#ifdef __cplusplus
}
#endif
#endif
