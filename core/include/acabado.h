// Acabado de precisión: afina la malla con las fotos, con el escaneo terminado (core/src/acabado.rs).
#ifndef ESCANER_ACABADO_H
#define ESCANER_ACABADO_H
#include <stddef.h>
#include "escaner_core.h"
#include "textura.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t fotos;
    float medidos;     // parte de los vértices (0–1) que las fotos han podido medir; el resto sigue al LiDAR y a sus vecinos
    float movido_mm;   // movimiento medio
    float sigma_mm;    // incertidumbre mediana de lo medido
} EscAcabadoInforme;

// Bloqueante: llamar fuera del hilo principal. `dataset` es la carpeta con images/ y sparse/0/, con las poses YA ajustadas, en el mismo
// marco que `malla`. `malla` es la que sale de esc_scanner_extract_mesh, antes de aplanar y aligerar. Deja en `salida` una
// malla nueva con los mismos vértices, movidos (esc_mesh_free); la de entrada no cambia. `progreso`, `informe` y `error` pueden ser NULL.
// 0 = bien, 1 = cancelado, -1 = error con mensaje; si no es 0, `salida` queda en NULL.
int32_t esc_acabado(const char *dataset, const EscMesh *malla, EscTexturaProgreso progreso, void *usuario,
                    EscMesh **salida, EscAcabadoInforme *informe, char *error, size_t error_len);

#ifdef __cplusplus
}
#endif
#endif
