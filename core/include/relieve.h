// Vuelve a medir un objeto con sus fotos y funde de nuevo (core/src/relieve.rs). Con el escaneo terminado.
#ifndef ESCANER_RELIEVE_H
#define ESCANER_RELIEVE_H
#include "escaner_core.h"
#include "textura.h"
#ifdef __cplusplus
extern "C" {
#endif

// Pasa la red a una foto: `entrada` 256×192 y `salida` 1008×756, normalizadas y fila a fila (esc_prompt_prepare). 0 = no se ha podido.
typedef uint8_t (*EscRelieveRed)(const char *foto, const float *entrada, float *salida, void *usuario);

typedef struct {
    uint32_t fotos;    // usadas; 60 como mucho
    uint32_t con_red;  // cuántas ha podido medir la red
    float medidos;     // parte de los píxeles dudosos que las fotos han podido medir entre ellas (0–1)
} EscRelieveInforme;

// Bloqueante: fuera del hilo principal; `red` y `progreso` llegan en el mismo hilo que llama. `dataset` y `malla` como en esc_acabado, con las
// poses YA ajustadas. `voxel` en metros, 0 = 3 mm. `red` NULL = solo fotos, más lento y peor. La malla de `salida` es nueva (esc_mesh_free)
// y solo contiene lo que sale en las fotos a menos de 4 m. 0 = bien, 1 = cancelado, -1 = no se ha podido.
int32_t esc_relieve(const char *dataset, const EscMesh *malla, float voxel, EscRelieveRed red, EscTexturaProgreso progreso, void *usuario,
                    EscMesh **salida, EscRelieveInforme *informe);

#ifdef __cplusplus
}
#endif
#endif
