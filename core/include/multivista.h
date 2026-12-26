// Une por ventanas la profundidad de una red multivista (Depth Anything 3 en Core ML, ml/da3). Código en core/src/multivista.rs.
// Uso: new → por cada ventana: window, ejecutar la red, add → (lidar por cada foto, si hay) → solve → depth por cada foto → free.
// Después conviene pasar esa profundidad y las poses por esc_ajuste_* (ajuste.h) y fundir a 3 mm.
#ifndef ESC_MULTIVISTA_H
#define ESC_MULTIVISTA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscMultivista EscMultivista;
typedef struct { float fx, fy, cx, cy; } EscMvCamara;

// `k` en píxeles de la imagen que entra en la red (w×h); `poses` cámara→mundo, 16 float por columnas, OpenCV; `ventana`, las fotos del modelo VistasN.
// Todas las fotos comparten `k`. NULL si algo no vale.
EscMultivista *esc_mv_new(EscMvCamara k, uint32_t w, uint32_t h, const float *poses, uint32_t fotos, uint32_t ventana);
void esc_mv_free(EscMultivista *m);
uint32_t esc_mv_window_count(const EscMultivista *m);
// Qué fotos entran en la ventana `v` (en este orden) y la entrada «poses» de VistasN: ventana×9 float. Con pocas fotos, alguna se repite.
int32_t esc_mv_window(const EscMultivista *m, uint32_t v, uint32_t *fotos, float *poses);
// Salidas de la red, seguidas: «profundidad» y «confianza» de Cabeza (ventana×h×w) y «camaras» de VistasN (ventana×9). Las copia.
int32_t esc_mv_add(EscMultivista *m, uint32_t v, const float *prof, const float *conf, const float *camaras);
// Opcional, por foto: LiDAR en metros (0 = nada) y su confianza 0–2 (o NULL), w×h sin huecos entre filas. Ancla los metros.
int32_t esc_mv_lidar(EscMultivista *m, uint32_t foto, const float *prof, const uint8_t *conf, uint32_t w, uint32_t h);
// `desacuerdo`: 2 float o NULL. Mediana del desacuerdo entre fotos, antes y después, relativa a la distancia. Fuera del hilo principal.
int32_t esc_mv_solve(EscMultivista *m, float *desacuerdo);
// Profundidad de la foto, w×h de la red, en metros; 0 = no es de fiar.
int32_t esc_mv_depth(const EscMultivista *m, uint32_t foto, float *prof);

#ifdef __cplusplus
}
#endif
#endif
