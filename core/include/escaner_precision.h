// Corrección de la pose contra lo ya escaneado y aviso de zonas sin medir (core/src/precision_ffi.rs).
#ifndef ESCANER_PRECISION_H
#define ESCANER_PRECISION_H
#include "escaner_core.h"

typedef struct EscRefiner EscRefiner;
typedef struct {
    uint8_t applied;           // 1 = corregida con este fotograma; 0 = se mantiene la última corrección
    uint8_t free_directions;   // 0 a 6 direcciones que la escena no deja corregir (3 = pared lisa)
    float overlap;             // parte de los puntos que cae cerca de lo ya escaneado (0–1)
    float before, after;       // distancia media a la superficie (m)
} EscRefineReport;

EscRefiner *esc_refiner_new(void);        // uno por escaneo
void esc_refiner_free(EscRefiner *r);
void esc_refiner_reset(EscRefiner *r);    // al vaciar el escaneo y al relocalizar

// Todo lo de un fotograma: corrige con lidar y funde fuse (NULL = lidar), los dos con la pose de ARKit. Sustituye a
// esc_scanner_integrate. Pose en el modelo = out_correction · pose de ARKit. out_correction (16 float por columnas) y report pueden
// ser NULL. Devuelve bloques actualizados, o -1.
int64_t esc_refiner_integrate(EscRefiner *r, EscScanner *s, const EscDepthFrame *lidar, const EscDepthFrame *fuse,
                              float lidar_offset, float *out_correction, EscRefineReport *report);

// Solo calcula la pose; no funde. 0 = bien, -1 = argumentos malos.
int32_t esc_refiner_refine(EscRefiner *r, const EscScanner *s, const EscDepthFrame *f, float *out_pose, EscRefineReport *report);

// Marca con 1 (width × height bytes) lo que el LiDAR no puede medir y el escaneo no tiene; devuelve la parte (0–1), o -1.
float esc_unmeasured_mask(const EscScanner *s, const EscDepthFrame *f, float min_weight, uint8_t *mask);
#endif
