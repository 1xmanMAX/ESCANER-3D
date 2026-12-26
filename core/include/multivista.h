// Une por ventanas la profundidad de una red multivista (Depth Anything 3 en Core ML, ml/da3). Código en core/src/multivista.rs.
// Uso: new → por cada ventana: window, ejecutar la red, add → (lidar por cada foto, si hay) → solve → depth por cada foto → free.
// Después conviene pasar esa profundidad y las poses por esc_ajuste_* (ajuste.h) y fundir a 3 mm.
#ifndef ESC_MULTIVISTA_H
#define ESC_MULTIVISTA_H

#include <stddef.h>
#include <stdint.h>
#include "escaner_core.h"
#include "textura.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── Todo seguido: lo que usa la app ──

// Ejecuta la red en UNA ventana de `n` fotos. `fotos`: rutas de los JPEG a su tamaño (hay que llevarlos a 504×378, estirando si no son 4:3 justas);
// `ids`: su número, siempre el mismo para la misma foto, para guardar los vectores de «Fotos» de una ventana a otra; con menos fotos que `n`, alguna
// se repite. `giro`: 0–3 cuartos de vuelta EN SENTIDO HORARIO que hay que dar a todas las fotos del grupo para que queden derechas; con 1 y 3 la foto
// girada es de 378 de ancho × 504 de alto (función «vertical» de los modelos). La misma foto lleva siempre el mismo giro.
// `poses`: n×9, la entrada de VistasN, ya de las fotos derechas. Salidas, en este orden de fotos y como salen de la red, sin deshacer el giro:
// `profundidad` y `confianza`, n×alto×ancho; `camaras`, n×9.
// Devolver 0 = ha fallado.
typedef uint8_t (*EscMvRed)(const char *const *fotos, const uint32_t *ids, uint32_t n, uint32_t giro, const float *poses, float *profundidad, float *confianza,
                            float *camaras, void *usuario);

typedef struct {
    uint32_t fotos, ventanas;
    uint32_t con_guia;                              // fotos con guía para poner los metros; 0 = los ponen las poses
    float desacuerdo_antes, desacuerdo_despues;     // mediana entre fotos, relativa a la distancia
    uint32_t ajustado;                              // 1 = el ajuste conjunto ha mejorado el resultado
} EscMvInforme;

// Malla desde las fotos con una red multivista. Bloqueante: fuera del hilo principal; `red` y `progreso` llegan en el hilo que llama (`progreso` NULL =
// sin avisos; devolver 0 cancela, entre ventanas).
//   dataset  carpeta con images/ y sparse/0/, con las poses ya pasadas por esc_fotos_alinear. 4 fotos o más, apaisadas; si hay más de 60, se reparten.
//   guia     malla del escaneo: ancla los metros y, si se mira a más de 1,2 m, corrige el error suave de la red. NULL = solo fotos; los metros los ponen las poses.
//   voxel    detalle de la malla en metros; 0 = 3 mm.      ventana  fotos del modelo VistasN; 0 = 8.
//   salida   malla nueva con color (esc_mesh_free), en el mismo sitio que las poses del dataset. informe y error pueden ser NULL.
// 0 = bien, 1 = cancelado, -1 = no se ha podido (`error` dice por qué).
int32_t esc_multivista(const char *dataset, const EscMesh *guia, float voxel, uint32_t ventana, EscMvRed red, EscTexturaProgreso progreso, void *usuario,
                       EscMesh **salida, EscMvInforme *informe, char *error, size_t cabe);

// ── Por piezas ──

typedef struct EscMultivista EscMultivista;
typedef struct { float fx, fy, cx, cy; } EscMvCamara;

// `k` en píxeles de la imagen que entra en la red (w×h); `poses` cámara→mundo, 16 float por columnas, OpenCV; `ventana`, las fotos del modelo VistasN.
// Todas las fotos comparten `k`. NULL si algo no vale.
EscMultivista *esc_mv_new(EscMvCamara k, uint32_t w, uint32_t h, const float *poses, uint32_t fotos, uint32_t ventana);
void esc_mv_free(EscMultivista *m);
uint32_t esc_mv_window_count(const EscMultivista *m);
// Qué fotos entran en la ventana `v` (en este orden), su giro (como en EscMvRed) y la entrada «poses» de VistasN: ventana×9 float. NULL = no hace falta. Con pocas fotos, alguna se repite.
int32_t esc_mv_window(const EscMultivista *m, uint32_t v, uint32_t *fotos, uint32_t *giro, float *poses);
// Salidas de la red, seguidas: «profundidad» y «confianza» de Cabeza (ventana×h×w) y «camaras» de VistasN (ventana×9), sin deshacer el giro. Las copia.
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
