// COLMAP (BSD-3) dentro de la app, para compararlo con el motor propio: coloca las fotos como esc_coloca_fotos (core/include/colocar.h) y deja lo mismo en el mismo sitio.
#ifndef ESCANER_COLMAP_H
#define ESCANER_COLMAP_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

// Los mismos campos y en el mismo orden que EscColocaInforme, más los segundos de cada paso.
typedef struct {
    uint32_t fotos, puestas, puntos;
    float error;              // media, en píxeles de la foto original (la media por punto que da COLMAP)
    float focal;              // en píxeles, ya corregida
    uint32_t focal_supuesta;  // 1: ninguna foto traía su focal
    float s_puntos, s_parejas, s_colocar;
    uint32_t rasgos, parejas, buenas;  // puntos SIFT de todas las fotos, los que casan entre dos fotos y los que además cumplen su geometría
} EscColmapInforme;

enum { ESC_COLMAP_INCREMENTAL = 0, ESC_COLMAP_GLOBAL = 1 };  // el de siempre, foto a foto; o GLOMAP, todas a la vez (va dentro de COLMAP desde la versión 4)

// Bloqueante: fuera del hilo principal; `progreso` llega en el mismo hilo que llama (NULL = sin avisos; devolver 0 cancela).
//   dataset    carpeta con images/ (JPEG, ya derechas y todas de la misma cámara y tamaño; las de otro tamaño se quedan fuera). Escribe sparse/0
//              {cameras,images,points3D}.txt, listo para esc_densa. EL TAMAÑO NO ES REAL: la distancia típica de las cámaras al centro de lo que miran vale 1.
//   focal      en píxeles; 0 = la que diga su EXIF, y si no, 26 mm equivalentes.
//   lado       las fotos se reducen por medias hasta no pasar de este lado; 0 = 1600.
//   hilos      0 = los que tenga el aparato, hasta 6. Buscar puntos pide unos 200 MB por hilo con lado 1600.
// 0 = bien (mirar `puestas`), 1 = cancelado, -1 = no se ha podido (`error` dice por qué; puede ser NULL).
int32_t esc_colmap_coloca(const char *dataset, int32_t metodo, float focal, uint32_t lado, uint32_t hilos, uint8_t (*progreso)(float avance, void *usuario), void *usuario,
                          EscColmapInforme *informe, char *error, size_t cabe);

// Versión de COLMAP con la que se ha compilado, para la pantalla.
const char *esc_colmap_version(void);

#ifdef __cplusplus
}
#endif
#endif
