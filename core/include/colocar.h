// De dónde se hizo cada foto, solo con las fotos (core/src/colocar): fotos del carrete o fotogramas de un vídeo, sin ARKit ni LiDAR.
#ifndef ESCANER_COLOCAR_H
#define ESCANER_COLOCAR_H
#include "textura.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t fotos, puestas, puntos;
    float error;              // mediana, en píxeles
    float focal;              // en píxeles, ya corregida
    uint32_t focal_supuesta;  // 1: ninguna foto traía su focal
    uint32_t con_iniciales;   // 1: han hecho falta las poses iniciales
} EscColocaInforme;

// Bloqueante: fuera del hilo principal; `progreso` llega en el mismo hilo que llama (NULL = sin avisos; devolver 0 cancela).
//   dataset    carpeta con images/ (JPEG, ya derechas y todas de la misma cámara y tamaño; las de otro tamaño se quedan fuera). Escribe sparse/0
//              {cameras,images,points3D}.txt con las fotos que ha podido colocar, listo para esc_densa. EL TAMAÑO NO ES REAL: la distancia típica de las cámaras al
//              centro de lo que miran vale 1. Para medir hay que dar una distancia conocida.
//   focal      en píxeles de esas fotos; 0 = la que diga su EXIF, y si no, 26 mm equivalentes.
//   iniciales  NULL, o 16 números por foto (por columnas, cámara OpenCV → mundo), en el orden de los nombres: poses aproximadas de una red. Solo se usan si
//              con las fotos no basta.
//   cuantas    cuántas poses hay en `iniciales`: tantas como fotos.
// 0 = bien (mirar `puestas`), 1 = cancelado, -1 = no se ha podido (`error` dice por qué; puede ser NULL).
int32_t esc_coloca_fotos(const char *dataset, float focal, const float *iniciales, uint32_t cuantas, EscTexturaProgreso progreso, void *usuario, EscColocaInforme *informe,
                         char *error, size_t cabe);

#ifdef __cplusplus
}
#endif
#endif
