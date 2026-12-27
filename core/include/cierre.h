// Escanear con ARKit sin segunda capa al volver a una zona (core/src/cierre.rs). Sustituye a esc_refiner_integrate.
#ifndef ESCANER_CIERRE_H
#define ESCANER_CIERRE_H
#include "escaner_core.h"
#include "textura.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscCierre EscCierre;

typedef struct {
    uint8_t fundido;      // 0 = descartado: movimiento brusco, un salto de ARKit o recién empezado
    uint8_t vuelta;       // 1 = colocado contra una zona vista antes de haberse ido a otra
    uint8_t trabajando;   // 1 = corrigiendo en segundo plano
    float casa;           // 0–1: parte de lo que ve que casa con lo que ya había. 0 = no hay con qué comparar
    uint32_t version;     // sube al corregir lo ya escaneado: las poses dadas antes han cambiado (esc_cierre_pose)
    uint32_t claves;
    float megas;          // de lo guardado para rehacer, sin contar las fotos en gris (0,4 MB por clave) ni el volumen
    float escala;         // por cuánto se multiplica la profundidad del LiDAR para que todo mida lo que dice ARKit: la deduce esc_cierre_terminar
                          // (±5 % como mucho; 1 si sale a menos de un 2 % de 1, que es ruido, o si cada mitad del recorrido por su cuenta no pasa del 1 % hacia el mismo lado) y la aplica al volumen (cambia un poco el lado de su vóxel), a las poses y a lo que se añada después.
                          // Lo único que queda por multiplicar es la profundidad guardada con cada foto (dataset/lidar)
    float vista;          // la que ha salido, se haya aplicado o no: para el informe
} EscCierreInforme;

EscCierre *esc_cierre_new(void);          // uno por escaneo
void esc_cierre_free(EscCierre *c);       // si hay algo en segundo plano, acaba solo
void esc_cierre_reset(EscCierre *c);      // al vaciar el escaneo (esc_scanner_reset). Tras un salto o una relocalización de ARKit NO hace falta

// Coloca el fotograma, lo funde y, cada pocos segundos, corrige en segundo plano todo el recorrido y rehace los bloques de `s` que se hayan movido: la miniatura
// (esc_preview_update) lo recoge sola. En la misma cola de siempre. Pasar TODOS los fotogramas con seguimiento normal: los bruscos los descarta y le sirven para saber cuánto ha
// podido fallar ARKit.
//   lidar         256×192 con la pose de ARKit y con `color` (YCbCr): el brillo de la foto es lo que mejor corrige. Sin foto en el primero, solo usa la forma, y corrige peor
//   fuse          NULL, o la profundidad mejorada con IA. Ojo: lo que se rehace se funde con la del LiDAR
//   tiempo        ARFrame.timestamp
//   correccion    16 float por columnas (puede ser NULL): pose en el modelo = correccion · pose de ARKit, ahora
// 1 = fundido, 0 = descartado, -1 = datos no válidos.
int32_t esc_cierre_integrate(EscCierre *c, EscScanner *s, const EscDepthFrame *lidar, const EscDepthFrame *fuse, double tiempo, float lidar_offset,
                             float *correccion, EscCierreInforme *informe);

// Dónde está ahora en el modelo una pose de ARKit de esa hora (cámara → mundo, por columnas, OpenCV). Para guardar las fotos: hay que volver a pedirla al terminar, porque
// las correcciones mueven también lo ya hecho. 0, o -1.
int32_t esc_cierre_pose(const EscCierre *c, double tiempo, const float *arkit, float *sale);

// Al acabar el escaneo, antes de sacar la malla: último ajuste con todo. Bloqueante. 0 = hecho, 1 = cancelado (lo escaneado queda como
// estaba y vale; el `c` ya solo sirve para esc_cierre_pose y liberarlo), -1 = datos no válidos. `progreso` puede ser NULL.
int32_t esc_cierre_terminar(EscCierre *c, EscScanner *s, EscTexturaProgreso progreso, void *usuario, EscCierreInforme *informe);

// «Añadir más datos»: guardar tras terminar, junto a tsdf.bin, y cargar con él. Sin esto, lo de antes ni se corrige ni sirve para colocar lo nuevo. 0, o -1.
int32_t esc_cierre_guarda(EscCierre *c, const char *archivo);
EscCierre *esc_cierre_carga(const char *archivo);     // NULL si no vale: entonces, esc_cierre_new, y lo que ya había en el volumen no se toca

#ifdef __cplusplus
}
#endif
#endif
