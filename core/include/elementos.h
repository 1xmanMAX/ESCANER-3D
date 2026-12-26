// Corregir la malla sabiendo qué es cada cosa (core/src/elementos.rs). Las máscaras salen de Elementos.mlpackage (ml/elementos).
#ifndef ESCANER_ELEMENTOS_H
#define ESCANER_ELEMENTOS_H
#include "escaner_core.h"
#include "caras.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscElementos EscElementos;

enum { ESC_TIPO_NADA = 0, ESC_TIPO_PANTALLA = 1, ESC_TIPO_PORTATIL = 2, ESC_TIPO_FINO = 3, ESC_TIPO_REVOLUCION = 4 };
// Qué ha hecho esc_elementos_corregir: su tipo no se corrige; corregido; las medidas dicen que tiene otra forma; faltan medidas; es casi
// plano, pero en las fotos no se ve un rectángulo.
enum { ESC_ELEMENTO_SIN_REGLA = 0, ESC_ELEMENTO_CORREGIDO = 1, ESC_ELEMENTO_OTRA_FORMA = 2, ESC_ELEMENTO_POCOS_DATOS = 3, ESC_ELEMENTO_DUDOSO = 4 };

typedef struct {
    uint32_t clase;      // COCO, de 1 a 90 (72 pantalla, 73 portátil, 84 libro, 47 taza…)
    uint32_t tipo, estado;
    uint32_t fotos, vertices;
    float nota;          // parte de los votos que se lleva la clase (0–1)
    float movido_mm;     // movimiento medio de lo corregido
    float medida_mm;     // alto sobre su mesa (FINO) o radio medio (REVOLUCION); 0 = no aplica
    float relleno_cm2;   // superficie añadida para cerrar huecos de una pantalla o una tapa
    float centro[3];
} EscElementoInfo;

// `m`: malla completa, sin aligerar, en el marco de las poses de `dataset`. Copia lo que necesita. NULL si está vacía.
EscElementos *esc_elementos_new(const EscMesh *m);
void esc_elementos_free(EscElementos *e);
// Una por objeto visto en cada foto (con su nombre en el dataset). `logits`: w × h, > 0 = objeto, sobre la foto entera.
// 1 = cuenta; 0 = no toca la malla; -1 = error. Con notas de menos de 0,2 no merece la pena.
int32_t esc_elementos_mascara(EscElementos *e, const char *dataset, const char *nombre, uint32_t clase, float nota,
                              const float *logits, uint32_t w, uint32_t h);
// Junta las fotos en objetos. Cuántos hay.
uint32_t esc_elementos_resolver(EscElementos *e);
int32_t esc_elementos_info(const EscElementos *e, uint32_t i, EscElementoInfo *info);        // 0, o -1
int32_t esc_elementos_clase(EscElementos *e, uint32_t i, uint32_t clase);                    // el usuario la cambia (0 = no corregir)
int32_t esc_elementos_vertices(const EscElementos *e, int32_t *de);                          // por vértice: su objeto, o -1
// Malla nueva: los vértices, movidos, y si a una pantalla le faltaban trozos, su cara entera añadida al final. Donde las fotos ven
// relieve (unas teclas), se respeta. Se libera con esc_mesh_free. Después, `info` dice qué se ha hecho.
EscMesh *esc_elementos_corregir(EscElementos *e);
// Después de corregir: las pantallas y tapas que ha dejado planas, para ponerlas en la malla de la fotogrametría con esc_caras_poner. Escribe hasta `cabe` y
// devuelve cuántas hay (con `sale` NULL, solo cuenta); -1 = error.
int32_t esc_elementos_caras(const EscElementos *e, EscCara *sale, uint32_t cabe);

#ifdef __cplusplus
}
#endif
#endif
