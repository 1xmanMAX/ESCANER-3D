// Miniatura en directo por trozos: cada llamada rehace solo lo que ha cambiado (core/src/preview_groups.rs).
#ifndef ESCANER_PREVIEW_H
#define ESCANER_PREVIEW_H
#include "escaner_core.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscPreview EscPreview;

typedef struct {
    float center[3];         // punto de interés: más detalle y antes
    uint32_t max_triangles;  // total aproximado; lo lejano pierde detalle. 0 = sin límite
    uint32_t max_groups;     // grupos por llamada, el resto espera a la siguiente: acota el tiempo. 0 = todos
    float min_weight;        // 0.5 como la malla final
    uint8_t quality;         // 1 = de rojo (poco visto o de lejos) a verde; 0 = color real. Cambiarlo rehace todo
} EscPreviewOptions;

typedef struct {
    uint32_t updated, removed;  // grupos a recoger con las dos funciones de abajo
    uint32_t pending;           // cambiados que esperan turno
    uint32_t triangles;         // total que debe tener la app tras aplicar esta respuesta
} EscPreviewChanges;

typedef struct {
    int32_t key[3];             // identifica el grupo: sustituir entero el que hubiera
    uint32_t level;             // 0 = todo el detalle; 1, 2, 3 = celdas 2, 4, 8 veces mayores
    uint32_t vertices, triangles;
    const float *positions;     // 3 por vértice, en metros, coordenadas del escaneo
    const float *normals;       // 3 por vértice
    const uint8_t *colors;      // RGB
    const uint32_t *indices;    // 3 por triángulo
} EscPreviewGroup;

EscPreview *esc_preview_new(void);
void esc_preview_free(EscPreview *p);
// En la misma cola que esc_scanner_integrate. Aplicar primero los que desaparecen y luego los cambiados.
// Si el escáner se reinicia o se cambia por otro, lo detecta y retira lo anterior. 0, o -1 si los argumentos no valen.
int32_t esc_preview_update(EscPreview *p, const EscScanner *s, const EscPreviewOptions *options, EscPreviewChanges *out);
// Los punteros valen hasta la siguiente actualización: copiar antes de salir de la cola.
int32_t esc_preview_group(const EscPreview *p, uint32_t i, EscPreviewGroup *out);
int32_t esc_preview_removed(const EscPreview *p, uint32_t i, int32_t key[3]);

#ifdef __cplusplus
}
#endif
#endif
