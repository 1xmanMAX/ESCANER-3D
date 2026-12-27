// Formato propio de los modelos con fotos, .esc3d (core/src/compacto.rs). Lo escribe esc_textura_exportar si en lugar de `glb` recibe una ruta acabada en .esc3d.
#ifndef ESC_MODELO_H
#define ESC_MODELO_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscModelo EscModelo;
typedef struct {
    const float *posiciones;  // 3 por vértice, metros
    const float *uv;          // 2 por vértice; (0,0) = arriba a la izquierda
    const uint32_t *indices;  // 3 por triángulo
    uint32_t vertices, triangulos;
    const uint8_t *jpg;       // la imagen
    size_t jpg_bytes;
} EscModeloDatos;

EscModelo *esc_modelo_abre(const char *ruta);  // NULL si no vale
void esc_modelo_free(EscModelo *m);
void esc_modelo_datos(const EscModelo *m, EscModeloDatos *salida);  // los punteros viven hasta esc_modelo_free
// A .usdz o .glb, para compartir. Bloqueante. 0, o -1.
int32_t esc_modelo_convierte(const char *ruta, const char *salida);

#ifdef __cplusplus
}
#endif
#endif
