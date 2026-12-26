// Recorridos 360 y fotos 3D desde un escaneo con fotos (core/src/panorama.rs).
#ifndef ESCANER_PANORAMA_H
#define ESCANER_PANORAMA_H
#include "escaner_core.h"
#include "textura.h"
#ifdef __cplusplus
extern "C" {
#endif

// Bloqueantes: fuera del hilo principal. `progreso` llega desde cualquier hilo (NULL = sin avisos; devolver 0 cancela).
//   dataset  carpeta con images/ y sparse/0/
//   malla    la del escaneo, SIN simplificar
//   salida   carpeta donde escribir; se crea
// 0 = bien, 1 = cancelado, -1 = no se ha podido (`error` dice por qué; puede ser NULL).
//
// Los .prof son u32 ancho, u32 alto y f32 por filas: distancia en metros en cada dirección. Fila 0 = arriba; las columnas recorren la longitud
// de izquierda a derecha. Longitud 0 = -z de ARKit y crece hacia +x; dirección = (cos lat · sen lon, sen lat, -cos lat · cos lon).

typedef struct {
    uint32_t paradas;
    float visto; // parte de lo que se ve que sale de fotos (0 a 1); el resto está rellenado
} EscRecorridoInforme;

// Una panorámica completa cada `paso` metros del camino (0 = 1 m) y `ancho` píxeles (0 = 4096): pano_NNN.jpg (esfera estándar, con sus datos XMP),
// pano_NNN.prof y recorrido.json {paradas: [{archivo, posicion, rumbo, suelo, visto, enlaces}]}.
int32_t esc_recorrido(const char *dataset, const EscMesh *malla, const char *salida, float paso, uint32_t ancho, EscTexturaProgreso progreso, void *usuario,
                      EscRecorridoInforme *informe, char *error, size_t cabe);

// El fondo como un mural: mural.jpg, mural.prof y foto3d.json {sujeto, ojo, giro: [izquierda, derecha, abajo, arriba], campo, lon, lat, visto}.
// `delante` = malla de lo que se escaneó, para ponerle las fotos (esc_mesh_free). Usa dataset/masks/<foto>.png si existe (blanco = lo de delante).
int32_t esc_foto3d(const char *dataset, const EscMesh *malla, const char *salida, uint32_t ancho, EscTexturaProgreso progreso, void *usuario,
                   EscMesh **delante, char *error, size_t cabe);

#ifdef __cplusplus
}
#endif
#endif
