// Textura desde las fotos: malla + dataset de la app → GLB y/o USDZ con atlas JPEG.
#ifndef ESCANER_TEXTURA_H
#define ESCANER_TEXTURA_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

// Poses de las fotos ya ajustadas (las da esc_mesh_bordes, bordes.h), para no repetir el ajuste al poner las fotos. Se libera con esc_poses_fotos_free.
typedef struct EscPosesFotos EscPosesFotos;
void esc_poses_fotos_free(EscPosesFotos *poses);

typedef struct {
    uint32_t max_lado;    // lado máximo del atlas; 0 = 4096
    uint32_t calidad;     // JPEG 30–100; 0 = 85
    float detalle;        // texeles por píxel de foto; 0 = 1 (0,5 pesa bastante menos)
    uint8_t sin_alinear;  // 1 = no corregir la deriva de las poses
    uint8_t sin_nivelar;  // 1 = no igualar exposición ni costuras
    const EscPosesFotos *poses;  // NULL = ajustarlas aquí. Si no son de estas mismas fotos, se ignoran. Debe vivir hasta que acabe la llamada
} EscTexturaOpciones;

typedef struct {
    uint32_t fotos, fotos_usadas;
    uint64_t glb_bytes, usdz_bytes;
    float sin_foto;           // fracción del área que ninguna foto ve (lleva color de vértice)
    float mm_por_texel;
    float correccion_mm, correccion_grados;  // corrección media de las poses
} EscTexturaInforme;

// Recibe 0..1 desde varios hilos; devolver 0 cancela.
typedef uint8_t (*EscTexturaProgreso)(float avance, void *usuario);

// Bloqueante: llamar fuera del hilo principal. `dataset` es la carpeta con images/ y sparse/0/.
// `colores` (RGB8 por vértice), `glb`, `usdz`, `progreso`, `informe` y `error` pueden ser NULL (glb o usdz, no los dos).
// 0 = bien, 1 = cancelado, -1 = error con mensaje en `error`.
int32_t esc_textura_exportar(const char *dataset, const float *posiciones, const uint8_t *colores, uint64_t n_vertices,
                             const uint32_t *indices, uint64_t n_triangulos, EscTexturaOpciones opciones,
                             const char *glb, const char *usdz, EscTexturaProgreso progreso, void *usuario,
                             EscTexturaInforme *informe, char *error, size_t error_len);

typedef struct {
    uint32_t fotos;
    float correccion_mm, correccion_grados;  // corrección media
} EscFotosAlineadas;

// Corrige la deriva de las poses de `dataset`/sparse/0/images.txt con las fotos y la malla PLY. Llamar ANTES de entrenar
// gaussianas, fuera del hilo principal. Guarda las originales en images_arkit.txt y siempre parte de ellas.
// 0 = bien, 1 = cancelado, -1 = error con mensaje; en los dos últimos casos las poses no cambian: se puede entrenar igual.
int32_t esc_fotos_alinear(const char *dataset, const char *malla_ply, EscTexturaProgreso progreso, void *usuario,
                          EscFotosAlineadas *informe, char *error, size_t error_len);

#ifdef __cplusplus
}
#endif
#endif
