// API C del núcleo Rust de ESCANER-3D. Ver core/src/ffi.rs.
#ifndef ESCANER_CORE_H
#define ESCANER_CORE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscScanner EscScanner;
typedef struct EscMesh EscMesh;

typedef struct {
    float fx, fy, cx, cy;
} EscIntrinsics;

typedef struct {
    float voxel_size;   // metros
    float truncation;   // metros
    float min_depth;
    float max_depth;
    float max_weight;
} EscTsdfParams;

enum { ESC_COLOR_NONE = 0, ESC_COLOR_YCBCR420 = 1, ESC_COLOR_BGRA8 = 2 };

typedef struct {
    uint32_t format;
    uint32_t width, height;
    const uint8_t *plane0; uint32_t plane0_stride;
    const uint8_t *plane1; uint32_t plane1_stride;
} EscColorImage;

typedef struct {
    const float *depth; uint32_t width, height, depth_stride;   // stride en bytes
    const uint8_t *confidence; uint32_t confidence_stride;      // confidence puede ser NULL
    uint8_t min_confidence;
    EscIntrinsics intrinsics;    // a la resolución de la profundidad
    float cam_to_world[16];      // column-major, convención OpenCV
    EscColorImage color;
} EscDepthFrame;

enum { ESC_EXPORT_MESH_PLY = 0, ESC_EXPORT_MESH_OBJ = 1, ESC_EXPORT_POINTS_PLY = 2, ESC_EXPORT_GAUSSIAN_PLY = 3 };

const char *esc_version(void);

EscScanner *esc_scanner_new(EscTsdfParams params);
void esc_scanner_free(EscScanner *s);
void esc_scanner_reset(EscScanner *s);
int64_t esc_scanner_integrate(EscScanner *s, const EscDepthFrame *frame);
uint64_t esc_scanner_block_count(const EscScanner *s);
uint64_t esc_scanner_memory_bytes(const EscScanner *s);
EscMesh *esc_scanner_extract_mesh(const EscScanner *s, float min_weight, uint32_t smooth_iterations);

void esc_mesh_free(EscMesh *m);
uint64_t esc_mesh_vertex_count(const EscMesh *m);
uint64_t esc_mesh_triangle_count(const EscMesh *m);
const float *esc_mesh_positions(const EscMesh *m);   // 3 floats por vértice
const float *esc_mesh_normals(const EscMesh *m);     // 3 floats por vértice
const uint8_t *esc_mesh_colors(const EscMesh *m);    // RGB por vértice
const uint32_t *esc_mesh_indices(const EscMesh *m);  // 3 por triángulo
int32_t esc_mesh_export(const EscMesh *m, const char *path, uint32_t format);

// ───────────── Prompt LiDAR para PromptDA ─────────────
// Rellena huecos (vecino válido más cercano) y normaliza a [0,1] con min/max de píxeles válidos.
int32_t esc_prompt_prepare(const float *depth, uint32_t width, uint32_t height, uint32_t depth_stride,
                           const uint8_t *confidence, uint32_t conf_stride, uint8_t min_confidence,
                           float *out_normalized, float *out_min, float *out_max);

// ───────────── Gaussian Splatting ─────────────

typedef struct EscSplatScene EscSplatScene;

typedef struct {
    float max_distance;    // m: distancia máxima a la superficie LiDAR
    float min_opacity;     // 0..1
    float bounds_margin;   // m
    uint8_t crop_outside;  // 1 = eliminar lo que queda fuera de la caja del LiDAR
    float max_scale;       // m: eje mayor máximo
} EscPruneOptions;

typedef struct {
    uint64_t total, kept, removed_far, removed_transparent, removed_outside, removed_huge;
} EscPruneStats;

// Poda de "floaters" guiada por la nube LiDAR. 0 = OK.
int32_t esc_splat_prune(const char *input_ply, const char *surface_ply, const char *output_ply,
                        EscPruneOptions options, EscPruneStats *stats);

// Visor: carga un PLY 3DGS y ordena de atrás hacia delante.
EscSplatScene *esc_splat_scene_load(const char *path);
void esc_splat_scene_free(EscSplatScene *s);
uint64_t esc_splat_scene_count(const EscSplatScene *s);
void esc_splat_scene_data(const EscSplatScene *s, const float **positions /*3*/, const float **colors /*RGBA*/,
                          const float **covariances /*6*/);
const uint32_t *esc_splat_scene_sort(EscSplatScene *s, const float eye[3], const float forward[3]);

// Entrenamiento con Brush (compilado con la feature `splat`).
typedef struct {
    uint32_t stage;   // 0 inicio, 1 cargado, 2 entrenando, 3 densificando, 4 evaluando, 5 terminado
    uint32_t iter, total, num_splats;
    float psnr, ssim, elapsed_s;
} EscSplatProgress;

typedef struct {
    uint32_t preset;          // 0 vista previa, 1 estándar, 2 alta, 3 máxima
    uint32_t total_steps;     // 0 = del preajuste
    uint32_t max_resolution;  // 0 = del preajuste
    uint32_t max_splats;      // 0 = del preajuste
    uint32_t sh_degree;       // UINT32_MAX = del preajuste
    uint32_t export_every;    // 0 = solo al final
    const char *export_dir;
} EscSplatTrainOptions;

typedef void (*EscSplatProgressFn)(EscSplatProgress progress, void *user_data);

// Bloqueante. 0 OK (ruta del PLY en out_path), 1 cancelado, -1 error (mensaje en out_path).
int32_t esc_splat_train(const char *dataset_dir, const EscSplatTrainOptions *options,
                        EscSplatProgressFn progress, void *user_data, char *out_path, size_t out_len);
void esc_splat_cancel(void);

#ifdef __cplusplus
}
#endif
#endif
