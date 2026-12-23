// API C del núcleo Rust de ESCANER-3D. Ver core/src/ffi.rs.
#ifndef ESCANER_CORE_H
#define ESCANER_CORE_H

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

#ifdef __cplusplus
}
#endif
#endif
