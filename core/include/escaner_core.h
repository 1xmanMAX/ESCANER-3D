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

// Modo objeto (1): paredes finas, y lo visto de cerca manda sobre lo visto de lejos. 0 = espacios (por defecto).
void esc_scanner_set_object_mode(EscScanner *s, uint8_t on);
// Lo escaneado hasta ahora a menos de radius m de center, para enseñarlo en directo. quality != 0: de rojo (poco visto) a
// verde (bien visto). NULL si no hay nada.
EscMesh *esc_scanner_preview(const EscScanner *s, const float center[3], float radius, uint8_t quality, uint32_t max_blocks);

void esc_mesh_free(EscMesh *m);
uint64_t esc_mesh_vertex_count(const EscMesh *m);
uint64_t esc_mesh_triangle_count(const EscMesh *m);
const float *esc_mesh_positions(const EscMesh *m);   // 3 floats por vértice
const float *esc_mesh_normals(const EscMesh *m);     // 3 floats por vértice
const uint8_t *esc_mesh_colors(const EscMesh *m);    // RGB por vértice
const uint32_t *esc_mesh_indices(const EscMesh *m);  // 3 por triángulo
int32_t esc_mesh_export(const EscMesh *m, const char *path, uint32_t format);

// ───────────── Secciones: persistencia del TSDF y alineación ICP ─────────────
int32_t esc_scanner_save(const EscScanner *s, const char *path);  // 0 ok
// Como si el mundo midiera `escala` veces más, para que case con una malla ya multiplicada (esc_mesh_escala). 0 ok
int32_t esc_scanner_save_scaled(const EscScanner *s, const char *path, float escala);
EscScanner *esc_scanner_load(const char *path);                    // NULL si falla

typedef struct {
    float voxel_size;            // nivel fino (m); los gruesos usan 2x y 4x. Típico 0.01
    float initial_max_distance;  // radio de correspondencia inicial (m). Típico 0.3
    uint32_t max_iterations;     // por nivel. Típico 30
    uint32_t levels;             // 1..3
} EscIcpOptions;

typedef struct {
    float transform[16];      // column-major: T · source ≈ target
    float fitness;            // fracción de source con correspondencia (≈ solape)
    float rmse;               // m, punto-a-plano
    double information[36];   // 6x6 fila a fila (wx wy wz tx ty tz), para el grafo de poses
    float conditioning[2];    // λmin/λmax traslación, rotación (≈0 = dirección no observable)
    uint8_t degenerate;       // pasillo, pared plana...: no fiarse de alguna dirección
    uint32_t iterations;
} EscIcpResult;

// Une mallas con su transformación (column-major, 16 floats cada una; NULL = identidad).
EscMesh *esc_mesh_merge(const EscMesh *const *meshes, const float *transforms, uint32_t count);

// Nubes xyz contiguas. initial column-major o NULL. 0 ok, -1 sin convergencia.
// El objetivo se recorta a la zona de la fuente: se puede pasar todo lo escaneado antes.
int32_t esc_icp_align(const float *source, uint64_t source_count, const float *target, uint64_t target_count,
                      const float *initial, EscIcpOptions options, EscIcpResult *out);

typedef struct {
    const char *path;          // TSDF guardado con esc_scanner_save
    float transform[16];       // sección → proyecto, column-major
    float min[3], max[3];      // caja en el marco de la sección
} EscProjectPart;

// ───────────── EscDepth, comprobación del LiDAR y coordenadas geográficas ─────────────
// Entrada de EscDepth: 5×height×width floats. scene NULL = sin escaneo previo; confidence NULL = alta.
int32_t esc_escdepth_prepare(const float *depth, uint32_t width, uint32_t height, uint32_t depth_stride,
                             const uint8_t *confidence, uint32_t conf_stride, const EscScanner *scene,
                             EscIntrinsics intrinsics, const float *cam_to_world, float *out, float *out_log_median);
typedef struct { float distance, rms, tilt_deg; uint32_t points; } EscPlaneCheck;
// Distancia perpendicular a la pared del centro de la imagen. 0 ok, 1 no es una pared lisa, -1 error.
int32_t esc_wall_distance(const float *depth, uint32_t width, uint32_t height, uint32_t depth_stride,
                          const uint8_t *confidence, uint32_t conf_stride, EscIntrinsics intrinsics, EscPlaneCheck *out);
// Corrección (m) que se suma a la profundidad de los fotogramas siguientes.
void esc_scanner_set_depth_offset(EscScanner *s, float metres);
typedef struct { uint32_t zone; uint8_t north; double easting, northing; } EscUtm;
// Grados → UTM (GRS80, sin cambio de datum). zone 0 = automática. 0 ok, -1 fuera de rango.
int32_t esc_geo_to_utm(double lat, double lon, uint32_t zone, EscUtm *out);
// Une los PLY entrenados de cada sección (parts[i].path) en el marco del proyecto. Nº de gaussianas o -1.
int64_t esc_splat_merge(const EscProjectPart *parts, uint32_t count, const char *out);

// ───────────── Medir y recortar ─────────────
// Caja girada yaw radianes en torno a la vertical; keep_inside 0 = quitar lo de dentro. NULL si no queda nada.
EscMesh *esc_mesh_crop(const EscMesh *m, const float center[3], const float half[3], float yaw, uint8_t keep_inside);
// Quita los trozos sueltos menores que min_fraction del mayor, o con menos de min_triangles.
EscMesh *esc_mesh_remove_loose(const EscMesh *m, float min_fraction, uint32_t min_triangles, uint32_t *removed);
// Abre una malla PLY exportada por la app. NULL si no lo es.
EscMesh *esc_mesh_load(const char *path);
typedef struct { double above, below, surface, footprint; } EscVolume; // m³, m³, m², m²
// Volumen entre la malla y el plano horizontal y = base.
void esc_mesh_volume(const EscMesh *m, float base, EscVolume *out);

// ───────────── Aislar un objeto con un toque ─────────────
// Submalla del objeto tocado, separada de su apoyo. NULL si no es un objeto suelto.
EscMesh *esc_object_segment(const EscMesh *m, const float tap[3], float voxel_size, float max_radius);
typedef struct {
    char name[64];                  // archivo en images/
    uint32_t width, height;
    uint8_t visible;                // 0 = el objeto no se ve en la foto
    float point[2], min[2], max[2]; // píxeles: punto sobre el objeto y caja
} EscPhotoPrompt;
// Proyecta el objeto en todas las fotos. Devuelve el nº de fotos (escribe como mucho capacity) o -1.
int32_t esc_object_prompts(const EscMesh *object, const EscScanner *scene, const char *dataset_dir,
                           EscPhotoPrompt *out, uint32_t capacity);

// ───────────── Modelos generados con escala real ─────────────
// Malla desde memoria (calcula normales). NULL si los datos no son válidos.
EscMesh *esc_mesh_new(const float *positions, const uint8_t *colors, uint32_t vertices, const uint32_t *indices, uint32_t triangles);
typedef struct {
    float transform[16];       // modelo → escaneo, column-major (incluye la escala)
    float scale;
    float error, second_error; // m; si se parecen, el objeto es simétrico
} EscModelFit;
// Ajusta un modelo sin medidas al objeto escaneado (y vertical en ambos). 0 ok, -1 si no encaja.
int32_t esc_model_fit(const EscMesh *model, const EscMesh *object, EscModelFit *out);

// ───────────── Marcadores AprilTag (tag36h11) como puntos de control ─────────────
typedef struct EscMarkers EscMarkers;
typedef struct {
    uint32_t id, views;
    double position[3];      // centro, en el marco de las poses
    double sigma;            // m
    double reprojection_px;
} EscMarker;
EscMarkers *esc_markers_new(void);
void esc_markers_free(EscMarkers *m);
void esc_markers_clear(EscMarkers *m);
// Luminancia de 8 bits; cam_to_world column-major (OpenCV). Devuelve marcadores visibles o -1.
int32_t esc_markers_observe(EscMarkers *m, const uint8_t *luma, uint32_t width, uint32_t height, uint32_t stride,
                            EscIntrinsics intrinsics, const float *cam_to_world);
// Vistos desde >= 3 sitios con paralaje. Devuelve el total (escribe como mucho capacity).
uint32_t esc_markers_solve(const EscMarkers *m, EscMarker *out, uint32_t capacity);

// ───────────── Grafo de poses global y registro sin pose inicial ─────────────
typedef struct {
    double transform[16];      // sección → proyecto, column-major. Entrada y salida
    double center[3];          // centro de la sección en su marco local
    uint32_t jornada;
    uint8_t in_project_frame;  // jornada en el marco del proyecto
} EscGraphSection;

typedef struct {
    uint32_t i, j;
    float transform[16];       // esc_icp_align(source = sección j local, target = sección i local)
    double information[36];
    double chi2;               // salida (NaN si no válida)
    uint8_t active;            // salida: 0 = rechazada por inconsistente
} EscGraphLoop;

typedef struct {
    uint32_t section;
    double local[3];           // en el marco de la sección
    double survey[3];          // E, N, H
    double sigma;              // m
} EscGraphGcp;

// Solo puntos de control en gcps (no los de comprobación). model como en esc_georef_solve.
int32_t esc_graph_optimize(EscGraphSection *sections, uint32_t section_count, EscGraphLoop *loops, uint32_t loop_count,
                           const EscGraphGcp *gcps, uint32_t gcp_count, uint32_t model);


// Funde los TSDF en una sola malla sin superficies dobles, por teselas de tile_m metros
// (memoria acotada). NULL si falla. Liberar con esc_mesh_free.
EscMesh *esc_project_fuse(const EscProjectPart *parts, uint32_t count, EscTsdfParams params, float tile_m,
                          float min_weight, uint32_t smooth_iterations);

typedef struct {
    float transform[16];       // T · source ≈ target
    float score, second_score; // encaje de la mejor solución y de la siguiente distinta
    uint8_t reliable;
} EscGlobalResult;

// y = vertical en ambas mallas. voxel típico 0.08. 0 ok, -1 sin solución.
int32_t esc_global_register(const EscMesh *source, const EscMesh *target, float voxel, EscGlobalResult *out);

// ───────────── Georreferenciación con puntos de control (GCP) y LAS ─────────────
// Marco local = mundo ARKit (m). Se pasa a ENU provisional (E=x, N=-z, U=y) y se estima
// survey = s·R·enu(local) + t, todo en double (las coordenadas UTM no caben en float).
typedef struct {
    double local[3];   // posición medida en el escaneo (mundo ARKit)
    double survey[3];  // E, N, H conocidas en el CRS del proyecto
    uint32_t role;     // 0 control, 1 comprobación, 2 desactivado
} EscGcp;

typedef struct {
    uint32_t model;    // 0 Yaw4, 1 YawScale5, 2 Rigid6, 3 Similarity7
    double scale;
    double rotation[9]; // fila a fila
    double translation[3];
} EscGeoTransform;

typedef struct {
    double residual[3];       // survey - predicho (E, N, U)
    double leave_one_out[3];  // NaN si no aplica
    uint8_t suspect;
} EscGcpResidual;

typedef struct {
    uint32_t count;
    double rmse_e, rmse_n, rmse_u, rmse_h, rmse_3d, max_3d;
} EscAccuracyStats;

typedef struct {
    EscGeoTransform transform;
    EscAccuracyStats control;      // residuos de ajuste (optimista)
    EscAccuracyStats control_loo;  // validación cruzada dejando uno fuera
    EscAccuracyStats check;        // puntos de comprobación: precisión real
} EscGeorefReport;

// model: 0..3 o 4 = automático (Yaw4 con 2 controles, YawScale5 con >= 3).
// Devuelve 0 ok, -1 pocos controles, -2 degenerado (colineales), -3 argumentos inválidos.
int32_t esc_georef_solve(const EscGcp *gcps, uint32_t count, uint32_t model,
                         EscGeorefReport *out, EscGcpResidual *out_residuals /* NULL o count */);
void esc_georef_apply(const EscGeoTransform *t, const double local[3], double out[3]);
// LAS 1.2 XYZ+RGB; transform NULL = local. scale 0 = 1 mm. EPSG 0 = sin CRS.
int32_t esc_mesh_export_las(const EscMesh *m, const char *path, const EscGeoTransform *transform,
                            double scale, uint16_t epsg_horizontal, uint16_t epsg_vertical);

// ───────────── Prompt LiDAR para PromptDA ─────────────
// Rellena huecos (vecino válido más cercano) y normaliza a [0,1] con min/max de píxeles válidos.
int32_t esc_prompt_prepare(const float *depth, uint32_t width, uint32_t height, uint32_t depth_stride,
                           const uint8_t *confidence, uint32_t conf_stride, uint8_t min_confidence,
                           float *out_normalized, float *out_min, float *out_max);

// Pone a 0 la profundidad de la red donde el LiDAR no la respalda (cielo, fondo lejano). lidar_stride en bytes.
uint64_t esc_depth_reject_unsupported(float *net, uint32_t net_width, uint32_t net_height,
                                      const float *lidar, uint32_t width, uint32_t height, uint32_t lidar_stride,
                                      const uint8_t *confidence, uint32_t conf_stride, uint8_t min_confidence, uint32_t radius);

// Escala la profundidad de la red para que coincida en mediana con el LiDAR + lidar_offset (m). Devuelve la escala.
float esc_depth_align(float *net, uint32_t net_width, uint32_t net_height,
                      const float *lidar, uint32_t width, uint32_t height, uint32_t lidar_stride,
                      const uint8_t *confidence, uint32_t conf_stride, float lidar_offset);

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
    const char *surface_tsdf; // tsdf.bin del escaneo: guía de profundidad y normales. NULL = solo fotos
} EscSplatTrainOptions;

typedef void (*EscSplatProgressFn)(EscSplatProgress progress, void *user_data);

// Bloqueante. 0 OK (ruta del PLY en out_path), 1 cancelado, -1 error (mensaje en out_path).
int32_t esc_splat_train(const char *dataset_dir, const EscSplatTrainOptions *options,
                        EscSplatProgressFn progress, void *user_data, char *out_path, size_t out_len);
void esc_splat_cancel(void);
void esc_splat_pause(uint8_t paused);  // 1 al pasar a segundo plano: iOS no deja usar la GPU
// Malla fina: profundidad de los splats vista desde las fotos, fundida en un TSDF. NULL si falla.
EscMesh *esc_splat_mesh(const char *dataset_dir, const char *ply, float voxel_size, float max_depth);

#ifdef __cplusplus
}
#endif
#endif
