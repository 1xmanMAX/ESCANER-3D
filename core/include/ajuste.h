// Ajuste conjunto de las fotos clave: poses y error suave de la profundidad (core/src/ajuste_ffi.rs).
// Uso: nuevo → foto (una vez por foto clave) → resuelve → pose y corrige por cada foto → fundir de nuevo → libre.
#ifndef ESC_AJUSTE_H
#define ESC_AJUSTE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscAjuste EscAjuste;

typedef struct {
    uint32_t nodos_x, nodos_y;       // rejilla de corrección de la profundidad de cada foto
    uint32_t vecinas;                // fotos vecinas de cada foto
    uint32_t paso;                   // separación de las muestras (píxeles del mapa de 256 de ancho)
    float sigma_t, sigma_r;          // error creíble de ARKit (m, rad)
    float sigma_prof, sigma_suave;   // error suave creíble del LiDAR (relativo) y su cambio de un nodo a otro
    float peso_geo, peso_foto;       // 0 = no usar ese tipo de residuo
    uint32_t corrige_prof;           // 0 = solo poses
} EscAjusteParametros;

typedef struct {
    uint32_t aplicado;                        // 1 = corregido; 0 = no mejoraba y todo queda como estaba
    uint32_t parejas, iteraciones;
    float control_antes, control_despues;     // acuerdo entre fotos en muestras no usadas para ajustar (0–1)
    float geo_antes, geo_despues;             // desacuerdo mediano entre fotos (m)
    float mueve_pose, mueve_prof;             // corrección media (m; relativa)
} EscAjusteInforme;

typedef struct { float fx, fy, cx, cy; } EscAjusteCamara;

// Devuelve false para cancelar.
typedef bool (*EscAjusteProgreso)(float avance, void *usuario);

EscAjusteParametros esc_ajuste_parametros(void);  // los de fábrica
EscAjuste *esc_ajuste_nuevo(EscAjusteParametros p);
void esc_ajuste_libre(EscAjuste *a);
// `prof` en metros (0 = nada) y `gris` (plano Y de la foto) con el mismo encuadre; `k` en píxeles de `gris`; `conf` 0–2 o NULL;
// pasos en elementos; `cam_a_mundo` 16 float por columnas, OpenCV. Copia lo que necesita. Devuelve el número de la foto, o -1.
int32_t esc_ajuste_foto(EscAjuste *a, const float *prof, uint32_t pw, uint32_t ph, uint32_t p_paso, const uint8_t *conf, uint32_t c_paso,
                        const uint8_t *gris, uint32_t gw, uint32_t gh, uint32_t g_paso, EscAjusteCamara k, const float *cam_a_mundo);
// 1 = corregido, 0 = sin cambios, -1 = argumentos malos. Tarda segundos: fuera del hilo principal.
int32_t esc_ajuste_resuelve(EscAjuste *a, EscAjusteProgreso progreso, void *usuario, EscAjusteInforme *informe);
int32_t esc_ajuste_pose(const EscAjuste *a, uint32_t foto, float *cam_a_mundo);
// Corrige `prof` en su sitio, a cualquier resolución con el mismo encuadre.
int32_t esc_ajuste_corrige(const EscAjuste *a, uint32_t foto, float *prof, uint32_t w, uint32_t h, uint32_t paso);

#ifdef __cplusplus
}
#endif
#endif
