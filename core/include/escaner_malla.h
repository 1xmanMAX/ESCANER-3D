// Malla ligera: aplanar, simplificar y comprimir el TSDF (core/src/planos.rs, simplificar.rs, tsdf_compacto.rs).
#ifndef ESCANER_MALLA_H
#define ESCANER_MALLA_H
#include "escaner_core.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float tolerancia;   // m; 0 = 4 mm o 0,6 aristas. LiDAR sin fotos: 0.006. Un relieve menor se pierde
    float angulo;       // grados; 0 = 12
    float lado_minimo;  // m; 0 = 4 cm o 6 aristas
} EscPlanosParams;

// Prepara una malla de fuera: suelda los vértices repetidos a menos de `soldar` m (0 = no) y parte las aristas de más de `arista` m (0 = no)
// hasta pasar de `max_triangulos`. NULL si no queda nada. Se libera con esc_mesh_free.
EscMesh *esc_mesh_montar(const EscMesh *m, float soldar, float arista, uint32_t max_triangulos);

// Copia con las zonas planas aplanadas y los cantos entre ellas afilados. `planos` puede ser NULL. NULL si `m` está vacía.
EscMesh *esc_mesh_aplanar(const EscMesh *m, EscPlanosParams params, uint32_t *planos);
// Para el modo objeto: aguanta las ondas del LiDAR en pantallas y cristales (hasta 1,4 cm en zonas rectangulares de 13 cm o más),
// tapa sus agujeros y no toca lo curvo ni lo que sobresale de un plano más que su ruido. Con `tolerancia` 0, los valores probados.
EscMesh *esc_mesh_aplanar_objeto(const EscMesh *m, EscPlanosParams params, uint32_t *planos);

typedef struct {
    float error_max;      // m, contra los vértices de `m`; 0 = 1 mm. En el borde de lo escaneado, al menos media arista
    float color_max;      // RMS 0–255 por triángulo; 0 = 12; negativo = no mirar el color (malla que llevará textura)
    uint32_t triangulos;  // parar al llegar; 0 = seguir mientras quepa en el error
    float angulo_canto;   // grados; duplica vértices en los cantos para que cada cara tenga su normal. 0 = no. Para ver: 40
} EscLigeraParams;

// Copia con menos triángulos. Llamar después de `esc_mesh_aplanar`. NULL si `m` está vacía.
EscMesh *esc_mesh_aligerar(const EscMesh *m, EscLigeraParams params);

// En prueba, apagado: guardar por separado los dos lados de las paredes finas, para que no salgan agujereadas. Antes de escanear y
// después de esc_scanner_set_object_mode, que lo apaga. No se guarda en tsdf.bin: hay que sacar la malla antes de cerrar.
void esc_scanner_set_split_sides(EscScanner *s, uint8_t on);

// `tsdf.bin` ⇄ comprimido. `perdida` 0: idéntico al descomprimir; 1: redondea por debajo del ruido. Octetos escritos, o -1.
int64_t esc_tsdf_comprimir(const char *tsdf, const char *salida, uint8_t perdida);
int64_t esc_tsdf_descomprimir(const char *comprimido, const char *salida);

#ifdef __cplusplus
}
#endif
#endif
