// «Qué falta»: huecos y zonas flojas del escaneo, y desde dónde mirarlos (core/src/que_falta.rs). Vertical: +Y, como ARKit.
#ifndef ESCANER_QUE_FALTA_H
#define ESCANER_QUE_FALTA_H
#include "escaner_core.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscMissing EscMissing;

typedef struct {
    float center[3];
    float normal[3];   // hacia fuera
    float eye[3];      // desde dónde mirarlo: a unos 45 cm más media zona, nunca bajo el suelo
    float size;        // diámetro aproximado (m), 0.04 como poco
    uint32_t reason;   // 1 falta superficie, 2 pocas medidas, 3 solo visto de lejos (> 1 m), 4 solo visto de refilón (> 70°),
                       // 5 el resultado no se parece a las fotos (solo esc_splat_error_zones)
} EscMissingZone;

typedef struct {
    float center[3];     // punto de interés: el objeto es lo que haya ahí por encima del suelo
    float radius;        // 1.0
    float min_weight;    // 0.5
    uint32_t max_blocks; // trabajo por llamada: 1000. 0 = todo
} EscMissingOptions;

typedef struct {
    EscMissingZone zones[5]; // lo que falta primero, de mayor a menor
    uint32_t count;
    float covered;           // parte del objeto ya escaneada, 0–1, sin contar la base; negativo si no se distingue un objeto
    uint32_t pending;        // bloques cercanos por revisar: si no es 0, el resultado es provisional
} EscMissingResult;

EscMissing *esc_missing_new(void);
void esc_missing_free(EscMissing *m);
// Una vez por segundo, en la misma cola que esc_scanner_integrate. `camera`: pose cámara→mundo (16 float por columnas, OpenCV)
// o NULL; sin ella no hay motivos 3 y 4. 0, o -1 si los argumentos no valen.
int32_t esc_missing_update(EscMissing *m, const EscScanner *s, const float *camera, const EscMissingOptions *options, EscMissingResult *out);

// Al acabar esc_splat_train: hasta 5 zonas donde `ply` menos se parece a las fotos del dataset, de peor a mejor, con motivo 5.
// `errors`: NULL o 5 float, error medio de cada una (0–1). Devuelve cuántas; -1 si falla. Usa la GPU: fuera del hilo principal.
// No ve lo que no sale en ninguna foto; de eso se encarga esc_missing_update.
int32_t esc_splat_error_zones(const char *dataset_dir, const char *ply, EscMissingZone out[5], float *errors);

#ifdef __cplusplus
}
#endif
#endif
