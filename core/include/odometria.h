// Posición de la cámara SIN ARKit (core/src/odometria.rs): giroscopio + profundidad del LiDAR + las dos cámaras traseras a la vez.
// Para AVCaptureMultiCamSession. El interior puede cambiar; esta cabecera, no.
#ifndef ESCANER_ODOMETRIA_H
#define ESCANER_ODOMETRIA_H
#include "escaner_core.h"
#include "textura.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct EscOdometria EscOdometria;

// Una muestra de CMDeviceMotion, tal cual sale (ejes del teléfono; no hay que girar nada). 100 Hz.
typedef struct {
    double tiempo;          // CMDeviceMotion.timestamp, en segundos
    float giro[3];          // rotationRate, rad/s
    float gravedad[3];      // gravity, en g
    float aceleracion[3];   // userAcceleration, en g
} EscOdoImu;

// Imagen en gris de 8 bits: vale el plano Y de un búfer 420. Unos 640 px de ancho, SIN GIRAR (como sale del sensor, apaisada) y sin distorsión de lente
// (`isGeometricDistortionCorrectionEnabled`, que en la ultra gran angular viene activado).
typedef struct {
    const uint8_t *gris;    // NULL = en este fotograma no hay
    uint32_t ancho, alto, paso;   // paso = bytes por fila
    EscIntrinsics k;        // en píxeles de ESTA imagen (los de AVCameraCalibrationData o los del búfer, escalados)
    double tiempo;          // el SUYO: las dos cámaras no disparan a la vez, y girando 10 ms son varios píxeles. 0 = el del fotograma
} EscOdoImagen;

typedef struct {
    double tiempo;          // el de la profundidad (o el de la principal si no hay). Mismo reloj que el IMU: presentationTimeStamp en el reloj del sistema
    const float *profundidad;     // metros a lo largo del eje de la principal, Float32, alineada con ella; 0 o NaN = sin medida. NULL = sin LiDAR en este
    uint32_t prof_ancho, prof_alto, prof_paso;   // paso = bytes por fila
    const uint8_t *confianza;     // 0–2, `prof_ancho` bytes por fila. NULL si no hay (AVFoundation no la da)
    EscIntrinsics prof_k;         // en píxeles del mapa de profundidad
    EscOdoImagen principal;       // sin ella funciona, pero peor
    EscOdoImagen ultra;           // la que más ayuda en un pasillo y al girar
} EscOdoFotograma;

enum {
    ESC_ODO_ARRANCANDO = 0,   // aún no hay pose (falta IMU o profundidad)
    ESC_ODO_BIEN = 1,
    ESC_ODO_DUDOSA = 2,       // sigue, pero con poco apoyo: pedir ir más despacio o más luz
    ESC_ODO_PERDIDA = 3       // solo gira con el giroscopio, sin avanzar. Se recupera al volver a ver algo conocido
};

typedef struct {
    double tiempo;
    float pose[16];         // cámara PRINCIPAL → mundo, por columnas. Como ARFrame.camera.transform: metros, y del mundo hacia arriba; ejes de la cámara: x a la
                            // derecha de la imagen, y hacia arriba, z hacia atrás. El mundo empieza en la primera cámara
    int32_t estado;
    float apoyo;            // 0–1: cuánto se fía
    uint32_t version;       // sube cuando se corrigen las poses ya dadas (cada pocos segundos, en segundo plano): entonces, volver a pedirlas con esc_odo_poses. En ese
                            // fotograma la cámara da un saltito, de milímetros a pocos centímetros
} EscOdoPose;

// `principal_a_ultra`: 4×4 por columnas, en metros: lleva un punto de los ejes de la principal a los de la ultra gran angular, en los de Apple (x a la
// derecha, y hacia abajo, z hacia delante). Es AVCaptureDevice.extrinsicMatrix(from: principal, to: ultra), que viene en MILÍMETROS y de 4 columnas × 3 filas:
// dividir la traslación entre 1000 y añadir la fila 0 0 0 1. NULL = no se usará la ultra gran angular.
EscOdometria *esc_odo_new(const float *principal_a_ultra);
void esc_odo_free(EscOdometria *o);

// Las tres, desde una misma cola en serie. El IMU, siempre antes que el fotograma de su mismo instante (o de lo contrario se predice sin él).
int32_t esc_odo_imu(EscOdometria *o, const EscOdoImu *muestras, uint32_t n);                 // 0, o -1
// Copia lo que necesita. A 15 fotogramas por segundo basta; si uno tarda, se salta el siguiente. Devuelve el estado, o -1 si los datos no valen.
int32_t esc_odo_fotograma(EscOdometria *o, const EscOdoFotograma *f, EscOdoPose *sale);
// Todas las poses dadas, en orden, ya corregidas. Escribe hasta `cabe` y devuelve cuántas hay (con `sale` NULL, solo cuenta).
int32_t esc_odo_poses(const EscOdometria *o, EscOdoPose *sale, uint32_t cabe);
// Al terminar la captura: último ajuste con todo a la vez. Bloqueante, unos segundos: fuera del hilo principal. Después, esc_odo_poses. 0, o -1.
int32_t esc_odo_terminar(EscOdometria *o);
// Para depurar: desde ahora guarda en `ruta` todo lo que entra (unos 150 MB por minuto), y se puede repetir en el ordenador. 0, o -1.
int32_t esc_odo_grabar(EscOdometria *o, const char *ruta);

// ───────────── Escanear con las dos cámaras, sin ARKit ─────────────
// La profundidad que entra por esc_odo_fotograma se guarda sola, comprimida en memoria (unos 7 MB por minuto a 256×192; a 320×240, unos 12): no hay que escribirla en
// disco. Cinco mapas por segundo; si se llena (120 MB), se queda con uno de cada dos y sigue a la mitad de ritmo.

// Para la vista en directo: lo escaneado hasta ahora, a 2 cm, con las correcciones ya hechas (se rehace sola cada vez que sube `version`). En la misma cola que las demás.
// Tarda más cuanto más se lleva escaneado (aquí, 0,1 s en una casa de 120 m²): una vez por segundo, no más. NULL si aún no hay nada. esc_mesh_free.
EscMesh *esc_odo_malla(const EscOdometria *o);

typedef struct EscRehaceInforme EscRehaceInforme;
// La malla final: hace esc_odo_terminar (no hay que llamarla antes) y funde toda la profundidad con las poses ajustadas, sin lo que otras tomas no confirman. Bloqueante, fuera
// del hilo principal; mientras, no llamar a nada más con `o`. `voxel`: m; 0 = 7 mm; sube solo si no cabe
// (como mínimo, 5 mm para 25 m² y 1 cm para 100). Después ya no se puede seguir la captura: esc_odo_free. Sale en gris (esc_mesh_free): para el color, esc_textura_exportar con las fotos y las poses de
// esc_odo_poses. 0 = bien, 1 = cancelado, -1 = no se ha podido (`error`).
// En `informe` (puede ser NULL) solo van fotos, fotogramas, casa_despues, dobles_despues y movidas; `escala` es 1: sin ARKit el tamaño lo pone el LiDAR, con su error.
int32_t esc_odo_funde(EscOdometria *o, float voxel, uint8_t objeto, EscTexturaProgreso progreso, void *usuario, EscMesh **malla,
                      EscRehaceInforme *informe, char *error, size_t cabe);

// ───────────── Rehacer un escaneo hecho con ARKit ─────────────

struct EscRehaceInforme {
    uint32_t fotos, fotogramas;           // fotos clave usadas, y mapas del LiDAR fundidos (contando los suyos)
    float escala;                         // por cuánto se ha multiplicado la profundidad: el LiDAR suele medir de más, de 0 a 5 % según la escena.
                                          // 1 si no está claro, y en una habitación (más de 2,5 m de diagonal) si sale a menos de un 2 % de 1. Incluye el desfase fijo que se midiera aparte: no aplicar los dos
    float casa_antes, casa_despues;       // m: distancia típica entre lo que miden unas fotos y otras del mismo sitio
    float dobles_antes, dobles_despues;   // parte de la superficie con otra capa a menos de 15 cm (paredes dobles), con los mismos datos
    float movidas_mm, movida_mas_mm;      // corrección de las cámaras: media y la mayor
    float giro_grados, giro_mas_grados;
};

// Corrige las poses de ARKit y la escala del LiDAR, y vuelve a fundir. Unos segundos. Bloqueante: fuera del hilo principal.
//   carpeta   la del escaneo. Con datos-1.escrec… se rehace con todos los fotogramas grabados; sin ellos, solo con las fotos clave de dataset/ que tengan su
//             dataset/lidar/<foto>.lidar (menos cobertura). Hacen falta 4 fotos
//   voxel     m; 0 = 5 mm.   objeto   1 = objeto, 0 = habitación (como en el escaneo)
//   malla     la nueva, en el marco del escaneo y con el color de las fotos por vértice (esc_mesh_free)
// 0 = mejor: usar `malla`; dataset/sparse/0/images.txt queda corregido y el de ARKit, en images_arkit.txt; carpeta/tsdf_rehecho.bin es el volumen nuevo (formato de
// tsdf.bin), para «Añadir más datos»: lo que se añada debe multiplicar su profundidad por `escala`. 1 = cancelado. 2 = no mejora: no se toca nada y `malla` es
// NULL. -1 = no se ha podido (`error`), sin tocar nada. `informe`, también con 2.
int32_t esc_rehace(const char *carpeta, float voxel, uint8_t objeto, EscTexturaProgreso progreso, void *usuario, EscMesh **malla,
                   EscRehaceInforme *informe, char *error, size_t cabe);

#ifdef __cplusplus
}
#endif
#endif
