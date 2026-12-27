// Fotogrametría densa en la GPU (core/src/densa): malla a la resolución de las fotos, con LiDAR o sin él. Con el escaneo terminado.
// Solo si el núcleo se compila con la función `densa` de Cargo.
#ifndef ESCANER_DENSA_H
#define ESCANER_DENSA_H
#include "escaner_core.h"
#include "textura.h"
#ifdef __cplusplus
extern "C" {
#endif

// Bloqueante: fuera del hilo principal; `progreso` llega en el mismo hilo que llama (NULL = sin avisos; devolver 0 cancela). La app tiene que
// estar en primer plano: iOS niega la GPU en segundo plano.
//   dataset  carpeta con images/ y sparse/0/, con las poses de ARKit o ya alineadas: aquí se corrigen
//            otra vez con las propias fotos. Las corregidas quedan en sparse/0/images_densa.txt (como images.txt, solo las fotos usadas; no existe
//            si no se han corregido): son las que cuadran con la malla nueva. images.txt no se toca. Se usan de 4 a 60 fotos del tamaño que más
//            se repite; si hay más, repartidas.
//            Si hay profundidad/NNNNN.bin (por número de foto: ancho y alto u32, y f32 en metros; 0 = nada), acota la búsqueda y rellena donde las
//            fotos no dicen nada y las guías de las vecinas coinciden. Sirve la de una red multivista. Si falta la de alguna foto, falla.
//   guia     malla del LiDAR por donde empezar, y que tapa lo que las fotos no miden. NULL = solo fotos (quedan huecos).
//   caja     6 números: mínimo y máximo (m, en el mundo) de lo que interesa. Mucho más rápido. NULL = todo.
//   lado     lado mayor al que se miden las fotos; 0 = 2016.
//   voxel    detalle de la malla en metros; 0 = según la caja: 1 mm hasta 60 cm de diagonal, 2 mm desde 1,2 m o sin caja.
//   salida   malla nueva, en gris (esc_mesh_free). El color, después, con textura.h.
// 0 = bien, 1 = cancelado, -1 = no se ha podido (`error` dice por qué; puede ser NULL).
int32_t esc_densa(const char *dataset, const EscMesh *guia, const float *caja, uint32_t lado, float voxel, EscTexturaProgreso progreso, void *usuario,
                  EscMesh **salida, char *error, size_t cabe);

// 1 = `ahora` puede sustituir a `antes`; 0 = no: tiene paredes dobles, más ruido o le falta superficie. `medidas` (puede ser NULL) recibe 4 números: parte de la
// superficie con capa doble y rugosidad (m) de antes, y las de ahora. Siempre está, también sin la función `densa`.
uint8_t esc_mesh_vale(const EscMesh *antes, const EscMesh *ahora, float *medidas);
// Copia de `nueva` con los colores de `vieja` (lo más cercano, a menos de 12 cm). `cubierto` (puede ser NULL): parte de `vieja` que `nueva` también tiene, de 0 a 1.
// NULL si alguna está vacía. Se libera con esc_mesh_free.
EscMesh *esc_mesh_releva(const EscMesh *vieja, const EscMesh *nueva, float *cubierto);

#ifdef __cplusplus
}
#endif
#endif
