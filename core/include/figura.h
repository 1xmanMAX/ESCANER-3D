// La figura de una «foto 3D»: quitarle suelo y muebles con las máscaras, y quedarse con una sola postura. Código en core/src/figura.rs.
#ifndef ESC_FIGURA_H
#define ESC_FIGURA_H

#include <stddef.h>
#include <stdint.h>
#include "escaner_core.h"
#include "textura.h"

#ifdef __cplusplus
extern "C" {
#endif

// Malla nueva solo con la figura (esc_mesh_free). Usa `dataset`/sparse/0 y `dataset`/masks/<foto>.png (blanco = figura); las que falten no votan.
//   holgura  metros que puede salirse de la silueta: lo que se mueve la persona y lo que la máscara recorta de más. 0 = 12 mm.
//   pies     metros de suelo que se dejan alrededor de los pies, con el borde redondo. 0 = nada; negativo = 12 cm.
// NULL si hay menos de 3 máscaras que sirvan o no queda casi nada: entonces, seguir con el corte por distancia.
EscMesh *esc_figura_recorta(const char *dataset, const EscMesh *malla, float holgura, float pies);

// Mejora la figura con fotogrametría (densa). Devuelve la malla del escaneo entera, con la figura ya mejorada y en color: se le pasa a esc_foto3d en lugar
// de la de antes. Solo si el núcleo se compila con la función `densa` de Cargo.
//   modo  0 = entera, para un objeto quieto: la figura del LiDAR se cambia por la de las fotos.
//         1 = solo lo que falta, para una persona: lo que vio el LiDAR no se toca, y brazos, piernas o huecos que no vio se ponen cosidos a ello.
// De 6 a 60 fotos del mismo tamaño y `dataset`/masks. Bloqueante, fuera del hilo principal y con la app en primer plano (usa la GPU); `progreso` llega en el
// hilo que llama (NULL = sin avisos; devolver 0 cancela). 0 = bien, 1 = cancelado, -1 = no se ha podido o no mejora (menos silueta que antes, dos capas,
// nada que añadir), y `error` dice por qué: seguir con la de antes.
int32_t esc_figura_afina(const char *dataset, const EscMesh *malla, int32_t modo, EscTexturaProgreso progreso, void *usuario, EscMesh **salida, char *error, size_t cabe);

// Las tomas del arco, guardadas para fundirlas al terminar dando más peso a las cercanas a un momento. Cada una ocupa unos 1,1 MB (256×192 con color).
typedef struct EscTomas EscTomas;
EscTomas *esc_tomas_new(void);
void esc_tomas_free(EscTomas *t);
// Copia la toma, igual que esc_scanner_integrate. `segundo`: cuándo se hizo. Devuelve cuántas hay, o -1.
int32_t esc_tomas_add(EscTomas *t, const EscDepthFrame *f, double segundo);
//   centro  segundo de la postura que se quiere: el de la foto central.     sigma  segundos a los que cae el peso; 0 = 1.
//   fondo   peso (0–1) de las tomas lejanas, para lo que solo se vio en ellas; negativo = 0,05.
//   voxel, banda  metros; 0 = 6 mm y 30 mm.
// Bloqueante. NULL si no hay nada.
EscMesh *esc_tomas_funde(const EscTomas *t, double centro, double sigma, float fondo, float voxel, float banda);

#ifdef __cplusplus
}
#endif
#endif
