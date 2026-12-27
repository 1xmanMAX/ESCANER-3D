// Editar y limpiar el resultado, solo con la malla y el .esc3d: ni fotos ni volumen. Código en core/src/limpieza.rs.
//
// Todo trabaja con marcas: un byte por triángulo de la malla, 1 = quitar. Se enseñan en naranja, el usuario las cambia, esc_mesh_quita hace la malla nueva y
// esc_modelo_recorta la pasa al modelo con fotos. Bloqueantes: fuera del hilo principal, salvo donde se dice otra cosa. Las mallas nuevas, con esc_mesh_free.
#ifndef ESC_LIMPIEZA_H
#define ESC_LIMPIEZA_H

#include <stddef.h>
#include <stdint.h>
#include "escaner_core.h"

#ifdef __cplusplus
extern "C" {
#endif

// Deja del modelo `esc3d` solo lo que sigue en `queda` (la malla editada, en el mismo marco): lo que está a menos de `margen` metros y mira hacia el mismo lado.
// Conserva triángulos, UV y fotos; si sobra mucha imagen, la recoloca en una más pequeña. `salida` puede ser el mismo archivo: no se toca hasta el final.
//   margen     0 = 1 cm. Si `queda` se ha limpiado o aplanado, se ha movido: que sea mayor que lo que se movió.
//   quitados   triángulos quitados (puede ser NULL).
// 0 = bien, -1 = no se ha podido, y `error` dice por qué (puede ser NULL).
int32_t esc_modelo_recorta(const char *esc3d, const EscMesh *queda, float margen, const char *salida, uint32_t *quitados, char *error, size_t cabe);

// Mueve el modelo con fotos como se movió la malla: después de esc_mesh_limpia, con la de antes y la de ahora (los mismos vértices y triángulos, en el mismo
// orden). `salida` puede ser el mismo archivo. 0 = bien, -1 = no se ha podido (`error` dice por qué) y el archivo sigue como estaba.
int32_t esc_modelo_mueve(const char *esc3d, const EscMesh *antes, const EscMesh *ahora, const char *salida, char *error, size_t cabe);

// Cambia el tamaño del modelo con fotos, para darle el de verdad cuando se sabe una distancia. `salida` puede ser el mismo archivo. 0 = bien, -1 = no se ha podido.
int32_t esc_modelo_escala(const char *esc3d, float escala, const char *salida, char *error, size_t cabe);

// Malla sin los triángulos marcados. NULL si no queda ninguno.
EscMesh *esc_mesh_quita(const EscMesh *m, const uint8_t *marcas);

// Lo que parece sobrar, por trozos, de más a menos seguro. No quita nada: es para proponerlo.
enum {
    ESC_SOBRA_MOTA = 1,   // muy pequeño y suelto. Todas juntas, como mucho en dos trozos: las claras y las dudosas
    ESC_SOBRA_SUELTO = 2, // suelto, pero dentro de lo escaneado: puede ser un mueble mal unido
    ESC_SOBRA_LEJOS = 3,  // fuera de lo escaneado: lo que se vio por una puerta o una ventana, suelto o unido solo por un cuello
    ESC_SOBRA_HILACHA = 4, // lengua o pellejo delgado que cuelga de algo. Siempre con `seguro` < 0,25, sin marcar: un asa o un cable a medio escanear son iguales. Van al
                          // final, 40 como mucho, y solo con menos de 400.000 triángulos. En un escaneo de objeto aciertan poco: mejor no enseñarlas
};
typedef struct {
    uint32_t motivo;      // ESC_SOBRA_…
    float seguro;         // 0 a 1. Desde 0,5 conviene proponerlo ya marcado
    float area;           // m²
    float distancia;      // metros hasta lo más cercano del conjunto principal
    float lejos;          // metros hasta el centro del conjunto principal
    float centro[3], minimo[3], maximo[3];
    uint32_t triangulos;
} EscSobra;
// `trozo`: un número por triángulo: 0 = se queda; n = salida[n − 1]. `salida` tiene sitio para `cabe`. Devuelve cuántos hay (como mucho `cabe`), o -1.
//   foco     un punto cerca de donde se escaneaba (la posición media de la cámara), para no confundir lo importante con lo demás. NULL = se deduce.
int32_t esc_mesh_sobrantes(const EscMesh *m, const float *foco, uint32_t *trozo, EscSobra *salida, uint32_t cabe);

// Marca lo que se borraría al tocar `punto` (sobre la malla): el trozo de alrededor, hasta donde se estrecha o cambia de superficie.
//   tamano   cuánto puede crecer: 0 = un palmo, 0,4 = para empezar, 1 = todo lo que está unido. Para que un deslizador lo amplíe sin volver a tocar.
//   suma     1 = añade a lo que ya hay en `marcas`; 0 = empieza de cero.
// Devuelve los triángulos marcados, o -1 si no hay malla a menos de 5 cm.
int32_t esc_mesh_trozo(const EscMesh *m, const float punto[3], float tamano, uint8_t suma, uint8_t *marcas);

// Marca lo rodeado con el dedo.
//   viewproj     proyección × vista, 4×4 por columnas, como simd y SceneKit.
//   poligono     x, y de cada punto en la pantalla, de 0 a 1 y con (0, 0) arriba a la izquierda. Se cierra solo.
//   solo_visible 1 = no atraviesa: lo tapado se queda.
// Devuelve los triángulos marcados, o -1.
int32_t esc_mesh_lazo(const EscMesh *m, const float viewproj[16], const float *poligono, uint32_t puntos, uint8_t solo_visible, uint8_t suma, uint8_t *marcas);

// Agujeros del escaneo que se pueden cerrar siguiendo la superficie. No cambia nada: es para proponerlo, como los sobrantes. No propone lo que parece un hueco de
// verdad: un asa, el espacio entre dos patas, una puerta.
//   lado     hasta qué tamaño, de punta a punta (m). 0 = 10 cm.
//   parches  si no es NULL, una malla con todos los parches, para enseñarlos en naranja (esc_mesh_free; NULL si no hay ninguno), y
//   de       si no es NULL, un número por triángulo de esa malla: n = salida[n − 1]. Se libera con esc_huecos_free.
typedef struct {
    float seguro;     // 0 a 1. Desde 0,5 conviene proponerlo ya marcado
    float lado;       // de punta a punta (m)
    float area;       // m²
    float centro[3], normal[3];
} EscHueco;
// Devuelve cuántos hay (como mucho `cabe`, del más al menos seguro), o -1. Siempre salen los mismos y en el mismo orden para la misma malla y `lado`.
int32_t esc_mesh_huecos(const EscMesh *m, float lado, EscHueco *salida, uint32_t cabe, EscMesh **parches, uint32_t **de);
void esc_huecos_free(uint32_t *de);

// Malla nueva con los agujeros elegidos cerrados. `cuales`: un byte por agujero de esc_mesh_huecos con el mismo `lado`, 1 = cerrar. Los vértices y triángulos de
// antes van primero y no cambian: para deshacer, quedarse con la de antes. NULL si no hay nada que cerrar.
EscMesh *esc_mesh_cierra(const EscMesh *m, float lado, const uint8_t *cuales, uint32_t cuantos);

// Añade al modelo con fotos los parches que `ahora` tiene de más respecto a `antes` (la de esc_mesh_cierra), con el color de la imagen en su orilla.
// `salida` puede ser el mismo archivo. 0 = bien, -1 = no se ha podido (`error` dice por qué) y el archivo sigue como estaba.
int32_t esc_modelo_cierra(const char *esc3d, const EscMesh *antes, const EscMesh *ahora, const char *salida, char *error, size_t cabe);

// El borde del escaneo, sin flecos ni dientes de sierra, antes de aplanar y aligerar. `voxel`: con el que se fundió (m); 0 = 1 cm. NULL si no hay borde: vale la de antes.
// Es esc_mesh_flecos con 2 vóxeles, esc_mesh_quita y esc_mesh_contorno con 0,8 vóxeles.
EscMesh *esc_mesh_repasa_borde(const EscMesh *m, float voxel);
// Marca (1) los triángulos de las lenguas más estrechas que `ancho` (m; 0 = 2 cm), cortas y llanas, que salen de algo ancho. No marca lo largo, lo redondo ni lo que mira a
// otra parte que lo que lo sujeta: cables, patas, asas. `marcas`: un byte por triángulo. Devuelve cuántos, o -1. Para el modelo con fotos: esc_modelo_recorta con margen 0,003.
int64_t esc_mesh_flecos(const EscMesh *m, float ancho, uint8_t *marcas);
// Alisa el borde moviendo cada vértice como mucho `tope` (m; 0 = 8 mm); las esquinas de verdad se quedan. Mismos vértices y triángulos en el mismo orden: para el modelo con
// fotos, esc_modelo_mueve. NULL si no hay borde.
EscMesh *esc_mesh_contorno(const EscMesh *m, float tope);

// Quita ruido sin redondear cantos. Mismos vértices y triángulos, movidos; el color no cambia.
//   fuerza   0 a 1; 0,5 = lo recomendado.
typedef struct {
    float ruido;     // el que tenía, medido (m)
    float movido;    // lo que se ha movido, mediana (m)
    float maximo;    // y como mucho
} EscLimpiaInforme;
// NULL si no hay nada que limpiar o si saldría peor: entonces, seguir con la de antes. `informe` puede ser NULL y se rellena siempre.
EscMesh *esc_mesh_limpia(const EscMesh *m, float fuerza, EscLimpiaInforme *informe);

#ifdef __cplusplus
}
#endif
#endif
