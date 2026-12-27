// Foto 3D por capas: la foto central tal cual, recortada en figura (con transparencia) y fondo (completado por detrás con las demás fotos), cada una sobre
// su relieve. Código en core/src/foto_capas.rs.
#ifndef ESC_FOTO_CAPAS_H
#define ESC_FOTO_CAPAS_H

#include <stddef.h>
#include <stdint.h>
#include "escaner_core.h"
#include "textura.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int32_t central;  // número de foto (orden de images.txt) que manda; -1 = la más centrada de las que tienen máscara
    uint32_t lado;    // píxeles del lado mayor de la foto central en las capas; 0 = 2048 (nunca más que la foto)
    float margen;     // lo que se añade alrededor de la foto con las demás, en partes de su lado; negativo = 0,15
    float relieve_fondo; // cuánto relieve propio conserva el fondo: 0 = un mural liso, 1 = el medido (se rompe junto a los muebles); negativo = 0
    uint32_t partes;     // 1 = objetos: si en la figura hay cosas con aire entre ellas (dos sillas), cada una en su capa. 0 = persona: una sola capa
} EscCapasAjustes;

// Crea en `salida`: capas.json, capas.bin (relieves) y las imágenes de cada capa. Bloqueante, fuera del hilo principal; `progreso` llega
// en el hilo que llama (NULL = sin avisos; devolver 0 cancela). 0 = bien, 1 = cancelado, -1 = no se ha podido, y `error` dice por qué.
//   dataset  images/, sparse/0/, masks/<foto>.png (blanco = figura; gris = borde suave) y, si las hay, profundidad/NNNNN.bin por número de foto (u32 ancho,
//            u32 alto, f32 metros; 0 = nada), del tamaño que sea y con el encuadre de su foto. Las fotos pueden ser de cámaras distintas.
//   malla    la del escaneo, para lo que tapa la figura. NULL = solo con las profundidades.
int32_t esc_foto_capas(const char *dataset, const EscMesh *malla, const EscCapasAjustes *ajustes, const char *salida, EscTexturaProgreso progreso, void *usuario,
                       char *error, size_t cabe);

// Junta esa carpeta en un solo archivo .foto3d, que se abre igual; después la carpeta se puede borrar. 0 = bien, -1 = no se ha podido.
int32_t esc_capas_empaqueta(const char *carpeta, const char *archivo, char *error, size_t cabe);

// Para pintarla. Abre la carpeta que escribió esc_foto_capas o un archivo .foto3d; NULL si no vale. Los punteros viven hasta esc_capas_free.
typedef struct EscCapas EscCapas;
EscCapas *esc_capas_abre(const char *ruta);
void esc_capas_free(EscCapas *c);

typedef struct {
    float ojo[3], derecha[3], arriba[3], delante[3]; // la cámara de la foto central, en metros, en los ejes del escaneo
    float sujeto[3];          // punto alrededor del que girar
    float campo[2];           // campo de la foto central (ancho y alto, radianes). Desde `ojo` y con este campo se ve la foto tal cual
    float giro;               // hasta dónde girar en cada sentido sin que se acabe el fondo (radianes, de 3 a 12 grados)
    float visto;              // parte de lo destapado que sale de otras fotos (0 a 1); lo demás está rellenado
    uint32_t capas;
} EscCapasInfo;
void esc_capas_info(const EscCapas *c, EscCapasInfo *salida);

// Las capas van de atrás a delante: pintarlas en ese orden, sin luces, por las dos caras y sin cortar por profundidad
// entre capas (dentro de cada una, sí, y sin que un píxel de alfa casi 0 tape lo que tiene detrás).
typedef struct {
    const uint8_t *imagen;    // JPEG con el color
    size_t imagen_bytes;
    const uint8_t *alfa;      // PNG de grises, del mismo tamaño que el color: la transparencia (sin premultiplicar). NULL = capa opaca
    size_t alfa_bytes;
    const float *posiciones;  // 3 por vértice, metros
    const float *uv;          // 2 por vértice; (0,0) = arriba a la izquierda
    const uint32_t *indices;  // 3 por triángulo
    uint32_t vertices, triangulos;
} EscCapa;
// 1 = bien; 0 = no hay tantas.
uint8_t esc_capas_capa(const EscCapas *c, uint32_t i, EscCapa *salida);

#ifdef __cplusplus
}
#endif
#endif
