// Compartir en un solo .html que se abre en cualquier navegador, sin conexión (core/src/html.rs).
#ifndef ESC_HTML_H
#define ESC_HTML_H
#include "escaner_core.h"
#ifdef __cplusplus
extern "C" {
#endif
// entrada: un .esc3d, un .foto3d, la carpeta de un recorrido 360 o el .ply de una escena de gaussianas; NULL = la `malla`, con sus colores. La escena necesita el
// recorrido de las cámaras: `camino.txt` a su lado (una copia de images.txt) o dataset/sparse/0/images.txt en su carpeta o en las dos de encima. titulo: el nombre que se verá. Bloqueante. 0, o -1 (`error`).
int32_t esc_html(const char *entrada, const EscMesh *malla, const char *titulo, const char *salida, char *error, size_t cabe);
// Lo contrario: saca de un .html compartido los archivos de un escaneo y los deja en `carpeta` (de una escena, splat.ply y camino.txt). 0, o -1 (`error`).
int32_t esc_html_abre(const char *html, const char *carpeta, char *error, size_t cabe);
#ifdef __cplusplus
}
#endif
#endif
