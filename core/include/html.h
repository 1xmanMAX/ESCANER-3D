// Compartir en un solo .html que se abre en cualquier navegador, sin conexión (core/src/html.rs).
#ifndef ESC_HTML_H
#define ESC_HTML_H
#include "escaner_core.h"
#ifdef __cplusplus
extern "C" {
#endif
// entrada: un .esc3d, un .foto3d o la carpeta de un recorrido 360; NULL = la `malla`, con sus colores. titulo: el nombre que se verá. Bloqueante. 0, o -1 (`error`).
int32_t esc_html(const char *entrada, const EscMesh *malla, const char *titulo, const char *salida, char *error, size_t cabe);
// Lo contrario: saca de un .html compartido los archivos de un escaneo y los deja en `carpeta`. 0, o -1 (`error`).
int32_t esc_html_abre(const char *html, const char *carpeta, char *error, size_t cabe);
#ifdef __cplusplus
}
#endif
#endif
