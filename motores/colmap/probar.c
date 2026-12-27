// probar_colmap <dataset> [metodo=0] [focal=0] [lado=0] [hilos=0]: el puente, desde C, como lo llama Swift. Con ESC_CANCELA=0.5 se cancela al llegar ahí.
#include "esc_colmap.h"
#include <stdio.h>
#include <stdlib.h>

static float tope = 2, ultimo = -1;
static uint8_t avisa(float v, void *u) { (void)u; if (v < ultimo) { puts("EL AVANCE RETROCEDE"); exit(3); } ultimo = v; return v < tope; }

int main(int n, char **a) {
    EscColmapInforme i; char e[512] = "";
    if (n < 2) return 2;
    if (getenv("ESC_CANCELA")) tope = (float)atof(getenv("ESC_CANCELA"));
    int r = esc_colmap_coloca(a[1], n > 2 ? atoi(a[2]) : 0, n > 3 ? (float)atof(a[3]) : 0, n > 4 ? (uint32_t)atoi(a[4]) : 0, n > 5 ? (uint32_t)atoi(a[5]) : 0, avisa, NULL, &i, e, sizeof e);
    if (r) { printf("COLMAP %s: %d %s\n", esc_colmap_version(), r, e); return r < 0 ? 1 : 0; }
    printf("COLMAP %s: %u de %u fotos, %u puntos, %.3f px, focal %.1f%s; puntos %.1f s, parejas %.1f s, colocar %.1f s; %u rasgos, %u parejas, %u buenas\n", esc_colmap_version(), i.puestas, i.fotos, i.puntos, i.error, i.focal, i.focal_supuesta ? " (supuesta)" : "", i.s_puntos, i.s_parejas, i.s_colocar, i.rasgos, i.parejas, i.buenas);
    return 0;
}
