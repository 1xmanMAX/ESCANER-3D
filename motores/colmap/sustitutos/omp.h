// iOS no trae OpenMP. COLMAP ya reparte las parejas entre hilos propios; dentro de cada una, RANSAC va en uno solo.
#pragma once
static inline int omp_get_thread_num(void) { return 0; }
static inline int omp_get_max_threads(void) { return 1; }
static inline void omp_set_num_threads(int) {}
