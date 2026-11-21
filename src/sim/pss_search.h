#ifndef NR_PSS_SEARCH_H
#define NR_PSS_SEARCH_H

#include <stddef.h>
#include <stdint.h>

/* Многочастотный поиск PSS (Doppler/NTN). IQ — interleaved int16 (I,Q).
 * ref — опорный PSS в базовой полосе (interleaved int16, ref_len сэмплов).
 * fs — частота дискретизации, Гц.
 * Возврат 0 = ok. */

typedef struct {
    double fd_hz;   /* оценённое частотное смещение */
    int    off_idx; /* индекс сработавшего коррелятора */
    int    pos;     /* позиция пика, сэмплов */
    double peak;    /* пик (нормированная мощность) */
} pss_search_result_t;

/* Coarse: n_off корреляторов, шаг step_hz, центр 0 (±(n_off-1)/2*step). */
int pss_search_coarse(const int16_t *iq, size_t n,
                      const int16_t *ref, size_t ref_len,
                      double fs, int n_off, double step_hz,
                      pss_search_result_t *out);

/* Fine: n_off2 корреляторов шагом step2_hz вокруг center_hz. */
int pss_search_fine(const int16_t *iq, size_t n,
                    const int16_t *ref, size_t ref_len,
                    double fs, double center_hz, int n_off2, double step2_hz,
                    pss_search_result_t *out);

#endif /* NR_PSS_SEARCH_H */
