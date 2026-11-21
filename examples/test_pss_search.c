// Синтетический тест PSS-поиска: сетка позиций и частот (±240 кГц).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "sim/pss_search.h"

#define FS       30720000.0
#define REF_LEN  127
#define N_SAMPS  2048
#define STEP_HZ  40000.0
#define N_OFF    13   /* ±240 кГц */
#define N_FINE   9
#define FINE_HZ  5000.0

static int run_case(double f_true, int p0)
{
    int16_t *ref = malloc(REF_LEN * 2 * sizeof(int16_t));
    int16_t *rx = calloc(N_SAMPS * 2, sizeof(int16_t));
    srand(42);
    for (int i = 0; i < REF_LEN; i++) {
        ref[2 * i] = (int16_t)((rand() % 2000) - 1000);
        ref[2 * i + 1] = (int16_t)((rand() % 2000) - 1000);
    }
    const double two_pi = 6.28318530717958647692;
    for (int i = 0; i < REF_LEN; i++) {
        const double ph = two_pi * f_true * (double)(p0 + i) / FS;
        const double c = cos(ph), s = sin(ph);
        const double re = ref[2 * i], im = ref[2 * i + 1];
        rx[2 * (p0 + i)] = (int16_t)(re * c - im * s);
        rx[2 * (p0 + i) + 1] = (int16_t)(re * s + im * c);
    }
    for (int i = 0; i < N_SAMPS; i++) {
        rx[2 * i] += (int16_t)((rand() % 200) - 100);
        rx[2 * i + 1] += (int16_t)((rand() % 200) - 100);
    }

    pss_search_result_t c, f;
    int ok = 0;
    if (pss_search_coarse(rx, N_SAMPS, ref, REF_LEN, FS, N_OFF, STEP_HZ, &c) == 0 &&
        pss_search_fine(rx, N_SAMPS, ref, REF_LEN, FS, c.fd_hz, N_FINE, FINE_HZ, &f) == 0) {
        ok = (fabs(f.fd_hz - f_true) <= FINE_HZ) && (abs(f.pos - p0) <= 1);
        if (!ok)
            printf("  FAIL f=%+8.0f p0=%4d -> fd=%+8.0f pos=%d\n",
                   f_true, p0, f.fd_hz, f.pos);
    } else {
        printf("  ERROR f=%+8.0f p0=%4d\n", f_true, p0);
    }
    free(ref);
    free(rx);
    return ok;
}

int main(void)
{
    const double freqs[] = {-240000.0, -120000.0, 0.0, 120000.0, 240000.0};
    const int poss[] = {0, 100, 300, 512, 800, 1200, 1800};
    const int nf = (int)(sizeof(freqs) / sizeof(freqs[0]));
    const int np = (int)(sizeof(poss) / sizeof(poss[0]));
    int pass = 0, total = 0;
    for (int i = 0; i < nf; i++)
        for (int j = 0; j < np; j++) {
            total++;
            pass += run_case(freqs[i], poss[j]);
        }
    printf("PSS grid (freq × pos): %d/%d ok\n", pass, total);
    return (pass == total) ? 0 : 1;
}
