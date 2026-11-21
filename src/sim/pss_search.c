#include "pss_search.h"

#include <math.h>
#include <stdlib.h>

/* Скалярный коррелятор для одного частотного сдвига f_hz:
 *   corr(m) = | sum_i rx[m+i] * conj(ref[i] * exp(-j2*pi*f*i/fs)) |^2
 * Пик ищется по всем позициям m. Возврат: 0/ -1. */
static int corr_one_offset(const int16_t *iq, size_t n,
                           const int16_t *ref, size_t ref_len,
                           double fs, double f_hz,
                           int *best_pos, double *best_pow)
{
    if (!iq || !ref || ref_len == 0 || n < ref_len || fs <= 0.0)
        return -1;

    /* Фазовый «рамп» опорного сигнала для данного сдвига. */
    double *ramp_re = malloc(ref_len * sizeof(double));
    double *ramp_im = malloc(ref_len * sizeof(double));
    if (!ramp_re || !ramp_im) { free(ramp_re); free(ramp_im); return -1; }
    const double two_pi = 6.28318530717958647692;
    for (size_t i = 0; i < ref_len; i++) {
        const double ph = -two_pi * f_hz * (double)i / fs;
        ramp_re[i] = cos(ph);
        ramp_im[i] = sin(ph);
    }

    /* ref_i * conj(ramp): (a+jb)(c-jd) */
    int bp = -1;
    double bpw = -1.0;
    for (size_t m = 0; m + ref_len <= n; m++) {
        double acc_re = 0.0, acc_im = 0.0;
        for (size_t i = 0; i < ref_len; i++) {
            const double r_re = (double)iq[2 * (m + i)];
            const double r_im = (double)iq[2 * (m + i) + 1];
            const double a = (double)ref[2 * i];
            const double b = (double)ref[2 * i + 1];
            /* ref * conj(ramp) = (a+jb)(c - j d) */
            const double c = ramp_re[i];
            const double d = ramp_im[i];
            const double refr_re = a * c + b * d;
            const double refr_im = b * c - a * d;
            /* rx * conj(refr) = (r_re + j r_im)(refr_re - j refr_im) */
            acc_re += r_re * refr_re + r_im * refr_im;
            acc_im += r_im * refr_re - r_re * refr_im;
        }
        const double pw = acc_re * acc_re + acc_im * acc_im;
        if (pw > bpw) { bpw = pw; bp = (int)m; }
    }

    free(ramp_re);
    free(ramp_im);
    if (bp < 0)
        return -1;
    *best_pos = bp;
    *best_pow = bpw;
    return 0;
}

int pss_search_coarse(const int16_t *iq, size_t n,
                      const int16_t *ref, size_t ref_len,
                      double fs, int n_off, double step_hz,
                      pss_search_result_t *out)
{
    if (!out || n_off <= 0 || step_hz <= 0.0)
        return -1;
    const double center = (double)(n_off - 1) / 2.0;
    int bp = -1;
    double bpw = -1.0, bf = 0.0;
    int bidx = 0;
    for (int k = 0; k < n_off; k++) {
        const double f = ((double)k - center) * step_hz;
        int pos = 0;
        double pw = 0.0;
        if (corr_one_offset(iq, n, ref, ref_len, fs, f, &pos, &pw) != 0)
            return -1;
        if (pw > bpw) { bpw = pw; bp = pos; bf = f; bidx = k; }
    }
    out->fd_hz = bf;
    out->off_idx = bidx;
    out->pos = bp;
    out->peak = bpw;
    return 0;
}

int pss_search_fine(const int16_t *iq, size_t n,
                    const int16_t *ref, size_t ref_len,
                    double fs, double center_hz, int n_off2, double step2_hz,
                    pss_search_result_t *out)
{
    if (!out || n_off2 <= 0 || step2_hz <= 0.0)
        return -1;
    const double center = (double)(n_off2 - 1) / 2.0;
    int bp = -1;
    double bpw = -1.0, bf = 0.0;
    int bidx = 0;
    for (int k = 0; k < n_off2; k++) {
        const double f = center_hz + ((double)k - center) * step2_hz;
        int pos = 0;
        double pw = 0.0;
        if (corr_one_offset(iq, n, ref, ref_len, fs, f, &pos, &pw) != 0)
            return -1;
        if (pw > bpw) { bpw = pw; bp = pos; bf = f; bidx = k; }
    }
    out->fd_hz = bf;
    out->off_idx = bidx;
    out->pos = bp;
    out->peak = bpw;
    return 0;
}
