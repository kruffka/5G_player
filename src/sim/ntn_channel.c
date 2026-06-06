// ntn_channel.c
#include "ntn_channel.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

#define C_LIGHT 299792458.0
#define TWO_PI  6.283185307179586

static inline int16_t sat16(long v) {
    if (v >  32767) return  32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static void recompute_geometry(ntn_link_t *l) {
    if (l->enable_doppler) {
        l->doppler_hz = -(l->p.velocity_ms / C_LIGHT) * l->p.carrier_freq_hz;
    } else {
        l->doppler_hz = 0.0;
    }
    
    if (l->enable_delay) {
        l->delay_samples = (l->cur_distance_m / C_LIGHT) * l->p.sample_rate_hz;
    } else {
        l->delay_samples = 0.0;
    }

    double maxd = (double)(l->ring_len - 2);
    if (l->delay_samples > maxd) l->delay_samples = maxd;
    if (l->delay_samples < 0)    l->delay_samples = 0;

    if (l->enable_path_loss) {
        if (l->cur_distance_m < 1.0) {
            l->amp_scale = l->p.tx_power_scale;
        } else {
            l->amp_scale = l->p.tx_power_scale * (l->ref_distance_m / l->cur_distance_m);
        }
    } else {
        l->amp_scale = 1.0;
    }
}

int ntn_link_init(ntn_link_t *l, const ntn_params_t *p) {
    memset(l, 0, sizeof(*l));
    l->p = *p;
    l->active = true;
    
    l->enable_delay = false;
    l->enable_doppler = false;
    l->enable_path_loss = false;
    
    l->cur_distance_m = p->distance_m;
    l->ref_distance_m = (p->distance_m > 0) ? p->distance_m : 1.0;

    double delay = (p->distance_m / C_LIGHT) * p->sample_rate_hz;
    size_t margin = (size_t)(p->sample_rate_hz * 1e-3) + 16;
    l->ring_len = (size_t)ceil(delay) + margin + 2;

    l->ring = calloc(l->ring_len * 2, sizeof(int16_t));
    if (!l->ring) return -1;

    l->ring_pos = 0;
    l->phase_acc = 0.0;
    recompute_geometry(l);
    
    printf("=== NTN Link Init ===\n");
    printf("Carrier freq:     %.2f MHz\n", p->carrier_freq_hz / 1e6);
    printf("Sample rate:      %.2f MHz\n", p->sample_rate_hz / 1e6);
    printf("Target distance:  %.2f km\n", p->distance_m / 1000.0);
    printf("Velocity:         %.2f m/s\n", p->velocity_ms);
    printf("TX power scale:   %.4f\n", p->tx_power_scale);
    printf("Flags: delay=%d doppler=%d path_loss=%d\n", 
           l->enable_delay, l->enable_doppler, l->enable_path_loss);
    printf("Ring buffer:      len=%zu samples (%.2f ms)\n", 
           l->ring_len, (double)l->ring_len / p->sample_rate_hz * 1000.0);
    printf("Init delay:       %.1f samples (%.2f ms)\n", 
           l->delay_samples, l->delay_samples / p->sample_rate_hz * 1000.0);
    printf("Init doppler:     %.1f Hz\n", l->doppler_hz);
    printf("Init amp_scale:   %.6f (%.2f dB)\n", 
           l->amp_scale, 20*log10(fmax(l->amp_scale, 1e-10)));
    printf("=====================\n\n");
    
    return 0;
}

void ntn_link_free(ntn_link_t *l) {
    if (l && l->ring) { 
        free(l->ring); 
        l->ring = NULL; 
    }
}

void ntn_link_apply(ntn_link_t *l, int32_t *dst, const int32_t *in, uint32_t nsamp) {
    if (!l->active) return;

    const int16_t *in16  = (const int16_t *)in;
    int16_t       *dst16 = (int16_t *)dst;

    const int    Di = (int)floor(l->delay_samples);
    const double mu = l->delay_samples - Di;

    double dphi = 0.0, cr = 1.0, sr = 0.0;
    double pr = 1.0, pi = 0.0;
    
    if (l->enable_doppler) {
        dphi = TWO_PI * l->doppler_hz / l->p.sample_rate_hz;
        cr = cos(dphi);
        sr = sin(dphi);
        pr = cos(l->phase_acc);
        pi = sin(l->phase_acc);
    }

    for (uint32_t n = 0; n < nsamp; n++) {
        double re, im;
        
        if (l->enable_delay) {
            // СНАЧАЛА ЗАПИСЫВАЕМ новый отсчёт в кольцевой буфер
            size_t w = l->ring_pos;
            l->ring[2*w]   = in16[2*n];
            l->ring[2*w+1] = in16[2*n+1];
            
            // ПОТОМ ЧИТАЕМ задержанный отсчёт (используем w, так как ring_pos ещё не обновлён)
            long i0 = (long)w - Di;
            long i1 = i0 - 1;
            i0 = ((i0 % (long)l->ring_len) + l->ring_len) % l->ring_len;
            i1 = ((i1 % (long)l->ring_len) + l->ring_len) % l->ring_len;

            re = l->ring[2*i0]*(1.0-mu) + l->ring[2*i1]*mu;
            im = l->ring[2*i0+1]*(1.0-mu) + l->ring[2*i1+1]*mu;
            
            // Обновляем ring_pos после чтения
            l->ring_pos = (w + 1) % l->ring_len;
        } else {
            re = in16[2*n];
            im = in16[2*n+1];
        }

        if (l->enable_doppler) {
            double rr = (re*pr - im*pi) * l->amp_scale;
            double ii = (re*pi + im*pr) * l->amp_scale;
            re = rr;
            im = ii;
            
            double npr = pr*cr - pi*sr;
            double npi = pr*sr + pi*cr;
            pr = npr; pi = npi;
            
            if ((++l->renorm_cnt & 1023) == 0) {
                double inv = 1.0 / sqrt(pr*pr + pi*pi);
                pr *= inv; pi *= inv;
            }
        } else {
            re *= l->amp_scale;
            im *= l->amp_scale;
        }

        dst16[2*n]   = sat16((long)dst16[2*n]   + lround(re));
        dst16[2*n+1] = sat16((long)dst16[2*n+1] + lround(im));
    }

    if (l->enable_doppler) {
        l->phase_acc = atan2(pi, pr);
    }

    double slot_dt = (double)nsamp / l->p.sample_rate_hz;
    l->cur_distance_m += l->p.velocity_ms * slot_dt;
    recompute_geometry(l);

#if 0
        // Вывод статистики слота
    static uint64_t slot_counter = 0;
    if (slot_counter < 10 || slot_counter % 100 == 0) {
        printf("=== Slot %lu (nsamp=%u) ===\n", slot_counter, nsamp);
        printf("Distance:   %.2f km\n", l->cur_distance_m / 1000.0);
        printf("Delay:      %.1f samples (%.3f ms)\n", 
               l->delay_samples, l->delay_samples / l->p.sample_rate_hz * 1000.0);
        printf("Doppler:    %.1f Hz\n", l->doppler_hz);
        printf("Amp scale:  %.6f (%.2f dB)\n", 
               l->amp_scale, 20*log10(fmax(l->amp_scale, 1e-10)));
        printf("Phase acc:  %.4f rad\n", l->phase_acc);
        printf("Flags:      delay=%d doppler=%d path_loss=%d\n", 
               l->enable_delay, l->enable_doppler, l->enable_path_loss);
        printf("Ring pos:   %zu/%zu\n", l->ring_pos, l->ring_len);
        printf("========================\n\n");
    }
    slot_counter++;
#endif
}