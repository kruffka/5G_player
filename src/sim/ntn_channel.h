// ntn_channel.h
#ifndef NTN_CHANNEL_H
#define NTN_CHANNEL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    double carrier_freq_hz;
    double sample_rate_hz;
    double distance_m;
    double velocity_ms;
    double tx_power_scale;
} ntn_params_t;

typedef struct {
    ntn_params_t p;
    bool active;
    
    // Флаги для раздельного управления эффектами
    bool enable_delay;
    bool enable_doppler;
    bool enable_path_loss;
    
    // Кольцевой буфер для задержки
    int16_t *ring;
    size_t   ring_len;
    size_t   ring_pos;
    
    // Текущая геометрия
    double cur_distance_m;
    double ref_distance_m;
    double delay_samples;
    double doppler_hz;
    double amp_scale;
    
    // Фаза для непрерывного доплера
    double phase_acc;
    uint32_t renorm_cnt;
    int ta_samples;
    bool apply_ta;
} ntn_link_t;

typedef struct {
    bool       is_active;
    ntn_link_t ul;   // UE -> gNB
    ntn_link_t dl;   // gNB -> UE
} nr_channel_t;

int  ntn_link_init(ntn_link_t *l, const ntn_params_t *p);
void ntn_link_free(ntn_link_t *l);
void ntn_link_apply(ntn_link_t *l, int32_t *dst, const int32_t *in, uint32_t nsamp);

#endif // NTN_CHANNEL_H