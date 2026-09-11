// ntn_channel.h
#ifndef NTN_CHANNEL_H
#define NTN_CHANNEL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double carrier_freq_hz;
    double sample_rate_hz;
    double distance_m;
    double velocity_ms;
    double tx_power_scale;
} ntn_params_t;

/* ==================== link-budget модель SINR/BLER (mac2mac) ===
 * Формула (FSPL + коррекция на угол места):
 *   FSPL_dB       = 20*log10(d_km*1000) + 20*log10(f_hz) - 147.55
 *   L_atm_dB(el)  = L_ZENITH_DB / sin(max(el_deg, MIN_ELEVATION_DEG))
 *   SINR_dB       = EIRP_dBm + G_RX_DB - FSPL_dB - L_atm_dB - L_POL_DB
 *                   - (N0_dBm + NF_DB) - I_DB
 * где N0_dBm = -174 + 10*log10(bw_hz) - тепловой шум приёмника.
 *
 * Сигмоида SINR->BLER (использует Шенноновскую границу для SINR_50,
 * см. tests/test_bler.c):
 *   x        = (SINR - SINR_50) * slope            (slope > 0)
 *   p_ok     = 1 / (1 + exp(-x))                   (вероятность успеха)
 *   BLER     = 1 - p_ok = exp(-x) / (1 + exp(-x))  (вероятность ошибки)
 *   BLER  ∈  [NR_CHANNEL_BLER_MIN, NR_CHANNEL_BLER_MAX].
 *
 * SINR_50(mcs) = 10*log10(2^SE - 1) + 2.5, где SE = Qm*R/1024 — спектральная
 * эффективность по 3GPP TS 38.214 Table 5.1.3.1-1.
 * slope(mcs)   = 1 + 0.15*Qm (крутизна "водопада" зависит от порядка модуляции).
 * ======================================================================== */

/* Атмосфера/поляризация/шум-фактор/интерференция - типовые значения Ka/Ku. */
#define NR_CHANNEL_L_ZENITH_DB          0.5
#define NR_CHANNEL_L_POL_DB             3.0
#define NR_CHANNEL_NF_DB                7.0
#define NR_CHANNEL_I_DB                2.0
#define NR_CHANNEL_MIN_ELEVATION_DEG   5.0

/* Сигмоида SINR->BLER: единые параметры (MCS-независимая fallback).
 * Эквивалентны MCS ≈ 4 (QPSK R~1/3, Qm=2, R=308/1024). */
#define NR_CHANNEL_SINR50_DB_DEFAULT    8.0   /* 10*log10(2^0.6015625 - 1) + 2.5 */
#define NR_CHANNEL_SLOPE_DB_DEFAULT     2.0

/* 3GPP TS 38.214 Table 5.1.3.1-1 (MCS 0..28, зарезервированные исключены).
 * Границы модуляции СОВПАДАЮТ с mcs_rate_table (см. ntn_channel.c):
 *   QPSK = 0..9, 16-QAM = 10..16, 64-QAM = 17..28.
 * Используется в NR_CHANNEL_SINR50_DB(mcs) / NR_CHANNEL_SLOPE_DB(mcs). */
#define NR_NUM_MCS 29

#define NR_CHANNEL_MCS_QM(mcs)         mcs_qm_table[(int)(mcs)]
#define NR_CHANNEL_MCS_RATE(mcs)       mcs_rate_table[(int)(mcs)]
/* Объявлены в ntn_channel.c, чтобы вычисления были constexpr-like через LUT. */
extern const int    mcs_qm_table[NR_NUM_MCS];      /* Qm: 2=QPSK, 4=16QAM, 6=64QAM */
extern const int    mcs_rate_table[NR_NUM_MCS];    /* target_code_rate × 1024 */

/* SINR_50 для заданного MCS: Шенноновский предел + 2.5 дБ реалистичный запас. */
static inline double NR_CHANNEL_SINR50_DB(int mcs) {
    if (mcs < 0) mcs = 0;
    if (mcs >= NR_NUM_MCS) mcs = NR_NUM_MCS - 1;
    double se = (double)mcs_qm_table[mcs] * (double)mcs_rate_table[mcs] / 1024.0;
    return 10.0 * log10(pow(2.0, se) - 1.0) + 2.5;
}

/* Крутизна водопада: зависит от Qm (низкомод. круче, высокомод. более полого). */
static inline double NR_CHANNEL_SLOPE_DB(int mcs) {
    if (mcs < 0) mcs = 0;
    if (mcs >= NR_NUM_MCS) mcs = NR_NUM_MCS - 1;
    return 1.0 + 0.15 * (double)mcs_qm_table[mcs];
}

#define NR_CHANNEL_BLER_MIN  1e-4
#define NR_CHANNEL_BLER_MAX  0.99

/* 
Подсмотрел у Starlink значение 66 +- для LEO подходит 600км
EIRP спутникового луча (Ka-band, точечная антенна). 66 дБм (36 дБВт) при
 * G_RX = 35 дБи давало на краю зоны видимости (угол места ~10°, LEO 600 км,
 * d ~ 1940 км) SINR ~ -4 дБ, в зените около Y дБ */
#define NR_CHANNEL_DEFAULT_EIRP_DBM  66.0
#define NR_CHANNEL_DEFAULT_GRX_DB    35.0

/* Полный расчёт SINR (для отладки и статических UE). */
double nr_channel_calc_sinr(double d_m, double f_hz, double elevation_deg,
                             double eirp_dbm, double g_rx_db, double bw_hz);

/* Сигмоида BLER (для отладки и статических UE). */
double nr_channel_bler_sigmoid(double sinr_db);
double nr_channel_bler_sigmoid_mcs(double sinr_db, int mcs);

/* ============================================================================
 * Быстрый SINR/BLER — оптимизированные функции для горячего цикла (model.c).
 * Константы (f, bw, EIRP, G_RX, ECEF UE) предвычислены в nr_sinr_cache_init().
 * ============================================================================ */

/* Кеш констант для пары (UE, gNB). Предвычисляется один раз при инициализации. */
typedef struct {
    double sinr_const;          /* EIRP + G_RX + 147.55 - L_POL - N0 - NF - I - 20*log10(f_hz) */
    double n0_dbm;              /* -174 + 10*log10(bw_hz) */
    double f_hz;                /* несущая [Гц] */
    double bw_hz;               /* полоса [Гц] */
    double eirp_dbm;            /* EIRP */
    double g_rx_db;             /* G_RX */
    double ue_ecef_km[3];       /* ECEF координаты UE [км] */
    double sin_lat, cos_lat;    /* sin/cos широты UE */
    double sin_lon, cos_lon;    /* sin/cos долготы UE */
    double elev_deg;
    bool initialized;            /* флаг инициализации */
} nr_sinr_cache_t;

/* Инициализация кэша констант для пары (UE, gNB). Вызывается один раз. */
void nr_sinr_cache_init(nr_sinr_cache_t *cache,
                           double f_hz, double bw_hz,
                           double eirp_dbm, double g_rx_db,
                           double ue_lat_deg, double ue_lon_deg, double ue_alt_km);

/* Быстрый SINR: элиминированы 2×log10(f) + log10(bw) + ~15 trig (ecef_to_lla).
 * Остаётся: 1×log10(d_m) + 1×sin() + 1×sqrt() + 1×asin(). */
double nr_channel_calc_sinr_fast(nr_sinr_cache_t *cache,
                                    double d_m, const double sat_ecef_km[3]);

/* Быстрый BLER: LUT-аппроксимация exp() (512-entry, линейная интерполяция).
 * MCS-независимый fallback. Точность: ~0.1%, скорость: ~3-5× быстрее exp(). */
double nr_channel_bler_fast(double sinr_db);

/* Быстрый BLER, MCS-зависимый (2D LUT: 29 MCS × 512 entry, ~120 KB).
 * mcs: индекс MCS (0..28). clamp: ограничить [BLER_MIN, BLER_MAX]. */
double nr_channel_bler_fast_mcs(double sinr_db, int mcs, bool clamp);

/* Инициализация таблицы BLER (один раз при старте). */
void nr_channel_bler_fast_init(void);

/* ============================================================================ */

typedef struct {
    ntn_params_t p;
    bool active;
    bool enable_delay;
    bool enable_doppler;
    bool enable_path_loss;
    int16_t *ring;
    size_t   ring_len;
    size_t   ring_pos;
    double   cur_distance_m;
    double   ref_distance_m;
    double   delay_samples;
    double   doppler_hz;
    double   amp_scale;
    double   phase_acc;
    uint32_t renorm_cnt;
    int      ta_samples;
    bool     apply_ta;
} ntn_link_t;

/* ==================== MAC-level NTN link (задержка в слотах) ==================== */
typedef struct {
    size_t   elem_size;
    int      cap;
    uint64_t wr;
    uint64_t rd;
    uint64_t *tx_slot;
    void     *data;
} ntn_delay_queue_t;

typedef struct {
    bool     active;
    bool     dynamic;
    ntn_delay_queue_t dl;
    ntn_delay_queue_t ul;
    double   slot_duration_s;
    double   ue_lat_deg, ue_lon_deg, ue_alt_km;
    double   distance_m;
    int      delay_slots;
    int      max_delay_slots;
} ntn_mac_link_t;

typedef struct {
    bool       is_active;
    ntn_link_t ul;
    ntn_link_t dl;
    ntn_mac_link_t mac_link;
    nr_sinr_cache_t sinr_cache;  /* кеш SINR/BLER для динамического пересчёта */
} nr_channel_t;

int  ntn_mac_link_init(ntn_mac_link_t *l, int numerology,
                       double initial_distance_m, double max_distance_m,
                       bool dynamic);
int  ntn_mac_link_alloc_queues(ntn_mac_link_t *l, size_t dl_elem_size, size_t ul_elem_size);
void ntn_mac_link_free(ntn_mac_link_t *l);
void ntn_mac_link_set_ue_position(ntn_mac_link_t *l, double lat_deg, double lon_deg, double alt_km);
int  ntn_mac_link_update_distance(ntn_mac_link_t *l,
                                  double sat_x_km, double sat_y_km, double sat_z_km);
static inline bool ntn_mac_link_active(const ntn_mac_link_t *l) { return l != NULL && l->active; }

bool ntn_mac_dl_push(ntn_mac_link_t *l, const void *pdu, uint64_t abs_slot);
bool ntn_mac_dl_pop(ntn_mac_link_t *l, uint64_t cur_abs_slot, void *out);
bool ntn_mac_ul_push(ntn_mac_link_t *l, const void *pdu, uint64_t abs_slot);
bool ntn_mac_ul_pop(ntn_mac_link_t *l, uint64_t cur_abs_slot, void *out);

#ifdef __cplusplus
}
#endif

#endif
