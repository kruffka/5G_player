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

    /* --- Добавочные потери канала (Ф0-пилот: сцинтилляция/затенение) --------
     * AR(1) процесс в дБ с угломестной зависимостью СКО:
     *   sigma_sh(el) = ex_sigma0_db / sin(el)^ex_exponent
     *   ex_db <- rho*ex_db + sigma_sh*sqrt(1-rho^2)*N(0,1),  rho = exp(-dt/tau)
     * При ex_mode == 0 добавка тождественно нулевая => SINR, BLER и все
     * метрики совпадают с прежним поведением (обратная совместимость). */
    int      ex_mode;            /* 0 = off, 1 = lognormal AR(1),
                                  * 2 = lognormal AR(1) + 2-состоянийная марковская
                                  *     цепь LOS/NLOS (по мотивам LMS-модели
                                  *     TR 38.811 §6.6): в NLOS к потерям добавляется
                                  *     mk_nlos_db и СКО AR(1) берётся mk_sigma_nlos */
    /* --- Марковская цепь LOS/NLOS (ex_mode == 2) --------------------------- */
    int      mk_state;           /* 0 = LOS, 1 = NLOS */
    double   mk_nlos_db;         /* средние добавочные потери в NLOS, дБ */
    double   mk_sigma_nlos_db;   /* СКО AR(1) в NLOS, дБ (0 = как в LOS) */
    double   mk_p_los_to_nlos;   /* вероятность перехода за слот */
    double   mk_p_nlos_to_los;
    double   mk_ar_db;           /* AR(1)-часть отдельно от ступеньки состояния */
    uint32_t mk_rng;             /* ГПСЧ переходов (независим от ex_rng) */
    /* --- Режим 3: канал по TR 38.811 (крупномасштабные потери §6.6
     * и профиль NTN-TDL §6.9.2). Таблицы — src/sim/ntn_38811_tables.h. */
    int      ntn_env;            /* 0 = dense urban, 1 = urban, 2 = suburban/rural */
    int      ntn_tdl;            /* индекс профиля NTN-TDL (0..3) */
    int      ntn_state;          /* 0 = LOS, 1 = NLOS */
    double   ntn_p_los_to_nlos;  /* вероятность перехода за шаг, LOS -> NLOS */
    double   ntn_p_nlos_to_los;
    double   ntn_sh_db;          /* текущее логнормальное затенение, дБ */
    double   ntn_tau_sh_s;       /* время корреляции затенения, с */
    double   ntn_tap_tau_s;      /* время корреляции рэлеевских лучей, с */
    double   ntn_tap_i[4];       /* квадратуры рэлеевских лучей (I) */
    double   ntn_tap_q[4];       /* и (Q) */
    double   ntn_pow[4];         /* линейные мощности лучей, нормированы на 1 */
    double   ntn_clutter_db;     /* потери на застройку, дБ (0 в LOS) */
    double   ntn_sigma_now_db;   /* текущее СКО затенения, дБ */
    uint32_t ntn_rng;            /* ГПСЧ режима 3 */
    double   ex_static_db;       /* статические потери пары (дБ): разная
                                  * аппаратура/вынос абонента (тест Jain) */
    double   ex_sigma0_db;       /* СКО при зените, дБ */
    double   ex_exponent;        /* показатель угломестной зависимости */
    double   ex_tau_s;           /* время корреляции, с */
    double   ex_db;              /* текущая добавка (дБ; вычитается из SINR) */
    uint32_t ex_rng;             /* состояние ГПСЧ (xorshift32) */
} nr_sinr_cache_t;

/* Инициализация кэша констант для пары (UE, gNB). Вызывается один раз. */
void nr_sinr_cache_init(nr_sinr_cache_t *cache,
                           double f_hz, double bw_hz,
                           double eirp_dbm, double g_rx_db,
                           double ue_lat_deg, double ue_lon_deg, double ue_alt_km);

/* Быстрый SINR: элиминированы 2×log10(f) + log10(bw) + ~15 trig (ecef_to_lla).
 * Остаётся: 1×log10(d_m) + 1×sin() + 1×sqrt() + 1×asin().
 * Включает текущие добавочные потери (ex_db), т.е. это ИСТИННЫЙ SINR канала. */
double nr_channel_calc_sinr_fast(nr_sinr_cache_t *cache,
                                    double d_m, const double sat_ecef_km[3]);

/* Тот же расчёт, но БЕЗ добавочных потерь — «геометрический» SINR. Нужен
 * предиктору: детерминированный дрейф из эфемерид вычислим без шума канала.
 * Побочный эффект тот же: обновляет cache->elev_deg (используется AR(1)). */
double nr_channel_calc_sinr_geo_fast(nr_sinr_cache_t *cache,
                                     double d_m, const double sat_ecef_km[3]);

/* Настройка добавочных потерь (сцинтилляция/затенение). mode: 0 = off,
 * 1 = lognormal AR(1). Вызывается один раз при инициализации пары (UE, gNB). */
void nr_sinr_cache_set_extra(nr_sinr_cache_t *cache, int mode,
                             double sigma0_db, double exponent,
                             double tau_ms, uint32_t seed, double static_db);

/* Параметры марковской цепи LOS/NLOS (действуют только при mode == 2 в
 * nr_sinr_cache_set_extra). Средние длительности состояний задаются в мс и
 * переводятся в вероятности перехода за слот p = 1 − exp(−T_slot/T_mean).
 * Вызывать ПОСЛЕ nr_sinr_cache_set_extra(). */
void nr_sinr_cache_set_ntn38811(nr_sinr_cache_t *cache, int env, int tdl,
                                double mean_los_ms, double mean_nlos_ms,
                                double tau_sh_ms, double tap_tau_ms,
                                double slot_s, uint32_t seed);

void nr_sinr_cache_set_markov(nr_sinr_cache_t *cache, double nlos_db,
                              double sigma_nlos_db, double mean_los_ms,
                              double mean_nlos_ms, double slot_s, uint32_t seed);

/* Текущее состояние цепи: 0 = LOS, 1 = NLOS (0 при ex_mode != 2). */
int nr_channel_markov_state(const nr_sinr_cache_t *cache);

/* Шаг AR(1) добавочных потерь (раз в слот). Требует актуального elev_deg
 * (обновляется в nr_channel_calc_sinr_geo_fast / _sinr_fast). */
void nr_channel_scint_step(nr_sinr_cache_t *cache, double dt_s);

/* Текущее СКО добавочных потерь для актуального угла места (дБ). */
double nr_channel_scint_sigma_db(const nr_sinr_cache_t *cache);

/* Быстрый BLER: LUT-аппроксимация exp() (512-entry, линейная интерполяция).
 * MCS-независимый fallback. Точность: ~0.1%, скорость: ~3-5× быстрее exp(). */
double nr_channel_bler_fast(double sinr_db);

/* Быстрый BLER, MCS-зависимый (2D LUT: 29 MCS × 512 entry, ~120 KB).
 * mcs: индекс MCS (0..28). clamp: ограничить [BLER_MIN, BLER_MAX]. */
double nr_channel_bler_fast_mcs(double sinr_db, int mcs, bool clamp);


/* ==================== SDM: многолучевая геометрия и помехи (MAC2MAC) ==========
 * Аналоговое многолучевое SDM (space division multiplexing): один и тот же
 * PRB×символ переиспользуется разными лучами (см. beam_allocation_procedure),
 * поэтому лучи интерферируют друг с другом. Модуль считает:
 *   - направление (boresight) каждого луча из тех же данных, что уже есть в
 *     конфиге gNB (`beam_cells`: lat/lon/beam), либо из синтетической раскладки;
 *   - диаграмму направленности луча 3GPP-подобной аппроксимацией
 *     A(θ) = -min(12·(θ/θ_3dB)², SLL)   [дБ, ≤ 0];
 *   - SINR UE с учётом помех от ОСТАЛЬНЫХ лучей:
 *       S/N   = C/N + A(θ_ue,serving)                       (без помех)
 *       I/N   = Σ_{b'≠serving} activity[b'] · 10^((C/N(b') + A(θ_ue,b') - iso)/10)
 *       SINR  = S/N - 10·log10(1 + I/N)
 *     где activity[b'] ∈ [0,1] — доля полосы, занятая лучом b' в этом слоте
 *     (фактическая переиспользуемость SDM), iso — цифровая изоляция лучей.
 *
 * Все величины — ОТНОСИТЕЛЬНО ТЕПЛОВОГО ШУМА приёмника (шум уже вычтен в
 * nr_sinr_cache_t::sinr_const), т.е. это отношения C/N и C/I. Константа
 * NR_CHANNEL_I_DB (заглушка помех «+2 дБ») при включённом SDM заменяется
 * вычисленным I/N; при выключенном SDM поведение прежнее (обратная
 * совместимость, 1 луч — бит-в-бит прежние метрики).
 *
 * Упрощения (осознанные, уровень MAC2MAC):
 *   - внутри одного луча UE разведены по PRB (OFDMA) => внутрилучевых помех нет;
 *   - мощность луча НЕ делится между UE одного луча (нет MU-MIMO/прекодера);
 *   - DL и UL имеют независимые beam centers/calendars; UL-помехи считаются по
 *     обратной диаграмме с UL geometry (cos_cell_ul[serving][b']).
 * ============================================================================ */

#define NR_SDM_MAX_BEAMS 8

/* Геодезические координаты -> ECEF (км). Нужна модели, чтобы наводить луч
 * в центр обслуживаемой соты при обходе. */
void nr_sdm_lla_to_ecef_public(double lat_deg, double lon_deg, double alt_km, double out_km[3]);

typedef struct {
    bool   enabled;                           /* mode==1 и n_beams >= 2 */
    int    n_beams;
    double g_max_db;                          /* 10log10(n_az·n_el·eta), дБи */
    double theta_3db_deg;
    double theta_3db_rad;
    double sll_db;                            /* уровень боковиков, дБ (> 0) */
    double theta_sll_rad;                     /* θ, где 12(θ/θ3)² = SLL */
    double cos_theta_sll;
    double iso_extra_db;                      /* цифровая изоляция лучей, дБ */
    int    activity_mode;                     /* 0 = по слоту (PRB), 1 = EWMA */
    bool   synthetic;                         /* центры лучей синтезированы */
    int    beam_cells_n[NR_SDM_MAX_BEAMS];    /* сколько сот конфига у луча */
    double cell_ecef_km[NR_SDM_MAX_BEAMS][3]; /* центр луча (ECEF, км) */
    double cell_lat[NR_SDM_MAX_BEAMS];        /* центр луча (для логов) */
    double cell_lon[NR_SDM_MAX_BEAMS];
    double cell_ecef_ul_km[NR_SDM_MAX_BEAMS][3];
    double cell_lat_ul[NR_SDM_MAX_BEAMS];
    double cell_lon_ul[NR_SDM_MAX_BEAMS];
} nr_sdm_beams_t;

/* Снимок слота для одного gNB: занятость полосы и опорные C/N по лучам. */
typedef struct {
    int    n_beams;
    bool   valid;
    double activity_dl[NR_SDM_MAX_BEAMS];  /* 0..1 — доля занятых PRB в слоте */
    double activity_ul[NR_SDM_MAX_BEAMS];
    double snr_beam_dl[NR_SDM_MAX_BEAMS];  /* C/N луча, дБ: считается по
                                            * «лучшему» (макс. C/N) его UE */
    double snr_beam_ul[NR_SDM_MAX_BEAMS];
    int    n_ue[NR_SDM_MAX_BEAMS];         /* активных UE на луч в слоте */
    double cos_cell[NR_SDM_MAX_BEAMS][NR_SDM_MAX_BEAMS]; /* cos(b,b') */
    double cos_cell_ul[NR_SDM_MAX_BEAMS][NR_SDM_MAX_BEAMS];
    int    freq_reuse;                     /* 0=full reuse, 1=orthogonal partition */
} nr_sdm_slot_t;

/* Результат расчёта SINR одного UE. */
typedef struct {
    double sinr_db;      /* итоговый SINR (с помехами), дБ */
    double ci_db;        /* C/I = S/N(без помех) - I/N, дБ */
    double inter_db;     /* I/N («шум = 0 дБ»), дБ; ≤ -120 => помех нет */
    double rolloff_db;   /* A(θ) своего луча к UE, дБ (≤ 0) */
    double sinr_clean_db;/* SINR без помех: S/N = C/N + rolloff, дБ */
    int    n_interf;     /* сколько лучей дали вклад в I/N */
    int    edge;         /* 1 — краевой UE (rolloff хуже порога SFR) */
} nr_sdm_sinr_t;

/* Полная инициализация: параметры диаграммы + геометрия лучей. */
void nr_sdm_init(nr_sdm_beams_t *sdm, int mode, int n_beams,
                 int n_az, int n_el, double eta, double theta_3db_deg,
                 double sll_db, double iso_extra_db, int activity_mode,
                 const double *cell_lat, const double *cell_lon,
                 const int *cell_beam, int n_cells,
                 const double *ue_lat, const double *ue_lon, int n_ue,
                 double fallback_radius_km);

/* Геометрия лучей: центры — из конфига (lat/lon/beam), недостающие лучи —
 * синтетическое кольцо вокруг центроида UE. Возврат: число лучей с геометрией. */
int  nr_sdm_build_geometry(nr_sdm_beams_t *sdm, int n_beams,
                           const double *cell_lat, const double *cell_lon,
                           const int *cell_beam, int n_cells,
                           const double *ue_lat, const double *ue_lon, int n_ue,
                           double fallback_radius_km);

/* A(θ): затухание относительно boresight, дБ (≤ 0). cos_theta — косинус угла
 * между направлением на точку и boresight луча. Без acos в области боковиков. */
double nr_sdm_rolloff_db(const nr_sdm_beams_t *sdm, double cos_theta);

/* cos угла между направлением (sat -> p) и boresight луча beam (sat -> центр). */
double nr_sdm_cos_theta(const nr_sdm_beams_t *sdm, int beam,
                        const double sat_ecef_km[3], const double p_ecef_km[3]);
double nr_sdm_cos_theta_direction(const nr_sdm_beams_t *sdm, int beam,
                                  const double sat_ecef_km[3],
                                  const double p_ecef_km[3], bool ul);

void nr_sdm_slot_begin(nr_sdm_slot_t *s, int n_beams);
void nr_sdm_slot_set_activity(nr_sdm_slot_t *s, int beam, double act_dl, double act_ul);
/* Учёт UE луча: n_ue[b]++ и snr_beam = максимум C/N (луч «характеризуется»
 * своим лучшим UE — мешающий агрегат луча сверху оценивается по нему). */
void nr_sdm_slot_add_ue(nr_sdm_slot_t *s, int beam, double cn_dl, double cn_ul);
/* Заполняет отдельные DL/UL матрицы углов между boresight лучей. */
void nr_sdm_slot_fill_cos_cell(nr_sdm_slot_t *s, const nr_sdm_beams_t *sdm,
                               const double sat_ecef_km[3]);

/* SINR UE: snr_common_db — общий для всех лучей C/N (шум вычтен, помех нет),
 * cos_theta[b] — косинус угла UE↔луч b. При выключенном SDM возвращается
 * snr_common_db (т.е. прежний линк-бюджет, включая константу NR_CHANNEL_I_DB).
 * overlap (nullable) — доля PRB гранта абонента, занятых лучом b (I5, per-PRB);
 * при NULL используется wideband activity (s->activity_*[b]). */
nr_sdm_sinr_t nr_sdm_ue_sinr(const nr_sdm_beams_t *sdm, const nr_sdm_slot_t *s,
                             int serving, const double *cos_theta,
                             double snr_common_db, bool ul,
                             const double *overlap);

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
