// ntn_channel.c
#include "ntn_channel.h"
#include "ntn_38811_tables.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "orbital_math.h"

static inline int16_t sat16(long v) {
    if (v >  32767) return  32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

/* ============================================================================
 * Быстрый BLER через LUT — точная реализация tests/test_bler.c.
 *
 * Формула: BLER = 1 - 1 / (1 + exp(-x)),  где x = (SINR - SINR_50) * slope
 *
 * 1D LUT: хранит p_ok = 1 / (1 + exp(-x)) для x ∈ [-30, 30], 512 entry.
 * Интерполяция: BLER = 1 - lerp(p_ok[x_lo], p_ok[x_hi], t)
 * Точность: <0.15%.
 *
 * MCS-таблица: 3GPP TS 38.214 Table 5.1.3.1-1 (Qm, target_rate × 1024).
 * SINR_50(mcs) = 10*log10(2^SE - 1) + 2.5,  SE = Qm*R/1024.
 * slope(mcs)   = 1 + 0.15*Qm.
 * ============================================================================ */

/* Диапазон LUT: x = (SINR - SINR_50) * slope.
 * Для MCS 28 (64-QAM): x_max ≈ 60, x_min ≈ -73 => [-30, 30] + clamp. */
#define BLER_LUT_SIZE     512
#define BLER_LUT_ARG_MIN (-30.0)
#define BLER_LUT_ARG_MAX ( 30.0)
#define BLER_LUT_ARG_STEP ((BLER_LUT_ARG_MAX - BLER_LUT_ARG_MIN) / (BLER_LUT_SIZE - 1))

/* 3GPP TS 38.214 Table 5.1.3.1-1 (MCS 0..28). Qm: 2=QPSK, 4=16-QAM, 6=64-QAM.
 * ВНИМАНИЕ: границы модуляции сдвинуты на 1 относительно mcs_rate_table ниже.
 * Индексы соответствуют реальной таблице 38.214 (и nr_mac_common.c Table_51311):
 *   QPSK    = MCS 0..9   (код. скорость в т.ч. 679/1024 на MCS 9),
 *   16-QAM  = MCS 10..16 (340..658),
 *   64-QAM  = MCS 17..28 (438..948).
 * При сдвинутом на единицу Qm MCS 9 получал Qm=4 при rate=679 (SE=2.65 вм. 1.33),
 * из-за чего SINR_50(9) прыгал с ~3.5 дБ (MCS 8) до ~9.7 дБ и BLER "взрывался"
 * с ~0 до 0.5/0.99 на шаге AMC 8->9. */
const int mcs_qm_table[NR_NUM_MCS] = {
    2, 2, 2, 2, 2, 2, 2, 2, 2, 2,  /* MCS 0..9:   QPSK */
    4, 4, 4, 4, 4, 4, 4,             /* MCS 10..16: 16-QAM */
    6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6  /* MCS 17..28: 64-QAM */
};

/* target_code_rate × 1024. */
const int mcs_rate_table[NR_NUM_MCS] = {
    120, 157, 193, 251, 308, 379, 449, 526, 602,  /* MCS 0..8  */
    679, 340, 378, 434, 490, 553, 616, 658,       /* MCS 9..16 */
    438, 466, 517, 567, 616, 666, 719, 772, 822, 873, 910, 948  /* MCS 17..28 */
};

/* LUT хранит p_ok = 1 / (1 + exp(-x)), где x = (SINR - SINR_50) * slope.
 * BLER = 1 - lerp(p_ok[x_lo], p_ok[x_hi], t). */
static double bler_lut[BLER_LUT_SIZE];
static bool bler_lut_ready = false;

/* ---- Вспомогательные функции расчёта SINR_50 и slope по MCS (аналог теста) ---- */
static double get_sinr50_for_mcs(int mcs) {
    if (mcs < 0) mcs = 0;
    if (mcs >= NR_NUM_MCS) mcs = NR_NUM_MCS - 1;
    double spec_eff = (double)mcs_qm_table[mcs] * (double)mcs_rate_table[mcs] / 1024.0;
    return 10.0 * log10(pow(2.0, spec_eff) - 1.0) + 2.5;
}

static double get_slope_for_mcs(int mcs) {
    if (mcs < 0) mcs = 0;
    if (mcs >= NR_NUM_MCS) mcs = NR_NUM_MCS - 1;
    return 1.0 + 0.15 * (double)mcs_qm_table[mcs];
}

/* BLER LUT lookup: p_ok(x) с линейной интерполяцией. */
static inline double bler_lut_lookup(double sinr_db, double sinr50, double slope) {
    double x = (sinr_db - sinr50) * slope;
    if (x <= BLER_LUT_ARG_MIN) return bler_lut[0];
    if (x >= BLER_LUT_ARG_MAX) return bler_lut[BLER_LUT_SIZE - 1];
    double fi = (x - BLER_LUT_ARG_MIN) / BLER_LUT_ARG_STEP;
    int idx = (int)fi;
    double t = fi - idx;
    return bler_lut[idx] * (1.0 - t) + bler_lut[idx + 1] * t;
}

void nr_channel_bler_fast_init(void) {
    if (bler_lut_ready) return;
    for (int i = 0; i < BLER_LUT_SIZE; i++) {
        double x = BLER_LUT_ARG_MIN + i * BLER_LUT_ARG_STEP;
        bler_lut[i] = 1.0 / (1.0 + exp(-x)); /* p_ok, НЕ обрезаем в LUT */
    }
    bler_lut_ready = true;
}

/* MCS-независимый fallback (default SINR_50=8.0, slope=2.0 — как в тесте). */
double nr_channel_bler_fast(double sinr_db) {
    if (!bler_lut_ready) nr_channel_bler_fast_init();
    double bler = 1.0 - bler_lut_lookup(sinr_db,
                                           NR_CHANNEL_SINR50_DB_DEFAULT,
                                           NR_CHANNEL_SLOPE_DB_DEFAULT);
    if (bler < NR_CHANNEL_BLER_MIN) return NR_CHANNEL_BLER_MIN;
    if (bler > NR_CHANNEL_BLER_MAX) return NR_CHANNEL_BLER_MAX;
    return bler;
}

/* MCS-зависимый BLER: использует вычисленные SINR_50 и slope. */
double nr_channel_bler_fast_mcs(double sinr_db, int mcs, bool clamp) {
    if (!bler_lut_ready) nr_channel_bler_fast_init();
    if (mcs < 0) mcs = 0;
    if (mcs >= NR_NUM_MCS) mcs = NR_NUM_MCS - 1;
    double bler = 1.0 - bler_lut_lookup(sinr_db,
                                           get_sinr50_for_mcs(mcs),
                                           get_slope_for_mcs(mcs));
    if (clamp) {
        if (bler < NR_CHANNEL_BLER_MIN) return NR_CHANNEL_BLER_MIN;
        if (bler > NR_CHANNEL_BLER_MAX) return NR_CHANNEL_BLER_MAX;
    }
    return bler;
}

/* ============================================================================
 * nr_sinr_cache_init — кеширует константы, не зависящие от дистанции и угла
 * места. Вызывается один раз при инициализации модели для каждой пары (UE, gNB).
 * ============================================================================ */
void nr_sinr_cache_init(nr_sinr_cache_t *cache,
                           double f_hz, double bw_hz,
                           double eirp_dbm, double g_rx_db,
                           double ue_lat_deg, double ue_lon_deg, double ue_alt_km) {
    cache->n0_dbm = -174.0 + 10.0 * log10(bw_hz > 0.0 ? bw_hz : 1.0);

    /* sinr_const = EIRP + G_RX + 147.55 - L_POL - N0 - NF - I - 20*log10(f_hz)
     *   SINR     = sinr_const - 20*log10(d_m) - L_atm(elev)
     * (все постоянные потери включены в sinr_const)
     */
    cache->sinr_const = eirp_dbm + g_rx_db + 147.55
                      - NR_CHANNEL_L_POL_DB - cache->n0_dbm
                      - NR_CHANNEL_NF_DB - NR_CHANNEL_I_DB
                      - 20.0 * log10(f_hz);

    cache->f_hz      = f_hz;
    cache->bw_hz    = bw_hz;
    cache->eirp_dbm = eirp_dbm;
    cache->g_rx_db  = g_rx_db;

    /* ECEF позиция UE (км) и её sin/cos — UE неподвижна, один раз: */
    const double lat = DEG2RAD(ue_lat_deg);
    const double lon = DEG2RAD(ue_lon_deg);
    const double r_km = EARTH_RADIUS_KM + ue_alt_km;
    cache->ue_ecef_km[0] = r_km * cos(lat) * cos(lon);
    cache->ue_ecef_km[1] = r_km * cos(lat) * sin(lon);
    cache->ue_ecef_km[2] = r_km * sin(lat);
    cache->sin_lat = sin(lat);
    cache->cos_lat = cos(lat);
    cache->sin_lon = sin(lon);
    cache->cos_lon = cos(lon);
    cache->initialized = true;
}

/* ============================================================================
 * Добавочные потери канала (Ф0-пилот): AR(1) логнормальная сцинтилляция/
 * затенение поверх геометрического SINR. При ex_mode == 0 — тождественный
 * ноль, поведение прежнее.
 * ============================================================================ */

/* xorshift32: детерминированный, без libc rand (не зависит от глобального
 * состояния и потоков). */
static inline uint32_t ntn_rng_u32(uint32_t *s) {
    uint32_t x = (*s != 0) ? *s : 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

/* N(0,1) через Box-Muller (используется один из двух отсчётов). */
static inline double ntn_rng_gauss(uint32_t *s) {
    double u1 = ((double)(ntn_rng_u32(s) >> 8) + 0.5) / 16777216.0;
    double u2 = ((double)(ntn_rng_u32(s) >> 8) + 0.5) / 16777216.0;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

void nr_sinr_cache_set_extra(nr_sinr_cache_t *cache, int mode,
                             double sigma0_db, double exponent,
                             double tau_ms, uint32_t seed, double static_db) {
    if (!cache)
        return;
    cache->ex_mode       = (mode == 3) ? 3 : (mode == 2) ? 2 : (mode == 1) ? 1 : 0;
    cache->ex_static_db  = static_db;
    cache->ex_sigma0_db  = sigma0_db;
    cache->ex_exponent   = exponent;
    cache->ex_tau_s      = (tau_ms > 0.0) ? tau_ms / 1000.0 : 0.1;
    cache->ex_db         = 0.0;
    cache->ex_rng        = seed ? seed : 0x9E3779B9u;
    /* Марковская часть: нейтральные значения (цепь не переключается), пока
     * не вызван nr_sinr_cache_set_markov(). */
    cache->mk_state         = 0;
    cache->mk_nlos_db       = 0.0;
    cache->mk_sigma_nlos_db = 0.0;
    cache->mk_p_los_to_nlos = 0.0;
    cache->mk_p_nlos_to_los = 0.0;
    cache->mk_ar_db         = 0.0;
    cache->mk_rng           = seed ? (seed ^ 0xA5A5A5A5u) : 0x2545F491u;
}


/* ---- TR 38.811: интерполяция таблиц по углу места ---------------------- */
static double ntn38811_interp(const double *row, double el_deg)
{
    const double *e = ntn38811_elev_deg;
    if (el_deg <= e[0]) return row[0];
    if (el_deg >= e[NTN38811_N_ELEV-1]) return row[NTN38811_N_ELEV-1];
    for (int i = 1; i < NTN38811_N_ELEV; i++) {
        if (el_deg <= e[i]) {
            const double f = (el_deg - e[i-1]) / (e[i] - e[i-1]);
            return row[i-1] + f * (row[i] - row[i-1]);
        }
    }
    return row[NTN38811_N_ELEV-1];
}

void nr_sinr_cache_set_ntn38811(nr_sinr_cache_t *cache, int env, int tdl,
                                double mean_los_ms, double mean_nlos_ms,
                                double tau_sh_ms, double tap_tau_ms,
                                double slot_s, uint32_t seed)
{
    if (!cache) return;
    if (env < 0) env = 0; if (env > 2) env = 2;
    if (tdl < 0) tdl = 0; if (tdl >= NTN38811_N_TDL) tdl = NTN38811_N_TDL-1;
    cache->ntn_env = env;
    cache->ntn_tdl = tdl;
    cache->ntn_state = 0;              /* старт в LOS */
    cache->ntn_p_los_to_nlos = (mean_los_ms > 0.0 && slot_s > 0.0)
        ? 1.0 - exp(-slot_s / (mean_los_ms / 1000.0)) : 0.0;
    cache->ntn_p_nlos_to_los = (mean_nlos_ms > 0.0 && slot_s > 0.0)
        ? 1.0 - exp(-slot_s / (mean_nlos_ms / 1000.0)) : 0.0;
    cache->ntn_sh_db = 0.0;
    cache->ntn_tau_sh_s = (tau_sh_ms > 0.0) ? tau_sh_ms / 1000.0 : 0.1;
    cache->ntn_tap_tau_s = (tap_tau_ms > 0.0) ? tap_tau_ms / 1000.0 : 0.005;
    cache->ntn_rng = seed ? (seed ^ 0x38811u) : 0x38811u;
    /* Мощности лучей: дБ -> линейно, нормировка на единичную сумму. */
    const ntn38811_tdl_profile_t *p = &ntn38811_tdl[tdl];
    double sum = 0.0;
    for (int i = 0; i < NTN38811_MAX_TAPS; i++) {
        cache->ntn_pow[i] = (i < p->n_taps) ? pow(10.0, p->power_db[i] / 10.0) : 0.0;
        sum += cache->ntn_pow[i];
        cache->ntn_tap_i[i] = 0.0;
        cache->ntn_tap_q[i] = 0.0;
    }
    if (sum > 0.0)
        for (int i = 0; i < NTN38811_MAX_TAPS; i++) cache->ntn_pow[i] /= sum;
    /* Начальные квадратуры — стационарное распределение (E|a|^2 = 1). */
    for (int i = 0; i < p->n_taps; i++) {
        if (p->is_los[i]) continue;
        cache->ntn_tap_i[i] = ntn_rng_gauss(&cache->ntn_rng);
        cache->ntn_tap_q[i] = ntn_rng_gauss(&cache->ntn_rng);
    }
    cache->ntn_clutter_db = 0.0;
    cache->ntn_sigma_now_db = 0.0;
}

void nr_sinr_cache_set_markov(nr_sinr_cache_t *cache, double nlos_db,
                              double sigma_nlos_db, double mean_los_ms,
                              double mean_nlos_ms, double slot_s, uint32_t seed)
{
    if (!cache)
        return;
    cache->mk_nlos_db       = nlos_db;
    cache->mk_sigma_nlos_db = sigma_nlos_db;
    cache->mk_p_los_to_nlos = (mean_los_ms > 0.0 && slot_s > 0.0)
                            ? 1.0 - exp(-slot_s / (mean_los_ms / 1000.0)) : 0.0;
    cache->mk_p_nlos_to_los = (mean_nlos_ms > 0.0 && slot_s > 0.0)
                            ? 1.0 - exp(-slot_s / (mean_nlos_ms / 1000.0)) : 0.0;
    if (seed)
        cache->mk_rng = seed;
    cache->mk_state = 0;
    cache->mk_ar_db = 0.0;
}

int nr_channel_markov_state(const nr_sinr_cache_t *cache) {
    return (cache && cache->ex_mode == 2) ? cache->mk_state : 0;
}

double nr_channel_scint_sigma_db(const nr_sinr_cache_t *cache) {
    if (!cache || cache->ex_mode == 0)
        return 0.0;
    double el = cache->elev_deg;
    if (el < NR_CHANNEL_MIN_ELEVATION_DEG)
        el = NR_CHANNEL_MIN_ELEVATION_DEG;
    double sigma0 = cache->ex_sigma0_db;
    if (cache->ex_mode == 2 && cache->mk_state == 1 && cache->mk_sigma_nlos_db > 0.0)
        sigma0 = cache->mk_sigma_nlos_db;
    if (cache->ex_mode == 3)
        return cache->ntn_sigma_now_db;
    return sigma0 / pow(sin(DEG2RAD(el)), cache->ex_exponent);
}

void nr_channel_scint_step(nr_sinr_cache_t *cache, double dt_s) {
    if (!cache || cache->ex_mode == 0) {
        if (cache)
            cache->ex_db = 0.0;
        return;
    }
    if (cache->ex_mode == 1) {
        /* Прежний путь без изменений (бит-идентичность работ T5/T6). */
        const double sigma = nr_channel_scint_sigma_db(cache);
        const double rho = exp(-dt_s / cache->ex_tau_s);
        const double g = ntn_rng_gauss(&cache->ex_rng);
        cache->ex_db = rho * cache->ex_db + sigma * sqrt(1.0 - rho * rho) * g;
        /* Ограничение ±3σ: выбросы не должны «ломать» линк-бюджет демо-сценария. */
        if (cache->ex_db > 3.0 * sigma)  cache->ex_db = 3.0 * sigma;
        if (cache->ex_db < -3.0 * sigma) cache->ex_db = -3.0 * sigma;
        return;
    }

    if (cache->ex_mode == 3) {
        /* TR 38.811: крупномасштабные потери §6.6 + профиль NTN-TDL §6.9.2.
         * Оптимизация: таблицы статические, интерполяция по углу места
         * дёшева; в горячем цикле нет аллокаций, только арифметика. */
        const double el = (cache->elev_deg > NR_CHANNEL_MIN_ELEVATION_DEG)
                        ? cache->elev_deg : NR_CHANNEL_MIN_ELEVATION_DEG;

        /* 1) состояние LOS/NLOS. Средняя длительность LOS задаётся
         * конфигурацией, а стационарная доля NLOS берётся из таблицы 6.6.1-1
         * как 1 - P_LOS(угол места): так занятость состояний следует за
         * геометрией пролёта, а не остаётся постоянной. */
        double p_los_tab = ntn38811_interp(ntn38811_los_prob[cache->ntn_env], el);
        if (p_los_tab < 0.02) p_los_tab = 0.02;
        if (p_los_tab > 0.999) p_los_tab = 0.999;
        {
            const double p_ln = cache->ntn_p_los_to_nlos;
            double p_nl = p_ln * (p_los_tab / (1.0 - p_los_tab));
            if (p_nl > 1.0) p_nl = 1.0;
            const double u = ((double)(ntn_rng_u32(&cache->ntn_rng) >> 8) + 0.5) / 16777216.0;
            if (cache->ntn_state == 0) {
                if (u < p_ln) cache->ntn_state = 1;
            } else if (u < p_nl) {
                cache->ntn_state = 0;
            }
        }
        /* 2) параметры из таблиц: СКО затенения и потери на застройку */
        const double sigma = ntn38811_interp(ntn38811_sigma_sf[cache->ntn_env][cache->ntn_state], el);
        const double clutter = (cache->ntn_state == 1)
            ? ntn38811_interp(ntn38811_clutter_db[cache->ntn_env][1], el) : 0.0;
        cache->ntn_sigma_now_db = sigma;
        cache->ntn_clutter_db = clutter;
        /* 3) логнормальное затенение AR(1) во времени */
        {
            const double rho = exp(-dt_s / cache->ntn_tau_sh_s);
            const double g = ntn_rng_gauss(&cache->ntn_rng);
            cache->ntn_sh_db = rho * cache->ntn_sh_db + sigma * sqrt(1.0 - rho * rho) * g;
            if (cache->ntn_sh_db >  40.0) cache->ntn_sh_db =  40.0;
            if (cache->ntn_sh_db < -40.0) cache->ntn_sh_db = -40.0;
        }
        /* 4) рэлеевские лучи: AR(1) по квадратурам (приближение спектра
         * Джейкса постоянной времени tap_tau); LOS-луч детерминирован. */
        {
            const ntn38811_tdl_profile_t *pf = &ntn38811_tdl[cache->ntn_tdl];
            const double rho = exp(-dt_s / cache->ntn_tap_tau_s);
            const double s = sqrt(1.0 - rho * rho);
            double p = 0.0;
            for (int i = 0; i < pf->n_taps; i++) {
                if (pf->is_los[i]) {
                    p += cache->ntn_pow[i];       /* |1|^2 */
                } else {
                    cache->ntn_tap_i[i] = rho * cache->ntn_tap_i[i] + s * ntn_rng_gauss(&cache->ntn_rng);
                    cache->ntn_tap_q[i] = rho * cache->ntn_tap_q[i] + s * ntn_rng_gauss(&cache->ntn_rng);
                    p += cache->ntn_pow[i] * (cache->ntn_tap_i[i]*cache->ntn_tap_i[i] +
                                              cache->ntn_tap_q[i]*cache->ntn_tap_q[i]);
                }
            }
            if (p < 1e-9) p = 1e-9;
            /* 5) итог: затенение и застройка в дБ, замирания — как -10lg(p) */
            cache->ex_db = clutter + cache->ntn_sh_db - 10.0 * log10(p);
            if (cache->ex_db >  60.0) cache->ex_db =  60.0;
            if (cache->ex_db < -30.0) cache->ex_db = -30.0;
        }
        return;
    }

    /* ex_mode == 2: марковская цепь LOS/NLOS + AR(1) внутри состояния.
     * 1) переход состояния (один розыгрыш на слот, независимый ГПСЧ); */
    {
        const double u = ((double)(ntn_rng_u32(&cache->mk_rng) >> 8) + 0.5) / 16777216.0;
        if (cache->mk_state == 0) {
            if (u < cache->mk_p_los_to_nlos)
                cache->mk_state = 1;
        } else {
            if (u < cache->mk_p_nlos_to_los)
                cache->mk_state = 0;
        }
    }
    /* 2) AR(1)-остаток с СКО, зависящим от состояния; */
    const double sigma = nr_channel_scint_sigma_db(cache);
    const double rho = exp(-dt_s / cache->ex_tau_s);
    const double g = ntn_rng_gauss(&cache->ex_rng);
    cache->mk_ar_db = rho * cache->mk_ar_db + sigma * sqrt(1.0 - rho * rho) * g;
    if (cache->mk_ar_db > 3.0 * sigma)  cache->mk_ar_db = 3.0 * sigma;
    if (cache->mk_ar_db < -3.0 * sigma) cache->mk_ar_db = -3.0 * sigma;
    /* 3) итоговые добавочные потери: ступенька состояния + остаток. */
    cache->ex_db = cache->mk_ar_db +
                   ((cache->mk_state == 1) ? cache->mk_nlos_db : 0.0);
}

/* ============================================================================
 * SDM: многолучевая геометрия и помехи (MAC2MAC).
 *
 * Диаграмма луча (3GPP-подобная, TS 38.901 ант. модель, упрощённо):
 *     A(θ) = -min(12·(θ/θ_3dB)², SLL)                       [дБ, ≤ 0]
 * где θ — угол между направлением на точку и boresight луча. Реализация без
 * acos в области боковиков: если cos(θ) <= cos(θ_SLL), сразу возвращаем -SLL
 * (θ_SLL = θ_3dB·sqrt(SLL/12) — угол, где 12(θ/θ3)² = SLL).
 * ============================================================================ */

/* LLA -> ECEF (км): центры лучей и точки UE в одной системе координат. */
void nr_sdm_lla_to_ecef_public(double lat_deg, double lon_deg, double alt_km,
                               double out[3])
{
    const double lat = DEG2RAD(lat_deg);
    const double lon = DEG2RAD(lon_deg);
    const double r = EARTH_RADIUS_KM + alt_km;
    out[0] = r * cos(lat) * cos(lon);
    out[1] = r * cos(lat) * sin(lon);
    out[2] = r * sin(lat);
}

int nr_sdm_build_geometry(nr_sdm_beams_t *sdm, int n_beams,
                          const double *cell_lat, const double *cell_lon,
                          const int *cell_beam, int n_cells,
                          const double *ue_lat, const double *ue_lon, int n_ue,
                          double fallback_radius_km)
{
    if (!sdm)
        return 0;
    if (n_beams > NR_SDM_MAX_BEAMS)
        n_beams = NR_SDM_MAX_BEAMS;
    if (n_beams < 1)
        return 0;

    /* 1. Центр луча = центроид обслуживаемых сот конфига (beam_cells). */
    double acc[NR_SDM_MAX_BEAMS][3];
    memset(acc, 0, sizeof(acc));
    for (int b = 0; b < NR_SDM_MAX_BEAMS; b++)
        sdm->beam_cells_n[b] = 0;
    for (int c = 0; c < n_cells; c++) {
        const int b = cell_beam ? cell_beam[c] : -1;
        if (b < 0 || b >= n_beams)
            continue;
        double p[3];
        nr_sdm_lla_to_ecef_public(cell_lat[c], cell_lon[c], 0.0, p);
        acc[b][0] += p[0];
        acc[b][1] += p[1];
        acc[b][2] += p[2];
        sdm->beam_cells_n[b]++;
    }

    /* 2. Синтетическая раскладка для лучей без сот: кольцо вокруг центроида UE.
     * Радиус — не меньше половины разброса UE, иначе все UE окажутся в
     * boresight и SDM-помехи исчезнут. */
    double lat_c = 0.0, lon_c = 0.0, max_r_km = 0.0;
    for (int u = 0; u < n_ue; u++) {
        lat_c += ue_lat[u];
        lon_c += ue_lon[u];
    }
    if (n_ue > 0) {
        lat_c /= (double)n_ue;
        lon_c /= (double)n_ue;
        const double cos_lat_c0 = cos(DEG2RAD(lat_c));
        for (int u = 0; u < n_ue; u++) {
            const double dx = DEG2RAD(ue_lon[u] - lon_c) * EARTH_RADIUS_KM * cos_lat_c0;
            const double dy = DEG2RAD(ue_lat[u] - lat_c) * EARTH_RADIUS_KM;
            const double r = sqrt(dx * dx + dy * dy);
            if (r > max_r_km)
                max_r_km = r;
        }
    }
    double ring_r_km = (fallback_radius_km > 0.0) ? fallback_radius_km : 100.0;
    if (0.5 * max_r_km > ring_r_km)
        ring_r_km = 0.5 * max_r_km;
    const double cos_lat_c = cos(DEG2RAD(lat_c));

    /* 3. Итоговые центры лучей + флаг синтетики. */
    sdm->synthetic = false;
    for (int b = 0; b < n_beams; b++) {
        if (sdm->beam_cells_n[b] > 0) {
            const double n = (double)sdm->beam_cells_n[b];
            const double x = acc[b][0] / n;
            const double y = acc[b][1] / n;
            const double z = acc[b][2] / n;
            sdm->cell_ecef_km[b][0] = x;
            sdm->cell_ecef_km[b][1] = y;
            sdm->cell_ecef_km[b][2] = z;
            const double r = sqrt(x * x + y * y + z * z);
            sdm->cell_lat[b] = (r > 1e-9) ? asin(z / r) * 180.0 / M_PI : 0.0;
            sdm->cell_lon[b] = (r > 1e-9) ? atan2(y, x) * 180.0 / M_PI : 0.0;
        } else {
            const double az = 2.0 * M_PI * (double)b / (double)n_beams;
            sdm->cell_lat[b] = lat_c
                + (ring_r_km * cos(az) / EARTH_RADIUS_KM) * 180.0 / M_PI;
            sdm->cell_lon[b] = lon_c
                + (ring_r_km * sin(az) / (EARTH_RADIUS_KM * (fabs(cos_lat_c) > 1e-6 ? cos_lat_c : 1e-6)))
                  * 180.0 / M_PI;
            nr_sdm_lla_to_ecef_public(sdm->cell_lat[b], sdm->cell_lon[b], 0.0,
                               sdm->cell_ecef_km[b]);
            sdm->synthetic = true;
        }
    }
    sdm->n_beams = n_beams;
    return n_beams;
}

void nr_sdm_init(nr_sdm_beams_t *sdm, int mode, int n_beams,
                 int n_az, int n_el, double eta, double theta_3db_deg,
                 double sll_db, double iso_extra_db, int activity_mode,
                 const double *cell_lat, const double *cell_lon,
                 const int *cell_beam, int n_cells,
                 const double *ue_lat, const double *ue_lon, int n_ue,
                 double fallback_radius_km)
{
    if (!sdm)
        return;
    memset(sdm, 0, sizeof(*sdm));

    sdm->theta_3db_deg = (theta_3db_deg > 0.0) ? theta_3db_deg : 1.5;
    sdm->theta_3db_rad = DEG2RAD(sdm->theta_3db_deg);
    sdm->sll_db = (sll_db > 0.0) ? sll_db : 25.0;
    sdm->theta_sll_rad = sdm->theta_3db_rad * sqrt(sdm->sll_db / 12.0);
    sdm->cos_theta_sll = cos(sdm->theta_sll_rad);
    if (sdm->cos_theta_sll < -1.0)
        sdm->cos_theta_sll = -1.0;
    sdm->iso_extra_db = (iso_extra_db > 0.0) ? iso_extra_db : 0.0;
    sdm->activity_mode = (activity_mode == 1) ? 1 : 0;

    const int az = (n_az > 0) ? n_az : 1;
    const int el = (n_el > 0) ? n_el : 1;
    const double eff = (eta > 0.0 && eta <= 1.0) ? eta : 1.0;
    sdm->g_max_db = 10.0 * log10((double)az * (double)el * eff);

    nr_sdm_build_geometry(sdm, n_beams, cell_lat, cell_lon, cell_beam, n_cells,
                          ue_lat, ue_lon, n_ue, fallback_radius_km);
    memcpy(sdm->cell_ecef_ul_km, sdm->cell_ecef_km, sizeof(sdm->cell_ecef_km));
    memcpy(sdm->cell_lat_ul, sdm->cell_lat, sizeof(sdm->cell_lat));
    memcpy(sdm->cell_lon_ul, sdm->cell_lon, sizeof(sdm->cell_lon));

    /* SDM включается только для >= 2 лучей: при одном луче поведение обязано
     * остаться бит-в-бит прежним (константа NR_CHANNEL_I_DB внутри sinr_const). */
    sdm->enabled = (mode == 1) && (n_beams >= 2) && sdm->n_beams >= 2;
}

double nr_sdm_rolloff_db(const nr_sdm_beams_t *sdm, double cos_theta)
{
    if (!sdm)
        return 0.0;
    if (cos_theta > 1.0)
        cos_theta = 1.0;
    if (cos_theta < -1.0)
        cos_theta = -1.0;
    if (cos_theta <= sdm->cos_theta_sll)
        return -sdm->sll_db;          /* боковики: acos не нужен */
    const double theta = acos(cos_theta);
    const double roll = 12.0 * (theta / sdm->theta_3db_rad) * (theta / sdm->theta_3db_rad);
    return (roll < sdm->sll_db) ? -roll : -sdm->sll_db;
}

double nr_sdm_cos_theta(const nr_sdm_beams_t *sdm, int beam,
                        const double sat_ecef_km[3], const double p_ecef_km[3])
{
    return nr_sdm_cos_theta_direction(sdm, beam, sat_ecef_km, p_ecef_km, false);
}

double nr_sdm_cos_theta_direction(const nr_sdm_beams_t *sdm, int beam,
                                  const double sat_ecef_km[3],
                                  const double p_ecef_km[3], bool ul)
{
    if (!sdm || beam < 0 || beam >= sdm->n_beams)
        return 1.0;
    const double (*centers)[3] = ul ? sdm->cell_ecef_ul_km : sdm->cell_ecef_km;
    const double vx = centers[beam][0] - sat_ecef_km[0];
    const double vy = centers[beam][1] - sat_ecef_km[1];
    const double vz = centers[beam][2] - sat_ecef_km[2];
    const double px = p_ecef_km[0] - sat_ecef_km[0];
    const double py = p_ecef_km[1] - sat_ecef_km[1];
    const double pz = p_ecef_km[2] - sat_ecef_km[2];
    const double nv = sqrt(vx * vx + vy * vy + vz * vz);
    const double np = sqrt(px * px + py * py + pz * pz);
    if (nv < 1e-9 || np < 1e-9)
        return 1.0;
    double c = (vx * px + vy * py + vz * pz) / (nv * np);
    if (c > 1.0) c = 1.0;
    if (c < -1.0) c = -1.0;
    return c;
}

void nr_sdm_slot_begin(nr_sdm_slot_t *s, int n_beams)
{
    if (!s)
        return;
    memset(s, 0, sizeof(*s));
    if (n_beams > NR_SDM_MAX_BEAMS)
        n_beams = NR_SDM_MAX_BEAMS;
    s->n_beams = (n_beams > 0) ? n_beams : 0;
    s->freq_reuse = 0;
    for (int b = 0; b < NR_SDM_MAX_BEAMS; b++) {
        /* «Нет активности» = -120 дБ (как в nr_sdm_sinr_t::inter_db). */
        s->snr_beam_dl[b] = -120.0;
        s->snr_beam_ul[b] = -120.0;
    }
    s->valid = false;
}

void nr_sdm_slot_set_activity(nr_sdm_slot_t *s, int beam, double act_dl, double act_ul)
{
    if (!s || beam < 0 || beam >= s->n_beams)
        return;
    s->activity_dl[beam] = (act_dl > 0.0) ? ((act_dl < 1.0) ? act_dl : 1.0) : 0.0;
    s->activity_ul[beam] = (act_ul > 0.0) ? ((act_ul < 1.0) ? act_ul : 1.0) : 0.0;
}

void nr_sdm_slot_add_ue(nr_sdm_slot_t *s, int beam, double cn_dl, double cn_ul)
{
    if (!s || beam < 0 || beam >= s->n_beams)
        return;
    s->n_ue[beam]++;
    if (cn_dl > s->snr_beam_dl[beam])
        s->snr_beam_dl[beam] = cn_dl;
    if (cn_ul > s->snr_beam_ul[beam])
        s->snr_beam_ul[beam] = cn_ul;
}

static void nr_sdm_fill_cos_cell_direction(
    int n_beams, const double centers[NR_SDM_MAX_BEAMS][3],
    const double sat_ecef_km[3],
    double matrix[NR_SDM_MAX_BEAMS][NR_SDM_MAX_BEAMS])
{
    double v[NR_SDM_MAX_BEAMS][3];
    for (int b = 0; b < n_beams; b++) {
        v[b][0] = centers[b][0] - sat_ecef_km[0];
        v[b][1] = centers[b][1] - sat_ecef_km[1];
        v[b][2] = centers[b][2] - sat_ecef_km[2];
        const double n = sqrt(v[b][0] * v[b][0] + v[b][1] * v[b][1] + v[b][2] * v[b][2]);
        if (n > 1e-9) {
            v[b][0] /= n;
            v[b][1] /= n;
            v[b][2] /= n;
        }
    }
    for (int b = 0; b < n_beams; b++) {
        for (int b2 = 0; b2 < n_beams; b2++) {
            double c = v[b][0] * v[b2][0] + v[b][1] * v[b2][1] + v[b][2] * v[b2][2];
            if (c > 1.0) c = 1.0;
            if (c < -1.0) c = -1.0;
            matrix[b][b2] = c;
        }
    }
}

void nr_sdm_slot_fill_cos_cell(nr_sdm_slot_t *s, const nr_sdm_beams_t *sdm,
                               const double sat_ecef_km[3])
{
    if (!s || !sdm)
        return;
    nr_sdm_fill_cos_cell_direction(s->n_beams, sdm->cell_ecef_km,
                                   sat_ecef_km, s->cos_cell);
    nr_sdm_fill_cos_cell_direction(s->n_beams, sdm->cell_ecef_ul_km,
                                   sat_ecef_km, s->cos_cell_ul);
    s->valid = true;
}

nr_sdm_sinr_t nr_sdm_ue_sinr(const nr_sdm_beams_t *sdm, const nr_sdm_slot_t *s,
                             int serving, const double *cos_theta,
                             double snr_common_db, bool ul,
                             const double *overlap)
{
    nr_sdm_sinr_t r;
    r.sinr_db = snr_common_db;
    r.ci_db = 0.0;
    r.inter_db = -120.0;
    r.rolloff_db = 0.0;
    r.sinr_clean_db = snr_common_db;
    r.n_interf = 0;
    r.edge = 0;

    if (!sdm || !s || !sdm->enabled || serving < 0 || serving >= sdm->n_beams)
        return r;

    /* Сигнал: общий C/N минус затухание диаграммы своего луча к UE. */
    const double roll_self = nr_sdm_rolloff_db(sdm, cos_theta[serving]);
    const double s_db = snr_common_db + roll_self;
    r.sinr_clean_db = s_db;

    /* Помехи: сумма по активным соседним лучам (доля занятой полосы =
     * вероятность совпадения PRB с абонентом этого луча). */
    double inter_lin = 0.0;
    int n_interf = 0;
    if (s->freq_reuse == 1) {
        /* Ортогональное частотное переиспользование: лучи не пересекаются по
         * PRB, поэтому межлучевой помехи нет. Полоса делится между лучами. */
        r.sinr_db = s_db;
        r.ci_db = 120.0;
        r.rolloff_db = roll_self;
        return r;
    }

    for (int b = 0; b < sdm->n_beams; b++) {
        if (b == serving)
            continue;
        const double act = overlap ? overlap[b]
                                   : (ul ? s->activity_ul[b] : s->activity_dl[b]);
        if (act <= 0.0)
            continue;
        const double cn = ul ? s->snr_beam_ul[b] : s->snr_beam_dl[b];
        const double cos_b = ul ? s->cos_cell_ul[serving][b] : cos_theta[b];
        const double roll_b = nr_sdm_rolloff_db(sdm, cos_b);
        const double contrib = act * pow(10.0, (cn + roll_b - sdm->iso_extra_db) / 10.0);
        inter_lin += contrib;
        /* В метрику «сколько лучей мешают» входят только лучи с реальным
         * вкладом: луч без активных UE имеет C/N = -120 дБ (заглушка
         * nr_sdm_slot_begin) и даёт 1e-17 — это не помеха, а отсутствие
         * трафика, хотя занятость полосы у него формально может быть > 0. */
        if (contrib > 1e-12)
            n_interf++;
    }

    r.rolloff_db = roll_self;
    r.n_interf = n_interf;
    if (inter_lin <= 0.0) {
        r.sinr_db = s_db;      /* помех нет: SINR = C/N */
        r.ci_db = 120.0;
        return r;
    }

    r.inter_db = 10.0 * log10(inter_lin);
    r.ci_db = s_db - r.inter_db;
    r.sinr_db = s_db - 10.0 * log10(1.0 + inter_lin);
    if (r.ci_db > 120.0)
        r.ci_db = 120.0;
    if (r.inter_db < -120.0)
        r.inter_db = -120.0;
    return r;
}

/* ============================================================================
 * nr_channel_calc_sinr_geo_fast — быстрый расчёт ГЕОМЕТРИЧЕСКОГО SINR (без
 * добавочных потерь) с использованием кеша.
 * Экономия: 2xlog10(f) + log10(bw) + ecef_to_lla (~15 trig).
 * Остаётся: 1xlog10(d_m) + 1xsin() + 1xsqrt() + 1xasin().
 * ============================================================================ */
double nr_channel_calc_sinr_geo_fast(nr_sinr_cache_t *cache,
                                     double d_m, const double sat_ecef_km[3]) {
    if (d_m < 1.0)
        d_m = 1.0;

    /* 1. Elevation inline (без вызова ecef_to_lla):
     *    up-компонента ENU / range = sin(elevation). */
    const double dx = sat_ecef_km[0] - cache->ue_ecef_km[0];
    const double dy = sat_ecef_km[1] - cache->ue_ecef_km[1];
    const double dz = sat_ecef_km[2] - cache->ue_ecef_km[2];
    const double range = sqrt(dx*dx + dy*dy + dz*dz);
    if (range < 1e-9) return 90.0; /* вырожденный случай */

    const double up = cache->cos_lat * cache->cos_lon * dx
                   + cache->cos_lat * cache->sin_lon * dy
                   + cache->sin_lat * dz;
    double sin_elev = up / range;
    if (sin_elev >  1.0) sin_elev =  1.0;
    if (sin_elev < -1.0) sin_elev = -1.0;
    const double elev_deg = asin(sin_elev) * 180.0 / M_PI;

    /* 2. Атмосферные потери: */
    double elev = elev_deg;
    if (elev < NR_CHANNEL_MIN_ELEVATION_DEG)
        elev = NR_CHANNEL_MIN_ELEVATION_DEG;
    cache->elev_deg = elev_deg;
    const double l_atm_db = NR_CHANNEL_L_ZENITH_DB / sin(DEG2RAD(elev));

    /* 3. SINR: все постоянные члены уже в sinr_const, добавляем только
     *    зависимость от расстояния и атмосферы. Статические потери пары
     *    (ex_static_db) вычитаются здесь, т.е. и из «истинного» SINR, и из
     *    геометрической базы предиктора — это разница аппаратуры/выноса
     *    абонента, а не модель-несоответствие.
     */
    return cache->sinr_const - 20.0 * log10(d_m) - l_atm_db - cache->ex_static_db;
}

/* Истинный SINR канала = геометрический минус текущие добавочные потери. */
double nr_channel_calc_sinr_fast(nr_sinr_cache_t *cache,
                                    double d_m, const double sat_ecef_km[3]) {
    const double geo = nr_channel_calc_sinr_geo_fast(cache, d_m, sat_ecef_km);
    return geo - cache->ex_db;
}


/* ==================== SINR/BLER link-budget (mac2mac, без PHY) ==================== */

double nr_channel_calc_sinr(double d_m, double f_hz, double elevation_deg,
                            double eirp_dbm, double g_rx_db, double bw_hz)
{
    if (d_m < 1.0)
        d_m = 1.0;

    /* FSPL(dB) = 20*log10(d) + 20*log10(f) - 147.55  (d в метрах, f в Гц) */
    const double fspl_db = 20.0 * log10(d_m) + 20.0 * log10(f_hz) - 147.55;

    /* Атмосферные потери растут с уменьшением угла места (маска элевации). */
    double elev = elevation_deg;
    if (elev < NR_CHANNEL_MIN_ELEVATION_DEG)
        elev = NR_CHANNEL_MIN_ELEVATION_DEG;
    const double l_atm_db = NR_CHANNEL_L_ZENITH_DB / sin(DEG2RAD(elev));

    /* Тепловой шум приёмника: N0 = kTB, kT ~ -174 dBm/Hz при T=290K. */
    const double n0_dbm = -174.0 + 10.0 * log10(bw_hz > 0.0 ? bw_hz : 1.0);

    const double sinr_db = eirp_dbm + g_rx_db - fspl_db - l_atm_db
                          - NR_CHANNEL_L_POL_DB - (n0_dbm + NR_CHANNEL_NF_DB)
                          - NR_CHANNEL_I_DB;
    return sinr_db;
}

/* Полная (без LUT) сигмоида SINR->BLER — идентична nr_channel_bler_fast,
 * но без LUT-оптимизации. Используется при отладке и в модульных тестах.
 * Формула: BLER = 1 - 1 / (1 + exp(-(SINR - SINR_50) * slope)) */
static inline double bler_sigmoid_exact(double sinr_db, double sinr50_db, double slope_db)
{
    const double bler = 1.0 - 1.0 / (1.0 + exp(-(sinr_db - sinr50_db) * slope_db));
    if (bler < NR_CHANNEL_BLER_MIN) return NR_CHANNEL_BLER_MIN;
    if (bler > NR_CHANNEL_BLER_MAX) return NR_CHANNEL_BLER_MAX;
    return bler;
}

double nr_channel_bler_sigmoid(double sinr_db)
{
    return bler_sigmoid_exact(sinr_db, NR_CHANNEL_SINR50_DB_DEFAULT, NR_CHANNEL_SLOPE_DB_DEFAULT);
}

double nr_channel_bler_sigmoid_mcs(double sinr_db, int mcs)
{
    if (mcs < 0) mcs = 0;
    if (mcs >= NR_NUM_MCS) mcs = NR_NUM_MCS - 1;
    return bler_sigmoid_exact(sinr_db, get_sinr50_for_mcs(mcs), get_slope_for_mcs(mcs));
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
    
    l->enable_delay = true;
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

// В ntn_channel.c обновлённая ntn_link_apply:
void ntn_link_apply(ntn_link_t *l, int32_t *dst, const int32_t *in, uint32_t nsamp) {
    if (!l->active) return;

    const int16_t *in16  = (const int16_t *)in;
    int16_t       *dst16 = (int16_t *)dst;

    // Учитываем TA компенсацию (передаём раньше)
    int ta_offset = l->apply_ta ? (l->ta_samples) : 0;
    
    // Корректируем задержку с учётом TA
    double effective_delay = l->delay_samples + ta_offset;
    const int    Di = (int)floor(effective_delay);
    const double mu = effective_delay - Di;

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
            
            // ПОТОМ ЧИТАЕМ задержанный отсчёт (с учётом TA)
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
}

/* ==================== MAC-level NTN link ==================== */

static int dq_init(ntn_delay_queue_t *q, size_t elem_size, int cap) {
    memset(q, 0, sizeof(*q));
    if (cap < 1 || elem_size == 0) return -1;
    q->elem_size = elem_size;
    q->cap = cap;
    q->data = calloc(cap, elem_size);
    q->tx_slot = calloc(cap, sizeof(uint64_t));
    if (!q->data || !q->tx_slot) {
        free(q->data); free(q->tx_slot);
        q->data = NULL; q->tx_slot = NULL;
        return -1;
    }
    return 0;
}

static void dq_free(ntn_delay_queue_t *q) {
    if (!q) return;
    free(q->data);
    free(q->tx_slot);
    q->data = NULL;
    q->tx_slot = NULL;
}

static bool dq_push(ntn_delay_queue_t *q, const void *pdu, uint64_t abs_slot) {
    /* Thread-safe: the gNB writer owns wr, the UE reader owns rd. rd is read
     * with acquire so the overflow check sees the reader's progress; the data
     * write is published by the release store of wr. With cap > delay the
     * writer and reader never touch the same ring cell. */
    uint64_t wr = __atomic_load_n(&q->wr, __ATOMIC_RELAXED);
    uint64_t rd = __atomic_load_n(&q->rd, __ATOMIC_ACQUIRE);
    if (wr - rd >= (uint64_t)q->cap) {
        // Переполнение: выбрасываем самый старый элемент (канал "не успевает")
        fprintf(stderr, "ntn_mac_link: queue overflow, dropping oldest element\n");
        rd++;
        __atomic_store_n(&q->rd, rd, __ATOMIC_RELEASE);
    }
    uint64_t idx = wr % (uint64_t)q->cap;
    q->tx_slot[idx] = abs_slot;
    memcpy((uint8_t *)q->data + idx * q->elem_size, pdu, q->elem_size);
    __atomic_store_n(&q->wr, wr + 1, __ATOMIC_RELEASE);
    return true;
}

// Доставить элемент, если прошло >= delay_slots с момента записи. FIFO.
static bool dq_pop(ntn_delay_queue_t *q, uint64_t cur_abs_slot, int delay_slots, void *out) {
    uint64_t rd = __atomic_load_n(&q->rd, __ATOMIC_RELAXED);
    uint64_t wr = __atomic_load_n(&q->wr, __ATOMIC_ACQUIRE);
    if (rd >= wr) return false;
    uint64_t idx = rd % (uint64_t)q->cap;
    int eff_delay = delay_slots > 0 ? delay_slots : 0;
    if (cur_abs_slot + 1 < q->tx_slot[idx] + (uint64_t)eff_delay + 1)
        return false; // ещё рано
    memcpy(out, (const uint8_t *)q->data + idx * q->elem_size, q->elem_size);
    __atomic_store_n(&q->rd, rd + 1, __ATOMIC_RELEASE);
    return true;
}

int ntn_mac_link_init(ntn_mac_link_t *l, int numerology,
                      double initial_distance_m, double max_distance_m,
                      bool dynamic) {
    memset(l, 0, sizeof(*l));

    l->slot_duration_s = 0.001 / (double)(1 << numerology);
    l->distance_m = initial_distance_m > 0 ? initial_distance_m : 0.0;

    // Задержка в слотах из наклонной дальности (округление вверх).
    // "static" и "dynamic" стартуют с одной геометрии; в dynamic-режиме
    // задержка затем пересчитывается каждый слот по орбите.
    int dyn_slots = (int)ceil(l->distance_m / C_LIGHT / l->slot_duration_s);
    int need = dyn_slots;
    // Глубина под максимум орбиты, ограничиваем разумным пределом
    int max_slots = (int)ceil(max_distance_m / C_LIGHT / l->slot_duration_s);
    if (max_slots < 1) max_slots = 1;
    if (max_slots > 1024) max_slots = 1024; // ограничение памяти
    if (need > max_slots) need = max_slots;
    if (need < 1) need = 1; // минимум 1 слот в кольце

    l->delay_slots = need;
    l->max_delay_slots = max_slots;
    l->dynamic = dynamic;
    l->active = true;

    // Размеры элементов очередей задаются вызывающей стороной (моделью)
    l->dl.elem_size = 0;
    l->ul.elem_size = 0;
    return 0;
}

// Отдельная инициализация очередей (elem_size известен только модели)
int ntn_mac_link_alloc_queues(ntn_mac_link_t *l, size_t dl_elem_size, size_t ul_elem_size) {
    int cap = l->max_delay_slots + 1;
    if (dq_init(&l->dl, dl_elem_size, cap) != 0) return -1;
    if (dq_init(&l->ul, ul_elem_size, cap) != 0) {
        dq_free(&l->dl);
        return -1;
    }
    return 0;
}

void ntn_mac_link_free(ntn_mac_link_t *l) {
    if (!l) return;
    dq_free(&l->dl);
    dq_free(&l->ul);
    l->active = false;
}

void ntn_mac_link_set_ue_position(ntn_mac_link_t *l, double lat_deg, double lon_deg, double alt_km) {
    if (!l) return;
    l->ue_lat_deg = lat_deg;
    l->ue_lon_deg = lon_deg;
    l->ue_alt_km = alt_km;
}

/* Пересчёт задержки по наклонной дальности спутник-UE (координаты в км).
 * Возвращает текущую задержку в слотах. */
int ntn_mac_link_update_distance(ntn_mac_link_t *l,
                                 double sat_x_km, double sat_y_km, double sat_z_km) {
    if (!l || !l->active) return l ? l->delay_slots : 0;

    double lat = DEG2RAD(l->ue_lat_deg);
    double lon = DEG2RAD(l->ue_lon_deg);
    double r = EARTH_RADIUS_KM + l->ue_alt_km;
    double ue_x = r * cos(lat) * cos(lon);
    double ue_y = r * cos(lat) * sin(lon);
    double ue_z = r * sin(lat);

    double dx = sat_x_km - ue_x;
    double dy = sat_y_km - ue_y;
    double dz = sat_z_km - ue_z;
    l->distance_m = sqrt(dx * dx + dy * dy + dz * dz) * 1000.0;

    /* Геометрия (distance_m) обновляется всегда — спутник движется и в
     * static-режиме, и SINR/BLER/логи должны это отражать. Замороженной
     * в static-режиме остаётся только задержка в слотах. */
    if (!l->dynamic)
        return l->delay_slots;

    /* Округление до слота ВВЕРХ (ceil): никогда не доставляем раньше реальной
     * задержки распространения. Согласовано с инициализацией (см. ntn_mac_link_init). */
    const int slots = (int)ceil((l->distance_m / C_LIGHT) / l->slot_duration_s);
    int eff = slots;
    if (eff < 0) eff = 0;
    if (eff > l->max_delay_slots) {
        static bool warned = false;
        if (!warned) {
            fprintf(stderr, "ntn_mac_link: delay %d slots exceeds max %d, clamping\n",
                    eff, l->max_delay_slots);
            warned = true;
        }
        eff = l->max_delay_slots;
    }
    l->delay_slots = eff;
    return eff;
}

bool ntn_mac_dl_push(ntn_mac_link_t *l, const void *pdu, uint64_t abs_slot) {
    if (!ntn_mac_link_active(l)) return false;
    return dq_push(&l->dl, pdu, abs_slot);
}

bool ntn_mac_dl_pop(ntn_mac_link_t *l, uint64_t cur_abs_slot, void *out) {
    if (!ntn_mac_link_active(l)) return false;
    return dq_pop(&l->dl, cur_abs_slot, l->delay_slots, out);
}

bool ntn_mac_ul_push(ntn_mac_link_t *l, const void *pdu, uint64_t abs_slot) {
    if (!ntn_mac_link_active(l)) return false;
    return dq_push(&l->ul, pdu, abs_slot);
}

bool ntn_mac_ul_pop(ntn_mac_link_t *l, uint64_t cur_abs_slot, void *out) {
    if (!ntn_mac_link_active(l)) return false;
    return dq_pop(&l->ul, cur_abs_slot, l->delay_slots, out);
}