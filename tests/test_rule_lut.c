// test_rule_lut.c — юнит-тест бортового правила по таблице поправок δ_m(σ, p*)
// (pred_mcs_rule = 4, ntn_csi_lut_rule_mcs) против точной квадратуры
// (pred_mcs_rule = 2, ntn_csi_risk_mcs).
//
// Сетка параметров: μ ∈ [−6; 12] дБ шаг 0.1 (181 точка), σ ∈ [0.45; 0.74] дБ шаг
// 0.01 (30 точек) — 5430 точек, MCS 0..16, p* ∈ {0.05, 0.10}. Таблица δ —
// src/sim/rule_lut.h / rule_lut_data.c (генератор tools/rule_lut.py), шаг δ
// 0.001 дБ, шаг σ 0.1 дБ с линейной интерполяцией.
//
// Что проверяется:
//   1) расхождения решений LUT и GHQ ≤ 2 % точек;
//   2) LUT не медленнее GHQ: ускорение по «чистой» стоимости правила ≥ 5×;
//   3) fallback при p* вне {0.05, 0.10} (0.07) совпадает с GHQ и считается
//      счётчиком ntn_csi_lut_fallbacks();
//   4) pin BLER, который получает планировщик, равен p* (без квадратуры).
// Дополнительно печатаются байты таблиц и нарушения цели p* (ожидаемый BLER
// выбранного MCS > p* — считается явным вызовом ntn_csi_expected_bler).
//
// Про замер: ntn_csi_*_mcs читают clock_gettime дважды на вызов (n_rule_ns),
// поэтому «сырые» микросекунды включают стоимость самого замера. На фоне
// табличного пути (единицы нс) она доминирует; чтобы сравнение было честным,
// печатаются и raw, и net = raw − калибровка (два чтения часов без правила).
// Проверка 5× — по net (raw печатается для сверки с [CSI pilot]).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "src/sim/ntn_csi.h"
#include "src/sim/ntn_channel.h"
#include "src/sim/rule_lut.h"   /* NTN_RULE_LUT_NP — для печати размера/целей */

#define N_MU     181
#define N_SIG     30
#define N_PTS    (N_MU * N_SIG)   /* 5430 */
#define MCS_MAX   16
#define N_PASS    200

#define MISMATCH_MAX_PCT 2.0
#define SPEEDUP_MIN      5.0

/* Защита от выбрасывания циклов: сумма решений должна «использоваться». */
static double g_sink;

static double mu_at(int i)    { return -6.0 + 0.1 * (double)i; }
static double sigma_at(int j) { return 0.45 + 0.01 * (double)j; }

static double now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec * 1e9 + (double)t.tv_nsec;
}

/* Конфигурация правила: ровно то, что нужно для воспроизведения входа (μ̂, σ̂)
 * без побочных механизмов — корректоры (λ/OLLA) выключены, дрейф нулевой,
 * запас z = 0, σ̂ масштабируется 1.0, задержка горизонта 0. */
static void cfg_init(ntn_csi_cfg_t *cfg, double p)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->pred_mode      = NTN_PRED_EPH_KALMAN;
    cfg->enabled        = true;
    cfg->mcs_rule       = 4;
    cfg->bler_target    = p;
    cfg->margin_z       = 0.0;
    cfg->sigma_scale    = 1.0;
    cfg->ar1_rho        = 1.0;
    cfg->q_db2_per_slot = 0.0;
    cfg->lambda_enabled = false;
    cfg->olla_enabled   = false;
}

static void state_init(ntn_csi_t *st)
{
    memset(st, 0, sizeof(*st));
    st->have_report = true;
}

/* Точка сетки: единственные входы правила — оценка μ̂ и дисперсия σ̂². */
static void state_set(ntn_csi_t *st, double mu, double sigma)
{
    st->x_db  = mu;
    st->p_db2 = sigma * sigma;
}

struct acc {
    long   feasible;    /* точек, где p* достижима (Ē(MCS 0) ≤ p*) */
    long   mismatch;    /* расхождений решений LUT и GHQ */
    long   viol;        /* нарушений цели: Ē(выбранного) > p* */
    long   eb_pin_bad;  /* e_bler_out != p* */
    double sum_abs;     /* Σ|ΔMCS| по всем точкам */
    long   max_abs;
    long   n;
};

static int acc_run(double p, ntn_csi_t *st, const ntn_csi_cfg_t *cfg,
                   struct acc *a)
{
    memset(a, 0, sizeof(*a));
    for (int i = 0; i < N_MU; i++) {
        const double mu = mu_at(i);
        for (int j = 0; j < N_SIG; j++) {
            const double sigma = sigma_at(j);
            state_set(st, mu, sigma);

            double mu_l = 0.0, sig_l = 0.0, eb_l = 0.0;
            double mu_r = 0.0, sig_r = 0.0, eb_r = 0.0;
            const int m_lut = ntn_csi_lut_rule_mcs(st, cfg, 0, MCS_MAX, p,
                                                   &mu_l, &sig_l, &eb_l);
            const int m_ghq = ntn_csi_risk_mcs(st, cfg, 0, MCS_MAX, p,
                                               &mu_r, &sig_r, &eb_r);
            if (m_lut < 0 || m_ghq < 0)
                return 0;   /* вход не подан: тест построен на have_report */

            /* Вход правила обязан совпасть с точкой сетки (иначе сравнение
             * бессмысленно): μ̂ — как задан, σ̂ — из √(p_db2)·1.0. */
            if (fabs(mu_l - mu_r) > 1e-9 || fabs(sig_l - sig_r) > 1e-9)
                return 0;
            if (fabs(eb_l - p) > 1e-12)
                a->eb_pin_bad++;

            const int diff = abs(m_lut - m_ghq);
            a->n++;
            a->sum_abs += (double)diff;
            if (diff > a->max_abs)
                a->max_abs = diff;

            /* Достижимость цели проверяем по Ē(MCS 0) — тем же критерием, что
             * у генератора таблицы: при μ̂ ниже порога ни один MCS не годится,
             * и оба правила законно возвращают 0. */
            const bool feasible = ntn_csi_expected_bler(0, mu, sigma) <= p;
            if (!feasible)
                continue;
            a->feasible++;
            if (m_lut != m_ghq)
                a->mismatch++;
            /* Нарушение цели: ожидаемый BLER ВЫБРАННОГО LUT-схемой MCS выше p*.
             * Для режима 4 e_bler_out = p* по построению, поэтому считаем явно. */
            if (ntn_csi_expected_bler(m_lut, mu, sigma) > p)
                a->viol++;
        }
    }
    return 1;
}

/* мкс/вызов правила на сетке: N_PASS проходов по 5430 точкам. */
static double bench_rule(int rule, double p, ntn_csi_t *st,
                         const ntn_csi_cfg_t *cfg)
{
    const double t0 = now_ns();
    for (int k = 0; k < N_PASS; k++) {
        for (int i = 0; i < N_MU; i++) {
            const double mu = mu_at(i);
            for (int j = 0; j < N_SIG; j++) {
                state_set(st, mu, sigma_at(j));
                const int m = (rule == 4)
                    ? ntn_csi_lut_rule_mcs(st, cfg, 0, MCS_MAX, p,
                                           NULL, NULL, NULL)
                    : ntn_csi_risk_mcs(st, cfg, 0, MCS_MAX, p,
                                       NULL, NULL, NULL);
                g_sink += (double)m;
            }
        }
    }
    const double t1 = now_ns();
    return (t1 - t0) / ((double)N_PTS * (double)N_PASS) / 1000.0;
}

/* Калибровка стоимости замера: те же два чтения CLOCK_MONOTONIC на вызов. */
static double bench_clock_overhead_us(void)
{
    const int n = 200000;
    struct timespec t0, t1;
    const double s0 = now_ns();
    for (int i = 0; i < n; i++) {
        clock_gettime(CLOCK_MONOTONIC, &t0);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        g_sink += (double)(t1.tv_sec - t0.tv_sec) +
                  (double)(t1.tv_nsec - t0.tv_nsec);
    }
    const double s1 = now_ns();
    return (s1 - s0) / (double)n / 1000.0;
}

/* --- Перцентили времени вызова (для §4.7 «промахи дедлайна») ----------------
 * Сэмпл = Δn_rule_ns за ОДИН вызов, т.е. ровно тот измеритель, по которому
 * [CSI pilot] печатает `rule=… calls, X us/call max …`: работа правила плюс
 * два чтения монотонных часов внутри него. Харнесс своих чтений часов не
 * добавляет, поэтому распределение не искажается. max в симуляторе ловит
 * вытеснение ОС планировщиком; p99 бенчмарка — честная характеристика самого
 * правила. Сэмплов ~1 млн (LUT) и ~200 тыс. (GHQ): массивы double + qsort. */
#define N_LAT_LUT       1000000
#define N_LAT_GHQ        200000
#define SLOT_BUDGET_US    125.0   /* бюджет слота при μ=1 (30 кГц), мкс */

static int cmp_double(const void *a, const void *b)
{
    const double x = *(const double *)a, y = *(const double *)b;
    return (x < y) ? -1 : ((x > y) ? 1 : 0);
}

static double *collect_latencies(int rule, double p, int n_target,
                                 ntn_csi_t *st, const ntn_csi_cfg_t *cfg,
                                 int *n_out)
{
    double *s = (double *)malloc(sizeof(double) * (size_t)n_target);
    *n_out = 0;
    if (s == NULL)
        return NULL;
    int n = 0;
    while (n < n_target) {
        for (int i = 0; i < N_MU && n < n_target; i++) {
            const double mu = mu_at(i);
            for (int j = 0; j < N_SIG && n < n_target; j++) {
                state_set(st, mu, sigma_at(j));
                const uint64_t b = st->n_rule_ns;
                const int m = (rule == 4)
                    ? ntn_csi_lut_rule_mcs(st, cfg, 0, MCS_MAX, p,
                                           NULL, NULL, NULL)
                    : ntn_csi_risk_mcs(st, cfg, 0, MCS_MAX, p,
                                       NULL, NULL, NULL);
                g_sink += (double)m;
                s[n++] = (double)(st->n_rule_ns - b) / 1000.0;
            }
        }
    }
    *n_out = n;
    return s;
}

static void print_latencies(const char *name, double *s, int n, double builtin_us)
{
    if (n <= 0) {
        printf("  %-6s нет сэмплов\n", name);
        return;
    }
    double sum = 0.0;
    long over_slot = 0, over_ms = 0;
    for (int i = 0; i < n; i++) {
        sum += s[i];
        if (s[i] > SLOT_BUDGET_US)
            over_slot++;
        if (s[i] > 1000.0)
            over_ms++;
    }
    qsort(s, n, sizeof(double), cmp_double);
    const int i50 = (int)(0.50 * (double)(n - 1) + 0.5);
    const int i90 = (int)(0.90 * (double)(n - 1) + 0.5);
    const int i99 = (int)(0.99 * (double)(n - 1) + 0.5);
    printf("  %-6s n=%7d mean=%7.4f p50=%7.4f p90=%7.4f p99=%7.4f max=%8.4f мкс | "
           "встроенный n_rule_ns/n_rule_calls=%7.4f мкс | >%.0f мкс: %ld, >1000 мкс: %ld\n",
           name, n, sum / (double)n, s[i50], s[i90], s[i99], s[n - 1],
           builtin_us, SLOT_BUDGET_US, over_slot, over_ms);
}

int main(void)
{
    int fail = 0;
    ntn_csi_t *st = (ntn_csi_t *)calloc(1, sizeof(*st));
    if (st == NULL) {
        fprintf(stderr, "test_rule_lut: out of memory\n");
        return 1;
    }
    nr_channel_bler_fast_init();
    state_init(st);

    printf("=== test_rule_lut: правило δ_m(σ,p*) (mcs_rule=4) против GHQ (mcs_rule=2) ===\n");
    printf("сетка: %d μ-точек × %d σ-точек = %d, mcs_max=%d, σ шаг 0.01 дБ\n",
           N_MU, N_SIG, N_PTS, MCS_MAX);
    printf("таблицы δ: %llu байт на %d цели(ей) (uint16 δ + double S*)\n",
           (unsigned long long)ntn_csi_lut_size_bytes(), NTN_RULE_LUT_NP);

    const double p_list[2] = {0.05, 0.10};
    double mismatch_pct[2] = {0.0, 0.0};
    for (int k = 0; k < 2; k++) {
        const double p = p_list[k];
        ntn_csi_cfg_t cfg;
        cfg_init(&cfg, p);
        struct acc a;
        if (!acc_run(p, st, &cfg, &a)) {
            fprintf(stderr, "test_rule_lut: точка с неподанным входом (p*=%.2f)\n", p);
            free(st);
            return 1;
        }
        const double pct_feas = (a.feasible > 0)
                              ? 100.0 * (double)a.mismatch / (double)a.feasible : 0.0;
        const double pct_grid = 100.0 * (double)a.mismatch / (double)a.n;
        mismatch_pct[k] = pct_feas;
        printf("\np*=%.2f: расхождений %ld/%ld — %.4f %% достижимых (%.4f %% всех %ld), "
               "средн |ΔMCS|=%.4f, max=%ld\n",
               p, a.mismatch, a.feasible, pct_feas, pct_grid, a.n,
               a.sum_abs / (double)a.n, a.max_abs);
        printf("         нарушений цели %ld/%ld (%.3f %% достижимых), "
               "pin e_bler != p*: %ld\n",
               a.viol, a.feasible,
               a.feasible ? 100.0 * (double)a.viol / (double)a.feasible : 0.0,
               a.eb_pin_bad);
        if (pct_feas > MISMATCH_MAX_PCT) {
            printf("         FAIL: расхождений больше %.1f %%\n", MISMATCH_MAX_PCT);
            fail = 1;
        }
        if (a.eb_pin_bad != 0) {
            printf("         FAIL: e_bler_out != p* (квадратура в табличном пути?)\n");
            fail = 1;
        }
    }

    /* --- Стоимость: LUT против GHQ (200 проходов по сетке на каждое правило) --- */
    ntn_csi_cfg_t cfg5;
    cfg_init(&cfg5, 0.05);
    const double ovh_us = bench_clock_overhead_us();
    const double lut_raw = bench_rule(4, 0.05, st, &cfg5);
    const double ghq_raw = bench_rule(2, 0.05, st, &cfg5);
    double lut_net = lut_raw - ovh_us;
    double ghq_net = ghq_raw - ovh_us;
    if (lut_net < 0.0) lut_net = 0.0;
    if (ghq_net < 0.0) ghq_net = 0.0;
    const double speedup_net = (lut_net > 0.0) ? ghq_net / lut_net : 1e9;
    const double speedup_raw = (lut_raw > 0.0) ? ghq_raw / lut_raw : 1e9;

    printf("\nстоимость на вызов (сетка × %d проходов):\n", N_PASS);
    printf("  LUT δ: raw %.4f мкс/вызов, net %.4f мкс/вызов (за вычетом замера %.4f)\n",
           lut_raw, lut_net, ovh_us);
    printf("  GHQ:   raw %.4f мкс/вызов, net %.4f мкс/вызов\n", ghq_raw, ghq_net);
    printf("  ускорение: net %.2f×, raw %.2f× (порог %.1f× по net; "
           "raw включает замер, одинаковый для обоих правил)\n",
           speedup_net, speedup_raw, SPEEDUP_MIN);
    if (speedup_net < SPEEDUP_MIN) {
        printf("  FAIL: LUT быстрее GHQ менее чем в %.1f раза (net)\n", SPEEDUP_MIN);
        fail = 1;
    }
    printf("  встроенный счётчик (суммарно за тест, включая проверки точности): "
           "%llu вызовов, %.1f нс/вызов\n",
           (unsigned long long)st->n_rule_calls,
           st->n_rule_calls ? (double)st->n_rule_ns / (double)st->n_rule_calls
                            : 0.0);

    /* --- Перцентили времени вызова: §4.7 «промахи дедлайна» -----------------
     * p99 — характеристика самого правила; max в симуляторе ловит вытеснение
     * ОС, поэтому бюджет слота сравнивается с p99, а не с max. */
    {
        int n_lut = 0, n_ghq = 0;
        uint64_t c0 = st->n_rule_calls, ns0 = st->n_rule_ns;
        double *lat_lut = collect_latencies(4, 0.05, N_LAT_LUT, st, &cfg5, &n_lut);
        const uint64_t c1 = st->n_rule_calls, ns1 = st->n_rule_ns;
        uint64_t c2 = c1, ns2 = ns1;
        double *lat_ghq = collect_latencies(2, 0.05, N_LAT_GHQ, st, &cfg5, &n_ghq);
        c2 = st->n_rule_calls;
        ns2 = st->n_rule_ns;
        const double builtin_lut = (c1 > c0)
            ? (double)(ns1 - ns0) / (double)(c1 - c0) / 1000.0 : 0.0;
        const double builtin_ghq = (c2 > c1)
            ? (double)(ns2 - ns1) / (double)(c2 - c1) / 1000.0 : 0.0;
        printf("\nперцентили времени вызова (сэмпл = Δn_rule_ns за вызов, как в "
               "[CSI pilot]), бюджет слота %.0f мкс:\n", SLOT_BUDGET_US);
        if (lat_lut != NULL)
            print_latencies("LUT δ", lat_lut, n_lut, builtin_lut);
        else
            printf("  LUT δ: не удалось выделить память под сэмплы\n");
        if (lat_ghq != NULL)
            print_latencies("GHQ", lat_ghq, n_ghq, builtin_ghq);
        else
            printf("  GHQ: не удалось выделить память под сэмплы\n");
        free(lat_lut);
        free(lat_ghq);
    }

    /* --- Fallback: p* вне построенных таблиц --- */
    ntn_csi_cfg_t cfg7;
    cfg_init(&cfg7, 0.07);
    const uint64_t fb_before = ntn_csi_lut_fallbacks();
    long fb_mismatch = 0;
    for (int i = 0; i < N_MU; i++) {
        const double mu = mu_at(i);
        for (int j = 0; j < N_SIG; j++) {
            const double sigma = sigma_at(j);
            state_set(st, mu, sigma);
            const int m_lut = ntn_csi_lut_rule_mcs(st, &cfg7, 0, MCS_MAX, 0.07,
                                                   NULL, NULL, NULL);
            const int m_ghq = ntn_csi_risk_mcs(st, &cfg7, 0, MCS_MAX, 0.07,
                                               NULL, NULL, NULL);
            if (m_lut != m_ghq)
                fb_mismatch++;
            g_sink += (double)m_lut;
        }
    }
    const uint64_t fb_used = ntn_csi_lut_fallbacks() - fb_before;
    printf("\nfallback p*=0.07: расхождений с GHQ %ld/%d, счётчик fallback "
           "+%llu (ожидалось +%d)\n",
           fb_mismatch, N_PTS, (unsigned long long)fb_used, N_PTS);
    if (fb_mismatch != 0 || fb_used != (uint64_t)N_PTS) {
        printf("  FAIL: fallback не совпал с GHQ или счётчик не сработал\n");
        fail = 1;
    }

    free(st);
    if (fail) {
        printf("\nИТОГ: FAIL\n");
        return 1;
    }
    printf("\nИТОГ: OK (расхождения p*=0.05: %.2f %%, p*=0.10: %.2f %%; "
           "ускорение LUT %.1f×)\n", mismatch_pct[0], mismatch_pct[1], speedup_net);
    return 0;
}
