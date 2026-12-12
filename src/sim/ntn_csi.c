// ntn_csi.c — Ф0-пилот: честный CSI-контур (задержка + квантование) и
// предиктор состояния канала. См. ntn_csi.h.
#include "ntn_csi.h"
#include "ntn_channel.h"
#include "rule_lut.h"   /* таблицы δ_m(σ,p*) для режима mcs_rule = 4 */
#include "ntn_lstm.h"  /* обучаемый предиктор (pred_mode = lstm) */

#include <math.h>
#include <time.h>   /* clock_gettime для замера бюджета правила */
#include <stdio.h>
#include <stdlib.h> /* getenv/atoi: трасса SIM_CSI_TRACE */
#include <string.h>

static void ntn_csi_trace_row(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                              uint64_t slot, double sinr_geo_db,
                              double sinr_true_db, int delay_slots,
                              int mcs_used);
static int csi_trace_every(const ntn_csi_cfg_t *cfg);

/* --- Квантование SINR -> 4-битный wideband CQI -----------------------------
 * Простая и проверяемая модель: равномерная сетка с шагом NTN_CSI_CQI_STEP_DB
 * (типовой шаг таблицы CQI), центр бина — «то, что видит gNB». Дисперсия
 * квантования для равномерного распределения: step^2/12. */
double ntn_csi_quantize_cqi(double sinr_db, int *cqi_out)
{
    int cqi = (int)floor((sinr_db - NTN_CSI_CQI_MIN_DB) / NTN_CSI_CQI_STEP_DB + 0.5);
    if (cqi < 0)  cqi = 0;
    if (cqi > 15) cqi = 15;
    if (cqi_out)
        *cqi_out = cqi;
    return NTN_CSI_CQI_MIN_DB + (double)cqi * NTN_CSI_CQI_STEP_DB;
}

/* --- Онлайн-корректор порога λ ((19)) ------------------------------ */

/* Детерминированный ГПСЧ (xorshift64*) для розыгрыша исходов TB. */
bool ntn_csi_draw_outcome(ntn_csi_t *csi, double p_err)
{
    if (!csi)
        return false;
    if (csi->fb_rng == 0)
        csi->fb_rng = 0x9E3779B97F4A7C15ull;
    uint64_t x = csi->fb_rng;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    csi->fb_rng = x;
    const double u = (double)((x * 0x2545F4914F6CDD1Dull) >> 32)
                     / ((double)UINT32_MAX + 1.0);
    if (p_err < 0.0) p_err = 0.0;
    if (p_err > 1.0) p_err = 1.0;
    return u < p_err;
}

/* Одно обновление λ: λ_raw ← λ_raw + η·(err − p*), кламп по |λ_raw| ≤ lambda_max.
 * Обновляется «сырой» выход SA; фактически применяемое λ (lambda_db) подтягивает
 * к нему ntn_csi_lambda_slew() со скоростным ограничением. */
static void ntn_csi_lambda_step(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, bool err)
{
    const double p = cfg->bler_target;
    csi->lambda_raw_db += cfg->lambda_eta * ((err ? 1.0 : 0.0) - p);
    if (csi->lambda_raw_db > cfg->lambda_max)
        csi->lambda_raw_db = cfg->lambda_max;
    if (csi->lambda_raw_db < cfg->lambda_min)
        csi->lambda_raw_db = cfg->lambda_min;
}

/* Ограничение скорости изменения ПРИМЕНЯЕМОГО λ (pred_lambda_rate_max_db_per_s):
 * λ_db подтягивается к λ_raw со скоростью не выше rate·dt_s. Знак суммарного
 * дрейфа при этом сохраняется (в отличие от клампа самого λ по слоту, который
 * обрезал шаги «ошибка» и пропускал «успех» → λ уходила к −λ_max при ошибках
 * 20 %). rate ≤ 0 или dt_s ≤ 0 — ограничение выключено (законное legacy-
 * поведение «λ = λ_raw»). */
void ntn_csi_lambda_slew(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, double dt_s)
{
    if (!csi || !cfg || !cfg->lambda_enabled)
        return;
    const double err = csi->lambda_raw_db - csi->lambda_db;
    if (cfg->lambda_rate_max_db_s <= 0.0 || dt_s <= 0.0) {
        csi->lambda_db = csi->lambda_raw_db;
        return;
    }
    const double dmax = cfg->lambda_rate_max_db_s * dt_s;
    if (err > dmax)
        csi->lambda_db += dmax;
    else if (err < -dmax)
        csi->lambda_db -= dmax;
    else
        csi->lambda_db = csi->lambda_raw_db;
}

/* --- Конкурент OLLA: аддитивные шаги вместо градиента ---------------------- */

void ntn_csi_olla_step(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, bool err)
{
    if (!csi || !cfg || !cfg->olla_enabled)
        return;
    /* Классический OLLA: при ошибке смещение растёт на up (осторожнее), при
     * успехе падает на down. Цель p* в шаг не входит — она «зашита» в
     * соотношение шагов Δ_down/Δ_up = p* / (1 − p*), которое обеспечивает
     * равновесие E[O'] = 0 ⇔ E[err] = p*. Обновляется «сырое» смещение
     * (olla_raw_db); применяемое подтягивает ntn_csi_olla_slew — так же, как у λ. */
    if (err) {
        csi->olla_raw_db += cfg->olla_up_db;
        csi->n_olla_up++;
    } else {
        csi->olla_raw_db -= cfg->olla_down_db;
        csi->n_olla_dn++;
    }
    /* Верхний кламп — olla_max_db; нижний — olla_min_db (по умолчанию
     * −olla_max_db, то есть прежнее симметричное поведение). Отдельная
     * опция: olla_min_db = 0 запрещает поднимать MCS на краю дальности. */
    const double lo = (cfg->olla_min_db <= cfg->olla_max_db)
                          ? cfg->olla_min_db : -cfg->olla_max_db;
    if (csi->olla_raw_db > cfg->olla_max_db)
        csi->olla_raw_db = cfg->olla_max_db;
    if (csi->olla_raw_db < lo)
        csi->olla_raw_db = lo;
}

void ntn_csi_olla_counts(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                         int n_ok, int n_err)
{
    if (!csi || !cfg || !cfg->olla_enabled)
        return;
    if (n_ok < 0) n_ok = 0;
    if (n_err < 0) n_err = 0;
    if (n_ok == 0 && n_err == 0)
        return;
    csi->olla_raw_db += cfg->olla_up_db * (double)n_err -
                        cfg->olla_down_db * (double)n_ok;
    csi->n_olla_up += (uint64_t)n_err;
    csi->n_olla_dn += (uint64_t)n_ok;
    const double lo = (cfg->olla_min_db <= cfg->olla_max_db)
                          ? cfg->olla_min_db : -cfg->olla_max_db;
    if (csi->olla_raw_db > cfg->olla_max_db)
        csi->olla_raw_db = cfg->olla_max_db;
    if (csi->olla_raw_db < lo)
        csi->olla_raw_db = lo;
}

void ntn_csi_olla_slew(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, double dt_s)
{
    if (!csi || !cfg || !cfg->olla_enabled)
        return;
    const double err = csi->olla_raw_db - csi->olla_db;
    if (cfg->olla_rate_max_db_s <= 0.0 || dt_s <= 0.0) {
        csi->olla_db = csi->olla_raw_db;
        return;
    }
    const double dmax = cfg->olla_rate_max_db_s * dt_s;
    if (err > dmax)
        csi->olla_db += dmax;
    else if (err < -dmax)
        csi->olla_db -= dmax;
    else
        csi->olla_db = csi->olla_raw_db;
}

double ntn_csi_offset_db(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg)
{
    if (!csi || !cfg)
        return 0.0;
    if (cfg->lambda_enabled)
        return csi->lambda_db;
    if (cfg->olla_enabled) {
        double v = csi->olla_db;
        /* Квантование применённого смещения («стакан» OLLA): сам интегратор
         * остаётся непрерывным, ступенчатым становится только то, что видит
         * правило. Так сравниваются «непрерывный λ» и «квантованный OLLA». */
        if (cfg->olla_quant_db > 0.0)
            v = floor(v / cfg->olla_quant_db + 0.5) * cfg->olla_quant_db;
        return v;
    }
    return 0.0;
}

void ntn_csi_feedback_ul(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, bool err)
{
    if (!csi || !cfg || (!cfg->lambda_enabled && !cfg->olla_enabled))
        return;
    csi->n_ul_fb++;
    if (err)
        csi->n_ul_err++;
    ntn_csi_lambda_step(csi, cfg, err);
    if (!cfg->olla_fb_rlc)
        ntn_csi_olla_step(csi, cfg, err);
}

void ntn_csi_feedback_dl(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, bool err,
                         uint64_t now_slot, uint64_t delay_slots)
{
    if (!csi || !cfg || (!cfg->lambda_enabled && !cfg->olla_enabled))
        return;
    /* В реальном NTN DL-исход доступен только через RLC STATUS (RTT), поэтому
     * ставим его в очередь и применим по наступлении due_slot. */
    const int i = csi->dlfb_wr % NTN_CSI_FB_RING;
    /* due_slot == 0 означает «запись свободна» (слот 0 и так не встречается на
     * практике: первый исход приходит уже после установления соединения).
     * Если же запись занята, т.е. исход ещё НЕ применён, — перезапись это
     * потеря наблюдения: считаем её явно (см. dlfb_dropped в ntn_csi.h). */
    if (csi->dlfb_wr >= NTN_CSI_FB_RING && csi->dlfb[i].due_slot != 0)
        csi->dlfb_dropped++;
    csi->dlfb[i].due_slot = now_slot + (delay_slots > 0 ? delay_slots : 0);
    csi->dlfb[i].err = err ? 1 : 0;
    csi->dlfb_wr++;
}

void ntn_csi_feedback_dl_frac(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                              double err_frac, double weight)
{
    if (!csi || !cfg || !cfg->lambda_enabled || weight <= 0.0)
        return;
    if (err_frac < 0.0)
        err_frac = 0.0;
    if (err_frac > 1.0)
        err_frac = 1.0;
    csi->lambda_raw_db += cfg->lambda_eta * weight * (err_frac - cfg->bler_target);
    if (csi->lambda_raw_db > cfg->lambda_max)
        csi->lambda_raw_db = cfg->lambda_max;
    if (csi->lambda_raw_db < cfg->lambda_min)
        csi->lambda_raw_db = cfg->lambda_min;
    csi->sum_dl_frac += err_frac;
    csi->n_dl_frac++;
}

void ntn_csi_reset(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg)
{
    /* Файл трассы переживает сброс состояния (RLF/re-attach): иначе запись
     * обрывалась бы на каждом повторном подключении UE. Идентификаторы тоже. */
    void *trace_fp = csi->trace_fp;
    const int trace_tried = csi->trace_tried;
    const int trace_gnb = csi->trace_gnb, trace_ue = csi->trace_ue;
    memset(csi, 0, sizeof(*csi));
    csi->trace_fp    = trace_fp;
    csi->trace_tried = trace_tried;
    csi->trace_gnb   = trace_gnb;
    csi->trace_ue    = trace_ue;
    /* Стартовое смещение конкурента OLLA (ключ pred_olla_init_db): ненулевой
     * старт сокращает переходный процесс, когда начальная рабочая точка далека
     * от равновесия. λ (градиент) стартует с нуля — как в прогонах Ф5/Ф8. */
    csi->olla_raw_db = (cfg != NULL) ? cfg->olla_init_db : 0.0;
    if (cfg != NULL) {
        const double lo = (cfg->olla_min_db <= cfg->olla_max_db)
                              ? cfg->olla_min_db : -cfg->olla_max_db;
        if (csi->olla_raw_db > cfg->olla_max_db)
            csi->olla_raw_db = cfg->olla_max_db;
        if (csi->olla_raw_db < lo)
            csi->olla_raw_db = lo;
    }
    csi->olla_db     = csi->olla_raw_db;
    /* Начальная неопределённость 36 дБ^2 (sigma = 6 дБ): «состояние неизвестно».
     * До первого доставленного отчёта (have_report == false) планировщик
     * продолжает использовать прежний источник BLER — это нужно, чтобы RA и
     * первичная адаптация MCS работали как раньше. */
    csi->p_db2 = 36.0;
}

/* Заявленная правилу σ̂ (СКО ошибки прогноза SINR) с масштабом cfg->sigma_scale.
 * 1.0 — нейтрально; 0.5/2.0 — абляция «σ̂ × {0.5, 2}»:
 * правило видит смещённую оценку неопределённости, а фактическая ошибка прогноза
 * (RMSE) измеряется отдельно по истинному SINR и остаётся честной. */
static inline double csi_sigma_scaled(const ntn_csi_cfg_t *cfg, double var)
{
    const double s = (cfg && cfg->sigma_scale > 0.0) ? cfg->sigma_scale : 1.0;
    return sqrt(var) * s;
}

/* Вход замкнутого правила (μ, σ̂) «на одном входе» для всех вариантов.
 * Обучаемый предиктор (NTN_PRED_LSTM) отдаёт кэш сети, остальные режимы —
 * Калман/эфемеридный дрейф. Корректор (λ/OLLA) в этот вход НЕ входит:
 * вызывающий применяет его сам, как и раньше. */
static void csi_rule_input(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                           int h, double *mu_out, double *sigma_out)
{
    if (cfg->pred_mode == NTN_PRED_LSTM) {
        if (!csi->lstm_have) {
            *mu_out = csi->sinr_geo_now_db - csi->interfer_db_grant;
            *sigma_out = 0.0;
            return;
        }
        *mu_out = csi->sinr_geo_now_db + (double)csi->lstm_mu
                  - csi->interfer_db_grant;
        double s = (double)csi->lstm_sigma;
        if (cfg->sigma_scale > 0.0)
            s *= cfg->sigma_scale;
        *sigma_out = s;
        return;
    }
    double mu = csi->x_db - csi->interfer_db_grant;
    if (cfg->pred_mode >= NTN_PRED_EPH)
        mu += csi->drift_db_per_slot * (double)h;
    double var = csi->p_db2 + cfg->q_db2_per_slot * (double)h;
    if (var < 0.0)
        var = 0.0;
    *mu_out = mu;
    *sigma_out = csi_sigma_scaled(cfg, var);
}

double ntn_csi_sinr_for_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                            int delay_slots, double *sigma_out)
{
    if (sigma_out)
        *sigma_out = 0.0;
    if (!csi || !cfg || !cfg->enabled || !csi->have_report)
        return csi ? csi->x_db : 0.0;

    /* Обучаемый предиктор: кэшированный (μ̂, σ̂) сети. μ̂ — остаток над базой
     * geo_now; абсолютный прогноз = geo_now + μ̂. До заполнения окна K сэмплов —
     * откат на чистую геометрию. */
    if (cfg->pred_mode == NTN_PRED_LSTM) {
        if (!csi->lstm_have) {
            if (sigma_out)
                *sigma_out = 0.0;
            return csi->sinr_geo_now_db - csi->interfer_db_grant
                   - ntn_csi_offset_db(csi, cfg);
        }
        double base = csi->sinr_geo_now_db + (double)csi->lstm_mu
                      - csi->interfer_db_grant;
        base -= ntn_csi_offset_db(csi, cfg);
        double sigma = (double)csi->lstm_sigma;
        if (cfg->sigma_scale > 0.0)
            sigma *= cfg->sigma_scale;
        if (sigma_out)
            *sigma_out = sigma;
        return base - cfg->margin_z * sigma;
    }

    const int h = (delay_slots > 0) ? delay_slots : 0;
    double base = csi->x_db - csi->interfer_db_grant;   /* I7: помеха гранта */
    double var  = csi->p_db2 + cfg->q_db2_per_slot * (double)h;

    if (cfg->pred_mode >= NTN_PRED_EPH) {
        /* Эфемеридный дрейф — детерминированная часть прогноза на горизонт
         * действия гранта (now + delay_slots). */
        base += csi->drift_db_per_slot * (double)h;
    }
    if (var < 0.0)
        var = 0.0;

    /* Применяемое смещение прогноза: λ (стохастический градиент) либо OLLA
     * (аддитивные шаги). Оба корректора занимают ОДНО место (см.
     * ntn_csi_offset_db), поэтому и запас z·σ̂ (здесь), и риск-правило (ниже)
     * сдвигаются одинаково — сравнение «правило × корректор» корректно. */
    base -= ntn_csi_offset_db(csi, cfg);

    const double sigma = csi_sigma_scaled(cfg, var);
    if (sigma_out)
        *sigma_out = sigma;
    /* Оптимальный консерватизм: запас в sigma (z_{1-eps} вынесен в конфиг). */
    return base - cfg->margin_z * sigma;
}

/* --- Ожидаемый BLER и правило «риска» (R2') -------------------------------- */

/* Точки/веса 5-точечной квадратуры Гаусса–Эрмита (веса даны для ∫e^{-x²}f dx,
 * сумма = sqrt(pi)). */
static const double CSI_GH_X[5] = {-2.0201828704560856, -0.9585724646138185,
                                    0.0,
                                    0.9585724646138185, 2.0201828704560856};
static const double CSI_GH_W[5] = {0.019953242059045913, 0.39361932315224116,
                                   0.94530872048294190, 0.39361932315224116,
                                   0.019953242059045913};

/* Логистическая BLER-модель стенда (без клампа — нужна для усреднения). */
static inline double csi_bler_logistic(double sinr_db, int mcs)
{
    if (mcs < 0) mcs = 0;
    if (mcs >= NR_NUM_MCS) mcs = NR_NUM_MCS - 1;
    const double x = (sinr_db - NR_CHANNEL_SINR50_DB(mcs)) * NR_CHANNEL_SLOPE_DB(mcs);
    if (x > 40.0)  return NR_CHANNEL_BLER_MIN;   /* защита от переполнения */
    if (x < -40.0) return NR_CHANNEL_BLER_MAX;
    return 1.0 / (1.0 + exp(x));
}

double ntn_csi_expected_bler(int mcs, double mu_db, double sigma_db)
{
    if (sigma_db <= 0.0)
        return csi_bler_logistic(mu_db, mcs);
    const double s = sigma_db * M_SQRT2;
    double acc = 0.0;
    for (int i = 0; i < 5; i++)
        acc += CSI_GH_W[i] * csi_bler_logistic(mu_db + s * CSI_GH_X[i], mcs);
    acc /= sqrt(M_PI);
    if (acc < NR_CHANNEL_BLER_MIN) acc = NR_CHANNEL_BLER_MIN;
    if (acc > NR_CHANNEL_BLER_MAX) acc = NR_CHANNEL_BLER_MAX;
    return acc;
}

int ntn_csi_risk_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                     int delay_slots, int mcs_max, double p_target,
                     double *mu_out, double *sigma_out, double *e_bler_out)
{
    if (mu_out)     *mu_out = 0.0;
    if (sigma_out)  *sigma_out = 0.0;
    if (e_bler_out) *e_bler_out = 0.0;
    if (!csi || !cfg || !csi->have_report)
        return -1;

    const int h = (delay_slots > 0) ? delay_slots : 0;
    double mu, sigma;
    csi_rule_input(csi, cfg, h, &mu, &sigma);
    /* Корректор (λ или OLLA): сдвигаем прогноз (положительное значение =
     * осторожнее), чтобы долгосрочная частота ошибок сходилась к цели p* при
     * неизвестной истинной кривой BLER. */
    mu -= ntn_csi_offset_db(csi, cfg);

    const double p = (p_target > 0.0 && p_target < 1.0) ? p_target : 0.05;
    if (mcs_max > NR_NUM_MCS - 1)
        mcs_max = NR_NUM_MCS - 1;

    /* Бюджет вычислений: замеряем стоимость самого решения —
     * это (а) квадратура ожидаемого BLER и (б) бинарный поиск по MCS. Именно
     * эта величина нужна бортовому gNB, чтобы оценить, тянет ли CPU полный
     * обход по всем UE в слоте. */
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    /* E_mcs монотонен по MCS — бинарный поиск по 29 значениям (≤5 итераций). */
    int lo = 0, hi = mcs_max, best = -1;
    while (lo <= hi) {
        const int mid = (lo + hi) / 2;
        if (ntn_csi_expected_bler(mid, mu, sigma) <= p) {
            best = mid;
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    if (best < 0) best = 0;

    if (csi) {
        clock_gettime(CLOCK_MONOTONIC, &t1);
        int64_t dt_ns = (int64_t)((t1.tv_sec - t0.tv_sec) * 1000000000ll +
                                  (t1.tv_nsec - t0.tv_nsec));
        if (dt_ns < 0)
            dt_ns = 0; /* защита от ухода монотонных часов */
        ntn_csi_t *nc = (ntn_csi_t *)csi;
        nc->n_rule_calls++;
        nc->n_rule_ns += (uint64_t)dt_ns;
        if ((uint64_t)dt_ns > nc->n_rule_max_ns)
            nc->n_rule_max_ns = (uint64_t)dt_ns;
    }

    if (mu_out)     *mu_out = mu;
    if (sigma_out)  *sigma_out = sigma;
    if (e_bler_out) *e_bler_out = ntn_csi_expected_bler(best, mu, sigma);
    return best;
}

/* --- Табличный вариант правила R2′ ----------------------
 * Стоимость точного правила (квадратура + бинарный поиск) для
 * бортового gNB недопустима при обходе всех UE каждый слот, поэтому тот же
 * критерий E[BLER(mcs)] ≤ p* применяется через оффлайн-таблицу MCS*(μ, σ) на
 * сетке (шаг μ 0.5 дБ, шаг σ 1/16 дБ, σ ≤ 6 дБ). Таблица строится ТЕМ ЖЕ
 * критерием (тот же ntn_csi_expected_bler), поэтому различия возможны только
 * из-за округления аргументов до узла сетки. В рантайме — два деления, два
 * clamp'а и чтение байта: трансцендентных функций нет. */
#define NTN_CSI_LUT_MU_MIN   (-10.0)
#define NTN_CSI_LUT_MU_MAX   (30.0)
#define NTN_CSI_LUT_MU_STEP  (0.5)
#define NTN_CSI_LUT_SIG_MAX  (6.0)
#define NTN_CSI_LUT_SIG_STEP (0.0625)
#define NTN_CSI_LUT_NMU \
    ((int)((NTN_CSI_LUT_MU_MAX - NTN_CSI_LUT_MU_MIN) / NTN_CSI_LUT_MU_STEP) + 1)
#define NTN_CSI_LUT_NSIG ((int)(NTN_CSI_LUT_SIG_MAX / NTN_CSI_LUT_SIG_STEP) + 1)

static int8_t   g_csi_lut[NTN_CSI_LUT_NMU * NTN_CSI_LUT_NSIG];
static double   g_csi_lut_p = -1.0;
static uint64_t g_csi_lut_build_us;

uint64_t ntn_csi_lut_build_us(void)
{
    return g_csi_lut_build_us;
}

/* Точный выбор MCS по ожидаемому BLER (используется при построении таблицы). */
static int csi_risk_mcs_exact(double mu, double sigma, int mcs_max, double p)
{
    int lo = 0, hi = mcs_max, best = -1;
    while (lo <= hi) {
        const int mid = (lo + hi) / 2;
        if (ntn_csi_expected_bler(mid, mu, sigma) <= p) {
            best = mid;
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return (best < 0) ? 0 : best;
}

static void csi_risk_table_build(double p)
{
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int i = 0; i < NTN_CSI_LUT_NMU; i++) {
        const double mu = NTN_CSI_LUT_MU_MIN + (double)i * NTN_CSI_LUT_MU_STEP;
        for (int j = 0; j < NTN_CSI_LUT_NSIG; j++) {
            const double sg = (double)j * NTN_CSI_LUT_SIG_STEP;
            g_csi_lut[i * NTN_CSI_LUT_NSIG + j] =
                (int8_t)csi_risk_mcs_exact(mu, sg, NR_NUM_MCS - 1, p);
        }
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    g_csi_lut_build_us =
        (uint64_t)((t1.tv_sec - t0.tv_sec) * 1000000ll +
                   (t1.tv_nsec - t0.tv_nsec) / 1000ll);
    g_csi_lut_p = p;
}

int ntn_csi_risk_mcs_table(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                           int delay_slots, int mcs_max, double p_target,
                           double *mu_out, double *sigma_out, double *e_bler_out)
{
    if (mu_out)     *mu_out = 0.0;
    if (sigma_out)  *sigma_out = 0.0;
    if (e_bler_out) *e_bler_out = 0.0;
    if (!csi || !cfg || !csi->have_report)
        return -1;

    /* Прогноз и σ — ровно те же, что у точного правила: таблица подменяет
     * только способ решения неравенства E[BLER(mcs)] ≤ p*. */
    const int h = (delay_slots > 0) ? delay_slots : 0;
    double mu, sigma;
    csi_rule_input(csi, cfg, h, &mu, &sigma);
    mu -= ntn_csi_offset_db(csi, cfg);
    const double p = (p_target > 0.0 && p_target < 1.0) ? p_target : 0.05;

    /* Построение — вне замеряемого участка (ленивое, один раз на p*). */
    if (p != g_csi_lut_p)
        csi_risk_table_build(p);

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    int i = (int)((mu - NTN_CSI_LUT_MU_MIN) / NTN_CSI_LUT_MU_STEP + 0.5);
    int j = (int)(sigma / NTN_CSI_LUT_SIG_STEP + 0.5);
    if (i < 0) i = 0;
    if (i > NTN_CSI_LUT_NMU - 1) i = NTN_CSI_LUT_NMU - 1;
    if (j < 0) j = 0;
    if (j > NTN_CSI_LUT_NSIG - 1) j = NTN_CSI_LUT_NSIG - 1;
    int best = (int)g_csi_lut[i * NTN_CSI_LUT_NSIG + j];
    if (mcs_max > NR_NUM_MCS - 1)
        mcs_max = NR_NUM_MCS - 1;
    if (best > mcs_max)
        best = mcs_max;

    if (csi) {
        clock_gettime(CLOCK_MONOTONIC, &t1);
        int64_t dt_ns = (int64_t)((t1.tv_sec - t0.tv_sec) * 1000000000ll +
                                  (t1.tv_nsec - t0.tv_nsec));
        if (dt_ns < 0)
            dt_ns = 0; /* защита от ухода монотонных часов */
        ntn_csi_t *nc = (ntn_csi_t *)csi;
        nc->n_rule_calls++;
        nc->n_rule_ns += (uint64_t)dt_ns;
        if ((uint64_t)dt_ns > nc->n_rule_max_ns)
            nc->n_rule_max_ns = (uint64_t)dt_ns;
    }

    if (mu_out)     *mu_out = mu;
    if (sigma_out)  *sigma_out = sigma;
    if (e_bler_out) *e_bler_out = ntn_csi_expected_bler(best, mu, sigma);
    return best;
}

/* --- Бортовое правило по таблице поправок δ_m(σ, p*): mcs_rule = 4 ---------
 * Критерий E[BLER(m; μ, σ)] ≤ p* эквивалентен пороговому правилу
 *   S*(m,p*) ≤ μ − δ_m(σ),  δ_m(σ) = μ*(m,σ) − S*(m,p*),
 * где μ* — корень Ē(m; μ, σ) = p*. Таблица (src/sim/rule_lut.h,
 * rule_lut_data.c) построена офлайн тем же GHQ, поэтому расхождения с точным
 * правилом — только от дискретизации по σ (шаг 0.1 дБ, линейная интерполяция)
 * и квантования δ (0.001 дБ). В рантайме: одно деление на индекс σ, два
 * умножения на MCS, 29 сравнений, ни одной трансцендентной функции. */
static uint64_t g_lut_fallbacks;   /* счётчик уходов в точную квадратуру */

uint64_t ntn_csi_lut_size_bytes(void)
{
    /* NMCS·NSIG·sizeof(uint16_t) — δ; NMCS·sizeof(double) — пороги S*, на p*. */
    return (uint64_t)NTN_RULE_LUT_NP *
           ((uint64_t)NTN_RULE_LUT_NMCS * (uint64_t)NTN_RULE_LUT_NSIG *
                (uint64_t)sizeof(uint16_t) +
            (uint64_t)NTN_RULE_LUT_NMCS * (uint64_t)sizeof(double));
}

uint64_t ntn_csi_lut_fallbacks(void)
{
    return g_lut_fallbacks;
}

int ntn_csi_lut_rule_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                         int delay_slots, int mcs_max, double p_target,
                         double *mu_out, double *sigma_out, double *e_bler_out)
{
    if (mu_out)     *mu_out = 0.0;
    if (sigma_out)  *sigma_out = 0.0;
    if (e_bler_out) *e_bler_out = 0.0;
    if (!csi || !cfg || !csi->have_report)
        return -1;

    /* Прогноз и σ — ровно те же, что у точного правила (ntn_csi_risk_mcs) и у
     * табличного варианта mcs_rule=3: таблица подменяет только способ решения
     * неравенства, поэтому сравнение бюджетов идёт «на одном входе». */
    const int h = (delay_slots > 0) ? delay_slots : 0;
    double mu, sigma;
    csi_rule_input(csi, cfg, h, &mu, &sigma);
    /* Корректор (λ или OLLA): сдвигаем прогноз так же, как в risk_mcs. */
    mu -= ntn_csi_offset_db(csi, cfg);

    /* Таблица есть только для построенных офлайн p*; попадание проверяем по
     * собственному p_target таблицы (а не по литералу), чтобы связь
     * «p* ↔ таблица» не расходилась после перегенерации rule_lut_data.c. */
    const ntn_rule_lut_t *tb = NULL;
    for (int j = 0; j < NTN_RULE_LUT_NP; j++) {
        if (fabs(p_target - ntn_rule_lut_tables[j].p_target) <= 1e-9) {
            tb = &ntn_rule_lut_tables[j];
            break;
        }
    }
    if (tb == NULL) {
        /* p* вне построенных таблиц: не подменяем критерий молча — честный
         * fallback на точную квадратуру (дороже, семантика та же). */
        g_lut_fallbacks++;
        return ntn_csi_risk_mcs(csi, cfg, delay_slots, mcs_max, p_target,
                                mu_out, sigma_out, e_bler_out);
    }

    if (mcs_max > NTN_RULE_LUT_NMCS - 1)
        mcs_max = NTN_RULE_LUT_NMCS - 1;
    if (mcs_max > NR_NUM_MCS - 1)
        mcs_max = NR_NUM_MCS - 1;

    /* Бюджет вычислений: замер так же, как в ntn_csi_risk_mcs (наносекунды;
     * микросекундного разрешения табличному пути не хватает). */
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    /* σ -> позиция в таблице: j0 = floor(σ/шаг), δ линейно между j0 и j0+1.
     * Дробная часть сразу переводится в дБ (квант δ), чтобы на каждый MCS
     * осталось одно умножение и одно сложение. */
    double fj = sigma / NTN_RULE_LUT_SIG_STEP;
    if (fj < 0.0)
        fj = 0.0;
    if (fj > (double)(NTN_RULE_LUT_NSIG - 1))
        fj = (double)(NTN_RULE_LUT_NSIG - 1);
    const int j0 = (int)fj;
    const int j1 = (j0 + 1 < NTN_RULE_LUT_NSIG) ? (j0 + 1) : (NTN_RULE_LUT_NSIG - 1);
    const double tq = (fj - (double)j0) * NTN_RULE_LUT_DELTA_QUANT;
    const double *s_star = tb->s_star;

    /* m* = max{ m ≤ mcs_max : S*(m,p*) ≤ μ − δ_m(σ̂) }: перебор по возрастанию,
     * побеждает последнее подходящее; ни одного — MCS 0 (как и у risk_mcs).
     * δ_m(σ) интерполируется по σ (столбцы j0/j1 строки m таблицы [m][j]);
     * δ хранится в квантах NTN_RULE_LUT_DELTA_QUANT, поэтому целая часть
     * переводится в дБ, а дробная уже в дБ (tq). */
    int best = 0;
    for (int m = 0; m <= mcs_max; m++) {
        const uint16_t *row = tb->delta[m];
        const double d = NTN_RULE_LUT_DELTA_QUANT * (double)row[j0] +
                         tq * ((double)row[j1] - (double)row[j0]);
        if (mu - d >= s_star[m])
            best = m;
    }

    clock_gettime(CLOCK_MONOTONIC, &t1);
    int64_t dt_ns = (int64_t)((t1.tv_sec - t0.tv_sec) * 1000000000ll +
                              (t1.tv_nsec - t0.tv_nsec));
    if (dt_ns < 0)
        dt_ns = 0; /* защита от ухода монотонных часов */
    ntn_csi_t *nc = (ntn_csi_t *)csi;
    nc->n_rule_calls++;
    nc->n_rule_ns += (uint64_t)dt_ns;
    if ((uint64_t)dt_ns > nc->n_rule_max_ns)
        nc->n_rule_max_ns = (uint64_t)dt_ns;

    if (mu_out)     *mu_out = mu;
    if (sigma_out)  *sigma_out = sigma;
    /* Планшет планировщика (channel_bler_*): по построению Ē = p*, квадратуру
     * ради этого значения считать не нужно. */
    if (e_bler_out) *e_bler_out = p_target;
    return best;
}

/* Замкнутое правило выбора MCS под целевой BLER (R2). См. ntn_csi.h.
 * S*(mcs,p*) получается точной инверсией логистической модели стенда:
 *   BLER(S) = 1/(1+exp(slope·(S − SINR50)))  ⇒  BLER(S*) = p*  при
 *   S* = SINR50 + ln((1−p*)/p*)/slope.
 * Вклад неопределённости — детерминированный запас z·σ̂ (оптимальный
 * консерватизм): чем хуже прогноз, тем ниже выбираемый MCS.
 * Онлайн-корректор порога λ (19) вычитается здесь так же, как в
 * ntn_csi_sinr_for_mcs() и ntn_csi_risk_mcs(): гарантия p* не должна зависеть
 * от выбранного правила (раньше R2 игнорировал λ, и при включённом корректоре
 * два правила давали систематически разные MCS на одном и том же канале). */
int ntn_csi_goodput_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                        int delay_slots, int mcs_max, double p_target,
                        double *mu_out, double *sigma_out, double *e_bler_out)
{
    if (mu_out)     *mu_out = 0.0;
    if (sigma_out)  *sigma_out = 0.0;
    if (e_bler_out) *e_bler_out = 0.0;
    if (!csi || !cfg || !csi->have_report)
        return -1;

    const int h = (delay_slots > 0) ? delay_slots : 0;
    double mu, sigma;
    csi_rule_input(csi, cfg, h, &mu, &sigma);
    mu -= ntn_csi_offset_db(csi, cfg);

    if (mcs_max > NR_NUM_MCS - 1)
        mcs_max = NR_NUM_MCS - 1;
    const double p_cap = (p_target > 0.0 && p_target < 1.0) ? p_target : 0.05;
    const double p_max = 3.0 * p_cap;   /* потолок: не выше 3·p* */

    int best = 0;
    double best_gp = -1.0, best_eb = 1.0;
    for (int m = 0; m <= mcs_max; m++) {
        const double eb = ntn_csi_expected_bler(m, mu, sigma);
        if (eb > p_max)
            break;   /* E[BLER] монотонна по m: дальше только хуже */
        const double se = (double)NR_CHANNEL_MCS_QM(m)
                        * (double)NR_CHANNEL_MCS_RATE(m) / 1024.0;
        const double gp = (1.0 - eb) * se;
        if (gp > best_gp) {
            best_gp = gp;
            best = m;
            best_eb = eb;
        }
    }

    if (mu_out)     *mu_out = mu;
    if (sigma_out)  *sigma_out = sigma;
    if (e_bler_out) *e_bler_out = best_eb;
    return best;
}

int ntn_csi_predictive_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                           int delay_slots, int mcs_max,
                           double *sinr_used_out, double *sigma_out)
{
    if (sinr_used_out)
        *sinr_used_out = 0.0;
    if (sigma_out)
        *sigma_out = 0.0;
    if (!csi || !cfg || !csi->have_report)
        return -1;

    const int h = (delay_slots > 0) ? delay_slots : 0;
    double sinr_hat, sigma;
    csi_rule_input(csi, cfg, h, &sinr_hat, &sigma);
    const double s_eff = sinr_hat - cfg->margin_z * sigma -
                         (cfg->lambda_enabled ? csi->lambda_db : 0.0);

    const double p = (cfg->bler_target > 0.0 && cfg->bler_target < 1.0)
                   ? cfg->bler_target : 0.05;
    const double thresh = log((1.0 - p) / p);   /* > 0 при p* < 0.5 */

    int best = 0;
    if (mcs_max > NR_NUM_MCS - 1)
        mcs_max = NR_NUM_MCS - 1;
    for (int mcs = 0; mcs <= mcs_max; mcs++) {
        const double s_star = NR_CHANNEL_SINR50_DB(mcs) +
                              thresh / NR_CHANNEL_SLOPE_DB(mcs);
        if (s_star <= s_eff)
            best = mcs;
    }

    if (sinr_used_out)
        *sinr_used_out = sinr_hat;
    if (sigma_out)
        *sigma_out = sigma;
    return best;
}

void ntn_csi_tick(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                  uint64_t slot, int dt_slots,
                  double sinr_geo_db, double sinr_true_db, int delay_slots,
                  int mcs_used, int qm, double rate)
{
    if (!csi || !cfg || !cfg->enabled)
        return;
    if (dt_slots < 1)
        dt_slots = 1;

    csi->sinr_geo_now_db = sinr_geo_db;

    /* 1. Качество прогноза: сравниваем предсказание, сделанное слотом ранее,
     *    с истинным SINR текущего слота (RMSE и смещение). */
    if (csi->have_pred) {
        const double e = csi->pred_for_slot_db - sinr_true_db;
        csi->n_pred++;
        csi->sse  += e * e;
        csi->bias += e;
    }

    /* 2. Детерминированный дрейф из эфемерид (дБ/слот). gNB знает эфемериды и
     *    координаты UE, поэтому эту часть прогноза вычисляет сам. */
    csi->drift_db_per_slot = csi->have_prev_geo
                           ? (sinr_geo_db - csi->prev_geo_db) / (double)dt_slots
                           : 0.0;

    /* 3. Predict: базовая траектория (эфемериды) + возврат ОСТАТКА к нулю
     *    (AR(1) с rho = exp(-T_slot/tau_corr), если задан) + диффузия процесса.
     *    Состояние — отклонение от геометрии dev_db = x − sinr_geo:
     *    геометрию gNB знает по эфемеридам аналитически, поэтому из прогноза она
     *    вычитается ДО фильтра, и остаток остаётся гауссовым. Дрейф траектории
     *    (drift_db_per_slot) в состояние больше не добавляется — он уже содержится
     *    в sinr_geo текущего слота, а на горизонте гранта добавляется в решении
     *    (ntn_csi_sinr_for_mcs / risk / lut / predictive) и в трассе. Раньше
     *    состояние считалось случайным блужданием по абсолютному SINR (rho = 1) —
     *    это недооценивало sigma при сцинтилляции с малым временем корреляции. */
    if (cfg->pred_mode >= NTN_PRED_EPH) {
        const double rho = (cfg->ar1_rho > 0.0 && cfg->ar1_rho <= 1.0)
                         ? cfg->ar1_rho : 1.0;
        csi->dev_db *= rho;
        csi->x_db    = sinr_geo_db + csi->dev_db;
        csi->p_db2  += cfg->q_db2_per_slot * (double)dt_slots;
    }

    csi->prev_geo_db   = sinr_geo_db;
    csi->have_prev_geo = true;

    /* 3.5. Отложенная обратная связь DL: применяем исходы, чей срок наступил
     * (в NTN ACK/NACK «по ТБ» нет — STATUS приходит через RTT, см. (19б)).
     * Розыгрыш исхода делается на стороне модели (ntn_csi_draw_outcome) по
     * ФАКТИЧЕСКОЙ вероятности ошибки, т.е. gNB видит только сам исход. */
    if (cfg->lambda_enabled && csi->dlfb_wr > 0) {
        const int have = (csi->dlfb_wr < NTN_CSI_FB_RING) ? csi->dlfb_wr : NTN_CSI_FB_RING;
        for (int k = 0; k < have; k++) {
            const int i = (csi->dlfb_wr - 1 - k + NTN_CSI_FB_RING * 2) % NTN_CSI_FB_RING;
            if (csi->dlfb[i].due_slot == 0 || csi->dlfb[i].due_slot > slot)
                continue;
            const bool err = csi->dlfb[i].err != 0;
            csi->n_dl_fb++;
            if (err)
                csi->n_dl_err++;
            ntn_csi_lambda_step(csi, cfg, err);
            csi->dlfb[i].due_slot = 0;   /* применено */
        }
    }

    /* 4. Отчёт UE: генерация (квантование 4-битного CQI) ... */
    if (cfg->report_period_slots <= 0 ||
        (slot % (uint64_t)cfg->report_period_slots) == 0) {
        int cqi = 0;
        const double z = ntn_csi_quantize_cqi(sinr_true_db, &cqi);
        csi->ring_db[csi->ring_wr]      = z;
        /* база остатка на момент измерения: нужна для инновации по остатку */
        csi->ring_geo_db[csi->ring_wr]  = sinr_geo_db;
        csi->ring_slot[csi->ring_wr]    = slot;
        csi->ring_wr = (csi->ring_wr + 1) % NTN_CSI_RING;
        if (csi->ring_n < NTN_CSI_RING)
            csi->ring_n++;
    }

    /* ... и доставка: всё, что «долетело» (возраст >= delay_slots). */
    while (csi->ring_n > 0) {
        const int idx = (csi->ring_wr - csi->ring_n + NTN_CSI_RING) % NTN_CSI_RING;
        const uint64_t s = csi->ring_slot[idx];
        if (slot < s + (uint64_t)((delay_slots > 0) ? delay_slots : 0))
            break;                     /* отчёт ещё в пути */
        const double z   = csi->ring_db[idx];
        const double age = (double)(slot - s);
        csi->ring_n--;

        if (cfg->pred_mode == NTN_PRED_HOLD) {
            /* hold-last: доверяем только отчёту; его дисперсия = квантование. */
            csi->x_db  = z;
            csi->p_db2 = cfg->r_quant_db2;
            csi->dev_db = csi->x_db - sinr_geo_db;   /* остаток относительно базы */
        } else if (cfg->pred_mode == NTN_PRED_EPH) {
            /* Только эфемеридный дрейф, без фильтра остатка. */
            csi->x_db  = z + csi->drift_db_per_slot * age;
            csi->p_db2 = cfg->r_quant_db2 + cfg->q_db2_per_slot * age;
            csi->dev_db = csi->x_db - sinr_geo_db;   /* остаток относительно базы */
        } else if (cfg->pred_mode == NTN_PRED_OFF) {
            /* Без прогноза: доверяем последнему доставленному отчёту, фильтра
             * Калмана НЕТ (раньше ветка else ловила и OFF, т.е. Калман работал
             * даже при pred_mode=off). Дисперсия — квантование + диффузия. */
            csi->x_db   = z;
            csi->p_db2  = cfg->r_quant_db2 + cfg->q_db2_per_slot * age;
            csi->dev_db = csi->x_db - sinr_geo_db;
        } else {
            /* Калман на ОСТАТКЕ (K1). Задержанное измерение обрабатывается
             * корректно: к дисперсии измерения добавляется неопределённость,
             * накопленная процессом за время «в пути» (для процесса
             * x_{k+1} = x_k + u + w это эквивалент out-of-sequence update).
             * Инновация берётся по остатку: предсказание отчёта = геометрия
             * момента измерения + текущий остаток. Так дрейф траектории не
             * «уезжает» в состояние: геометрия известна по эфемеридам точно. */
            const double r_eff   = cfg->r_quant_db2 + cfg->q_db2_per_slot * age;
            const double p_prior = csi->p_db2 + cfg->q_db2_per_slot * age;
            const double K       = p_prior / (p_prior + r_eff);
            csi->dev_db += K * (z - (csi->ring_geo_db[idx] + csi->dev_db));
            csi->x_db    = sinr_geo_db + csi->dev_db;
            csi->p_db2   = (1.0 - K) * p_prior;
        }
        csi->have_report = true;
        csi->have_last_report = true;
        csi->last_report_slot = s;
        csi->trace_last_rx_db   = z;   /* для трассы SIM_CSI_TRACE */
        csi->trace_last_rx_slot = s;
        csi->sum_age += age;
        csi->n_age++;
    }

    /* 4.5. Обучаемый предиктор (LSTM): сэмплы снимаются с шагом трассы, окно —
     * последние K сэмплов. Прогноз пересчитывается на каждом сэмпле и кэшируется
     * до следующего (между сэмплами вход не меняется). */
    if (cfg->pred_mode == NTN_PRED_LSTM &&
        (slot % (uint64_t)csi_trace_every(cfg)) == 0 && csi->have_last_report) {
        int k;
        if (csi->lstm_n == NTN_CSI_LSTM_K) {
            /* сдвиг влево на один сэмпл (старейший выбывает) */
            memmove(csi->lstm_cqi, csi->lstm_cqi + 1,
                    (NTN_CSI_LSTM_K - 1) * sizeof(float));
            memmove(csi->lstm_age, csi->lstm_age + 1,
                    (NTN_CSI_LSTM_K - 1) * sizeof(float));
            memmove(csi->lstm_geo, csi->lstm_geo + 1,
                    (NTN_CSI_LSTM_K - 1) * sizeof(float));
            k = NTN_CSI_LSTM_K - 1;
        } else {
            k = csi->lstm_n;
            csi->lstm_n++;
        }
        csi->lstm_cqi[k] = (float)csi->trace_last_rx_db;
        csi->lstm_age[k] = (float)(slot - csi->trace_last_rx_slot);
        csi->lstm_geo[k] = (float)sinr_geo_db;
        csi->lstm_sample_slot = slot;

        if (csi->lstm_n >= NTN_CSI_LSTM_K) {
            float x[NTN_CSI_LSTM_K * 3];
            const double g0 = sinr_geo_db;
            const double tau = (cfg->pred_lstm_tau_slots > 0.0)
                             ? cfg->pred_lstm_tau_slots
                             : (double)((delay_slots > 0) ? delay_slots : 1);
            for (int t = 0; t < NTN_CSI_LSTM_K; t++) {
                x[3 * t + 0] = csi->lstm_cqi[t] - (float)g0;
                x[3 * t + 1] = csi->lstm_age[t] / (float)tau;
                x[3 * t + 2] = csi->lstm_geo[t] - (float)g0;
            }
            ntn_lstm_predict(x, &csi->lstm_mu, &csi->lstm_sigma);
            csi->lstm_have = true;
        }
    }

    /* 5. Метрики: то, что планировщик получит на этом слоте + факт по MCS. */
    {
        double sigma = 0.0;
        const double sinr_used = ntn_csi_sinr_for_mcs(csi, cfg, delay_slots, &sigma);
        csi->sum_sinr_used += sinr_used;
        csi->n_sinr_used++;
        csi->sum_sigma += sigma;
        csi->n_sigma++;
        csi->sum_sinr_true += sinr_true_db;
        csi->n_sinr_true++;

        /* Аудит: возраст CSI и вход правила именно в этом решении. `age=`
         * в [CSI pilot] — среднее по доставкам, поэтому для распределения
         * возраста нужен отдельный счётчик. mu_dec восстанавливает базовый
         * прогноз правила: sinr_used = mu − margin_z·sigma. */
        if (csi->have_last_report) {
            const uint64_t age_dec = (slot >= csi->last_report_slot)
                                   ? slot - csi->last_report_slot : 0;
            const uint64_t bin = (age_dec < NTN_CSI_AGE_HIST)
                               ? age_dec : NTN_CSI_AGE_HIST - 1;
            csi->age_dec_hist[bin]++;
            if (csi->n_age_dec == 0 || age_dec < csi->min_age_dec)
                csi->min_age_dec = (uint32_t)age_dec;
            if (csi->n_age_dec == 0 || age_dec > csi->max_age_dec)
                csi->max_age_dec = (uint32_t)age_dec;
            csi->n_age_dec++;
            csi->sum_age_dec += (double)age_dec;

            const double mu_dec = sinr_used + cfg->margin_z * sigma;
            if (csi->n_dec_stats == 0 || mu_dec < csi->min_dec_mu)
                csi->min_dec_mu = mu_dec;
            if (csi->n_dec_stats == 0 || mu_dec > csi->max_dec_mu)
                csi->max_dec_mu = mu_dec;
            if (csi->n_dec_stats == 0 || sigma < csi->min_dec_sigma)
                csi->min_dec_sigma = sigma;
            if (csi->n_dec_stats == 0 || sigma > csi->max_dec_sigma)
                csi->max_dec_sigma = sigma;
            csi->sum_dec_mu += mu_dec;
            csi->sum_dec_sigma += sigma;
            csi->n_dec_stats++;
        }

        if (mcs_used >= 0 && qm > 0) {
            const double p_act = nr_channel_bler_fast_mcs(sinr_true_db, mcs_used, true);
            csi->sum_mcs   += (double)mcs_used;
            csi->n_mcs++;
            csi->sum_p_act += p_act;
            csi->n_p_act++;
            /* полезная спектральная эффективность при фактическом BLER */
            csi->sum_se  += (1.0 - p_act) * (double)qm * rate;
            csi->n_se++;
        }
    }

    /* 6. Прогноз на следующий слот (для метрики RMSE). */
    csi->pred_for_slot_db = csi->x_db + csi->drift_db_per_slot;
    csi->have_pred = true;

    /* 7. Трасса для офлайн-обучения предиктора (SIM_CSI_TRACE). */
    ntn_csi_trace_row(csi, cfg, slot, sinr_geo_db, sinr_true_db, delay_slots,
                      mcs_used);
}

/* --- Трасса CSV (SIM_CSI_TRACE) ------------------------------------------- */

static int csi_trace_every(const ntn_csi_cfg_t *cfg)
{
    const char *e = getenv("SIM_CSI_TRACE_EVERY");
    int every = (e != NULL) ? atoi(e) : 0;
    if (every <= 0)
        every = (cfg->report_period_slots > 0) ? cfg->report_period_slots : 1;
    return every;
}

static void csi_trace_open(ntn_csi_t *csi)
{
    csi->trace_tried = 1;
    const char *dir = getenv("SIM_CSI_TRACE");
    if (dir == NULL || dir[0] == '\0')
        return;
    char path[1024];
    snprintf(path, sizeof(path), "%s/csi_g%d_u%d.csv", dir,
             csi->trace_gnb, csi->trace_ue);
    FILE *fp = fopen(path, "w");
    if (fp == NULL) {
        fprintf(stderr, "[CSI trace] cannot open %s\n", path);
        return;
    }
    fprintf(fp, "slot,sinr_true,sinr_geo,cqi_rx,age_rx,drift,mu_hat,sigma_hat,"
                "delay,mcs,p_act,ch_state\n");
    csi->trace_fp = fp;
}

static void ntn_csi_trace_row(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                              uint64_t slot, double sinr_geo_db,
                              double sinr_true_db, int delay_slots,
                              int mcs_used)
{
    if (!csi->trace_tried)
        csi_trace_open(csi);
    FILE *fp = (FILE *)csi->trace_fp;
    if (fp == NULL)
        return;
    if ((slot % (uint64_t)csi_trace_every(cfg)) != 0)
        return;

    /* Прогноз на горизонт delay_slots — тот же, что видит правило. */
    const int h = (delay_slots > 0) ? delay_slots : 0;
    double mu = csi->x_db;
    if (cfg->pred_mode >= NTN_PRED_EPH)
        mu += csi->drift_db_per_slot * (double)h;
    double var = csi->p_db2 + cfg->q_db2_per_slot * (double)h;
    if (var < 0.0)
        var = 0.0;
    const double sigma = csi_sigma_scaled(cfg, var);

    const double cqi_rx = csi->have_last_report ? csi->trace_last_rx_db : NAN;
    const double age_rx = csi->have_last_report
                        ? (double)(slot - csi->trace_last_rx_slot) : NAN;
    const double p_act = (mcs_used >= 0)
                       ? nr_channel_bler_fast_mcs(sinr_true_db, mcs_used, true)
                       : NAN;

    fprintf(fp, "%llu,%.4f,%.4f,%.2f,%.0f,%.6f,%.4f,%.4f,%d,%d,%.5f,%d\n",
            (unsigned long long)slot, sinr_true_db, sinr_geo_db,
            cqi_rx, age_rx, csi->drift_db_per_slot, mu, sigma,
            delay_slots, mcs_used, p_act, csi->trace_ch_state);
}

void ntn_csi_set_id(ntn_csi_t *csi, int gnb_id, int ue_id)
{
    if (!csi)
        return;
    csi->trace_gnb = gnb_id;
    csi->trace_ue  = ue_id;
}

void ntn_csi_trace_close(ntn_csi_t *csi)
{
    if (!csi || csi->trace_fp == NULL)
        return;
    fclose((FILE *)csi->trace_fp);
    csi->trace_fp = NULL;
}


/* Медиана возраста CSI на решении по накопленной гистограмме (слоты). */
static uint32_t csi_age_dec_p50(const ntn_csi_t *csi)
{
    if (csi->n_age_dec == 0)
        return 0;
    const uint64_t half = (csi->n_age_dec + 1) / 2;
    uint64_t acc = 0;
    for (int i = 0; i < NTN_CSI_AGE_HIST; i++) {
        acc += csi->age_dec_hist[i];
        if (acc >= half)
            return (uint32_t)i;
    }
    return NTN_CSI_AGE_HIST - 1;
}


void ntn_csi_print(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                   int gnb_id, int ue_id, double sim_time_s)
{
    const char *pm = (cfg->pred_mode == NTN_PRED_HOLD)       ? "hold"
                   : (cfg->pred_mode == NTN_PRED_EPH)        ? "eph"
                   : (cfg->pred_mode == NTN_PRED_EPH_KALMAN) ? "eph_kalman"
                   : (cfg->pred_mode == NTN_PRED_LSTM)       ? "lstm"
                                                             : "off";
    const double rmse   = csi->n_pred ? sqrt(csi->sse / (double)csi->n_pred) : 0.0;
    const double bias   = csi->n_pred ? csi->bias / (double)csi->n_pred : 0.0;
    const double age    = csi->n_age ? csi->sum_age / (double)csi->n_age : 0.0;
    const double mcs    = csi->n_mcs ? csi->sum_mcs / (double)csi->n_mcs : 0.0;
    const double p_act  = csi->n_p_act ? csi->sum_p_act / (double)csi->n_p_act : 0.0;
    const double se     = csi->n_se ? csi->sum_se / (double)csi->n_se : 0.0;
    const double sigma  = csi->n_sigma ? csi->sum_sigma / (double)csi->n_sigma : 0.0;
    const double s_true = csi->n_sinr_true ? csi->sum_sinr_true / (double)csi->n_sinr_true : 0.0;
    const double s_used = csi->n_sinr_used ? csi->sum_sinr_used / (double)csi->n_sinr_used : 0.0;
    /* Аудит возраста CSI и входа правила на решениях (см. ntn_csi_t). */
    const double age_dec_mean = csi->n_age_dec
                              ? csi->sum_age_dec / (double)csi->n_age_dec : 0.0;
    const double mu_dec_mean  = csi->n_dec_stats
                              ? csi->sum_dec_mu / (double)csi->n_dec_stats : 0.0;
    const double sig_dec_mean = csi->n_dec_stats
                              ? csi->sum_dec_sigma / (double)csi->n_dec_stats : 0.0;
    const uint32_t age_dec_med = csi_age_dec_p50(csi);
    /* Онлайн-корректор λ (19): печатаем текущее значение и эмпирические
     * частоты ошибок UL/DL — по ним строится график сходимости к p*
     * Пустой блок (eta = 0) означает «корректор выключен». */
    const double ul_err = csi->n_ul_fb ? (double)csi->n_ul_err / (double)csi->n_ul_fb : 0.0;
    const double dl_err = csi->n_dl_fb ? (double)csi->n_dl_err / (double)csi->n_dl_fb : 0.0;
    const double dl_status = csi->n_dl_frac ? csi->sum_dl_frac / (double)csi->n_dl_frac : 0.0;
    printf("[CSI pilot] t=%6.1fs gNB%d UE%d pred=%-10s age=%6.1fsl "
           "rmse=%5.2fdB bias=%+5.2f mcs=%5.1f p_act=%.3f se=%5.2f "
           "sinr(tru/used)=%6.2f/%6.2f sig=%4.2f "
           "agedec=%u/%u/%.1f/%usl mudec=%.2f/%.2f/%.2f "
           "sigdec=%.2f/%.2f/%.2f "
           "lam=%+5.2fdB ul_err=%.3f(%llu) dl_err=%.3f(%llu) "
           "dlSTATUS=%.3f(%llu) dlwin=%llu/%llu tb=%llu %.3f->%.3f dead=%llu "
           "rule=%llu calls, %.3f us/call max %.1f us\n",
           sim_time_s, gnb_id, ue_id, pm, age,
           rmse, bias, mcs, p_act, se, s_true, s_used, sigma,
           (unsigned)csi->min_age_dec, (unsigned)age_dec_med,
           age_dec_mean, (unsigned)csi->max_age_dec,
           csi->min_dec_mu, mu_dec_mean, csi->max_dec_mu,
           csi->min_dec_sigma, sig_dec_mean, csi->max_dec_sigma,
           csi->lambda_db, ul_err, (unsigned long long)csi->n_ul_fb,
           dl_err, (unsigned long long)csi->n_dl_fb,
           dl_status, (unsigned long long)csi->n_dl_frac,
           (unsigned long long)csi->win_loss, (unsigned long long)csi->win_sdu,
           (unsigned long long)csi->win_tb, csi->win_frac_raw, csi->win_frac_use,
           (unsigned long long)csi->n_dl_obs_dead,
           (unsigned long long)csi->n_rule_calls,
           csi->n_rule_calls
               ? (double)csi->n_rule_ns / (double)csi->n_rule_calls / 1000.0
               : 0.0,
           (double)csi->n_rule_max_ns / 1000.0);
}

