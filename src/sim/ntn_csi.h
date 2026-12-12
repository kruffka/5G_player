// ntn_csi.h — Ф0-пилот кампании MAC-планировщика в NTN:
// «честный» контур управления CSI (задержка RTT(ε) + квантование 4-битного
// wideband CQI) и предиктор состояния канала (hold-last / эфемеридный дрейф /
// эфемеридный дрейф + фильтр Калмана на остатке).
//
// Модуль живёт на границе модели: именно там формируется отчёт UE (истинный
// SINR) и известна задержка UL-пути. Планировщик получает из него
// эквивалентный BLER (channel_bler_dl), т.е. менять код планировщика для
// пилота не требуется. В Ф2 предиктор переносится в MAC gNB и вызывается
// непосредственно из планировщика.
//
// Обозначения: sigma — СКО ошибки прогноза SINR (дБ); z_{1-eps}*sigma —
// «оптимальный консерватизм» (запас MCS), см. pred_margin_z.
#ifndef NTN_CSI_H
#define NTN_CSI_H

#include <stdint.h>
#include <stdbool.h>

#define NTN_CSI_RING        512   /* глубина кольца отчётов (слотов) */
#define NTN_CSI_FB_RING     512   /* кольцо отложенных исходов DL (обратная связь) */
#define NTN_CSI_AGE_HIST   4096   /* гистограмма возраста CSI на решении, слотов */
#define NTN_CSI_CQI_MIN_DB  (-6.0)
#define NTN_CSI_CQI_STEP_DB (2.0) /* шаг 4-битного wideband CQI, дБ */
#define NTN_CSI_LSTM_K      32   /* окно обучаемого предиктора (== NTN_LSTM_K) */

/* Режим предиктора (числа совпадают с gnb_mac_config_t::pred_mode). */
enum {
    NTN_PRED_OFF        = 0, /* прежнее поведение: мгновенный BLER модели */
    NTN_PRED_HOLD       = 1, /* по последнему полученному отчёту (hold-last) */
    NTN_PRED_EPH        = 2, /* + детерминированный дрейф SINR из эфемерид */
    NTN_PRED_EPH_KALMAN = 3, /* + фильтр Калмана на остатке */
    NTN_PRED_LSTM       = 4  /* обучаемый предиктор (LSTM, ntn_lstm.c) */
};

/* Конфигурация пилота (заполняется из mac_config gNB один раз). */
typedef struct {
    int    pred_mode;            /* NTN_PRED_* */
    int    report_period_slots;  /* период CSI-отчётов UE (0 = каждый слот) */
    double q_db2_per_slot;       /* Q фильтра: дБ^2/слот */
    double r_quant_db2;          /* дисперсия квантования CQI: (step^2)/12 */
    double margin_z;             /* запас на ошибку прогноза, в sigma */
    /* Масштаб ЗАЯВЛЕННОЙ σ̂ (абляция «σ̂×{0.5,2}», серия 7.2):
     * правило использует σ̂_rule = sigma_scale·σ̂_фильтра — и в запасе z·σ̂,
     * и в квадратуре ожидаемого BLER. Фактическая ошибка прогноза (RMSE по
     * истинному SINR) при этом не подменяется: измеряется рассогласование
     * «что правило думает об ошибке» ↔ «какая ошибка есть». 1.0 — нейтрально. */
    double sigma_scale;
    double slot_duration_s;      /* длительность слота, с */
    bool   enabled;              /* считать ли пилот для этой пары (gNB, UE) */
    /* Замкнутое правило MCS: 0 = полоса BLER (как в коде), 1 = predictive,
     * 2 = risk (GHQ), 3 = risk_table (2D-таблица MCS*(μ,σ)),
     * 4 = lut (таблица поправок δ_m(σ,p*), см. ntn_csi_lut_rule_mcs). */
    int    mcs_rule;
    double bler_target;          /* p* для правила, доли (0..1) */
    /* AR(1) отклонения SINR от эфемеридной базы на слот: <1 = возврат к базе
     * (сцинтилляция с временем корреляции tau), 1.0 = случайное блуждание. */
    double ar1_rho;
    /* Нормировка возраста в признаке LSTM age_rx/tau (слотов). 0 = авто
     * (средний горизонт delay_slots). Должен совпадать с tau, которым
     * train_lstm.py нормировал обучающие окна. */
    double pred_lstm_tau_slots;
    /* --- Онлайн-корректор порога λ ((19а)/(19б)) -------------------
     * λ_t — поправка к прогнозу в дБ (положительная = осторожнее), которая
     * сходится так, чтобы ДОЛГОСРОЧНАЯ частота ошибок равнялась цели p*.
     * UL-исход (CRC на gNB) приходит мгновенно, DL — с задержкой τ_fb слотов
     * (в NTN DL «по-ТБ» обратной связи нет, STATUS приходит через RTT).
     * eta — шаг, lambda_max — кламп (дБ). */
    bool   lambda_enabled;
    double lambda_eta;
    double lambda_max;
    /* Нижняя граница λ (дБ). По умолчанию −lambda_max; значение 0 запрещает
     * отрицательную λ («асимметричный кламп» из серии 7.4-доп): в
     * сценариях с контуром очереди отрицательная λ поднимает применённый MCS и
     * запускает лавину RLC-ретрансмиссий (измерено: RLF 4475…4691 в Ф9). */
    double lambda_min;
    /* Ограничение скорости изменения λ (дБ/с). Нужно потому, что шаг SA
     * λ ← λ + η·(err − p*) с η на событие при реальных темпах TB (10^2..10^3 в
     * секунду на UE) даёт десятки дБ/с: λ «звенит» во всём диапазоне ±λ_max
     * (измерено на стенде: +4.00 дБ → −0.00 дБ за 1 с). 0 = без ограничения. */
    double lambda_rate_max_db_s;
    /* Вес наблюдений DL в обновлении λ (0 = только UL-CRC). */
    double lambda_dl_weight;
    /* --- Конкурент: классический OLLA (аддитивные шаги) ---------------------
     * Занимает то же место, что λ (см. ntn_csi_offset_db): отличие только в
     * законе обновления — фиксированные шаги ±up/±down вместо градиента
     * η·(err − p*). olla_enabled = (olla_up_db > 0); классическая настройка
     * шагов Δdn/Δup = p* / (1 − p*) вычисляется вызывающей стороной.
     * olla_quant_db > 0 квантует ПРИМЕНЯЕМОЕ смещение (классический «стакан»). */
    bool   olla_enabled;
    double olla_up_db;
    double olla_down_db;
    double olla_max_db;
    /* Нижний кламп смещения OLLA (дБ). По умолчанию −olla_max_db
     * (симметричный, прежнее поведение). Значение 0 запрещает отрицательное
     * смещение: петля не может поднимать MCS выше расчётного — на краю
     * дальности, где цель p* недостижима даже на MCS 0, это предотвращает
     * «разгон» MCS и каскад RLF (см. docs/QUICK_SCREEN_REPORT.md). */
    double olla_min_db;
    bool   olla_fb_rlc;
    double olla_quant_db;
    double olla_init_db;
    /* Ограничение скорости изменения ПРИМЕНЯЕМОГО смещения OLLA, дБ/с
     * (0 = выключено). Симметрично pred_lambda_rate_max_db_per_s: при ~10^2..10^3
     * исходах в секунду аддитивные шаги дают десятки дБ/с, и без лимитера
     * смещение «звенит» в ±olla_max_db. Чтобы сравнение OLLA с λ было честным,
     * лимитеру задаётся одно и то же значение в обеих ветвях. */
    double olla_rate_max_db_s;
} ntn_csi_cfg_t;

/* Состояние пилота для одной пары (gNB, UE). */
typedef struct {
    /* кольцо отчётов: значение SINR (центр бина CQI) и метка времени (слот) */
    double   ring_db[NTN_CSI_RING];
    uint64_t ring_slot[NTN_CSI_RING];
    /* Геометрический (эфемеридный) SINR в момент генерации отчёта — база, от
     * которой считается остаток dev_db при обновлении фильтра (K1). */
    double   ring_geo_db[NTN_CSI_RING];
    int      ring_wr;           /* индекс следующей записи (кольцо) */
    int      ring_n;            /* сколько отчётов в кольце */
    /* состояние фильтра Калмана (для EPH/EPH_KALMAN) */
    double   x_db;              /* оценка SINR на текущий слот */
    double   p_db2;             /* дисперсия оценки */
    double   drift_db_per_slot; /* детерминированный дрейф (эфемериды) */
    /* Отклонение SINR от эфемеридной геометрии (дБ): остаток AR(1), т.е.
     * x_db = sinr_geo(t) + dev_db. Фильтр Калмана работает с остатком (работа
     * K1): геометрия вычитается аналитически по эфемеридам до фильтра, поэтому
     * состояние остаётся гауссовым и не «тянет» детерминированный дрейф как
     * ошибку прогноза. Дрейф траектории (drift_db_per_slot) остаётся только в
     * решении и трассе, в состояние он больше не добавляется. */
    double   dev_db;
    double   prev_geo_db;       /* предыдущий геометрический SINR */
    bool     have_prev_geo;
    bool     have_report;       /* был ли хотя бы один доставленный отчёт */
    /* --- Обучаемый предиктор (LSTM, pred_mode == NTN_PRED_LSTM) ------------
     * Кольцо последних K сэмплов трассы: cqi_rx (центр бина доставленного
     * отчёта), age_rx (его возраст, слотов), geo (геометрия в момент сэмпла).
     * Сэмплы снимаются с шагом трассы (SIM_CSI_TRACE_EVERY). Признаки окна
     * строятся относительно текущей геометрии, как в train_lstm.py. */
    float    lstm_cqi[NTN_CSI_LSTM_K];
    float    lstm_age[NTN_CSI_LSTM_K];
    float    lstm_geo[NTN_CSI_LSTM_K];
    int      lstm_n;            /* сколько сэмплов записано (<= K) */
    uint64_t lstm_sample_slot;  /* слот последнего сэмпла */
    float    lstm_mu;           /* кэшированный остаток mu (дБ) */
    float    lstm_sigma;        /* кэшированный sigma (дБ) */
    bool     lstm_have;         /* кэш валиден */
    double   sinr_geo_now_db;   /* текущая геометрия (обновляется каждый tick) */
    /* I7: межлучевая помеха на момент гранта (дБ), которую правило вычитает из
     * прогноза чистого канала. Выставляет model.c каждый слот; 0 = выключено. */
    double   interfer_db_grant;
    /* прогноз на текущий слот, сделанный слотом ранее (метрика RMSE) */
    double   pred_for_slot_db;
    bool     have_pred;
    /* накопленные метрики пилота */
    uint64_t n_pred;    double sse;      double bias;   /* прогноз на 1 слот */
    double   sum_age;   uint64_t n_age;                /* возраст отчётов */
    double   sum_mcs;   uint64_t n_mcs;                /* назначенный MCS */
    double   sum_p_act; uint64_t n_p_act;              /* фактический BLER */
    double   sum_se;    uint64_t n_se;                 /* (1-p)*Qm*R/1024 */

    /* --- Онлайн-корректор порога λ (см. ntn_csi_cfg_t) --------------------- */
    double   lambda_db;         /* текущая поправка, дБ (+) = осторожнее */
    /* «Сырой» выход SA (обновляется на КАЖДЫЙ исход, кламп ±lambda_max);
     * lambda_db — фактически применяемое значение, которое следом подтягивается
     * к lambda_raw_db со скоростью не выше lambda_rate_max_db_s (см.
     * ntn_csi_lambda_slew). Двухступенчатая схема нужна потому, что шаг SA на
     * событие при реальных темпах TB (сотни событий/с) даёт десятки дБ/с, и
     * «жёсткий» кламп самого λ на каждом слоте ИНВЕРТИРУЕТ знак дрейфа
     * (обрезает большие шаги «ошибка» и пропускает малые «успех»); следящее
     * звено знак сохраняет (измерено: d_raw=+0.30 дБ/с при d_lim=−0.01 дБ/с). */
    double   lambda_raw_db;
    uint64_t n_ul_fb;           /* получено исходов UL (мгновенно, CRC) */
    uint64_t n_ul_err;          /* из них ошибок */
    uint64_t n_dl_fb;           /* получено исходов DL (с задержкой τ_fb) */
    uint64_t n_dl_err;
    /* DL-наблюдение через RLC STATUS (ключ pred_lambda_fb = 1): оценка доли
     * потерянных TB по NACK-инициированным ретрансмиссиям AM-RLC. */
    double   sum_dl_frac;
    uint64_t n_dl_frac;
    /* Диагностика окна наблюдения DL по RLC STATUS (для [CSI pilot]):
     * win_sdu — передано SDU, win_loss — из них потеряно (NACK-повтор),
     * win_tb — передано DL-TB, win_frac_raw — доля потерь SDU-уровня,
     * win_frac_use — та же доля, приведённая к уровню TB (де-унионизация). */
    uint64_t win_sdu;
    uint64_t win_loss;
    uint64_t win_tb;
    double   win_frac_raw;
    double   win_frac_use;
    /* Число окон, в которых gNB-RLC не отдал НИ ОДНОГО SDU (нет наблюдения DL:
     * сущность не несёт трафик) — тогда DL-исход в λ не подаётся вовсе. */
    uint64_t n_dl_obs_dead;
    /* отложенная обратная связь DL: исход приходит через τ_fb слотов */
    struct { uint64_t due_slot; uint8_t err; } dlfb[NTN_CSI_FB_RING];
    int      dlfb_wr;
    /* Число исходов DL, потерянных при перезаписи ЕЩЁ НЕ применённой записи
     * кольца (τ_fb больше глубины кольца): диагностика «хвоста» корректора λ.
     * Раньше перезапись была молчаливой, и при большом τ_fb λ обновлялась по
     * части наблюдений — без единого признака этого в отчётах. */
    uint64_t dlfb_dropped;
    uint64_t fb_rng;            /* детерминированный ГПСЧ для розыгрыша исходов */
    /* --- Конкурент OLLA: смещение и счётчики шагов ------------------------- */
    double   olla_raw_db;       /* «сырое» смещение (обновляется на каждый исход) */
    double   olla_db;           /* применяемое (со скоростным ограничением), дБ */
    uint64_t olla_obs_slot;
    uint64_t olla_prev_tx, olla_prev_retx;
    bool     olla_obs_init;
    uint64_t n_olla_up;         /* шагов «вверх» (исход = ошибка) */
    uint64_t n_olla_dn;         /* шагов «вниз» (исход = успех) */
    /* --- Бюджет вычислений правила: измеряется на вызове
     * ntn_csi_risk_mcs (квадратура + бинарный поиск). n_rule_us > 0 → замер. */
    uint64_t n_rule_calls;
    /* Время правила в НАНОсекундах: микросекундного разрешения не хватает
     * табличному варианту (стоимость < 0.05 мкс/вызов). */
    uint64_t n_rule_ns;
    uint64_t n_rule_max_ns;
    double   sum_sigma; uint64_t n_sigma;              /* sigma прогноза */
    double   sum_sinr_true; uint64_t n_sinr_true;
    double   sum_sinr_used; uint64_t n_sinr_used;
    /* --- Аудит возраста CSI и входа правила НА КАЖДОМ РЕШЕНИИ -------------
     * [CSI pilot] печатает `age=` как среднее по доставленным отчётам (возраст
     * в момент доставки), а не возраст в момент решения. Для проверки модели
     * нужна именно вторая величина: сколько слотов прошло от измерения
     * последнего доставленного отчёта до текущего решения. Здесь она
     * накапливается гистограммой (медиана считается при печати) вместе с
     * фактическими μ и σ̂, которые видит правило. Поведение симулятора не
     * меняется: только счётчики. */
    uint64_t last_report_slot;   /* слот последнего доставленного отчёта */
    bool     have_last_report;
    uint32_t age_dec_hist[NTN_CSI_AGE_HIST];
    uint64_t n_age_dec;
    double   sum_age_dec;
    uint32_t min_age_dec, max_age_dec;
    uint64_t n_dec_stats;
    double   sum_dec_mu, min_dec_mu, max_dec_mu;
    double   sum_dec_sigma, min_dec_sigma, max_dec_sigma;

    /* --- Трасса для офлайн-обучения предиктора (SIM_CSI_TRACE) ------------
     * Поток CSV открывается лениво при первом tick(), если задана переменная
     * окружения SIM_CSI_TRACE=<каталог>; файл <каталог>/csi_g<g>_u<u>.csv.
     * Строка пишется раз в SIM_CSI_TRACE_EVERY слотов (по умолчанию — период
     * отчёта CSI, минимум 1). Поля: slot, sinr_true, sinr_geo, cqi_rx (центр
     * бина последнего ДОСТАВЛЕННОГО отчёта, дБ), age_rx (его возраст, слотов),
     * drift (дБ/слот), mu_hat, sigma_hat (прогноз на горизонт delay_slots),
     * delay, mcs, p_act. Идентификаторы (gNB, UE) выставляет ntn_csi_set_id();
     * без них трасса не пишется. */
    void    *trace_fp;          /* FILE*, NULL = выключено/не открыто */
    int      trace_tried;       /* 1 = попытка открыть уже была */
    int      trace_gnb, trace_ue;
    double   trace_last_rx_db;  /* последний доставленный отчёт (центр бина) */
    uint64_t trace_last_rx_slot;
    int      trace_ch_state;    /* состояние канала (0 LOS / 1 NLOS), ставит модель */
} ntn_csi_t;

/* Идентификаторы пары (gNB, UE) для имени файла трассы; вызывать после
 * ntn_csi_reset(). Трасса включается только переменной окружения. */
void ntn_csi_set_id(ntn_csi_t *csi, int gnb_id, int ue_id);
/* Закрыть файл трассы (если открыт); безопасно вызывать повторно. */
void ntn_csi_trace_close(ntn_csi_t *csi);

/* Сброс состояния (инициализация; вызывается также при RLF/re-attach). */
void ntn_csi_reset(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg);

/* Один слот модели: шаг предиктора, генерация/доставка отчёта, метрики.
 *   slot         — абсолютный номер слота;
 *   dt_slots     — прошло слотов (обычно 1);
 *   sinr_geo_db  — геометрический SINR (эфемериды, без шума канала), дБ;
 *   sinr_true_db — истинный SINR канала на этом слоте, дБ;
 *   delay_slots  — задержка UL-пути (возраст отчёта), слотов;
 *   mcs_used     — MCS, назначенный планировщиком (-1 = не было);
 *   qm, rate     — параметры этого MCS для SE-proxy (rate = R/1024). */
void ntn_csi_tick(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                  uint64_t slot, int dt_slots,
                  double sinr_geo_db, double sinr_true_db, int delay_slots,
                  int mcs_used, int qm, double rate);

/* SINR, который планировщик должен использовать для выбора MCS: прогноз на
 * момент действия гранта (now + delay_slots) минус запас margin_z*sigma.
 * sigma_out (если не NULL) — СКО прогноза на этом горизонте, дБ. */
double ntn_csi_sinr_for_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                            int delay_slots, double *sigma_out);

/* Печать накопленных метрик пилота (раз в N секунд симуляции). */
/* --- Онлайн-корректор порога λ ((19а)/(19б)) -----------------------
 * Исход UL (CRC на gNB) известен сразу: err = 1, если TB не принят.
 * Исход DL приходит с задержкой τ_fb слотов (в NTN DL-обратной связи «по ТБ»
 * нет, STATUS идёт через RTT) — поэтому DL-исход сначала ставится в очередь
 * с моментом due_slot, а применяется в ntn_csi_tick().
 * Обновление: λ_raw ← λ_raw + η·(err − p*) с клампом |λ_raw| ≤ lambda_max;
 * фактически применяемое λ подтягивается к λ_raw функцией ntn_csi_lambda_slew
 * со скоростью не выше pred_lambda_rate_max_db_per_s (дБ/с). */
void ntn_csi_feedback_ul(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, bool err);
void ntn_csi_feedback_dl(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, bool err,
                         uint64_t now_slot, uint64_t delay_slots);

/* Взвешенное обновление λ по НАБЛЮДАЕМОЙ доле потерь DL ((19б)):
 * у gNB нет «по-ТБ» ACK в NTN, поэтому исход DL берётся из RLC STATUS —
 * err_frac = доля потерь в окне наблюдения (0..1), weight = число DL-TB в этом
 * окне. Сохраняет тот же темп обучения, что у UL: λ ← λ + η·weight·(err_frac − p*),
 * кламп |λ| ≤ lambda_max. Задержка STATUS уже содержится в самом наблюдении,
 * поэтому отдельной очереди (в отличие от ntn_csi_feedback_dl) нет. */
void ntn_csi_feedback_dl_frac(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                              double err_frac, double weight);
/* Следящее звено ограничения скорости ПРИМЕНЯЕМОГО λ: λ_db ← λ_db + clamp(λ_raw −
 * λ_db, ±rate·dt_s) за dt_s секунд. Знак дрейфа сохраняется; при rate ≤ 0 или
 * dt_s ≤ 0 ограничение выключено и λ_db = λ_raw (legacy). Вызывается раз в слот
 * (или реже) из цикла модели. */
void ntn_csi_lambda_slew(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, double dt_s);

/* Конкурент OLLA: одно обновление смещения по исходу TB (err = true — ошибка).
 * Вызывается из тех же точек, что ntn_csi_lambda_step (UL-CRC / per-TB DL),
 * поэтому источник исхода у обоих корректоров одинаков. */
void ntn_csi_olla_step(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, bool err);

/* Обновление OLLA по счетам RLC STATUS, n_ok доставленных и n_err
 * повторно переданных PDU за окно наблюдения. */
void ntn_csi_olla_counts(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                         int n_ok, int n_err);


/* Ограничение скорости изменения ПРИМЕНЯЕМОГО смещения OLLA (симметрично
 * ntn_csi_lambda_slew): «сырое» смещение olla_raw_db → применяемое olla_db со
 * скоростью не выше olla_rate_max_db_s·dt_s. Вызывается раз в слот. */
void ntn_csi_olla_slew(ntn_csi_t *csi, const ntn_csi_cfg_t *cfg, double dt_s);

/* Применяемое смещение прогноза, дБ: λ (если включён), иначе OLLA (с
 * квантованием, если задано), иначе 0. Единая точка применения — чтобы правила
 * (band / predictive / risk / risk_table) сдвигались одинаково. */
double ntn_csi_offset_db(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg);
/* Розыгрыш исхода TB по вероятности p (детерминированный ГПСЧ состояния) —
 * моделирует наблюдение gNB (CRC/ACK), а не доступ к «истине» напрямую. */
bool ntn_csi_draw_outcome(ntn_csi_t *csi, double p_err);

/* Табличный вариант правила R2′: тот же критерий
 * E[BLER(mcs)] ≤ p*, но MCS берётся из оффлайн-таблицы по (μ, σ) —
 * без трансцендентных функций в рантайме. Семантика (включая λ и σ) и
 * выходные величины идентичны ntn_csi_risk_mcs(); счётчики стоимости
 * (n_rule_calls/n_rule_ns/n_rule_max_ns) общие. Если таблица для данного p*
 * ещё не построена, она строится лениво (цена построения — ntn_csi_lut_build_us,
 * в статистику вызовов не входит). */
int ntn_csi_risk_mcs_table(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                           int delay_slots, int mcs_max, double p_target,
                           double *mu_out, double *sigma_out, double *e_bler_out);

/* Время построения таблицы (мкс), 0 = не строилась. */
uint64_t ntn_csi_lut_build_us(void);

/* --- Бортовой вариант правила R2′ по таблице поправок δ_m(σ, p*) -----------
 * Тот же критерий, что у ntn_csi_risk_mcs() (E[BLER(mcs)] ≤ p*), но без
 * квадратуры: критерий один раз офлайн обращён в таблицу поправок
 *     δ_m(σ, p*) = μ*(m, σ) − S*(m, p*),   Ē(m; μ*, σ) = p*,
 * так что неравенство E[BLER] ≤ p* эквивалентно пороговому правилу
 *     m* = max{ m ≤ mcs_max : S*(m, p*) ≤ μ̂ − δ_m(σ̂) }
 * (таблицы src/sim/rule_lut.h и rule_lut_data.c, генератор tools/rule_lut.py).
 * Вход μ̂/σ̂ считается ТОЧНО так же, как в ntn_csi_risk_mcs(): прогноз SINR на
 * горизонт delay_slots с эфемеридным дрейфом, вычетом помехи гранта и
 * онлайн-корректора (λ/OLLA); σ — из p_db2 + q·h с масштабом sigma_scale.
 * δ интерполируется линейно по σ (шаг NTN_RULE_LUT_SIG_STEP); при σ вне
 * [0, NTN_RULE_LUT_SIG_MAX] аргумент клампится к краю таблицы.
 *
 * p_target: таблица построена только для p* ∈ {0.05, 0.10}. Для любого другого
 * p* функция честно уходит в fallback — вызывает ntn_csi_risk_mcs() (та же
 * семантика, дороже) и увеличивает счётчик ntn_csi_lut_fallbacks(). Это
 * диагностика, а не ошибка: важно, что борт никогда не подменяет
 * критерий молча.
 *
 * *e_bler_out = p_target (планшет планировщика «pin»): ожидаемый BLER по
 * построению равен цели, считать квадратуру ради него не нужно.
 * Возвращает -1, если данных ещё нет (have_report == false), как и risk_mcs. */
int ntn_csi_lut_rule_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                         int delay_slots, int mcs_max, double p_target,
                         double *mu_out, double *sigma_out, double *e_bler_out);

/* Размер таблиц δ в байтах (все p*: NMCS·NSIG·sizeof(uint16_t) +
 * NMCS·sizeof(double) на каждую цель) — для бюджета борта. */
uint64_t ntn_csi_lut_size_bytes(void);

/* Сколько раз режим 4 уходил в fallback (p* вне построенных таблиц). */
uint64_t ntn_csi_lut_fallbacks(void);

void ntn_csi_print(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                   int gnb_id, int ue_id, double sim_time_s);

/* Квантование SINR в 4-битный wideband CQI: возвращает центр бина (дБ) и
 * индекс CQI (0..15). Нужна как для пилота, так и для офлайн-проверок. */
double ntn_csi_quantize_cqi(double sinr_db, int *cqi_out);

/* Замкнутое правило выбора MCS под целевой BLER (R2):
 *   MCS = max{ mcs : S*(mcs, p*) <= Ŝ(now + delay_slots) - z·σ̂ - λ },
 *   S*(mcs,p*) = SINR50(mcs) + ln((1-p*)/p*)/slope(mcs)
 * (точная инверсия логистической BLER-модели стенда; z = cfg->margin_z;
 * λ — онлайн-корректор порога и учитывается только при cfg->lambda_enabled,
 * причём той же добавкой, что и в ntn_csi_sinr_for_mcs(): гарантия p* не должна
 * зависеть от выбранного правила).
 * Дополнительно возвращает: sinr_used_out — «чистое» предсказание Ŝ (без
 * запаса z·σ̂ и без λ: годится как аргумент BLER-модели «как есть»);
 * sigma_out — σ̂ прогноза.
 * Возвращает -1, если данных ещё нет (have_report == false). */
int ntn_csi_predictive_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                           int delay_slots, int mcs_max,
                           double *sinr_used_out, double *sigma_out);

/* Правило «риска» (R2', без ручного запаса z): максимальный MCS, у которого
 * ОЖИДАЕМЫЙ (усреднённый по ошибке прогноза) BLER не превышает целевой:
 *     E[BLER(mcs)] = ∫ BLER(S;mcs)·N(S; μ̂, σ̂²)dS ≤ p*.
 * Интеграл — квадратура Гаусса–Эрмита (5 узлов) по логистической модели стенда,
 * бинарный поиск по MCS. Даёт калибровку на p* без подбора z. */
int ntn_csi_risk_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                     int delay_slots, int mcs_max, double p_target,
                     double *mu_out, double *sigma_out, double *e_bler_out);

/* Ожидаемый BLER заданного MCS при SINR ~ N(mu, sigma^2). */
double ntn_csi_expected_bler(int mcs, double mu_db, double sigma_db);

/* Правило «по полезной скорости» (goodput): вместо жёсткого порога
 * E[BLER(m)] ≤ p* выбирается m, максимизирующий ожидаемую полезную
 * спектральную эффективность
 *     m* = argmax_m (1 − E[BLER(m)]) · SE(m),  SE(m) = Qm(m)·R(m)/1024,
 * при потолке E[BLER(m)] ≤ 3·p* (не даём правилу «сорваться» в заведомо
 * плохую точку). Это классический критерий максимума полезной скорости:
 * он сам переходит на следующий MCS, когда прирост скорости перевешивает
 * потери от ошибок, и потому не «застревает» на безопасной стороне
 * целочисленной сетки MCS. */
int ntn_csi_goodput_mcs(const ntn_csi_t *csi, const ntn_csi_cfg_t *cfg,
                        int delay_slots, int mcs_max, double p_target,
                        double *mu_out, double *sigma_out, double *e_bler_out);

#endif // NTN_CSI_H
