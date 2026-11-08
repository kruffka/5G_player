#ifndef _RLC_CONFIG_H_
#define _RLC_CONFIG_H_

#include <stdint.h>

#define MAX_SRBS_PER_INST         (4)
#define MAX_DRBS_PER_INST         (32)  /* Maximum number of Data Radio Bearers per UE
                                       * defined for NGAP in TS 38.413 - maxnoofDRBs */

/* t-StatusProhibit = infinity (TS 38.331): запрет STATUS не истекает — приёмник
 * отправляет STATUS PDU только в ответ на poll (P=1) в принятом data PDU, а
 * «самостоятельные» отчёты по событиям/таймерам подавлены. Кодируется в
 * rlc_config как -1 (или строка "infinity" в JSON).
 *
 * NB: poll-триггер сбрасывает запрет и при конечном t-StatusProhibit — иначе
 * передатчик, чей t-PollRetransmit меньше запрета, не получил бы отчёт вообще
 * (см. status_to_report() в nr_rlc_entity_am.c). */
#define NR_RLC_T_STATUS_PROHIBIT_INFINITY (-1)

typedef enum nr_lcid_rb_type { NR_LCID_NONE = 0, NR_LCID_SRB = 1, NR_LCID_DRB = 2 } nr_lcid_rb_type;
typedef enum { RLC_MODE_AM = 0, RLC_MODE_UM = 1, RLC_MODE_TM = 2 } rlc_mode_e;

typedef struct nr_lcid_rb_t {
  nr_lcid_rb_type type;
  union {
    int srb_id;
    int drb_id;
  } choice;
} nr_lcid_rb_t;

/* Модель генерации трафика в RLC (задаётся полем "traffic_mode" в конфиге:
 * число 0..4 или строка "off"/"full"/"poisson"/"pareto"/"cbr").
 *   OFF            — трафика нет;
 *   FULL_LOAD      — full buffer: буфер RLC постоянно забит MTU-пакетами;
 *   POISSON        — пуассоновский поток пакетов со случайным размером;
 *   POISSON_PARETO — пуассоновские приходы с тяжёлым (Pareto) хвостом размера;
 *   CBR            — постоянная скорость (fixed size, детерминированные приходы);
 *   ONOFF          — пачки данных, чередующиеся с простоями (экспоненциальные
 *                    длительности фаз, см. traffic_on_mean_ms/off_mean_ms).
 *                    Единственный режим, при котором очереди LCG опустошаются
 *                    и MAC UE генерирует SR (нужен для метрики SR->grant и
 *                    измерения рукопожатия «данные -> первый байт» в NTN).
 * Параметры потока (traffic_*) опциональны и имеют разумные дефолты. */
typedef enum {
    TRAFFIC_OFF,
    TRAFFIC_FULL_LOAD,
    TRAFFIC_POISSON,
    TRAFFIC_POISSON_PARETO,
    TRAFFIC_CBR,
    TRAFFIC_ONOFF
} traffic_mode_t;

/* Источник RTT для адаптации таймеров RLC AM (поле "rtt_source"):
 *   EPHEMERIS (по умолчанию) — RTT считает модель из эфемерид спутника и
 *       геопозиции UE (2·d_UE-Sat(t)/c) и «протягивает» его в RLC каждый такт
 *       (nr_rlc_adapt_am_timers). Это прогностическая адаптация: значение
 *       мгновенное, без джиттера измерений;
 *   MEASURED — RTT измеряет сам RLC AM по циклу «poll -> STATUS» (EWMA
 *       сглаживает замеры, см. nr_rlc_am_*_rtt_measure в nr_rlc_entity_am.c),
 *       источник RTT от модели при этом игнорируется. Это «линейная адаптация
 *       по замеру»: таймеры следуют фактическому RTT уровня RLC, в который
 *       входят и планирование, и запрет STATUS. */
typedef enum {
    RLC_RTT_SRC_EPHEMERIS = 0,
    RLC_RTT_SRC_MEASURED  = 1
} rlc_rtt_source_t;
typedef struct rlc_entity_conf_s {
    rlc_mode_e mode;
    traffic_mode_t traffic_mode;

    /* --- Параметры генератора трафика (опционально) --- */
    int    traffic_pkt_size;      /* размер пакета, байт (по умолчанию MTU=1500) */
    int    traffic_pkt_size_min;  /* мин. размер для POISSON/PARETO, байт */
    double traffic_rate_pps;      /* интенсивность прихода, пакетов/с */
    double traffic_pareto_alpha;  /* форма хвоста распределения Pareto */

    /* ONOFF: средние длительности фаз в мс и доля времени ON (traffic_on_ratio
     * задаёт пиковую интенсивность: rate_on = rate / ratio). */
    double traffic_on_mean_ms;    /* средняя длительность пачки, мс (дефолт 200) */
    double traffic_off_mean_ms;   /* средний простой, мс (дефолт 400) */
    double traffic_on_ratio;      /* π = доля времени ON (дефолт 0.33);
                                   * 0 => вывести из on/off_mean_ms */
    /* TRAFFIC_ONOFF: форма хвоста длительностей ON/OFF-фаз. 0 (по умолчанию) —
     * экспоненциальные фазы (марковская цепь: p_on(t+τ) = π + (p0−π)e^{−(α+β)τ},
     * работа (28)). > 1 — Парето-фазы с тем же средним: редкие ОЧЕНЬ длинные
     * пачки/простои, т.е. немарковский источник — проверка устойчивости
     * корректора θ (30) и прогноза активности (28) вне их модели. */
    double traffic_onoff_pareto_alpha;

    /* AM */
    int t_poll_retransmit;
    int t_status_prohibit;
    int poll_pdu;
    int poll_byte;
    int max_retx_threshold;

    /* --- Потолок TX-очереди AM (анти-раздувание backlog) --------------------
     * Ключ rlc_config.*.tx_queue_cap_bytes, байт. 0 (по умолчанию) = потолка
     * нет, поведение прежнее (очередь ограничена только tx_maxsize).
     *
     * Зачем. Источник трафика в модели может быть быстрее радио (full-buffer /
     * CBR: замер на конфиг N128_a12_b4 — источник ≈185 Мбит/с против ≈111 Мбит/с
     * по радио). Тогда очередь SDU растёт линейно, пока не упрётся в tx_maxsize:
     * это НЕ утечка, а неограниченный backlog, который съедает память процесса
     * (≈8 МБ/с на 16 UE) до потолка tx_maxsize·5 на каждый RB. В реальном стеке
     * буфер ограничен сверху PDCP discard timer, а не 50-мегабайтной очередью.
     *
     * При достижении потолка отбрасывается САМЫЙ СТАРЫЙ SDU, ещё не отданный в
     * MAC (SN ему не назначен, TS 38.322 §5.4 разрешает discard только для
     * таких SDU) — как PDCP discard timer. Отброшенное считается в
     * tx_discarded_pkts/tx_discarded_bytes и видно в диагностике RLC_TX_DEBUG=1.
     * Значение 0 = ключ выключен => бит-в-бит прежнее поведение. */
    int tx_queue_cap_bytes;

    /* AM/UM */
    int t_reassembly;
    int sn_field_length;
    int rx_maxsize;

    /* AM/UM/TM */
    int tx_maxsize;

    /* ================================================================
     * Динамическая (RTT-зависимая) адаптация таймеров RLC AM.
     *
     * Если dynamic_timers == true, таймеры t_StatusProhibit / t_PollRetransmit /
     * t_Reassembly пересчитываются из RTT с периодом 1 с, квантуются к сетке
     * (TS 38.331 или арифметической), зажимаются диапазонами [_min, _max] (мс)
     * и проходят гистерезис. Если для таймера диапазон не задан
     * (_min < 0 ИЛИ _max < 0), таймер НЕ адаптируется и остаётся статическим.
     *
     * Формулы (RTT — текущий RTT в мс, см. rtt_source; clamp включает в себя
     * квантование к сетке, зажим [min..max] и гистерезис):
     *
     *   t_SP = clamp(alpha * RTT,                     SP_min, SP_max)
     *   t_PR = clamp(RTT + t_SP + Δ_PR,               PR_min, PR_max)
     *   t_RA = clamp(RTT + Δ_RA,                      RA_min, RA_max)
     *
     * Ключевое отличие от «физических» формул с T_proc/T_align/T_sched/T_grant:
     * в правой части остаются только ВЕЛИЧИНЫ, ИЗВЕСТНЫЕ САМОЙ СУЩНОСТИ RLC —
     * текущий RTT и собственный таймер запрета STATUS. Планировочные задержки
     * (ожидание гранта под STATUS, планирование переизлучения после NACK) и
     * время обработки ни UE, ни gNB не знают: у измеряющего RTT (rtt_source =
     * measured) они уже входят в сам замер, а при эфемеридном RTT их обязан
     * покрыть защитный интервал Δ_PR / Δ_RA. Поэтому:
     *   Δ_PR — запас «обработка + ожидание гранта UL под STATUS + джиттер
     *          очередей gNB/gateway»;
     *   Δ_RA — то же для цикла «NACK -> планирование ретрансляции ->
     *          ретрансмиссия -> приём»: окно сборки не должно закрыться раньше,
     *          чем вернётся повтор (иначе RLC отдаст вверх дырку — для TCP это
     *          ложное срабатывание congestion control).
     * В t_PR подставляется ПРИМЕНЁННЫЙ t_SP (после квантования и зажима), а не
     * сырая цель alpha*RTT: poll обязан пережить фактический запрет STATUS
     * приемника. Исключение — t-StatusProhibit = infinity: тогда STATUS уходит
     * только в ответ на poll, и слагаемое t_SP обнуляется.
     *
     * NB: инвариант «poll переживает запрет» (t_PR >= RTT + t_SP) выполняется
     * только если PR_max >= RTT_max + SP_max + Δ_PR; при слишком узком PR_max
     * таймер зажимается сверху и снова начинаются «холостые» poll'ы (см. таблицу
     * [AM timer adaptation] и метрику 't-Poll expiries per poll').
     *
     * При dynamic_timers == false (по умолчанию) поведение не меняется —
     * используются статические значения таймеров как раньше.
     * ================================================================ */
    bool dynamic_timers;
    /* alpha из t_SP = alpha * RTT.
     * Параметр исследования: [0; 1], по умолчанию 0.1 (частый STATUS). */
    double status_prohibit_alpha;
    /* Порог «пренебрежимого» t-StatusProhibit (мс): ниже него таймер
     * квантуется в 0 («запрет снят»); иначе — округление ВВЕРХ к сетке
     * TS 38.331. 0 допускается только при t_status_prohibit_min <= 0.
     * См. nr_rlc_am_adapt_timers(). */
    double status_prohibit_zero_band_ms;
    /* Шаг квантования таймеров, мс: 0 = сетка TS 38.331 (5 мс);
     * > 0 = арифметическая сетка с этим шагом («без квантования к 3GPP»).
     * Значения по-прежнему зажимаются диапазоном [min..max]. */
    double timer_quantum_ms;
    /* Δ_PR / Δ_RA — защитные интервалы формул (мс), см. блок выше: единственные
     * «нераспознаваемые локально» слагаемые. Раньше их роль играли T_proc,
     * T_align, T_sched и T_grant — эти ключи удалены: они не выводятся из
     * доступных сущности величин (см. комментарий к формулам). */
    double delta_pr_ms;
    double delta_ra_ms;
    /* Источник RTT (см. rlc_rtt_source_t): эфемериды (по умолчанию) или
     * измерение RLC-уровнем. */
    rlc_rtt_source_t rtt_source;
    /* RTT_offset (мс): константа, добавляемая к «эфемеридному» RTT — это
     * 2·D_Sat-GW/c фидерного плеча (спутник<->шлюз), которое модель UE-Sat не
     * считает. Для регенеративной полезной нагрузки (gNB на борту) = 0;
     * для GEO/прозрачной ПН задаёт ~540 мс. На измеренный RTT не влияет
     * (он уже включает весь фактический путь). */
    double rtt_offset_ms;
    /* beta EWMA для измеренного RTT: RTT_meas = beta·sample + (1-beta)·RTT_meas.
     * 1.0 = «последний замер». По умолчанию 0.3 (сглаживание джиттера). */
    double rtt_ewma_beta;
    int t_reassembly_min;
    int t_reassembly_max;
    int t_poll_retransmit_min;
    int t_poll_retransmit_max;
    int t_status_prohibit_min;
    int t_status_prohibit_max;
} rlc_entity_conf_t;

typedef struct rlc_config_s {
    uint32_t id;
    /* Seed детерминированного ГПСЧ генератора трафика этого RLC-инстанса.
     * Для UE берётся из channel_model.seed (или задаётся ключом "seed" в
     * rlc_config), для gNB — фиксированный/по gNB. Один и тот же конфиг даёт
     * один и тот же поток пакетов (per-entity RNG, см. rlc_sdu_arrival_tick).
     * 0 = сидировать по умолчанию (смесь id RB и константы). */
    uint32_t seed;
    rlc_entity_conf_t *srb[MAX_SRBS_PER_INST];
    rlc_entity_conf_t *drb[MAX_DRBS_PER_INST];
} rlc_config_t;
#endif // _RLC_CONFIG_H_