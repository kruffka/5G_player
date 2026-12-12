#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <malloc.h>
#include <stdatomic.h>
#include <sched.h>
#include "thread-pool.h"
#include "task_ans.h"
#include "gui/gui.h"
#include "config.h"
#include "model.h"
#include "stack/mac_nr/resource_grid_if.h"
#include "ntn_channel.h"
#include "beam_budget.h"
#include "ntn_csi.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "stack/rlc_nr/nr_rlc_entity_am.h"   /* TEMP-DIAG D1: rx_next/tx_next_ack */
#include "stack/mac_nr/NR_MAC_gNB/mac_proto.h" /* find_nr_UE() */
#include "transport/link_hal.h"
#include "pdu_codec.h"

/* HAL обмена gNB<->UE. По умолчанию local: payload — указатель (8 байт), как
 * раньше, доставка по deliver_tick. Бэкенд (local/zmq/usrp) подменяется только
 * созданием model->link_hal — код модели остаётся одинаковым. */
static nr_link_hal_t *model_hal_get(nr_model_t *m)
{
    if (m->link_hal == NULL)
        m->link_hal = nr_link_hal_create(NR_HAL_LOCAL, NULL, 0, NULL, 0);
    return (nr_link_hal_t *)m->link_hal;
}
static bool model_hal_push(nr_model_t *m, nr_hal_dir_t dir, int g, int u,
                           const void *obj, size_t sz, uint64_t deliver_tick)
{
    nr_link_hal_t *h = model_hal_get(m);
    return h && h->send(h->ctx, dir, g, u, obj, sz, deliver_tick) == 0;
}
static bool model_hal_pop(nr_model_t *m, nr_hal_dir_t dir, int g, int u,
                          void *out, size_t sz, uint64_t now_tick)
{
    nr_link_hal_t *h = model_hal_get(m);
    return h && h->recv(h->ctx, dir, g, u, out, sz, now_tick) == (int)sz;
}

/* C-RNTI UE (g,u): из UE-стека (local/both) либо выученный из UL (split gNB).
 * Определение ниже, здесь — forward: используется в
 * nr_model_recompute_channel_bler() выше по файлу. */
static inline uint32_t nr_model_ue_rnti(const nr_model_t *model, int g, int u);
/* split UE-роль: RLF-нотификация уходит на gNB по HAL (см. ниже). */
static void nr_model_split_rlf_notify(int rnti, void *ctx);

/* Lightweight per-tick barrier for the UE jobs. The generic task_ans_t uses a
 * semaphore (sem_init/sem_wait/sem_post/sem_destroy) on EVERY tick round (2 per
 * TTI, 8k TTI/s), i.e. a futex round-trip that dominates when the per-UE work
 * is small. UE jobs are short, so a spin on an atomic counter is much cheaper. */
typedef struct {
    atomic_int counter;
} ue_barrier_t;

static ue_barrier_t g_ue_bar;

static inline void ue_bar_init(ue_barrier_t *b, int n)
{
    atomic_store_explicit(&b->counter, n, memory_order_release);
}

static inline void ue_bar_done(ue_barrier_t *b)
{
    atomic_fetch_sub_explicit(&b->counter, 1, memory_order_release);
}

static inline void ue_bar_wait(ue_barrier_t *b)
{
    int spins = 0;
    while (atomic_load_explicit(&b->counter, memory_order_acquire) != 0) {
        if (++spins < 2000) {
#if defined(__x86_64__) || defined(__i386__)
            __builtin_ia32_pause();
#endif
        } else {
            sched_yield();
        }
    }
}

/* Description of one per-UE job submitted to the thread pool. Kept at the top
 * so both nr_model_init() and the worker helpers below can refer to it.
 * Одна задача обслуживает НЕСКОЛЬКО UE: u0, u0+stride, ... (см. run_ue_jobs).
 * Так пул получает по одной задаче на воркер вместо одной на UE — при 10 UE и
 * 10 воркерах это 10 push/pop и 10 пробуждений на фазу, а не на UE. */
typedef struct nr_model_ue_job_s {
    nr_model_t *model;    /* back-ref to the model               */
    int         u0;        /* первый UE индекса в этой задаче      */
    int         stride;    /* шаг по UE (= число задач)            */
    ue_barrier_t *bar;     /* tick barrier handed to every worker */
} ue_job_desc_t;

/* NTN MAC delay path (no PHY):
 * NR_Sched_Rsp_t is huge (>1MB). Delay queues store only pointers (envelope*
 * / ul_model_request_t*), never full PDU copies. Static delay is FIFO by
 * absolute slot index — non-blocking, O(1) push/pop per link. */

static void nr_model_dl_tick_mac(nr_model_t *model);
static void nr_model_ul_tick_mac(nr_model_t *model);
static void nr_model_dl_tick_phy(nr_model_t *model);
static void nr_model_ul_tick_phy(nr_model_t *model);
static void *pipe_ue_thread(void *arg);

static void log_signal_power(const char *prefix, void *data, int samples, int frame, int slot) {
    uint32_t pwr = signal_energy_nodc((const c16_t *)data, samples);
    if (pwr > 0) {
        LOG_I(MODEL, "[%s] frame=%d slot=%d samples=%d power=%u (%.1f dB)\n",
              prefix, frame, slot, samples, pwr, 10*log10((double)pwr));
    }
}

/* mac2mac TB/slot loss simulation: период пересчёта SINR/BLER в динамике
 * (спутник не "заморожен"). Раз в N слотов, а не каждый слот - геометрия
 * LEO меняется медленно относительно длительности TTI. N подобран так,
 * чтобы соответствовать ~100-500 мс independent от numerology (пересчёт
 * привязан к номеру тика, а не к времени, поэтому эффективный период в
 * мс масштабируется вместе с длительностью слота). */
#define NR_MODEL_BLER_RECOMPUTE_PERIOD_SLOTS 200

/* Период закрытия окна наблюдения DL-потерь по RLC STATUS (ключ
 * pred_lambda_fb = 1). 2000 слотов = 0.25 с при μ=3 — компромисс между шумом
 * оценки доли потерь и скоростью реакции корректора λ ((19б)). */
#define NR_MODEL_CSI_DL_OBS_SLOTS 2000

/* Период печати метрик Ф0-пилота (слотов). 8000 = 1 c сим. времени при μ=3. */
#define NR_MODEL_CSI_PRINT_PERIOD_SLOTS 8000

/* Привязка UE -> сота (индекс в beam_cells) для сотового обхода. Заполняется
 * на инициализации SDM по ближайшему центру соты; -1 = не привязана. */
static int  g_ue_cell[64];
static int  g_ue_cell_n;

/* Б3/Б4: хотя бы у одной UE задан UEs[i].on_ms != 0. Тогда пер-слотовый тик
 * гейта/метрики нужен даже при выключенном prach_gate_by_schedule: момент
 * включения UE — независимая ось (см. nr_model_prach_gate_tick). */
static int  g_prach_gate_any_on_ms;

/* Ф0-пилот: конфиг + состояние честного CSI-контура на пару (gNB, UE). */
typedef struct {
    ntn_csi_cfg_t cfg;
    ntn_csi_t     st;
    uint64_t      last_rounds0;  /* диагностика: снимок mac_stats.dl.rounds[0] */
    /* Снимки счётчиков передач TB для обратной связи корректора λ (19):
     * ul_rounds[0] — передачи PUSCH, dl_rounds[0] — передачи PDSCH. Разница с
     * предыдущим слотом означает «в этом слоте был TB» → разыгрываем исход. */
    uint64_t      last_ul_rounds;
    uint64_t      last_dl_rounds;
    /* Снимки РЕАЛЬНЫХ наблюдений gNB для корректора λ (pred_lambda_fb = 1):
     * ul.errors — CRC-ошибки PUSCH (mac_stats.ul.errors), dl.errors — потери
     * PDSCH, о которых gNB узнал из HARQ-обратной связи UE (mac_stats.dl.errors).
     * Это информационное множество бортового планировщика — в отличие от
     * локального розыгрыша исхода (pred_lambda_fb = 0). */
    uint64_t      last_ul_errors;
    uint64_t      last_dl_errors;
    /* DL-наблюдение через RLC STATUS (когда per-TB DL-исходов нет):
     * накопители переданных SDU и SDU, впервые потерянных (NACK-повтор). */
    uint64_t      dl_obs_sdu_tx_prev;
    uint64_t      dl_obs_loss_prev;
    uint64_t      dl_obs_sdu_tx;
    uint64_t      dl_obs_loss;
    uint64_t      dl_tb_acc;
    uint64_t      dl_obs_slot;
    int           dl_obs_init;
    int           dl_fb_seen;
    /* Слот последнего применения ограничения скорости λ (slew-rate). */
    uint64_t      lam_rate_slot;
    /* Диагностика дрейфа λ: суммы «сырого» и ограниченного изменения за окно
     * (дБ) для строки [CSI lam] раз в секунду. */
    double        dbg_raw_sum;
    double        dbg_cl_sum;
    uint64_t      dbg_slot;
    uint64_t      dbg_n_fb;
    uint64_t      dbg_n_err;
    /* --- UL: учёт in-flight и предсказание бэклога (ключ ul_pred_enable) -----
     * granted/delivered копятся по изменениям sched_ul_bytes (положительные
     * скачки = выданные TB, отрицательные = принятые данные): это даёт
     * «grant waste» = 1 − delivered/granted без новых счётчиков в MAC. */
    double   ul_granted_b;       /* Σ выданных байт (cum) */
    double   ul_delivered_b;     /* Σ принятых байт (cum) */
    int64_t  ul_prev_sched_b;
    uint64_t ul_granted_win, ul_delivered_win; /* за окно печати */
    double   lam_hat_bps;        /* оценка интенсивности прихода, байт/слот */
    double   ul_prev_est_b;      /* предыдущее значение estimated_ul_buffer */
    uint64_t ul_last_bsr_slot;   /* слот последнего обновления BSR-оценки */
    double   sum_inflight_b, sum_annot;  /* для печати среднего in-flight */
    double   sum_bhat_b;
    /* --- Оконные метрики (окно NR_MODEL_CSI_WIN_SLOTS) для проверки
     * аналитической модели адаптации MCS (марковская цепь по MCS): нужны
     * выборочные распределения оценки SINR (mu, sigma), фактического BLER и
     * гистограмма состояний MCS. --- */
    double   w_mu, w_sig, w_mcs, w_pact, w_sq_mu, w_n;
    uint64_t w_hist[NR_NUM_MCS];
    /* Честные счётчики MAC (ul_granted_bytes/ul_useful_bytes): снимки для окон */
    uint64_t ul_prev_granted, ul_prev_useful;
    /* По-слотовая оценка интенсивности прихода (байт/слот) по фактическому
     * полезному потоку: λ̂ = EWMA(Δuseful) с окном ~1 с (8000 слотов при μ=3).
     * Оценка по «скачкам BSR» оказалась смещённой (BSR квантуется и
     * пересчитывается приёмами), что давало пере-грант — см. отчёт Ф3. */
    uint64_t ul_prev_useful_slot;
    double   lam_slot_ewma;
    /* Bootstrap оценки прихода: λ̂_boot = max(полезный поток, 0.5·выданный).
     * «Затравка» по выданному потоку устраняет замкнутый круг «нет грантов →
     * нет полезного потока → λ̂ = 0 → нет грантов». */
    uint64_t ul_prev_granted_slot;
    double   lam_grant_ewma;
    double   lam_boot_slot;
    /* Снимок последнего BSR (значение оценки буфера и слот) — опорная точка для
     * НЕнакапливающейся интерполяции бэклога между отчётами. */
    double   bsr_last_b;
} nr_model_csi_slot_t;

/* ================= SDM: многолучевая работа (space-division multiplexing) ====
 * Физика межлучевых помех — в ntn_channel.c (nr_sdm_*), здесь — состояние на
 * gNB и вывод метрик. SDM включается ТОЛЬКО если в конфиге задано
 * beam_config.sdm.mode = 1 И задействовано >= 2 лучей (beam_config.num_beams):
 * при выключенном SDM не выполняется ни одна операция, и SINR/BLER со всеми
 * прежними метриками остаются бит-в-бит такими же (заглушка помех
 * NR_CHANNEL_I_DB = +2 дБ внутри nr_sinr_cache_t::sinr_const продолжает жить).
 * Конфиг: nr_sdm_config_t (stack/mac_nr/mac_config.h), разбор — config.c
 * (объект "sdm" внутри "beam_config" либо ключ "sdm" на верхнем уровне).
 * ========================================================================== */
#define NR_MODEL_SDM_MAX_UE 1024   /* предел числа UE в SDM-раскладке одного gNB */

typedef struct {
    nr_sdm_beams_t beams;                  /* геометрия лучей + диаграмма A(θ)    */
    nr_sdm_slot_t  slot;                   /* снимок слота: занятость и C/N       */
    bool           ready;                  /* геометрия построена и валидна       */
    int            n_beams;                /* число лучей (<= MAX_NUM_BEAM_PERIODS) */
    double         ewma_alpha;             /* α сглаживания занятости (activity=ewma) */
    double         act_dl_ewma[NR_SDM_MAX_BEAMS]; /* прошлые значения занятости    */
    double         act_ul_ewma[NR_SDM_MAX_BEAMS];
    /* --- результаты последнего слота; индекс = номер UE в конфиге ----------- */
    uint8_t        active[NR_MODEL_SDM_MAX_UE];     /* 1 = UE в раскладке SDM    */
    uint8_t        serving[NR_MODEL_SDM_MAX_UE];    /* обслуживающий луч         */
    /* Собственный (SDM) выбор луча и его валидность: опора гистерезиса между
     * слотами. В стек MAC (nrUE->UE_beam_index) НЕ пишем — SSB-логика MAC
     * переключает UE по своим измерениям, и запись из модели приводила к
     * ping-pong (5970 смен модели против 5967 смен MAC за 10 с прогона). */
    uint8_t        sdm_beam[NR_MODEL_SDM_MAX_UE];
    uint8_t        sdm_beam_valid[NR_MODEL_SDM_MAX_UE];
    double         cos_theta[NR_MODEL_SDM_MAX_UE][NR_SDM_MAX_BEAMS];
    double         cos_theta_ul[NR_MODEL_SDM_MAX_UE][NR_SDM_MAX_BEAMS];
    int            last_pointing_phase_dl;
    int            last_pointing_phase_ul;
    uint64_t       last_pointing_cycle_dl;
    uint64_t       last_pointing_cycle_ul;
    /* follow_dl: последние соты UL-лучей (чтобы не пересчитывать каждый слот) */
    bool           ul_follow_prev_valid;
    int            ul_follow_prev[MAX_NUM_BEAM_PERIODS];
    double         snr_common_dl[NR_MODEL_SDM_MAX_UE]; /* C/N без помех, дБ      */
    double         snr_common_ul[NR_MODEL_SDM_MAX_UE];
    nr_sdm_sinr_t  res_dl[NR_MODEL_SDM_MAX_UE];        /* SINR с помехами        */
    nr_sdm_sinr_t  res_ul[NR_MODEL_SDM_MAX_UE];
    uint64_t       switches_total;                     /* смен лучей (диагностика) */
} nr_model_sdm_t;

/* Состояние SDM для gNB g; NULL, если массив SDM не выделен (SDM выключен). */
static inline nr_model_sdm_t *nr_model_sdm_state(nr_model_t *model, int g)
{
    if (model == NULL || model->sdm == NULL || model->cfg == NULL ||
        g < 0 || g >= model->cfg->num_gNBs)
        return NULL;
    return &((nr_model_sdm_t *)model->sdm)[g];
}

/* Занятость луча в DL, 0..1 (доля занятых PRB полосы в текущем слоте).
 * Источник — EMA, которую планировщик обновляет при каждой выдаче слота
 * (nr_mac_gnb_t::beam_dl_load, см. src/gnb/gnb_api.c). Это ФАКТИЧЕСКАЯ
 * переиспользуемость ресурса между лучами — именно она и создаёт помехи. */
static double nr_model_sdm_act_dl(const nr_mac_gnb_t *mac, int beam)
{
    if (mac == NULL || beam < 0 || beam >= MAX_NUM_BEAM_PERIODS)
        return 0.0;
    const double a = mac->beam_dl_load[beam];
    if (!(a > 0.0))
        return 0.0;
    return (a < 1.0) ? a : 1.0;
}

/* Занятость луча в UL. Штатный источник — карта vrb_map_UL этого луча в
 * кольцевом буфере (ul_buffer_index), т.е. фактически выданные UL-гранты.
 * Если карта недоступна или в текущем слоте пуста (прогоны без UL-трафика),
 * берётся DL-оценка — консервативный верх: UL-помехи считаются, а не
 * обнуляются «по недосмотру». Осознанное упрощение уровня MAC2MAC. */
static double nr_model_sdm_act_ul(nr_model_t *model, const nr_mac_gnb_t *mac,
                                  int beam, double act_dl)
{
    if (mac == NULL || beam < 0 || beam >= MAX_NUM_BEAM_PERIODS)
        return act_dl;
    if (mac->vrb_map_UL_size <= 0 || model->slots_per_frame <= 0)
        return act_dl;
    const uint16_t *row = mac->common_channels[0].vrb_map_UL[beam];
    if (row == NULL)
        return act_dl;
    const int idx = ul_buffer_index(model->frame, model->slot,
                                    model->slots_per_frame, mac->vrb_map_UL_size);
    if (idx < 0)
        return act_dl;
    const uint16_t *prbs = &row[(size_t)idx * MAX_BWP_SIZE];
    int lim = MAX_BWP_SIZE;
    if (mac->mac_config && mac->mac_config->scc.dl_carrierBandwidth > 0 &&
        mac->mac_config->scc.dl_carrierBandwidth < lim)
        lim = mac->mac_config->scc.dl_carrierBandwidth;
    int used = 0;
    for (int rb = 0; rb < lim; rb++)
        if (prbs[rb] != 0)
            used++;
    if (used == 0)
        return act_dl;
    const double a = (double)used / (double)lim;
    return (a < 1.0) ? a : 1.0;
}

/* Пересчёт SDM-состояния всех gNB в текущем слоте: занятость лучей, C/N каждого
 * UE без помех, выбор луча по SSB-RSRP и SINR с межлучевыми помехами.
 * Вызывается из nr_model_tick() ПОСЛЕ обновления эфемерид спутника и ДО
 * nr_model_recompute_channel_bler(), чтобы BLER планировщика в этом же слоте
 * считался по SINR с помехами. При выключенном SDM — ранний выход, ни одна
 * метрика не меняется. */

/* Наведение лучей по расписанию обхода: центры лучей ставятся в центры сот,
 * которые луч обслуживает в текущей фазе. Без этого SINR считается по
 * статическим (синтетическим) центрам, и обход не влияет на физику.
 * ВАЖНО: вызывается только при смене фазы — пересчёт дешёвый, но зачем чаще.
 */
/* --- диагностика: слоты DL-данных по сотам (Jain по времени) ---------------
 * Считаем, сколько слотов DL-фаз данных реально отдано каждой соте с учётом
 * runtime-выбора правила. Включено только при SIM_HOP_VISIT_LOG=1: по
 * умолчанию лог и поведение прежние (проверяется побитово). */
static uint64_t g_hop_visit_data_slots[NR_BEAM_BUDGET_MAX_CELLS];
static int g_hop_visit_log = -1;

static int hop_visit_log_enabled(void)
{
    if (g_hop_visit_log < 0)
        g_hop_visit_log = (getenv("SIM_HOP_VISIT_LOG") != NULL) ? 1 : 0;
    return g_hop_visit_log;
}

/* Учёт времени данных по сотам: один раз на (цикл, фаза) прибавляем слоты
 * фазы к соте, которую реально обслуживает луч. Для dynamic-правил берём
 * cell_hop_rt_cell (выбор планировщика), для static — расписание. */
static void hop_visit_count_phase(nr_mac_gnb_t *mac)
{
    if (!hop_visit_log_enabled())
        return;
    NR_beam_info_t *bi = &mac->beam_info;
    const gnb_mac_config_t *mc = mac->mac_config;
    if (mc == NULL || !bi->cell_hop_enabled || bi->cell_hop_n_phases <= 0 ||
        bi->cell_hop_period_slots <= 0)
        return;
    const uint64_t abs_slot = bi->cell_hop_abs_slot;
    int s = (int)(abs_slot % (uint64_t)bi->cell_hop_period_slots);
    int p = 0;
    for (; p < bi->cell_hop_n_phases; p++) {
        if (s < bi->cell_hop_phase_slots[p])
            break;
        s -= bi->cell_hop_phase_slots[p];
    }
    if (p >= bi->cell_hop_n_phases)
        p = bi->cell_hop_n_phases - 1;
    if (bi->cell_hop_phase_type[p] != 1)
        return;   /* только фазы данных */
    static int last_p = -1;
    static uint64_t last_cycle = (uint64_t)-1;
    const uint64_t cycle = abs_slot / (uint64_t)bi->cell_hop_period_slots;
    if (p == last_p && cycle == last_cycle)
        return;
    last_p = p;
    last_cycle = cycle;
    const int slots = bi->cell_hop_phase_slots[p];
    const int use_rt = (bi->cell_hop_policy != 0 &&
                        bi->cell_hop_rt_phase == p);
    for (int b = 0; b < bi->beams_per_period && b < MAX_NUM_BEAM_PERIODS; b++) {
        const int c = use_rt ? bi->cell_hop_rt_cell[b] : bi->cell_hop_cells[p][b];
        if (c < 0 || c >= mc->num_beam_cells || c >= NR_BEAM_BUDGET_MAX_CELLS)
            continue;
        g_hop_visit_data_slots[c] += (uint64_t)slots;
    }
}

static void nr_model_update_beam_pointing_direction(nr_model_t *model, int g,
                                                    nr_model_sdm_t *sd, bool ul)
{
    if (model == NULL || sd == NULL || model->cfg == NULL)
        return;
    gnb_mac_config_t *mc = model->cfg->gNBs[g].mac;
    if (mc == NULL || model->gNBs == NULL || model->gNBs[g] == NULL ||
        model->gNBs[g]->stack.mac == NULL)
        return;
    const NR_beam_info_t *bi = &model->gNBs[g]->stack.mac->beam_info;

    /* UL-луч в слоте s повторяет DL-выбор из слота s − K (FDD, единственный
     * режим). Соты берём из кольцевой истории DL. */
    if (ul) {
        if (!bi->cell_hop_enabled || bi->cell_hop_period_slots <= 0)
            return;
        const int koff_ms = mc->cellSpecificKoffset_r17;
        const int k2_slots = (mc->pusch_k2_slots > 0) ? mc->pusch_k2_slots : 6;
        const int koff = (model->slots_per_frame / 10) * koff_ms + k2_slots;
        const uint64_t back = (model->tick > (uint64_t)koff)
                                  ? model->tick - (uint64_t)koff : 0;
        const int idx = (int)(back % (uint64_t)bi->cell_hop_period_slots);
        int cur[MAX_NUM_BEAM_PERIODS];
        for (int b = 0; b < sd->beams.n_beams && b < MAX_NUM_BEAM_PERIODS; b++)
            cur[b] = (idx >= 0 && idx < NR_HOP_HIST_MAX)
                         ? bi->cell_hop_dl_hist[b][idx] : -1;
        if (sd->ul_follow_prev_valid) {
            bool changed = false;
            for (int b = 0; b < sd->beams.n_beams && b < MAX_NUM_BEAM_PERIODS; b++)
                changed |= (cur[b] != sd->ul_follow_prev[b]);
            if (!changed)
                return;
        }
        sd->ul_follow_prev_valid = true;
        for (int b = 0; b < sd->beams.n_beams && b < MAX_NUM_BEAM_PERIODS; b++) {
            sd->ul_follow_prev[b] = cur[b];
            const int c = cur[b];
            if (c < 0 || c >= mc->num_beam_cells)
                continue;   /* соты нет — луч не наводим */
            const double la = mc->beam_cells[c].lat;
            const double lo = mc->beam_cells[c].lon;
            double ecef[3];
            nr_sdm_lla_to_ecef_public(la, lo, 0.0, ecef);
            memcpy(sd->beams.cell_ecef_ul_km[b], ecef, sizeof(ecef));
            sd->beams.cell_lat_ul[b] = la;
            sd->beams.cell_lon_ul[b] = lo;
        }
        return;
    }

    const bool use_ul = ul && bi->cell_hop_ul_n_phases > 0 &&
                        bi->cell_hop_ul_period_slots > 0;
    const int n_phases = use_ul ? bi->cell_hop_ul_n_phases : bi->cell_hop_n_phases;
    const int period = use_ul ? bi->cell_hop_ul_period_slots : bi->cell_hop_period_slots;
    if (!bi->cell_hop_enabled || n_phases <= 0 || period <= 0)
        return;

    const uint64_t abs_slot = model->tick;
    const uint64_t cycle = abs_slot / (uint64_t)period;
    int s = (int)(abs_slot % (uint64_t)period);
    int p = 0;
    for (; p < n_phases; p++) {
        const int phase_slots = use_ul ? bi->cell_hop_ul_phase_slots[p]
                                       : bi->cell_hop_phase_slots[p];
        if (s < phase_slots)
            break;
        s -= phase_slots;
    }
    if (p >= n_phases)
        p = n_phases - 1;
    int *last_phase = use_ul ? &sd->last_pointing_phase_ul
                             : &sd->last_pointing_phase_dl;
    uint64_t *last_cycle = use_ul ? &sd->last_pointing_cycle_ul
                                  : &sd->last_pointing_cycle_dl;
    if (p == *last_phase && cycle == *last_cycle)
        return;
    *last_phase = p;
    *last_cycle = cycle;

    const int phase_type = use_ul ? bi->cell_hop_ul_phase_type[p]
                                  : bi->cell_hop_phase_type[p];
    const int (*schedule_cells)[MAX_NUM_BEAM_PERIODS] =
        use_ul ? bi->cell_hop_ul_cells : bi->cell_hop_cells;
    const int use_rt = !use_ul && bi->cell_hop_policy != 0 &&
                       phase_type == 1 && bi->cell_hop_rt_phase == p;
    if (!use_ul && getenv("SIM_HOP_POINT_LOG") != NULL && phase_type == 1) {
        for (int b = 0; b < sd->beams.n_beams && b < MAX_NUM_BEAM_PERIODS; b++) {
            LOG_I(NR_MODEL,
                  "[hop point] t=%llu phase=%d beam=%d cell=%d sched=%d "
                  "rt_phase=%d rt_cell=%d use_rt=%d\n",
                  (unsigned long long)abs_slot, p, b,
                  use_rt ? bi->cell_hop_rt_cell[b] : schedule_cells[p][b],
                  bi->cell_hop_cells[p][b], bi->cell_hop_rt_phase,
                  bi->cell_hop_rt_cell[b], use_rt);
        }
    }
    for (int b = 0; b < sd->beams.n_beams && b < MAX_NUM_BEAM_PERIODS; b++) {
        const int c = use_rt ? bi->cell_hop_rt_cell[b] : schedule_cells[p][b];
        if (c < 0 || c >= mc->num_beam_cells)
            continue;   /* соты нет — луч не наводим (простой/служебная фаза) */
        const double la = mc->beam_cells[c].lat;
        const double lo = mc->beam_cells[c].lon;
        double ecef[3];
        nr_sdm_lla_to_ecef_public(la, lo, 0.0, ecef);
        double (*centers)[3] = use_ul ? sd->beams.cell_ecef_ul_km
                                      : sd->beams.cell_ecef_km;
        double *lat = use_ul ? sd->beams.cell_lat_ul : sd->beams.cell_lat;
        double *lon = use_ul ? sd->beams.cell_lon_ul : sd->beams.cell_lon;
        memcpy(centers[b], ecef, sizeof(ecef));
        lat[b] = la;
        lon[b] = lo;
    }
}

static void nr_model_sdm_slot_update(nr_model_t *model)
{
    if (model == NULL || model->sdm == NULL || model->cfg == NULL)
        return;

    nr_model_config_t *cfg = model->cfg;
    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_model_sdm_t *sd = nr_model_sdm_state(model, g);
        nr_gnb_t *gNB = model->gNBs ? model->gNBs[g] : NULL;
        nr_mac_gnb_t *mac = (gNB && gNB->stack.mac) ? gNB->stack.mac : NULL;
        if (sd == NULL || !sd->ready || mac == NULL)
            continue;

        const gnb_mac_config_t *mcfg = mac->mac_config;
        const int nb = sd->n_beams;
        const int n_ue = cfg->num_UEs;
        const double sat_ecef_km[3] = { gNB->x_ecef, gNB->y_ecef, gNB->z_ecef };

        /* --- 1. Занятость лучей в этом слоте + снимок слота --------------- */
        nr_sdm_slot_begin(&sd->slot, nb);
        if (mcfg && mcfg->sdm.freq_reuse)
            sd->slot.freq_reuse = 1;
        for (int b = 0; b < nb; b++) {
            double a_dl = nr_model_sdm_act_dl(mac, b);
            double a_ul = nr_model_sdm_act_ul(model, mac, b, a_dl);
            if (mcfg && mcfg->sdm.activity_ewma) {
                /* Дополнительное сглаживание поверх планировщика:
                 * activity = α·(текущая) + (1-α)·(прошлая). */
                const double al = sd->ewma_alpha;
                a_dl = al * a_dl + (1.0 - al) * sd->act_dl_ewma[b];
                a_ul = al * a_ul + (1.0 - al) * sd->act_ul_ewma[b];
            }
            sd->act_dl_ewma[b] = a_dl;
            sd->act_ul_ewma[b] = a_ul;
            nr_sdm_slot_set_activity(&sd->slot, b, a_dl, a_ul);
            mac->beam_activity_dl[b] = (float)a_dl;
            mac->beam_activity_ul[b] = (float)a_ul;
        }
        nr_model_update_beam_pointing_direction(model, g, sd, false);
        nr_model_update_beam_pointing_direction(model, g, sd, true);
        nr_sdm_slot_fill_cos_cell(&sd->slot, &sd->beams, sat_ecef_km);

        /* --- 2. Проход 1: C/N без помех, cos_theta и выбор луча ----------- */
        int load_est[NR_SDM_MAX_BEAMS] = {0};
        for (int b = 0; b < nb; b++)
            load_est[b] = mac->beam_ue_count[b];
        for (int u = 0; u < n_ue && u < NR_MODEL_SDM_MAX_UE; u++) {
            sd->active[u] = 0;
            nr_ue_t *UE = (model->UEs) ? model->UEs[u] : NULL;
            nr_channel_t *ch = model->channel ? &model->channel[g][u] : NULL;
            if (UE == NULL || UE->stack.mac == NULL || ch == NULL || !ch->is_active)
                continue;
            const nr_channel_model_cfg_t *cm = &cfg->UEs[u].channel_model;

            /* C/N без помех: статика — из конфига, динамика — быстрый
             * линк-бюджет по текущей орбите. Из обоих снимается заглушка
             * NR_CHANNEL_I_DB: её роль теперь играет вычисленный I/N. */
            double snr_common;
            if (cm->is_static) {
                snr_common = cm->sinr_dl_db + NR_CHANNEL_I_DB;
            } else {
                const double d_m = ch->mac_link.active ? ch->mac_link.distance_m
                                                      : ch->dl.cur_distance_m;
                if (d_m <= 0.0)
                    continue;
                snr_common = nr_channel_calc_sinr_fast(&ch->sinr_cache, d_m, sat_ecef_km)
                           + NR_CHANNEL_I_DB;
            }

            NR_UE_info_t *nrUE = find_nr_UE(&mac->UE_info, UE->stack.mac->crnti);
            if (nrUE == NULL)
                continue;      /* UE ещё не подключён (RA) — метрики не публикуем */

            int beam = (int)nrUE->UE_beam_index;
            if (beam < 0 || beam >= nb)
                beam = 0;      /* луч неизвестен/вне диапазона — считаем нулевым */

            for (int b = 0; b < nb; b++) {
                sd->cos_theta[u][b] = nr_sdm_cos_theta(&sd->beams, b, sat_ecef_km,
                                                       ch->sinr_cache.ue_ecef_km);
                sd->cos_theta_ul[u][b] = nr_sdm_cos_theta_direction(
                    &sd->beams, b, sat_ecef_km, ch->sinr_cache.ue_ecef_km, true);
            }

            /* Выбор луча по «SSB-RSRP»: RSRP_b = C/N + A(θ_ue,b) — усиление
             * приёмной антенны UE общее для всех лучей и сокращается. Опорой
             * гистерезиса служит ПРЕДЫДУЩИЙ выбор модели (sd->sdm_beam), а не
             * значение стека MAC: SSB-логика MAC переключает UE каждый слот по
             * своим измерениям, поэтому запись в nrUE->UE_beam_index давала
             * ping-pong (5970 смен модели против 5967 смен MAC за 10 с).
             * Выбор SDM — «советующий»: по нему считаются метрики и помехи,
             * стек MAC при этом не трогаем. */
            /* При обходе лучей (beam_hopping_mode 3) луч UE задается его сотой
             * из расписания, поэтому RSRP-выбор не имеет смысла и только
             * переключал бы его каждый слот (лог 4,9 млн строк на прогон).
             * Выбор луча выполняем только вне привязки к сотaм. */
            const int hop_forced_beam =
                (mcfg != NULL && mcfg->beam_hopping_mode == 3 && u < g_ue_cell_n &&
                 u < 64 && g_ue_cell[u] >= 0)
                    ? (int)mcfg->beam_cells[g_ue_cell[u]].beam
                    : -1;
            if (mcfg && mcfg->sdm.rsrp_report && hop_forced_beam < 0) {
                /* Multi-CC (T6): UE привязан к CC при attach (cc_assoc_mode >= 1),
                 * а луч i обслуживает CC beam_to_cc(i) = i mod C. Физически UE
                 * может приниматься только лучами СВОЕГО CC — иначе UE,
                 * ассоциированный на CC2 с плохим RSRP луча 2, «перепрыгивал»
                 * в модели на луч 0 (CC0) и получал его SINR, хотя планировщик
                 * продолжал обслуживать его на CC2. Это обнуляло стоимость
                 * слепой load-aware ассоциации и делало SINR-режим бессмысленным
                 * (см. описание асимметрии).
                 * Правило: при C > 1 кандидаты ограничиваются лучами с
                 * beam_to_cc(b) == UE_CC_id; при одном CC поведение прежнее
                 * (бит-в-бит). */
                const bool cc_locked = (mac->num_cc > 1) &&
                                       (nrUE->UE_CC_id < mac->num_cc);
                const int  ue_cc     = cc_locked ? (int)nrUE->UE_CC_id : -1;
                int cur = sd->sdm_beam_valid[u] ? (int)sd->sdm_beam[u] : beam;
                if (cc_locked && beam_to_cc(mac, cur) != ue_cc) {
                    /* текущий луч не принадлежит CC UE — стартуем с первого
                     * луча своего CC, чтобы опора гистерезиса была допустимой */
                    for (int b = 0; b < nb; b++)
                        if (beam_to_cc(mac, b) == ue_cc) { cur = b; break; }
                }
                int    best = cur;
                double rsrp_b[NR_SDM_MAX_BEAMS];
                double best_rsrp = snr_common +
                                   nr_sdm_rolloff_db(&sd->beams, sd->cos_theta[u][cur]);
                rsrp_b[cur] = best_rsrp;
                for (int b = 0; b < nb; b++) {
                    if (b == cur)
                        continue;
                    rsrp_b[b] = snr_common +
                                nr_sdm_rolloff_db(&sd->beams, sd->cos_theta[u][b]);
                    if (cc_locked && beam_to_cc(mac, b) != ue_cc)
                        continue;      /* луч другого CC — недопустим */
                    if (rsrp_b[b] > best_rsrp + mcfg->sdm.beam_hyst_db) {
                        best_rsrp = rsrp_b[b];
                        best = b;
                    }
                }

                int target = best;
                /* SINR-aware load balancing: переводим UE на менее загруженный
                 * луч только если его прогнозируемый SINR не хуже SINR лучшего
                 * луча более чем на load_sinr_margin_db. Прошлый вариант по
                 * числу UE уводил UE на луч с C/I 13 дБ — это запрещено. */
                if (mcfg->sdm.load_aware) {
                    const int cur_load = load_est[cur];
                    const double ref_sinr =
                        nr_sdm_ue_sinr(&sd->beams, &sd->slot, best,
                                       sd->cos_theta[u], snr_common, false, NULL).sinr_db;
                    target = cur;
                    int alt = -1;
                    int alt_load = 1000000;
                    double alt_sinr = -1e9;
                    for (int b = 0; b < nb; b++) {
                        if (b == cur)
                            continue;
                        if (cc_locked && beam_to_cc(mac, b) != ue_cc)
                            continue;  /* луч другого CC — недопустим */
                        if (load_est[b] + 1 >= cur_load)
                            continue;
                        const double cand_sinr =
                            nr_sdm_ue_sinr(&sd->beams, &sd->slot, b,
                                           sd->cos_theta[u], snr_common, false, NULL).sinr_db;
                        if (cand_sinr + mcfg->sdm.load_sinr_margin_db < ref_sinr)
                            continue;
                        if (load_est[b] < alt_load ||
                            (load_est[b] == alt_load && cand_sinr > alt_sinr)) {
                            alt = b;
                            alt_load = load_est[b];
                            alt_sinr = cand_sinr;
                        }
                    }
                    if (alt >= 0) {
                        target = alt;
                        best_rsrp = rsrp_b[alt];
                    }
                    if (target != cur) {
                        load_est[cur]--;
                        load_est[target]++;
                    }
                }

                if (target != cur) {
                    /* Диагностика выбора луча: строка на смену луча на слот —
                     * 94 % объёма лога (замер: 1,7 млн строк за 60 с). В кампании
                     * выключается env SIM_SDM_LOG=0; по умолчанию включена, поэтому
                     * поведение и логи по умолчанию не меняются (бит-в-бит). */
                    const char *sdm_log = getenv("SIM_SDM_LOG");
                    const int sdm_log_on = (sdm_log != NULL) ? (atoi(sdm_log) != 0) : 0;
                    if (sdm_log_on)
                        LOG_I(NR_MODEL,
                              "[SDM] gNB %d UE %d: beam %d -> %d (RSRP %.1f dB, hyst %.1f dB%s)\n",
                              g, u, cur, target, best_rsrp, mcfg->sdm.beam_hyst_db,
                              mcfg->sdm.load_aware ? ", SINR-aware load" : "");
                    if (nrUE->uid < MAX_MOBILES_PER_GNB)
                        mac->counters.ue_stats[nrUE->uid].beam_switches++;
                    sd->switches_total++;
                }
                sd->sdm_beam[u] = (uint8_t)target;
                sd->sdm_beam_valid[u] = 1;
                beam = target;
                /* При load_aware ассоциацию ведёт SDM-модель: стек MAC не должен
                 * перебивать её своим SSB-RSRP выбором. */
                if (mcfg->sdm.load_aware) {
                    nrUE->UE_beam_index = (uint8_t)target;
                    nrUE->last_beam_rsrp = (int)(best_rsrp + 0.5);
                }
                /* Сотовый обход: привязываем UE к ближайшей соте, а луч
                 * принудительно — к лучу, закреплённому за этой сотой в
                 * расписании (beam_cells[cell].beam). Иначе RSRP-выбор луча
                 * может разойтись с расписанием, и UE в соте, обслуживаемой
                 * другим лучом, никогда не получит грант. */
                if (u < g_ue_cell_n && u < 64 && g_ue_cell[u] >= 0) {
                    nrUE->UE_cell_index = (int16_t)g_ue_cell[u];
                    if (mcfg != NULL && mcfg->beam_hopping_mode == 3) {
                        const int cb = (int)mcfg->beam_cells[g_ue_cell[u]].beam;
                        if (cb >= 0 && cb < nb) {
                            nrUE->UE_beam_index = (uint8_t)cb;
                            beam = cb;
                            sd->sdm_beam[u] = (uint8_t)cb;
                            sd->sdm_beam_valid[u] = 1;
                        }
                    }
                }
            }

            sd->serving[u] = (uint8_t)beam;
            sd->snr_common_dl[u] = snr_common;
            sd->snr_common_ul[u] = snr_common;  /* UL: та же геометрия, что и была */
            sd->active[u] = 1;
            nr_sdm_slot_add_ue(&sd->slot, beam, snr_common, snr_common);
        }

        /* --- 3. Проход 2: SINR с помехами + вывод метрик ------------ */
        for (int b = 0; b < nb; b++)
            mac->beam_ue_count[b] = (uint8_t)sd->slot.n_ue[b];
        for (int b = nb; b < MAX_NUM_BEAM_PERIODS; b++) {
            mac->beam_activity_dl[b] = 0.0f;
            mac->beam_activity_ul[b] = 0.0f;
            mac->beam_ue_count[b] = 0;
        }

        for (int u = 0; u < n_ue && u < NR_MODEL_SDM_MAX_UE; u++) {
            if (!sd->active[u])
                continue;
            nr_ue_t *UE = (model->UEs) ? model->UEs[u] : NULL;
            if (UE == NULL || UE->stack.mac == NULL)
                continue;
            NR_UE_info_t *nrUE = find_nr_UE(&mac->UE_info, UE->stack.mac->crnti);
            if (nrUE == NULL)
                continue;
            const int serving = sd->serving[u];
            /* I5: доля PRB гранта UE, занятых соседним лучом b (per-PRB помеха).
             * vrb_map[b][prb] != 0 — PRB занят лучом b (любой символ). rbStart —
             * BWP-относительный; для стенда BWP стартует с 0 (стандартный конфиг). */
            double ovlp[NR_SDM_MAX_BEAMS];
            for (int b = 0; b < NR_SDM_MAX_BEAMS; b++)
                ovlp[b] = 0.0;
            if (mcfg && mcfg->sdm.interf_per_prb) {
                const uint16_t rbs = nrUE->UE_sched_ctrl.sched_pdsch.rbSize;
                const uint16_t rb0 = nrUE->UE_sched_ctrl.sched_pdsch.rbStart;
                if (rbs > 0) {
                    /* Грант UE известен: пересечение с картой соседа по PRB гранта. */
                    for (int b = 0; b < nb; b++) {
                        if (b == serving)
                            continue;
                        int hit = 0;
                        for (int p = 0; p < rbs && rb0 + p < 275; p++)
                            if (mac->common_channels[0].vrb_map[b][rb0 + p] != 0)
                                hit++;
                        ovlp[b] = (double)hit / (double)rbs;
                    }
                } else {
                    /* Fallback (I5-rework): в этом форке sched_pdsch.rbSize не
                     * заполняется, поэтому footprint UE берётся как карта PRB его
                     * обслуживающего луча (UE делят PRB луча, PF без stagger
                     * раскладывает их непрерывно). Доля занятых соседом PRB
                     * собственного луча = вероятность совпадения на PRB UE. */
                    const int lim = (mac->mac_config && mac->mac_config->scc.dl_carrierBandwidth > 0)
                                        ? mac->mac_config->scc.dl_carrierBandwidth : MAX_BWP_SIZE;
                    const uint16_t *map_serv = mac->common_channels[0].vrb_map[serving];
                    int used_serv = 0;
                    if (map_serv)
                        for (int rb = 0; rb < lim && rb < MAX_BWP_SIZE; rb++)
                            if (map_serv[rb]) used_serv++;
                    if (used_serv > 0) {
                        for (int b = 0; b < nb; b++) {
                            if (b == serving)
                                continue;
                            const uint16_t *map_b = mac->common_channels[0].vrb_map[b];
                            if (map_b == NULL)
                                continue;
                            int hit = 0;
                            for (int rb = 0; rb < lim && rb < MAX_BWP_SIZE; rb++)
                                if (map_serv[rb] && map_b[rb]) hit++;
                            ovlp[b] = (double)hit / (double)used_serv;
                        }
                    }
                }
            }
            const double *ovp = (mcfg && mcfg->sdm.interf_per_prb) ? ovlp : NULL;
            sd->res_dl[u] = nr_sdm_ue_sinr(&sd->beams, &sd->slot, serving,
                                           sd->cos_theta[u], sd->snr_common_dl[u], false, ovp);
            sd->res_ul[u] = nr_sdm_ue_sinr(&sd->beams, &sd->slot, serving,
                                           sd->cos_theta_ul[u], sd->snr_common_ul[u], true, ovp);
            /* SFR: классификация «край/центр» по rolloff своего луча. Краевой UE
             * обслуживается в защищённой зоне без межлучевой помехи (реализация
             * уровня модели; реальная раскладка PRB по зонам — отдельный шаг). */
            sd->res_dl[u].edge = 0;
            sd->res_ul[u].edge = 0;
            if (mcfg && mcfg->sdm.sfr_enabled) {
                if (sd->res_dl[u].rolloff_db < mcfg->sdm.sfr_edge_roll_db) {
                    sd->res_dl[u].edge = 1;
                    sd->res_ul[u].edge = 1;
                }
            }
            if (nrUE->uid >= MAX_MOBILES_PER_GNB)
                continue;
            /* Вывод per-UE SDM-метрик (таблица счётчиков gNB). */
            mac->counters.ue_stats[nrUE->uid].beam_idx        = (uint8_t)serving;
            mac->counters.ue_stats[nrUE->uid].beam_rolloff_db = (float)sd->res_dl[u].rolloff_db;
            mac->counters.ue_stats[nrUE->uid].beam_cn_db      = (float)sd->snr_common_dl[u];
            mac->counters.ue_stats[nrUE->uid].beam_ci_db      = (float)sd->res_dl[u].ci_db;
            mac->counters.ue_stats[nrUE->uid].beam_inter_db   = (float)sd->res_dl[u].inter_db;
            mac->counters.ue_stats[nrUE->uid].beam_ul_ci_db   = (float)sd->res_ul[u].ci_db;
            mac->counters.ue_stats[nrUE->uid].beam_n_interf   = (uint8_t)sd->res_dl[u].n_interf;
            mac->counters.ue_stats[nrUE->uid].beam_n_ue       = (float)sd->slot.n_ue[serving];
        }
    }
}

/* Инициализация SDM-состояния модели: параметры диаграммы лучей + их геометрия.
 * Вызывается один раз из nr_model_init(). Если SDM выключен во ВСЕХ gNB, ничего
 * не выделяется и ни один слот SDM не считается (нулевые накладные расходы). */
static void nr_model_sdm_model_init(nr_model_t *model)
{
    nr_model_config_t *cfg = model->cfg;
    if (cfg == NULL || cfg->num_gNBs <= 0)
        return;

    int n_enabled = 0;
    for (int g = 0; g < cfg->num_gNBs; g++) {
        const gnb_mac_config_t *mc = cfg->gNBs[g].mac;
        if (mc != NULL && mc->sdm.mode == 1 && mc->beam_num >= 2)
            n_enabled++;
    }
    if (n_enabled == 0)
        return;                     /* SDM выключен — состояние не нужно */

    nr_model_sdm_t *arr = calloc((size_t)cfg->num_gNBs, sizeof(nr_model_sdm_t));
    if (arr == NULL) {
        LOG_E(NR_MODEL, "SDM state calloc failed (SDM disabled)\n");
        return;
    }
    model->sdm = arr;

    /* Координаты UE — общие для всех gNB (абоненты наземные). */
    const int n_ue = cfg->num_UEs;
    double *ue_lat = NULL, *ue_lon = NULL;
    if (n_ue > 0) {
        ue_lat = calloc((size_t)n_ue, sizeof(double));
        ue_lon = calloc((size_t)n_ue, sizeof(double));
        if (ue_lat == NULL || ue_lon == NULL) {
            free(ue_lat); free(ue_lon);
            free(arr);
            model->sdm = NULL;
            LOG_E(NR_MODEL, "SDM UE coordinate buffers calloc failed (SDM disabled)\n");
            return;
        }
        for (int u = 0; u < n_ue; u++) {
            ue_lat[u] = cfg->UEs[u].latitude;
            ue_lon[u] = cfg->UEs[u].longitude;
        }
    }

    /* Привязка UE к сотам по ближайшему центру соты (нужна сотовому обходу). */
    {
        const gnb_mac_config_t *mc0 = (cfg->num_gNBs > 0 && cfg->gNBs[0].mac)
                                          ? cfg->gNBs[0].mac : NULL;
        g_ue_cell_n = 0;
        for (int u = 0; u < n_ue && u < 64; u++) {
            g_ue_cell[u] = -1;
            if (mc0 == NULL || mc0->num_beam_cells <= 0)
                continue;
            int best = -1;
            double best_d2 = 1e18;
            const double coslat = cos(DEG2RAD(ue_lat[u]));
            for (int c = 0; c < mc0->num_beam_cells; c++) {
                const double dx = DEG2RAD(ue_lon[u] - mc0->beam_cells[c].lon) * EARTH_RADIUS_KM * coslat;
                const double dy = DEG2RAD(ue_lat[u] - mc0->beam_cells[c].lat) * EARTH_RADIUS_KM;
                const double d2 = dx * dx + dy * dy;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best = c;
                }
            }
            g_ue_cell[u] = best;
        }
        g_ue_cell_n = (n_ue < 64) ? n_ue : 64;
    }

    for (int g = 0; g < cfg->num_gNBs; g++) {
        gnb_mac_config_t *mc = cfg->gNBs[g].mac;
        if (mc == NULL || mc->sdm.mode != 1 || mc->beam_num < 2)
            continue;
        nr_model_sdm_t *sd = &arr[g];

        int n_beams = mc->beam_num;
        if (n_beams > NR_SDM_MAX_BEAMS) {
            LOG_W(NR_MODEL, "SDM: gNB %d: beam_num=%d > NR_SDM_MAX_BEAMS=%d, clamped\n",
                  g, n_beams, NR_SDM_MAX_BEAMS);
            n_beams = NR_SDM_MAX_BEAMS;
        }
        if (n_beams > MAX_NUM_BEAM_PERIODS) {
            LOG_W(NR_MODEL, "SDM: gNB %d: beam_num=%d > MAX_NUM_BEAM_PERIODS=%d, clamped\n",
                  g, n_beams, MAX_NUM_BEAM_PERIODS);
            n_beams = MAX_NUM_BEAM_PERIODS;
        }
        sd->n_beams     = n_beams;
        sd->ewma_alpha  = (mc->sdm.ewma_alpha > 0.0 && mc->sdm.ewma_alpha <= 1.0)
                              ? mc->sdm.ewma_alpha : 0.1;

        /* Центры лучей — из списка обслуживаемых сот (beam_cells): тот же список
         * использует планировщик для привязки UE к лучам. Лучи без сот в
         * конфиге получают синтетическое кольцо (см. nr_sdm_build_geometry). */
        const int n_cells = mc->num_beam_cells;
        double *c_lat = NULL, *c_lon = NULL;
        int    *c_beam = NULL;
        if (n_cells > 0) {
            c_lat  = calloc((size_t)n_cells, sizeof(double));
            c_lon  = calloc((size_t)n_cells, sizeof(double));
            c_beam = calloc((size_t)n_cells, sizeof(int));
            if (c_lat == NULL || c_lon == NULL || c_beam == NULL) {
                free(c_lat); free(c_lon); free(c_beam);
                LOG_E(NR_MODEL, "SDM: gNB %d: beam cell buffers calloc failed\n", g);
                continue;
            }
            for (int c = 0; c < n_cells; c++) {
                c_lat[c]  = mc->beam_cells[c].lat;
                c_lon[c]  = mc->beam_cells[c].lon;
                c_beam[c] = mc->beam_cells[c].beam;
            }
        }
        nr_sdm_init(&sd->beams, mc->sdm.mode, n_beams,
                    mc->sdm.n_az, mc->sdm.n_el, mc->sdm.eta,
                    mc->sdm.theta_3db_deg, mc->sdm.sll_db, mc->sdm.iso_extra_db,
                    mc->sdm.activity_ewma, c_lat, c_lon, c_beam, n_cells,
                    ue_lat, ue_lon, n_ue, mc->sdm.fallback_radius_km);
                sd->last_pointing_phase_dl = -1;
                sd->last_pointing_phase_ul = -1;
                sd->last_pointing_cycle_dl = UINT64_MAX;
                sd->last_pointing_cycle_ul = UINT64_MAX;
        free(c_lat); free(c_lon); free(c_beam);
        sd->ready = sd->beams.enabled;
        if (!sd->ready) {
            LOG_W(NR_MODEL, "SDM: gNB %d: geometry invalid (beams=%d) — SDM off\n",
                  g, n_beams);
            continue;
        }
        LOG_I(NR_MODEL, "SDM: gNB %d: beams=%d geometry=%s G_max=%.1f dBi "
              "theta_3dB=%.2f deg SLL=%.1f dB iso=%.1f dB activity=%s alpha=%.2f "
              "hyst=%.1f dB\n",
              g, sd->n_beams, sd->beams.synthetic ? "synthetic-ring" : "beam_cells",
              sd->beams.g_max_db, sd->beams.theta_3db_deg, sd->beams.sll_db,
              sd->beams.iso_extra_db, mc->sdm.activity_ewma ? "ewma" : "slot",
              sd->ewma_alpha, mc->sdm.beam_hyst_db);
    }
    free(ue_lat);
    free(ue_lon);
}

/* Окно оконной статистики: 10 с сим. времени (80000 слотов при μ=3). */
#define NR_MODEL_CSI_WIN_SLOTS 80000

/* Угол места (элевация) луча обслуживающей соты (gNB/спутник) от этого UE,
 * в градусах, 0 = горизонт, 90 = зенит. Считается геометрически по текущей
 * позиции спутника (gNB->x/y/z_ecef, обновляется в nr_model_tick каждый слот)
 * и широте/долготе UE из конфига. Работает и в PHY-, и в MAC-режиме, для
 * статических и динамических UE; не зависит от RLF/состояния подключения. */
static double nr_model_ue_elev_deg(nr_model_t *model, int g, int u) {
    nr_model_config_t *cfg = model->cfg;
    if (!cfg || g < 0 || g >= cfg->num_gNBs)
        return 0.0;
    nr_gnb_t *gNB = model->gNBs[g];
    if (!gNB)
        return 0.0;

    double lat = DEG2RAD(cfg->UEs[u].latitude);
    double lon = DEG2RAD(cfg->UEs[u].longitude);
    const double r_km = EARTH_RADIUS_KM;
    const double ux = r_km * cos(lat) * cos(lon);
    const double uy = r_km * cos(lat) * sin(lon);
    const double uz = r_km * sin(lat);

    const double dx = gNB->x_ecef - ux;
    const double dy = gNB->y_ecef - uy;
    const double dz = gNB->z_ecef - uz;
    const double range = sqrt(dx * dx + dy * dy + dz * dz);
    if (range < 1e-9)
        return 90.0; /* вырожденный случай */

    const double up = cos(lat) * cos(lon) * dx
                    + cos(lat) * sin(lon) * dy
                    + sin(lat) * dz;
    double sin_elev = up / range;
    if (sin_elev >  1.0) sin_elev =  1.0;
    if (sin_elev < -1.0) sin_elev = -1.0;
    return asin(sin_elev) * 180.0 / M_PI;
}

/* Вывод SINR/BLER UE в gNB: счётчики для таблицы "[UE radio quality + RLC delay]"
 * (print_gnb_counters_table) и channel_bler_* планировщика (MCS-адаптация при
 * disable_harq опирается на это значение, см. get_mcs_from_bler).
 *   - dynamic UE (channel_model.is_static == false): SINR/BLER пересчитываются
 *     моделью по орбите раз в N слотов и обновляют UE-side MAC dl_bler/ul_bler
 *     (вероятность потери TB в mac2mac);
 *   - static UE: значения заданы конфигом один раз в nr_ue_app_init() и не
 *     пересчитываются, но их нужно зеркалировать в счётчики gNB и планировщик,
 *     иначе в таблице SINR будет 0, а у планировщика channel_bler = 0.5. */
static void nr_model_recompute_channel_bler(nr_model_t *model) {
    if (model->tick % NR_MODEL_BLER_RECOMPUTE_PERIOD_SLOTS != 0)
        return;

    nr_model_config_t *cfg = model->cfg;
    if (!model->channel)
        return;

    for (int u = 0; u < cfg->num_UEs; u++) {
        nr_channel_model_cfg_t *cm = &cfg->UEs[u].channel_model;
        nr_ue_t *UE = (model->UEs != NULL) ? model->UEs[u] : NULL;
        if (cfg->UEs[u].mac == NULL)
            continue;

        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ch->is_active)
                continue;
            nr_gnb_t *gNB = model->gNBs[g];

            /* SDM-состояние пары (этот gNB, UE u): NULL, если SDM выключен
             * (beam_config.sdm.mode = 0 либо один луч). */
            const nr_model_sdm_t *sdm_st = nr_model_sdm_state(model, g);

            /* Наклонная дальность: уже вычисляется MAC NTN-линком (мс), либо
             * (для PHY-режима) распространяется через ntn_link_t. */
            const double d_m = ch->mac_link.active ? ch->mac_link.distance_m
                                                   : ch->dl.cur_distance_m;

            /* Статика: SINR/BLER из конфига (не пересчитываются). Динамика:
             * пересчёт по орбите ниже. */
            double sinr_dl_db = cm->sinr_dl_db;
            double sinr_ul_db = cm->sinr_ul_db;
            const size_t pidx = (size_t)g * (size_t)cfg->num_UEs + (size_t)u;
            double dl_bler = (model->ue_dl_bler != NULL)
                                 ? model->ue_dl_bler[pidx]
                                 : (UE && UE->stack.mac ? UE->stack.mac->dl_bler : 0.0);
            double ul_bler = (model->ue_ul_bler != NULL)
                                 ? model->ue_ul_bler[pidx]
                                 : (UE && UE->stack.mac ? UE->stack.mac->ul_bler : 0.0);
            /* Номинальные (без сдвига кривой) значения — их получает планировщик
             * в тесте рассогласования модели (ключ bler_curve_offset_db). */
            double dl_bler_nominal = dl_bler;
            double ul_bler_nominal = ul_bler;

            if (!cm->is_static) {
                if (d_m <= 0.0)
                    continue;

                /* Быстрый SINR: кеш констант предвычислен в nr_model_init()
                 * (nr_sinr_cache_init) — 2×log10(f) + log10(bw) + ecef_to_lla
                 * (~15 тригонометрических) элиминированы. Остаётся 1×log10(d_m)
                 * + 1×sin() + 1×sqrt() + 1×asin(). */
                const double sat_ecef_km[3] = {gNB->x_ecef, gNB->y_ecef, gNB->z_ecef};
                sinr_dl_db = nr_channel_calc_sinr_fast(&ch->sinr_cache,
                                                       d_m, sat_ecef_km);
                sinr_ul_db = sinr_dl_db; /* упрощение: тот же линк-бюджет для UL */

                /* --- SDM: межлучевые помехи -------------------------------
                 * nr_model_sdm_slot_update() (вызывается в этом же слоте
                 * раньше) посчитал SINR с межлучевыми помехами — он идёт и в
                 * BLER ниже, и в метрики. При выключенном SDM состояние
                 * отсутствует, и остаётся прежний линк-бюджет с заглушкой
                 * NR_CHANNEL_I_DB (обратная совместимость). */
                if (sdm_st && sdm_st->ready && u < NR_MODEL_SDM_MAX_UE &&
                    sdm_st->active[u]) {
                    /* Обход лучей: публикуем SINR/BLER для MCS-адаптации как
                     * максимум из наведенного и линк-бюджетного SINR, чтобы
                     * адаптация не видела «минус 18 дБ» в слоты, когда луч на
                     * чужой соте. Вариант «только освещённые слоты» тестировался
                     * (пробовался гейт nr_cell_hop_active + continue) и давал
                     * 2–4 Мбит/с, так как пропуск публикации оставлял
                     * channel_bler_dl планировщика на стартовом 0,5 — оставлен
                     * рабочий вариант max(). См. протокол §12. */
                    const double sdm_dl = sdm_st->res_dl[u].edge
                                              ? sdm_st->res_dl[u].sinr_clean_db
                                              : sdm_st->res_dl[u].sinr_db;
                    const double sdm_ul = sdm_st->res_ul[u].edge
                                              ? sdm_st->res_ul[u].sinr_clean_db
                                              : sdm_st->res_ul[u].sinr_db;
                    sinr_dl_db = (sdm_dl > sinr_dl_db) ? sdm_dl : sinr_dl_db;
                    sinr_ul_db = (sdm_ul > sinr_ul_db) ? sdm_ul : sinr_ul_db;
                    if (getenv("SIM_SDM_SINR_LOG") != NULL && u == 0)
                        LOG_I(NR_MODEL,
                              "[SDM sinr] gNB %d UE %d: sdm %.1f dB, link %.1f dB, "
                              "MCS-адаптация %.1f dB\n",
                              g, u, sdm_dl, sinr_dl_db, sinr_dl_db);
                }

                /* BLER (MCS-осведомлённый). Приоритет:
                 *   - если в конфиге mcs_dl >= 0 (задан явно) — используем его;
                 *   - иначе берём персистентный last_mcs_dl/ul планировщика
                 *     (обновляется в gNB_scheduler_dlsch/ulsch в момент
                 *     назначения MCS, переживает memset текущего TTI);
                 *   - если планировщик ещё ни разу не назначил (last < 0), а
                 *     также во время RA — падаем на MCS 0 (стартовый MCS
                 *     планировщика = dl/ul_min_mcs). */
                int mcs_dl_for_bler = cm->mcs_dl;
                int mcs_ul_for_bler = cm->mcs_ul;
                if (gNB->stack.mac) {
                    NR_UE_info_t *nrUE =
                        find_nr_UE(&gNB->stack.mac->UE_info, nr_model_ue_rnti(model, g, u));
                    if (nrUE) {
                        const NR_UE_sched_ctrl_t *sc = &nrUE->UE_sched_ctrl;
                        if (mcs_dl_for_bler < 0)
                            mcs_dl_for_bler = sc->last_mcs_dl;
                        if (mcs_ul_for_bler < 0)
                            mcs_ul_for_bler = sc->last_mcs_ul;
                    }
                }
                if (mcs_dl_for_bler < 0)
                    mcs_dl_for_bler = 0; /* стартовый MCS планировщика */
                if (mcs_ul_for_bler < 0)
                    mcs_ul_for_bler = 0;
                /* Тест рассогласования модели: «истинная»
                 * кривая стенда (реальные потери TB) сдвигается на
                 * bler_curve_offset_db дБ, а в планировщик ниже публикуется
                 * НОМИНАЛЬНАЯ оценка — та, которую «знает» правило/таблица MCS.
                 * Отрицательный сдвиг = канал хуже ожидаемого; компенсировать
                 * это должен корректор порога (19)/(30). */
                const double bler_off_db =
                    gNB->stack.mac && gNB->stack.mac->mac_config
                        ? gNB->stack.mac->mac_config->bler_curve_offset_db : 0.0;
                /* Знак: отрицательный offset = канал ХУЖЕ номинала (кривая
                 * сдвинута вправо по SINR). */
                dl_bler = nr_channel_bler_fast_mcs(sinr_dl_db + bler_off_db, mcs_dl_for_bler, true);
                ul_bler = nr_channel_bler_fast_mcs(sinr_ul_db + bler_off_db, mcs_ul_for_bler, true);
                dl_bler_nominal = nr_channel_bler_fast_mcs(sinr_dl_db, mcs_dl_for_bler, true);
                ul_bler_nominal = nr_channel_bler_fast_mcs(sinr_ul_db, mcs_ul_for_bler, true);
                if (model->ue_dl_bler != NULL)
                    model->ue_dl_bler[pidx] = dl_bler;
                if (model->ue_ul_bler != NULL)
                    model->ue_ul_bler[pidx] = ul_bler;
                if (UE != NULL && UE->stack.mac != NULL) {
                    UE->stack.mac->dl_bler = dl_bler;
                    UE->stack.mac->ul_bler = ul_bler;
                }
            }

            /* SDM (статика): в конфиге задан SINR без межлучевых помех —
             * подменяем его на посчитанный в этом слоте. Раньше BLER статики
             * оставался из конфига (планировщик видел «идеальный» канал), из-за
             * чего iso_extra_db и любая beam-координация не влияли на MCS/BLER.
             * Теперь BLER пересчитывается и для статики. */
            if (cm->is_static && sdm_st && sdm_st->ready &&
                u < NR_MODEL_SDM_MAX_UE && sdm_st->active[u]) {
                sinr_dl_db = sdm_st->res_dl[u].edge ? sdm_st->res_dl[u].sinr_clean_db
                                                    : sdm_st->res_dl[u].sinr_db;
                sinr_ul_db = sdm_st->res_ul[u].edge ? sdm_st->res_ul[u].sinr_clean_db
                                                    : sdm_st->res_ul[u].sinr_db;
                int mcs_dl_for_bler = cm->mcs_dl;
                int mcs_ul_for_bler = cm->mcs_ul;
                if (gNB->stack.mac) {
                    NR_UE_info_t *nrUE =
                        find_nr_UE(&gNB->stack.mac->UE_info, nr_model_ue_rnti(model, g, u));
                    if (nrUE) {
                        const NR_UE_sched_ctrl_t *sc = &nrUE->UE_sched_ctrl;
                        if (mcs_dl_for_bler < 0)
                            mcs_dl_for_bler = sc->last_mcs_dl;
                        if (mcs_ul_for_bler < 0)
                            mcs_ul_for_bler = sc->last_mcs_ul;
                    }
                }
                if (mcs_dl_for_bler < 0)
                    mcs_dl_for_bler = 0;
                if (mcs_ul_for_bler < 0)
                    mcs_ul_for_bler = 0;
                const double bler_off_db =
                    gNB->stack.mac && gNB->stack.mac->mac_config
                        ? gNB->stack.mac->mac_config->bler_curve_offset_db : 0.0;
                dl_bler = nr_channel_bler_fast_mcs(sinr_dl_db + bler_off_db,
                                                   mcs_dl_for_bler, true);
                ul_bler = nr_channel_bler_fast_mcs(sinr_ul_db + bler_off_db,
                                                   mcs_ul_for_bler, true);
                dl_bler_nominal = nr_channel_bler_fast_mcs(sinr_dl_db,
                                                           mcs_dl_for_bler, true);
                ul_bler_nominal = nr_channel_bler_fast_mcs(sinr_ul_db,
                                                           mcs_ul_for_bler, true);
                if (model->ue_dl_bler != NULL)
                    model->ue_dl_bler[pidx] = dl_bler;
                if (model->ue_ul_bler != NULL)
                    model->ue_ul_bler[pidx] = ul_bler;
                if (UE != NULL && UE->stack.mac != NULL) {
                    UE->stack.mac->dl_bler = dl_bler;
                    UE->stack.mac->ul_bler = ul_bler;
                }
            }

            /* Пробрасываем BLER канала в планировщик gNB (для статики это
             * значение из UE-side MAC, заданное при инициализации конфигом). */
            if (gNB->stack.mac) {
                NR_UE_info_t *nrUE =
                    find_nr_UE(&gNB->stack.mac->UE_info, nr_model_ue_rnti(model, g, u));
                if (nrUE) {
                    /* Базовый вывод BLER канала — всегда, как раньше.
                     * Пилот (nr_model_csi_tick, вызывается позже в этом же слоте)
                     * перекрывает значение прогнозом, когда у него есть данные
                     * (UE подключён + доставлен отчёт). Так отказ/пауза пилота
                     * (RA, RLF, отсутствие отчёта) НЕ оставляет планировщик без
                     * обновлений — иначе MCS «схлопывается» и начинается шторм
                     * RLF (проверено: 1073 RLF против 0 при мгновенном CSI). */
                    /* Планировщику — НОМИНАЛЬНАЯ оценка (без сдвига кривой): в
                     * тесте рассогласования он «ошибается» ровно на offset,
                     * что и должен компенсировать корректор. При нулевом
                     * offset это ровно прежнее поведение. */
                    nrUE->UE_sched_ctrl.channel_bler_dl = dl_bler_nominal;
                    nrUE->UE_sched_ctrl.channel_bler_ul = ul_bler_nominal;

                    /* Свежий периодический CQI (4 бита) для правил выбора соты:
                     * модель знает SINR каждого UE независимо от того, выдавался
                     * ли ему грант, поэтому планировщик видит канал и необслуженных
                     * сот. Это и есть реалистичный отчёт CQI, а не мгновенный SINR. */
                    int cqi_dl = 0;
                    ntn_csi_quantize_cqi(sinr_dl_db, &cqi_dl);
                    nrUE->UE_sched_ctrl.dl_cqi = (int8_t)cqi_dl;

                    /* Отражаем SINR в счётчиках gNB для этого UE (таблица
                     * "[UE radio quality + RLC delay]" / print_gnb_counters_table).
                     * UE ещё может быть не подключён (RA в процессе) - uid
                     * валиден только после подключения, поэтому ищем по rnti. */
                    gNB->stack.mac->counters.ue_stats[nrUE->uid].last_sinr_db = (float)sinr_dl_db;
                    gNB->stack.mac->counters.ue_stats[nrUE->uid].ul_last_sinr_db = (float)sinr_ul_db;
                    gNB->stack.mac->counters.ue_stats[nrUE->uid].beam_elev_deg =
                        (float)nr_model_ue_elev_deg(model, g, u);
                    /* RTT(ε) = 2·d(ε)/c, мс: round-trip задержка
                     * распространения для текущей наклонной дальности
                     * (d_m посчитан выше; в static-режиме задержка в слотах
                     * заморожена, но геометрия и RTT(ε) обновляются). */
                    gNB->stack.mac->counters.ue_stats[nrUE->uid].beam_rtt_ms =
                        (d_m > 0.0) ? (float)(2.0 * d_m / C_LIGHT * 1000.0) : 0.0f;
                }
            }
        }
    }
}

/* Человекочитаемое имя режима NTN-задержки (см. gnb_mac_config_t::ntn_delay_mode). */
static const char *ntn_delay_mode_name(int mode) {
    switch (mode) {
        case 0:  return "none";
        case 1:  return "static";
        case 2:  return "dynamic";
        default: return "auto";
    }
}

/* Empty DL slot without wiping the whole NR_Sched_Rsp_t (~1MB+).
 * Мульти-CC: SRF/Slot/nPDUs сбрасываются для КАЖДОГО CC (DL_req по CC). */
static inline void nr_sched_rsp_clear_counts(NR_Sched_Rsp_t *rsp, int frame, int slot)
{
    rsp->frame = frame;
    rsp->slot = slot;
    for (int cc = 0; cc < NFAPI_CC_MAX; cc++) {
        rsp->DL_req[cc].SFN = frame;
        rsp->DL_req[cc].Slot = slot;
        rsp->DL_req[cc].dl_tti_request_body.nPDUs = 0;
        rsp->DL_req[cc].dl_tti_request_body.nGroup = 0;
        rsp->UL_dci_req[cc].SFN = frame;
        rsp->UL_dci_req[cc].Slot = slot;
        rsp->UL_dci_req[cc].numPdus = 0;
        rsp->UL_tti_req[cc].SFN = frame;
        rsp->UL_tti_req[cc].Slot = slot;
        rsp->UL_tti_req[cc].n_pdus = 0;
        /* Эти счётчики читает кодек split (n_group — граница цикла), поэтому
         * их тоже обнуляем: иначе в wire попадает длина, зависящая от
         * неинициализированной памяти пула (теряется детерминизм длины). */
        rsp->UL_tti_req[cc].n_group = 0;
        rsp->UL_tti_req[cc].n_ulsch = 0;
        rsp->UL_tti_req[cc].n_ulcch = 0;
        rsp->UL_tti_req[cc].rach_present = 0;
        rsp->TX_req[cc].SFN = frame;
        rsp->TX_req[cc].Slot = slot;
        rsp->TX_req[cc].Number_of_PDUs = 0;
        /* Обнуляем метаданные TLV (tag/length), но не 16-КБ payload-буферы:
         * кодек split копирует payload по tag (1 = указатель), и устаревший
         * tag=1 из памяти пула заставил бы его читать по чужому указателю.
         * Планировщик затем проставляет реальные tag/length для своих PDU. */
        for (int p = 0; p < NFAPI_NR_MAX_TX_REQUEST_PDUS; p++) {
            rsp->TX_req[cc].pdu_list[p].num_TLV = 0;
            for (int t = 0; t < NFAPI_NR_MAX_TX_REQUEST_TLV; t++) {
                rsp->TX_req[cc].pdu_list[p].TLVs[t].tag = 0;
                rsp->TX_req[cc].pdu_list[p].TLVs[t].length = 0;
            }
        }
    }
}

static inline void *nr_model_pool_alloc_raw(nr_model_t *model, memory_pool_t *pool)
{
    return model->fast_mac_mode
        ? memory_pool_alloc_raw_unlocked(pool)
        : memory_pool_alloc_raw(pool);
}

static inline void *nr_model_pool_alloc(nr_model_t *model, memory_pool_t *pool)
{
    return model->fast_mac_mode
        ? memory_pool_alloc_raw_unlocked(pool)
        : memory_pool_alloc(pool);
}

static inline void nr_model_pool_free(nr_model_t *model, memory_pool_t *pool, void *ptr)
{
    if (model->fast_mac_mode)
        memory_pool_free_unlocked(pool, ptr);
    else
        memory_pool_free(pool, ptr);
}

/* ---- Мульти-CC: какой CC (соту/несущую) обслуживает UE ---------------------
 * Источник истины — gNB-сущность UE (UE_CC_id/UE_beam_index: назначается при RA
 * и обновляется при смене луча). Модель проецирует это решение:
 *   * на UE-стек (nr_mac_ue_t::cc_index) — чтобы UE читал DL_req/TX_req/UL_dci_req
 *     СВОЕГО CC (см. mac_ue_rx_tick);
 *   * на UL-запрос (ul_model_request_t::CC_id) — чтобы gNB обработал PUSCH/PUCCH
 *     в правильном CC (см. mac_gnb_rx_tick).
 * До RA (сущности ещё нет) используется желаемый CC из конфига UE. */
/* C-RNTI UE (g,u). В local/both — из UE-стека (как раньше); в split gNB
 * UE-объектов нет, поэтому RNTI выучивается из UL-запросов (ue_crnti). */
static inline uint32_t nr_model_ue_rnti(const nr_model_t *model, int g, int u)
{
    if (model == NULL || model->cfg == NULL)
        return 0;
    if (model->UEs != NULL && u >= 0 && u < model->cfg->num_UEs &&
        model->UEs[u] != NULL && model->UEs[u]->stack.mac != NULL)
        return model->UEs[u]->stack.mac->crnti;
    if (model->ue_rnti != NULL && g >= 0 && g < model->cfg->num_gNBs &&
        u >= 0 && u < model->cfg->num_UEs)
        return model->ue_rnti[(size_t)g * (size_t)model->cfg->num_UEs + (size_t)u];
    return 0;
}

static inline int nr_model_ue_serving_cc(nr_model_t *model, int g, int u)
{
    const int fallback =
        (model != NULL && model->UEs != NULL && model->cfg != NULL &&
         u >= 0 && u < model->cfg->num_UEs && model->UEs[u] != NULL &&
         model->UEs[u]->stack.mac != NULL)
            ? model->UEs[u]->stack.mac->cc_index
            : 0;
    if (model == NULL || model->gNBs == NULL || model->cfg == NULL ||
        g < 0 || g >= model->cfg->num_gNBs || model->gNBs[g] == NULL)
        return fallback;
    nr_mac_gnb_t *mac = model->gNBs[g]->stack.mac;
    if (mac == NULL)
        return fallback;
    const uint32_t rnti = nr_model_ue_rnti(model, g, u);
    NR_UE_info_t *nrUE = find_nr_UE(&mac->UE_info, rnti);
    if (nrUE == NULL)
        return fallback;                     /* UE ещё не подключён (RA) */
    const int cc = (nrUE->UE_CC_id < mac->num_cc) ? (int)nrUE->UE_CC_id
                                                   : beam_to_cc(mac, (int)nrUE->UE_beam_index);
    return (cc >= 0 && cc < mac->num_cc) ? cc : 0;
}

/* Привязать UE-стек к обслуживающему CC (перед доставкой DL и после UL-tick).
 * ВНИМАНИЕ: читает список UE gNB, поэтому вызывать только из ПОСЛЕДОВАТЕЛЬНОЙ
 * части тика (модель/главный поток), не из UE-воркеров. Воркеры используют
 * кэш model->ue_cc (см. nr_model_ue_serving_cc_cached). */
static inline void nr_model_ue_bind_cc(nr_model_t *model, int g, int u)
{
    if (model == NULL || model->UEs == NULL || model->cfg == NULL ||
        u < 0 || u >= model->cfg->num_UEs || model->UEs[u] == NULL ||
        model->UEs[u]->stack.mac == NULL)
        return;
    model->UEs[u]->stack.mac->cc_index = nr_model_ue_serving_cc(model, g, u);
}

/* CC обслуживания UE из кэша (безопасно из UE-воркеров). */
static inline int nr_model_ue_serving_cc_cached(const nr_model_t *model, int g, int u)
{
    if (model == NULL || model->ue_cc == NULL || model->cfg == NULL)
        return 0;
    if (g < 0 || g >= model->cfg->num_gNBs || u < 0 || u >= model->cfg->num_UEs)
        return 0;
    return model->ue_cc[g * model->cfg->num_UEs + u];
}

/* Обновить кэш ue_cc для всех пар (gNB, UE) — только последовательный контекст. */
static inline void nr_model_refresh_ue_cc(nr_model_t *model)
{
    if (model == NULL || model->ue_cc == NULL || model->cfg == NULL)
        return;
    for (int g = 0; g < model->cfg->num_gNBs; g++)
        for (int u = 0; u < model->cfg->num_UEs; u++)
            model->ue_cc[g * model->cfg->num_UEs + u] =
                nr_model_ue_serving_cc(model, g, u);
}

/* Пометить UL-запрос UE обслуживающим CC (gNB вернёт PUSCH/PUCCH в этот CC). */
static inline void nr_model_ul_stamp_cc(nr_model_t *model, int g, int u,
                                        ul_model_request_t *req)
{
    if (req == NULL)
        return;
    req->CC_id = (uint8_t)nr_model_ue_serving_cc_cached(model, g, u);
}

static void nr_model_assoc_ecef(double lat_deg, double lon_deg, double alt_km,
                                double out[3]) {
    const double r = 6371.0 + alt_km;
    const double lat = lat_deg * M_PI / 180.0;
    const double lon = lon_deg * M_PI / 180.0;
    out[0] = r * cos(lat) * cos(lon);
    out[1] = r * cos(lat) * sin(lon);
    out[2] = r * sin(lat);
}
/* Ожидаемая спектральная эффективность (бит/с/Гц) UE на CC с заданным SINR:
 * берётся максимальный MCS в [0, max_mcs], у которого BLER первой попытки
 * по сигмоиде стенда (nr_channel_bler_sigmoid_mcs — та же кривая, что
 * применяется в drop-sim и в AMC) не превышает bler_target. Если даже MCS 0
 * не проходит — возвращается малое положительное число, чтобы CC не получил
 * score 0 и остался «хуже любого», но не «запрещённым».
 * Используется только в cc_assoc_mode = 3 (rate-aware). */
static double nr_model_assoc_eta(double sinr_db, double bler_target, int max_mcs) {
    if (bler_target <= 0.0 || bler_target >= 1.0)
        bler_target = 0.10;
    if (max_mcs < 0 || max_mcs >= NR_NUM_MCS)
        max_mcs = NR_NUM_MCS - 1;
    for (int m = max_mcs; m >= 0; m--) {
        if (nr_channel_bler_sigmoid_mcs(sinr_db, m) <= bler_target)
            return (double)NR_CHANNEL_MCS_QM(m) * (double)NR_CHANNEL_MCS_RATE(m) / 1024.0;
    }
    return 1e-3;
}

/* Детерминированный N(0,1) для затенения RSRP при ассоциации: splitmix64 от
 * (seed, UE, луч) + Бокс–Мюллер. Нужен только на attach — прогон с одним и тем
 * же seed воспроизводится бит-в-бит (в кампании затенений это важно: правило
 * должно видеть одну и ту же ошибку измерения). */
static double nr_model_assoc_gauss(unsigned seed, int ue, int beam)
{
    uint64_t x = ((uint64_t)seed * 0xD6E8FEB86659FD93ULL)
               ^ ((uint64_t)(ue + 1) * 0x9E3779B97F4A7C15ULL)
               ^ ((uint64_t)(beam + 1) * 0xC2B2AE3D27D4EB4FULL);
    uint64_t z = x + 0x9E3779B97F4A7C15ULL;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    const uint64_t z1 = z ^ (z >> 31);
    z = z1 * 0x9E3779B97F4A7C15ULL + 0x9E3779B97F4A7C15ULL;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    const uint64_t z2 = z ^ (z >> 31);
    const double u1 = (double)((z1 >> 11) + 1) / 9007199254740994.0;  /* (0,1] */
    const double u2 = (double)(z2 >> 11) / 9007199254740992.0;        /* [0,1) */
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* RSRP (C/N, дБ) одного UE на каждом CC: snr_common + A(theta) луча,
 * обслуживающего этот CC. Луч i обслуживает CC beam_to_cc(i) = i mod C, поэтому
 * значение для CC c — это усиление луча c % nb (та же величина, что берёт
 * nr_model_sdm_slot_update при выборе обслуживающего луча).
 *
 * shadow_sigma_db > 0 добавляет к RSRP КАЖДОГО луча лог-нормальное затенение
 * (ошибку измерения на attach); рабочий SINR при этом не меняется — так
 * изолируется эффект ошибочного решения об ассоциации. */
static void nr_model_assoc_rsrp_row(const nr_model_sdm_t *sd, bool have_sat,
                                    const double sat_ecef[3], double snr_common,
                                    double lat, double lon, int nb, int num_cc,
                                    double shadow_sigma_db, unsigned shadow_seed,
                                    int ue_index, double rsrp_cc[NFAPI_CC_MAX])
{
    double rsrp_b[NR_SDM_MAX_BEAMS];
    double ue_ecef[3];
    nr_model_assoc_ecef(lat, lon, 0.0, ue_ecef);
    for (int b = 0; b < nb; b++) {
        double roll = 0.0;
        if (sd && sd->ready && have_sat && b < sd->n_beams) {
            const double ct = nr_sdm_cos_theta(&sd->beams, b, sat_ecef, ue_ecef);
            roll = nr_sdm_rolloff_db(&sd->beams, ct);
        }
        rsrp_b[b] = snr_common + roll;
        if (shadow_sigma_db > 0.0)
            rsrp_b[b] += shadow_sigma_db *
                         nr_model_assoc_gauss(shadow_seed, ue_index, b);
    }
    for (int c = 0; c < num_cc; c++)
        rsrp_cc[c] = rsrp_b[c % nb];
}

/* Значение целевой функции режима 4:
 *   F = Σ_u log(η(u, c(u)) / L_{c(u)}) = Σ_u log η(u, c(u)) − Σ_c L_c log L_c,
 * где L_c — число UE на CC c. Это логарифм ожидаемой доли скорости UE при
 * равнодолевом делении полосы CC (та же прокси-модель, что в правиле (7)). */
static double nr_model_assoc_pf_value(const double (*eta)[NFAPI_CC_MAX],
                                      const int *cc, const int *load,
                                      int num_ue, int num_cc)
{
    double s = 0.0;
    for (int c = 0; c < num_cc; c++)
        if (load[c] > 1)
            s -= (double)load[c] * log((double)load[c]);
    for (int u = 0; u < num_ue; u++)
        s += log(eta[u][cc[u]] > 0.0 ? eta[u][cc[u]] : 1e-12);
    return s;
}

/* Режим 4 — централизованная PF-ассоциация (baseline из литературы:
 * Ye et al., 2013): жадно-последовательный старт по тому же правилу (7),
 * затем покоординатный подъём F (см. выше) — каждый ход переводит одно UE на
 * другой CC, если F растёт; выход, когда улучшающих ходов нет.
 *
 * Отличие от (7) принципиальное: здесь до назначения известны RSRP ВСЕХ UE,
 * поэтому в сети режим применим только офлайн (после attach всех UE) и служит
 * верхней границей для онлайн-правила, а не рабочим режимом. */
static void nr_model_assoc_pf_central(const double (*eta)[NFAPI_CC_MAX],
                                      int num_ue, int num_cc, int *cc_out,
                                      int *load_out)
{
    int load[NFAPI_CC_MAX] = {0};
    /* Жадный старт — правило (7) в порядке прихода UE. */
    for (int u = 0; u < num_ue; u++) {
        int best = 0;
        double bs = -1.0;
        for (int c = 0; c < num_cc; c++) {
            const double s = eta[u][c] / (double)(load[c] + 1);
            if (s > bs) {
                bs = s;
                best = c;
            }
        }
        cc_out[u] = best;
        load[best]++;
    }
    double obj = nr_model_assoc_pf_value(eta, cc_out, load, num_ue, num_cc);
    for (int iter = 0; iter < 1000; iter++) {
        bool moved = false;
        for (int u = 0; u < num_ue && !moved; u++) {
            const int c0 = cc_out[u];
            const int l0 = load[c0];
            const double eta0 = eta[u][c0] > 0.0 ? eta[u][c0] : 1e-12;
            for (int c = 0; c < num_cc; c++) {
                if (c == c0)
                    continue;
                const int l1 = load[c];
                const double eta1 = eta[u][c] > 0.0 ? eta[u][c] : 1e-12;
                /* ΔF = F_new − F_old при переводе u: c0 → c, где
                 * F = Σ_u log η(u,c(u)) − Σ_c L_c log L_c  (0·log 0 = 0):
                 *   + L0·log L0 − (L0−1)·log(L0−1) + L1·log L1
                 *   − (L1+1)·log(L1+1) + log(η1/η0). */
                double d = log(eta1 / eta0);
                if (l0 > 1)
                    d += (double)l0 * log((double)l0);
                if (l0 > 2)
                    d -= (double)(l0 - 1) * log((double)(l0 - 1));
                if (l1 > 1)
                    d += (double)l1 * log((double)l1);
                d -= (double)(l1 + 1) * log((double)(l1 + 1));
                if (d > 1e-9) {
                    cc_out[u] = c;
                    load[c0]--;
                    load[c]++;
                    obj += d;
                    moved = true;
                    break;
                }
            }
        }
        if (!moved)
            break;
    }
    (void)obj;
    for (int c = 0; c < num_cc; c++)
        load_out[c] = load[c];
}



nr_model_t *nr_model_init(const char *cfg_filepath) {

    LOG_I(TEST_RLC, "Version: TODO\n");

    nr_model_t *model = calloc(1, sizeof(nr_model_t));
    if (model == NULL) {
        LOG_E(NR_MODEL, "Error calloc model\n");
        return NULL;
    }

    /* NR_Sched_Rsp_t > 1MB: pool items must fit the full structure. */
    const size_t rsp_size = sizeof(NR_Sched_Rsp_t);
    size_t main_item_size = 256 * 1024;
    if (rsp_size > main_item_size)
        main_item_size = (rsp_size + 4095) & ~(size_t)4095;

    model->cfg = parse_json_file(cfg_filepath);
    if (model->cfg == NULL) {
        LOG_E(NR_MODEL, "Error parsing json file config! filepath: %s\n", cfg_filepath);
        free(model);
        return NULL;
    }
    /* В split UE-процесс конфиг не печатает: его печатает gNB-процесс, иначе
     * A/B (мультимножество строк) увидел бы дубли. */
    {
        const char *env_role0 = getenv("SIM_ROLE");
        if (env_role0 == NULL || strcmp(env_role0, "ue") != 0)
            print_config(model->cfg);
    }

    nr_model_config_t *cfg = model->cfg;

    /* Ф0-пилот: состояние честного CSI-контура и предиктора на пару (gNB, UE).
     * При неудаче аллокации пилот просто выключен (модель работает как раньше). */
    model->csi = calloc((size_t)cfg->num_gNBs * (size_t)(cfg->num_UEs ? cfg->num_UEs : 1),
                        sizeof(nr_model_csi_slot_t));
    if (model->csi == NULL)
        LOG_E(NR_MODEL, "csi pilot state calloc failed (pilot disabled)\n");

    /* Мульти-CC: кэш «UE -> CC» (заполняется в последовательной части тика). */
    model->ue_cc = calloc((size_t)cfg->num_gNBs * (size_t)(cfg->num_UEs ? cfg->num_UEs : 1),
                          sizeof(int));
    if (model->ue_cc == NULL)
        LOG_E(NR_MODEL, "ue_cc cache calloc failed (multi-CC disabled)\n");

    /* SDM (space division multiplexing): геометрия лучей, диаграмма A(θ) и
     * межлучевые помехи. Состояние выделяется только при включённом SDM
     * (beam_config.sdm.mode = 1 и >= 2 лучей) — иначе нулевые расходы. */
    nr_model_sdm_model_init(model);

    /* NTN: ntn_delay_mode выбирается строкой в конфиге ("none"/"static"/"dynamic").
     * Если не задан (авто = -1) - выводим из cellSpecificKoffset_r17.
     * cellSpecificKoffset_r17 не перезаписывается (сломало бы планирование UE
     * относительно SIB19); точная задержка уходит в mac->cellSpecificKoffset_slots
     * после инициализации линка. */
    for (int i = 0; i < cfg->num_gNBs; i++) {
        gnb_mac_config_t *mc = cfg->gNBs[i].mac;
        if (!mc) continue;
        if (mc->ntn_delay_mode >= 0)
            continue; /* явный выбор пользователя (none/static/dynamic) */
        mc->ntn_delay_mode = (mc->cellSpecificKoffset_r17 > 0) ? 2 : 0;
    }

    /* ==================================================================
     * Split gNB<->UE (): роль процесса, транспорт и
     * матрицы линков (g,u). Матрицы считаются ТОЛЬКО из конфига и на обеих
     * сторонах получаются одинаковыми, поэтому не пересекают транспорт.
     * Дефолт (SIM_ROLE не задан / both + local) — прежнее поведение 1:1.
     * ================================================================== */
    {
        const char *env_role = getenv("SIM_ROLE");
        model->role = NR_MODEL_ROLE_BOTH;
        if (env_role != NULL && env_role[0] != '\0') {
            if (strcmp(env_role, "gnb") == 0)
                model->role = NR_MODEL_ROLE_GNB;
            else if (strcmp(env_role, "ue") == 0)
                model->role = NR_MODEL_ROLE_UE;
            else if (strcmp(env_role, "both") != 0) {
                LOG_E(NR_MODEL, "split: unknown SIM_ROLE='%s' (both|gnb|ue)\n", env_role);
                nr_model_deinit(model);
                return NULL;
            }
        }

        const char *env_tr = getenv("SIM_TRANSPORT");
        model->transport = NR_HAL_LOCAL;
        if (env_tr != NULL && env_tr[0] != '\0') {
            if (strcmp(env_tr, "zmq") == 0)
                model->transport = NR_HAL_ZMQ;
            else if (strcmp(env_tr, "local") != 0) {
                LOG_E(NR_MODEL, "split: unknown SIM_TRANSPORT='%s' (local|zmq)\n", env_tr);
                nr_model_deinit(model);
                return NULL;
            }
        }

        /* both+zmq в одном процессе не поддерживаем: gNB-фаза ждёт UL,
         * который в этом же процессе производится позже (дедлок). */
        if ((model->role == NR_MODEL_ROLE_BOTH) != (model->transport == NR_HAL_LOCAL)) {
            LOG_E(NR_MODEL,
                  "split: incompatible role=%s transport=%s (both requires local; gnb/ue require zmq)\n",
                  model->role == NR_MODEL_ROLE_BOTH ? "both" :
                  (model->role == NR_MODEL_ROLE_GNB ? "gnb" : "ue"),
                  model->transport == NR_HAL_LOCAL ? "local" : "zmq");
            nr_model_deinit(model);
            return NULL;
        }

        const char *env_to = getenv("SIM_ZMQ_TIMEOUT_MS");
        model->split_timeout_ms = (env_to != NULL && atoi(env_to) > 0) ? atoi(env_to) : 60000;

        const int n_g = cfg->num_gNBs;
        const int n_u = (cfg->num_UEs > 0) ? cfg->num_UEs : 1;
        const size_t npair = (size_t)n_g * (size_t)n_u;
        model->link_active  = calloc(npair ? npair : 1, 1);
        model->link_delayed = calloc(npair ? npair : 1, 1);
        model->ue_any_active = calloc((size_t)n_u, 1);
        model->ue_rnti      = calloc(npair ? npair : 1, sizeof(uint32_t));
        model->ue_dl_bler   = calloc(npair ? npair : 1, sizeof(double));
        model->ue_ul_bler   = calloc(npair ? npair : 1, sizeof(double));
        model->link_delay   = calloc(npair ? npair : 1, sizeof(uint16_t));
        model->link_rtt_ms  = calloc(npair ? npair : 1, sizeof(double));
        if (!model->link_active || !model->link_delayed || !model->ue_any_active ||
            !model->ue_rnti || !model->ue_dl_bler || !model->ue_ul_bler ||
            !model->link_delay || !model->link_rtt_ms) {
            LOG_E(NR_MODEL, "split: failed to allocate link matrices\n");
            nr_model_deinit(model);
            return NULL;
        }

        if (model->role != NR_MODEL_ROLE_BOTH) {
            /* Ограничения Tier 1: иначе split молча разошёлся бы с local. */
            const gnb_mac_config_t *mc0 = (cfg->num_gNBs > 0) ? cfg->gNBs[0].mac : NULL;
            const char *why = NULL;
            if (mc0 == NULL)
                why = "no mac_config on gNB";
            else if (mc0->num_cc > 1)
                why = "num_cc > 1 (multi-CC not supported in split)";
            else if (mc0->sdm.mode != 0)
                why = "beam_config.sdm.mode != 0 (SDM not supported in split)";
            else if (mc0->beam_hopping_mode != 0)
                why = "beam_hopping_mode != 0 (beam hopping not supported in split)";
            else if (mc0->prach_gate_by_schedule)
                why = "prach_gate_by_schedule != 0 (PRACH gate not supported in split)";
            else if (mc0->discovery_report)
                why = "discovery_report != 0 (discovery metric not supported in split)";
            else if (mc0->csi_feedback_mode != 0 || mc0->pred_mode != 0)
                why = "CSI pilot/predictor not supported in split yet";
            else if (cfg->gNBs[0].phy != NULL)
                why = "gNB with PHY (split supported for MAC-to-MAC only)";
            if (why == NULL) {
                for (int u = 0; u < cfg->num_UEs; u++) {
                    const nr_channel_model_cfg_t *cm = &cfg->UEs[u].channel_model;
                    if (cm->is_static) {
                        why = "static channel (CSI/[ul access] diagnostics on UE) not supported in split";
                        break;
                    }
                    if (cm->extra_loss_mode != 0) {
                        why = "channel_model.extra_loss_mode != 0 (scintillation/Markov not supported in split)";
                        break;
                    }
                }
            }
            if (why != NULL) {
                LOG_E(NR_MODEL, "split: %s; run with role=both transport=local\n", why);
                nr_model_deinit(model);
                return NULL;
            }
            LOG_I(NR_MODEL,
                  "[split] role=%s transport=%s timeout=%d ms, (gNB,UE) pairs=%zu\n",
                  model->role == NR_MODEL_ROLE_GNB ? "gnb" : "ue",
                  model->transport == NR_HAL_ZMQ ? "zmq" : "local",
                  model->split_timeout_ms, npair);
        }

        for (int g = 0; g < n_g; g++) {
            const int mode = cfg->gNBs[g].mac ? cfg->gNBs[g].mac->ntn_delay_mode : 0;
            for (int u = 0; u < n_u; u++) {
                const size_t idx = (size_t)g * (size_t)n_u + (size_t)u;
                const int active = (u < cfg->num_UEs) &&
                                   (cfg->gNBs[g].cell_id == cfg->UEs[u].cell_id);
                model->link_active[idx] = active ? 1 : 0;
                model->link_delayed[idx] =
                    (active && mode > 0 && cfg->gNBs[g].mac != NULL &&
                     cfg->UEs[u].mac != NULL) ? 1 : 0;
                if (active)
                    model->ue_any_active[u] = 1;
                if (model->role != NR_MODEL_ROLE_UE && u < cfg->num_UEs &&
                    cfg->UEs[u].mac != NULL) {
                    /* Стартовые BLER — те же, что nr_ue_app_init() кладёт в
                     * UE-стек (для статики и до первого пересчёта динамики). */
                    nr_ue_channel_bler_init(&cfg->UEs[u],
                                            &model->ue_dl_bler[idx],
                                            &model->ue_ul_bler[idx]);
                }
            }
        }
    }

    model->gNBs = calloc(cfg->num_gNBs, sizeof(nr_gnb_t*));
    if (model->gNBs == NULL) {
        LOG_E(NR_MODEL, "model->gNBs error calloc\n");
        nr_model_deinit(model);
        return NULL;
    }
    if (model->role != NR_MODEL_ROLE_UE) {
        for (int i = 0; i < cfg->num_gNBs; i++) {
            model->gNBs[i] = nr_gnb_app_init(&cfg->gNBs[i]);
            if (model->gNBs[i] == NULL) {
                LOG_E(NR_MODEL, "model->gNBs[%d] error init\n", i);
                nr_model_deinit(model);
                return NULL;
            }
        }
    }

    /* UE-роль: канала на UE-стороне нет (он целиком на gNB), поэтому
     * массив каналов не выделяем — код UE-фазы его не читает. */
    if (model->role != NR_MODEL_ROLE_UE) {
    model->channel = calloc(cfg->num_gNBs, sizeof(*model->channel));
    if (model->channel == NULL) {
        LOG_E(NR_MODEL, "model->channel error calloc\n");
        nr_model_deinit(model);
        return NULL;
    }
    for (int i = 0; i < cfg->num_gNBs; i++) {
        model->channel[i] = calloc(cfg->num_UEs, sizeof(**model->channel));
        if (model->channel[i] == NULL) {
            LOG_E(NR_MODEL, "model->channel[%d] error init\n", i);
            nr_model_deinit(model);
            return NULL;
        }
    }
    } /* role != UE */

    /* Начальная ассоциация UE -> CC (multi-CC NTN) ДО PRACH.
     *
     * Режимы (beam_config.cc_assoc_mode):
     *   0 — static: cc_index берётся из конфига UE;
     *   3 — rate-aware: score = eta(SINR_c) / (L_c + 1), где eta —
     *       спектральная эффективность максимального MCS, у которого
     *       BLER(SINR_c) <= bler_target (та же сигмоида, что в AMC стенда);
     *       L_c — число уже ассоциированных UE на CC. Это ожидаемая доля
     *       скорости UE при равнодолевом делении полосы CC. Плохой CC не
     *       запрещается, а получает UE тогда, когда его низкая eta всё ещё
     *       даёт большую долю, чем перегруженный хороший CC;
     *   1 — load-aware: каждый следующий UE садится на наименее загруженный CC
     *       (обратная совместимость с cc_load_aware_ra);
     *   2 — SINR-ограниченная load-aware: для каждого CC оценивается RSRP луча,
     *       который RA выберет на этом CC (beam = cc % num_beams), и берётся
     *       максимум score = RSRP - lambda * load. Кандидаты с RSRP ниже
     *       лучшего более чем на sinr_margin_db отбрасываются;
     *   4 — централизованная PF-ассоциация (baseline Ye et al., 2013): жадно-
     *       последовательный старт по правилу 3, затем покоординатный подъём
     *       Σ_u log(eta(u,c(u)) / L_{c(u)}) до отсутствия улучшающих ходов
     *       (nr_model_assoc_pf_central). Требует RSRP ВСЕХ UE до назначения,
     *       поэтому в сети применим только офлайн — это верхняя граница для
     *       онлайн-правила (7), а не рабочий режим.
     *
     * Геометрия SDM уже построена (nr_model_sdm_model_init выше), gNB и его
     * орбита — тоже (nr_gnb_app_init выше), поэтому RSRP считается по той же
     * диаграмме A(theta), что и в nr_model_sdm_slot_update. C/N берём из
     * статической части channel_model (для dynamic это оценка на t=0; выбор CC
     * всё равно делается один раз при attach).
     *
     * Записываем cc_index в конфиг ДО nr_ue_app_init(), чтобы PHY/MAC UE
     * инициализировались на выбранной несущей: RAR/Msg3/Msg4 должны идти на
     * том же CC, где принята преамбула.
     */
    if (cfg->num_gNBs > 0 && cfg->gNBs[0].mac && cfg->num_UEs > 0) {
        gnb_mac_config_t *gmc = cfg->gNBs[0].mac;
        const int num_cc = gmc->num_cc;
        const int assoc_mode = gmc->cc_assoc_mode;
        if (num_cc > 1 && num_cc <= NFAPI_CC_MAX && assoc_mode > 0) {
            int nb = gmc->beam_num;
            if (nb < 1)
                nb = 1;
            if (nb > NR_SDM_MAX_BEAMS)
                nb = NR_SDM_MAX_BEAMS;
            nr_model_sdm_t *sd = nr_model_sdm_state(model, 0);
            nr_gnb_t *gNB = model->gNBs[0];
            double sat_ecef[3] = {0.0, 0.0, 0.0};
            if (gNB && gNB->orbit.semi_major_axis > 0.0) {
                double x_eci = 0.0, y_eci = 0.0, z_eci = 0.0;
                calculate_satellite_position(&gNB->orbit, model->elapsed_time_s,
                                             &x_eci, &y_eci, &z_eci);
                eci_to_ecef(x_eci, y_eci, z_eci, model->elapsed_time_s,
                            &sat_ecef[0], &sat_ecef[1], &sat_ecef[2]);
            }
            int cc_load[NFAPI_CC_MAX] = {0};
            const bool have_sat = (sat_ecef[0] != 0.0 || sat_ecef[1] != 0.0 ||
                                   sat_ecef[2] != 0.0);

            /* Матрица RSRP (C/N) UE × CC. Считается один раз на attach: она нужна
             * режиму 4 (централизованная PF-ассоциация требует RSRP ВСЕХ UE до
             * назначения) и диагностике SIM_ASSOC_DUMP (полная матрица для
             * внешнего расчёта оптимума, tools/assoc_optimum.py). Режимы 1–3
             * берут из матрицы ту же величину, что считали раньше, поэтому
             * арифметика и результаты не меняются. */
            double (*rsrp_cc)[NFAPI_CC_MAX] =
                calloc((size_t)cfg->num_UEs, sizeof(*rsrp_cc));
            const bool assoc_dump = (getenv("SIM_ASSOC_DUMP") != NULL);
            if (rsrp_cc != NULL) {
                for (int i = 0; i < cfg->num_UEs; i++) {
                    if (cfg->UEs[i].mac == NULL)
                        continue;
                    double snr_common = cfg->UEs[i].channel_model.sinr_dl_db;
                    if (snr_common <= 0.0)
                        snr_common = 15.0;
                    snr_common += NR_CHANNEL_I_DB;
                    nr_model_assoc_rsrp_row(sd, have_sat, sat_ecef, snr_common,
                                            cfg->UEs[i].latitude,
                                            cfg->UEs[i].longitude, nb, num_cc,
                                            gmc->cc_assoc_shadow_sigma_db,
                                            gmc->cc_assoc_shadow_seed, i,
                                            rsrp_cc[i]);
                    if (assoc_dump) {
                        char buf[12 * NFAPI_CC_MAX];
                        int off = 0;
                        buf[0] = '\0';
                        for (int c = 0; c < num_cc && off < (int)sizeof(buf) - 12; c++)
                            off += snprintf(buf + off, sizeof(buf) - (size_t)off,
                                            " %.2f", rsrp_cc[i][c]);
                        LOG_I(NR_MODEL,
                              "[CC-ASSOC-RSRP] ncc=%d nbeams=%d UE %d rsrp_cc=%s\n",
                              num_cc, nb, i, buf);
                    }
                }
            }
            if (assoc_dump) {
                LOG_I(NR_MODEL,
                      "[CC-ASSOC-RSRP] header ncc=%d nbeams=%d max_mcs=%d "
                      "bler_target=%.4f num_ue=%d\n",
                      num_cc, nb, gmc->dl_max_mcs, gmc->cc_assoc_bler_target,
                      cfg->num_UEs);
            }

            /* Режим 4: централизованное назначение для всех UE сразу — считается
             * до последовательного цикла (см. nr_model_assoc_pf_central). */
            int *cc_central = NULL;
            int cc_central_load[NFAPI_CC_MAX] = {0};
            if (assoc_mode == 4 && rsrp_cc != NULL) {
                double (*eta_cc)[NFAPI_CC_MAX] =
                    calloc((size_t)cfg->num_UEs, sizeof(*eta_cc));
                cc_central = calloc((size_t)cfg->num_UEs, sizeof(*cc_central));
                if (eta_cc != NULL && cc_central != NULL) {
                    for (int i = 0; i < cfg->num_UEs; i++)
                        for (int c = 0; c < num_cc; c++)
                            eta_cc[i][c] = nr_model_assoc_eta(
                                rsrp_cc[i][c], gmc->cc_assoc_bler_target,
                                gmc->dl_max_mcs);
                    nr_model_assoc_pf_central(eta_cc, cfg->num_UEs, num_cc,
                                              cc_central, cc_central_load);
                } else {
                    free(cc_central);
                    cc_central = NULL;
                }
                free(eta_cc);
            }

            for (int i = 0; i < cfg->num_UEs; i++) {
                if (cfg->UEs[i].mac == NULL || rsrp_cc == NULL)
                    continue;

                if (cc_central != NULL) {
                    const int c4 = cc_central[i];
                    const int l4 = (cc_central_load[c4] > 0) ? cc_central_load[c4] : 1;
                    LOG_I(NR_MODEL,
                          "[CC-ASSOC] mode=4 UE %d -> cc%d beam%d rsrp=%.1f dB "
                          "load_final=%d weight=%.1f margin=%.1f score=%.4g\n",
                          i, c4, c4 % nb, rsrp_cc[i][c4], l4,
                          gmc->cc_assoc_load_weight_db,
                          gmc->cc_assoc_sinr_margin_db,
                          nr_model_assoc_eta(rsrp_cc[i][c4],
                                             gmc->cc_assoc_bler_target,
                                             gmc->dl_max_mcs) / (double)l4);
                    cfg->UEs[i].mac->cc_index = c4;
                    cc_load[c4]++;
                    continue;
                }

                /* RSRP лучшего CC/луча — опора SINR-ограничения. */
                double best_rsrp_all = -1e18;
                for (int c = 0; c < num_cc; c++) {
                    if (rsrp_cc[i][c] > best_rsrp_all)
                        best_rsrp_all = rsrp_cc[i][c];
                }

                int best_cc = 0;
                double best_score = -1e18;
                double best_rsrp = -1e18;
                for (int c = 0; c < num_cc; c++) {
                    const double rsrp_c = rsrp_cc[i][c];
                    double score;
                    if (assoc_mode == 3) {
                        /* rate-aware: ожидаемая доля скорости на CC */
                        const double eta = nr_model_assoc_eta(
                            rsrp_c, gmc->cc_assoc_bler_target,
                            gmc->dl_max_mcs);
                        score = eta / (double)(cc_load[c] + 1);
                    } else if (assoc_mode >= 2) {
                        if (rsrp_c + gmc->cc_assoc_sinr_margin_db < best_rsrp_all)
                            continue;      /* SINR/RSRP-ограничение */
                        score = rsrp_c - gmc->cc_assoc_load_weight_db * cc_load[c];
                    } else {
                        score = -(double)cc_load[c];  /* чистый load-aware */
                    }
                    if (score > best_score ||
                        (assoc_mode >= 2 && score == best_score && rsrp_c > best_rsrp)) {
                        best_score = score;
                        best_rsrp = rsrp_c;
                        best_cc = c;
                    }
                }

                if (best_rsrp < -1e17) {
                    /* Все кандидаты отброшены SINR-ограничением (типично для
                     * B>C, когда луч CC далёк). Не оставляем UE без CC:
                     * выбираем CC с максимальным RSRP, чтобы attach состоялся;
                     * в отчёте это видно по cc_assoc/RSRP. */
                    for (int c = 0; c < num_cc; c++) {
                        const double rsrp_c = rsrp_cc[i][c];
                        if (rsrp_c > best_rsrp) {
                            best_rsrp = rsrp_c;
                            best_cc = c;
                        }
                    }
                }

                const int assigned_beam = best_cc % nb;
                LOG_I(NR_MODEL,
                      "[CC-ASSOC] mode=%d UE %d -> cc%d beam%d rsrp=%.1f dB "
                      "load_before=%d weight=%.1f margin=%.1f score=%.4g\n",
                      assoc_mode, i, best_cc, assigned_beam, best_rsrp,
                      cc_load[best_cc], gmc->cc_assoc_load_weight_db,
                      gmc->cc_assoc_sinr_margin_db, best_score);
                cfg->UEs[i].mac->cc_index = best_cc;
                cc_load[best_cc]++;
            }
            LOG_I(NR_MODEL,
                  "[CC-ASSOC] summary mode=%d cc=%d beams=%d weight=%.1f margin=%.1f\n",
                  assoc_mode, num_cc, nb, gmc->cc_assoc_load_weight_db,
                  gmc->cc_assoc_sinr_margin_db);
            free(cc_central);
            free(rsrp_cc);
        }
    }

    model->UEs = calloc(cfg->num_UEs, sizeof(*model->UEs));
    if (model->UEs == NULL) {
        LOG_E(NR_MODEL, "model->UEs error calloc\n");
        nr_model_deinit(model);
        return NULL;
    }

    /* MAC-only прогоны (gNB без PHY): UE PHY в модели не используется — ниже
     * UE->stack.phy всё равно обнулялся БЫ (см. блок выбора пайплайна). Раньше
     * PHY-сущность успевала создаться и выброситься: new_nr_ue_phy_entity() с
     * init_nr_ue_signal() + init_nr_ue_transport() — это ~340 МБ RSS на UE
     * (HARQ-буферы LDPC, rxdata/txData, CSI-RS) и ~0.2 с на UE, причём все эти
     * буферы ещё и зануляются. Для 10 UE это ~3.4 ГБ RSS и ~1 млн page-fault
     * на прогон (см. docs: оценка времени кампаний). Поэтому phy_config в
     * nr_ue_app_init() для MAC-only конфигурации не передаём вовсе. */
    /* Оставляем возможность создать UE PHY и в MAC-only прогоне
     * (SIM_UE_PHY=1) — для диагностики и сравнения с прежним поведением:
     * часть глобальных инициализаций PHY (таблицы CRC/DFT/RS) выполняется
     * именно при создании UE-PHY, и MAC-путь может от них зависеть. */
    const char *env_ue_phy = getenv("SIM_UE_PHY");
    const bool want_ue_phy = (env_ue_phy != NULL && atoi(env_ue_phy) != 0);
    const bool model_phy_mode =
        (model->gNBs[0] != NULL && model->gNBs[0]->stack.phy != NULL);
    if (!model_phy_mode && !want_ue_phy) {
        for (int i = 0; i < cfg->num_UEs; i++) {
            if (cfg->UEs[i].phy) {
                free(cfg->UEs[i].phy); /* распарсен, но не нужен */
                cfg->UEs[i].phy = NULL;
            }
        }
    }

    if (model->role != NR_MODEL_ROLE_GNB) {
        for (int i = 0; i < cfg->num_UEs; i++) {
            model->UEs[i] = nr_ue_app_init(&cfg->UEs[i]);
            if (model->UEs[i] == NULL) {
                LOG_E(NR_MODEL, "model->UEs[%d] error init\n", i);
                nr_model_deinit(model);
                return NULL;
            }
        }
    }

    /* RLF wiring: UE не может сам сообщить gNB о потере линка по радио (линка
     * ведь нет), поэтому при объявлении RLF UE через mac->rlf_notify() кладёт
     * свой C-RNTI в отложенную очередь релиза gNB — иначе старый контекст UE
     * навсегда остаётся в connected_ue_list у gNB (утечка контекстов при
     * перерегистрации). Связываем UE с его gNB по cell_id.
     * В split UE-процесс gNB-объекта не имеет: rlf_notify остаётся NULL
     * (require disable_rlf=1 — см. проверку выше), а конфиг-ключи берём из
     * cfg->gNBs[g].mac. */
    for (int i = 0; i < cfg->num_UEs; i++) {
        nr_ue_t *UE = model->UEs[i];
        if (UE == NULL || UE->stack.mac == NULL)
            continue;
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_gnb_t *gNB = model->gNBs[g];
            if (gNB != NULL) {
                if (gNB->cell_id != UE->cell_id)
                    continue;
                UE->stack.mac->serving_gnb_mac = gNB->stack.mac;
                UE->stack.mac->rlf_notify = nr_mac_gnb_ue_rlf;
                /* Пробрасываем gNB-опцию disable_rlf на UE: от неё зависит
                 * поведение UE при исчерпании попыток преамбулы (RA problem). */
                UE->stack.mac->disable_rlf =
                    gNB->stack.mac->mac_config ? gNB->stack.mac->mac_config->disable_rlf : false;
                /* D2: ключ сброса DL HARQ на RA success (mac_config.ue_harq_reset_on_ra) */
                UE->stack.mac->ue_harq_reset_on_ra =
                    gNB->stack.mac->mac_config ? gNB->stack.mac->mac_config->ue_harq_reset_on_ra : 0;
                break;
            }
            if (cfg->gNBs[g].cell_id != UE->cell_id)
                continue;
            if (cfg->gNBs[g].mac != NULL) {
                UE->stack.mac->disable_rlf = cfg->gNBs[g].mac->disable_rlf;
                UE->stack.mac->ue_harq_reset_on_ra = cfg->gNBs[g].mac->ue_harq_reset_on_ra;
                /* split: gNB-объекта в этом процессе нет, RLF-нотификацию
                 * (rlf_notify) отправляем по HAL в gNB-процесс. */
                UE->stack.mac->serving_gnb_mac = model;
                UE->stack.mac->rlf_notify = nr_model_split_rlf_notify;
            }
            break;
        }
    }

    /* ---- Б3/Б4: начальное состояние гейта PRACH и метрики обнаружения ----
     * Ключи берём у gNB 0: сотовый обход и карта UE->сота в модели считаются
     * по gNB 0 (g_ue_cell, nr_model_beam_budget_tick). t_* инициализируем -1
     * («ещё не было»): 0.0 — допустимое время и неотличимо от «с начала».
     * При выключенных ключах поля не используются ни одной веткой кода. */
    {
        const gnb_mac_config_t *mc0 = (cfg->num_gNBs > 0) ? cfg->gNBs[0].mac : NULL;
        const int gate_on = (mc0 && mc0->prach_gate_by_schedule) ? 1 : 0;
        const int disc_on = (mc0 && mc0->discovery_report) ? 1 : 0;
        for (int i = 0; i < cfg->num_UEs; i++) {
            if (model->UEs[i] == NULL || model->UEs[i]->stack.mac == NULL)
                continue;
            nr_ue_prach_gate_t *pg = &model->UEs[i]->stack.mac->prach_gate;
            pg->enabled = gate_on;
            pg->report = disc_on;
            pg->on_ms = cfg->UEs[i].on_ms;
            pg->on = (pg->on_ms <= 0.0) ? 1 : 0;
            pg->t_first_ssb_ms = -1.0;
            pg->t_first_prach_ms = -1.0;
            pg->t_first_access_ms = -1.0;
            if (cfg->UEs[i].on_ms > 0.0)
                g_prach_gate_any_on_ms = 1;
        }
        if (gate_on) {
            const int have_sched = (mc0 && mc0->beam_hopping_mode == 3 &&
                                    mc0->cell_hop_n_phases > 0 &&
                                    mc0->cell_hop_period_slots > 0);
            if (!have_sched) {
                LOG_W(NR_MODEL,
                      "[prach gate] prach_gate_by_schedule=1, but cell sweep schedule is not set (beam_hopping_mode=%d, phases=%d, period=%d) - gate NOT active, behavior unchanged\n",
                      mc0 ? mc0->beam_hopping_mode : -1,
                      mc0 ? mc0->cell_hop_n_phases : 0,
                      mc0 ? mc0->cell_hop_period_slots : 0);
            } else {
                LOG_I(NR_MODEL,
                      "[prach gate] enabled: UE sends PRACH only when the beam is aimed at its cell and after a bc visit (N=%d cells, %d beams, period %d slots = %.1f ms, discovery_report=%d)\n",
                      mc0->num_beam_cells, mc0->beam_num, mc0->cell_hop_period_slots,
                      mc0->cell_hop_period_slots * 0.125, disc_on);
            }
        }
    }


    model->slots_per_frame =
        (model->gNBs[0] != NULL && model->gNBs[0]->stack.mac != NULL)
            ? model->gNBs[0]->stack.mac->frame_structure.numb_slots_frame
            : 10 * (1 << cfg->gNBs[0].mac->numerology);
    model->time_of_tick_s = 0.001f / (1 << model->cfg->gNBs[0].mac->numerology);
    model->elapsed_time_s = 0;
    model->step_size = model->time_of_tick_s;

    /* Период возврата свободных страниц ОС (см. nr_model_tick()):
     * SIM_MALLOC_TRIM_SEC секунд модельного времени. По умолчанию 0 —
     * ВЫКЛЮЧЕНО: после устранения утечки SIB1 (см. nr_rrc_mac_config_req_sib1)
     * живая память стабилизируется на ~1.2 ГБ и возврат страниц ничего не даёт
     * (проверено: 60 с прогон даёт одинаковый RSS с trim и без). Оставлено
     * ручкой для длинных прогонов старых сборок/профилей. */
    {
        const char *env_trim = getenv("SIM_MALLOC_TRIM_SEC");
        const double trim_s = (env_trim && env_trim[0] != '\0') ? atof(env_trim) : 0.0;
        model->malloc_trim_period_ticks =
            (trim_s > 0.0 && model->time_of_tick_s > 0.0)
                ? (int)(trim_s / model->time_of_tick_s + 0.5)
                : 0;
        if (model->malloc_trim_period_ticks < 1)
            model->malloc_trim_period_ticks = 0;
    }

    /* Инициализация LUT для быстрого BLER (nr_channel_bler_fast).
     * Таблица 512-entry статическая, заполняется один раз. */
    nr_channel_bler_fast_init();

    /* One empty DL rsp for channel warmup (counts only; allocated once). */
    model->mac_dl_scratch = calloc(1, main_item_size);
    if (!model->mac_dl_scratch) {
        LOG_E(NR_MODEL, "Error calloc NTN MAC DL scratch\n");
        nr_model_deinit(model);
        return NULL;
    }

    /* Пайплайн выбирается строго по gNBs[0]: если он без PHY, все UE обязаны
     * работать в MAC-режиме. Иначе ue_tx_tick() уходит в phy_ue_tx_tick() и
     * копирует сырые сэмплы (~samples_per_slot*4 байт) в ul_model_request_t
     * из ul_pool -> heap-buffer-overflow. Отключаем UE PHY принудительно.
     * (Случай "gNB с PHY, UE без PHY" не поддерживается по конструкции -
     * логируем ошибку.) */
    /* PHY-сущности UE в MAC-only прогоне не создавались вовсе (см. выше, перед
     * циклом nr_ue_app_init), поэтому обнулять UE->stack.phy здесь не нужно.
     * Исключение — диагностический режим SIM_UE_PHY=1: тогда PHY создан и его
     * надо отключить, чтобы не включался PHY-пайплайн модели. */
    if (!model_phy_mode) {
        for (int j = 0; j < cfg->num_UEs; j++) {
            nr_ue_t *UE = model->UEs[j];
            if (UE == NULL)
                continue;
            if (UE->stack.phy) {
                LOG_W(NR_MODEL,
                      "UE %d: UE PHY created (SIM_UE_PHY=1), but gNB 0 has no PHY - disabling UE PHY (MAC UL path is used)\n", j);
                UE->stack.phy = NULL;
            }
        }
    }

    if (model->gNBs[0] != NULL && model->gNBs[0]->stack.phy) {
        model->dl_tick = nr_model_dl_tick_phy;
        model->ul_tick = nr_model_ul_tick_phy;
    } else if (model->gNBs[0] != NULL && model->gNBs[0]->stack.mac) {
        model->dl_tick = nr_model_dl_tick_mac;
        model->ul_tick = nr_model_ul_tick_mac;
    }

    /* Канал/NTN-линки инициализируются только на gNB-стороне; UE-процесс
     * получает всё нужное (задержки, CC, BLER) в SYNC. */
    if (model->role != NR_MODEL_ROLE_UE) {
    for (int i = 0; i < cfg->num_gNBs; i++) {
        double max_delay_samples = 0;

        /* Спутник (gNB) в ECEF на t=0 и верхняя граница наклонной дальности. */
        orbital_elements_t *orb0 = &model->gNBs[i]->orbit;
        double sx, sy, sz, svx, svy, svz;
        calculate_satellite_ecef_state(orb0, 0.0, &sx, &sy, &sz, &svx, &svy, &svz);
        double max_dist_m = (orb0->semi_major_axis * (1.0 + orb0->eccentricity)
                             + EARTH_RADIUS_KM) * 1000.0;
        gnb_mac_config_t *mac_cfg0 = model->gNBs[i]->stack.mac
                                     ? model->gNBs[i]->stack.mac->mac_config : NULL;

        for (int j = 0; j < cfg->num_UEs; j++) {
            nr_channel_t *ch = &model->channel[i][j];
            if (model->gNBs[i]->cell_id != cfg->UEs[j].cell_id) {
                ch->is_active = false;
                printf("%d ", 0);
                continue;
            }

            /* Режим NTN-задержки (уже нормализован до 0/1/2). */
            int mode = mac_cfg0 ? mac_cfg0->ntn_delay_mode : 0;
            if (mode < 0) /* авто (страховка) */
                mode = (mac_cfg0 && mac_cfg0->cellSpecificKoffset_r17 > 0) ? 2 : 0;

            /* Наклонная дальность спутник->UE на t=0. */
            double lat = DEG2RAD(cfg->UEs[j].latitude);
            double lon = DEG2RAD(cfg->UEs[j].longitude);
            double r_km = EARTH_RADIUS_KM;
            double dx = sx - r_km * cos(lat) * cos(lon);
            double dy = sy - r_km * cos(lat) * sin(lon);
            double dz = sz - r_km * sin(lat);
            double init_dist_m = sqrt(dx * dx + dy * dy + dz * dz) * 1000.0;

            double slot_dur_s = mac_cfg0 ? (0.001 / (double)(1 << mac_cfg0->numerology)) : 0.001;
            int slots_delay = (mode == 0)
                                  ? 0
                                  : (int)ceil(init_dist_m / C_LIGHT / slot_dur_s);

            if (model->UEs != NULL && model->UEs[j] != NULL &&
                model->UEs[j]->stack.phy) {
                model->UEs[j]->stack.phy->static_delay_slots = slots_delay;
            }
                if (model->gNBs[i]->stack.phy) {
                    NR_DL_FRAME_PARMS *fp = &model->gNBs[i]->stack.phy->frame_parms;

                    double sample_rate = fp->samples_per_subframe * 1000.0;
                    int target_delay_samples = fp->get_samples_slot_timestamp(slots_delay, fp, 0);
                    double distance_for_one_slot = (target_delay_samples * SPEED_OF_LIGHT) / sample_rate;

                    /* Несущая [Гц] для NTN-линка. Основной источник — конфиг UE
                     * (dl_CarrierFreq задан в Гц); frame_parms может содержать
                     * 0 или дефолт другого диапазона, из-за чего доплер
                     * считался не в том масштабе (40 кГц вместо ~600 кГц). */
                    const double dl_cf_hz = (cfg->UEs[j].mac && cfg->UEs[j].mac->dl_CarrierFreq > 1000000ull)
                                                ? (double)cfg->UEs[j].mac->dl_CarrierFreq
                                                : (double)fp->dl_CarrierFreq;
                    const double ul_cf_fp = (double)fp->ul_CarrierFreq;
                    const double ul_cf_hz = (ul_cf_fp > 0.25 * dl_cf_hz && ul_cf_fp < 4.0 * dl_cf_hz)
                                                ? ul_cf_fp : dl_cf_hz;
                    ntn_params_t prm_dl = {
                        .carrier_freq_hz = dl_cf_hz,
                        .sample_rate_hz  = sample_rate,
                        .distance_m      = distance_for_one_slot,
                        .velocity_ms     = 0.0,
                        .tx_power_scale  = 1.0,
                    };
                    ntn_params_t prm_ul = {
                        .carrier_freq_hz = ul_cf_hz,
                        .sample_rate_hz  = sample_rate,
                        .distance_m      = distance_for_one_slot,
                        .velocity_ms     = 0.0,
                        .tx_power_scale  = 1.0,
                    };
                    model->gNBs[i]->stack.mac->cellSpecificKoffset_slots =
                        model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17 << fp->numerology_index;
                    printf("=== NTN Channel Config ===\n");
                    printf("cellSpecificKoffset_r17 = %d\n", model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17);
                    printf("numerology_index (mu) = %d\n", fp->numerology_index);
                    printf("mode:               %s\n", ntn_delay_mode_name(mode));
                    printf("slots_delay:        %d slots\n", slots_delay);
                    ntn_link_init(&ch->ul, &prm_ul);
                    ntn_link_init(&ch->dl, &prm_dl);
                    if (ch->dl.delay_samples > max_delay_samples)
                        max_delay_samples = ch->dl.delay_samples;
                    /* Кеш SINR для PHY-режима. */
                    {
                        double f_hz = (double)fp->dl_CarrierFreq;
                        int scs = 15000 << fp->numerology_index;
                        double bw_hz = (double)cfg->UEs[j].mac->N_RB_DL * 12.0 * scs;
                        nr_sinr_cache_init(&ch->sinr_cache,
                                           f_hz, bw_hz,
                                           (mac_cfg0 && mac_cfg0->eirp_dbm > 0.0)
                                               ? mac_cfg0->eirp_dbm
                                               : NR_CHANNEL_DEFAULT_EIRP_DBM,
                                           (mac_cfg0 && mac_cfg0->g_rx_db > 0.0)
                                               ? mac_cfg0->g_rx_db
                                               : NR_CHANNEL_DEFAULT_GRX_DB,
                                           cfg->UEs[j].latitude,
                                           cfg->UEs[j].longitude,
                                           0.0);
                    }
                } else if (model->gNBs[i]->stack.mac && cfg->UEs[j].mac != NULL && mode > 0) {
                    /* MAC-level NTN delay (static/dynamic). Queues hold pointers only. */
                    gnb_mac_config_t *mac_cfg = mac_cfg0;
                    int numerology = mac_cfg->numerology;
                    bool dynamic = (mode == 2);

                    int rc_ml = ntn_mac_link_init(&ch->mac_link, numerology,
                                                  init_dist_m, max_dist_m, dynamic);
                    if (rc_ml == 0) {
                        ntn_mac_link_set_ue_position(&ch->mac_link,
                                                     cfg->UEs[j].latitude,
                                                     cfg->UEs[j].longitude, 0.0);
                        /* Pointer-sized elements: no bulk PDU memcpy in the ring. */
                        rc_ml = ntn_mac_link_alloc_queues(&ch->mac_link,
                                                          sizeof(void *),
                                                          sizeof(void *));
                    }
                    if (rc_ml != 0) {
                        LOG_E(NR_MODEL, "Error init MAC NTN link (gNB %d -> UE %d)\n", i, j);
                        nr_model_deinit(model);
                        return NULL;
                    }

                    model->gNBs[i]->stack.mac->cellSpecificKoffset_slots = 2 * ch->mac_link.delay_slots;  /* RTT */

                    printf("=== NTN MAC Link Init (gNB %d -> UE %d) ===\n", i, j);
                    printf("mode:               %s\n", ntn_delay_mode_name(mode));
                    printf("Init distance:      %.2f km (gNB sat vs UE lat/lon)\n", init_dist_m / 1000.0);
                    printf("Max distance:       %.2f km\n", max_dist_m / 1000.0);
                    printf("Slot duration:      %.4f ms\n", ch->mac_link.slot_duration_s * 1000.0);
                    printf("Delay:              %d slots (%.2f ms, rounded up to slot)\n",
                           ch->mac_link.delay_slots,
                           ch->mac_link.delay_slots * ch->mac_link.slot_duration_s * 1000.0);
                    printf("Queue depth:        %d slots\n", ch->mac_link.max_delay_slots);
                    printf("==========================================\n\n");
                }
                ch->is_active = true;

                /* Инициализация быстрого SINR-кеша для пары (gNB, UE).
                 * Параметры линка (f, bw, EIRP, G_rx) не меняются во время
                 * симуляции, поэтому вычисляем один раз. */
                {
                    /* Частота: для mac2mac берём dl_CarrierFreq из UE mac_config
                     * (если PHY выключен). Для PHY-режима — из frame_parms. */
                    double f_hz = (double)cfg->UEs[j].mac->dl_CarrierFreq;
                    int numerology = mac_cfg0 ? mac_cfg0->numerology : cfg->UEs[j].mac->numerology;
                    double bw_hz = (double)cfg->UEs[j].mac->N_RB_DL * 12.0
                                 * (double)(15000 << numerology);
                    nr_sinr_cache_init(&ch->sinr_cache,
                                       f_hz, bw_hz,
                                       (mac_cfg0 && mac_cfg0->eirp_dbm > 0.0)
                                           ? mac_cfg0->eirp_dbm
                                           : NR_CHANNEL_DEFAULT_EIRP_DBM,
                                       (mac_cfg0 && mac_cfg0->g_rx_db > 0.0)
                                           ? mac_cfg0->g_rx_db
                                           : NR_CHANNEL_DEFAULT_GRX_DB,
                                       cfg->UEs[j].latitude,
                                       cfg->UEs[j].longitude,
                                       0.0 /* UE на поверхности */);
                }

                /* Ф0-пилот: добавочные потери канала (сцинтилляция) и
                 * состояние честного CSI-контура для пары (gNB, UE). */
                {
                    nr_channel_model_cfg_t *cm = &cfg->UEs[j].channel_model;
                    nr_sinr_cache_set_extra(&ch->sinr_cache,
                                            cm->extra_loss_mode,
                                            cm->sh_sigma0_db,
                                            cm->sh_exponent,
                                            cm->sh_tau_ms,
                                            cm->seed,
                                            (cm->static_loss_db > 0.0)
                                                ? cm->static_loss_db : 0.0);
                    if (cm->extra_loss_mode == 3) {
                        const double slot_s = mac_cfg0
                            ? 0.001 / (double)(1 << mac_cfg0->numerology)
                            : 0.001 / (double)(1 << cfg->UEs[j].mac->numerology);
                        nr_sinr_cache_set_ntn38811(&ch->sinr_cache,
                                                   cm->ntn_env, cm->ntn_tdl,
                                                   cm->ntn_los_mean_ms,
                                                   cm->ntn_nlos_mean_ms,
                                                   cm->sh_tau_ms,
                                                   cm->ntn_tap_tau_ms,
                                                   slot_s, cm->seed);
                        static const char *env_names[3] = {"dense_urban","urban","suburban_rural"};
                        printf("[CHAN 38.811] gNB%d UE%d env=%s tdl=%c T_los=%.0f ms "
                               "T_nlos=%.0f ms tau_sh=%.0f ms\n",
                               i, j, env_names[cm->ntn_env], 'A' + cm->ntn_tdl,
                               cm->ntn_los_mean_ms, cm->ntn_nlos_mean_ms,
                               cm->sh_tau_ms);
                    }
                    if (cm->extra_loss_mode == 2) {
                        /* Марковская цепь LOS/NLOS: отдельный поток ГПСЧ
                         * (seed ^ const), чтобы AR(1)-часть при mode 1 и 2
                         * на одном seed совпадала покомпонентно. Длительность
                         * слота — из нумерологии gNB (mac_link может быть ещё
                         * не инициализирован в этой точке). */
                        const double slot_s = mac_cfg0
                            ? 0.001 / (double)(1 << mac_cfg0->numerology)
                            : 0.001 / (double)(1 << cfg->UEs[j].mac->numerology);
                        nr_sinr_cache_set_markov(&ch->sinr_cache,
                                                 cm->mk_nlos_db,
                                                 cm->mk_sigma_nlos_db,
                                                 cm->mk_mean_los_ms,
                                                 cm->mk_mean_nlos_ms,
                                                 slot_s,
                                                 0 /* seed уже задан в set_extra */);
                        printf("[CHAN markov] gNB%d UE%d NLOS=%.1f dB sigma_nlos=%.1f "
                               "T_los=%.0f ms T_nlos=%.0f ms p=%.3e/%.3e per slot\n",
                               i, j, cm->mk_nlos_db, cm->mk_sigma_nlos_db,
                               cm->mk_mean_los_ms, cm->mk_mean_nlos_ms,
                               ch->sinr_cache.mk_p_los_to_nlos,
                               ch->sinr_cache.mk_p_nlos_to_los);
                    }
                    if (model->csi && mac_cfg0) {
                        nr_model_csi_slot_t *cs =
                            &((nr_model_csi_slot_t *)model->csi)[i * cfg->num_UEs + j];
                        cs->cfg.pred_mode           = mac_cfg0->pred_mode;
                        cs->cfg.report_period_slots = mac_cfg0->csi_report_period_slots;
                        cs->cfg.q_db2_per_slot      = mac_cfg0->pred_q_db2_per_slot;
                        cs->cfg.r_quant_db2         = (NTN_CSI_CQI_STEP_DB * NTN_CSI_CQI_STEP_DB) / 12.0;
                        cs->cfg.margin_z            = mac_cfg0->pred_margin_z;
                        cs->cfg.sigma_scale         = (mac_cfg0->pred_sigma_scale > 0.0)
                                                          ? mac_cfg0->pred_sigma_scale : 1.0;
                        cs->cfg.slot_duration_s     = 0.001 / (double)(1 << mac_cfg0->numerology);
                        cs->cfg.enabled             = (mac_cfg0->csi_feedback_mode != 0);
                        cs->cfg.mcs_rule            = mac_cfg0->pred_mcs_rule;
                        cs->cfg.bler_target         = mac_cfg0->pred_bler_target;
                        cs->cfg.pred_lstm_tau_slots = mac_cfg0->pred_lstm_tau_slots;
                        /* Онлайн-корректор порога λ ((19)): включается
                         * ключом pred_lambda_eta > 0. */
                        cs->cfg.lambda_enabled      = (mac_cfg0->pred_lambda_eta > 0.0);
                        cs->cfg.lambda_eta          = mac_cfg0->pred_lambda_eta;
                        cs->cfg.lambda_max          = mac_cfg0->pred_lambda_max;
                        cs->cfg.lambda_min          = mac_cfg0->pred_lambda_min;
                        cs->cfg.lambda_rate_max_db_s = mac_cfg0->pred_lambda_rate_max;
                        cs->cfg.lambda_dl_weight     = mac_cfg0->pred_lambda_dl_weight;
                        /* Конкурент OLLA (сравнение «правило × корректор», блок 3
                         * плана): занимает то же место, что λ. Шаг «вниз» по
                         * умолчанию = up·p* / (1−p*) — классическая настройка,
                         * дающая равновесие E[err] = p*. */
                        cs->cfg.olla_enabled   = (mac_cfg0->pred_olla_up_db > 0.0);
                        cs->cfg.olla_up_db     = mac_cfg0->pred_olla_up_db;
                        cs->cfg.olla_down_db   = (mac_cfg0->pred_olla_down_db > 0.0)
                                                     ? mac_cfg0->pred_olla_down_db
                                                     : mac_cfg0->pred_olla_up_db *
                                                           mac_cfg0->pred_bler_target /
                                                           (1.0 - mac_cfg0->pred_bler_target);
                        cs->cfg.olla_max_db    = (mac_cfg0->pred_olla_max_db > 0.0)
                                                     ? mac_cfg0->pred_olla_max_db : 4.0;
                        cs->cfg.olla_min_db    = (mac_cfg0->pred_olla_min_db > -900.0)
                                                     ? mac_cfg0->pred_olla_min_db
                                                     : -cs->cfg.olla_max_db;
                        cs->cfg.olla_fb_rlc    = (mac_cfg0->pred_olla_fb != 0);
                        cs->cfg.olla_quant_db  = mac_cfg0->pred_olla_quant_db;
                        cs->cfg.olla_init_db   = mac_cfg0->pred_olla_init_db;
                        cs->cfg.olla_rate_max_db_s = mac_cfg0->pred_olla_rate_max;
                        /* AR(1) отклонения SINR от эфемеридной базы: явное
                         * значение, либо авто = exp(-T_slot/tau_corr) при
                         * добавочных потерях, иначе 1.0 (случайное блуждание). */
                        if (mac_cfg0->pred_ar1_rho > 0.0) {
                            cs->cfg.ar1_rho = mac_cfg0->pred_ar1_rho;
                        } else if (cm->extra_loss_mode >= 1 && cm->sh_tau_ms > 0.0) {
                            cs->cfg.ar1_rho = exp(-cs->cfg.slot_duration_s /
                                                  (cm->sh_tau_ms / 1000.0));
                        } else {
                            cs->cfg.ar1_rho = 1.0;
                        }
                        ntn_csi_reset(&cs->st, &cs->cfg);
                        ntn_csi_set_id(&cs->st, i, j); /* имя файла трассы */
                    }
                }


                printf("%d ", 1);
        }
        printf("\n");

#if ENABLE_GUI
        if (model->gNBs[0]->stack.phy) {
            NR_DL_FRAME_PARMS *fp = &model->gNBs[0]->stack.phy->frame_parms;
            nr_waterfall_setup(fp->ofdm_symbol_size, fp->nb_antennas_tx, fp->symbols_per_slot,
                            fp->samples_per_frame_wCP, fp->slots_per_frame);
        }
#endif
        (void)max_delay_samples;
    }
    } /* role != UE: канал/NTN-линки живут только на gNB-стороне */

    model->fast_mac_mode = false;
    const char *fast_mac_env = getenv("SIM_FAST_MAC");
    if (fast_mac_env && fast_mac_env[0] == '1' && model->role != NR_MODEL_ROLE_UE) {
        model->fast_mac_mode = model->gNBs[0]->stack.phy == NULL;
        for (int i = 0; model->fast_mac_mode && i < cfg->num_gNBs; i++) {
            for (int j = 0; j < cfg->num_UEs; j++) {
                if (model->channel[i][j].mac_link.dynamic ||
                    !cfg->UEs[j].channel_model.is_static) {
                    model->fast_mac_mode = false;
                    break;
                }
            }
        }
        LOG_I(NR_MODEL, "Fast static MAC mode: %s\n",
              model->fast_mac_mode ? "enabled" : "not applicable");
    }

    /* Pool sizes from max MAC delay. pointer path: rsp lives in pool until
     * last UE has consumed the delayed envelope. В split каждая сторона
     * аллоцирует только СВОИ пулы (пулы между ролями не шарятся). */
    {
        int max_delay = 0;
        if (model->channel != NULL)
            for (int i = 0; i < cfg->num_gNBs; i++)
                for (int j = 0; j < cfg->num_UEs; j++)
                    if (model->channel[i][j].mac_link.active &&
                        model->channel[i][j].mac_link.max_delay_slots > max_delay)
                        max_delay = model->channel[i][j].mac_link.max_delay_slots;

        size_t dl_blocks = (size_t)cfg->num_gNBs * (size_t)(max_delay + 2);
        size_t dl_extra  = (size_t)cfg->num_gNBs + 4;
        size_t dl_items  = dl_blocks + dl_extra;
        size_t ul_items  = (size_t)cfg->num_UEs * (size_t)(max_delay + 2) + (size_t)cfg->num_UEs + 4;
        size_t env_items = dl_blocks + (size_t)cfg->num_gNBs + 4;

        if (dl_items < 24) dl_items = 24;
        if (ul_items < 24) ul_items = 24;
        if (env_items < 24) env_items = 24;

        /* gNB-сторона split: история d(g,u) по UE-тикам — чтобы выдавать UL
         * ровно в его тик и отличать «пустой слот» (UL ещё не сгенерирован)
         * от «UE отстал». */
        if (model->role == NR_MODEL_ROLE_GNB) {
            model->ul_hist_len = max_delay + 2;
            if (model->ul_hist_len < 2)
                model->ul_hist_len = 2;
            const size_t npair = (size_t)cfg->num_gNBs *
                                 (size_t)(cfg->num_UEs > 0 ? cfg->num_UEs : 1);
            model->ul_d_hist = calloc(npair * (size_t)model->ul_hist_len,
                                      sizeof(uint16_t));
            model->ul_seen = calloc(npair, sizeof(uint32_t));
            if (model->ul_d_hist == NULL || model->ul_seen == NULL) {
                LOG_E(NR_MODEL, "split: failed to allocate UL delay history\n");
                nr_model_deinit(model);
                return NULL;
            }
        }

        if (model->role != NR_MODEL_ROLE_UE) {
            if (memory_pool_init(&model->pool, main_item_size, dl_items) != 0) {
                fprintf(stderr, "Failed to initialize memory pool\n");
                nr_model_deinit(model);
                return NULL;
            }
            if (memory_pool_init(&model->env_pool, sizeof(nr_model_dl_envelope_t), env_items) != 0) {
                fprintf(stderr, "Failed to initialize env pool\n");
                nr_model_deinit(model);
                return NULL;
            }
        }
        if (model->role != NR_MODEL_ROLE_GNB) {
            if (memory_pool_init(&model->ul_pool, sizeof(ul_model_request_t), ul_items) != 0) {
                fprintf(stderr, "Failed to initialize ul pool\n");
                nr_model_deinit(model);
                return NULL;
            }
        }

        if (model->role == NR_MODEL_ROLE_BOTH) {
            printf("Memory pools: rsp_blocks=%zu env=%zu ul_req=%zu (max_delay=%d, rsp_item=%zu)\n",
                   dl_items, env_items, ul_items, max_delay, main_item_size);
        } else {
            /* split: у каждой стороны свои пулы — строка диагностическая,
             * A/B её игнорирует по префиксу [split]. */
            printf("[split] memory pools: rsp_blocks=%zu env=%zu ul_req=%zu "
                   "(max_delay=%d, rsp_item=%zu)\n",
                   model->role != NR_MODEL_ROLE_UE ? dl_items : 0,
                   model->role != NR_MODEL_ROLE_UE ? env_items : 0,
                   model->role != NR_MODEL_ROLE_GNB ? ul_items : 0,
                   max_delay, main_item_size);
        }
    }

    /* ------------------------------------------------------------------
     * Thread-pool for UE-parallel processing. Created once at startup and
     * torn down in nr_model_deinit().
     *
     * По умолчанию — ОДИН поток (последовательный обход UE). Замер после
     * устранения обхода RX-окна RLC (см. nr_rlc_entity_am.c:status_size):
     * 10 UE / 5 с sim — 1 поток 8.6 с против 12.5 с на 10 потоках; 20 UE / 2 с
     * sim — 4.75 с против 5.72 с. Причина: работа на UE стала маленькой, а
     * барьер тика (парковка/побудка воркеров дважды за тик) платится всегда,
     * плюс последовательная часть тика (планировщик gNB) не параллелится.
     * Параллелизм по UE оставлен опцией: SIM_UE_THREADS=N (полезен на очень
     * больших N UE / тяжёлых профилях). Число потоков ограничено числом UE.
     * ------------------------------------------------------------------ */
    {
        const int n_ue = (cfg->num_UEs > 0) ? cfg->num_UEs : 1;

        int nthreads = 1;
        const char *env = getenv("SIM_UE_THREADS");
        if (env && env[0] != '\0') {
            nthreads = atoi(env);
        }
        if (nthreads < 1) nthreads = 1;
        if (nthreads > n_ue) nthreads = n_ue;
        if (nthreads > 32) nthreads = 32;

        tpool_t *pool  = (tpool_t *)calloc(1, sizeof(tpool_t));
        task_ans_t *ans = (task_ans_t *)calloc(1, sizeof(task_ans_t));
        ue_job_desc_t *jobs = (ue_job_desc_t *)calloc(n_ue, sizeof(*jobs));
        void **ulbuf = (void **)calloc(n_ue, sizeof(void *));
        const int n_gn = (cfg->num_gNBs > 0) ? cfg->num_gNBs : 1;
        void **pending_free = (void **)calloc(n_gn, sizeof(void *));
        if (!pool || !ans || !jobs || !ulbuf || !pending_free) {
            LOG_E(NR_MODEL, "Error allocating UE thread-pool state\n");
            free(pool); free(ans); free(jobs); free(ulbuf); free(pending_free);
            nr_model_deinit(model);
            return NULL;
        }

        initFloatingCoresTpool(nthreads, pool, false, (char *)"ue_pool");

        model->ue_tpool     = pool;
        model->ue_ans       = ans;
        model->ue_jobs      = jobs;
        model->ul_data      = ulbuf;
        model->ue_jobs_cap  = n_ue;
        model->num_threads  = nthreads;
        model->pending_free = pending_free;
        model->pending_free_n = 0;
        model->pending_free_cap = n_gn;
        pthread_mutex_init(&model->dl_env_mutex, NULL);

        LOG_I(NR_MODEL, "UE thread pool ready: %d worker(s), %d UE(s)\n",
                     nthreads, cfg->num_UEs);
    }

    /* ---- Split gNB<->UE: буферы/скретчи и HAL () ---- */
    if (model->role != NR_MODEL_ROLE_BOTH) {
        model->wire = malloc(NR_SPLIT_WIRE_CAP);
        model->ul_scratch = calloc(1, sizeof(ul_model_request_t));
        const size_t n_pair = (size_t)cfg->num_gNBs *
                              (size_t)(cfg->num_UEs > 0 ? cfg->num_UEs : 1);
        model->sync_buf_cap = sizeof(nr_split_sync_hdr_t) +
                              n_pair * sizeof(nr_split_ue_sync_t);
        model->sync_buf = calloc(1, model->sync_buf_cap);
        if (model->wire == NULL || model->ul_scratch == NULL ||
            model->sync_buf == NULL) {
            LOG_E(NR_MODEL, "split: failed to allocate transport buffers\n");
            nr_model_deinit(model);
            return NULL;
        }
        if (model->role == NR_MODEL_ROLE_UE) {
            model->dl_scratch = calloc((size_t)cfg->num_UEs, sizeof(*model->dl_scratch));
            model->dl_wire = calloc((size_t)cfg->num_UEs, sizeof(*model->dl_wire));
            if (model->dl_scratch == NULL || model->dl_wire == NULL) {
                LOG_E(NR_MODEL, "split: failed to allocate per-UE buffers\n");
                nr_model_deinit(model);
                return NULL;
            }
            for (int u = 0; u < cfg->num_UEs; u++) {
                model->dl_scratch[u] = calloc(1, main_item_size);
                model->dl_wire[u] = malloc(NR_SPLIT_WIRE_CAP);
                if (model->dl_scratch[u] == NULL || model->dl_wire[u] == NULL) {
                    LOG_E(NR_MODEL, "split: failed to allocate DL scratch for UE %d\n", u);
                    nr_model_deinit(model);
                    return NULL;
                }
            }
        }

        /* gNB bind'ит оба эндпоинта (DL — send, UL — recv), UE connect'ится.
         * DL и SYNC идут по одному PUSH-сокету gNB→UE, поэтому порядок
         * «DL раньше SYNC» гарантирован. */
        const char *ip = getenv("SIM_ZMQ_GNB_IP");
        if (ip == NULL || ip[0] == '\0')
            ip = "127.0.0.1";
        const char *dlp = getenv("SIM_ZMQ_DL_PORT");
        if (dlp == NULL || dlp[0] == '\0')
            dlp = "5555";
        const char *ulp = getenv("SIM_ZMQ_UL_PORT");
        if (ulp == NULL || ulp[0] == '\0')
            ulp = "5556";
        char send_ep[160], recv_ep[160];
        int send_bind, recv_bind;
        if (model->role == NR_MODEL_ROLE_GNB) {
            snprintf(send_ep, sizeof(send_ep), "tcp://*:%s", dlp);
            snprintf(recv_ep, sizeof(recv_ep), "tcp://*:%s", ulp);
            send_bind = 1;
            recv_bind = 1;
        } else {
            snprintf(send_ep, sizeof(send_ep), "tcp://%s:%s", ip, ulp);
            snprintf(recv_ep, sizeof(recv_ep), "tcp://%s:%s", ip, dlp);
            send_bind = 0;
            recv_bind = 0;
        }
        model->link_hal = nr_link_hal_create(NR_HAL_ZMQ, send_ep, send_bind,
                                             recv_ep, recv_bind);
        if (model->link_hal == NULL) {
            LOG_E(NR_MODEL, "split: failed to create ZMQ HAL (send=%s recv=%s)\n",
                  send_ep, recv_ep);
            nr_model_deinit(model);
            return NULL;
        }
        LOG_I(NR_MODEL, "[split] ZMQ %s: send=%s recv=%s\n",
              model->role == NR_MODEL_ROLE_GNB ? "gNB" : "UE", send_ep, recv_ep);
    }

    /* Optional gNB<->UE pipeline (mac2mac only): a persistent UE thread runs
     * the UE phases while the calling thread runs the gNB phases. Gated by
     * SIM_UE_PIPELINE; the default stays the serial path. В split не
     * используется (там своя синхронизация по SYNC). */
    if (getenv("SIM_UE_PIPELINE") != NULL &&
        model->dl_tick == nr_model_dl_tick_mac &&
        model->role == NR_MODEL_ROLE_BOTH) {
        /* SIM_FAST_MAC uses the unlocked pool variants (single-thread fast
         * path). With the pipeline the pools are shared, so force locking. */
        if (model->fast_mac_mode) {
            LOG_W(MODEL, "pipeline: SIM_FAST_MAC needs locked pools; disabling fast mode\n");
            model->fast_mac_mode = 0;
        }
        model->pipe_enabled = 1;
        model->pipe_run = 1;
        if (pthread_create((pthread_t *)&model->pipe_thr, NULL, pipe_ue_thread, model) != 0) {
            LOG_E(MODEL, "pipeline: failed to create UE thread, falling back to serial\n");
            model->pipe_enabled = 0;
            model->pipe_run = 0;
        }
    }

    return model;
}

void nr_model_deinit(nr_model_t *model) {
    if (model == NULL)
        return;

    if (model->pipe_enabled) {
        __atomic_store_n(&model->pipe_run, 0, __ATOMIC_RELEASE);
        pthread_join((pthread_t)model->pipe_thr, NULL);
        model->pipe_enabled = 0;
    }

    free(model->mac_dl_scratch);
    model->mac_dl_scratch = NULL;

    /* Ф0-пилот: состояние CSI-контура/предиктора (+ закрыть файлы трассы). */
    if (model->csi && model->cfg) {
        const int n_ue = model->cfg->num_UEs ? model->cfg->num_UEs : 1;
        nr_model_csi_slot_t *arr = (nr_model_csi_slot_t *)model->csi;
        for (int k = 0; k < model->cfg->num_gNBs * n_ue; k++)
            ntn_csi_trace_close(&arr[k].st);
    }
    free(model->csi);
    free(model->ue_cc);
    model->ue_cc = NULL;
    model->csi = NULL;

    /* SDM: геометрия лучей и результаты раскладки. */
    free(model->sdm);
    model->sdm = NULL;

    /* Stop & join every UE worker BEFORE the memory pools are destroyed, so
     * no task may still be touching pool memory when they are freed. */
    if (model->ue_tpool) {
        abortTpool((tpool_t *)model->ue_tpool);
        free(model->ue_tpool);
        model->ue_tpool = NULL;
    }
    if (model->ue_ans) {
        free(model->ue_ans);
        model->ue_ans = NULL;
    }
    free(model->ue_jobs);
    model->ue_jobs = NULL;
    free(model->ul_data);
    model->ul_data = NULL;
    free(model->pending_free);
    model->pending_free = NULL;
    model->pending_free_n = 0;
    /* Only destroy the lock if the pool was actually brought up (num_threads
     * is set right after pthread_mutex_init in nr_model_init()). */
    if (model->num_threads > 0)
        pthread_mutex_destroy(&model->dl_env_mutex);

    nr_model_config_t *cfg = model->cfg;

    if (model->UEs && cfg) {
        for (int i = 0; i < cfg->num_UEs; i++) {
            if (model->UEs[i])
                nr_ue_app_deinit(model->UEs[i]);
        }
        free(model->UEs);
        model->UEs = NULL;
    }

    if (model->gNBs && cfg) {
        for (int i = 0; i < cfg->num_gNBs; i++) {
            if (model->gNBs[i])
                nr_gnb_app_deinit(model->gNBs[i]);
        }
        free(model->gNBs);
        model->gNBs = NULL;
    }

    if (model->channel && cfg) {
        for (int i = 0; i < cfg->num_gNBs; i++) {
            if (model->channel[i]) {
                for (int j = 0; j < cfg->num_UEs; j++) {
                    if (model->channel[i][j].is_active) {
                        ntn_link_free(&model->channel[i][j].ul);
                        ntn_link_free(&model->channel[i][j].dl);
                    }
                    ntn_mac_link_free(&model->channel[i][j].mac_link);
                }
                free(model->channel[i]);
            }
        }
        free(model->channel);
        model->channel = NULL;
    }

    if (model->pool.memory) {
        size_t total, used, free_blocks;
        memory_pool_stats(&model->pool, &total, &used, &free_blocks);
        printf("Final stats: total=%zu, used=%zu, free=%zu\n", total, used, free_blocks);
        memory_pool_destroy(&model->pool);
        printf("Memory pool destroyed\n");
    }
    if (model->env_pool.memory)
        memory_pool_destroy(&model->env_pool);
    if (model->ul_pool.memory)
        memory_pool_destroy(&model->ul_pool);

    /* Split: HAL и буферы транспорта (после остановки пула/потоков). */
    if (model->link_hal != NULL) {
        nr_link_hal_destroy((nr_link_hal_t *)model->link_hal);
        model->link_hal = NULL;
    }
    if (model->dl_scratch != NULL && model->cfg != NULL) {
        for (int u = 0; u < model->cfg->num_UEs; u++)
            free(model->dl_scratch[u]);
        free(model->dl_scratch);
        model->dl_scratch = NULL;
    }
    if (model->dl_wire != NULL && model->cfg != NULL) {
        for (int u = 0; u < model->cfg->num_UEs; u++)
            free(model->dl_wire[u]);
        free(model->dl_wire);
        model->dl_wire = NULL;
    }
    free(model->wire);
    model->wire = NULL;
    free(model->ul_scratch);
    model->ul_scratch = NULL;
    free(model->sync_buf);
    model->sync_buf = NULL;
    model->sync_buf_cap = 0;
    free(model->link_active);
    free(model->link_delayed);
    free(model->ue_any_active);
    free(model->ue_rnti);
    free(model->ue_dl_bler);
    free(model->ue_ul_bler);
    free(model->link_delay);
    free(model->link_rtt_ms);
    model->link_delay = NULL;
    model->link_rtt_ms = NULL;
    free(model->ul_d_hist);
    free(model->ul_seen);
    model->ul_d_hist = NULL;
    model->ul_seen = NULL;
    model->ul_hist_len = 0;
    model->link_active = NULL;
    model->link_delayed = NULL;
    model->ue_any_active = NULL;
    model->ue_rnti = NULL;
    model->ue_dl_bler = NULL;
    model->ue_ul_bler = NULL;

    free(model);
}

/* ============================================================================
 * UE-parallelisation with the OAI Thread Pool.
 *
 * Reasoning: with many UEs the per-UE work on every TTI is done serially in
 * the calling thread, so tick time scales linearly with num_UEs. Instead we
 * express the per-UE part of each tick loop as a worker function with the
 * thread-pool signature `void (*)(void*)` (task_t.func) and submit one task
 * per UE to `model->ue_tpool`. A task_ans_t barrier is re-initialised on
 * every submission round so the calling thread blocks in `join_task_ans()`
 * until *all* UEs of the current tick finished before any processing that
 * depends on them may begin.
 *
 * Thread safety:
 *  - each worker writes to ITS OWN UE state (model->UEs[u]) and its OWN
 *    column of the channel matrix (channel[g][u]) -> no per-UE lock needed.
 *  - memory_pool_alloc/free already hold an internal mutex.
 *  - the only truly shared object per gNB is the ref-counted
 *    `nr_model_dl_envelope_t` (all its subscribers deref the same envelope);
 *    the decrement + conditional free is serialised by model->dl_env_mutex
 *    (a tiny section, not the whole processing).
 * ==========================================================================*/

/* ----------------------------------------------------------------------------
 * Run `fn(model, u)` for every UE (0..count-1) in the worker pool and block
 * until all jobs of this tick ran. Answers are collected through task_ans_t
 * (init -> submit -> join). This is the per-tick barrier.
 * If the pool has no workers (len_thr==0), pushTpool() runs the task inline,
 * i.e. the loop stays serial but without thread overhead.
 * --------------------------------------------------------------------------*/
static void run_ue_jobs(nr_model_t *model, int count, void (*fn)(void *))
{
    if (count <= 0)
        return;
    if (model->ue_tpool == NULL || model->ue_ans == NULL) {
        LOG_E(NR_MODEL, "UE thread pool was not initialised; skipping jobs!\n");
        return;
    }

    tpool_t    *pool = (tpool_t *)model->ue_tpool;
    ue_job_desc_t *jobs = (ue_job_desc_t *)model->ue_jobs;

    int cap = (count < model->ue_jobs_cap) ? count : model->ue_jobs_cap;

    /* Одна задача на воркер (UE распределяются по задачам циклически). Раньше
     * задач было по одной на UE: на каждый тик это лишние push/pop в очередь
     * пула и лишние пробуждения воркеров, которые на малой работе стоят
     * дороже самой работы (замер: ~0.2 мс sys на тик при 10 UE). */
    int njobs = (model->num_threads > 0) ? model->num_threads : 1;
    if (njobs > cap)
        njobs = cap;
    if (njobs < 1)
        njobs = 1;

    if (njobs == 1) {
        ue_job_desc_t *jdcur = &jobs[0];
        jdcur->model = model;
        jdcur->u0 = 0;
        jdcur->stride = 1;
        jdcur->bar = NULL;
        fn(jdcur);
        return;
    }

    /* Barrier round for THIS tick. join_task_ans() below blocks until the
     * last job called completed_task_ans(). */
    ue_bar_init(&g_ue_bar, njobs);

    for (int j = 0; j < njobs; j++) {
        ue_job_desc_t *jdcur = &jobs[j];
        jdcur->model  = model;
        jdcur->u0     = j;
        jdcur->stride = njobs;
        jdcur->bar    = &g_ue_bar;
        task_t t = {.func = fn, .args = jdcur};
        pushTpool(pool, t);
    }

    /* Wait for ALL UEs of this TTI -> tick barrier (spin, no futex). */
    ue_bar_wait(&g_ue_bar);
}

/* Worker: DL delivery to a single UE (per TTI). Extracted from the body of
 * the old `for (u...) for (g...)` delivery loop. Each UE only touches its own
 * mac-RX state and its own channel[g][u].mac_link. */
static void ue_dl_delivery_job(void *arg)
{
    ue_job_desc_t *job  = (ue_job_desc_t *)arg;
    nr_model_t   *model = job->model;

    nr_model_config_t *cfg = model->cfg;
    const int frame = model->frame;
    const int slot  = model->slot;

    /* Задача обслуживает UE u0, u0+stride, ... (см. run_ue_jobs). */
    for (int u = job->u0; u < cfg->num_UEs; u += job->stride) {
    nr_ue_t *UE = model->UEs[u];

    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_channel_t *ch = &model->channel[g][u];
        if (!ntn_mac_link_active(&ch->mac_link))
            continue;

        /* Обслуживающий CC берём из кэша (обновлён последовательной частью
         * тика) — читать список UE gNB из воркера нельзя (гонка). */
        if (UE->stack.mac != NULL)
            UE->stack.mac->cc_index = nr_model_ue_serving_cc_cached(model, g, u);

        nr_model_dl_envelope_t *env = NULL;
        if (model_hal_pop(model, NR_HAL_DL, g, u, &env, sizeof(env), model->tick) && env && env->rsp) {
            NR_Sched_Rsp_t *rsp = env->rsp;
            rsp->frame           = frame;
            rsp->slot            = slot;
            /* Задержанный ответ доставляется "сейчас": переставляем метки времени
             * у всех CC (UE читает только свой, но так структура согласована). */
            for (int cc = 0; cc < NFAPI_CC_MAX; cc++) {
                rsp->DL_req[cc].SFN      = frame;
                rsp->DL_req[cc].Slot     = slot;
                rsp->UL_dci_req[cc].SFN  = frame;
                rsp->UL_dci_req[cc].Slot = slot;
            }
            ue_rx_tick((void *)UE, rsp);

            /* env is shared by all UEs subscribed to the same gNB -> guard.
             * The UE that decrements to 0 must NOT free while other workers
             * of the same tick may still be reading the envelope, so we only
             * record it here; the caller drains the pending list once the
             * tick barrier returns (no worker is touching it anymore). */
            int left;
            pthread_mutex_lock(&model->dl_env_mutex);
            left = --env->refcnt;
            if (left == 0 && model->pending_free_n < model->pending_free_cap)
                ((nr_model_dl_envelope_t **)model->pending_free)[model->pending_free_n++] = env;
            pthread_mutex_unlock(&model->dl_env_mutex);
        } else {
            /* Warmup / empty: no multi-MB memset */
            NR_Sched_Rsp_t *rsp = model->mac_dl_scratch;
            nr_sched_rsp_clear_counts(rsp, frame, slot);
            ue_rx_tick((void *)UE, rsp);
        }
    } /* for g */
    } /* for u */
    if (job->bar)
        ue_bar_done(job->bar);
}

/* Worker: per-UE UL traffic generation (RLC arrival + MAC TX scheduling).
 * Extracted from "phase A" of the old ul_tick loop. We only run the TX side
 * here: each UE writes its OWN ul_data[u] slot, so no lock is required. The
 * shared-gNB delivery (gnb_rx_tick) is done later, serially, because it
 * writes the SAME gNB MAC state for all its UEs. */
static void ue_ul_output_job(void *arg)
{
    ue_job_desc_t *jd    = (ue_job_desc_t *)arg;
    nr_model_t   *model = jd->model;

    /* Задача обслуживает UE u0, u0+stride, ... (см. run_ue_jobs). */
    for (int u = jd->u0; u < model->cfg->num_UEs; u += jd->stride) {
    /* Each worker allocates from its own... but ul_pool is shared and already
     * mutex-protected, so parallel alloc/free stays correct. */
    ul_model_request_t *ue_data = (ul_model_request_t *)nr_model_pool_alloc_raw(model, &model->ul_pool);
    if (ue_data == NULL) {
        LOG_E(MODEL, "ul pool alloc\n");
        abort();
    }
    ue_data->header = NRMODEL_MAGIC;
    ue_data->nPDUs  = 0;
    ue_data->SFN    = 0;
    ue_data->Slot   = 0;

    /* Heavy per-UE stack (RLC timers + MAC UL scheduling): safe because each
     * UE owns its mac/rlc context and no global mutable state is touched. */
    ue_tx_tick((void *)model->UEs[u], ue_data);

    /* Independent write: indexed by ue_id, no lock needed. */
    ((void **)model->ul_data)[u] = (void *)ue_data;
    }

    if (jd->bar)
        ue_bar_done(jd->bar);
}

/* Phase: gNB DL scheduling + pushing delayed envelopes (serial, gNB side). */
static void gnb_dl_phase(nr_model_t *model) {
    if (!model->channel) return;

    nr_model_config_t *cfg = model->cfg;
    int slot = model->slot;
    int frame = model->frame;
    bool ue_has_active_channel[cfg->num_UEs];

    /* Мульти-CC: обновляем кэш «UE -> CC» в последовательной части тика (до
     * запуска UE-воркеров): дальше воркеры читают только кэш. */
    nr_model_refresh_ue_cc(model);

    for (int u = 0; u < cfg->num_UEs; u++) {
        ue_has_active_channel[u] = false;
        for (int g = 0; g < cfg->num_gNBs; g++) {
            if (model->channel[g][u].is_active) {
                ue_has_active_channel[u] = true;
                break;
            }
        }
    }

    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        NR_Sched_Rsp_t *gnb_data = nr_model_pool_alloc_raw(model, &model->pool);
        if (!gnb_data) { LOG_E(MODEL, "pool alloc DL\n"); abort(); }

        nr_sched_rsp_clear_counts(gnb_data, frame, slot);

        gnb_tx_tick(gNB, gnb_data);
        int n_subs = 0;
        for (int u = 0; u < cfg->num_UEs; u++)
            if (ntn_mac_link_active(&model->channel[g][u].mac_link))
                n_subs++;

        nr_model_dl_envelope_t *env = NULL;
        if (n_subs > 0) {
            env = (nr_model_dl_envelope_t *)nr_model_pool_alloc(model, &model->env_pool);
            if (!env) { LOG_E(MODEL, "env pool alloc\n"); abort(); }
            env->rsp = gnb_data;
            env->frame = (uint32_t)frame;
            env->slot = (uint32_t)slot;
            env->refcnt = n_subs;
        }

        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_ue_t *UE = model->UEs[u];
            nr_channel_t *ch = &model->channel[g][u];

            if (ntn_mac_link_active(&ch->mac_link)) {
                /* 8-byte pointer into the delay ring */
                model_hal_push(model, NR_HAL_DL, g, u, &env, sizeof(env), model->tick + (uint64_t)ch->mac_link.delay_slots);
                continue;
            }

            if (!ue_has_active_channel[u]) continue;
            ue_rx_tick((void *)UE, gnb_data);
        }

        if (n_subs == 0)
            nr_model_pool_free(model, &model->pool, gnb_data);
    }
}

/* Phase: UE DL delivery (parallel per-UE jobs). The envelope/gnb_data free is
 * deferred to the gNB side (dl_flush_pending), so a pool is only ever touched
 * by the thread that allocates from it (no cross-thread pool contention). */
static void ue_dl_phase(nr_model_t *model) {
    nr_model_config_t *cfg = model->cfg;

    /* Deliver delayed DL. One job per UE: each UE only reads its own channel
     * column and writes its own Rx state, so the per-UE work is independent.
     * run_ue_jobs() blocks here on the tick barrier until ALL UEs consumed
     * their delayed envelope for this slot before the next tick may start. */
    run_ue_jobs(model, cfg->num_UEs, ue_dl_delivery_job);
}

/* Free envelopes whose ref-count reached 0. Runs on the gNB side (the
 * allocator) after the UE phase; the tick barrier guarantees no UE worker
 * still touches them. */
static void dl_flush_pending(nr_model_t *model) {
    for (int i = 0; i < model->pending_free_n; i++) {
        nr_model_dl_envelope_t *env =
            ((nr_model_dl_envelope_t **)model->pending_free)[i];
        nr_model_pool_free(model, &model->pool, env->rsp);
        nr_model_pool_free(model, &model->env_pool, env);
    }
    model->pending_free_n = 0;
}

static void nr_model_dl_tick_mac(nr_model_t *model) {
    gnb_dl_phase(model);
    ue_dl_phase(model);
    dl_flush_pending(model);
}

/* Phase: UE UL generation + routing to the delayed gNB link (UE side). */
static void ue_ul_phase(nr_model_t *model) {
    if (!model->channel) return;

    nr_model_config_t *cfg = model->cfg;
    bool gnb_has_active_channel[cfg->num_gNBs];

    for (int g = 0; g < cfg->num_gNBs; g++) {
        gnb_has_active_channel[g] = false;
        for (int u = 0; u < cfg->num_UEs; u++) {
            if (model->channel[g][u].is_active) {
                gnb_has_active_channel[g] = true;
                break;
            }
        }
    }

    /* Phase A (parallel): generate UL traffic per UE.
     * Each worker executes the heavy RLC/MAC TX tick on its OWN UE and writes
     * the result into ul_data[u]. run_ue_jobs() blocks until every UE of this
     * TTI has produced its request, so Phase B may safely read ul_data[]. */
    run_ue_jobs(model, cfg->num_UEs, ue_ul_output_job);

    /* Phase B (serial): route each UE's request to its active gNB link(s).
     * gnb_rx_tick(gNB, req) writes the SHARED gNB MAC state, so it cannot run
     * in parallel across UEs that belong to the same gNB. */
    for (int u = 0; u < cfg->num_UEs; u++) {
        ul_model_request_t *ue_data =
            (ul_model_request_t *)((void **)model->ul_data)[u];
        bool delayed = false;
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_channel_t *ch = &model->channel[g][u];

            if (ntn_mac_link_active(&ch->mac_link)) {
                /* Store pointer — PDU stays in ul_pool until pop. */
                nr_model_ul_stamp_cc(model, g, u, ue_data);
                model_hal_push(model, NR_HAL_UL, g, u, &ue_data, sizeof(ue_data), model->tick + (uint64_t)ch->mac_link.delay_slots);
                delayed = true;
                continue;
            }

            if (!gnb_has_active_channel[g]) continue;
            nr_model_ul_stamp_cc(model, g, u, ue_data);
            gnb_rx_tick(model->gNBs[g], ue_data);
        }

        if (!delayed)
            nr_model_pool_free(model, &model->ul_pool, ue_data);
        /* If delayed, ownership moves with the queue pointer; free on pop. */
    }
}

/* Phase: gNB UL RX of delayed requests (serial, gNB side). */
static void gnb_ul_phase(nr_model_t *model) {
    if (!model->channel) return;
    nr_model_config_t *cfg = model->cfg;

    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ntn_mac_link_active(&ch->mac_link)) continue;

            ul_model_request_t *req = NULL;
            if (model_hal_pop(model, NR_HAL_UL, g, u, &req, sizeof(req), model->tick) && req) {
                /* Internal uci_list must point into this request object. */
                for (int p = 0; p < req->nPDUs; p++) {
                    if (req->ul_req_body[p].PDUType == NR_MODEL_MAC_UCI_IND_PDU)
                        req->ul_req_body[p].uci_ind.uci_list = &req->uci_list_pdu[0];
                }
                req->SFN = gNB->frame_rx;
                req->Slot = gNB->slot_rx;
                nr_model_ul_stamp_cc(model, g, u, req);
                gnb_rx_tick(gNB, req);
                nr_model_pool_free(model, &model->ul_pool, req);
            } else {
                /* Warmup / empty UL: tiny stack object, no heap memset of large PDUs. */
                ul_model_request_t empty;
                empty.header = NRMODEL_MAGIC;
                empty.nPDUs = 0;
                empty.SFN = gNB->frame_rx;
                empty.Slot = gNB->slot_rx;
                nr_model_ul_stamp_cc(model, g, u, &empty);
                gnb_rx_tick(gNB, &empty);
            }
        }

        gNB->slot_rx = (gNB->slot_rx + 1) % model->slots_per_frame;
        if (gNB->slot_rx == 0)
            gNB->frame_rx = (gNB->frame_rx + 1) % 1024;
    }
}

static void nr_model_ul_tick_mac(nr_model_t *model) {
    ue_ul_phase(model);
    gnb_ul_phase(model);
}

static void nr_model_tick_mac_fast_single(nr_model_t *model)
{
    nr_gnb_t *gNB = model->gNBs[0];
    nr_ue_t *UE = model->UEs[0];
    nr_channel_t *ch = &model->channel[0][0];

    nr_model_refresh_ue_cc(model);   /* кэш UE->CC (последовательный контекст) */

    NR_Sched_Rsp_t *dl_data = nr_model_pool_alloc_raw(model, &model->pool);
    if (!dl_data) abort();
    nr_sched_rsp_clear_counts(dl_data, model->frame, model->slot);
    gnb_tx_tick(gNB, dl_data);

    if (!ntn_mac_link_active(&ch->mac_link)) {
        ue_rx_tick((void *)UE, dl_data);
        nr_model_pool_free(model, &model->pool, dl_data);
    } else {
        nr_model_dl_envelope_t *env =
            (nr_model_dl_envelope_t *)nr_model_pool_alloc(model, &model->env_pool);
        if (!env) abort();
        env->rsp = dl_data;
        env->frame = (uint32_t)model->frame;
        env->slot = (uint32_t)model->slot;
        env->refcnt = 1;
        ntn_mac_dl_push(&ch->mac_link, &env, model->tick);

        nr_model_dl_envelope_t *ready = NULL;
        if (UE->stack.mac != NULL)
            UE->stack.mac->cc_index = nr_model_ue_serving_cc_cached(model, 0, 0);
        if (ntn_mac_dl_pop(&ch->mac_link, model->tick, &ready) && ready && ready->rsp) {
            ready->rsp->frame = model->frame;
            ready->rsp->slot = model->slot;
            for (int cc = 0; cc < NFAPI_CC_MAX; cc++) {
                ready->rsp->DL_req[cc].SFN = model->frame;
                ready->rsp->DL_req[cc].Slot = model->slot;
                ready->rsp->UL_dci_req[cc].SFN = model->frame;
                ready->rsp->UL_dci_req[cc].Slot = model->slot;
            }
            ue_rx_tick((void *)UE, ready->rsp);
            nr_model_pool_free(model, &model->pool, ready->rsp);
            nr_model_pool_free(model, &model->env_pool, ready);
        } else {
            nr_sched_rsp_clear_counts(model->mac_dl_scratch, model->frame, model->slot);
            ue_rx_tick((void *)UE, model->mac_dl_scratch);
        }
    }

    ul_model_request_t *ul_data =
        (ul_model_request_t *)nr_model_pool_alloc_raw(model, &model->ul_pool);
    if (!ul_data) abort();
    ul_data->header = NRMODEL_MAGIC;
    ul_data->nPDUs = 0;
    ul_data->SFN = 0;
    ul_data->Slot = 0;
    ue_tx_tick((void *)UE, ul_data);

    if (!ntn_mac_link_active(&ch->mac_link)) {
        nr_model_ul_stamp_cc(model, 0, 0, ul_data);
        gnb_rx_tick(gNB, ul_data);
        nr_model_pool_free(model, &model->ul_pool, ul_data);
    } else {
        nr_model_ul_stamp_cc(model, 0, 0, ul_data);
        ntn_mac_ul_push(&ch->mac_link, &ul_data, model->tick);
        ul_model_request_t *ready = NULL;
        if (ntn_mac_ul_pop(&ch->mac_link, model->tick, &ready) && ready) {
            for (int p = 0; p < ready->nPDUs; p++) {
                if (ready->ul_req_body[p].PDUType == NR_MODEL_MAC_UCI_IND_PDU)
                    ready->ul_req_body[p].uci_ind.uci_list = &ready->uci_list_pdu[0];
            }
            ready->SFN = gNB->frame_rx;
            ready->Slot = gNB->slot_rx;
            gnb_rx_tick(gNB, ready);
            nr_model_pool_free(model, &model->ul_pool, ready);
        } else {
            ul_model_request_t empty = {
                .header = NRMODEL_MAGIC,
                .nPDUs = 0,
                .SFN = gNB->frame_rx,
                .Slot = gNB->slot_rx,
                .CC_id = 0
            };
            gnb_rx_tick(gNB, &empty);
        }
    }

    gNB->slot_rx = (gNB->slot_rx + 1) % model->slots_per_frame;
    if (gNB->slot_rx == 0)
        gNB->frame_rx = (gNB->frame_rx + 1) % 1024;
}

static void nr_model_dl_tick_phy(nr_model_t *model) {
    if (!model->channel) return;
    
    nr_model_config_t *cfg = model->cfg;
    int slot = model->slot;
    int frame = model->frame;
    
    // Получаем данные от всех gNB
    void *gnb_data[cfg->num_gNBs];
    int samples_per_slot[cfg->num_gNBs];
    
    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        samples_per_slot[g] = gNB->stack.phy->frame_parms.get_samples_per_slot(
                                slot, &gNB->stack.phy->frame_parms);
        
        gnb_data[g] = memory_pool_alloc(&model->pool);
        if (!gnb_data[g]) { LOG_E(MODEL, "pool alloc\n"); abort(); }
        memset(gnb_data[g], 0, samples_per_slot[g] * sizeof(int32_t));
        
        gnb_tx_tick(gNB, gnb_data[g]);
    }
    
    // Передаём данные через NTN канал каждому UE
    for (int u = 0; u < cfg->num_UEs; u++) {
        nr_ue_t *UE = model->UEs[u];
        
        // Определяем максимальный размер слота для этого UE
        int max_samples = 0;
        bool has_active_channel = false;
        for (int g = 0; g < cfg->num_gNBs; g++) {
            if (model->channel[g][u].is_active) {
                has_active_channel = true;
                if (samples_per_slot[g] > max_samples) {
                    max_samples = samples_per_slot[g];
                }
            }
        }
        
        if (!has_active_channel) continue;
        
        void *ue_data = memory_pool_alloc(&model->pool);
        if (!ue_data) { LOG_E(MODEL, "pool alloc\n"); abort(); }
        memset(ue_data, 0, max_samples * sizeof(int32_t));
        
        // Канал + суммирование всех gNB для этого UE
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ch->is_active) continue;
            // Логируем мощность до канала
            // log_signal_power("DL gNB TX", gnb_data[g], samples_per_slot[g], model->gNBs[g]->frame_tx, model->gNBs[g]->slot_tx);
            
            ntn_link_apply(&ch->dl, ue_data, gnb_data[g], samples_per_slot[g]);
        }
        
        // Логируем мощность после канала (суммарную)
        // log_signal_power("DL UE RX", ue_data, max_samples, UE->frame_rx, UE->slot_rx);
        
        // Задержка уже учтена в канале, передаём с оригинальными frame/slot
        ue_rx_tick((void *)UE, ue_data);
        memory_pool_free(&model->pool, ue_data);
    }
    
    for (int g = 0; g < cfg->num_gNBs; g++) {
        memory_pool_free(&model->pool, gnb_data[g]);
    }
}

static void nr_model_ul_tick_phy(nr_model_t *model) {
    if (!model->channel) return;
    
    nr_model_config_t *cfg = model->cfg;
    int slot = model->slot;
    int frame = model->frame;
    
    void *ue_data[cfg->num_UEs];
    
    for (int u = 0; u < cfg->num_UEs; u++) {
        ue_data[u] = memory_pool_alloc(&model->pool);
        if (!ue_data[u]) { LOG_E(MODEL, "pool alloc\n"); abort(); }
        
        nr_ue_t *UE = model->UEs[u];
        ue_tx_tick((void *)UE, ue_data[u]);
    }
    
    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        int samples_per_slot = gNB->stack.phy->frame_parms.get_samples_per_slot(
                                slot, &gNB->stack.phy->frame_parms);
        
        bool has_active_channel = false;
        for (int u = 0; u < cfg->num_UEs; u++) {
            if (model->channel[g][u].is_active) {
                has_active_channel = true;
                break;
            }
        }
        
        if (!has_active_channel) continue;
        
        void *gnb_data = memory_pool_alloc(&model->pool);
        if (!gnb_data) { LOG_E(MODEL, "pool alloc\n"); abort(); }
        memset(gnb_data, 0, samples_per_slot * sizeof(int32_t));
        
        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ch->is_active) continue;
            
            PHY_VARS_NR_UE *phy_ue = (PHY_VARS_NR_UE *)model->UEs[u]->stack.phy;
            ch->ul.ta_samples = phy_ue->timing_advance + phy_ue->timing_advance_ntn;
            ch->ul.apply_ta = true;
            // log_signal_power("UL UE TX", ue_data[u], samples_per_slot, model->UEs[u]->frame_tx, model->UEs[u]->slot_tx);
            ntn_link_apply(&ch->ul, gnb_data, ue_data[u], samples_per_slot);
            
            ch->ul.ta_samples = 0;
        }
        // log_signal_power("UL gNB RX", gnb_data, samples_per_slot, gNB->frame_rx, gNB->slot_rx);
        gnb_rx_tick(gNB, gnb_data);
        memory_pool_free(&model->pool, gnb_data);
        gNB[g].slot_rx = (gNB[g].slot_rx + 1) % gNB[g].stack.mac->frame_structure.numb_slots_frame;
        if (gNB[g].slot_rx == 0) {
            gNB[g].frame_rx = (gNB[g].frame_rx + 1) % 1024;
        }
    }
    for (int u = 0; u < cfg->num_UEs; u++) {
        memory_pool_free(&model->pool, ue_data[u]);
    }
}

static void nr_model_print_ul_access(const nr_model_t *model, int g, int u)
{
    if (!(model->tick > 0 && model->tick % NR_MODEL_CSI_PRINT_PERIOD_SLOTS == 0))
        return;
    if (!model->UEs || !model->UEs[u] || !model->UEs[u]->stack.rlc)
        return;

    nr_rlc_t *uerlc = model->UEs[u]->stack.rlc;
    uint64_t hist[NR_RLC_SDU_DELAY_HIST_BINS];
    memset(hist, 0, sizeof(hist));
    uint64_t n = 0;
    for (int rb = 0; rb < MAX_DRBS_PER_INST; rb++) {
        nr_rlc_entity_t *e = uerlc->drb[rb];
        if (!e)
            continue;
        for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++)
            hist[b] += e->txsdu_first_delay_hist[b];
        n += e->txsdu_first_delay_n;
    }
    if (n == 0)
        return;

    double wsum = 0.0, p50 = 0.0;
    uint64_t slow = 0, cum = 0;
    const uint64_t thr50 = (50 * n + 99) / 100;
    for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++) {
        wsum += (double)hist[b] * ((double)b + 0.5) * NR_RLC_SDU_DELAY_HIST_BIN_US;
        if (b * NR_RLC_SDU_DELAY_HIST_BIN_US >= 5000)
            slow += hist[b];
    }
    for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++) {
        cum += hist[b];
        if (cum >= thr50) {
            p50 = (double)b * NR_RLC_SDU_DELAY_HIST_BIN_US;
            break;
        }
    }
    printf("[UL access] t=%6.1fs gNB%d UE%d n=%llu mean=%7.0f us "
           "P50=%6.0f us >5ms=%5.1f%% bursts_pending=%d\n",
           model->elapsed_time_s, g, u, (unsigned long long)n,
           wsum / (double)n, p50, 100.0 * (double)slow / (double)n,
           (int)(uerlc->drb[0] ? uerlc->drb[0]->burst_pending : 0));
}

/* ----------------------------------------------------------------------------
 * Ф0-пилот: честный CSI-контур и предиктор состояния канала.
 *
 * Что делает для каждой активной пары (gNB, UE) при включённом
 * csi_feedback_mode != 0:
 *   1) считает геометрический SINR (эфемериды) и истинный SINR канала
 *      (со сцинтилляцией) — истина уходит в drop-sim потерь TB как и раньше;
 *   2) формирует «отчёт UE»: 4-битный широкополосный CQI, доставляемый
 *      планировщику с задержкой UL-пути (delay_slots) — возраст отчёта τ;
 *   3) ведёт предиктор (hold / эфемеридный дрейф / + Калман) и подставляет в
 *      channel_bler_dl планировщика BLER на прогнозном SINR с запасом
 *      margin_z*sigma — это и есть «оптимальный консерватизм» при устаревшем
 *      наблюдении (замкнутая формула порога S*(mcs,p*) в отчёте Ф0);
 *   4) копит метрики качества прогноза (RMSE/смещение), факт по MCS, BLER и
 *      полезную SE — печатает раз в секунду сим. времени.
 * -------------------------------------------------------------------------- */
static void nr_model_csi_tick(nr_model_t *model)
{
    if (!model->csi || !model->channel || !model->cfg)
        return;
    nr_model_config_t *cfg = model->cfg;

    for (int g = 0; g < cfg->num_gNBs; g++) {
        gnb_mac_config_t *mcfg = cfg->gNBs[g].mac;
        if (!mcfg)
            continue;

        nr_gnb_t *gNB = model->gNBs[g];
        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ch->is_active || !ntn_mac_link_active(&ch->mac_link))
                continue;
            const nr_channel_model_cfg_t *cm = &cfg->UEs[u].channel_model;
            if (cm->is_static) {
                /* CSI-прогноз для static-канала не нужен, но D_first (UL access)
                 * измеряется на UE-RLC и должен печататься и в static-режиме. */
                nr_model_print_ul_access(model, g, u);
                continue;             /* нужна геометрия для эфемеридного дрейфа */
            }
            const double d_m = ch->mac_link.distance_m;
            if (d_m <= 0.0)
                continue;

            /* Честный контур (планировщик видит отчёт UE с задержкой) либо
             * только измерение/сцинтилляция (канал с добавочными потерями). */
            nr_model_csi_slot_t *cs =
                &((nr_model_csi_slot_t *)model->csi)[g * cfg->num_UEs + u];
            const bool honest  = (mcfg->csi_feedback_mode != 0);
            const bool measure = honest || (cm->extra_loss_mode != 0);
            if (!cs->cfg.enabled && !measure)
                continue;
            cs->cfg.enabled = measure;

            const double sat_ecef_km[3] = {gNB->x_ecef, gNB->y_ecef, gNB->z_ecef};

            /* 1) геометрический SINR -> шаг сцинтилляции -> истинный SINR */
            const double sinr_geo =
                nr_channel_calc_sinr_geo_fast(&ch->sinr_cache, d_m, sat_ecef_km);
            nr_channel_scint_step(&ch->sinr_cache, ch->mac_link.slot_duration_s);
            const double sinr_true =
                nr_channel_calc_sinr_fast(&ch->sinr_cache, d_m, sat_ecef_km);

            /* 2) MCS, назначенные планировщиком (для метрик p_act/SE и для BLER
             *    соответствующего направления: UL-адаптация должна получать
             *    BLER на СВОЁМ MCS, иначе петля UL «разгоняется» и ловит RLF). */
            NR_UE_info_t *nrUE = NULL;
            int mcs = -1, mcs_ul = -1, qm = 0;
            double rate = 0.0;
            if (gNB->stack.mac && model->UEs[u]->stack.mac) {
                nrUE = find_nr_UE(&gNB->stack.mac->UE_info,
                                  model->UEs[u]->stack.mac->crnti);
                if (nrUE) {
                    mcs    = nrUE->UE_sched_ctrl.last_mcs_dl;
                    mcs_ul = nrUE->UE_sched_ctrl.last_mcs_ul;
                    if (mcs >= 0 && mcs < NR_NUM_MCS) {
                        qm   = NR_CHANNEL_MCS_QM(mcs);
                        rate = (double)NR_CHANNEL_MCS_RATE(mcs) / 1024.0;
                    }
                }
            }

            /* 2.5) Обратная связь для корректоров (λ — работа (19); OLLA —
             * конкурент из блока 3): если в этом слоте были передачи TB,
             * разыгрываем их исход по ФАКТИЧЕСКОЙ вероятности ошибки (то, что
             * gNB видит как CRC/ACK). UL-исход применяется сразу (CRC на gNB),
             * DL-исход идёт в очередь и применяется через RTT — «по-ТБ»
             * обратной связи в NTN DL нет. Оба корректора питаются одним и тем
             * же потоком исходов, поэтому сравнение корректно. */
            if ((cs->cfg.lambda_enabled || cs->cfg.olla_enabled) && gNB->stack.mac &&
                model->UEs[u]->stack.mac) {
                NR_UE_info_t *nrUEf = find_nr_UE(&gNB->stack.mac->UE_info,
                                                 model->UEs[u]->stack.mac->crnti);
                if (nrUEf) {
                    const uint64_t ul_r = nrUEf->mac_stats.ul.rounds[0];
                    const uint64_t dl_r = nrUEf->mac_stats.dl.rounds[0];
                    const uint64_t ul_e = nrUEf->mac_stats.ul.errors;
                    const uint64_t dl_e = nrUEf->mac_stats.dl.errors;
                    /* Источник исхода TB (pred_lambda_fb):
                     *   1 = РЕАЛЬНЫЕ наблюдения gNB (по умолчанию):
                     *       UL — CRC на приёмнике (ul.errors растёт в
                     *            handle_nr_ul_harq при crc_status == fail);
                     *       DL — HARQ-обратная связь UE (dl.errors растёт в
                     *            abort_nr_dl_harq; при disable_harq — на первой
                     *            же потере TB, т.к. harq_round_max == 1).
                     *       Наблюдение DL уже пришло с задержкой RTT (UCI идёт
                     *       в MAC вместе с приёмом PUSCH), поэтому повторная
                     *       постановка в очередь по RTT не нужна: delay = 0.
                     *       На один слот может приходиться несколько TB: применяем
                     *       по одному обновлению на TB, ошибки — первыми (для
                     *       суммы λ важен только итог Σerr − N·p*).
                     *   0 = legacy: исход разыгрывается локально по фактической
                     *       вероятности ошибки (только воспроизведение F5). */
                    const int fb_real =
                        (gNB->stack.mac && gNB->stack.mac->mac_config)
                            ? (gNB->stack.mac->mac_config->pred_lambda_fb != 0)
                            : 0;
                    /* Снимки λ за слот: lam_before — ПРИМЕНЯЕМОЕ значение (вход
                     * правила), lamraw_before — «сырой» выход SA. Нужны и для
                     * следящего звена скорости, и для диагностики [CSI lam]. */
                    const double lam_before    = cs->st.lambda_db;
                    const double lamraw_before = cs->st.lambda_raw_db;
                    if (fb_real) {
                        uint64_t n_tx_ul = (ul_r > cs->last_ul_rounds)
                                             ? (ul_r - cs->last_ul_rounds) : 0;
                        uint64_t n_er_ul = (ul_e > cs->last_ul_errors)
                                             ? (ul_e - cs->last_ul_errors) : 0;
                        uint64_t n_tx_dl = (dl_r > cs->last_dl_rounds)
                                             ? (dl_r - cs->last_dl_rounds) : 0;
                        uint64_t n_er_dl = (dl_e > cs->last_dl_errors)
                                             ? (dl_e - cs->last_dl_errors) : 0;
                        if (n_er_ul > n_tx_ul) n_er_ul = n_tx_ul;
                        if (n_er_dl > n_tx_dl) n_er_dl = n_tx_dl;
                        /* Ограничение цены на слот (на практике 0..3 TB) */
                        if (n_tx_ul > 16) n_tx_ul = 16;
                        if (n_tx_dl > 16) n_tx_dl = 16;
                        for (uint64_t i = 0; i < n_tx_ul; i++)
                            ntn_csi_feedback_ul(&cs->st, &cs->cfg, i < n_er_ul);
                        /* --- DL: наблюдение для λ -------------------------------
                         * «По-ТБ» обратной связи в NTN DL нет ((19б)), и
                         * в этом стенде потери DL для gNB невидимы: при
                         * disable_harq измерено 0 инкрементов mac_stats.dl.errors
                         * на 91654 DL-передачи, т.е. наивное per-TB наблюдение
                         * дало бы систематический перекос в сторону успеха
                         * (λ → −λ_max, BLER 0.58 в проверке стенда).
                         * Поэтому: если стенд ВСЁ ЖЕ отдаёт per-TB DL-исходы
                         * (HARQ включён, dl.errors растёт) — используем их; иначе
                         * оцениваем долю потерь по RLC STATUS — NACK-инициированные
                         * (полезные) ретрансмиссии AM-RLC к переданным байтам за
                         * окно NR_MODEL_CSI_DL_OBS_SLOTS, одно взвешенное
                         * обновление λ на окно (вес = число DL-TB). */
                        if (n_er_dl > 0)
                            cs->dl_fb_seen = 1;
                        if (cs->dl_fb_seen) {
                            for (uint64_t i = 0; i < n_tx_dl; i++)
                                ntn_csi_feedback_dl(&cs->st, &cs->cfg,
                                                    i < n_er_dl, model->tick, 0);
                        } else if (nrUEf->rlc_inst) {
                            uint64_t sdu_tx = 0, sdu_lost = 0;
                            for (int rb = 0; rb < MAX_DRBS_PER_INST; rb++) {
                                nr_rlc_entity_t *e = nrUEf->rlc_inst->drb[rb];
                                if (!e)
                                    continue;
                                sdu_tx   += e->stats.txsdu_pkts;
                                sdu_lost += e->stats.txpdu_loss_events;
                            }
                            if (!cs->dl_obs_init) {
                                cs->dl_obs_sdu_tx_prev = sdu_tx;
                                cs->dl_obs_loss_prev   = sdu_lost;
                                cs->dl_obs_init        = 1;
                            }
                            const uint64_t dtx = (sdu_tx >= cs->dl_obs_sdu_tx_prev)
                                                   ? (sdu_tx - cs->dl_obs_sdu_tx_prev) : 0;
                            const uint64_t dls = (sdu_lost >= cs->dl_obs_loss_prev)
                                                   ? (sdu_lost - cs->dl_obs_loss_prev) : 0;
                            cs->dl_obs_sdu_tx_prev = sdu_tx;
                            cs->dl_obs_loss_prev   = sdu_lost;
                            cs->dl_obs_sdu_tx += dtx;
                            cs->dl_obs_loss   += dls;
                            cs->dl_tb_acc     += n_tx_dl;
                            if (model->tick - cs->dl_obs_slot >=
                                NR_MODEL_CSI_DL_OBS_SLOTS) {
                                /* tb_acc может быть 0: при disable_harq
                                 * mac_stats.dl.rounds[0] не растёт. Тогда
                                 * де-унионизацию не делаем (n̂=1) и берём
                                 * наблюдённую долю потерь SDU как оценку. */
                                const int win_applied =
                                    (cs->dl_obs_sdu_tx > 0);
                                if (win_applied) {
                                    /* Наблюдается доля SDU, потребовавших повтора
                                     * (SDU-уровень). Цель λ (p*) — вероятность
                                     * ошибки TB, поэтому «де-унионизируем» оценку:
                                     * SDU теряется, если потерян хотя бы один из
                                     * n̂ = (число DL-TB)/(число SDU) его TB, т.е.
                                     *   frac_SDU = 1 − (1 − p_TB)^n̂
                                     *   ⇒ p_TB = 1 − (1 − frac_SDU)^(1/n̂).
                                     * Оба счётчика — наблюдения gNB (число переданных
                                     * TB и число SDU), истина не используется. */
                                    const double n_tb_per_sdu =
                                        (cs->dl_tb_acc > 0)
                                            ? (double)cs->dl_tb_acc /
                                                  (double)cs->dl_obs_sdu_tx
                                            : 1.0;
                                    double frac = (double)cs->dl_obs_loss /
                                                  (double)cs->dl_obs_sdu_tx;
                                    if (frac < 0.0) frac = 0.0;
                                    if (frac > 1.0) frac = 1.0;
                                    if (n_tb_per_sdu > 1.0 && frac < 1.0)
                                        frac = 1.0 - pow(1.0 - frac, 1.0 / n_tb_per_sdu);
                                    /* диагностика окна для [CSI pilot] */
                                    cs->st.win_sdu      = cs->dl_obs_sdu_tx;
                                    cs->st.win_loss     = cs->dl_obs_loss;
                                    cs->st.win_tb       = cs->dl_tb_acc;
                                    cs->st.win_frac_raw = (double)cs->dl_obs_loss /
                                                          (double)cs->dl_obs_sdu_tx;
                                    cs->st.win_frac_use = frac;
                                    ntn_csi_feedback_dl_frac(&cs->st, &cs->cfg,
                                                             frac,
                                                             (double)cs->dl_tb_acc *
                                                                 cs->cfg.lambda_dl_weight);
                                }
                                cs->dl_obs_slot   = model->tick;
                                cs->dl_obs_sdu_tx = 0;
                                cs->dl_obs_loss   = 0;
                                cs->dl_tb_acc     = 0;
                                if (!win_applied)
                                    cs->st.n_dl_obs_dead++;
                            }
                        }
                        cs->dbg_n_fb  += n_tx_ul;
                        cs->dbg_n_err += n_er_ul;
                        cs->last_ul_errors = ul_e;
                        cs->last_dl_errors = dl_e;
                        cs->last_ul_rounds = ul_r;
                        cs->last_dl_rounds = dl_r;
                    } else {
                    /* Фактическая вероятность ошибки TB: та же кривая, что даёт
                     * реальные потери (со сдвигом bler_curve_offset_db), на MCS
                     * соответствующего направления. Для UL берём last_mcs_ul —
                     * иначе петля UL получает «чужой» BLER (см. Ф0, артефакт 1). */
                    const double off_db =
                        (gNB->stack.mac && gNB->stack.mac->mac_config)
                            ? gNB->stack.mac->mac_config->bler_curve_offset_db : 0.0;
                    const double p_ul = (mcs_ul >= 0)
                        ? nr_channel_bler_fast_mcs(sinr_true + off_db, mcs_ul, true) : 0.0;
                    const double p_dl = (mcs >= 0)
                        ? nr_channel_bler_fast_mcs(sinr_true + off_db, mcs, true) : 0.0;
                    if (ul_r > cs->last_ul_rounds) {
                        const bool e = ntn_csi_draw_outcome(&cs->st, p_ul);
                        ntn_csi_feedback_ul(&cs->st, &cs->cfg, e);
                        cs->dbg_n_fb++;
                        cs->dbg_n_err += e ? 1 : 0;
                    }
                    if (dl_r > cs->last_dl_rounds) {
                        const bool e = ntn_csi_draw_outcome(&cs->st, p_dl);
                        ntn_csi_feedback_dl(&cs->st, &cs->cfg, e, model->tick,
                                            (uint64_t)ch->mac_link.delay_slots);
                        cs->dbg_n_fb++;
                        cs->dbg_n_err += e ? 1 : 0;
                    }
                    cs->last_ul_rounds = ul_r;
                    cs->last_dl_rounds = dl_r;
                    }
                    /* --- OLLA по счетам RLC STATUS ----------------------------
                     * gNB видит доставленные и повторно переданные PDU из
                     * STATUS, а не подтверждение каждого MAC-блока. За окно
                     * наблюдения считаются n_ok и n_err и подаются в OLLA. */
                    if (mcfg != NULL && mcfg->pred_olla_fb && gNB->stack.mac &&
                        model->UEs[u] != NULL && model->UEs[u]->stack.mac) {
                        NR_UE_info_t *oue = find_nr_UE(&gNB->stack.mac->UE_info,
                                                       model->UEs[u]->stack.mac->crnti);
                        if (oue && oue->rlc_inst) {
                            uint64_t tx = 0, rt = 0;
                            for (int rb = 0; rb < MAX_DRBS_PER_INST; rb++) {
                                nr_rlc_entity_t *e = oue->rlc_inst->drb[rb];
                                if (!e) continue;
                                tx += e->stats.txpdu_pkts;
                                rt += e->stats.txpdu_useful_retx_pkts;
                            }
                            if (!cs->st.olla_obs_init) {
                                cs->st.olla_prev_tx = tx;
                                cs->st.olla_prev_retx = rt;
                                cs->st.olla_obs_slot = model->tick;
                                cs->st.olla_obs_init = true;
                            }
                            if (model->tick - cs->st.olla_obs_slot >=
                                NR_MODEL_CSI_DL_OBS_SLOTS) {
                                const uint64_t dtx = (tx >= cs->st.olla_prev_tx)
                                                         ? tx - cs->st.olla_prev_tx : 0;
                                const uint64_t drt = (rt >= cs->st.olla_prev_retx)
                                                         ? rt - cs->st.olla_prev_retx : 0;
                                if (dtx > 0) {
                                    int n_err = (int)((drt > dtx) ? dtx : drt);
                                    int n_ok = (int)(dtx - (uint64_t)n_err);
                                    ntn_csi_olla_counts(&cs->st, &cs->cfg,
                                                        n_ok, n_err);
                                }
                                cs->st.olla_prev_tx = tx;
                                cs->st.olla_prev_retx = rt;
                                cs->st.olla_obs_slot = model->tick;
                            }
                        }
                    }

                    /* --- Скоростное ограничение ПРИМЕНЯЕМОГО λ ------------------
                     * λ подтягивается к «сырому» SA-выходу (lambda_raw_db) не
                     * быстрее pred_lambda_rate_max_db_per_s дБ/с; rate = 0 (по
                     * умолчанию) — ограничение выключено, λ = λ_raw (чистый SA).
                     * Прежний вариант (кламп самого λ на каждом слоте) ЗНАК
                     * дрейфа не сохранял: большие шаги «ошибка» обрезались до
                     * rate·Δt, а малые «успех» (|Δ| ≤ rate·Δt) проходили целиком
                     * — измерено d_raw=+0.30 дБ/с при d_lim=−0.01 дБ/с, т.е. λ
                     * уходила к −λ_max при доле ошибок 14–20 % на обоих каналах.
                     * Вызывается для ОБОИХ источников исхода (fb=1 и fb=0). */
                    ntn_csi_lambda_slew(&cs->st, &cs->cfg,
                                        (double)(model->tick - cs->lam_rate_slot) *
                                            cs->cfg.slot_duration_s);
                    /* Симметрично — лимитер применяемого смещения OLLA. */
                    ntn_csi_olla_slew(&cs->st, &cs->cfg,
                                      (double)(model->tick - cs->lam_rate_slot) *
                                          cs->cfg.slot_duration_s);
                    cs->lam_rate_slot = model->tick;
                    /* [CSI lam] (раз в NR_MODEL_CSI_PRINT_PERIOD_SLOTS): куда
                     * «тянут» обновления λ на самом деле. d_raw — дрейф сырого
                     * SA за окно, d_lim — дрейф применённого λ (со скоростным
                     * ограничением), n_fb/n_err — поданные исходы за окно,
                     * ul_rate = n_err/n_fb (для fb=1 это UL-CRC + окна DL),
                     * fb_drop — кумулятивно потерянные DL-исходы (кольцо
                     * отложенной обратной связи перезаписано: τ_fb больше
                     * NTN_CSI_FB_RING — λ обновлялась по части наблюдений). */
                    cs->dbg_raw_sum += cs->st.lambda_raw_db - lamraw_before;
                    cs->dbg_cl_sum  += cs->st.lambda_db - lam_before;
                    if (model->tick - cs->dbg_slot >=
                        NR_MODEL_CSI_PRINT_PERIOD_SLOTS) {
                        const double win_s = (double)NR_MODEL_CSI_PRINT_PERIOD_SLOTS *
                                             cs->cfg.slot_duration_s;
                        printf("[CSI lam] t=%6.1fs gNB%d UE%d d_raw=%+7.3f dB/s "
                               "d_lim=%+7.3f dB/s lam=%+6.2f lamraw=%+6.2f "
                               "n_fb=%llu n_err=%llu rate=%.3f fb_drop=%llu "
                               "olla=%+6.2f n_olla=%llu/%llu off=%+6.2f\n",
                               model->elapsed_time_s, g, u,
                               win_s > 0.0 ? cs->dbg_raw_sum / win_s : 0.0,
                               win_s > 0.0 ? cs->dbg_cl_sum / win_s : 0.0,
                               cs->st.lambda_db, cs->st.lambda_raw_db,
                               (unsigned long long)cs->dbg_n_fb,
                               (unsigned long long)cs->dbg_n_err,
                               cs->dbg_n_fb ? (double)cs->dbg_n_err /
                                                  (double)cs->dbg_n_fb : 0.0,
                               (unsigned long long)cs->st.dlfb_dropped,
                               cs->st.olla_db,
                               (unsigned long long)cs->st.n_olla_up,
                               (unsigned long long)cs->st.n_olla_dn,
                               ntn_csi_offset_db(&cs->st, &cs->cfg));
                        cs->dbg_slot    = model->tick;
                        cs->dbg_raw_sum = 0.0;
                        cs->dbg_cl_sum  = 0.0;
                        cs->dbg_n_fb    = 0;
                        cs->dbg_n_err   = 0;
                    }
                }
            }

            /* 3) пилот: отчёт UE (задержка + квантование) и прогноз.
             * Возраст наблюдения τ масштабируется ключом csi_delay_scale
             * 1.0 — штатный RTT пролёта, 2/4 — проверка
             * на «далёкой» орбите (MEO-подобная задержка) без смены эфемерид,
             * 0.5 — сокращённый возраст («что если отчёт свежее»). Масштаб
             * ДРОБНЫЙ: произведение округляется до слота, минимум 1 слот. */
            const double tau_scale =
                (gNB->stack.mac && gNB->stack.mac->mac_config &&
                 gNB->stack.mac->mac_config->csi_delay_scale > 0.0)
                    ? gNB->stack.mac->mac_config->csi_delay_scale : 1.0;
            int csi_tau_slots = (int)((double)ch->mac_link.delay_slots * tau_scale + 0.5);
            if (csi_tau_slots < 1)
                csi_tau_slots = 1;
            cs->st.trace_ch_state = nr_channel_markov_state(&ch->sinr_cache);
            /* I8: честный CQI видит межлучевую помеху. Истина для отчёта —
             * SDM-SINR с помехами (то же, по чему считается BLER), иначе чистый
             * линк-бюджет. sinr_geo/сцинтилляция/след канала остаются прежними. */
            double sinr_rep = sinr_true;
            double interf_grant_db = 0.0;   /* помеха на гранте (вычитается в правиле) */
            double interf_meas_db  = 0.0;   /* помеха измерения (добавляется, чтобы очистить отчёт) */
            if (mcfg && mcfg->sdm.csi_with_interf) {
                nr_model_sdm_t *sdm8 = nr_model_sdm_state(model, g);
                if (sdm8 && sdm8->ready && u < NR_MODEL_SDM_MAX_UE && sdm8->active[u]) {
                    sinr_rep = sdm8->res_dl[u].sinr_db;
                    const double in_lin = pow(10.0, sdm8->res_dl[u].inter_db / 10.0);
                    interf_grant_db = 10.0 * log10(1.0 + in_lin);
                    interf_meas_db  = interf_grant_db;
                    /* SFR: краевой UE обслуживается в защищённой зоне, где на
                     * гранте межлучевой помехи нет. Отчёт (широкополосный) помеху
                     * измерения всё ещё видит, поэтому чистим отчёт помехой
                     * измерения, но помеху гранта в правиле не вычитаем. */
                    if (mcfg->sdm.sfr_enabled && sdm8->res_dl[u].edge)
                        interf_grant_db = 0.0;
                }
            }
            /* I7: CSI следит за чистым каналом (отчёт = SINR + помеха измерения),
             * а правило MCS вычитает помеху гранта (interfer_db_grant).
             * Режим 2 (oracle) — отдельно ниже: MCS по истинному SINR гранта. */
            if (mcfg && mcfg->sdm.interf_correct == 1) {
                cs->st.interfer_db_grant = interf_grant_db;
                sinr_rep += interf_meas_db;
            } else {
                cs->st.interfer_db_grant = 0.0;
            }
            ntn_csi_tick(&cs->st, &cs->cfg, model->tick, 1, sinr_geo, sinr_rep,
                         csi_tau_slots, mcs, qm, rate);

            /* 4) решение планировщика: BLER на прогнозном SINR (с запасом).
             * До первого доставленного отчёта оставляем прежний источник.
             * При csi_feedback_mode == perfect значение не подменяем: это
             * «оракул» (мгновенное знание канала) — верхняя граница. */
            if (nrUE && honest && cs->st.have_report) {
                if (cs->cfg.mcs_rule >= 1) {
                    /* Правила по прогнозу:
                     *   1 = R2  (запас z·σ̂): MCS = max{mcs : S*(mcs,p*) ≤ Ŝ − zσ̂};
                     *   2 = R2′ (риск):       MCS = max{mcs : E[BLER(mcs)] ≤ p*},
                     *       E[·] — усреднение по ошибке прогноза (квадратура
                     *       Гаусса–Эрмита). Калибровка на p* без подбора z.
                     *   3 = R2′ табличный 2D (MCS*(μ,σ), без exp на решении);
                     *   4 = R2′ бортовой по δ_m(σ,p*): S*(m,p*) ≤ μ̂ − δ_m(σ̂),
                     *       ноль exp, только сравнения (см. ntn_csi_lut_rule_mcs).
                     * Реализуется «мягко»: потолки dl/ul_max_mcs + channel_bler
                     * на прогнозе при выбранном MCS — внутренняя петля BLER
                     * остаётся в целевой полосе и не дрейфует. */
                    const int mcs_cap = (mcfg->dl_max_mcs > 0) ? mcfg->dl_max_mcs
                                                               : (NR_NUM_MCS - 1);
                    int mcs_pred = -1;
                    double bler_for_sched = 0.0;
                    if (cs->cfg.mcs_rule >= 2) {
                        /* 2 = R2′ (точная квадратура), 3 = R2′ табличный 2D,
                         * 4 = R2′ по таблице поправок δ_m(σ): у 3/4 в рантайме
                         * нет трансцендентных функций — сравнение бюджетов на
                         * одном стенде при одинаковом входе (μ̂, σ̂). */
                        double mu = 0.0, sigma = 0.0, e_bler = 0.0;
                        if (cs->cfg.mcs_rule == 4) {
                            mcs_pred = ntn_csi_lut_rule_mcs(&cs->st, &cs->cfg,
                                                            csi_tau_slots, mcs_cap,
                                                            cs->cfg.bler_target,
                                                            &mu, &sigma, &e_bler);
                        } else if (cs->cfg.mcs_rule == 3) {
                            mcs_pred = ntn_csi_risk_mcs_table(&cs->st, &cs->cfg,
                                                              csi_tau_slots, mcs_cap,
                                                              cs->cfg.bler_target,
                                                              &mu, &sigma, &e_bler);
                        } else if (cs->cfg.mcs_rule == 5) {
                            mcs_pred = ntn_csi_goodput_mcs(&cs->st, &cs->cfg,
                                                           csi_tau_slots, mcs_cap,
                                                           cs->cfg.bler_target,
                                                           &mu, &sigma, &e_bler);
                        } else {
                            mcs_pred = ntn_csi_risk_mcs(&cs->st, &cs->cfg,
                                                        csi_tau_slots, mcs_cap,
                                                        cs->cfg.bler_target,
                                                        &mu, &sigma, &e_bler);
                        }
                        bler_for_sched = e_bler;
                    } else {
                        double s_pred = 0.0, sigma = 0.0;
                        mcs_pred = ntn_csi_predictive_mcs(&cs->st, &cs->cfg,
                                                          csi_tau_slots,
                                                          mcs_cap, &s_pred, &sigma);
                        if (mcs_pred >= 0)
                            bler_for_sched =
                                nr_channel_bler_fast_mcs(s_pred, mcs_pred, true);
                    }
                    if (mcs_pred >= 0) {
                        /* Двойное управление: (а) прямое значение MCS (обход
                         * legacy-петли, ключ mcs_override_*) и (б) «пришивание»
                         * channel_bler внутрь полосы как страховка. */
                        double bler_pin = bler_for_sched;
                        if (bler_pin < 0.025) bler_pin = 0.025;
                        if (bler_pin > 0.075) bler_pin = 0.075;
                        nrUE->UE_sched_ctrl.dl_max_mcs = mcs_pred;
                        nrUE->UE_sched_ctrl.ul_max_mcs = mcs_pred;
                        nrUE->UE_sched_ctrl.mcs_override_dl = (int8_t)mcs_pred;
                        nrUE->UE_sched_ctrl.mcs_override_ul = (int8_t)mcs_pred;
                        nrUE->UE_sched_ctrl.channel_bler_dl = bler_pin;
                        nrUE->UE_sched_ctrl.channel_bler_ul = bler_pin;
                    }
                } else {
                    double sigma = 0.0;
                    double sinr_used =
                        ntn_csi_sinr_for_mcs(&cs->st, &cs->cfg,
                                             ch->mac_link.delay_slots, &sigma);
                    /* Бейзлайн «фиксированный отступ» (pred_const_backoff_db):
                     * сдвигаем прогноз вниз перед расчётом channel_bler. Ветка
                     * band — единственное место применения: в ветках правил
                     * (mcs_rule >= 1) консерватизм задаёт само правило. */
                    if (mcfg->pred_const_backoff_db > 0.0)
                        sinr_used -= mcfg->pred_const_backoff_db;
                    const int mcs_for_bler  = (mcs >= 0) ? mcs : 0;
                    const int mcs_ul_bler   = (mcs_ul >= 0) ? mcs_ul : 0;
                    nrUE->UE_sched_ctrl.channel_bler_dl =
                        nr_channel_bler_fast_mcs(sinr_used, mcs_for_bler, true);
                    nrUE->UE_sched_ctrl.channel_bler_ul =
                        nr_channel_bler_fast_mcs(sinr_used, mcs_ul_bler, true);
                }
            } else if (nrUE && honest && cs->cfg.mcs_rule >= 1) {
                /* Прогноза пока нет (нет отчёта / UE в RA) — возвращаем
                 * штатные границы MCS и снимаем прямое управление, чтобы не
                 * оставить «залипшее» значение. */
                nrUE->UE_sched_ctrl.dl_max_mcs = mcfg->dl_max_mcs;
                nrUE->UE_sched_ctrl.ul_max_mcs = mcfg->ul_max_mcs;
                nrUE->UE_sched_ctrl.mcs_override_dl = -1;
                nrUE->UE_sched_ctrl.mcs_override_ul = -1;
            }

            /* I7-oracle (interf_correct == 2): MCS по ИСТИННОМУ SINR гранта
             * (без задержки/квантования/прогноза) — верхняя граница любой
             * коррекции. Используется для отделения SINR-лимита от MCS-лимита. */
            if (mcfg && mcfg->sdm.interf_correct == 2 && nrUE) {
                nr_model_sdm_t *sdmO = nr_model_sdm_state(model, g);
                double s_true = sinr_true;
                if (sdmO && sdmO->ready && u < NR_MODEL_SDM_MAX_UE && sdmO->active[u])
                    s_true = sdmO->res_dl[u].edge ? sdmO->res_dl[u].sinr_clean_db
                                                  : sdmO->res_dl[u].sinr_db;
                const int mcs_cap = (mcfg->dl_max_mcs > 0) ? mcfg->dl_max_mcs
                                                           : (NR_NUM_MCS - 1);
                int mcs_oracle = -1;
                for (int mm = mcs_cap; mm >= 0; mm--) {
                    if (nr_channel_bler_fast_mcs(s_true, mm, true) <= cs->cfg.bler_target) {
                        mcs_oracle = mm;
                        break;
                    }
                }
                if (mcs_oracle >= 0) {
                    nrUE->UE_sched_ctrl.dl_max_mcs = mcs_oracle;
                    nrUE->UE_sched_ctrl.ul_max_mcs = mcs_oracle;
                    nrUE->UE_sched_ctrl.mcs_override_dl = (int8_t)mcs_oracle;
                    nrUE->UE_sched_ctrl.mcs_override_ul = (int8_t)mcs_oracle;
                    nrUE->UE_sched_ctrl.channel_bler_dl = (float)cs->cfg.bler_target;
                    nrUE->UE_sched_ctrl.channel_bler_ul = (float)cs->cfg.bler_target;
                }
            }

            /* 5) UL: учёт in-flight, предсказание бэклога и метрики
             *    «полезное/выданное» (grant waste) — самая свободная по prior
             *    art часть. Правило: B̂ = B_bsr + λ̂·τ − X(t), где X(t) —
             *    выданное, но не принятое (sched_ul_bytes). Планировщику B̂
             *    отдаётся через estimated_ul_buffer := B̂ + X, т.к.
             *    ul_effective_backlog() = estimated_ul_buffer − sched_ul_bytes. */
            if (nrUE) {
                const int64_t sched_b = (int64_t)nrUE->UE_sched_ctrl.sched_ul_bytes;
                if (cs->ul_prev_sched_b != 0 || sched_b == 0) {
                    const int64_t d = sched_b - cs->ul_prev_sched_b;
                    if (d > 0) {
                        cs->ul_granted_b   += (double)d;
                        cs->ul_granted_win += (uint64_t)d;
                    } else if (d < 0) {
                        cs->ul_delivered_b   += (double)(-d);
                        cs->ul_delivered_win += (uint64_t)(-d);
                    }
                }
                cs->ul_prev_sched_b = sched_b;

                const double est = (double)nrUE->UE_sched_ctrl.estimated_ul_buffer;

                /* λ̂ (байт/слот) по ФАКТИЧЕСКОМУ полезному потоку с «затравкой»
                 * по выданному: оценка по скачкам BSR смещена (лог-квантование
                 * BSR + уменьшение при приёме) и давала пере-грант; оценка
                 * только по полезному потоку без bootstrap давала «замкнутый
                 * круг» (нет грантов → нет потока → λ̂=0 → нет грантов).
                 * Поэтому λ̂_boot = max(полезный, 0.5·выданный). */
                {
                    const uint64_t u_now_slot = nrUE->UE_sched_ctrl.ul_useful_bytes;
                    const uint64_t g_now_slot = nrUE->UE_sched_ctrl.ul_granted_bytes;
                    /* Защита от сброса счётчиков при переподключении: разность
                     * считаем только по возрастанию, иначе — ресинхронизация. */
                    const uint64_t du_slot = (u_now_slot >= cs->ul_prev_useful_slot)
                                           ? (u_now_slot - cs->ul_prev_useful_slot) : 0;
                    const uint64_t dg_slot = (g_now_slot >= cs->ul_prev_granted_slot)
                                           ? (g_now_slot - cs->ul_prev_granted_slot) : 0;
                    cs->ul_prev_useful_slot = u_now_slot;
                    cs->ul_prev_granted_slot = g_now_slot;
                    const double alpha = 1.0 / (8000.0 * ch->mac_link.slot_duration_s / 0.125e-3);
                    cs->lam_slot_ewma = (1.0 - alpha) * cs->lam_slot_ewma + alpha * (double)du_slot;
                    cs->lam_grant_ewma = (1.0 - alpha) * cs->lam_grant_ewma + alpha * (double)dg_slot;
                    double lam_boot = cs->lam_slot_ewma;
                    if (0.5 * cs->lam_grant_ewma > lam_boot)
                        lam_boot = 0.5 * cs->lam_grant_ewma;
                    if (lam_boot > 5000.0)
                        lam_boot = 5000.0;
                    cs->lam_boot_slot = lam_boot;

                    /* Снимок BSR + ОДНОРАЗОВЫЙ прогноз: поправка применяется в
                     * момент прихода нового отчёта, а не каждый слот. Перезапись
                     * оценки буфера каждый слот уничтожала собственную
                     * бухгалтерию стека (учёт уже принятых данных) и давала
                     * пере-грант (waste 57-77% при неизменном полезном потоке —
                     * проверено на стенде). */
                    if (est > cs->ul_prev_est_b + 64.0) {
                        cs->bsr_last_b = est;
                        cs->ul_last_bsr_slot = model->tick;
                        if (mcfg->ul_pred_enable && cs->lam_boot_slot > 0.0 &&
                            nrUE->UE_sched_ctrl.sched_ul_bytes > 0) {
                            const double tau = (double)((ch->mac_link.delay_slots > 0)
                                                        ? ch->mac_link.delay_slots : 0);
                            double add = cs->lam_boot_slot * tau;
                            if (add > 0.0 && add < 4.0e6)
                                nrUE->UE_sched_ctrl.estimated_ul_buffer += (int)add;
                        }
                    }
                    cs->ul_prev_est_b = est;
                }
                cs->sum_inflight_b += (double)nrUE->UE_sched_ctrl.sched_ul_bytes;
                cs->sum_bhat_b += (double)nrUE->UE_sched_ctrl.bsr_bhat_bytes;
                cs->sum_annot += 1.0;

                /* Оконные метрики для аналитической модели (марковская цепь по
                 * MCS): оценка SINR (mu, sigma) на момент решения, фактический
                 * BLER при назначенном MCS и гистограмма состояний MCS. */
                {
                    const int h_w = (ch->mac_link.delay_slots > 0)
                                  ? ch->mac_link.delay_slots : 0;
                    double mu_w = cs->st.x_db;
                    if (cs->cfg.pred_mode >= NTN_PRED_EPH)
                        mu_w += cs->st.drift_db_per_slot * (double)h_w;
                    double var_w = cs->st.p_db2 + cs->cfg.q_db2_per_slot * (double)h_w;
                    if (var_w < 0.0)
                        var_w = 0.0;
                    if (cs->st.have_report) {
                        cs->w_mu    += mu_w;
                        cs->w_sig   += sqrt(var_w);
                        cs->w_sq_mu += mu_w * mu_w;
                        cs->w_n     += 1.0;
                    }
                    if (mcs >= 0 && mcs < NR_NUM_MCS) {
                        cs->w_mcs   += (double)mcs;
                        cs->w_hist[mcs]++;
                        /* p_act — ФАКТИЧЕСКИЙ BLER: та же кривая, что даёт
                         * реальные потери, т.е. со сдвигом bler_curve_offset_db
                         * (при нулевом сдвиге — прежнее поведение). */
                        cs->w_pact  += nr_channel_bler_fast_mcs(
                            sinr_true + (gNB->stack.mac && gNB->stack.mac->mac_config
                                             ? gNB->stack.mac->mac_config->bler_curve_offset_db
                                             : 0.0),
                            mcs, true);
                    }
                }
            }

            if (model->tick > 0 && model->tick % NR_MODEL_CSI_WIN_SLOTS == 0 &&
                cs->w_n > 0.0) {
                printf("[CSI win] t=%6.1fs gNB%d UE%d mu=%6.2f sig=%5.2f "
                       "mcs=%5.2f pact=%.4f hist=",
                       model->elapsed_time_s, g, u,
                       cs->w_mu / cs->w_n, cs->w_sig / cs->w_n,
                       cs->w_mcs / cs->w_n, cs->w_pact / cs->w_n);
                for (int m = 0; m < NR_NUM_MCS; m++)
                    if (cs->w_hist[m])
                        printf("%d:%llu,", m, (unsigned long long)cs->w_hist[m]);
                printf("\n");
                cs->w_mu = cs->w_sig = cs->w_mcs = cs->w_pact = cs->w_sq_mu = 0.0;
                cs->w_n = 0.0;
                memset(cs->w_hist, 0, sizeof(cs->w_hist));
            }

            if (model->tick > 0 &&
                model->tick % NR_MODEL_CSI_PRINT_PERIOD_SLOTS == 0) {
                ntn_csi_print(&cs->st, &cs->cfg, g, u, model->elapsed_time_s);
                /* Диагностика согласования с планировщиком: что реально видит
                 * MAC-адаптация MCS (channel_bler_dl) и как быстро двигает MCS.
                 * rounds[0] — число DL-передач (delta за 1 c показывает
                 * активность расписания: адаптация при delta <= 3/10 мс
                 * считает статистику ненадёжной и СНИЖАЕТ MCS). */
                /* SR-конвейер: SR поднят в MAC UE -> отдан в PHY -> принят gNB ->
                 * обслужен грантом. Нужен, чтобы интерпретировать метрику
                 * SR->grant планировщика (пустая она или нет) и измерить
                 * «рукопожатие» SR->BSR->грант при пакетном UL. */
                if (nrUE && model->UEs[u] && model->UEs[u]->stack.mac && gNB->stack.mac) {
                    nr_mac_ue_t *ue_mac = model->UEs[u]->stack.mac;
                    uint64_t sr_trig = 0, sr_tx = 0;
                    for (int s = 0; s < NR_MAX_SR_ID; s++) {
                        sr_trig += ue_mac->scheduling_info.sr_info[s].sr_triggered;
                        sr_tx   += ue_mac->scheduling_info.sr_info[s].sr_tx_occasions;
                    }
                    const __typeof__(gNB->stack.mac->counters.ue_stats[0]) *uc =
                        &gNB->stack.mac->counters.ue_stats[nrUE->uid];
                    /* gnb_rx — ПРИНЯТЫЕ gNB реакции SR (UE повторяет SR до
                     * гранта, поэтому их больше, чем рукопожатий), sr2grant —
                     * число SR, закрытых грантом (по ним и среднее). */
                    printf("[SR pipe] t=%6.1fs gNB%d UE%d rnti=%04x trig=%llu tx=%llu "
                           "gnb_rx=%llu sr2grant=%llu mean_us=%.1f max_us=%llu\n",
                           model->elapsed_time_s, g, u, nrUE->rnti,
                           (unsigned long long)sr_trig, (unsigned long long)sr_tx,
                           (unsigned long long)uc->nof_sr_received,
                           (unsigned long long)uc->nof_sr_served,
                           uc->nof_sr_served
                               ? (double)uc->total_sr_to_grant_delay_us / (double)uc->nof_sr_served
                               : 0.0,
                           (unsigned long long)uc->sr_to_grant_delay_max_us);
                }
                /* Задержка доступа UL (D_first): замеряется на СТОРОНЕ UE — в
                 * его RLC-сущностях (первый SDU всплеска -> первый UL-грант,
                 * см. nr_rlc_entity_am.c и nr_rlc_api.c). Печатаем здесь, из
                 * модели: у неё есть доступ и к UE-стеку, и к gNB. */
                if (model->UEs[u] && model->UEs[u]->stack.rlc) {
                    nr_rlc_t *uerlc = model->UEs[u]->stack.rlc;
                    uint64_t hist[NR_RLC_SDU_DELAY_HIST_BINS];
                    memset(hist, 0, sizeof(hist));
                    uint64_t n = 0;
                    for (int rb = 0; rb < MAX_DRBS_PER_INST; rb++) {
                        nr_rlc_entity_t *e = uerlc->drb[rb];
                        if (!e)
                            continue;
                        for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++)
                            hist[b] += e->txsdu_first_delay_hist[b];
                        n += e->txsdu_first_delay_n;
                    }
                    if (n) {
                        double wsum = 0.0, p50 = 0.0;
                        uint64_t slow = 0, cum = 0;
                        const uint64_t thr50 = (50 * n + 99) / 100;
                        for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++) {
                            wsum += (double)hist[b] * ((double)b + 0.5)
                                    * NR_RLC_SDU_DELAY_HIST_BIN_US;
                            if (b * NR_RLC_SDU_DELAY_HIST_BIN_US >= 5000)
                                slow += hist[b];
                        }
                        for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++) {
                            cum += hist[b];
                            if (cum >= thr50) {
                                p50 = (double)b * NR_RLC_SDU_DELAY_HIST_BIN_US;
                                break;
                            }
                        }
                        printf("[UL access] t=%6.1fs gNB%d UE%d n=%llu mean=%7.0f us "
                               "P50=%6.0f us >5ms=%5.1f%% bursts_pending=%d\n",
                               model->elapsed_time_s, g, u, (unsigned long long)n,
                               wsum / (double)n, p50,
                               100.0 * (double)slow / (double)n,
                               (int)(uerlc->drb[0] ? uerlc->drb[0]->burst_pending : 0));
                    }
                }

                if (nrUE) {
                    const uint64_t r0 = nrUE->mac_stats.dl.rounds[0];
                    printf("[CSI sched] t=%6.1fs gNB%d UE%d chBLER=%.4f "
                           "MCS(last/loop)=%d/%d rounds0_delta1s=%llu\n",
                           model->elapsed_time_s, g, u,
                           nrUE->UE_sched_ctrl.channel_bler_dl,
                           (int)nrUE->UE_sched_ctrl.last_mcs_dl,
                           (int)nrUE->UE_sched_ctrl.dl_bler_stats.mcs,
                           (unsigned long long)(r0 - cs->last_rounds0));
                    cs->last_rounds0 = r0;

                    /* TEMP-DIAG (D1): где теряется STATUS. UE-сторона — что UE
                     * отправил (status_tx) и принял DL (rxpdu); gNB-сторона — что
                     * получил (status_rx) и сколько DL-повторов. Удалить после
                     * диагноза. */
                    {
                        nr_rlc_entity_t *ued = (model->UEs[u] && model->UEs[u]->stack.rlc)
                                                   ? model->UEs[u]->stack.rlc->drb[0]
                                                   : NULL;
                        nr_rlc_entity_t *gnd = (nrUE && nrUE->rlc_inst) ? nrUE->rlc_inst->drb[0] : NULL;
                        printf("[STATUS-DIAG] t=%6.1fs UE%d ue_rxpdu=%u ue_status_tx=%u ue_rxnext=%d ue_highest=%d "
                               "gnb_txpdu=%u gnb_retx=%u gnb_status_rx=%u gnb_txnext=%d gnb_txnextack=%d gnb_seg=%u false=%u useful=%u\n",
                               model->elapsed_time_s, u,
                               ued ? ued->stats.rxpdu_pkts : 0,
                               ued ? ued->stats.txpdu_status_pkts : 0,
                               ued ? ((nr_rlc_entity_am_t *)ued)->rx_next : -1,
                               ued ? ((nr_rlc_entity_am_t *)ued)->rx_highest_status : -1,
                               gnd ? gnd->stats.txpdu_pkts : 0,
                               gnd ? gnd->stats.txpdu_retx_pkts : 0,
                               gnd ? gnd->stats.rxpdu_status_pkts : 0,
                               gnd ? ((nr_rlc_entity_am_t *)gnd)->tx_next : -1,
                               gnd ? ((nr_rlc_entity_am_t *)gnd)->tx_next_ack : -1,
                               gnd ? gnd->stats.txpdu_segmented : 0,
                               gnd ? gnd->stats.txpdu_false_retx_pkts : 0,
                               gnd ? gnd->stats.txpdu_useful_retx_pkts : 0);
                    }

                    /* UL-KPI: полезное/выданное (grant waste) по ЧЕСТНЫМ счётчикам
                     * MAC (ul_granted_bytes/ul_useful_bytes), in-flight, оценка
                     * прихода λ̂ и предсказанный бэклог B̂. */
                    const double win_s = (double)NR_MODEL_CSI_PRINT_PERIOD_SLOTS
                                       * ch->mac_link.slot_duration_s;
                    const uint64_t g_now = nrUE->UE_sched_ctrl.ul_granted_bytes;
                    const uint64_t u_now = nrUE->UE_sched_ctrl.ul_useful_bytes;
                    const uint64_t dg = (g_now >= cs->ul_prev_granted)
                                      ? (g_now - cs->ul_prev_granted) : 0;
                    const uint64_t du = (u_now >= cs->ul_prev_useful)
                                      ? (u_now - cs->ul_prev_useful) : 0;
                    cs->ul_prev_granted = g_now;
                    cs->ul_prev_useful = u_now;
                    const double util = dg > 0 ? (double)du / (double)dg : 0.0;
                    const double bsr_age =
                        nrUE ? (double)nrUE->UE_sched_ctrl.bsr_age_slots : 0.0;
                    const double bsr_bhat =
                        nrUE ? nrUE->UE_sched_ctrl.bsr_bhat_bytes / 1024.0 : 0.0;
                    const double bsr_rate =
                        nrUE ? nrUE->UE_sched_ctrl.bsr_rate_ewma * 8000.0 / 1024.0 : 0.0;
                    const double ul_rate =
                        nrUE ? nrUE->UE_sched_ctrl.ul_rate_ewma * 8000.0 / 1024.0 : 0.0;
                    const double pred_served =
                        nrUE ? nrUE->UE_sched_ctrl.ul_pred_served_bytes / 1024.0 : 0.0;
                    const double pred_h =
                        nrUE ? nrUE->UE_sched_ctrl.ul_pred_h_slots : 0.0;
                    const double pred_b =
                        nrUE ? nrUE->UE_sched_ctrl.ul_pred_bhat_bytes / 1024.0 : 0.0;
                    const char *pred_mode = (mcfg && mcfg->ul_pred_grant_mode)
                                                ? "daag"
                                                : ((mcfg && mcfg->ul_pred_enable)
                                                       ? "legacy"
                                                       : "off");
                    printf("[CSI ul] t=%6.1fs gNB%d UE%d granted=%7.1f kB/s "
                           "useful=%7.1f kB/s waste=%5.1f%% inflight=%6.1f kB "
                           "lam=%6.1f kB/s B_hat=%6.1f kB "
                           "bsr_age=%5.1fsl bsr_bhat=%6.1f kB bsr_rate=%6.1f kB/s ul_rate=%6.1f kB/s "
                           "pred_served=%6.1f kB pred_H=%5.0fsl pred_B=%6.1f kB pred=%s\n",
                           model->elapsed_time_s, g, u,
                           (double)dg / 1024.0 / win_s,
                           (double)du / 1024.0 / win_s,
                           100.0 * (1.0 - util),
                           (cs->sum_annot > 0 ? cs->sum_inflight_b / cs->sum_annot : 0.0) / 1024.0,
                           cs->lam_slot_ewma * 8000.0 / 1024.0,  /* байт/слот -> kB/s (μ=3) */
                           (cs->sum_annot > 0 ? cs->sum_bhat_b / cs->sum_annot : 0.0) / 1024.0,
                           bsr_age, bsr_bhat, bsr_rate, ul_rate,
                           pred_served, pred_h, pred_b, pred_mode);
                    cs->ul_granted_win = 0;
                    cs->ul_delivered_win = 0;
                    cs->sum_inflight_b = 0.0;
                    cs->sum_bhat_b = 0.0;
                    cs->sum_annot = 0.0;
                }
            }
        }
    }
}


/* ---------------------------------------------------------------------------
 * Бюджет времени луча: расписание обхода сот и учёт накладных расходов.
 * Один экземпляр на процесс (модель в прогоне одна).
 * ------------------------------------------------------------------------- */
static nr_beam_budget_t g_beam_budget;
static int             g_beam_budget_init_done;
static uint64_t       g_beam_budget_last_report;

static void nr_model_beam_budget_tick(nr_model_t *model)
{
    if (model == NULL || model->cfg == NULL || model->cfg->num_gNBs <= 0)
        return;

    gnb_mac_config_t *mc = model->cfg->gNBs[0].mac;
    if (mc == NULL || mc->beam_hopping_mode != 3)
        return;
    if (model->gNBs == NULL || model->gNBs[0] == NULL || model->gNBs[0]->stack.mac == NULL)
        return;
    nr_mac_gnb_t *mac = model->gNBs[0]->stack.mac;
    const NR_beam_info_t *bi = &mac->beam_info;

    /* Расписание передаётся модулю один раз (единственный источник правды —
     * файл расписания, загруженный в beam_info). */
    if (!g_beam_budget_init_done) {
        if (bi->cell_hop_n_phases <= 0 || bi->cell_hop_period_slots <= 0)
            return;   /* расписание ещё не загружено */

        /* Привязка UE -> сота по ближайшему центру соты (нужна гейту и отчёту). */
        g_ue_cell_n = 0;
        for (int u = 0; u < model->cfg->num_UEs && u < 64; u++) {
            g_ue_cell[u] = -1;
            const double ulat = model->cfg->UEs[u].latitude;
            const double ulon = model->cfg->UEs[u].longitude;
            const double coslat = cos(DEG2RAD(ulat));
            double best_d2 = 1e18;
            for (int c = 0; c < mc->num_beam_cells; c++) {
                const double dx = DEG2RAD(ulon - mc->beam_cells[c].lon) * EARTH_RADIUS_KM * coslat;
                const double dy = DEG2RAD(ulat - mc->beam_cells[c].lat) * EARTH_RADIUS_KM;
                const double d2 = dx * dx + dy * dy;
                if (d2 < best_d2) { best_d2 = d2; g_ue_cell[u] = c; }
            }
        }
        g_ue_cell_n = (model->cfg->num_UEs < 64) ? model->cfg->num_UEs : 64;

        /* Плоская копия карты «фаза x луч» с шагом NR_BEAM_BUDGET_MAX_BEAMS:
         * в beam_info второй размер — MAX_NUM_BEAM_PERIODS (4), он не совпадает
         * с шагом модуля, поэтому передавать массив напрямую нельзя. */
        static int sched_flat[NR_BEAM_BUDGET_MAX_PHASES * NR_BEAM_BUDGET_MAX_BEAMS];
        const int np = (bi->cell_hop_n_phases < NR_BEAM_BUDGET_MAX_PHASES)
                           ? bi->cell_hop_n_phases : NR_BEAM_BUDGET_MAX_PHASES;
        for (int p = 0; p < np; p++)
            for (int b = 0; b < NR_BEAM_BUDGET_MAX_BEAMS; b++)
                sched_flat[p * NR_BEAM_BUDGET_MAX_BEAMS + b] =
                    (b < MAX_NUM_BEAM_PERIODS) ? bi->cell_hop_cells[p][b] : -1;

        /* Требуемый период SSB берём из КОНФИГА (ssb_periodicityServingCell),
         * а не из ключа обхода: период — величина стандарта. Маппинг
         * 3GPP: 0=5, 1=10, 2=20, 3=40, 4=80, 5=160 мс. */
        {
            static const int ssb_period_ms[6] = {5, 10, 20, 40, 80, 160};
            const int spv = (int)mc->scc.ssb_periodicityServingCell;
            if (spv >= 0 && spv < 6) {
                const int t_ssb_cfg_slots = ssb_period_ms[spv] * 8;   /* 1 мс = 8 слотов */
                g_beam_budget.t_ssb_slots = t_ssb_cfg_slots;          /* требование из стандарта */

                /* Проверка выполнимости: N*c_min <= B*T_ssb. Если нет — SSB
                 * физически не развернуть, и это надо сказать явно. */
                int c_min = 0;
                for (int p = 0; p < bi->cell_hop_n_phases; p++)
                    if (bi->cell_hop_phase_type[p] == 0 &&
                        (c_min == 0 || bi->cell_hop_phase_slots[p] < c_min))
                        c_min = bi->cell_hop_phase_slots[p];
                if (c_min > 0) {
                    const int need = mc->num_beam_cells * c_min;
                    const int budget = mc->beam_num * t_ssb_cfg_slots;
                    if (need > budget)
                        LOG_E(NR_MODEL,
                              "[beam budget] SSB INFEASIBLE: N*c_min=%d slots > B*T_ssb=%d (N=%d, c_min=%d, B=%d, T_ssb=%d ms). Minimum allowed period = %d ms\n",
                              need, budget, mc->num_beam_cells, c_min, mc->beam_num,
                              ssb_period_ms[spv],
                              (need / mc->beam_num + 7) / 8);
                }
            }
        }

        int ok = nr_beam_budget_set_schedule(
            &g_beam_budget, mc->num_beam_cells, mc->beam_num,
            (g_beam_budget.t_ssb_slots > 0) ? g_beam_budget.t_ssb_slots
                                            : ((mc->beam_hopping_period_slots > 0)
                                                   ? mc->beam_hopping_period_slots : 1280),
            np, bi->cell_hop_period_slots,
            bi->cell_hop_phase_slots, bi->cell_hop_phase_type, sched_flat);
        if (!ok) {
            LOG_E(NR_MODEL, "[beam budget] schedule is inconsistent - audit disabled\n");
            g_beam_budget_init_done = 1;   /* не пытаться снова */
            return;
        }
        g_beam_budget_init_done = 1;
        LOG_I(NR_MODEL,
              "[beam budget] start: cells=%d beams=%d phases=%d period=%d slots (%.1f ms), T_ssb=%d slots, mandatory load=%.3f\n",
              mc->num_beam_cells, mc->beam_num, bi->cell_hop_n_phases,
              bi->cell_hop_period_slots, bi->cell_hop_period_slots * 0.125,
              g_beam_budget.t_ssb_slots, nr_beam_budget_mandatory_load(&g_beam_budget));
    }

    if (!g_beam_budget.enabled)
        return;

    /* Маска активности: сота активна, если в ней есть абоненты (пока из
     * конфига beam_cells[].active). */
    static uint8_t act_mask[NR_BEAM_BUDGET_MAX_CELLS];
    const int n_cells = g_beam_budget.n_cells;
    for (int c = 0; c < n_cells && c < mc->num_beam_cells; c++)
        act_mask[c] = (uint8_t)(mc->beam_cells[c].active ? 1 : 0);

    /* Привязка подключённых UE к соте и лучу (иначе гейт не видит соту). */
    for (int u = 0; u < model->cfg->num_UEs && u < g_ue_cell_n && u < 64; u++) {
        if (g_ue_cell[u] < 0)
            continue;
        NR_UE_info_t *nru = find_nr_UE(&mac->UE_info, model->UEs[u]->stack.mac->crnti);
        if (nru == NULL)
            continue;
        nru->UE_cell_index = (int16_t)g_ue_cell[u];
        const int cb = (int)mc->beam_cells[g_ue_cell[u]].beam;
        if (cb >= 0 && cb < MAX_NUM_BEAM_PERIODS)
            nru->UE_beam_index = (uint8_t)cb;
    }

    nr_beam_budget_tick(&g_beam_budget, act_mask);

    const uint64_t slots_per_s = 8000;   /* μ=3, 0,125 мс */
    if (g_beam_budget.slot - g_beam_budget_last_report >= 10 * slots_per_s) {
        g_beam_budget_last_report = g_beam_budget.slot;
        const double slot_ms = 0.125;
        LOG_I(NR_MODEL,
              "[beam budget] t=%.0f s: SSB active=%.1f ms, empty=%.1f ms (requires %d slots), data=%.1f ms, broadcast=%.3f, slots: active=%llu, empty=%llu, idle=%llu, cells with SSB=%d/%d\n",
              (double)g_beam_budget.slot / (double)slots_per_s,
              nr_beam_budget_ssb_period_active_ms(&g_beam_budget, slot_ms),
              nr_beam_budget_ssb_period_idle_ms(&g_beam_budget, slot_ms),
              g_beam_budget.t_ssb_slots,
              nr_beam_budget_data_period_ms(&g_beam_budget, slot_ms),
              nr_beam_budget_bc_share(&g_beam_budget),
              (unsigned long long)g_beam_budget.slots_data_act,
              (unsigned long long)g_beam_budget.slots_data_empty,
              (unsigned long long)g_beam_budget.slots_idle,
              g_beam_budget.bc_cells_seen, g_beam_budget.n_cells);
        if (hop_visit_log_enabled()) {
            double vsum = 0.0, vsq = 0.0;
            int vn = 0;
            uint64_t vmin = (uint64_t)-1, vmax = 0;
            for (int c = 0; c < mc->num_beam_cells && c < NR_BEAM_BUDGET_MAX_CELLS; c++) {
                const uint64_t v = g_hop_visit_data_slots[c];
                if (v == 0)
                    continue;
                vsum += (double)v;
                vsq += (double)v * (double)v;
                if (v < vmin) vmin = v;
                if (v > vmax) vmax = v;
                vn++;
            }
            const double vjain = (vn > 0 && vsq > 0.0)
                                     ? vsum * vsum / ((double)vn * vsq) : 0.0;
            LOG_I(NR_MODEL,
                  "[hop visits] DL data slots: cells=%d min=%llu max=%llu jain_time=%.4f\n",
                  vn, (unsigned long long)(vn ? vmin : 0),
                  (unsigned long long)vmax, vjain);
        }
        /* Двухпериодное расписание SSB/PRACH: печатаем отдельную строку только
         * если prach-фазы есть — иначе лог старых конфигов не меняется. */
        if (g_beam_budget.slots_prach > 0)
            LOG_I(NR_MODEL,
                  "[beam budget] PRACH windows (UL): %llu slots, share %.3f of beam budget; broadcast %.3f, data %.3f, idle %.3f\n",
                  (unsigned long long)g_beam_budget.slots_prach,
                  (double)g_beam_budget.slots_prach / (double)g_beam_budget.slot,
                  (double)g_beam_budget.slots_bc / (double)g_beam_budget.slot,
                  (double)(g_beam_budget.slots_data_act +
                           g_beam_budget.slots_data_empty) / (double)g_beam_budget.slot,
                  (double)g_beam_budget.slots_idle / (double)g_beam_budget.slot);
    }
}

/* ---------------------------------------------------------------------------
 * Б3/Б4: гейт PRACH по расписанию обхода сот и метрика обнаружения абонента
 * ---------------------------------------------------------------------------
 * ЗАЧЕМ. В сотовом обходе (beam_hopping_mode == 3) луч B раз за период
 * наводится на каждую соту, и сота «освещена» только в свои фазы. UE,
 * включившаяся в соте c, физически может принять SSB и быть услышанной
 * только когда луч, закреплённый за сотой c (beam_cells[c].beam), наведён
 * на c. До этой работы UE начинала RA в момент t=0 при любом расписании:
 * время доступа было нулевым «по построению» и от T_ssb не зависело.
 *
 * ЧТО СДЕЛАНО (см. также ):
 *   - Б3: UE передаёт преамбулу только при (а) illum — луч в текущей фазе
 *     наведён на ЕЁ соту, и (б) seen_ssb — после on_ms прошёл хотя бы один
 *     broadcast-визит её соты (модельная замена «UE приняла SSB»). Реализация
 *     на UE-стороне (nr_ue_prach_scheduler) — это именно гейт триггера RA, а
 *     не только резервирования ресурсов. gNB дополнительно не резервирует RO
 *     в фазах, где ни один луч ни на что не наведён (schedule_nr_prach).
 *   - Б4: UEs[i].on_ms + учёт t_first_ssb / t_first_prach / t_first_access и
 *     печать [discovery] в конце прогона (discovery_report).
 *
 * ЧЕГО ЭТО НЕ ДЕЛАЕТ (честно): SSB не декодируется на PHY, RSRP/синхронизация
 * не моделируются. «Приём SSB» — это факт, что расписание навело луч на соту
 * UE после её включения. Поэтому измеряется нижняя граница задержки
 * обнаружения по расписанию, а не полная процедура initial search (PSS/SSS,
 * MIB, SIB1). Внутри визита (c_min слотов) гранулярность доступа ограничена
 * периодом RO из rach_ConfigCommon — это тоже видно в результате.
 *
 * ВЫКЛЮЧЕНО ПО УМОЛЧАНИЮ: оба ключа (mac_config.prach_gate_by_schedule,
 * mac_config.discovery_report) нулевые => функция выходит сразу, поля UE не
 * трогаются, поведение и лог старых конфигов бит-в-бит прежние.
 * ------------------------------------------------------------------------- */
static int g_prach_gate_no_sched_warned;

static void nr_model_prach_gate_tick(nr_model_t *model)
{
    if (model == NULL || model->cfg == NULL || model->cfg->num_gNBs <= 0)
        return;
    gnb_mac_config_t *mc = model->cfg->gNBs[0].mac;
    if (mc == NULL)
        return;
    const int gate = mc->prach_gate_by_schedule ? 1 : 0;
    const int report = mc->discovery_report ? 1 : 0;
    if (!gate && !report && !g_prach_gate_any_on_ms)
        return;   /* ключи выключены (по умолчанию) — тик ничего не делает */

    if (model->gNBs == NULL || model->gNBs[0] == NULL ||
        model->gNBs[0]->stack.mac == NULL || model->UEs == NULL)
        return;
    const NR_beam_info_t *bi = &model->gNBs[0]->stack.mac->beam_info;
    const double now_ms = model->elapsed_time_s * 1000.0;
    if (!bi->cell_hop_enabled || bi->cell_hop_n_phases <= 0 ||
        bi->cell_hop_period_slots <= 0) {
        if (gate && !g_prach_gate_no_sched_warned) {
            g_prach_gate_no_sched_warned = 1;
            LOG_W(NR_MODEL,
                  "[prach gate] prach_gate_by_schedule=1, but sweep schedule is not set (beam_hopping_mode=%d, phases=%d, period=%d slots) - gate NOT active, behavior unchanged\n",
                  mc->beam_hopping_mode, bi->cell_hop_n_phases,
                  bi->cell_hop_period_slots);
        }
        /* Гейт должен отказывать «в открытую», а не «в закрытую»: без
         * расписания нечего применять, поэтому снимаем его и на UE-стороне
         * (иначе illum=0 навсегда заблокировал бы доступ — это противоречило
         * бы предупреждению выше). on_ms (Б4) при этом продолжает работать:
         * момент включения UE — отдельная ось. */
        for (int u = 0; u < model->cfg->num_UEs; u++) {
            nr_ue_t *UE = model->UEs[u];
            if (UE == NULL || UE->stack.mac == NULL)
                continue;
            nr_ue_prach_gate_t *pg = &UE->stack.mac->prach_gate;
            pg->enabled = 0;
            pg->report = report;
            pg->now_ms = now_ms;
            pg->on = (now_ms + 1e-6 >= pg->on_ms) ? 1 : 0;
            pg->illum = 1;
            pg->seen_ssb = 1;
        }
        return;
    }

    /* Фаза расписания на текущем слоте — та же арифметика, что в
     * nr_cell_hop_active() (stack) и в nr_model_update_beam_pointing(). */
    const uint64_t abs_slot = (uint64_t)model->tick;
    int sp = (int)(abs_slot % (uint64_t)bi->cell_hop_period_slots);
    int p = 0;
    for (; p < bi->cell_hop_n_phases; p++) {
        if (sp < bi->cell_hop_phase_slots[p])
            break;
        sp -= bi->cell_hop_phase_slots[p];
    }
    if (p >= bi->cell_hop_n_phases)
        p = bi->cell_hop_n_phases - 1;
    const int has_ul_schedule = bi->cell_hop_ul_n_phases > 0 &&
                                bi->cell_hop_ul_period_slots > 0;
    int ul_p = p;
    if (has_ul_schedule) {
        int ul_sp = (int)(abs_slot % (uint64_t)bi->cell_hop_ul_period_slots);
        for (ul_p = 0; ul_p < bi->cell_hop_ul_n_phases; ul_p++) {
            if (ul_sp < bi->cell_hop_ul_phase_slots[ul_p])
                break;
            ul_sp -= bi->cell_hop_ul_phase_slots[ul_p];
        }
        if (ul_p >= bi->cell_hop_ul_n_phases)
            ul_p = bi->cell_hop_ul_n_phases - 1;
    }
    /* Тип фазы: 0 = bc (SSB+SIB), 1 = данные, 2 = окно PRACH (UL).
     * Двухпериодное расписание: если в расписании есть хоть одна prach-фаза,
     * Msg1 разрешается только в ней и только при «свежем» SSB (age >= delta). */
    int prach_phase_mode = 0;
    for (int k = 0; k < (has_ul_schedule ? bi->cell_hop_ul_n_phases
                                         : bi->cell_hop_n_phases); k++)
        if (has_ul_schedule ? bi->cell_hop_ul_phase_type[k] == 2
                            : bi->cell_hop_phase_type[k] == 2) {
            prach_phase_mode = 1;
            break;
        }
    const int cur_phase_type = bi->cell_hop_phase_type[p];
    const int bc_phase = (cur_phase_type == 0);
    const int ul_phase_type = has_ul_schedule ? bi->cell_hop_ul_phase_type[ul_p]
                                              : bi->cell_hop_phase_type[ul_p];
    const int prach_phase = (ul_phase_type == 2);

    for (int u = 0; u < model->cfg->num_UEs; u++) {
        nr_ue_t *UE = model->UEs[u];
        if (UE == NULL || UE->stack.mac == NULL)
            continue;
        nr_ue_prach_gate_t *pg = &UE->stack.mac->prach_gate;
        pg->enabled = gate;
        pg->report = report;
        pg->now_ms = now_ms;
        pg->on = (now_ms + 1e-6 >= pg->on_ms) ? 1 : 0;

        int illum = 0;
        int prach_illum = 0;
        if (g_ue_cell_n > 0 && u < g_ue_cell_n && u < 64 && g_ue_cell[u] >= 0) {
            const int b = (int)mc->beam_cells[g_ue_cell[u]].beam;
            if (b >= 0 && b < MAX_NUM_BEAM_PERIODS && b < mc->beam_num) {
                illum = (bi->cell_hop_cells[p][b] == g_ue_cell[u]) ? 1 : 0;
                prach_illum = has_ul_schedule
                                  ? (bi->cell_hop_ul_cells[ul_p][b] == g_ue_cell[u])
                                  : illum;
            }
        }
        pg->illum = illum;
        pg->bc_illum = (illum && bc_phase) ? 1 : 0;
        pg->prach_phase_mode = prach_phase_mode;
        pg->prach_illum = (prach_illum && prach_phase) ? 1 : 0;
        pg->delta_ms = mc->prach_delta_ms;

        if (pg->on && pg->bc_illum && pg->t_first_ssb_ms < 0.0)
            pg->t_first_ssb_ms = now_ms;
        if (pg->on && pg->bc_illum) {
            pg->seen_ssb = 1;
            pg->t_last_ssb_ms = now_ms;   /* за начало bc-визита: возраст считается
                                           * от него, т.е. максимально консервативно */
        }
        pg->ssb_age_ms = (pg->t_last_ssb_ms >= 0.0) ? (now_ms - pg->t_last_ssb_ms) : -1.0;
    }
}

/* Печать метрики обнаружения: по строке на UE + агрегат. Формат строки
 * стабильный (его разбирает tools/discovery_delay.py):
 *   [discovery] ue=<id> on_ms=<..> first_ssb_ms=<..> first_prach_ms=<..>
 *               first_access_ms=<..> delay_ms=<..>
 * Неизвестное время печатается как n/a. Молчит, если report выключен. */
static void nr_disc_fmt_ms(char *buf, size_t n, double v)
{
    if (v < 0.0)
        snprintf(buf, n, "n/a");
    else
        snprintf(buf, n, "%.3f", v);
}

void nr_model_discovery_report(nr_model_t *model)
{
    if (model == NULL || model->cfg == NULL || model->UEs == NULL)
        return;
    const int n_ue = model->cfg->num_UEs;
    if (n_ue <= 0)
        return;
    int report = 0;
    for (int u = 0; u < n_ue; u++) {
        if (model->UEs[u] && model->UEs[u]->stack.mac &&
            model->UEs[u]->stack.mac->prach_gate.report) {
            report = 1;
            break;
        }
    }
    if (!report)
        return;   /* метрика выключена — лог не меняется */

    gnb_mac_config_t *mc = (model->cfg->num_gNBs > 0) ? model->cfg->gNBs[0].mac : NULL;
    uint64_t ro_skip_ue = 0, ro_skip_gnb = 0;
    if (model->gNBs && model->gNBs[0] && model->gNBs[0]->stack.mac)
        ro_skip_gnb = (uint64_t)model->gNBs[0]->stack.mac->counters.nof_prach_ro_skipped;

    LOG_I(NR_MODEL, "\n===== [discovery] new subscriber discovery delay =====\n");
    LOG_I(NR_MODEL,
          "[discovery] axis: t_on (UEs[i].on_ms) -> first successful access (RA complete); PRACH gate=%d, report=%d\n",
          mc ? mc->prach_gate_by_schedule : 0, report);

    /* Массив задержек — по числу UE (конфиг не ограничен 128). Если память
     * не дали, агрегат считается без медианы: печатать неверное хуже, чем
     * не печатать медиану. */
    double *delays = (double *)malloc((size_t)n_ue * sizeof(double));
    const int delays_cap = (delays != NULL) ? n_ue : 0;
    int n_delay = 0;
    int n_accessed = 0;
    for (int u = 0; u < n_ue; u++) {
        if (model->UEs[u] == NULL || model->UEs[u]->stack.mac == NULL)
            continue;
        const nr_ue_prach_gate_t *pg = &model->UEs[u]->stack.mac->prach_gate;
        ro_skip_ue += pg->ro_skipped;
        char s_on[32], s_ssb[32], s_prach[32], s_acc[32], s_delay[32];
        nr_disc_fmt_ms(s_on, sizeof(s_on), pg->on_ms);
        nr_disc_fmt_ms(s_ssb, sizeof(s_ssb), pg->t_first_ssb_ms);
        nr_disc_fmt_ms(s_prach, sizeof(s_prach), pg->t_first_prach_ms);
        nr_disc_fmt_ms(s_acc, sizeof(s_acc), pg->t_first_access_ms);
        double delay = -1.0;
        if (pg->t_first_access_ms >= 0.0) {
            n_accessed++;
            delay = pg->t_first_access_ms - pg->on_ms;
            if (delay < 0.0)
                delay = 0.0;
            if (n_delay < delays_cap)
                delays[n_delay++] = delay;
        }
        nr_disc_fmt_ms(s_delay, sizeof(s_delay), delay);
        LOG_I(NR_MODEL,
              "[discovery] ue=%d on_ms=%s first_ssb_ms=%s first_prach_ms=%s "
              "first_access_ms=%s delay_ms=%s ro_skipped=%llu\n",
              u, s_on, s_ssb, s_prach, s_acc, s_delay,
              (unsigned long long)pg->ro_skipped);
    }

    /* Агрегат: mean/median/min/max по доступу (медиана — устойчивее при
     * нескольких UE; сортировка in-place по локальной копии). */
    double mean = 0.0, median = 0.0, dmin = 0.0, dmax = 0.0;
    if (n_delay > 0) {
        for (int i = 1; i < n_delay; i++) {
            const double key = delays[i];
            int j = i - 1;
            while (j >= 0 && delays[j] > key) {
                delays[j + 1] = delays[j];
                j--;
            }
            delays[j + 1] = key;
        }
        dmin = delays[0];
        dmax = delays[n_delay - 1];
        double sum = 0.0;
        for (int i = 0; i < n_delay; i++)
            sum += delays[i];
        mean = sum / (double)n_delay;
        median = (n_delay % 2) ? delays[n_delay / 2]
                               : 0.5 * (delays[n_delay / 2 - 1] + delays[n_delay / 2]);
    }
    LOG_I(NR_MODEL,
          "[discovery] summary ues=%d accessed=%d delay_ms_mean=%.3f "
          "delay_ms_median=%.3f delay_ms_min=%.3f delay_ms_max=%.3f "
          "gate=%d ro_skipped_ue=%llu ro_skipped_gnb=%llu\n",
          n_ue, n_accessed, mean, median, dmin, dmax,
          mc ? mc->prach_gate_by_schedule : 0,
          (unsigned long long)ro_skip_ue, (unsigned long long)ro_skip_gnb);
    free(delays);
}

/* Persistent UE-side thread for the gNB<->UE pipeline. It waits for the main
 * thread to publish a new slot generation, runs the UE DL+UL phases for that
 * slot, then publishes pipe_done = gen. The main thread runs the gNB phases
 * concurrently. The MAC delay queue (atomic wr/rd) decouples the two sides. */
static void *pipe_ue_thread(void *arg) {
    nr_model_t *model = (nr_model_t *)arg;
    while (__atomic_load_n(&model->pipe_run, __ATOMIC_ACQUIRE)) {
        int gen = __atomic_load_n(&model->pipe_gen, __ATOMIC_ACQUIRE);
        if (gen == model->pipe_last) {
            sched_yield();
            continue;
        }
        model->pipe_last = gen;
        ue_dl_phase(model);
        ue_ul_phase(model);
        __atomic_store_n(&model->pipe_done, gen, __ATOMIC_RELEASE);
    }
    return NULL;
}

/* ============================================================================
 * Общие части тика (вынесены из бывшего nr_model_tick без изменения
 * поведения): префикс — время/орбита/канал/koffset/адаптация RLC-таймеров,
 * планировочная часть — slot/frame, диагностика, SDM/beam/prach/BLER/CSI,
 * хвост — slot_tx/frame_tx и счётчик тика.
 * ========================================================================== */

static void nr_model_tick_prefix(nr_model_t *model)
{
    double time_sec = model->elapsed_time_s;

    /* RLC-метрики задержки (E[D], D95, HOL) используют time_average_now():
     * переводим его на игровое время, иначе они измерялись бы по реальным
     * часам и зависели от скорости CPU. */
    time_average_set_sim_time((uint64_t)(time_sec * 1e6));

    for (int g = 0; g < model->cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        if (gNB == NULL)
            continue;
        orbital_elements_t *orb = &gNB->orbit;

        double x_ecef, y_ecef, z_ecef, vx_ecef, vy_ecef, vz_ecef;
        calculate_satellite_ecef_state(orb, time_sec,
                                       &x_ecef, &y_ecef, &z_ecef,
                                       &vx_ecef, &vy_ecef, &vz_ecef);

        gNB->x_ecef = x_ecef;
        gNB->y_ecef = y_ecef;
        gNB->z_ecef = z_ecef;
        gNB->vx_ecef = vx_ecef;
        gNB->vy_ecef = vy_ecef;
        gNB->vz_ecef = vz_ecef;

        double lat, lon, alt;
        ecef_to_lla(x_ecef, y_ecef, z_ecef, &lat, &lon, &alt);
        gNB->latitude = lat;
        gNB->longitude = lon;
        gNB->altitude_km = alt;

        /* Keep SIB19 ahead of MAC scheduling without recalculating the orbit. */
        nr_gnb_update_sib19_ephemeris_state(gNB,
                            x_ecef, y_ecef, z_ecef,
                            vx_ecef, vy_ecef, vz_ecef);

        // Динамическая NTN задержка на MAC-уровне: пересчёт по наклонной дальности
        if (model->channel) {
            for (int u = 0; u < model->cfg->num_UEs; u++) {
                ntn_mac_link_t *ml = &model->channel[g][u].mac_link;
                if (ntn_mac_link_active(ml)) {
                    /* Расстояние обновляем всегда (геометрия меняется даже в
                     * static-режиме), пересчёт delay_slots — только в dynamic. */
                    int old_slots = ml->delay_slots;
                    ntn_mac_link_update_distance(ml, x_ecef, y_ecef, z_ecef);
                    // Точное (в слотах) значение koffset для стека gNB
                    if (old_slots != ml->delay_slots && model->gNBs[g]->stack.mac) {
                        model->gNBs[g]->stack.mac->cellSpecificKoffset_slots = 2 * ml->delay_slots;  /* RTT */
                        /* per-UE: та же задержка в контексте конкретного UE,
                         * чтобы HARQ-фидбек и таймеры RA этой UE выравнивались
                         * по её собственной задержке, а не по последней
                         * обновлённой в цикле. */
                        NR_UE_info_t *nrUE = find_nr_UE(
                            &model->gNBs[g]->stack.mac->UE_info,
                            nr_model_ue_rnti(model, g, u));
                        if (nrUE)
                            nrUE->UE_sched_ctrl.ntn_koffset_slots = ml->delay_slots;
                    }
                }
            }
        }

        /* RTT-зависимая адаптация таймеров RLC AM (опция dynamic_timers в
         * rlc_config). Вызываем для всех активных линков; динамическая сущность
         * сама ограничивает обновление периодом 1 с и применяет гистерезис.
         * Адаптируем RLC и на стороне UE (ue->stack.rlc), и на стороне gNB
         * (per-UE rlc_inst из MAC connected_ue_list). */
        if (model->channel) {
            for (int u = 0; u < model->cfg->num_UEs; u++) {
                ntn_mac_link_t *mlu = &model->channel[g][u].mac_link;
                if (!ntn_mac_link_active(mlu))
                    continue;
                /* Прогностический («эфемеридный») RTT: мгновенное значение
                 * 2·d_UE-Sat(t)/c. distance_m пересчитывается КАЖДЫЙ такт из
                 * эфемерид спутника и геопозиции UE (см.
                 * ntn_mac_link_update_distance), поэтому значение мгновенное и
                 * без джиттера измерений — в отличие от задержки в слотах, где
                 * есть ceil до слота (0.125 мс) и «заморозка» в static-режиме.
                 * Раньше сюда передавался именно слот-квантованный delay_slots;
                 * для RTT-адаптации нужен физический RTT.
                 * Плечо «спутник <-> шлюз» модель не считает (gNB здесь — сам
                 * спутник, регенеративная ПН): 2·D_Sat-GW/c задаётся константой
                 * rlc_config.rtt_offset_ms (0 для LEO на борту, ~540 мс для GEO
                 * с прозрачной ПН). */
                double rtt_ms = (mlu->distance_m > 0.0)
                              ? 2.0 * mlu->distance_m / C_LIGHT * 1000.0
                              : 2.0 * (double)mlu->delay_slots
                                    * mlu->slot_duration_s * 1000.0;
                if (model->UEs != NULL && model->UEs[u] != NULL &&
                    model->UEs[u]->stack.rlc)
                    nr_rlc_adapt_am_timers(model->UEs[u]->stack.rlc, rtt_ms);
                if (gNB->stack.mac) {
                    NR_UE_info_t *nrUE =
                        find_nr_UE(&gNB->stack.mac->UE_info,
                                   nr_model_ue_rnti(model, g, u));
                    if (nrUE && nrUE->rlc_inst)
                        nr_rlc_adapt_am_timers(nrUE->rlc_inst, rtt_ms);
                }
            }
        }

#if 0
        double r_eci = sqrt(x_eci*x_eci + y_eci*y_eci + z_eci*z_eci);

        LOG_I(NR_MODEL, "ECI: %.2f, %.2f, %.2f  radius: %.2f km\n", 
              x_eci, y_eci, z_eci, r_eci);
        double r_ecef = sqrt(x_ecef*x_ecef + y_ecef*y_ecef + z_ecef*z_ecef);

        LOG_I(NR_MODEL, "ECEF: %.2f, %.2f, %.2f  radius: %.2f km\n", 
              x_ecef, y_ecef, z_ecef, r_ecef);
        
        LOG_I(NR_MODEL, "[gNB %d] time=%.2f lat=%.4f lon=%.4f alt=%.2f\n", 
                  gNB->gNB_id, time_sec, lat, lon, alt);
#endif
    }

    /* split gNB: история d(g,u) по UE-тикам. Храним ровно ту задержку, которая
     * уходит в SYNC(k): по ней gNB вычисляет due k+d(k) для UL-фазы. */
    if (model->role == NR_MODEL_ROLE_GNB && model->ul_d_hist != NULL) {
        const int U = (model->cfg->num_UEs > 0) ? model->cfg->num_UEs : 1;
        const int L = model->ul_hist_len;
        const uint32_t hpos = (uint32_t)(model->tick % (uint64_t)L);
        for (int g = 0; g < model->cfg->num_gNBs; g++) {
            for (int u = 0; u < U; u++) {
                const size_t idx = (size_t)g * (size_t)U + (size_t)u;
                if (model->link_active == NULL || !model->link_active[idx])
                    continue;
                const int d = (model->link_delayed != NULL &&
                               model->link_delayed[idx] && model->channel != NULL)
                                  ? model->channel[g][u].mac_link.delay_slots
                                  : 0;
                model->ul_d_hist[idx * (size_t)L + hpos] = (uint16_t)d;
            }
        }
    }
}

static void nr_model_tick_sched(nr_model_t *model)
{
    model->slot = model->tick % model->slots_per_frame;
    model->frame = (model->tick / model->slots_per_frame) % 1024;

    /* --- Диагностика памяти и (опционально) возврат страниц ОС ---------------
     * SIM_MALLOC_STATS=1 — раз в период печатать живые/свободные байты glibc
     * (mallinfo2): так и была найдена утечка SIB1 — uordblks рос линейно при
     * стабильных RLC-очередях.
     * SIM_MALLOC_TRIM_SEC=N>0 — раз в N секунд модельного времени вызывать
     * malloc_trim(0), возвращая свободные страницы арен ОС. После устранения
     * утечки SIB1 (см. nr_rrc_mac_config_req_sib1) по умолчанию ВЫКЛЮЧЕНО:
     * живая память стабилизируется на ~1.2 ГБ и trim ничего не даёт
     * (проверено: 60-секундный прогон даёт одинаковый RSS с trim и без).
     * Оставлено ручкой для длинных прогонов/старых профилей. */
    if (model->malloc_trim_period_ticks > 0 &&
        (model->tick % (uint64_t)model->malloc_trim_period_ticks) == 0) {
        static int stats_on = -1;
        if (stats_on < 0)
            stats_on = (getenv("SIM_MALLOC_STATS") != NULL);
        if (stats_on) {
            struct mallinfo2 mi = mallinfo2();
            fprintf(stderr,
                    "[malloc] t=%.1f s in_use=%.1f MB free=%.1f MB "
                    "arena=%.1f MB mmap=%.1f MB\n",
                    model->elapsed_time_s, (double)mi.uordblks / 1048576.0,
                    (double)mi.fordblks / 1048576.0, (double)mi.arena / 1048576.0,
                    (double)mi.hblkhd / 1048576.0);
        }
        malloc_trim(0);
    }

    /* Runtime beam-time policy (task-10): выбор соты на data-фазе ДО SDM.
     * SDM ниже пересчитывает наведение лучей (nr_model_update_beam_pointing)
     * по кэшу cell_hop_rt_cell; если посчитать кэш позже (в dlsch
     * preprocessor), луч весь фазовый визит светит на соту из расписания, а
     * MAC открывает гейт для сота политики — данные уходят «мимо луча».
     * При cell_hop_policy == 0 функция сразу выходит: поведение прежнее,
     * бит-в-бит. */
    if (model->cfg != NULL) {
        for (int g = 0; g < model->cfg->num_gNBs; g++) {
            nr_gnb_t *gNB = (model->gNBs != NULL) ? model->gNBs[g] : NULL;
            if (gNB == NULL || gNB->stack.mac == NULL)
                continue;
            nr_cell_hop_update_selection(gNB->stack.mac, model->frame,
                                         model->slot, model->tick);
            hop_visit_count_phase(gNB->stack.mac);
        }
    }

    /* SDM: межлучевые помехи. Идёт ПОСЛЕ обновления эфемерид (позиции спутника
     * выше) и ДО recompute_channel_bler — чтобы BLER планировщика в этом же
     * слоте считался по SINR с помехами. При выключенном SDM — no-op. */
    nr_model_sdm_slot_update(model);

    /* Бюджет времени луча (beam hopping): считает, какая доля бюджета уходит
     * на обязательную программу (SSB/SIB/PRACH) и каков период обхода сот.
     * Включается ключом beam_hopping_mode != 0; при выключенном ключе — no-op,
     * поведение прежнее. См. src/sim/beam_budget.[ch]. */
    nr_model_beam_budget_tick(model);

    /* D2: диагностика TBS-mismatch/RLF. Раз в секунду печатает по UE: сколько
     * DL TB дошло, сколько модель потеряла, сколько было mismatch и с каким
     * dl_bler. Включается ТОЛЬКО env SIM_D2_DBG=1 (иначе первый if выходит и
     * лог/поведение не меняются вообще). Нужен, чтобы доказать направление
     * причинности «потери TB -> mismatch» / «mismatch -> потеря». */
    if (model->tick % 8000 == 0) {
        nr_mac_ue_d2_dump();
        nr_mac_d2_ul_dump();
    }

    /* Б3/Б4: гейт PRACH по расписанию обхода + метрика обнаружения.
     * Идёт ПОСЛЕ beam budget (который на первом тике заполняет карту
     * UE -> сота g_ue_cell[]) и ДО dl_tick/ul_tick: UE-стек читает флаги
     * on/illum/seen_ssb в этом же слоте из nr_ue_ul_scheduler /
     * nr_ue_prach_scheduler. При выключенных ключах — no-op, см. функцию. */
    nr_model_prach_gate_tick(model);

    /* mac2mac TB/slot loss simulation: пересчёт SINR/BLER раз в N слотов
     * для UE в динамическом режиме (channel_model.static == false). */
    nr_model_recompute_channel_bler(model);

    /* Ф0-пилот: честный CSI-контур (задержка/квантование) + предиктор. Идёт
     * ПОСЛЕ recompute_channel_bler (чтобы при включённом пилоте именно прогноз,
     * а не мгновенное значение, задавал BLER планировщика) и ДО dl_tick/ul_tick
     * (планировщик должен видеть это значение уже в текущем слоте). */
    nr_model_csi_tick(model);


}

static void nr_model_tick_tail(nr_model_t *model)
{
    for (int g = 0; g < model->cfg->num_gNBs; g++) {        
        nr_gnb_t *gNB = model->gNBs[g];
        if (gNB == NULL)
            continue;
        gNB->slot_tx = (gNB->slot_tx + 1) % model->slots_per_frame;
        if (gNB->slot_tx == 0) {
            gNB->frame_tx = (gNB->frame_tx + 1) % 1024;
        }
        
    }

    for (int u = 0; u < model->cfg->num_UEs; u++) {        
        nr_ue_t *UE = model->UEs[u];
        if (UE == NULL)
            continue;
        UE->slot_tx = (UE->slot_tx + 1) % model->slots_per_frame;
        if (UE->slot_tx == 0) {
            UE->frame_tx = (UE->frame_tx + 1) % 1024;
        }
    }
    ++model->tick;
    model->elapsed_time_s += model->time_of_tick_s;
}

/* ========================================================================
 * Split gNB<->UE ().
 *
 * gNB — мастер тика: общий префикс/планировочная часть, DL-фаза (pack+send),
 * SYNC (тик + метаданные канала/CC/задержки), UL-фаза (приём и обработка).
 * UE — ведомый: ждёт SYNC, раздаёт DL из stash HAL, генерирует и шлёт UL.
 * Матрицы link_active/link_delayed считаются из конфига на обеих сторонах,
 * поэтому не пересекают транспорт; канал/SINR/BLER считается только на gNB.
 * ======================================================================== */

static void nr_model_split_fatal(const char *what)
{
    /* LOG_E по умолчанию может быть отфильтрован (см. log.c: min_level=INFO
     * отбрасывает E/W) — поэтому дублируем в stderr, иначе упавший split
     * выглядит как «молчаливый exit(2)». */
    LOG_E(NR_MODEL, "[split] %s - aborting run (is the second process alive?)\n", what);
    fprintf(stderr, "[split] FATAL: %s (see log; is the second process alive?)\n", what);
    fflush(NULL);
    exit(2);
}

/* gNB: DL-фаза. rsp пакуется один раз на gNB и рассылается всем UE этого gNB
 * (в local тот же указатель шарится между ними). delayed-линк — due tick+d,
 * immediate — due tick (как gnb_dl_phase local). */
static void gnb_dl_phase_split(nr_model_t *model)
{
    nr_model_config_t *cfg = model->cfg;
    const int n_g = cfg->num_gNBs;
    const int U = (cfg->num_UEs > 0) ? cfg->num_UEs : 1;
    nr_link_hal_t *h = (nr_link_hal_t *)model->link_hal;
    if (h == NULL)
        nr_model_split_fatal("HAL not created");

    nr_model_refresh_ue_cc(model);

    for (int g = 0; g < n_g; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        if (gNB == NULL)
            continue;
        NR_Sched_Rsp_t *gnb_data = nr_model_pool_alloc_raw(model, &model->pool);
        if (!gnb_data) {
            LOG_E(MODEL, "split: pool alloc DL\n");
            abort();
        }
        nr_sched_rsp_clear_counts(gnb_data, model->frame, model->slot);
        gnb_tx_tick(gNB, gnb_data);

        int need_pack = 0;
        for (int u = 0; u < U && !need_pack; u++)
            need_pack = model->ue_any_active[u] ? 1 : 0;

        int len = -1;
        if (need_pack) {
            len = nr_codec_pack_dl(gnb_data, model->wire, NR_SPLIT_WIRE_CAP);
            if (len < 0)
                nr_model_split_fatal("pack DL (wire buffer too small?)");
        }
        for (int u = 0; u < U && len > 0; u++) {
            const size_t idx = (size_t)g * (size_t)U + (size_t)u;
            uint64_t due;
            if (model->link_delayed[idx]) {
                if (model->channel == NULL)
                    nr_model_split_fatal("no channel on gNB");
                due = model->tick +
                      (uint64_t)model->channel[g][u].mac_link.delay_slots;
            } else if (model->ue_any_active[u]) {
                due = model->tick;
            } else {
                continue;
            }
            if (h->send(h->ctx, NR_HAL_DL, g, u, model->wire, (size_t)len,
                        due) != 0)
                nr_model_split_fatal("send DL");
        }
        /* В split rsp не переживает тик: копия уже в транспорте. */
        nr_model_pool_free(model, &model->pool, gnb_data);
    }
}

/* gNB: SYNC — тик + метаданные канала/CC/задержки на каждую пару (g,u). */
static void nr_model_split_sync_send(nr_model_t *model)
{
    nr_model_config_t *cfg = model->cfg;
    const int n_g = cfg->num_gNBs;
    const int U = (cfg->num_UEs > 0) ? cfg->num_UEs : 1;
    nr_link_hal_t *h = (nr_link_hal_t *)model->link_hal;
    if (h == NULL)
        nr_model_split_fatal("HAL not created");

    nr_split_sync_hdr_t *hdr = (nr_split_sync_hdr_t *)model->sync_buf;
    nr_split_ue_sync_t *ent = (nr_split_ue_sync_t *)(hdr + 1);
    memset(model->sync_buf, 0, model->sync_buf_cap);
    hdr->magic = NR_SPLIT_SYNC_MAGIC;
    hdr->version = NR_SPLIT_SYNC_VERSION;
    hdr->tick = model->tick;
    hdr->num_gNB = (uint32_t)n_g;
    hdr->num_UE = (uint32_t)U;

    for (int g = 0; g < n_g; g++) {
        for (int u = 0; u < U; u++) {
            const size_t idx = (size_t)g * (size_t)U + (size_t)u;
            nr_split_ue_sync_t *e = &ent[idx];
            e->cc = (uint16_t)model->ue_cc[idx];
            e->dl_bler = model->ue_dl_bler[idx];
            e->ul_bler = model->ue_ul_bler[idx];
            e->flags = 1;
            if (model->link_active[idx] && model->channel != NULL) {
                ntn_mac_link_t *ml = &model->channel[g][u].mac_link;
                e->delay_slots =
                    (uint32_t)(model->link_delayed[idx] ? ml->delay_slots : 0);
                e->rtt_ms = (ml->distance_m > 0.0)
                                ? 2.0 * ml->distance_m / C_LIGHT * 1000.0
                                : 2.0 * (double)ml->delay_slots *
                                      ml->slot_duration_s * 1000.0;
            }
            model->link_delay[idx] = (uint16_t)e->delay_slots;
            model->link_rtt_ms[idx] = e->rtt_ms;
        }
    }
    const size_t len =
        sizeof(*hdr) + (size_t)n_g * (size_t)U * sizeof(*ent);
    if (h->send(h->ctx, NR_HAL_SYNC, 0, 0, model->sync_buf, len,
                model->tick) != 0)
        nr_model_split_fatal("send SYNC");
}

/* gNB: UL-фаза. UE-тик k даёт ровно один UL на (g,u) с due k+d(k), где d(k) —
 * та же задержка, что ушла в SYNC(k) (храним историю). Поэтому:
 *   tick <  due — UL ещё не сгенерирован (warmup/пустой слот, как в local);
 *   tick == due — ждём сообщение (блокирующий приём с таймаутом);
 *   tick >  due — UL потерян / UE отстал: останавливаемся, иначе молча
 *                 разойдёмся с local. */
static void gnb_ul_phase_split(nr_model_t *model)
{
    nr_model_config_t *cfg = model->cfg;
    const int U = (cfg->num_UEs > 0) ? cfg->num_UEs : 1;
    const int L = model->ul_hist_len;
    nr_link_hal_t *h = (nr_link_hal_t *)model->link_hal;
    if (h == NULL)
        nr_model_split_fatal("HAL not created");

    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        if (gNB == NULL)
            continue;
        int any_active_g = 0;
        for (int u = 0; u < U; u++)
            if (model->link_active[(size_t)g * (size_t)U + (size_t)u]) {
                any_active_g = 1;
                break;
            }
        for (int u = 0; u < cfg->num_UEs; u++) {
            const size_t idx = (size_t)g * (size_t)U + (size_t)u;
            if (!model->link_delayed[idx] && !any_active_g)
                continue;

            /* Local-модель: из очереди задержки берётся НЕ БОЛЕЕ ОДНОГО UL за
             * тик, а «созрел» он, когда tick >= push_tick + d (d — текущая,
             * поэтому при уменьшении d на 1 два UL созревают в один тик и
             * второй уходит следующим тиком). Повторяем это: сначала пробуем
             * неблокирующий приём уже созревшего (due <= tick), и только если
             * его ещё нет, а due(k) уже наступил — ждём. */
            const uint32_t k = model->ul_seen[idx];
            const int d = model->ul_d_hist[idx * (size_t)L +
                                            (size_t)(k % (uint32_t)L)];
            const uint64_t due = (uint64_t)k + (uint64_t)d;

            int n = h->recv(h->ctx, NR_HAL_UL, g, u, model->wire,
                            NR_SPLIT_WIRE_CAP, model->tick);
            if (n <= 0) {
                if (model->tick < due) {
                    /* warmup: UE-тик k ещё не наступил — пустой UL, как local */
                    ul_model_request_t empty;
                    empty.header = NRMODEL_MAGIC;
                    empty.nPDUs = 0;
                    empty.SFN = gNB->frame_rx;
                    empty.Slot = gNB->slot_rx;
                    nr_model_ul_stamp_cc(model, g, u, &empty);
                    gnb_rx_tick(gNB, &empty);
                    continue;
                }
                /* due(k) уже наступил — ждём его (сообщение в пути) */
                n = h->recv_block(h->ctx, NR_HAL_UL, g, u, model->wire,
                                  NR_SPLIT_WIRE_CAP, model->tick,
                                  model->split_timeout_ms);
                if (n <= 0)
                    nr_model_split_fatal(n == 0 ? "UL wait timeout"
                                                : "UL receive error");
            }
            ul_model_request_t *req = (ul_model_request_t *)model->ul_scratch;
            if (nr_codec_unpack_ul(model->wire, (size_t)n, req) < 0)
                nr_model_split_fatal("unpack UL");
            for (int p = 0; p < req->nPDUs; p++)
                if (req->ul_req_body[p].PDUType == NR_MODEL_MAC_UCI_IND_PDU)
                    req->ul_req_body[p].uci_ind.uci_list = &req->uci_list_pdu[0];
            req->SFN = gNB->frame_rx;
            req->Slot = gNB->slot_rx;
            model->ue_rnti[idx] = req->ue_crnti;
            nr_model_ul_stamp_cc(model, g, u, req);
            gnb_rx_tick(gNB, req);
            model->ul_seen[idx] = k + 1;
        }

        gNB->slot_rx = (gNB->slot_rx + 1) % model->slots_per_frame;
        if (gNB->slot_rx == 0)
            gNB->frame_rx = (gNB->frame_rx + 1) % 1024;
    }
}

/* UE: раздача DL. Проход 1 — immediate-линки (в local их раздаёт gnb_dl_phase
 * каждому UE с активным каналом), проход 2 — delayed (как
 * ue_dl_delivery_job). Нет сообщения — пустой rsp (warmup/пустой слот). */
static void ue_dl_delivery_job_split(void *arg)
{
    ue_job_desc_t *jd = (ue_job_desc_t *)arg;
    nr_model_t *model = jd->model;
    nr_model_config_t *cfg = model->cfg;
    const int U = cfg->num_UEs;
    nr_link_hal_t *h = (nr_link_hal_t *)model->link_hal;
    const int frame = model->frame;
    const int slot = model->slot;

    for (int u = jd->u0; u < U; u += jd->stride) {
        nr_ue_t *UE = model->UEs[u];
        if (UE == NULL)
            continue;

        for (int pass = 0; pass < 2; pass++) {
            for (int g = 0; g < cfg->num_gNBs; g++) {
                const size_t idx = (size_t)g * (size_t)U + (size_t)u;
                if (pass == 0) {
                    if (model->link_delayed[idx] || !model->ue_any_active[u])
                        continue;
                } else {
                    if (!model->link_delayed[idx])
                        continue;
                    if (UE->stack.mac != NULL)
                        UE->stack.mac->cc_index =
                            nr_model_ue_serving_cc_cached(model, g, u);
                }
                int n = h->recv(h->ctx, NR_HAL_DL, g, u, model->dl_wire[u],
                                NR_SPLIT_WIRE_CAP, model->tick);
                if (n > 0) {
                    if (nr_codec_unpack_dl(model->dl_wire[u], (size_t)n,
                                           model->dl_scratch[u]) < 0)
                        nr_model_split_fatal("unpack DL");
                    NR_Sched_Rsp_t *rsp = model->dl_scratch[u];
                    rsp->frame = frame;
                    rsp->slot = slot;
                    for (int cc = 0; cc < NFAPI_CC_MAX; cc++) {
                        rsp->DL_req[cc].SFN = frame;
                        rsp->DL_req[cc].Slot = slot;
                        rsp->UL_dci_req[cc].SFN = frame;
                        rsp->UL_dci_req[cc].Slot = slot;
                    }
                    ue_rx_tick((void *)UE, rsp);
                } else {
                    NR_Sched_Rsp_t *rsp = model->mac_dl_scratch;
                    nr_sched_rsp_clear_counts(rsp, frame, slot);
                    ue_rx_tick((void *)UE, rsp);
                }
            }
        }
    }
    if (jd->bar)
        ue_bar_done(jd->bar);
}

static void ue_dl_phase_split(nr_model_t *model)
{
    run_ue_jobs(model, model->cfg->num_UEs, ue_dl_delivery_job_split);
}

/* UE: освободить payload-ы RX-PDU запроса (в local это делал gnb_rx_tick
 * того же процесса; в split gNB освобождает свою распакованную копию). */
static void nr_model_split_free_ul_payloads(ul_model_request_t *req)
{
    if (req == NULL)
        return;
    int has_uci = 0;
    for (int p = 0; p < req->nPDUs && p < NRMODEL_NR_MAX_UL_PDUS; p++) {
        if (req->ul_req_body[p].PDUType == NR_MODEL_MAC_RX_IND_PDU &&
            req->ul_req_body[p].rx_ind.pdu != NULL) {
            free(req->ul_req_body[p].rx_ind.pdu);
            req->ul_req_body[p].rx_ind.pdu = NULL;
        } else if (req->ul_req_body[p].PDUType == NR_MODEL_MAC_UCI_IND_PDU) {
            has_uci = 1;
        }
    }
    /* UCI payload'ы выделены mac_ue_tx_tick в этом процессе; в local их
     * освобождает gNB (тот же процесс), в split — UE после упаковки. Вызываем
     * только когда UCI-PDU реально есть: uci_list_pdu — переиспользуемая
     * память пула, и без проверки освободили бы чужие указатели. */
    if (has_uci)
        nr_codec_free_ul_uci_payloads((struct ul_model_request_s *)req);
}

/* UE: UL-фаза. Генерация как в local (jobs), затем упаковка/отправка на
 * каждую (g,u) с due tick+d. Решение «TB потерян» принимается здесь, по
 * одному draw на RX-PDU — ровно та же последовательность RNG, что local в
 * gnb_rx_tick (RNG per-UE, порядок доставок тот же). */
static void ue_ul_phase_split(nr_model_t *model)
{
    nr_model_config_t *cfg = model->cfg;
    const int U = cfg->num_UEs;
    nr_link_hal_t *h = (nr_link_hal_t *)model->link_hal;
    if (h == NULL)
        nr_model_split_fatal("HAL not created");

    run_ue_jobs(model, U, ue_ul_output_job);

    for (int u = 0; u < U; u++) {
        ul_model_request_t *ue_data =
            (ul_model_request_t *)((void **)model->ul_data)[u];
        if (ue_data == NULL)
            continue;
        for (int g = 0; g < cfg->num_gNBs; g++) {
            const size_t idx = (size_t)g * (size_t)U + (size_t)u;
            int any_active_g = 0;
            for (int uu = 0; uu < U; uu++)
                if (model->link_active[(size_t)g * (size_t)U + (size_t)uu]) {
                    any_active_g = 1;
                    break;
                }
            if (!model->link_delayed[idx] && !any_active_g)
                continue;

            /* UL loss: одно решение на RX-PDU на каждую доставку (g,u). */
            if (ue_data->ul_rng != NULL) {
                for (int p = 0; p < ue_data->nPDUs &&
                                p < NRMODEL_NR_MAX_UL_PDUS; p++)
                    if (ue_data->ul_req_body[p].PDUType ==
                        NR_MODEL_MAC_RX_IND_PDU)
                        ue_data->ul_req_body[p].tb_lost =
                            tb_is_lost(ue_data->ul_rng, ue_data->ul_bler) ? 1 : 0;
            }
            ue_data->ue_crnti = nr_model_ue_rnti(model, g, u);
            nr_model_ul_stamp_cc(model, g, u, ue_data);
            const int len =
                nr_codec_pack_ul(ue_data, model->wire, NR_SPLIT_WIRE_CAP);
            if (len < 0)
                nr_model_split_fatal("pack UL (wire buffer too small?)");
            const uint64_t due =
                model->tick + (uint64_t)model->link_delay[idx];
            if (h->send(h->ctx, NR_HAL_UL, g, u, model->wire, (size_t)len,
                        due) != 0)
                nr_model_split_fatal("send UL");
        }
        nr_model_split_free_ul_payloads(ue_data);
        ue_data->ul_rng = NULL;
        nr_model_pool_free(model, &model->ul_pool, ue_data);
    }
}

/* UE: тик — ждём SYNC, применяем метаданные, DL+UL-фазы, инкременты. */
static void nr_model_tick_ue_split(nr_model_t *model)
{
    nr_link_hal_t *h = (nr_link_hal_t *)model->link_hal;
    if (h == NULL)
        nr_model_split_fatal("HAL not created");

    const int n = h->recv_block(h->ctx, NR_HAL_SYNC, 0, 0, model->sync_buf,
                                model->sync_buf_cap, UINT64_MAX,
                                model->split_timeout_ms);
    if (n <= 0)
        nr_model_split_fatal(n == 0 ? "SYNC wait timeout (gNB not responding)"
                                    : "SYNC receive error");

    nr_split_sync_hdr_t *hdr = (nr_split_sync_hdr_t *)model->sync_buf;
    const int n_g = model->cfg->num_gNBs;
    const int U = (model->cfg->num_UEs > 0) ? model->cfg->num_UEs : 1;
    if (hdr->magic != NR_SPLIT_SYNC_MAGIC ||
        hdr->version != NR_SPLIT_SYNC_VERSION ||
        hdr->num_gNB != (uint32_t)n_g || hdr->num_UE != (uint32_t)U ||
        (size_t)n < sizeof(*hdr) +
                        (size_t)n_g * (size_t)U * sizeof(nr_split_ue_sync_t))
        nr_model_split_fatal("corrupt/incompatible SYNC");

    const nr_split_ue_sync_t *ent = (const nr_split_ue_sync_t *)(hdr + 1);
    model->tick = hdr->tick;
    model->slot = (int)(model->tick % (uint64_t)model->slots_per_frame);
    model->frame =
        (int)((model->tick / (uint64_t)model->slots_per_frame) % 1024);
    model->elapsed_time_s = (double)model->tick * model->time_of_tick_s;

    /* RLC-метрики задержки — по игровому времени (как в общем префиксе). */
    time_average_set_sim_time((uint64_t)(model->elapsed_time_s * 1e6));

    for (int g = 0; g < n_g; g++) {
        for (int u = 0; u < U; u++) {
            const size_t idx = (size_t)g * (size_t)U + (size_t)u;
            const nr_split_ue_sync_t *e = &ent[idx];
            model->link_delay[idx] = (uint16_t)e->delay_slots;
            model->link_rtt_ms[idx] = e->rtt_ms;
            model->ue_cc[idx] = e->cc;
            model->ue_dl_bler[idx] = e->dl_bler;
            model->ue_ul_bler[idx] = e->ul_bler;
            nr_ue_t *UE = model->UEs[u];
            if (UE == NULL || UE->stack.mac == NULL)
                continue;
            UE->stack.mac->dl_bler = e->dl_bler;
            UE->stack.mac->ul_bler = e->ul_bler;
            /* Адаптация таймеров RLC AM: только delayed-линки и в порядке g —
             * ровно как общий префикс local. */
            if (model->link_delayed[idx] && UE->stack.rlc != NULL)
                nr_rlc_adapt_am_timers(UE->stack.rlc, e->rtt_ms);
        }
    }

    ue_dl_phase_split(model);
    ue_ul_phase_split(model);

    for (int u = 0; u < U; u++) {
        nr_ue_t *UE = model->UEs[u];
        if (UE == NULL)
            continue;
        UE->slot_tx = (UE->slot_tx + 1) % model->slots_per_frame;
        if (UE->slot_tx == 0)
            UE->frame_tx = (UE->frame_tx + 1) % 1024;
    }
    ++model->tick;
    model->elapsed_time_s += model->time_of_tick_s;
}

/* split UE-роль: RLF-нотификация (rlf_notify в UE-стеке) уходит на gNB сразу
 * через HAL (dir=NR_HAL_CTRL). Вызывается из UE-стека (в т.ч. из UE-воркера),
 * HAL.send под мьютексом. Без этого local освобождал бы контекст UE по RLF, а
 * split — нет (расхождение счётчиков). */
#define NR_SPLIT_CTRL_MAGIC 0x4e534354u /* "NSCT" */
typedef struct {
    uint32_t magic;
    uint32_t rnti;
    uint32_t g;
} nr_split_ctrl_msg_t;

static void nr_model_split_rlf_notify(int rnti, void *ctx)
{
    nr_model_t *model = (nr_model_t *)ctx;
    if (model == NULL || model->link_hal == NULL || model->cfg == NULL)
        return;
    int g = 0;
    if (model->UEs != NULL && model->link_active != NULL) {
        const int U = (model->cfg->num_UEs > 0) ? model->cfg->num_UEs : 1;
        for (int u = 0; u < U; u++) {
            nr_ue_t *UE = model->UEs[u];
            if (UE == NULL || UE->stack.mac == NULL ||
                (int)UE->stack.mac->crnti != rnti)
                continue;
            for (int gg = 0; gg < model->cfg->num_gNBs; gg++)
                if (model->link_active[(size_t)gg * (size_t)U + (size_t)u]) {
                    g = gg;
                    break;
                }
            break;
        }
    }
    nr_split_ctrl_msg_t msg = { NR_SPLIT_CTRL_MAGIC, (uint32_t)rnti, (uint32_t)g };
    nr_link_hal_t *h = (nr_link_hal_t *)model->link_hal;
    (void)h->send(h->ctx, NR_HAL_CTRL, 0, 0, &msg, sizeof(msg), model->tick);
}

/* split gNB-роль: забрать накопленные control-сообщения (RLF) ДО DL-фазы тика —
 * так отложенная очередь gNB обрабатывается на следующем тике, как в local,
 * где её разбирает nr_mac_update_timers() в начале gNB-тика. */
static void nr_model_split_drain_ctrl(nr_model_t *model)
{
    nr_link_hal_t *h = (nr_link_hal_t *)model->link_hal;
    if (h == NULL || model->cfg == NULL || model->gNBs == NULL)
        return;
    for (;;) {
        nr_split_ctrl_msg_t msg;
        int n = h->recv(h->ctx, NR_HAL_CTRL, 0, 0, &msg, sizeof(msg), model->tick);
        if (n <= 0)
            break;
        if (n != (int)sizeof(msg) || msg.magic != NR_SPLIT_CTRL_MAGIC)
            continue;
        int g = (int)msg.g;
        if (g < 0 || g >= model->cfg->num_gNBs || model->gNBs[g] == NULL)
            g = 0;
        if (g < model->cfg->num_gNBs && model->gNBs[g] != NULL &&
            model->gNBs[g]->stack.mac != NULL)
            nr_mac_gnb_ue_rlf((int)msg.rnti, model->gNBs[g]->stack.mac);
    }
}

static void nr_model_tick_gnb_split(nr_model_t *model)
{
    nr_model_split_drain_ctrl(model);
    nr_model_tick_prefix(model);
    nr_model_tick_sched(model);
    gnb_dl_phase_split(model);
    nr_model_split_sync_send(model);
    gnb_ul_phase_split(model);
    nr_model_tick_tail(model);
}

void nr_model_tick(nr_model_t *model)
{
    if (model == NULL) {
        LOG_E(NR_MODEL, "empty model in tick\n");
        return;
    }
    if (model->role == NR_MODEL_ROLE_UE) {
        nr_model_tick_ue_split(model);
        return;
    }
    if (model->role == NR_MODEL_ROLE_GNB) {
        nr_model_tick_gnb_split(model);
        return;
    }
    nr_model_tick_prefix(model);
    nr_model_tick_sched(model);
    if (model->pipe_enabled) {
        /* gNB phases on this thread, UE phases on the persistent UE thread,
         * for the same slot. Publish the generation, run the gNB side, then
         * wait for the UE side. The delay queue decouples the two sides. */
        int gen = ++model->pipe_gen;
        __atomic_store_n(&model->pipe_gen, gen, __ATOMIC_RELEASE);
        gnb_dl_phase(model);
        gnb_ul_phase(model);
        while (__atomic_load_n(&model->pipe_done, __ATOMIC_ACQUIRE) != gen)
            sched_yield();
        /* Envelope free on the allocator side (gNB), after the UE phase. */
        dl_flush_pending(model);
    } else {
        model->dl_tick(model);
        model->ul_tick(model);
    }
    nr_model_tick_tail(model);
}
