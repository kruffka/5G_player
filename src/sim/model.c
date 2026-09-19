#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include "thread-pool.h"
#include "task_ans.h"
#include "gui/gui.h"
#include "config.h"
#include "model.h"
#include "stack/mac_nr/resource_grid_if.h"
#include "ntn_channel.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "stack/mac_nr/NR_MAC_gNB/mac_proto.h" /* find_nr_UE() */

/* Description of one per-UE job submitted to the thread pool. Kept at the top
 * so both nr_model_init() and the worker helpers below can refer to it. */
typedef struct nr_model_ue_job_s {
    nr_model_t *model;    /* back-ref to the model               */
    int         u;         /* UE index = write slot (ue_id)       */
    task_ans_t *ans;       /* tick barrier handed to every worker */
} ue_job_desc_t;

/* NTN MAC delay path (no PHY):
 * NR_Sched_Rsp_t is huge (>1MB). Delay queues store only pointers (envelope*
 * / ul_model_request_t*), never full PDU copies. Static delay is FIFO by
 * absolute slot index — non-blocking, O(1) push/pop per link. */

static void nr_model_dl_tick_mac(nr_model_t *model);
static void nr_model_ul_tick_mac(nr_model_t *model);
static void nr_model_dl_tick_phy(nr_model_t *model);
static void nr_model_ul_tick_phy(nr_model_t *model);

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

/* Публикация SINR/BLER UE в gNB: счётчики для таблицы "[UE radio quality + RLC delay]"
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
        nr_ue_t *UE = model->UEs[u];
        if (!UE || !UE->stack.mac)
            continue;

        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ch->is_active)
                continue;
            nr_gnb_t *gNB = model->gNBs[g];

            /* Наклонная дальность: уже вычисляется MAC NTN-линком (мс), либо
             * (для PHY-режима) распространяется через ntn_link_t. */
            const double d_m = ch->mac_link.active ? ch->mac_link.distance_m
                                                   : ch->dl.cur_distance_m;

            /* Статика: SINR/BLER из конфига (не пересчитываются). Динамика:
             * пересчёт по орбите ниже. */
            double sinr_dl_db = cm->sinr_dl_db;
            double sinr_ul_db = cm->sinr_ul_db;
            double dl_bler = UE->stack.mac->dl_bler;
            double ul_bler = UE->stack.mac->ul_bler;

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
                        find_nr_UE(&gNB->stack.mac->UE_info, UE->stack.mac->crnti);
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
                dl_bler = nr_channel_bler_fast_mcs(sinr_dl_db, mcs_dl_for_bler, true);
                ul_bler = nr_channel_bler_fast_mcs(sinr_ul_db, mcs_ul_for_bler, true);
                UE->stack.mac->dl_bler = dl_bler;
                UE->stack.mac->ul_bler = ul_bler;
            }

            /* Пробрасываем BLER канала в планировщик gNB (для статики это
             * значение из UE-side MAC, заданное при инициализации конфигом). */
            if (gNB->stack.mac) {
                NR_UE_info_t *nrUE =
                    find_nr_UE(&gNB->stack.mac->UE_info, UE->stack.mac->crnti);
                if (nrUE) {
                    nrUE->UE_sched_ctrl.channel_bler_dl = dl_bler;
                    nrUE->UE_sched_ctrl.channel_bler_ul = ul_bler;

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

/* Empty DL slot without wiping the whole NR_Sched_Rsp_t (~1MB+). */
static inline void nr_sched_rsp_clear_counts(NR_Sched_Rsp_t *rsp, int frame, int slot)
{
    rsp->frame = frame;
    rsp->slot = slot;
    rsp->DL_req.SFN = frame;
    rsp->DL_req.Slot = slot;
    rsp->DL_req.dl_tti_request_body.nPDUs = 0;
    rsp->DL_req.dl_tti_request_body.nGroup = 0;
    rsp->UL_dci_req.SFN = frame;
    rsp->UL_dci_req.Slot = slot;
    rsp->UL_dci_req.numPdus = 0;
    rsp->UL_tti_req.SFN = frame;
    rsp->UL_tti_req.Slot = slot;
    rsp->UL_tti_req.n_pdus = 0;
    rsp->TX_req.SFN = frame;
    rsp->TX_req.Slot = slot;
    rsp->TX_req.Number_of_PDUs = 0;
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
    print_config(model->cfg);

    nr_model_config_t *cfg = model->cfg;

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

    model->gNBs = calloc(cfg->num_gNBs, sizeof(nr_gnb_t*));
    if (model->gNBs == NULL) {
        LOG_E(NR_MODEL, "model->gNBs error calloc\n");
        nr_model_deinit(model);
        return NULL;
    }
    for (int i = 0; i < cfg->num_gNBs; i++) {
        model->gNBs[i] = nr_gnb_app_init(&cfg->gNBs[i]);
        if (model->gNBs[i] == NULL) {
            LOG_E(NR_MODEL, "model->gNBs[%d] error init\n", i);
            nr_model_deinit(model);
            return NULL;
        }
    }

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

    model->UEs = calloc(cfg->num_UEs, sizeof(*model->UEs));
    if (model->UEs == NULL) {
        LOG_E(NR_MODEL, "model->UEs error calloc\n");
        nr_model_deinit(model);
        return NULL;
    }
    for (int i = 0; i < cfg->num_UEs; i++) {
        model->UEs[i] = nr_ue_app_init(&cfg->UEs[i]);
        if (model->UEs[i] == NULL) {
            LOG_E(NR_MODEL, "model->UEs[%d] error init\n", i);
            nr_model_deinit(model);
            return NULL;
        }
    }

    /* RLF wiring: UE не может сам сообщить gNB о потере линка по радио (линка
     * ведь нет), поэтому при объявлении RLF UE через mac->rlf_notify() кладёт
     * свой C-RNTI в отложенную очередь релиза gNB — иначе старый контекст UE
     * навсегда остаётся в connected_ue_list у gNB (утечка контекстов при
     * перерегистрации). Связываем UE с его gNB по cell_id. */
    for (int i = 0; i < cfg->num_UEs; i++) {
        nr_ue_t *UE = model->UEs[i];
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_gnb_t *gNB = model->gNBs[g];
            if (gNB->cell_id != UE->cell_id)
                continue;
            UE->stack.mac->serving_gnb_mac = gNB->stack.mac;
            UE->stack.mac->rlf_notify = nr_mac_gnb_ue_rlf;
            /* Пробрасываем gNB-опцию disable_rlf на UE: от неё зависит
             * поведение UE при исчерпании попыток преамбулы (RA problem). */
            UE->stack.mac->disable_rlf =
                gNB->stack.mac->mac_config ? gNB->stack.mac->mac_config->disable_rlf : false;
            break;
        }
    }


    model->slots_per_frame = model->gNBs[0]->stack.mac->frame_structure.numb_slots_frame;
    model->time_of_tick_s = 0.001f / (1 << model->cfg->gNBs[0].mac->numerology);
    model->elapsed_time_s = 0;
    model->step_size = model->time_of_tick_s;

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
    bool model_phy_mode = (model->gNBs[0]->stack.phy != NULL);
    for (int j = 0; j < cfg->num_UEs; j++) {
        nr_ue_t *UE = model->UEs[j];
        if (!model_phy_mode && UE->stack.phy) {
            LOG_W(NR_MODEL,
                  "UE %d has phy_config but gNB 0 runs MAC-only pipeline: "
                  "disabling UE PHY stack (use MAC UL path instead)\n", j);
            UE->stack.phy = NULL;
        }
    }

    if (model->gNBs[0]->stack.phy) {
        model->dl_tick = nr_model_dl_tick_phy;
        model->ul_tick = nr_model_ul_tick_phy;
    } else if (model->gNBs[0]->stack.mac) {
        model->dl_tick = nr_model_dl_tick_mac;
        model->ul_tick = nr_model_ul_tick_mac;
    }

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
            if (model->gNBs[i]->cell_id != model->UEs[j]->cell_id) {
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

            if (model->UEs[j]->stack.phy) {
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
                                           NR_CHANNEL_DEFAULT_EIRP_DBM,
                                           NR_CHANNEL_DEFAULT_GRX_DB,
                                           cfg->UEs[j].latitude,
                                           cfg->UEs[j].longitude,
                                           0.0);
                    }
                } else if (model->gNBs[i]->stack.mac && model->UEs[j]->stack.mac && mode > 0) {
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

                    model->gNBs[i]->stack.mac->cellSpecificKoffset_slots = ch->mac_link.delay_slots;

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
                                       NR_CHANNEL_DEFAULT_EIRP_DBM,
                                       NR_CHANNEL_DEFAULT_GRX_DB,
                                       cfg->UEs[j].latitude,
                                       cfg->UEs[j].longitude,
                                       0.0 /* UE на поверхности */);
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

    model->fast_mac_mode = false;
    const char *fast_mac_env = getenv("SIM_FAST_MAC");
    if (fast_mac_env && fast_mac_env[0] == '1') {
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
     * last UE has consumed the delayed envelope. */
    {
        int max_delay = 0;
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
        if (memory_pool_init(&model->ul_pool, sizeof(ul_model_request_t), ul_items) != 0) {
            fprintf(stderr, "Failed to initialize ul pool\n");
            nr_model_deinit(model);
            return NULL;
        }

        printf("Memory pools: rsp_blocks=%zu env=%zu ul_req=%zu (max_delay=%d, rsp_item=%zu)\n",
               dl_items, env_items, ul_items, max_delay, main_item_size);
    }

    /* ------------------------------------------------------------------
     * Thread-pool for UE-parallel processing. Created once at startup and
     * torn down in nr_model_deinit(). Thread count: SIM_UE_THREADS env var,
     * defaulting to host cores (capped to the number of UEs and 32).
     * ------------------------------------------------------------------ */
    {
        const int n_ue = (cfg->num_UEs > 0) ? cfg->num_UEs : 1;

        int nthreads = 1;
        const char *env = getenv("SIM_UE_THREADS");
        if (env && env[0] != '\0') {
            nthreads = atoi(env);
        } else {
            long nc = sysconf(_SC_NPROCESSORS_ONLN);
            nthreads = (nc > 0) ? (int)nc : 2;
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

    return model;
}

void nr_model_deinit(nr_model_t *model) {
    if (model == NULL)
        return;

    free(model->mac_dl_scratch);
    model->mac_dl_scratch = NULL;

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
    task_ans_t *ans  = (task_ans_t *)model->ue_ans;
    ue_job_desc_t *jobs = (ue_job_desc_t *)model->ue_jobs;

    int cap = (count < model->ue_jobs_cap) ? count : model->ue_jobs_cap;

    if (cap == 1) {
        ue_job_desc_t *jdcur = &jobs[0];
        jdcur->model = model;
        jdcur->u = 0;
        jdcur->ans = NULL;
        fn(jdcur);
        return;
    }

    /* Barrier round for THIS tick. join_task_ans() below blocks until the
     * last job called completed_task_ans(). */
    init_task_ans(ans, cap);

    for (int j = 0; j < cap; j++) {
        ue_job_desc_t *jdcur = &jobs[j];
        jdcur->model = model;
        jdcur->u     = j;
        jdcur->ans   = ans;
        task_t t = {.func = fn, .args = jdcur};
        pushTpool(pool, t);
    }

    /* Wait for ALL UEs of this TTI -> tick barrier. */
    join_task_ans(ans);
}

/* Worker: DL delivery to a single UE (per TTI). Extracted from the body of
 * the old `for (u...) for (g...)` delivery loop. Each UE only touches its own
 * mac-RX state and its own channel[g][u].mac_link. */
static void ue_dl_delivery_job(void *arg)
{
    ue_job_desc_t *job  = (ue_job_desc_t *)arg;
    nr_model_t   *model = job->model;
    int            u    = job->u;

    nr_model_config_t *cfg = model->cfg;
    nr_ue_t *UE = model->UEs[u];
    const int frame = model->frame;
    const int slot  = model->slot;

    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_channel_t *ch = &model->channel[g][u];
        if (!ntn_mac_link_active(&ch->mac_link))
            continue;

        nr_model_dl_envelope_t *env = NULL;
        if (ntn_mac_dl_pop(&ch->mac_link, model->tick, &env) && env && env->rsp) {
            NR_Sched_Rsp_t *rsp = env->rsp;
            rsp->frame           = frame;
            rsp->slot            = slot;
            rsp->DL_req.SFN      = frame;
            rsp->DL_req.Slot     = slot;
            rsp->UL_dci_req.SFN  = frame;
            rsp->UL_dci_req.Slot = slot;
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
    }
    if (job->ans)
        completed_task_ans(job->ans);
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
    int            u    = jd->u;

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

    if (jd->ans)
        completed_task_ans(jd->ans);
}

static void nr_model_dl_tick_mac(nr_model_t *model) {
    if (!model->channel) return;

    nr_model_config_t *cfg = model->cfg;
    int slot = model->slot;
    int frame = model->frame;
    bool ue_has_active_channel[cfg->num_UEs];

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
                ntn_mac_dl_push(&ch->mac_link, &env, model->tick);
                continue;
            }

            if (!ue_has_active_channel[u]) continue;
            ue_rx_tick((void *)UE, gnb_data);
        }

        if (n_subs == 0)
            nr_model_pool_free(model, &model->pool, gnb_data);
    }

    /* Deliver delayed DL. One job per UE: each UE only reads its own channel
     * column and writes its own Rx state, so the per-UE work is independent.
     * run_ue_jobs() blocks here on the tick barrier until ALL UEs consumed
     * their delayed envelope for this slot before the next tick may start. */
    run_ue_jobs(model, cfg->num_UEs, ue_dl_delivery_job);

    /* After the barrier no worker touches the shared envelopes anymore, so it
     * is now safe to free those whose ref-count reached 0 (recorded by the
     * last subscriber). */
    for (int i = 0; i < model->pending_free_n; i++) {
        nr_model_dl_envelope_t *env =
            ((nr_model_dl_envelope_t **)model->pending_free)[i];
        nr_model_pool_free(model, &model->pool, env->rsp);
        nr_model_pool_free(model, &model->env_pool, env);
    }
    model->pending_free_n = 0;
}

static void nr_model_ul_tick_mac(nr_model_t *model) {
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
                ntn_mac_ul_push(&ch->mac_link, &ue_data, model->tick);
                delayed = true;
                continue;
            }

            if (!gnb_has_active_channel[g]) continue;
            gnb_rx_tick(model->gNBs[g], ue_data);
        }

        if (!delayed)
            nr_model_pool_free(model, &model->ul_pool, ue_data);
        /* If delayed, ownership moves with the queue pointer; free on pop. */
    }

    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ntn_mac_link_active(&ch->mac_link)) continue;

            ul_model_request_t *req = NULL;
            if (ntn_mac_ul_pop(&ch->mac_link, model->tick, &req) && req) {
                /* Internal uci_list must point into this request object. */
                for (int p = 0; p < req->nPDUs; p++) {
                    if (req->ul_req_body[p].PDUType == NR_MODEL_MAC_UCI_IND_PDU)
                        req->ul_req_body[p].uci_ind.uci_list = &req->uci_list_pdu[0];
                }
                req->SFN = gNB->frame_rx;
                req->Slot = gNB->slot_rx;
                gnb_rx_tick(gNB, req);
                nr_model_pool_free(model, &model->ul_pool, req);
            } else {
                /* Warmup / empty UL: tiny stack object, no heap memset of large PDUs. */
                ul_model_request_t empty;
                empty.header = NRMODEL_MAGIC;
                empty.nPDUs = 0;
                empty.SFN = gNB->frame_rx;
                empty.Slot = gNB->slot_rx;
                gnb_rx_tick(gNB, &empty);
            }
        }

        gNB->slot_rx = (gNB->slot_rx + 1) % model->slots_per_frame;
        if (gNB->slot_rx == 0)
            gNB->frame_rx = (gNB->frame_rx + 1) % 1024;
    }
}

static void nr_model_tick_mac_fast_single(nr_model_t *model)
{
    nr_gnb_t *gNB = model->gNBs[0];
    nr_ue_t *UE = model->UEs[0];
    nr_channel_t *ch = &model->channel[0][0];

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
        if (ntn_mac_dl_pop(&ch->mac_link, model->tick, &ready) && ready && ready->rsp) {
            ready->rsp->frame = model->frame;
            ready->rsp->slot = model->slot;
            ready->rsp->DL_req.SFN = model->frame;
            ready->rsp->DL_req.Slot = model->slot;
            ready->rsp->UL_dci_req.SFN = model->frame;
            ready->rsp->UL_dci_req.Slot = model->slot;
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
        gnb_rx_tick(gNB, ul_data);
        nr_model_pool_free(model, &model->ul_pool, ul_data);
    } else {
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
                .Slot = gNB->slot_rx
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

void nr_model_tick(nr_model_t *model) {
    if (model == NULL) {
        LOG_E(NR_MODEL, "empty model in tick\n");
        return;
    }

    double time_sec = model->elapsed_time_s;

    /* RLC-метрики задержки (E[D], D95, HOL) используют time_average_now():
     * переводим его на игровое время, иначе они измерялись бы по реальным
     * часам и зависели от скорости CPU. */
    time_average_set_sim_time((uint64_t)(time_sec * 1e6));

    for (int g = 0; g < model->cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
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
                        model->gNBs[g]->stack.mac->cellSpecificKoffset_slots = ml->delay_slots;
                        /* per-UE: та же задержка в контексте конкретного UE,
                         * чтобы HARQ-фидбек и таймеры RA этой UE выравнивались
                         * по её собственной задержке, а не по последней
                         * обновлённой в цикле. */
                        if (model->UEs[u]->stack.mac) {
                            NR_UE_info_t *nrUE = find_nr_UE(
                                &model->gNBs[g]->stack.mac->UE_info,
                                model->UEs[u]->stack.mac->crnti);
                            if (nrUE)
                                nrUE->UE_sched_ctrl.ntn_koffset_slots = ml->delay_slots;
                        }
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
                if (model->UEs[u]->stack.rlc)
                    nr_rlc_adapt_am_timers(model->UEs[u]->stack.rlc, rtt_ms);
                if (gNB->stack.mac && model->UEs[u]->stack.mac) {
                    NR_UE_info_t *nrUE =
                        find_nr_UE(&gNB->stack.mac->UE_info,
                                   model->UEs[u]->stack.mac->crnti);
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

    model->slot = model->tick % model->slots_per_frame;
    model->frame = (model->tick / model->slots_per_frame) % 1024;

    /* mac2mac TB/slot loss simulation: пересчёт SINR/BLER раз в N слотов
     * для UE в динамическом режиме (channel_model.static == false). */
    nr_model_recompute_channel_bler(model);

    model->dl_tick(model);
    model->ul_tick(model);
    

    for (int g = 0; g < model->cfg->num_gNBs; g++) {        
        nr_gnb_t *gNB = model->gNBs[g];
        gNB->slot_tx = (gNB->slot_tx + 1) % model->slots_per_frame;
        if (gNB->slot_tx == 0) {
            gNB->frame_tx = (gNB->frame_tx + 1) % 1024;
        }
        
    }

    for (int u = 0; u < model->cfg->num_UEs; u++) {        
        nr_ue_t *UE = model->UEs[u];
        UE->slot_tx = (UE->slot_tx + 1) % model->slots_per_frame;
        if (UE->slot_tx == 0) {
            UE->frame_tx = (UE->frame_tx + 1) % 1024;
        }
    }
    ++model->tick;
    model->elapsed_time_s += model->time_of_tick_s;
}