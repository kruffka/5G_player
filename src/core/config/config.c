#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "cJSON.h"
#include <stdbool.h>
#include <sys/stat.h>

static void parse_serving_cell_config(cJSON* scc_json, NRconfig_servingCellConfigCommon_t* scc);

bool is_valid_file_path(const char *path) {
    if (!path || !*path) {
        LOG_E(CONFIG, "Empty filepath\n");
        return false;
    }
    
    struct stat path_stat;
    if (stat(path, &path_stat) != 0) {
        LOG_E(CONFIG, "No such file or directory: '%s'\n", path);
        return false;
    }
    
    if (S_ISDIR(path_stat.st_mode)) {
        LOG_E(CONFIG, "This is not a file: '%s'\n", path);
        return false;
    }
    
    return true;
}

void free_rlc_config(rlc_config_t *config, int num_UEs) {
    for (int i = 0; i < num_UEs; i++) {
        for (int j = 0; j < MAX_SRBS_PER_INST; j++) {
            if (config[i].srb[j]) free(config[i].srb[j]);
        }
        for (int j = 0; j < MAX_DRBS_PER_INST; j++) {
            if (config[i].drb[j]) free(config[i].drb[j]);
        }
    }
}

rlc_mode_e parse_rlc_mode(const cJSON *mode_item) {
    if (mode_item == NULL || !cJSON_IsString(mode_item)) {
        return RLC_MODE_UM;
    }
    const char *mode_str = mode_item->valuestring;
    
    if (strcmp(mode_str, "AM") == 0) {
        return RLC_MODE_AM;
    } else if (strcmp(mode_str, "UM") == 0) {
        return RLC_MODE_UM;
    } else if (strcmp(mode_str, "TM") == 0) {
        return RLC_MODE_TM;
    } else {
        LOG_E(CONFIG, "Unknown RLC mode: %s\n", mode_str);
        return RLC_MODE_UM;
    }
}

/* traffic_mode генератора трафика RLC: принимаем и число (0..4), и строку.
 * Раньше поле ошибочно разбиралось parse_rlc_mode() (это строковый парсер
 * "AM"/"UM"/"TM"): для числового значения он возвращал RLC_MODE_UM, а
 * RLC_MODE_UM == TRAFFIC_FULL_LOAD == 1, поэтому любое значение в конфиге
 * молча превращалось в full buffer. */
static traffic_mode_t parse_traffic_mode(const cJSON *item) {
    if (item == NULL)
        return TRAFFIC_OFF;
    if (cJSON_IsNumber(item)) {
        int v = item->valueint;
        if (v < TRAFFIC_OFF || v > TRAFFIC_ONOFF)
            v = TRAFFIC_OFF;
        return (traffic_mode_t)v;
    }
    if (cJSON_IsString(item)) {
        const char *s = item->valuestring;
        if (strcmp(s, "off") == 0)            return TRAFFIC_OFF;
        if (strcmp(s, "full") == 0)           return TRAFFIC_FULL_LOAD;
        if (strcmp(s, "full_load") == 0)      return TRAFFIC_FULL_LOAD;
        if (strcmp(s, "poisson") == 0)        return TRAFFIC_POISSON;
        if (strcmp(s, "pareto") == 0)         return TRAFFIC_POISSON_PARETO;
        if (strcmp(s, "poisson_pareto") == 0) return TRAFFIC_POISSON_PARETO;
        if (strcmp(s, "cbr") == 0)            return TRAFFIC_CBR;
        if (strcmp(s, "onoff") == 0)          return TRAFFIC_ONOFF;
        if (strcmp(s, "on_off") == 0)         return TRAFFIC_ONOFF;
        LOG_E(CONFIG, "Unknown traffic_mode: %s\n", s);
    }
    return TRAFFIC_OFF;
}

/* Вспомогательный доступ к опциональному int-полю JSON (default, если нет). */
static int opt_int(cJSON *obj, const char *key, int deflt) {
    cJSON *j = obj ? cJSON_GetObjectItem(obj, key) : NULL;
    if (j && cJSON_IsNumber(j))
        return j->valueint;
    return deflt;
}

static double opt_double(cJSON *obj, const char *key, double deflt) {
    cJSON *j = obj ? cJSON_GetObjectItem(obj, key) : NULL;
    if (j && cJSON_IsNumber(j))
        return j->valuedouble;
    return deflt;
}

/* Обязательное поле конфига: отсутствие/неверный тип раньше давало разыменование
 * NULL (segfault) без объяснения. Теперь — понятная ошибка с контекстом и
 * безопасный 0. Для валидных конфигов (все ключи на месте) поведение идентично
 * прежнему прямому доступу `->valueint`/`->valuedouble`. */
static int req_int(cJSON *obj, const char *key, const char *ctx) {
    cJSON *j = obj ? cJSON_GetObjectItem(obj, key) : NULL;
    if (!j || !cJSON_IsNumber(j)) {
        LOG_E(CONFIG, "config: missing/invalid int key \"%s\" (%s)\n", key, ctx);
        return 0;
    }
    return j->valueint;
}

static double req_double(cJSON *obj, const char *key, const char *ctx) {
    cJSON *j = obj ? cJSON_GetObjectItem(obj, key) : NULL;
    if (!j || !cJSON_IsNumber(j)) {
        LOG_E(CONFIG, "config: missing/invalid double key \"%s\" (%s)\n", key, ctx);
        return 0.0;
    }
    return j->valuedouble;
}

rlc_entity_conf_t* parse_rlc_entity(cJSON *entity_json) {
    rlc_entity_conf_t *entity = (rlc_entity_conf_t*)calloc(1, sizeof(rlc_entity_conf_t));
    if (!entity) return NULL;

    entity->mode = parse_rlc_mode(cJSON_GetObjectItem(entity_json, "mode"));
    entity->traffic_mode = parse_traffic_mode(cJSON_GetObjectItem(entity_json, "traffic_mode"));
    /* Параметры генератора трафика (опциональны, разумные дефолты). */
    entity->traffic_pkt_size     = opt_int(entity_json, "traffic_pkt_size", 1500);
    entity->traffic_pkt_size_min = opt_int(entity_json, "traffic_pkt_size_min", 100);
    entity->traffic_rate_pps     = opt_double(entity_json, "traffic_rate_pps", 1000.0);
    entity->traffic_pareto_alpha = opt_double(entity_json, "traffic_pareto_alpha", 1.5);
    /* ON/OFF источник (см. TRAFFIC_ONOFF). */
    entity->traffic_on_mean_ms   = opt_double(entity_json, "traffic_on_mean_ms", 200.0);
    entity->traffic_off_mean_ms  = opt_double(entity_json, "traffic_off_mean_ms", 400.0);
    entity->traffic_on_ratio     = opt_double(entity_json, "traffic_on_ratio", 0.0);
    /* Парето-фазы ON/OFF (немарковский источник): 0 (по умолчанию) —
     * экспоненциальные фазы. Требуется α > 1 (иначе у Парето нет конечного
     * среднего), поэтому значения ≤ 1 трактуются как «выключено». */
    entity->traffic_onoff_pareto_alpha =
        opt_double(entity_json, "traffic_onoff_pareto_alpha", 0.0);
    switch (entity->mode) {
        case RLC_MODE_AM: {
            /* t_status_prohibit может быть строкой "infinity" (TS 38.331) —
             * запрет STATUS не истекает: отчёты только в ответ на poll. */
            cJSON *sp = cJSON_GetObjectItem(entity_json, "t_status_prohibit");
            if (sp && cJSON_IsString(sp) && sp->valuestring &&
                (strcmp(sp->valuestring, "infinity") == 0 ||
                 strcmp(sp->valuestring, "inf") == 0))
                entity->t_status_prohibit = NR_RLC_T_STATUS_PROHIBIT_INFINITY;
            else
                entity->t_status_prohibit = sp ? sp->valueint
                                               : NR_RLC_T_STATUS_PROHIBIT_INFINITY;
            entity->t_poll_retransmit = req_int(entity_json, "t_poll_retransmit", "rlc_entity");
            entity->poll_pdu = req_int(entity_json, "poll_pdu", "rlc_entity");
            entity->poll_byte = req_int(entity_json, "poll_byte", "rlc_entity");
            entity->max_retx_threshold = req_int(entity_json, "max_retx_threshold", "rlc_entity");
        } // fallthrough
        case RLC_MODE_UM:
            entity->t_reassembly = req_int(entity_json, "t_reassembly", "rlc_entity");
            entity->sn_field_length = req_int(entity_json, "sn_field_length", "rlc_entity");
            entity->rx_maxsize = req_int(entity_json, "rx_maxsize", "rlc_entity");
            // fallthrough
        case RLC_MODE_TM:
            entity->tx_maxsize = req_int(entity_json, "tx_maxsize", "rlc_entity");
            break;
        default:
            break;
    }

    /* Динамические таймеры RLC AM — опционально, по умолчанию выключено.
     * alpha (t_SP = alpha*RTT) — параметр модели: по умолчанию 0.1
     * (частый STATUS), допустимый диапазон [0; 1]. */
    cJSON *dyn = cJSON_GetObjectItem(entity_json, "dynamic_timers");
    entity->dynamic_timers = (dyn && cJSON_IsTrue(dyn));
    entity->status_prohibit_alpha = opt_double(entity_json, "status_prohibit_alpha", 0.1);
    if (entity->status_prohibit_alpha < 0.0) entity->status_prohibit_alpha = 0.0;
    if (entity->status_prohibit_alpha > 1.0) entity->status_prohibit_alpha = 1.0;
    /* Порог «пренебрежимого» запрета: ниже него t_StatusProhibit квантуется
     * в 0 («запрет снят»), иначе — вверх к сетке TS 38.331. */
    entity->status_prohibit_zero_band_ms =
        opt_double(entity_json, "status_prohibit_zero_band_ms", 1.0);
    if (entity->status_prohibit_zero_band_ms < 0.0)
        entity->status_prohibit_zero_band_ms = 0.0;
    /* Шаг квантования таймеров, мс: 0 = сетка TS 38.331 (5 мс),
     * > 0 = арифметическая сетка с этим шагом. */
    entity->timer_quantum_ms = opt_double(entity_json, "timer_quantum_ms", 0.0);
    if (entity->timer_quantum_ms < 0.0)
        entity->timer_quantum_ms = 0.0;
    /* Слагаемые формул адаптации (мс), см. rlc_config.h:
     *   t_SP = clamp(alpha * RTT, SP_min, SP_max);
     *   t_PR = clamp(RTT + t_SP + delta_pr_ms, PR_min, PR_max);
     *   t_RA = clamp(RTT + delta_ra_ms, RA_min, RA_max). */
    entity->delta_pr_ms = opt_double(entity_json, "delta_pr_ms", 5.0);
    entity->delta_ra_ms = opt_double(entity_json, "delta_ra_ms", 5.0);
    /* Источник RTT для адаптации: "ephemeris" (по умолчанию — модель считает
     * RTT из эфемерид/геопозиции) или "measured" (RLC измеряет сам, poll ->
     * STATUS). Число трактуется как индекс rlc_rtt_source_t. */
    entity->rtt_source = RLC_RTT_SRC_EPHEMERIS;
    cJSON *rtt_src = cJSON_GetObjectItem(entity_json, "rtt_source");
    if (rtt_src) {
        if (cJSON_IsString(rtt_src) && rtt_src->valuestring) {
            if (strcmp(rtt_src->valuestring, "measured") == 0 ||
                strcmp(rtt_src->valuestring, "linear") == 0 ||
                strcmp(rtt_src->valuestring, "MEASURED") == 0)
                entity->rtt_source = RLC_RTT_SRC_MEASURED;
        } else if (cJSON_IsNumber(rtt_src)) {
            entity->rtt_source = rtt_src->valueint ? RLC_RTT_SRC_MEASURED
                                                   : RLC_RTT_SRC_EPHEMERIS;
        }
    }
    /* Константа фидерного плеча 2·D_Sat-GW/c (мс); на измеренный RTT не влияет. */
    entity->rtt_offset_ms = opt_double(entity_json, "rtt_offset_ms", 0.0);
    if (entity->rtt_offset_ms < 0.0)
        entity->rtt_offset_ms = 0.0;
    /* Weight EWMA измеренного RTT: [0; 1], 1.0 = «последний замер». */
    entity->rtt_ewma_beta = opt_double(entity_json, "rtt_ewma_beta", 0.3);
    if (entity->rtt_ewma_beta < 0.0) entity->rtt_ewma_beta = 0.0;
    if (entity->rtt_ewma_beta > 1.0) entity->rtt_ewma_beta = 1.0;
    entity->t_reassembly_min       = opt_int(entity_json, "t_reassembly_min", -1);
    entity->t_reassembly_max       = opt_int(entity_json, "t_reassembly_max", -1);
    entity->t_poll_retransmit_min  = opt_int(entity_json, "t_poll_retransmit_min", -1);
    entity->t_poll_retransmit_max  = opt_int(entity_json, "t_poll_retransmit_max", -1);
    entity->t_status_prohibit_min  = opt_int(entity_json, "t_status_prohibit_min", -1);
    entity->t_status_prohibit_max  = opt_int(entity_json, "t_status_prohibit_max", -1);
    /* Потолок TX-очереди AM (байт): 0/отсутствие ключа = потолка нет, поведение
     * прежнее. См. rlc_entity_conf_t.tx_queue_cap_bytes в rlc_config.h. */
    entity->tx_queue_cap_bytes = opt_int(entity_json, "tx_queue_cap_bytes", 0);
    if (entity->tx_queue_cap_bytes < 0)
        entity->tx_queue_cap_bytes = 0;
    return entity;
}

rlc_config_t *parse_rlc_config(cJSON *rlc_config) {
    rlc_config_t *rlc = calloc(1, sizeof(rlc_config_t));
    if (rlc == NULL) {
        return NULL;
    }
    cJSON *seed = cJSON_GetObjectItem(rlc_config, "seed");
    if (seed)
        rlc->seed = (uint32_t)seed->valueint;
    cJSON *srb = cJSON_GetObjectItem(rlc_config, "srb");
    for (int s = 0; srb && s < MAX_SRBS_PER_INST; s++) {
        char buf[8];
        snprintf(buf, sizeof(buf), "%d", s);
        cJSON *srbx = cJSON_GetObjectItem(srb, buf);
        if (srbx) {
            rlc->srb[s] = parse_rlc_entity(srbx);
        }
    }
    cJSON *drb = cJSON_GetObjectItem(rlc_config, "drb");
    for (int d = 0; drb && d < MAX_DRBS_PER_INST; d++) {
        char buf[8];
        snprintf(buf, sizeof(buf), "%d", d);
        cJSON *drbx = cJSON_GetObjectItem(drb, buf);
        if (drbx) {
            rlc->drb[d] = parse_rlc_entity(drbx);
        }
    }
    return rlc;
}

phy_config_t *parse_phy_config(cJSON *phy_config)  {
  phy_config_t *phy = calloc(1, sizeof(phy_config_t));
  if (phy == NULL) {
    return NULL;
  }
#define PHY_GET_INT(nm, field, def) do { \
    cJSON *j_ = cJSON_GetObjectItem(phy_config, nm); \
    phy->field = (j_ && cJSON_IsNumber(j_)) ? j_->valueint : (def); } while (0)
#define PHY_GET_U64(nm, field, def) do { \
    cJSON *j_ = cJSON_GetObjectItem(phy_config, nm); \
    phy->field = (j_ && cJSON_IsNumber(j_)) ? (uint64_t)j_->valuedouble : (def); } while (0)
#define PHY_GET_DBL(nm, field, def) do { \
    cJSON *j_ = cJSON_GetObjectItem(phy_config, nm); \
    phy->field = (j_ && cJSON_IsNumber(j_)) ? j_->valuedouble : (def); } while (0)
  PHY_GET_INT("id", id, 0);
  PHY_GET_U64("downlink_frequency", downlink_frequency, 0);
  PHY_GET_U64("uplink_frequency", uplink_frequency, 0);
  PHY_GET_INT("numerology", numerology, 0);
  PHY_GET_INT("nr_band", nr_band, 0);
  PHY_GET_INT("tx_total_gain_dB", tx_total_gain_dB, 0);
  PHY_GET_INT("rx_total_gain_dB", rx_total_gain_dB, 0);
  PHY_GET_INT("max_ldpc_iterations", max_ldpc_iterations, 0);
  PHY_GET_INT("UE_scan_carrier", UE_scan_carrier, 0);
  PHY_GET_INT("UE_fo_compensation", UE_fo_compensation, 0);
  PHY_GET_DBL("initial_fo", initial_fo, 0.0);
  PHY_GET_INT("cont_fo_comp", cont_fo_comp, 0);
  PHY_GET_INT("nb_antennas_rx", nb_antennas_rx, 1);
  PHY_GET_INT("nb_antennas_tx", nb_antennas_tx, 1);
  PHY_GET_INT("N_RB_DL", N_RB_DL, 0);
  PHY_GET_INT("ssb_start_subcarrier", ssb_start_subcarrier, 0);
#undef PHY_GET_INT
#undef PHY_GET_U64
#undef PHY_GET_DBL
  return phy;
}

ue_mac_config_t *parse_ue_mac_config(cJSON *mac_config) {

    ue_mac_config_t *mac = calloc(1, sizeof(ue_mac_config_t));
    if (mac == NULL) {
        return NULL;
    }
    
    mac->dl_CarrierFreq = (uint64_t)req_double(mac_config, "dl_CarrierFreq", "ue_mac_config");
    mac->N_RB_DL = req_int(mac_config, "N_RB_DL", "ue_mac_config");
    mac->numerology = req_int(mac_config, "numerology", "ue_mac_config");

    /* Опциональная поддержка нескольких CC у UE:
     * component_carriers: [{dl_CarrierFreq, N_RB_DL}, ...] (CC0 = dl_CarrierFreq/N_RB_DL).
     * cc_index — сота (CC), к которой подключается UE (по умолчанию 0).
     * Раньше здесь был второй, идентичный разбор: он полностью перезаписывался
     * нижним блоком, поэтому удалён. */
    mac->num_cc = 1;
    mac->cc_index = 0;
    mac->dl_CarrierFreq_list[0] = mac->dl_CarrierFreq;
    mac->N_RB_DL_list[0] = mac->N_RB_DL;
    {
        cJSON *jcc = cJSON_GetObjectItem(mac_config, "component_carriers");
        if (jcc && cJSON_IsArray(jcc)) {
            int ncc = 0, idx = 0;
            cJSON *item = NULL;
            cJSON_ArrayForEach(item, jcc) {
                if (idx >= MAX_CC_CONFIG) break;
                if (!cJSON_IsObject(item)) { idx++; continue; }
                cJSON *jf = cJSON_GetObjectItem(item, "dl_CarrierFreq");
                cJSON *jb = cJSON_GetObjectItem(item, "N_RB_DL");
                if (jf && cJSON_IsNumber(jf))
                    mac->dl_CarrierFreq_list[idx] = (uint64_t)jf->valuedouble;
                if (jb && cJSON_IsNumber(jb))
                    mac->N_RB_DL_list[idx] = jb->valueint;
                idx++;
                ncc++;
            }
            if (ncc > 0)
                mac->num_cc = ncc;
        }
        cJSON *jidx = cJSON_GetObjectItem(mac_config, "cc_index");
        if (jidx && cJSON_IsNumber(jidx))
            mac->cc_index = jidx->valueint;
        if (mac->cc_index < 0 || mac->cc_index >= mac->num_cc)
            mac->cc_index = 0;
    }

    /* UE RLF watchdog (слоты без успешного DL до RLF/re-attach).
     * Опционально; 0/отсутствие = дефолт NR_UE_RLF_WATCHDOG_SLOTS. */
    {
        cJSON *jwd = cJSON_GetObjectItem(mac_config, "rlf_watchdog_slots");
        mac->rlf_watchdog_slots = (jwd && cJSON_IsNumber(jwd) && jwd->valueint > 0)
                                      ? jwd->valueint : 0;
    }

    return mac;
}
static int parse_ues_cfg(nr_model_config_t *config, cJSON *root) {
    
    cJSON *UEs = cJSON_GetObjectItem(root, "UEs");
    if (UEs) {
        config->num_UEs = cJSON_GetArraySize(UEs);
    } else {
        config->num_UEs = 0;
    }

    LOG_D(CONFIG, "num_UEs %d\n", config->num_UEs);

    config->UEs = calloc(config->num_UEs, sizeof(nr_ue_config_t));

    if (config->UEs == NULL) {
        free(config);
        LOG_E(CONFIG, "Error calloc UEs config\n");
        return -1;
    }

    for (int i = 0; i < config->num_UEs; i++) {
        cJSON *ue_item = cJSON_GetArrayItem(UEs, i);
        cJSON *ue_id = cJSON_GetObjectItem(ue_item, "ue_id");
        cJSON *cell_id = cJSON_GetObjectItem(ue_item, "cell_id");

        if (ue_id) {
            config->UEs[i].ue_id = ue_id->valueint;
        } else {
            config->UEs[i].ue_id = -1;
        }
        if (cell_id) {
            config->UEs[i].cell_id = cell_id->valueint;
        } else {
            config->UEs[i].cell_id = -1;
        }
        cJSON *latitude = cJSON_GetObjectItem(ue_item, "latitude");
        cJSON *longitude = cJSON_GetObjectItem(ue_item, "longitude");
        if (latitude) {
            config->UEs[i].latitude = latitude->valuedouble;
        } else {
            config->UEs[i].latitude = 0.0;
        }
        if (longitude) {
            config->UEs[i].longitude = longitude->valuedouble;
        } else {
            config->UEs[i].longitude = 0.0;
        }
        /* Б4: момент включения UE, мс. Ключа нет => 0 (включена с начала),
         * поведение прежнее. См. mac_config.discovery_report. */
        cJSON *on_ms = cJSON_GetObjectItem(ue_item, "on_ms");
        config->UEs[i].on_ms = (on_ms && cJSON_IsNumber(on_ms)) ? on_ms->valuedouble : 0.0;

        /* channel_model: статические/начальные SINR-BLER параметры для
         * симуляции потерь TB в mac2mac (см. src/sim/ntn_channel.h). */
        nr_channel_model_cfg_t *cm = &config->UEs[i].channel_model;
        memset(cm, 0, sizeof(*cm));
        cm->is_static = true;
        cm->sinr_dl_db = 15.0;
        cm->sinr_ul_db = 15.0;
        cm->seed = 0xC0FFEEu + (uint32_t)i;
        cm->mcs_dl = -1;  /* -1 = авто (MCS из scheduler), заменяется из JSON если задано */
        cm->mcs_ul = -1;
        cJSON *channel_model = cJSON_GetObjectItem(ue_item, "channel_model");
        if (channel_model) {
            cJSON *is_static = cJSON_GetObjectItem(channel_model, "static");
            if (is_static) cm->is_static = cJSON_IsTrue(is_static);

            cJSON *sinr_dl = cJSON_GetObjectItem(channel_model, "sinr_dl_db");
            if (sinr_dl) cm->sinr_dl_db = sinr_dl->valuedouble;
            cJSON *sinr_ul = cJSON_GetObjectItem(channel_model, "sinr_ul_db");
            if (sinr_ul) cm->sinr_ul_db = sinr_ul->valuedouble;

            cJSON *bler_dl = cJSON_GetObjectItem(channel_model, "bler_dl");
            if (bler_dl && !cJSON_IsNull(bler_dl)) {
                cm->has_bler_dl = true;
                cm->bler_dl = bler_dl->valuedouble;
            }
            cJSON *bler_ul = cJSON_GetObjectItem(channel_model, "bler_ul");
            if (bler_ul && !cJSON_IsNull(bler_ul)) {
                cm->has_bler_ul = true;
                cm->bler_ul = bler_ul->valuedouble;
            }

            cJSON *seed = cJSON_GetObjectItem(channel_model, "seed");
            if (seed) cm->seed = (uint32_t)seed->valueint;

            /* MCS для BLER: -1 = авто (scheduler берёт из ul_bler_stats.mcs),
             * >=0 = фиксированный MCS. Если поле не задано — по умолчанию -1
             * (autodetect), поведение идентично предыдущему (MCS-независимая
             * сигмоида). */
            cJSON *mcs_dl = cJSON_GetObjectItem(channel_model, "mcs_dl");
            if (mcs_dl && !cJSON_IsNull(mcs_dl))
                cm->mcs_dl = (int8_t)mcs_dl->valueint;
            cJSON *mcs_ul = cJSON_GetObjectItem(channel_model, "mcs_ul");
            if (mcs_ul && !cJSON_IsNull(mcs_ul))
                cm->mcs_ul = (int8_t)mcs_ul->valueint;

            /* Ф0-пилот: добавочные потери канала (сцинтилляция/затенение).
             * Дефолты: extra_loss_mode = 0 (off) => прежнее поведение. */
            cm->extra_loss_mode = 0;
            cm->sh_sigma0_db    = 1.0;
            cm->sh_exponent     = 0.5;
            cm->sh_tau_ms       = 100.0;
            cJSON *elm = cJSON_GetObjectItem(channel_model, "extra_loss_mode");
            if (elm && cJSON_IsString(elm) && elm->valuestring) {
                if (strcmp(elm->valuestring, "lognormal") == 0)    cm->extra_loss_mode = 1;
                else if (strcmp(elm->valuestring, "markov") == 0)  cm->extra_loss_mode = 2;
                else if (strcmp(elm->valuestring, "ntn_38_811") == 0) cm->extra_loss_mode = 3;
                else                                               cm->extra_loss_mode = 0;
            } else if (elm && cJSON_IsNumber(elm)) {
                cm->extra_loss_mode = (elm->valueint == 2) ? 2 : (elm->valueint != 0) ? 1 : 0;
            }
            /* Марковская цепь LOS/NLOS (только при extra_loss_mode == 2). */
            cm->mk_nlos_db       = 6.0;
            cm->mk_sigma_nlos_db = 0.0;
            cm->mk_mean_los_ms   = 2000.0;
            cm->mk_mean_nlos_ms  = 300.0;
            /* TR 38.811: среда, профиль NTN-TDL и длительности состояний. */
            cm->ntn_env          = 2;      /* по умолчанию suburban/rural */
            cm->ntn_tdl          = 0;      /* профиль A */
            cm->ntn_los_mean_ms  = 2000.0;
            cm->ntn_nlos_mean_ms = 300.0;
            cm->ntn_tap_tau_ms   = 5.0;
            cJSON *nenv = cJSON_GetObjectItem(channel_model, "ntn_env");
            if (nenv && cJSON_IsString(nenv) && nenv->valuestring) {
                if (strcmp(nenv->valuestring, "dense_urban") == 0)      cm->ntn_env = 0;
                else if (strcmp(nenv->valuestring, "urban") == 0)       cm->ntn_env = 1;
                else if (strcmp(nenv->valuestring, "suburban_rural") == 0) cm->ntn_env = 2;
            }
            cJSON *ntdl = cJSON_GetObjectItem(channel_model, "ntn_tdl");
            if (ntdl && cJSON_IsString(ntdl) && ntdl->valuestring) {
                const char c = ntdl->valuestring[0];
                if (c >= 'A' && c <= 'D') cm->ntn_tdl = c - 'A';
                else if (c >= 'a' && c <= 'd') cm->ntn_tdl = c - 'a';
            }
            cJSON *nlm = cJSON_GetObjectItem(channel_model, "ntn_los_mean_ms");
            if (nlm && cJSON_IsNumber(nlm)) cm->ntn_los_mean_ms = nlm->valuedouble;
            cJSON *nnm = cJSON_GetObjectItem(channel_model, "ntn_nlos_mean_ms");
            if (nnm && cJSON_IsNumber(nnm)) cm->ntn_nlos_mean_ms = nnm->valuedouble;
            cJSON *ntt = cJSON_GetObjectItem(channel_model, "ntn_tap_tau_ms");
            if (ntt && cJSON_IsNumber(ntt)) cm->ntn_tap_tau_ms = ntt->valuedouble;
            cJSON *mkn = cJSON_GetObjectItem(channel_model, "mk_nlos_db");
            if (mkn && cJSON_IsNumber(mkn)) cm->mk_nlos_db = mkn->valuedouble;
            cJSON *mks = cJSON_GetObjectItem(channel_model, "mk_sigma_nlos_db");
            if (mks && cJSON_IsNumber(mks)) cm->mk_sigma_nlos_db = mks->valuedouble;
            cJSON *mkl = cJSON_GetObjectItem(channel_model, "mk_mean_los_ms");
            if (mkl && cJSON_IsNumber(mkl)) cm->mk_mean_los_ms = mkl->valuedouble;
            cJSON *mkm = cJSON_GetObjectItem(channel_model, "mk_mean_nlos_ms");
            if (mkm && cJSON_IsNumber(mkm)) cm->mk_mean_nlos_ms = mkm->valuedouble;
            cJSON *sh0 = cJSON_GetObjectItem(channel_model, "sh_sigma0_db");
            if (sh0 && cJSON_IsNumber(sh0)) cm->sh_sigma0_db = sh0->valuedouble;
            cJSON *she = cJSON_GetObjectItem(channel_model, "sh_exponent");
            if (she && cJSON_IsNumber(she)) cm->sh_exponent = she->valuedouble;
            cJSON *sht = cJSON_GetObjectItem(channel_model, "sh_tau_ms");
            if (sht && cJSON_IsNumber(sht)) cm->sh_tau_ms = sht->valuedouble;
            /* Статические доп. потери пары (дБ): разная аппаратура/вынос
             * абонента в луче — источник НЕоднородности для Jain. */
            cm->static_loss_db = 0.0;
            cJSON *sldb = cJSON_GetObjectItem(channel_model, "static_loss_db");
            if (sldb && cJSON_IsNumber(sldb) && sldb->valuedouble > 0.0)
                cm->static_loss_db = sldb->valuedouble;
        }

        cJSON *rlc_config = cJSON_GetObjectItem(ue_item, "rlc_config");
        if (rlc_config) {
            config->UEs[i].rlc = parse_rlc_config(rlc_config);
            if (config->UEs[i].rlc == NULL) {
                free(config);
                LOG_E(CONFIG, "Error calloc UE%d RLC config\n", i);
                return -1;
            }
            /* Генератор трафика UE детерминированно сидируется seed'ом канала
             * этой UE (если в rlc_config не задан явный "seed"). */
            if (config->UEs[i].rlc->seed == 0)
                config->UEs[i].rlc->seed = cm->seed;
        }
        cJSON *mac_config = cJSON_GetObjectItem(ue_item, "mac_config");
        if (mac_config) {
            config->UEs[i].mac = parse_ue_mac_config(mac_config);
            if (config->UEs[i].mac == NULL) {
                free(config);
                LOG_E(CONFIG, "Error calloc UE%d MAC config\n", i);
                return -1;
            }
        }

        cJSON *phy_config = cJSON_GetObjectItem(ue_item, "phy_config");
        if (phy_config) {
            config->UEs[i].phy = parse_phy_config(phy_config);
            if (config->UEs[i].phy == NULL) {
                free(config);
                LOG_E(CONFIG, "Error calloc UE%d PHY config\n", i);
                return -1;
            }
            config->UEs[i].phy->id = config->UEs[i].ue_id;
        }
    }
    return 0;
}

static void parse_serving_cell_config(cJSON* scc_json, NRconfig_servingCellConfigCommon_t* scc) {
    if (!scc_json) return;

    scc->physCellId = req_int(scc_json, "physCellId", "serving_cell");
    scc->n_TimingAdvanceOffset = req_int(scc_json, "n_TimingAdvanceOffset", "serving_cell");
    scc->ssbSubcarrierSpacing = req_int(scc_json, "ssbSubcarrierSpacing", "serving_cell");
    scc->absoluteFrequencySSB = req_int(scc_json, "absoluteFrequencySSB", "serving_cell");
    scc->dl_frequencyBand = req_int(scc_json, "dl_frequencyBand", "serving_cell");
    scc->dl_absoluteFrequencyPointA = req_int(scc_json, "dl_absoluteFrequencyPointA", "serving_cell");
    scc->dl_offsetToCarrier = req_int(scc_json, "dl_offsetToCarrier", "serving_cell");
    scc->dl_subcarrierSpacing = req_int(scc_json, "dl_subcarrierSpacing", "serving_cell");
    scc->dl_carrierBandwidth = req_int(scc_json, "dl_carrierBandwidth", "serving_cell");
    scc->initialDLBWPlocationAndBandwidth = req_int(scc_json, "initialDLBWPlocationAndBandwidth", "serving_cell");
    scc->initialDLBWPsubcarrierSpacing = req_int(scc_json, "initialDLBWPsubcarrierSpacing", "serving_cell");
    scc->initialDLBWPcontrolResourceSetZero = req_int(scc_json, "initialDLBWPcontrolResourceSetZero", "serving_cell");
    scc->initialDLBWPsearchSpaceZero = req_int(scc_json, "initialDLBWPsearchSpaceZero", "serving_cell");
    scc->ul_frequencyBand = req_int(scc_json, "ul_frequencyBand", "serving_cell");
    scc->ul_absoluteFrequencyPointA = req_int(scc_json, "ul_absoluteFrequencyPointA", "serving_cell");
    scc->ul_offsetToCarrier = req_int(scc_json, "ul_offsetToCarrier", "serving_cell");
    scc->ul_subcarrierSpacing = req_int(scc_json, "ul_subcarrierSpacing", "serving_cell");
    scc->ul_carrierBandwidth = req_int(scc_json, "ul_carrierBandwidth", "serving_cell");
    scc->pMax = req_int(scc_json, "pMax", "serving_cell");
    scc->initialULBWPlocationAndBandwidth = req_int(scc_json, "initialULBWPlocationAndBandwidth", "serving_cell");
    scc->initialULBWPsubcarrierSpacing = req_int(scc_json, "initialULBWPsubcarrierSpacing", "serving_cell");
    scc->prach_ConfigurationIndex = req_int(scc_json, "prach_ConfigurationIndex", "serving_cell");
    scc->prach_msg1_FDM = req_int(scc_json, "prach_msg1_FDM", "serving_cell");
    scc->prach_msg1_FrequencyStart = req_int(scc_json, "prach_msg1_FrequencyStart", "serving_cell");
    scc->zeroCorrelationZoneConfig = req_int(scc_json, "zeroCorrelationZoneConfig", "serving_cell");
    scc->preambleReceivedTargetPower = req_int(scc_json, "preambleReceivedTargetPower", "serving_cell");
    scc->preambleTransMax = req_int(scc_json, "preambleTransMax", "serving_cell");
    scc->powerRampingStep = req_int(scc_json, "powerRampingStep", "serving_cell");
    scc->ra_ResponseWindow = req_int(scc_json, "ra_ResponseWindow", "serving_cell");
    /* Расширенное окно RAR (Rel-17): 0 = выключено,
     * иначе — длина окна в слотах из набора {240, 320, 640, 960, 1280, 1920,
     * 2560} (значения `ra-ResponseWindow-v1700`). Нужно для MEO/GEO
     * out-of-sample, где штатное окно короче удвоенной односторонней
     * задержки. Допустимые значения проверяются, недопустимое → AssertFatal. */
    {
        cJSON *_jrw = cJSON_GetObjectItem(scc_json, "ra_ResponseWindow_v1700_slots");
        scc->ra_ResponseWindow_v1700_slots =
            (_jrw && cJSON_IsNumber(_jrw)) ? _jrw->valueint : 0;
    }
    scc->ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR = req_int(scc_json, "ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR", "serving_cell");
    scc->ssb_perRACH_OccasionAndCB_PreamblesPerSSB = req_int(scc_json, "ssb_perRACH_OccasionAndCB_PreamblesPerSSB", "serving_cell");
    scc->ra_ContentionResolutionTimer = req_int(scc_json, "ra_ContentionResolutionTimer", "serving_cell");
    scc->rsrp_ThresholdSSB = req_int(scc_json, "rsrp_ThresholdSSB", "serving_cell");
    scc->prach_RootSequenceIndex_PR = req_int(scc_json, "prach_RootSequenceIndex_PR", "serving_cell");
    scc->prach_RootSequenceIndex = req_int(scc_json, "prach_RootSequenceIndex", "serving_cell");
    scc->msg1_SubcarrierSpacing = req_int(scc_json, "msg1_SubcarrierSpacing", "serving_cell");
    scc->restrictedSetConfig = req_int(scc_json, "restrictedSetConfig", "serving_cell");
    scc->msg3_DeltaPreamble = req_int(scc_json, "msg3_DeltaPreamble", "serving_cell");
    scc->p0_NominalWithGrant = req_int(scc_json, "p0_NominalWithGrant", "serving_cell");
    scc->pucchGroupHopping = req_int(scc_json, "pucchGroupHopping", "serving_cell");
    scc->hoppingId = req_int(scc_json, "hoppingId", "serving_cell");
    scc->p0_nominal = req_int(scc_json, "p0_nominal", "serving_cell");
    scc->ssb_periodicityServingCell = req_int(scc_json, "ssb_periodicityServingCell", "serving_cell");
    scc->dmrs_TypeA_Position = req_int(scc_json, "dmrs_TypeA_Position", "serving_cell");
    scc->subcarrierSpacing = req_int(scc_json, "subcarrierSpacing", "serving_cell");
    scc->referenceSubcarrierSpacing = req_int(scc_json, "referenceSubcarrierSpacing", "serving_cell");
    scc->dl_UL_TransmissionPeriodicity = req_int(scc_json, "dl_UL_TransmissionPeriodicity", "serving_cell");
    scc->nrofDownlinkSlots = req_int(scc_json, "nrofDownlinkSlots", "serving_cell");
    scc->nrofDownlinkSymbols = req_int(scc_json, "nrofDownlinkSymbols", "serving_cell");
    scc->nrofUplinkSlots = req_int(scc_json, "nrofUplinkSlots", "serving_cell");
    scc->nrofUplinkSymbols = req_int(scc_json, "nrofUplinkSymbols", "serving_cell");
    scc->ssPBCH_BlockPower = req_int(scc_json, "ssPBCH_BlockPower", "serving_cell");
}

static void parse_pdsch_antenna_ports(cJSON* pdsch_json, nr_pdsch_AntennaPorts_t* pdsch) {
    if (!pdsch_json) return;

    pdsch->N1 = req_int(pdsch_json, "N1", "pdsch_AntennaPorts");
    pdsch->N2 = req_int(pdsch_json, "N2", "pdsch_AntennaPorts");
    pdsch->XP = req_int(pdsch_json, "XP", "pdsch_AntennaPorts");
}

static void parse_mac_timers(cJSON* timer_json, nr_mac_timers_t* timer) {
    if (!timer_json) return;

    timer->sr_ProhibitTimer = req_int(timer_json, "sr_ProhibitTimer", "timer_config");
    timer->sr_TransMax = req_int(timer_json, "sr_TransMax", "timer_config");
    timer->sr_ProhibitTimer_v1700 = req_int(timer_json, "sr_ProhibitTimer_v1700", "timer_config");
    timer->t300 = req_int(timer_json, "t300", "timer_config");
    timer->t301 = req_int(timer_json, "t301", "timer_config");
    timer->t310 = req_int(timer_json, "t310", "timer_config");
    timer->n310 = req_int(timer_json, "n310", "timer_config");
    timer->t311 = req_int(timer_json, "t311", "timer_config");
    timer->n311 = req_int(timer_json, "n311", "timer_config");
    timer->t319 = req_int(timer_json, "t319", "timer_config");
}

static void parse_redcap_config(cJSON* redcap_json, nr_redcap_config_t* redcap) {
    if (!redcap_json) return;

    redcap->cellBarredRedCap1Rx_r17 = req_int(redcap_json, "cellBarredRedCap1Rx_r17", "redcap");
    redcap->cellBarredRedCap2Rx_r17 = req_int(redcap_json, "cellBarredRedCap2Rx_r17", "redcap");
    redcap->intraFreqReselectionRedCap_r17 = req_int(redcap_json, "intraFreqReselectionRedCap_r17", "redcap");
}

static void parse_int_array(cJSON* array_json, int32_t** array, int* size) {
    if (!array_json || !cJSON_IsArray(array_json)) return;

    *size = cJSON_GetArraySize(array_json);
    *array = malloc(*size * sizeof(int32_t));
    
    for (int i = 0; i < *size; i++) {
        cJSON* item = cJSON_GetArrayItem(array_json, i);
        if (item && cJSON_IsNumber(item)) {
            (*array)[i] = item->valueint;
        }
    }
}

static void parse_fixed_int_array(cJSON* array_json, int* array, int size) {
    if (!array_json || !cJSON_IsArray(array_json)) return;

    for (int i = 0; i < size && i < cJSON_GetArraySize(array_json); i++) {
        cJSON* item = cJSON_GetArrayItem(array_json, i);
        if (item && cJSON_IsNumber(item)) {
            array[i] = item->valueint;
        }
    }
}

gnb_mac_config_t *parse_gnb_mac_config(cJSON *mac_config) {
    gnb_mac_config_t *mac = calloc(1, sizeof(gnb_mac_config_t));
    if (mac == NULL) {
        return NULL;
    }

    // Безопасный доступ к обязательным по смыслу, но опциональным в JSON полям
    #define GET_INT(key) ({ cJSON *_j = cJSON_GetObjectItem(mac_config, key); _j ? _j->valueint : 0; })
    mac->id = GET_INT("id");
    mac->numerology = GET_INT("numerology");
    mac->minRXTXTIME = GET_INT("minRXTXTIME");
    mac->enable_TCI = GET_INT("enable_TCI");
    mac->ptrs_cfg = NULL; // TODO
    mac->sib1_tda = GET_INT("sib1_tda");
    mac->pusch_AntennaPorts = GET_INT("pusch_AntennaPorts");
    mac->do_CSIRS = GET_INT("do_CSIRS");
    mac->do_SRS = GET_INT("do_SRS");
    mac->force_256qam_off = GET_INT("force_256qam_off");
    mac->force_UL256qam_off = GET_INT("force_UL256qam_off");
    mac->use_deltaMCS = GET_INT("use_deltaMCS");
    mac->maxMIMO_layers = GET_INT("maxMIMO_layers");
    mac->disable_harq = GET_INT("disable_harq");
    /* Границы MCS для индивидуальных UE (клампятся в планировщике):
     * по умолчанию dl/ul max = 16, min = 0. */
    mac->dl_min_mcs = GET_INT("dl_min_mcs");
    if (mac->dl_min_mcs < 0)  mac->dl_min_mcs = 0;
    else if (mac->dl_min_mcs > 28) mac->dl_min_mcs = 28;
    mac->dl_max_mcs = GET_INT("dl_max_mcs");
    if (mac->dl_max_mcs <= 0) mac->dl_max_mcs = 16;
    else if (mac->dl_max_mcs > 28) mac->dl_max_mcs = 28;
    mac->ul_min_mcs = GET_INT("ul_min_mcs");
    if (mac->ul_min_mcs < 0)  mac->ul_min_mcs = 0;
    else if (mac->ul_min_mcs > 28) mac->ul_min_mcs = 28;
    mac->ul_max_mcs = GET_INT("ul_max_mcs");
    if (mac->ul_max_mcs <= 0) mac->ul_max_mcs = 16;
    else if (mac->ul_max_mcs > 28) mac->ul_max_mcs = 28;
    mac->num_dlharq = GET_INT("num_dlharq");
    mac->num_ulharq = GET_INT("num_ulharq");
    /* Число раундов HARQ (попыток внутри процесса), дефолт 4. Максимум
     * 8 - ограничено массивом rounds[8] в статистике MAC (nr_mac_gNB.h).
     * При disable_harq значение принудительно обнуляется в
     * new_nr_gnb_mac_entity() до 1 (без ретрансмиссий). */
    mac->dl_harq_rounds = GET_INT("dl_harq_rounds");
    if (mac->dl_harq_rounds < 1)      mac->dl_harq_rounds = 4;
    else if (mac->dl_harq_rounds > 8) mac->dl_harq_rounds = 8;
    mac->ul_harq_rounds = GET_INT("ul_harq_rounds");
    if (mac->ul_harq_rounds < 1)      mac->ul_harq_rounds = 4;
    else if (mac->ul_harq_rounds > 8) mac->ul_harq_rounds = 8;
    /* Адаптивная MCS по BLER: отдельные опции для DL и UL. По умолчанию
     * (ключ отсутствует) — включена, если не disable_harq (сохраняет прежнее
     * поведение, где адаптивность включалась при harq_round_max > 1). */
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "adaptive_mcs_dl");
        mac->adaptive_mcs_dl = _j ? (_j->valueint != 0) : (!mac->disable_harq);
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "adaptive_mcs_ul");
        mac->adaptive_mcs_ul = _j ? (_j->valueint != 0) : (!mac->disable_harq);
    }
    /* UL: снятие/ослабление окна "BSR vs уже выданное" (estimated_ul_buffer -
     * sched_ul_bytes), которое держит утилизацию UL ~20% даже при full-buffer
     * у UE. См. gnb_mac_config_t и ul_effective_backlog() в
     * gNB_scheduler_ulsch.c. Ключи опциональны; по умолчанию поведение не
     * меняется (ul_full_buffer=false, ul_bsr_window_scale=1.0). */
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_full_buffer");
        mac->ul_full_buffer = _j ? (_j->valueint != 0) : false;
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_bsr_window_scale");
        mac->ul_bsr_window_scale = (_j && cJSON_IsNumber(_j) && _j->valuedouble > 0.0)
                                       ? _j->valuedouble : 1.0;
    }
    /* BSR age/rate и общая fairness DL/UL: выключено по умолчанию. */
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_bsr_age_comp");
        mac->ul_bsr_age_comp = (_j && cJSON_IsBool(_j)) ? cJSON_IsTrue(_j)
                                                        : ((_j && cJSON_IsNumber(_j))
                                                               ? (_j->valueint != 0) : false);
        cJSON *_jm = cJSON_GetObjectItem(mac_config, "ul_bsr_margin_bytes");
        mac->ul_bsr_margin_bytes =
            (_jm && cJSON_IsNumber(_jm) && _jm->valuedouble >= 0.0)
                ? _jm->valuedouble : 0.0;
        cJSON *_ja = cJSON_GetObjectItem(mac_config, "ul_bsr_age_max_slots");
        mac->ul_bsr_age_max_slots =
            (_ja && cJSON_IsNumber(_ja) && _ja->valueint > 0)
                ? _ja->valueint : 0;
        cJSON *_jf = cJSON_GetObjectItem(mac_config, "joint_fairness");
        mac->joint_fairness = (_jf && cJSON_IsBool(_jf)) ? cJSON_IsTrue(_jf)
                                                         : ((_jf && cJSON_IsNumber(_jf))
                                                                ? (_jf->valueint != 0) : false);
        cJSON *_jk = cJSON_GetObjectItem(mac_config, "joint_fairness_kappa");
        mac->joint_fairness_kappa =
            (_jk && cJSON_IsNumber(_jk) && _jk->valuedouble > 0.0)
                ? _jk->valuedouble : 1.0;
    }
    /* Delay-aware adaptive grant (DAAG): выключено по умолчанию. */
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_pred_grant_mode");
        mac->ul_pred_grant_mode = 0;
        if (_j && (_j->type == cJSON_True || _j->type == cJSON_False))
            mac->ul_pred_grant_mode = (_j->type == cJSON_True) ? 1 : 0;
        else if (_j && cJSON_IsNumber(_j))
            mac->ul_pred_grant_mode = _j->valueint;
        if (mac->ul_pred_grant_mode < 0 || mac->ul_pred_grant_mode > 1)
            mac->ul_pred_grant_mode = 0;
        cJSON *_jt = cJSON_GetObjectItem(mac_config, "ul_pred_rate_tau_ms");
        mac->ul_pred_rate_tau_ms =
            (_jt && cJSON_IsNumber(_jt) && _jt->valuedouble > 0.0)
                ? _jt->valuedouble : 0.0;
        cJSON *_jh = cJSON_GetObjectItem(mac_config, "ul_pred_horizon_rtt");
        mac->ul_pred_horizon_rtt =
            (_jh && cJSON_IsNumber(_jh) && _jh->valuedouble > 0.0)
                ? _jh->valuedouble : 1.0;
        cJSON *_jm = cJSON_GetObjectItem(mac_config, "ul_pred_margin_bytes");
        mac->ul_pred_margin_bytes =
            (_jm && cJSON_IsNumber(_jm) && _jm->valuedouble >= 0.0)
                ? _jm->valuedouble : 0.0;
    }
    /* Проактивный минимальный UL-грант (см. gnb_mac_config_t). Дефолт — выкл. */
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_min_grant_mode");
        mac->ul_min_grant_mode = (_j && cJSON_IsNumber(_j)) ? _j->valueint : 0;
        if (mac->ul_min_grant_mode < 0 || mac->ul_min_grant_mode > 2)
            mac->ul_min_grant_mode = 0;
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_min_grant_prd");
        mac->ul_min_grant_prd = (_j && cJSON_IsNumber(_j) && _j->valueint > 0)
                                    ? _j->valueint : 80;   /* 10 мс при μ=3 */
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_min_grant_prb");
        mac->ul_min_grant_prb = (_j && cJSON_IsNumber(_j) && _j->valueint > 0)
                                    ? _j->valueint : 5;
        /* Размер минимального гранта применяется в new_nr_gnb_mac_entity()
         * (поле планировщика nr_mac->min_grant_prb, ветка «B == 0 && do_sched»)
         * и только при включённом режиме — иначе штатное поведение не меняется. */
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_min_grant_adaptive");
        mac->ul_min_grant_adaptive = (_j && cJSON_IsBool(_j)) ? cJSON_IsTrue(_j)
                                                              : ((_j && cJSON_IsNumber(_j))
                                                                     ? (_j->valueint != 0) : false);
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_proactive_w_target");
        mac->ul_proactive_w_target = (_j && cJSON_IsNumber(_j) && _j->valuedouble >= 0.0
                                      && _j->valuedouble < 1.0)
                                         ? _j->valuedouble : 0.2;
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_proactive_eta");
        mac->ul_proactive_eta = (_j && cJSON_IsNumber(_j) && _j->valuedouble > 0.0)
                                    ? _j->valuedouble : 0.05;
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ul_proactive_off_hint_slots");
        mac->ul_proactive_off_hint_slots = (_j && cJSON_IsNumber(_j) && _j->valueint >= 0)
                                               ? _j->valueint : 40;
    }
    {
        /* Период поллинга UL (кадры). 0/отсутствие = штатное значение 1. */
        cJSON *_j = cJSON_GetObjectItem(mac_config, "ulsch_max_frame_inactivity");
        mac->ulsch_max_frame_inactivity = (_j && cJSON_IsNumber(_j) && _j->valueint >= 0)
                                              ? _j->valueint : 0;
    }
    {
        /* Тесты рассогласования модели. Дефолты — нейтральные. */
        cJSON *_j = cJSON_GetObjectItem(mac_config, "bler_curve_offset_db");
        mac->bler_curve_offset_db = (_j && cJSON_IsNumber(_j)) ? _j->valuedouble : 0.0;
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "csi_delay_scale");
        mac->csi_delay_scale = (_j && cJSON_IsNumber(_j) && _j->valuedouble > 0.0)
                                   ? _j->valuedouble : 1.0;
    }
    {
        /* Risk-aware PF ((23)): 0 (по умолчанию) = штатный PF.
         * Числовое значение ключа risk_aware_pf трактуется как показатель α
         * (0 = выключено, 1 = «(1 − Ē)» — прежнее поведение бит-в-бит);
         * ключ risk_aware_pf_alpha (double, > 0) задаёт α напрямую. */
        cJSON *_j = cJSON_GetObjectItem(mac_config, "risk_aware_pf");
        const double v = (_j && cJSON_IsNumber(_j)) ? _j->valuedouble : 0.0;
        mac->risk_aware_pf = (v > 0.0);
        mac->risk_aware_pf_alpha = (v > 0.0) ? v : 1.0;
        cJSON *_ja = cJSON_GetObjectItem(mac_config, "risk_aware_pf_alpha");
        if (_ja && cJSON_IsNumber(_ja) && _ja->valuedouble > 0.0) {
            mac->risk_aware_pf = true;
            mac->risk_aware_pf_alpha = _ja->valuedouble;
        }
    }
    {
        /* Онлайн-корректор порога λ ((19)). 0 (по умолчанию) = выкл. */
        cJSON *_j = cJSON_GetObjectItem(mac_config, "pred_lambda_eta");
        mac->pred_lambda_eta = (_j && cJSON_IsNumber(_j) && _j->valuedouble > 0.0)
                                   ? _j->valuedouble : 0.0;
        cJSON *_j2 = cJSON_GetObjectItem(mac_config, "pred_lambda_max");
        mac->pred_lambda_max = (_j2 && cJSON_IsNumber(_j2) && _j2->valuedouble > 0.0)
                                   ? _j2->valuedouble : 4.0;
        /* Нижняя граница λ: по умолчанию −pred_lambda_max; ключ
         * pred_lambda_min_db (например 0.0) включает асимметричный кламп. */
        mac->pred_lambda_min = -mac->pred_lambda_max;
        cJSON *_j6 = cJSON_GetObjectItem(mac_config, "pred_lambda_min_db");
        if (_j6 && cJSON_IsNumber(_j6))
            mac->pred_lambda_min = _j6->valuedouble;
        /* Источник исхода TB для λ: 1 (по умолчанию) — реальные CRC/HARQ
         * gNB; 0 — локальный розыгрыш (legacy, только для старых прогонов). */
        cJSON *_j3 = cJSON_GetObjectItem(mac_config, "pred_lambda_fb");
        mac->pred_lambda_fb = (_j3 && cJSON_IsNumber(_j3)) ? (_j3->valueint != 0) : 1;
        /* Ограничение скорости изменения ПРИМЕНЯЕМОГО λ, дБ/с (следящее звено
         * к «сырому» SA-выходу). 0 / отсутствие ключа = ограничение ВЫКЛЮЧЕНО,
         * λ = λ_raw — чистый стохастический аппроксиматор (и legacy-семантика
         * прогонов Ф5, воспроизводимость сохраняется). > 0 включает следящее
         * звено: знак дрейфа сохраняется, но скорость |λ'| ≤ rate. */
        cJSON *_j4 = cJSON_GetObjectItem(mac_config, "pred_lambda_rate_max_db_per_s");
        mac->pred_lambda_rate_max = (_j4 && cJSON_IsNumber(_j4))
                                        ? _j4->valuedouble : 0.0;
        /* Вес наблюдений DL (RLC STATUS) в λ. По умолчанию 0 = только UL-CRC:
         * наблюдение DL по NACK-ретрансмиссиям AM-RLC на стенде смещено в
         * сторону «потерь нет» и в ~5 раз «тяжелее» UL-исхода по числу событий
         * (см. stack/mac_nr/mac_config.h); > 0 — абляция «UL+DL STATUS». */
        cJSON *_j5 = cJSON_GetObjectItem(mac_config, "pred_lambda_dl_weight");
        mac->pred_lambda_dl_weight = (_j5 && cJSON_IsNumber(_j5))
                                         ? _j5->valuedouble : 0.0;
    }
    {
        /* Конкурент OLLA (работа: сравнение «правило × корректор»). Ключ
         * pred_olla_up_db > 0 включает режим; down по умолчанию = up·p* / (1−p*)
         * (классическая настройка Δdn/Δup = p* / (1−p*)); quant — «стакан». */
        cJSON *_ju = cJSON_GetObjectItem(mac_config, "pred_olla_up_db");
        mac->pred_olla_up_db = (_ju && cJSON_IsNumber(_ju) && _ju->valuedouble > 0.0)
                                   ? _ju->valuedouble : 0.0;
        cJSON *_jd = cJSON_GetObjectItem(mac_config, "pred_olla_down_db");
        mac->pred_olla_down_db = (_jd && cJSON_IsNumber(_jd) && _jd->valuedouble > 0.0)
                                     ? _jd->valuedouble : 0.0;
        cJSON *_jm = cJSON_GetObjectItem(mac_config, "pred_olla_max_db");
        mac->pred_olla_max_db = (_jm && cJSON_IsNumber(_jm) && _jm->valuedouble > 0.0)
                                    ? _jm->valuedouble : 4.0;
        /* Нижний кламп OLLA: не задан = −max (симметрично, как раньше). */
        mac->pred_olla_min_db = -999.0;
        mac->pred_olla_fb = 0;
        cJSON *_jmins = cJSON_GetObjectItem(mac_config, "pred_olla_min_db");
        if (_jmins && cJSON_IsNumber(_jmins))
            mac->pred_olla_min_db = _jmins->valuedouble;
        cJSON *_jofb = cJSON_GetObjectItem(mac_config, "pred_olla_fb");
        if (_jofb && cJSON_IsNumber(_jofb))
            mac->pred_olla_fb = _jofb->valueint != 0;
        cJSON *_jq = cJSON_GetObjectItem(mac_config, "pred_olla_quant_db");
        mac->pred_olla_quant_db = (_jq && cJSON_IsNumber(_jq) && _jq->valuedouble > 0.0)
                                      ? _jq->valuedouble : 0.0;
        cJSON *_ji = cJSON_GetObjectItem(mac_config, "pred_olla_init_db");
        mac->pred_olla_init_db = (_ji && cJSON_IsNumber(_ji)) ? _ji->valuedouble : 0.0;
        /* Лимитер применяемого смещения OLLA (дБ/с): 0 = выключен. */
        cJSON *_jrate = cJSON_GetObjectItem(mac_config, "pred_olla_rate_max_db_s");
        mac->pred_olla_rate_max = (_jrate && cJSON_IsNumber(_jrate))
                                      ? _jrate->valuedouble : 0.0;
    }
    /* Целевая полоса BLER первой попытки для адаптивной MCS. Ключи опциональны;
     * -1 (не задано) = дефолты в new_nr_gnb_mac_entity() (зависят от
     * disable_harq: без HARQ — [0.02, 0.08], иначе legacy [0.15, 0.35]). */
    mac->dl_bler_lower = -1.0f;
    mac->dl_bler_upper = -1.0f;
    mac->ul_bler_lower = -1.0f;
    mac->ul_bler_upper = -1.0f;
    {
        #define GET_FLT(key) ({ cJSON *_j = cJSON_GetObjectItem(mac_config, key); \
                                (_j && cJSON_IsNumber(_j)) ? (float)_j->valuedouble : -1.0f; })
        mac->dl_bler_lower = GET_FLT("dl_bler_lower");
        mac->dl_bler_upper = GET_FLT("dl_bler_upper");
        mac->ul_bler_lower = GET_FLT("ul_bler_lower");
        mac->ul_bler_upper = GET_FLT("ul_bler_upper");
        #undef GET_FLT
    }
    mac->do_SINR = GET_INT("do_SINR");
    mac->cellSpecificKoffset_r17 = GET_INT("cellSpecificKoffset_r17");
    mac->pusch_k2_slots = GET_INT("pusch_k2_slots");
    {
        /* Режим задержки NTN-канала выбирается строкой:
         * "none"    - задержки нет,
         * "static"  - фиксировать по начальной наклонной дальности спутник-UE,
         * "dynamic" - пересчёт по орбите каждый слот (округление до слота вверх),
         * "auto"/отсутствует - выводится из cellSpecificKoffset_r17. */
        int mode = -1; /* авто по умолчанию */
        cJSON *_jmode = cJSON_GetObjectItem(mac_config, "ntn_delay_mode");
        if (_jmode && cJSON_IsString(_jmode) && _jmode->valuestring) {
            if (strcmp(_jmode->valuestring, "none") == 0)         mode = 0;
            else if (strcmp(_jmode->valuestring, "static") == 0)  mode = 1;
            else if (strcmp(_jmode->valuestring, "dynamic") == 0) mode = 2;
        }
        mac->ntn_delay_mode = mode;
    }
    /* --- Ф0-пилот: предиктивное управление CSI (см. gnb_mac_config_t) --------
     * Дефолты сохраняют прежнее поведение: pred_mode = off, csi = perfect. */
    mac->pred_mode = 0;
    mac->csi_feedback_mode = 0;
    mac->pred_q_db2_per_slot = 1e-3;   /* 0.001 дБ^2/слот (медленный шум канала) */
    mac->pred_margin_z = 0.0;
    mac->pred_sigma_scale = 1.0;       /* абляция «σ̂×{0.5,2}»: 1 = нейтрально */
    mac->csi_report_period_slots = 0;
    {
        cJSON *_jm = cJSON_GetObjectItem(mac_config, "pred_mode");
        if (_jm && cJSON_IsString(_jm) && _jm->valuestring) {
            if (strcmp(_jm->valuestring, "hold") == 0)              mac->pred_mode = 1;
            else if (strcmp(_jm->valuestring, "eph") == 0)          mac->pred_mode = 2;
            else if (strcmp(_jm->valuestring, "eph_kalman") == 0)   mac->pred_mode = 3;
            else if (strcmp(_jm->valuestring, "lstm") == 0)         mac->pred_mode = 4;
            else                                                    mac->pred_mode = 0;
        } else if (_jm && cJSON_IsNumber(_jm)) {
            mac->pred_mode = _jm->valueint;
        }
        cJSON *_jc = cJSON_GetObjectItem(mac_config, "csi_feedback_mode");
        if (_jc && cJSON_IsString(_jc) && _jc->valuestring) {
            mac->csi_feedback_mode =
                (strcmp(_jc->valuestring, "delayed_quantized") == 0) ? 1 : 0;
        } else if (_jc && cJSON_IsNumber(_jc)) {
            mac->csi_feedback_mode = (_jc->valueint != 0) ? 1 : 0;
        }
        cJSON *_jq = cJSON_GetObjectItem(mac_config, "pred_q_db2_per_slot");
        if (_jq && cJSON_IsNumber(_jq) && _jq->valuedouble > 0.0)
            mac->pred_q_db2_per_slot = _jq->valuedouble;
        cJSON *_jz = cJSON_GetObjectItem(mac_config, "pred_margin_z");
        if (_jz && cJSON_IsNumber(_jz) && _jz->valuedouble >= 0.0)
            mac->pred_margin_z = _jz->valuedouble;
        /* Масштаб заявленной σ̂ (абляция «σ̂ × {0.5, 2}»).
         * 1.0 (по умолчанию) — нейтрально; ключ должен быть > 0. */
        cJSON *_jss = cJSON_GetObjectItem(mac_config, "pred_sigma_scale");
        if (_jss && cJSON_IsNumber(_jss) && _jss->valuedouble > 0.0)
            mac->pred_sigma_scale = _jss->valuedouble;
        cJSON *_jp = cJSON_GetObjectItem(mac_config, "csi_report_period_slots");
        if (_jp && cJSON_IsNumber(_jp) && _jp->valueint >= 0)
            mac->csi_report_period_slots = _jp->valueint;
        /* Бюджет линии (0 = значения по умолчанию из ntn_channel.h). */
        mac->eirp_dbm = 0.0;
        mac->g_rx_db = 0.0;
        cJSON *_je = cJSON_GetObjectItem(mac_config, "eirp_dbm");
        if (_je && cJSON_IsNumber(_je) && _je->valuedouble > 0.0)
            mac->eirp_dbm = _je->valuedouble;
        cJSON *_jg = cJSON_GetObjectItem(mac_config, "g_rx_db");
        if (_jg && cJSON_IsNumber(_jg) && _jg->valuedouble > 0.0)
            mac->g_rx_db = _jg->valuedouble;
        mac->pred_mcs_rule = 0;
        mac->pred_bler_target = 0.05;
        mac->pred_ar1_rho = 0.0;   /* 0 = авто */
        mac->pred_lstm_tau_slots = 0.0;  /* 0 = авто (средний delay_slots) */
        /* Фиксированный отступ SINR (дБ) для бейзлайна «fixed backoff»:
         * применяется только в band-ветке (pred_mcs_rule = 0). 0 = выключен. */
        mac->pred_const_backoff_db = 0.0;
        cJSON *_jr = cJSON_GetObjectItem(mac_config, "pred_mcs_rule");
        if (_jr && cJSON_IsString(_jr) && _jr->valuestring) {
            if (strcmp(_jr->valuestring, "predictive") == 0)   mac->pred_mcs_rule = 1;
            else if (strcmp(_jr->valuestring, "risk") == 0)    mac->pred_mcs_rule = 2;
            else if (strcmp(_jr->valuestring, "risk_table") == 0) mac->pred_mcs_rule = 3;
            else if (strcmp(_jr->valuestring, "lut") == 0)     mac->pred_mcs_rule = 4;
            else if (strcmp(_jr->valuestring, "goodput") == 0) mac->pred_mcs_rule = 5;
            else                                               mac->pred_mcs_rule = 0;
        } else if (_jr && cJSON_IsNumber(_jr)) {
            mac->pred_mcs_rule = _jr->valueint;
        }
        cJSON *_jt = cJSON_GetObjectItem(mac_config, "pred_bler_target");
        if (_jt && cJSON_IsNumber(_jt) && _jt->valuedouble > 0.0 &&
            _jt->valuedouble < 1.0)
            mac->pred_bler_target = _jt->valuedouble;
        cJSON *_ja = cJSON_GetObjectItem(mac_config, "pred_ar1_rho");
        if (_ja && cJSON_IsNumber(_ja) && _ja->valuedouble >= 0.0)
            mac->pred_ar1_rho = _ja->valuedouble;
        cJSON *_jlt = cJSON_GetObjectItem(mac_config, "pred_lstm_tau_slots");
        if (_jlt && cJSON_IsNumber(_jlt) && _jlt->valuedouble >= 0.0)
            mac->pred_lstm_tau_slots = _jlt->valuedouble;
        /* Отступ бейзлайна: clamp 0..30 дБ (отрицательный «отступ» поднимал бы
         * MCS и маскировал ошибку прогноза, > 30 дБ уже вне рабочего диапазона). */
        cJSON *_jb = cJSON_GetObjectItem(mac_config, "pred_const_backoff_db");
        if (_jb && cJSON_IsNumber(_jb)) {
            mac->pred_const_backoff_db = _jb->valuedouble;
            if (mac->pred_const_backoff_db < 0.0)
                mac->pred_const_backoff_db = 0.0;
            if (mac->pred_const_backoff_db > 30.0)
                mac->pred_const_backoff_db = 30.0;
        }
        mac->ul_pred_enable = false;
        cJSON *_jup = cJSON_GetObjectItem(mac_config, "ul_pred_enable");
        if (_jup)
            mac->ul_pred_enable = (cJSON_IsBool(_jup) ? cJSON_IsTrue(_jup)
                                                      : (_jup->valueint != 0));
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "keep_ue_stats_on_rlf");
        mac->keep_ue_stats_on_rlf = _j ? (_j->valueint != 0) : false;
    }
    {
        cJSON *_j = cJSON_GetObjectItem(mac_config, "disable_rlf");
        mac->disable_rlf = _j ? (_j->valueint != 0) : false;
    }
    {
        cJSON *_jssb = cJSON_GetObjectItem(mac_config, "ssb_bitmap");
        if (_jssb && cJSON_IsString(_jssb) && _jssb->valuestring)
            mac->ssb_bitmap = strtoull(_jssb->valuestring, NULL, 16);
        else
            mac->ssb_bitmap = 0;
    }
    #undef GET_INT
    mac->report_type = SSB_RSRP;
    mac->max_num_rsrp = 0;

    // Парсинг вложенных структур
    parse_serving_cell_config(cJSON_GetObjectItem(mac_config, "scc"), &mac->scc);
    /* component_carriers разбирается ниже, в рабочем блоке: ранний дубль
     * полностью перезаписывался и только логировал num_cc. */
    mac->num_additional_bwps = 1;
    mac->first_active_bwp = 1;
    mac->bwp_config[0] = (nr_bwp_config_t){.id = 1, .location_and_bw = PRBalloc_to_locationandbandwidth(mac->scc.dl_carrierBandwidth, 0), .scs = mac->numerology};

    /* Опциональный массив component_carriers: [CC0(=scc), CC1, CC2, CC3].
     * Каждый элемент — полноценный SCC-объект (своя сота: свой PCI/частоты).
     * Если отсутствует — один CC (обратно совместимо). */
    {
        cJSON *cc_json = cJSON_GetObjectItem(mac_config, "component_carriers");
        mac->num_cc = 1;
        mac->scc_list[0] = mac->scc;
        if (cc_json && cJSON_IsArray(cc_json)) {
            int ncc = 0;
            cJSON *item = NULL;
            cJSON_ArrayForEach(item, cc_json) {
                if (ncc >= MAX_CC_CONFIG) break;
                if (!cJSON_IsObject(item)) continue;
                if (ncc == 0) {
                    /* Первый элемент массива переопределяет верхнеуровневый "scc",
                     * если он там задан; иначе берётся верхнеуровневый scc. */
                    if (cJSON_GetObjectItem(item, "physCellId") != NULL)
                        parse_serving_cell_config(item, &mac->scc_list[0]);
                } else {
                    parse_serving_cell_config(item, &mac->scc_list[ncc]);
                }
                ncc++;
            }
            if (ncc > 0)
                mac->num_cc = ncc;
        }
        /* Общие поля (bwp/numerology/...) наследуются от CC0 для остальных CC */
        for (int i = 1; i < mac->num_cc; i++)
            mac->scc_list[i].dl_carrierBandwidth = mac->scc_list[i].dl_carrierBandwidth
                                                   ? mac->scc_list[i].dl_carrierBandwidth
                                                   : mac->scc_list[0].dl_carrierBandwidth;
        /* scc всегда является CC0 */
        mac->scc = mac->scc_list[0];
        LOG_I(CONFIG, "gNB %u: component_carriers parsed, final num_cc = %d\n", mac->id, mac->num_cc);
    }
    
    

    parse_pdsch_antenna_ports(cJSON_GetObjectItem(mac_config, "pdsch_AntennaPorts"), &mac->pdsch_AntennaPorts);
    parse_mac_timers(cJSON_GetObjectItem(mac_config, "timer_config"), &mac->timer_config);

    // Парсинг массивов
    parse_fixed_int_array(cJSON_GetObjectItem(mac_config, "nb_bfw"), mac->nb_bfw, 2);

    // Парсинг аналогового multi-beam (опционально)
    mac->cc_assoc_mode = 0;
    mac->cc_assoc_load_weight_db = 2.0;
    mac->cc_assoc_sinr_margin_db = 3.0;
    mac->cc_assoc_shadow_sigma_db = 0.0;   /* затенение RSRP при ассоциации выкл. */
    mac->cc_assoc_shadow_seed = 0;
    cJSON* beam_json = cJSON_GetObjectItem(mac_config, "beam_config");
    if (beam_json && cJSON_IsObject(beam_json)) {
        cJSON* bim_num  = cJSON_GetObjectItem(beam_json, "num_beams");
        cJSON* bim_dur  = cJSON_GetObjectItem(beam_json, "duration_slots");
        mac->beam_num        = bim_num ? bim_num->valueint : 0;
        mac->beam_duration   = bim_dur ? bim_dur->valueint : 0;
        cJSON* jh           = cJSON_GetObjectItem(beam_json, "beam_hopping_mode");
        cJSON* jhp          = cJSON_GetObjectItem(beam_json, "beam_hopping_period_slots");
        cJSON* jhm          = cJSON_GetObjectItem(beam_json, "beam_hopping_max_active");
        cJSON* jpar         = cJSON_GetObjectItem(beam_json, "parallel_beams");
        cJSON* jprbo        = cJSON_GetObjectItem(beam_json, "prb_order");
        cJSON* j2pass       = cJSON_GetObjectItem(beam_json, "two_pass");
        cJSON* jcra         = cJSON_GetObjectItem(beam_json, "cc_load_aware_ra");
        cJSON* jcrb         = cJSON_GetObjectItem(beam_json, "cc_rtt_beta");
        mac->beam_hopping_mode = (jh && cJSON_IsNumber(jh)) ? jh->valueint : 0;
        mac->beam_hopping_period_slots = (jhp && cJSON_IsNumber(jhp)) ? jhp->valueint : 0;
        mac->beam_hopping_max_active = (jhm && cJSON_IsNumber(jhm)) ? jhm->valueint : 1;
        mac->parallel_beams = (jpar && cJSON_IsNumber(jpar)) ? jpar->valueint : 0;
        mac->prb_order = (jprbo && cJSON_IsNumber(jprbo)) ? jprbo->valueint : 0;
        mac->two_pass  = (j2pass && cJSON_IsNumber(j2pass)) ? j2pass->valueint : 0;
        mac->cc_load_aware_ra = (jcra && cJSON_IsNumber(jcra)) ? jcra->valueint : 0;
        cJSON* jam = cJSON_GetObjectItem(beam_json, "cc_assoc_mode");
        cJSON* jaw = cJSON_GetObjectItem(beam_json, "cc_assoc_load_weight_db");
        cJSON* jasm = cJSON_GetObjectItem(beam_json, "cc_assoc_sinr_margin_db");
        if (jam && cJSON_IsNumber(jam))
            mac->cc_assoc_mode = jam->valueint;
        else if (mac->cc_load_aware_ra)
            mac->cc_assoc_mode = 1;
        if (jaw && cJSON_IsNumber(jaw))
            mac->cc_assoc_load_weight_db = jaw->valuedouble;
        if (jasm && cJSON_IsNumber(jasm))
            mac->cc_assoc_sinr_margin_db = jasm->valuedouble;
        cJSON* jabt = cJSON_GetObjectItem(beam_json, "cc_assoc_bler_target");
        mac->cc_assoc_bler_target =
            (jabt && cJSON_IsNumber(jabt)) ? jabt->valuedouble : 0.0;
        /* Лог-нормальное затенение RSRP при ассоциации (0 = выключено):
         * имитирует ошибку измерения RSRP на attach, не меняя рабочий SINR. */
        cJSON* jash = cJSON_GetObjectItem(beam_json, "cc_assoc_shadow_sigma_db");
        if (jash && cJSON_IsNumber(jash) && jash->valuedouble > 0.0)
            mac->cc_assoc_shadow_sigma_db = jash->valuedouble;
        cJSON* jase = cJSON_GetObjectItem(beam_json, "cc_assoc_shadow_seed");
        if (jase && cJSON_IsNumber(jase))
            mac->cc_assoc_shadow_seed = (unsigned)jase->valueint;
        mac->cc_rtt_beta = (jcrb && cJSON_IsNumber(jcrb)) ? jcrb->valuedouble : 0.0;
    }
    // Парсинг списка обслуживаемых сот (опционально): [{lat, lon, beam, time_s}, ...]
    mac->beam_mac_hyst_db = 0.0;
    if (beam_json) {
        cJSON *_jh = cJSON_GetObjectItem(beam_json, "beam_mac_hyst_db");
        if (_jh && cJSON_IsNumber(_jh) && _jh->valuedouble >= 0.0)
            mac->beam_mac_hyst_db = _jh->valuedouble;
    }
    cJSON* beam_cells_json = cJSON_GetObjectItem(mac_config, "beam_cells");
    if (beam_cells_json && cJSON_IsArray(beam_cells_json)) {
        int idx = 0;
        cJSON* item = NULL;
        cJSON_ArrayForEach(item, beam_cells_json) {
            if (idx >= MAX_CONFIG_BEAM_CELLS) break;
            if (!cJSON_IsObject(item)) continue;
            cJSON* j_lat  = cJSON_GetObjectItem(item, "lat");
            cJSON* j_lon  = cJSON_GetObjectItem(item, "lon");
            cJSON* j_beam = cJSON_GetObjectItem(item, "beam");
            cJSON* j_time = cJSON_GetObjectItem(item, "time_s");
            cJSON* j_act  = cJSON_GetObjectItem(item, "active");
            mac->beam_cells[idx].lat  = j_lat  && cJSON_IsNumber(j_lat)  ? j_lat->valuedouble  : 0.0;
            mac->beam_cells[idx].lon  = j_lon  && cJSON_IsNumber(j_lon)  ? j_lon->valuedouble  : 0.0;
            mac->beam_cells[idx].beam = j_beam && cJSON_IsNumber(j_beam) ? j_beam->valueint    : -1;
            mac->beam_cells[idx].time_s = j_time && cJSON_IsNumber(j_time) ? j_time->valuedouble : -1.0;
            /* active: признак «в соте есть абоненты» для расписания обхода.
             * По умолчанию 1 — совместимость со старыми конфигами, где список
             * сот использовался только как геометрия лучей. */
            mac->beam_cells[idx].active = j_act && cJSON_IsBool(j_act) ? (cJSON_IsTrue(j_act) ? 1 : 0)
                                                                     : 1;
            idx++;
        }
        mac->num_beam_cells = idx;
    }
    /* --- Сотовый обход (cell sweep): расписание фаз из отдельного файла ----
     * Ключ mac_config.cell_schedule_file — путь к JSON вида
     *   {"phases":[{"slots":82,"cells":[0,1,2,3]}, ...]}
     * Фаза длится "slots" слотов, луч b обслуживает соту cells[b] (или -1).
     * Период = сумма slots по фазам; расписание циклическое. */
    {
        cJSON* j_sched = cJSON_GetObjectItem(mac_config, "cell_schedule_file");
        if (j_sched && cJSON_IsString(j_sched) && j_sched->valuestring[0] != '\0') {
            snprintf(mac->cell_schedule_file, sizeof(mac->cell_schedule_file),
                     "%s", j_sched->valuestring);
            FILE *sf = fopen(mac->cell_schedule_file, "r");
            if (sf) {
                fseek(sf, 0, SEEK_END);
                long slen = ftell(sf);
                fseek(sf, 0, SEEK_SET);
                if (slen > 0 && slen < (1 << 22)) {
                    char *sdata = (char *)malloc((size_t)slen + 1);
                    if (sdata) {
                        size_t got = fread(sdata, 1, (size_t)slen, sf);
                        sdata[got] = '\0';
                        cJSON *sroot = cJSON_Parse(sdata);
                        cJSON *ph = sroot ? cJSON_GetObjectItem(sroot, "phases") : NULL;
                        if (ph && cJSON_IsArray(ph)) {
                            int p = 0;
                            cJSON *it = NULL;
                            cJSON_ArrayForEach(it, ph) {
                                if (p >= MAX_CELL_HOP_PHASES || !cJSON_IsObject(it))
                                    break;
                                cJSON *jsl = cJSON_GetObjectItem(it, "slots");
                                cJSON *jcl = cJSON_GetObjectItem(it, "cells");
                                cJSON *jty = cJSON_GetObjectItem(it, "type");
                                int slots = (jsl && cJSON_IsNumber(jsl)) ? jsl->valueint : 0;
                                if (slots <= 0)
                                    continue;
                                mac->cell_hop_phase_slots[p] = slots;
                                /* type: "bc"/"ssb"/0 = broadcast (SSB+SIB),
                                 * "data"/1 = данные, "prach"/"/2 = окно PRACH (UL).
                                 * По умолчанию — данные (совместимость).
                                 * Тип 2 (prach) появился в двухпериодном
                                 * расписании SSB/PRACH (см. ):
                                 * UL-визит к соте идёт отдельным окном, позже
                                 * её bc-визита на prach_delta_ms. */
                                mac->cell_hop_phase_type[p] = 1;
                                if (jty != NULL) {
                                    if (cJSON_IsNumber(jty))
                                        mac->cell_hop_phase_type[p] =
                                            (jty->valueint == 2) ? 2 : (jty->valueint ? 1 : 0);
                                    else if (cJSON_IsString(jty) && jty->valuestring != NULL) {
                                        const char *ts = jty->valuestring;
                                        if (strcmp(ts, "bc") == 0 || strcmp(ts, "ssb") == 0)
                                            mac->cell_hop_phase_type[p] = 0;
                                        else if (strcmp(ts, "prach") == 0)
                                            mac->cell_hop_phase_type[p] = 2;
                                    }
                                }
                                for (int b = 0; b < MAX_NUM_BEAM_PERIODS; b++)
                                    mac->cell_hop_cells[p][b] = -1;
                                if (jcl && cJSON_IsArray(jcl)) {
                                    int b = 0;
                                    cJSON *jc = NULL;
                                    cJSON_ArrayForEach(jc, jcl) {
                                        if (b >= MAX_NUM_BEAM_PERIODS)
                                            break;
                                        mac->cell_hop_cells[p][b] =
                                            (cJSON_IsNumber(jc)) ? jc->valueint : -1;
                                        b++;
                                    }
                                }
                                mac->cell_hop_period_slots += slots;
                                p++;
                            }
                            mac->cell_hop_n_phases = p;
                            /* Если фаз в файле больше предела — расписание
                             * усечено, и период не соответствует файлу.
                             * Сообщаем явно, чтобы не мерить обрезанное. */
                            if (cJSON_GetArraySize(ph) > p)
                                LOG_E(CONFIG,
                                      "cell sweep: file has %d phases > limit %d, "
                                      "schedule TRUNCATED, period is wrong\n",
                                      cJSON_GetArraySize(ph), MAX_CELL_HOP_PHASES);
                            if (p > 0)
                                LOG_I(CONFIG, "cell sweep: %d phases, period %d slots (file %s)\n",
                                      p, mac->cell_hop_period_slots, mac->cell_schedule_file);
                        }
                        cJSON_Delete(sroot);
                        free(sdata);
                    }
                }
                fclose(sf);
            } else {
                LOG_E(CONFIG, "cell_schedule_file not found: %s\n", mac->cell_schedule_file);
            }
        }
    }

    /* --- Полнодуплексный FDD: отдельный UL-таймлайн (PRACH) ---------------
     * Ключ mac_config.cell_schedule_file_ul — путь к JSON того же формата
     * ({"phases":[...]}), но с фазами типа "prach". DL-луч берёт фазы из
     * cell_schedule_file, UL-луч — отсюда. Заполняет cell_hop_ul_*. */
    {
        cJSON* j_sched = cJSON_GetObjectItem(mac_config, "cell_schedule_file_ul");
        if (j_sched && cJSON_IsString(j_sched) && j_sched->valuestring[0] != '\0') {
            snprintf(mac->cell_schedule_file_ul, sizeof(mac->cell_schedule_file_ul),
                     "%s", j_sched->valuestring);
            FILE *sf = fopen(mac->cell_schedule_file_ul, "r");
            if (sf) {
                fseek(sf, 0, SEEK_END);
                long slen = ftell(sf);
                fseek(sf, 0, SEEK_SET);
                if (slen > 0 && slen < (1 << 22)) {
                    char *sdata = (char *)malloc((size_t)slen + 1);
                    if (sdata) {
                        size_t got = fread(sdata, 1, (size_t)slen, sf);
                        sdata[got] = '\0';
                        cJSON *sroot = cJSON_Parse(sdata);
                        cJSON *ph = sroot ? cJSON_GetObjectItem(sroot, "phases") : NULL;
                        if (ph && cJSON_IsArray(ph)) {
                            int p = 0;
                            cJSON *it = NULL;
                            cJSON_ArrayForEach(it, ph) {
                                if (p >= MAX_CELL_HOP_PHASES || !cJSON_IsObject(it))
                                    break;
                                cJSON *jsl = cJSON_GetObjectItem(it, "slots");
                                cJSON *jcl = cJSON_GetObjectItem(it, "cells");
                                cJSON *jty = cJSON_GetObjectItem(it, "type");
                                int slots = (jsl && cJSON_IsNumber(jsl)) ? jsl->valueint : 0;
                                if (slots <= 0)
                                    continue;
                                mac->cell_hop_ul_phase_slots[p] = slots;
                                mac->cell_hop_ul_phase_type[p] = 1;
                                if (jty != NULL) {
                                    if (cJSON_IsNumber(jty))
                                        mac->cell_hop_ul_phase_type[p] =
                                            (jty->valueint == 2) ? 2 : (jty->valueint ? 1 : 0);
                                    else if (cJSON_IsString(jty) && jty->valuestring != NULL) {
                                        const char *ts = jty->valuestring;
                                        if (strcmp(ts, "prach") == 0)
                                            mac->cell_hop_ul_phase_type[p] = 2;
                                    }
                                }
                                for (int b = 0; b < MAX_NUM_BEAM_PERIODS; b++)
                                    mac->cell_hop_ul_cells[p][b] = -1;
                                if (jcl && cJSON_IsArray(jcl)) {
                                    int b = 0;
                                    cJSON *jc = NULL;
                                    cJSON_ArrayForEach(jc, jcl) {
                                        if (b >= MAX_NUM_BEAM_PERIODS)
                                            break;
                                        mac->cell_hop_ul_cells[p][b] =
                                            (cJSON_IsNumber(jc)) ? jc->valueint : -1;
                                        b++;
                                    }
                                }
                                mac->cell_hop_ul_period_slots += slots;
                                p++;
                            }
                            mac->cell_hop_ul_n_phases = p;
                            if (p > 0)
                                LOG_I(CONFIG, "cell sweep UL: %d phases, period %d slots (file %s)\n",
                                      p, mac->cell_hop_ul_period_slots, mac->cell_schedule_file_ul);
                        }
                        cJSON_Delete(sroot);
                        free(sdata);
                    }
                }
                fclose(sf);
            } else {
                LOG_E(CONFIG, "cell_schedule_file_ul not found: %s\n", mac->cell_schedule_file_ul);
            }
        }
    }

    /* --- Б3/Б4: гейт PRACH по расписанию обхода и метрика обнаружения ----
     * Оба ключа по умолчанию 0 (calloc выше) => старые конфиги воспроизводятся
     * бит-в-бит: ни одна ветка кода не включается, лог не меняется.
     * prach_gate_by_schedule без расписания (beam_hopping_mode != 3) физически
     * не действует — модель об этом предупреждает один раз при старте. */
    {
        /* Runtime beam-time policy (task-10): выбор СОТЫ на data-срез.
         * "schedule" (или ключа нет) = 0 — прежний круговой обход из файла. */
        {
            cJSON *j_pol = cJSON_GetObjectItem(mac_config, "cell_hop_policy");
            mac->cell_hop_policy = 0;
            if (j_pol && cJSON_IsString(j_pol) && j_pol->valuestring) {
                const char *ps = j_pol->valuestring;
                if (strcmp(ps, "rr") == 0)          mac->cell_hop_policy = 1;
                else if (strcmp(ps, "pf") == 0)     mac->cell_hop_policy = 2;
                else if (strcmp(ps, "maxci") == 0)  mac->cell_hop_policy = 3;
                else if (strcmp(ps, "drr") == 0)    mac->cell_hop_policy = 4;
                else if (strcmp(ps, "pfue") == 0)   mac->cell_hop_policy = 5;
                else if (strcmp(ps, "cdrr") == 0)   mac->cell_hop_policy = 6;
                else if (strcmp(ps, "schedule") != 0)
                    LOG_W(CONFIG, "cell_hop_policy: unknown value '%s', "
                                  "using schedule\n", ps);
            } else if (j_pol && cJSON_IsNumber(j_pol)) {
                mac->cell_hop_policy = j_pol->valueint;
            }
            cJSON *j_alpha = cJSON_GetObjectItem(mac_config, "cell_hop_pf_alpha");
            mac->cell_hop_pf_alpha = (j_alpha && cJSON_IsNumber(j_alpha) &&
                                      j_alpha->valuedouble > 0.0)
                                         ? j_alpha->valuedouble : 0.01;
            cJSON *j_exp = cJSON_GetObjectItem(mac_config, "cell_hop_pf_exp");
            mac->cell_hop_pf_exp = (j_exp && cJSON_IsNumber(j_exp))
                                       ? j_exp->valuedouble : 1.0;
            cJSON *j_eps = cJSON_GetObjectItem(mac_config, "cell_hop_pfue_eps");
            mac->cell_hop_pfue_eps = (j_eps && cJSON_IsNumber(j_eps) &&
                                      j_eps->valuedouble > 0.0)
                                         ? j_eps->valuedouble : 1.0;
            cJSON *j_norm = cJSON_GetObjectItem(mac_config, "cell_hop_pfue_norm");
            mac->cell_hop_pfue_norm = (j_norm && cJSON_IsNumber(j_norm))
                                          ? j_norm->valueint : 0;
            cJSON *j_k = cJSON_GetObjectItem(mac_config, "cell_hop_pfue_k");
            mac->cell_hop_pfue_k = (j_k && cJSON_IsNumber(j_k) && j_k->valuedouble > 0.0)
                                       ? j_k->valuedouble : 0.0;
        }
        /* Внутрисотовый планировщик UE (task A5): "pf" (или ключа нет) = 0 —
         * прежняя формула бит-в-бит. Ключ и starvation-параметры действуют на
         * DL и UL одновременно (pf_dl/pf_ul). */
        {
            cJSON *j_upol = cJSON_GetObjectItem(mac_config, "ue_sched_policy");
            mac->ue_sched_policy = 0;
            if (j_upol && cJSON_IsString(j_upol) && j_upol->valuestring) {
                const char *ps = j_upol->valuestring;
                if (strcmp(ps, "rr") == 0)          mac->ue_sched_policy = 1;
                else if (strcmp(ps, "maxci") == 0)  mac->ue_sched_policy = 2;
                else if (strcmp(ps, "drr") == 0)    mac->ue_sched_policy = 3;
                else if (strcmp(ps, "pf") != 0)
                    LOG_W(CONFIG, "ue_sched_policy: unknown value '%s', "
                                  "using pf\n", ps);
            } else if (j_upol && cJSON_IsNumber(j_upol)) {
                mac->ue_sched_policy = j_upol->valueint;
            }
            /* Starvation-вес PF: дефолты повторяют прежний хардкод
             * (α=0.5, потолок веса 1+6=7.0) => бит-в-бит при pf. */
            cJSON *j_sa = cJSON_GetObjectItem(mac_config, "pf_starvation_alpha");
            mac->pf_starvation_alpha = (j_sa && cJSON_IsNumber(j_sa) && j_sa->valuedouble >= 0.0)
                                           ? j_sa->valuedouble : 0.5;
            cJSON *j_sm = cJSON_GetObjectItem(mac_config, "pf_starvation_max");
            mac->pf_starvation_max = (j_sm && cJSON_IsNumber(j_sm) && j_sm->valuedouble >= 1.0)
                                         ? j_sm->valuedouble : 7.0;
        }
        cJSON *j_gate = cJSON_GetObjectItem(mac_config, "prach_gate_by_schedule");
        if (j_gate && cJSON_IsNumber(j_gate))
            mac->prach_gate_by_schedule = (j_gate->valueint != 0) ? 1 : 0;
        else if (j_gate && cJSON_IsBool(j_gate))
            mac->prach_gate_by_schedule = cJSON_IsTrue(j_gate) ? 1 : 0;
        /* D2: (а) сброс DL HARQ UE на RA success; (б) UL-gate fallback при
         * невыполнимом расписании обхода. Оба по умолчанию 0. */
        /* Двухпериодное расписание SSB/PRACH: зазор между bc-визитом соты и её
         * UL-визитом (приём SSB + обработка + выбор RO). Пишется генератором
         * tools/gen_h3_beam_cells.py (--delta-ms). 0 = проверка возраста SSB в
         * гейте не применяется (совместимость). */
        cJSON *j_pdelta = cJSON_GetObjectItem(mac_config, "prach_delta_ms");
        if (j_pdelta && cJSON_IsNumber(j_pdelta))
            mac->prach_delta_ms = j_pdelta->valuedouble;
        cJSON *j_hres = cJSON_GetObjectItem(mac_config, "ue_harq_reset_on_ra");
        if (j_hres && cJSON_IsNumber(j_hres))
            mac->ue_harq_reset_on_ra = (j_hres->valueint != 0) ? 1 : 0;
        else if (j_hres && cJSON_IsBool(j_hres))
            mac->ue_harq_reset_on_ra = cJSON_IsTrue(j_hres) ? 1 : 0;
        cJSON *j_disc = cJSON_GetObjectItem(mac_config, "discovery_report");
        if (j_disc && cJSON_IsNumber(j_disc))
            mac->discovery_report = (j_disc->valueint != 0) ? 1 : 0;
        else if (j_disc && cJSON_IsBool(j_disc))
            mac->discovery_report = cJSON_IsTrue(j_disc) ? 1 : 0;
    }

    /* --- SDM: межлучевые помехи и выбор луча по RSRP (см. nr_sdm_config_t) ---
     * Объект "sdm" внутри "beam_config" (либо на верхнем уровне). Отсутствие
     * объекта или mode = 0 => SDM выключен, метрики канала прежние. */
    {
        nr_sdm_config_t *sdm = &mac->sdm;
        sdm->mode             = 0;
        sdm->activity_ewma    = 0;
        sdm->n_az             = 8;
        sdm->n_el             = 8;
        sdm->eta              = 0.65;
        sdm->theta_3db_deg    = 1.5;
        sdm->sll_db           = 25.0;
        sdm->iso_extra_db     = 0.0;
        sdm->ewma_alpha       = 0.1;
        sdm->fallback_radius_km = 0.0;
        sdm->beam_hyst_db     = 2.0;
        sdm->rsrp_report      = 1;
        sdm->load_aware       = 0;
        sdm->load_sinr_margin_db = 3.0;
        sdm->freq_reuse       = 0;
        sdm->csi_with_interf  = 0;
        sdm->interf_correct   = 0;
        sdm->interf_per_prb   = 0;
        sdm->sfr_enabled      = 0;
        sdm->sfr_edge_roll_db = -2.0;
        sdm->sfr_frac         = 0.15;

        cJSON *j_sdm = beam_json ? cJSON_GetObjectItem(beam_json, "sdm") : NULL;
        if (!j_sdm)
            j_sdm = cJSON_GetObjectItem(mac_config, "sdm");
        if (j_sdm && cJSON_IsObject(j_sdm)) {
            #define SDM_INT(key) ({ cJSON *_v = cJSON_GetObjectItem(j_sdm, key); \
                                    (_v && cJSON_IsNumber(_v)) ? _v->valueint : 0; })
            #define SDM_DBL(key) ({ cJSON *_v = cJSON_GetObjectItem(j_sdm, key); \
                                    (_v && cJSON_IsNumber(_v)) ? _v->valuedouble : 0.0; })
            cJSON *_jmode = cJSON_GetObjectItem(j_sdm, "mode");
            if (_jmode && cJSON_IsNumber(_jmode))
                sdm->mode = (_jmode->valueint != 0) ? 1 : 0;
            else if (_jmode && cJSON_IsString(_jmode) && _jmode->valuestring)
                sdm->mode = (strcmp(_jmode->valuestring, "off") == 0) ? 0 : 1;

            cJSON *_jact = cJSON_GetObjectItem(j_sdm, "activity");
            if (_jact && cJSON_IsString(_jact) && _jact->valuestring)
                sdm->activity_ewma = (strcmp(_jact->valuestring, "ewma") == 0) ? 1 : 0;
            else if (_jact && cJSON_IsNumber(_jact))
                sdm->activity_ewma = (_jact->valueint != 0) ? 1 : 0;

            const int n_az = SDM_INT("n_az");
            if (n_az > 0) sdm->n_az = n_az;
            const int n_el = SDM_INT("n_el");
            if (n_el > 0) sdm->n_el = n_el;
            const double eta = SDM_DBL("eta");
            if (eta > 0.0 && eta <= 1.0) sdm->eta = eta;
            const double th3 = SDM_DBL("theta_3db_deg");
            if (th3 > 0.0) sdm->theta_3db_deg = th3;
            const double sll = SDM_DBL("sll_db");
            if (sll > 0.0) sdm->sll_db = sll;
            const double iso = SDM_DBL("iso_extra_db");
            if (iso > 0.0) sdm->iso_extra_db = iso;
            const double alpha = SDM_DBL("ewma_alpha");
            if (alpha > 0.0 && alpha <= 1.0) sdm->ewma_alpha = alpha;
            const double fr = SDM_DBL("fallback_radius_km");
            if (fr > 0.0) sdm->fallback_radius_km = fr;
            const double hyst = SDM_DBL("beam_hyst_db");
            if (hyst > 0.0) sdm->beam_hyst_db = hyst;
            cJSON *_jrsrp = cJSON_GetObjectItem(j_sdm, "rsrp_report");
            if (_jrsrp && cJSON_IsNumber(_jrsrp))
                sdm->rsrp_report = (_jrsrp->valueint != 0) ? 1 : 0;
            const int load_aware = SDM_INT("load_aware");
            if (load_aware > 0) sdm->load_aware = 1;
            const double sinr_margin = SDM_DBL("load_sinr_margin_db");
            if (sinr_margin > 0.0) sdm->load_sinr_margin_db = sinr_margin;
            const int freq_reuse = SDM_INT("freq_reuse");
            if (freq_reuse > 0) sdm->freq_reuse = 1;
            const int csi_with_interf = SDM_INT("csi_with_interf");
            if (csi_with_interf > 0) sdm->csi_with_interf = 1;
            const int interf_correct = SDM_INT("interf_correct");
            if (interf_correct > 0) sdm->interf_correct = interf_correct; /* 0/1/2 (2 = oracle) */
            const int interf_per_prb = SDM_INT("interf_per_prb");
            if (interf_per_prb > 0) sdm->interf_per_prb = 1;
            const int sfr_enabled = SDM_INT("sfr_enabled");
            if (sfr_enabled > 0) sdm->sfr_enabled = 1;
            const double sfr_edge_roll = SDM_DBL("sfr_edge_roll_db");
            if (sfr_edge_roll != 0.0) sdm->sfr_edge_roll_db = sfr_edge_roll;
            const double sfr_frac = SDM_DBL("sfr_frac");
            if (sfr_frac > 0.0) sdm->sfr_frac = sfr_frac;
            #undef SDM_INT
            #undef SDM_DBL
            LOG_I(CONFIG, "gNB %u: SDM mode=%d, beams=%d, activity=%s, theta_3dB=%.2f deg, "
                  "SLL=%.1f dB, iso=%.1f dB, hyst=%.1f dB, rsrp_report=%d, "
                  "load_aware=%d, sinr_margin=%.1f dB\n",
                  mac->id, sdm->mode, mac->beam_num,
                  sdm->activity_ewma ? "ewma" : "slot", sdm->theta_3db_deg,
                  sdm->sll_db, sdm->iso_extra_db, sdm->beam_hyst_db, sdm->rsrp_report,
                  sdm->load_aware, sdm->load_sinr_margin_db);
        }
    }
    // parse_int_array(cJSON_GetObjectItem(mac_config, "bw_list"), &mac->bw_list, &mac->bw_list_size);
    parse_int_array(cJSON_GetObjectItem(mac_config, "bw_list"), &mac->bw_list, &mac->bw_list_size);
    parse_fixed_int_array(cJSON_GetObjectItem(mac_config, "num_agg_level_candidates"), 
                         mac->num_agg_level_candidates, NUM_PDCCH_AGG_LEVELS);

    // Парсинг redcap (опционально)
    cJSON* redcap_json = cJSON_GetObjectItem(mac_config, "redcap");
    if (redcap_json) {
        mac->redcap = malloc(sizeof(nr_redcap_config_t));
        parse_redcap_config(redcap_json, mac->redcap);
    }

    // Парсинг SIB19 NTN эфемерид (опционально)
    cJSON* ntn_json = cJSON_GetObjectItem(mac_config, "ntn_ephemeris");
    if (ntn_json) {
        cJSON* item = NULL;
        item = cJSON_GetObjectItem(ntn_json, "positionX_r17");
        mac->ntn_ephemeris.positionX_r17 = item ? (int64_t)item->valuedouble : 0;
        item = cJSON_GetObjectItem(ntn_json, "positionY_r17");
        mac->ntn_ephemeris.positionY_r17 = item ? (int64_t)item->valuedouble : 0;
        item = cJSON_GetObjectItem(ntn_json, "positionZ_r17");
        mac->ntn_ephemeris.positionZ_r17 = item ? (int64_t)item->valuedouble : 0;
        item = cJSON_GetObjectItem(ntn_json, "velocityVX_r17");
        mac->ntn_ephemeris.velocityVX_r17 = item ? (int64_t)item->valuedouble : 0;
        item = cJSON_GetObjectItem(ntn_json, "velocityVY_r17");
        mac->ntn_ephemeris.velocityVY_r17 = item ? (int64_t)item->valuedouble : 0;
        item = cJSON_GetObjectItem(ntn_json, "velocityVZ_r17");
        mac->ntn_ephemeris.velocityVZ_r17 = item ? (int64_t)item->valuedouble : 0;
        item = cJSON_GetObjectItem(ntn_json, "kmac_r17");
        mac->ntn_ephemeris.kmac_r17 = item ? item->valueint : 1;
        item = cJSON_GetObjectItem(ntn_json, "ntn_UlSyncValidityDuration_r17");
        mac->ntn_ephemeris.ntn_UlSyncValidityDuration_r17 = item ? item->valueint : 10;
        item = cJSON_GetObjectItem(ntn_json, "ta_Common_r17");
        mac->ntn_ephemeris.ta_Common_r17 = item ? item->valueint : 0;
        item = cJSON_GetObjectItem(ntn_json, "ta_CommonDrift_r17");
        mac->ntn_ephemeris.ta_CommonDrift_r17 = item ? item->valueint : 0;
        item = cJSON_GetObjectItem(ntn_json, "ta_CommonDriftVariant_r17");
        mac->ntn_ephemeris.ta_CommonDriftVariant_r17 = item ? item->valueint : 0;
    }
    return mac;
}

static int parse_gnbs_cfg(nr_model_config_t *config, cJSON *root) {
    cJSON *gNBs = cJSON_GetObjectItem(root, "gNBs");
    if (gNBs) {
        config->num_gNBs = cJSON_GetArraySize(gNBs);
    } else {
        config->num_gNBs = 0;
    }
    config->gNBs = calloc(config->num_gNBs, sizeof(nr_gNB_config_t));
    if (config->gNBs == NULL) {
        free(config);
        LOG_E(CONFIG, "Error calloc gNBs config\n");
        return -1;
    }
    for (int i = 0; i < config->num_gNBs; i++) {
        cJSON *gNB_item = cJSON_GetArrayItem(gNBs, i);
        cJSON *gNB_id = cJSON_GetObjectItem(gNB_item, "gNB_id");
        cJSON *cell_id = cJSON_GetObjectItem(gNB_item, "cell_id");

        if (gNB_id) {
            config->gNBs[i].gNB_id = gNB_id->valueint;
        } else {
            config->gNBs[i].gNB_id = -1;
        }

        if (cell_id) {
            config->gNBs[i].cell_id = cell_id->valueint;
        } else {
            config->gNBs[i].cell_id = -1;
        }

        // Орбитальные параметры gNB (спутника)
        cJSON *altitude_km = cJSON_GetObjectItem(gNB_item, "altitude_km");
        cJSON *inclination_deg = cJSON_GetObjectItem(gNB_item, "inclination_deg");
        cJSON *raan_deg = cJSON_GetObjectItem(gNB_item, "raan_deg");
        cJSON *arg_perigee_deg = cJSON_GetObjectItem(gNB_item, "arg_perigee_deg");
        cJSON *mean_anomaly_deg = cJSON_GetObjectItem(gNB_item, "mean_anomaly_deg");
        cJSON *eccentricity = cJSON_GetObjectItem(gNB_item, "eccentricity");
        cJSON *initial_latitude = cJSON_GetObjectItem(gNB_item, "initial_latitude");
        cJSON *initial_longitude = cJSON_GetObjectItem(gNB_item, "initial_longitude");

        config->gNBs[i].altitude_km = altitude_km ? altitude_km->valuedouble : 600.0;
        config->gNBs[i].inclination_deg = inclination_deg ? inclination_deg->valuedouble : 56.0;
        config->gNBs[i].raan_deg = raan_deg ? raan_deg->valuedouble : 8.302;
        config->gNBs[i].arg_perigee_deg = arg_perigee_deg ? arg_perigee_deg->valuedouble : 0.0;
        config->gNBs[i].mean_anomaly_deg = mean_anomaly_deg ? mean_anomaly_deg->valuedouble : 80.545;
        config->gNBs[i].eccentricity = eccentricity ? eccentricity->valuedouble : 0.001;
        config->gNBs[i].initial_latitude = initial_latitude ? initial_latitude->valuedouble : 0.0;
        config->gNBs[i].initial_longitude = initial_longitude ? initial_longitude->valuedouble : 0.0;

        cJSON *rlc_config = cJSON_GetObjectItem(gNB_item, "rlc_config");
        if (rlc_config) {
            config->gNBs[i].rlc = parse_rlc_config(rlc_config);
            if (config->gNBs[i].rlc == NULL) {
                free(config);
                LOG_E(CONFIG, "Error calloc gNB%d RLC config\n", i);
                return -1;
            }
            /* gNB-side RLC один на все UE (per-UE инстансы создаются из него
             * в MAC), поэтому здесь задаём только базовый seed: конкретной UE
             * генератор пере-сидируется её uid (см. nr_rlc_set_traffic_seed). */
            if (config->gNBs[i].rlc->seed == 0)
                config->gNBs[i].rlc->seed = 0x6e620000u + (uint32_t)i;
        }
        cJSON *mac_config = cJSON_GetObjectItem(gNB_item, "mac_config");
        if (mac_config) {
            config->gNBs[i].mac = parse_gnb_mac_config(mac_config);
            if (config->gNBs[i].mac == NULL) {
                free(config);
                LOG_E(CONFIG, "Error calloc gNB%d MAC config\n", i);
                return -1;
            }
        }

        cJSON *phy_config = cJSON_GetObjectItem(gNB_item, "phy_config");
        if (phy_config) {
            config->gNBs[i].phy = parse_phy_config(phy_config);
            if (config->gNBs[i].phy == NULL) {
                free(config);
                LOG_E(CONFIG, "Error calloc gNB%d PHY config\n", i);
                return -1;
            }
        }
    }
    return 0;
}

void write_rlc_entity(rlc_entity_conf_t *entity, cJSON *root) {

    char mode[][3] = {"AM", "UM", "TM"};
    if (entity->mode < 3) {
        cJSON_AddStringToObject(root, "mode", mode[entity->mode]);
    }

    switch (entity->mode) {
        case RLC_MODE_AM:
            cJSON_AddNumberToObject(root, "t_poll_retransmit", entity->t_poll_retransmit);
            if (entity->t_status_prohibit == NR_RLC_T_STATUS_PROHIBIT_INFINITY)
                cJSON_AddStringToObject(root, "t_status_prohibit", "infinity");
            else
                cJSON_AddNumberToObject(root, "t_status_prohibit", entity->t_status_prohibit);
            cJSON_AddNumberToObject(root, "poll_pdu", entity->poll_pdu);
            cJSON_AddNumberToObject(root, "poll_byte", entity->poll_byte);
            cJSON_AddNumberToObject(root, "max_retx_threshold", entity->max_retx_threshold);
            // fallthrough
        case RLC_MODE_UM:
            cJSON_AddNumberToObject(root, "t_reassembly", entity->t_reassembly);
            cJSON_AddNumberToObject(root, "sn_field_length", entity->sn_field_length);
            cJSON_AddNumberToObject(root, "rx_maxsize", entity->rx_maxsize);
            // fallthrough
        case RLC_MODE_TM:
            cJSON_AddNumberToObject(root, "tx_maxsize", entity->tx_maxsize);
            break;
        default:
            cJSON_AddStringToObject(root, "mode", "??");
            break;
    }

    /* Динамические таймеры RLC AM (см. rlc_entity_conf_t). */
    if (entity->dynamic_timers)
        cJSON_AddTrueToObject(root, "dynamic_timers");
    else
        cJSON_AddFalseToObject(root, "dynamic_timers");
    cJSON_AddNumberToObject(root, "status_prohibit_alpha", entity->status_prohibit_alpha);
    cJSON_AddNumberToObject(root, "status_prohibit_zero_band_ms", entity->status_prohibit_zero_band_ms);
    cJSON_AddNumberToObject(root, "timer_quantum_ms", entity->timer_quantum_ms);
    cJSON_AddNumberToObject(root, "delta_pr_ms", entity->delta_pr_ms);
    cJSON_AddNumberToObject(root, "delta_ra_ms", entity->delta_ra_ms);
    cJSON_AddStringToObject(root, "rtt_source",
                            entity->rtt_source == RLC_RTT_SRC_MEASURED
                                ? "measured" : "ephemeris");
    cJSON_AddNumberToObject(root, "rtt_offset_ms", entity->rtt_offset_ms);
    cJSON_AddNumberToObject(root, "rtt_ewma_beta", entity->rtt_ewma_beta);
    cJSON_AddNumberToObject(root, "t_reassembly_min", entity->t_reassembly_min);
    cJSON_AddNumberToObject(root, "t_reassembly_max", entity->t_reassembly_max);
    cJSON_AddNumberToObject(root, "t_poll_retransmit_min", entity->t_poll_retransmit_min);
    cJSON_AddNumberToObject(root, "t_poll_retransmit_max", entity->t_poll_retransmit_max);
    cJSON_AddNumberToObject(root, "t_status_prohibit_min", entity->t_status_prohibit_min);
    cJSON_AddNumberToObject(root, "t_status_prohibit_max", entity->t_status_prohibit_max);

    /* Генератор трафика (см. traffic_mode_t и rlc_entity_conf_t). */
    cJSON_AddNumberToObject(root, "traffic_mode", entity->traffic_mode);
    cJSON_AddNumberToObject(root, "traffic_pkt_size", entity->traffic_pkt_size);
    cJSON_AddNumberToObject(root, "traffic_pkt_size_min", entity->traffic_pkt_size_min);
    cJSON_AddNumberToObject(root, "traffic_rate_pps", entity->traffic_rate_pps);
    cJSON_AddNumberToObject(root, "traffic_pareto_alpha", entity->traffic_pareto_alpha);
    cJSON_AddNumberToObject(root, "traffic_on_mean_ms", entity->traffic_on_mean_ms);
    cJSON_AddNumberToObject(root, "traffic_off_mean_ms", entity->traffic_off_mean_ms);
    cJSON_AddNumberToObject(root, "traffic_on_ratio", entity->traffic_on_ratio);
    cJSON_AddNumberToObject(root, "traffic_onoff_pareto_alpha",
                            entity->traffic_onoff_pareto_alpha);
}

void write_rlc_cfg(rlc_config_t *rlc_config, cJSON *root) {

    cJSON *rlc = cJSON_AddObjectToObject(root, "rlc_config");
    /* seed генератора трафика (для воспроизводимости прогонов). */
    cJSON_AddNumberToObject(rlc, "seed", rlc_config->seed);
    cJSON *srb = cJSON_AddObjectToObject(rlc, "srb");

    char buf[8];
    for (int s = 0; s < MAX_SRBS_PER_INST; s++) {
        if (rlc_config->srb[s]) {
            snprintf(buf, sizeof(buf), "%d", s);
            cJSON *srbx = cJSON_AddObjectToObject(srb, buf);
            write_rlc_entity(rlc_config->srb[s], srbx);
        }
    }

    cJSON *drb =  cJSON_AddObjectToObject(rlc, "drb");
    for (int d = 0; d < MAX_DRBS_PER_INST; d++) {
        if (rlc_config->drb[d]) {
            snprintf(buf, sizeof(buf), "%d", d);
            cJSON *drbx = cJSON_AddObjectToObject(drb, buf);
            write_rlc_entity(rlc_config->drb[d], drbx);
        }
    }

}

int write_ues_cfg(nr_model_config_t *cfg, FILE *file) {

    cJSON *root = cJSON_CreateObject();
    if (!root) return -1;

    cJSON *UEs_root = cJSON_AddArrayToObject(root, "UEs");
    cJSON*hz = cJSON_AddObjectToObject(UEs_root, "rlc_config");
    for (int i = 0; i < cfg->num_UEs; i++) {
        nr_ue_config_t *UE = &cfg->UEs[i];

        cJSON_AddNumberToObject(hz, "ue_id", UE->ue_id);
        cJSON_AddNumberToObject(hz, "cell_id", UE->cell_id);

        if (UE->rlc) {
            write_rlc_cfg(UE->rlc, hz);
        }
        // write_mac_cfg();
        // write_phy_cfg();
    }


    char *json_str = cJSON_Print(root);
    fputs(json_str, file);

    // Освобождаем память
    cJSON_Delete(root);
    free(json_str);
    return 0;
}

int save_json_file(nr_model_config_t **config_p, const char *filename) {

    if (config_p == NULL) {
        LOG_W(CONFIG, "Empty config in save_json_file\n");
        return -1;
    }
    if (*config_p == NULL) {
        if ((*config_p = (nr_model_config_t*)calloc(1, sizeof(nr_model_config_t))) == NULL) {
            LOG_E(CONFIG, "Error calloc config\n");
            return -1;
        }
    }
    nr_model_config_t *cfg = *config_p;

    FILE *file = fopen(filename, "w");
    if (!file) {
        LOG_E(CONFIG, "Error opening file %s\n", filename);
        return -1;
    }

    
    if (write_ues_cfg(cfg, file) < 0) {
        LOG_E(CONFIG, "Error write UEs to config\n");
        return -1;
    }

    // if (write_gnbs_cfg(cfg, file) < 0) {
    //     LOG_E(CONFIG, "Error write gNBs to config\n");
    //     return -1;
    // }


    fclose(file);

    return 0;
}

nr_model_config_t *parse_json_file(const char *filename) {

    if (!is_valid_file_path(filename)) {
        LOG_E(CONFIG, "Invalid file path: %s\n", filename);
        return NULL; 
    }

    FILE *file = fopen(filename, "r");
    if (!file) {
        LOG_E(CONFIG, "Error opening file %s\n", filename);
        return NULL;
    }

    fseek(file, 0, SEEK_END);
    long length = ftell(file);
    fseek(file, 0, SEEK_SET);
    char *data = (char*)malloc(length + 1);
    fread(data, 1, length, file);
    fclose(file);
    data[length] = '\0';

    cJSON *root = cJSON_Parse(data);
    free(data);
    if (!root) {
        LOG_E(CONFIG, "Error parsing JSON\n");
        return NULL;
    }

    nr_model_config_t *config = (nr_model_config_t*)calloc(1, sizeof(nr_model_config_t));
    if (config == NULL) {
        LOG_E(CONFIG, "Error calloc config\n");
        return NULL;
    }

    if (parse_gnbs_cfg(config, root) < 0) {
        LOG_E(CONFIG, "Error parse gNBs from config\n");
    }

    if (parse_ues_cfg(config, root) < 0) {
        LOG_E(CONFIG, "Error parse UEs from config\n");
        return NULL;
    }
    cJSON_Delete(root);
    return config;
}

/* Печатает параметры RTT-адаптации AM-таймеров (уравнения (11)-(13)):
 *   t_StatusProhibit = alpha * RTT
 *   t_PollRetransmit = RTT + T_proc + T_sched,UL + t_StatusProhibit + delta_PR
 *   t_Reassembly     = T_grant + delta_RY
 * Раньше эти поля не попадали в текстовый дамп конфига (они были только в JSON
 * при сохранении), поэтому alpha и защитные интервалы не были видны в логе
 * прогона. Печатаем их в том же формате key: value, что и остальной конфиг —
 * чтобы значения можно было разобрать из лога и проверить расчёт вручную. */
static void print_rlc_dynamic_params(const rlc_entity_conf_t *e) {
    if (!e) {
        return;
    }
    printf("    dynamic_timers: %s\n", e->dynamic_timers ? "true" : "false");
    if (!e->dynamic_timers) {
        return;
    }
    printf("    status_prohibit_alpha: %.2f\n", e->status_prohibit_alpha);
    printf("    status_prohibit_zero_band_ms: %.2f\n", e->status_prohibit_zero_band_ms);
    printf("    timer_quantum_ms: %.2f\n", e->timer_quantum_ms);
    printf("    delta_pr_ms: %.2f\n", e->delta_pr_ms);
    printf("    delta_ra_ms: %.2f\n", e->delta_ra_ms);
    /* Формулы (для проверки вручную; см. rlc_config.h):
     *   t_SP = clamp(alpha*RTT, SP_min, SP_max)
     *   t_PR = clamp(RTT + t_SP + delta_PR, PR_min, PR_max)
     *   t_RA = clamp(RTT + delta_RA, RA_min, RA_max) */
    printf("    formulas: t_SP = clamp(alpha*RTT, min, max); "
           "t_PR = clamp(RTT + t_SP + delta_PR, min, max); "
           "t_RA = clamp(RTT + delta_RA, min, max)\n");
    printf("    rtt_source: %s\n",
           e->rtt_source == RLC_RTT_SRC_MEASURED ? "measured" : "ephemeris");
    printf("    rtt_offset_ms: %.2f\n", e->rtt_offset_ms);
    printf("    rtt_ewma_beta: %.2f\n", e->rtt_ewma_beta);
    /* Диапазоны [_min,_max] в мс; < 0 = таймер не адаптируется. */
    if (e->t_reassembly_min >= 0)
        printf("    t_reassembly_min: %d\n", e->t_reassembly_min);
    if (e->t_reassembly_max >= 0)
        printf("    t_reassembly_max: %d\n", e->t_reassembly_max);
    if (e->t_poll_retransmit_min >= 0)
        printf("    t_poll_retransmit_min: %d\n", e->t_poll_retransmit_min);
    if (e->t_poll_retransmit_max >= 0)
        printf("    t_poll_retransmit_max: %d\n", e->t_poll_retransmit_max);
    if (e->t_status_prohibit_min >= 0)
        printf("    t_status_prohibit_min: %d\n", e->t_status_prohibit_min);
    if (e->t_status_prohibit_max >= 0)
        printf("    t_status_prohibit_max: %d\n", e->t_status_prohibit_max);
}

void print_config_rlc(rlc_config_t *rlc) {
    if (!rlc) {
        return;
    }
    printf("=== RLC Configuration ===\n\n");

    for (int s = 0; s < MAX_SRBS_PER_INST; s++) {
        if (rlc->srb[s]) {
            printf("  SRB%d Configuration:\n", s);
            printf("    t_poll_retransmit: %d\n", rlc->srb[s]->t_poll_retransmit);
            if (rlc->srb[s]->t_status_prohibit == NR_RLC_T_STATUS_PROHIBIT_INFINITY)
                printf("    t_status_prohibit: infinity\n");
            else
                printf("    t_status_prohibit: %d\n", rlc->srb[s]->t_status_prohibit);
            printf("    poll_pdu: %d\n", rlc->srb[s]->poll_pdu);
            printf("    poll_byte: %d\n", rlc->srb[s]->poll_byte);
            printf("    max_retx_threshold: %d\n", rlc->srb[s]->max_retx_threshold);
            printf("    t_reassembly: %d\n", rlc->srb[s]->t_reassembly);
            printf("    sn_field_length: %d\n", rlc->srb[s]->sn_field_length);
            printf("    rx_maxsize: %d\n", rlc->srb[s]->rx_maxsize);
            printf("    tx_maxsize: %d\n", rlc->srb[s]->tx_maxsize);
            printf("    traffic_mode: %d\n", rlc->srb[s]->traffic_mode);
            printf("    traffic_pkt_size: %d\n", rlc->srb[s]->traffic_pkt_size);
            printf("    traffic_pkt_size_min: %d\n", rlc->srb[s]->traffic_pkt_size_min);
            printf("    traffic_rate_pps: %.2f\n", rlc->srb[s]->traffic_rate_pps);
            printf("    traffic_pareto_alpha: %.2f\n", rlc->srb[s]->traffic_pareto_alpha);
            printf("    traffic_onoff_pareto_alpha: %.2f (0 = exponential phases)\n",
                   rlc->srb[s]->traffic_onoff_pareto_alpha);
            print_rlc_dynamic_params(rlc->srb[s]);
            printf("\n");
        }
    }
    for (int d = 0; d < MAX_DRBS_PER_INST; d++) {
        if (rlc->drb[d]) {
            printf("  DRB%d Configuration:\n", d);
            printf("    t_poll_retransmit: %d\n", rlc->drb[d]->t_poll_retransmit);
            if (rlc->drb[d]->t_status_prohibit == NR_RLC_T_STATUS_PROHIBIT_INFINITY)
                printf("    t_status_prohibit: infinity\n");
            else
                printf("    t_status_prohibit: %d\n", rlc->drb[d]->t_status_prohibit);
            printf("    poll_pdu: %d\n", rlc->drb[d]->poll_pdu);
            printf("    poll_byte: %d\n", rlc->drb[d]->poll_byte);
            printf("    max_retx_threshold: %d\n", rlc->drb[d]->max_retx_threshold);
            printf("    t_reassembly: %d\n", rlc->drb[d]->t_reassembly);
            printf("    sn_field_length: %d\n", rlc->drb[d]->sn_field_length);
            printf("    rx_maxsize: %d\n", rlc->drb[d]->rx_maxsize);
            printf("    tx_maxsize: %d\n", rlc->drb[d]->tx_maxsize);
            printf("    traffic_mode: %d\n", rlc->drb[d]->traffic_mode);
            printf("    traffic_pkt_size: %d\n", rlc->drb[d]->traffic_pkt_size);
            printf("    traffic_pkt_size_min: %d\n", rlc->drb[d]->traffic_pkt_size_min);
            printf("    traffic_rate_pps: %.2f\n", rlc->drb[d]->traffic_rate_pps);
            printf("    traffic_pareto_alpha: %.2f\n", rlc->drb[d]->traffic_pareto_alpha);
            printf("    traffic_onoff_pareto_alpha: %.2f (0 = exponential phases)\n",
                   rlc->drb[d]->traffic_onoff_pareto_alpha);
            print_rlc_dynamic_params(rlc->drb[d]);
            printf("\n");
        }
    }
}

void print_config_gnb_mac(gnb_mac_config_t *config) {

    if (!config) {
        return;
    }

    printf("=== gNB MAC Configuration ===\n\n");
    
    // Основные параметры
    printf("Basic Parameters:\n");
    printf("  ID: %u\n", config->id);
    printf("  Numerology: %d\n", config->numerology);
    printf("  minRXTXTIME: %d\n", config->minRXTXTIME);
    printf("  sib1_tda: %d\n", config->sib1_tda);
    printf("  pusch_AntennaPorts: %d\n", config->pusch_AntennaPorts);
    printf("  do_CSIRS: %d\n", config->do_CSIRS);
    printf("  do_SRS: %d\n", config->do_SRS);
    printf("  force_256qam_off: %s\n", config->force_256qam_off ? "true" : "false");
    printf("  force_UL256qam_off: %s\n", config->force_UL256qam_off ? "true" : "false");
    printf("  use_deltaMCS: %s\n", config->use_deltaMCS ? "true" : "false");
    printf("  maxMIMO_layers: %d\n", config->maxMIMO_layers);
    printf("  disable_harq: %s\n", config->disable_harq ? "true" : "false");
    printf("  num_dlharq: %d\n", config->num_dlharq);
    printf("  num_ulharq: %d\n", config->num_ulharq);
    printf("  dl_harq_rounds: %d\n", config->dl_harq_rounds);
    printf("  ul_harq_rounds: %d\n", config->ul_harq_rounds);
    printf("  adaptive_mcs_dl: %s\n", config->adaptive_mcs_dl ? "true" : "false");
    printf("  adaptive_mcs_ul: %s\n", config->adaptive_mcs_ul ? "true" : "false");
    printf("  ul_full_buffer: %s\n", config->ul_full_buffer ? "true" : "false");
    printf("  ul_bsr_window_scale: %.2f\n", config->ul_bsr_window_scale);
    printf("  ul_bsr_age_comp: %s  margin: %.0f B  age_max: %d sl  joint_fairness: %s  kappa: %.2f\n",
           config->ul_bsr_age_comp ? "true" : "false",
           config->ul_bsr_margin_bytes,
           config->ul_bsr_age_max_slots,
           config->joint_fairness ? "true" : "false",
           config->joint_fairness_kappa);
    printf("  ul_pred_grant_mode: %d  horizon: %.2f RTT  tau: %.0f ms  margin: %.0f B\n",
           config->ul_pred_grant_mode, config->ul_pred_horizon_rtt,
           config->ul_pred_rate_tau_ms, config->ul_pred_margin_bytes);
    /* Новые ключи (Ф5): проактивный мин-грант, тесты рассогласования, λ,
     * risk-aware PF. Печатаются всегда — так видно, что реально применилось. */
    printf("  ul_min_grant_mode: %d\n", config->ul_min_grant_mode);
    printf("  ul_min_grant_prd: %d slots\n", config->ul_min_grant_prd);
    printf("  ul_min_grant_prb: %d\n", config->ul_min_grant_prb);
    printf("  ul_min_grant_adaptive: %s\n", config->ul_min_grant_adaptive ? "true" : "false");
    printf("  ul_proactive_w_target: %.2f  eta: %.3f\n",
           config->ul_proactive_w_target, config->ul_proactive_eta);
    printf("  ulsch_max_frame_inactivity: %d frames\n", config->ulsch_max_frame_inactivity);
    printf("  bler_curve_offset_db: %.2f  csi_delay_scale: %.2f  pred_sigma_scale: %.2f\n",
           config->bler_curve_offset_db, config->csi_delay_scale,
           config->pred_sigma_scale);
    /* Бейзлайн «фиксированный отступ»: печатаем всегда — видно, что применилось
     * (ключ действует только в band-ветке, pred_mcs_rule = 0). */
    printf("  pred_const_backoff_db: %.2f (band baseline, 0 = off)\n",
           config->pred_const_backoff_db);
    printf("  pred_olla: up=%.2f down=%.4f max=%.2f min=%.2f rate=%.2f\n",
           config->pred_olla_up_db, config->pred_olla_down_db,
           config->pred_olla_max_db, config->pred_olla_min_db,
           config->pred_olla_rate_max);
    printf("  pred_lambda_eta: %.3f  pred_lambda_max: %.2f  pred_lambda_fb: %s\n",
           config->pred_lambda_eta, config->pred_lambda_max,
           config->pred_lambda_fb ? "real_crc/harq" : "draw");
    printf("  pred_lambda_rate_max: %.2f dB/s  pred_lambda_dl_weight: %.2f"
           " (0 = UL-CRC only, >0 = +DL RLC STATUS)\n",
           config->pred_lambda_rate_max, config->pred_lambda_dl_weight);
    printf("  risk_aware_pf: %s  alpha: %.2f\n", config->risk_aware_pf ? "on" : "off",
           config->risk_aware_pf_alpha);
    printf("  dl_min_mcs: %d\n", config->dl_min_mcs);
    printf("  dl_max_mcs: %d\n", config->dl_max_mcs);
    printf("  ul_min_mcs: %d\n", config->ul_min_mcs);
    printf("  ul_max_mcs: %d\n", config->ul_max_mcs);
    printf("  do_SINR: %s\n", config->do_SINR ? "true" : "false");
    /* --- SDM: многолучевые помехи и выбор луча (см. nr_sdm_config_t) -------- */
    printf("  sdm_mode: %d (beams=%d, activity=%s, theta_3dB=%.2f deg, SLL=%.1f dB,"
           " iso=%.1f dB, eta=%.2f, array %dx%d, hyst=%.1f dB, rsrp_report=%d)\n",
           config->sdm.mode, config->beam_num,
           config->sdm.activity_ewma ? "ewma" : "slot", config->sdm.theta_3db_deg,
           config->sdm.sll_db, config->sdm.iso_extra_db, config->sdm.eta,
           config->sdm.n_az, config->sdm.n_el, config->sdm.beam_hyst_db,
           config->sdm.rsrp_report);
    printf("  sdm geometry: beam_cells=%d (fallback_radius=%.0f km)\n",
           config->num_beam_cells, config->sdm.fallback_radius_km);
    printf("  beam_mac_hyst_db: %.1f dB\n", config->beam_mac_hyst_db);
    printf("  cc_assoc: mode=%d (0 static,1 load,2 sinr-load), load_weight=%.1f dB/UE, sinr_margin=%.1f dB\n",
           config->cc_assoc_mode, config->cc_assoc_load_weight_db,
           config->cc_assoc_sinr_margin_db);
    printf("  keep_ue_stats_on_rlf: %s\n", config->keep_ue_stats_on_rlf ? "true" : "false");
    printf("  disable_rlf: %s\n", config->disable_rlf ? "true" : "false");
    /* Б3/Б4: печатаем только когда включено — иначе лог старых конфигов
     * изменился бы (проверка бит-в-бит по эталону). */
    if (config->prach_gate_by_schedule)
        printf("  prach_gate_by_schedule: %d (PRACH gate by hop schedule)\n",
               config->prach_gate_by_schedule);
    if (config->discovery_report)
        printf("  discovery_report: %d ([discovery] detection metric)\n",
               config->discovery_report);
    if (config->cell_hop_policy != 0)
        printf("  cell_hop_policy: %d (%s), pf_alpha=%.3f (runtime DL cell selection)\n",
               config->cell_hop_policy,
               config->cell_hop_policy == 1 ? "rr" : config->cell_hop_policy == 2 ? "pf" :
               config->cell_hop_policy == 3 ? "maxci" :
               config->cell_hop_policy == 4 ? "drr(w)":
               config->cell_hop_policy == 5 ? "pfue" : "cdrr",
               config->cell_hop_pf_alpha);
    if (config->prach_delta_ms > 0.0)
        printf("  prach_delta_ms: %.3f (bc->prach gap in two-period schedule)\n",
               config->prach_delta_ms);
    /* Внутрисотовый планировщик UE (task A5). Как и cell_hop_policy, печатаем
     * только не-дефолт: иначе лог старых конфигов (pf) изменился бы и проверка
     * бит-в-бит по эталону перестала работать. */
    if (config->ue_sched_policy != 0)
        printf("  ue_sched_policy: %d (%s), pf_starvation alpha=%.3f max=%.3f "
               "(intra-cell UE selection, DL+UL)\n",
               config->ue_sched_policy,
               config->ue_sched_policy == 1 ? "rr" : config->ue_sched_policy == 2 ? "maxci" : "drr",
               config->pf_starvation_alpha, config->pf_starvation_max);
    printf("\n");

    // PDSCH Antenna Ports
    printf("PDSCH Antenna Ports:\n");
    printf("  N1: %d\n", config->pdsch_AntennaPorts.N1);
    printf("  N2: %d\n", config->pdsch_AntennaPorts.N2);
    printf("  XP: %d\n", config->pdsch_AntennaPorts.XP);
    printf("\n");

    // Serving Cell Config Common
    printf("Serving Cell Config Common:\n");
    printf("  physCellId: %ld\n", config->scc.physCellId);
    printf("  n_TimingAdvanceOffset: %ld\n", config->scc.n_TimingAdvanceOffset);
    printf("  ssbSubcarrierSpacing: %ld\n", config->scc.ssbSubcarrierSpacing);
    printf("  absoluteFrequencySSB: %u\n", config->scc.absoluteFrequencySSB);
    printf("  dl_frequencyBand: %u\n", config->scc.dl_frequencyBand);
    printf("  dl_absoluteFrequencyPointA: %u\n", config->scc.dl_absoluteFrequencyPointA);
    printf("  dl_offsetToCarrier: %u\n", config->scc.dl_offsetToCarrier);
    printf("  dl_subcarrierSpacing: %u\n", config->scc.dl_subcarrierSpacing);
    printf("  dl_carrierBandwidth: %u\n", config->scc.dl_carrierBandwidth);
    printf("  initialDLBWPlocationAndBandwidth: %u\n", config->scc.initialDLBWPlocationAndBandwidth);
    printf("  initialDLBWPsubcarrierSpacing: %u\n", config->scc.initialDLBWPsubcarrierSpacing);
    printf("  initialDLBWPcontrolResourceSetZero: %u\n", config->scc.initialDLBWPcontrolResourceSetZero);
    printf("  initialDLBWPsearchSpaceZero: %u\n", config->scc.initialDLBWPsearchSpaceZero);
    printf("  ul_frequencyBand: %u\n", config->scc.ul_frequencyBand);
    printf("  ul_absoluteFrequencyPointA: %u\n", config->scc.ul_absoluteFrequencyPointA);
    printf("  ul_offsetToCarrier: %u\n", config->scc.ul_offsetToCarrier);
    printf("  ul_subcarrierSpacing: %u\n", config->scc.ul_subcarrierSpacing);
    printf("  ul_carrierBandwidth: %u\n", config->scc.ul_carrierBandwidth);
    printf("  pMax: %d\n", config->scc.pMax);
    printf("  initialULBWPlocationAndBandwidth: %u\n", config->scc.initialULBWPlocationAndBandwidth);
    printf("  initialULBWPsubcarrierSpacing: %u\n", config->scc.initialULBWPsubcarrierSpacing);
    printf("  prach_ConfigurationIndex: %u\n", config->scc.prach_ConfigurationIndex);
    printf("  prach_msg1_FDM: %u\n", config->scc.prach_msg1_FDM);
    printf("  prach_msg1_FrequencyStart: %u\n", config->scc.prach_msg1_FrequencyStart);
    printf("  zeroCorrelationZoneConfig: %u\n", config->scc.zeroCorrelationZoneConfig);
    printf("  preambleReceivedTargetPower: %d\n", config->scc.preambleReceivedTargetPower);
    printf("  preambleTransMax: %u\n", config->scc.preambleTransMax);
    printf("  powerRampingStep: %u\n", config->scc.powerRampingStep);
    printf("  ra_ResponseWindow: %u\n", config->scc.ra_ResponseWindow);
    printf("  ra_ResponseWindow_v1700_slots: %d (0 = off)\n",
           config->scc.ra_ResponseWindow_v1700_slots);
    printf("  ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR: %u\n", config->scc.ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR);
    printf("  ssb_perRACH_OccasionAndCB_PreamblesPerSSB: %u\n", config->scc.ssb_perRACH_OccasionAndCB_PreamblesPerSSB);
    printf("  ra_ContentionResolutionTimer: %u\n", config->scc.ra_ContentionResolutionTimer);
    printf("  rsrp_ThresholdSSB: %u\n", config->scc.rsrp_ThresholdSSB);
    printf("  prach_RootSequenceIndex_PR: %u\n", config->scc.prach_RootSequenceIndex_PR);
    printf("  prach_RootSequenceIndex: %u\n", config->scc.prach_RootSequenceIndex);
    printf("  msg1_SubcarrierSpacing: %u\n", config->scc.msg1_SubcarrierSpacing);
    printf("  restrictedSetConfig: %u\n", config->scc.restrictedSetConfig);
    printf("  msg3_DeltaPreamble: %u\n", config->scc.msg3_DeltaPreamble);
    printf("  p0_NominalWithGrant: %d\n", config->scc.p0_NominalWithGrant);
    printf("  pucchGroupHopping: %u\n", config->scc.pucchGroupHopping);
    printf("  hoppingId: %u\n", config->scc.hoppingId);
    printf("  p0_nominal: %d\n", config->scc.p0_nominal);
    printf("  ssb_periodicityServingCell: %u\n", config->scc.ssb_periodicityServingCell);
    printf("  dmrs_TypeA_Position: %u\n", config->scc.dmrs_TypeA_Position);
    printf("  subcarrierSpacing: %u\n", config->scc.subcarrierSpacing);
    printf("  referenceSubcarrierSpacing: %u\n", config->scc.referenceSubcarrierSpacing);
    printf("  dl_UL_TransmissionPeriodicity: %u\n", config->scc.dl_UL_TransmissionPeriodicity);
    printf("  nrofDownlinkSlots: %u\n", config->scc.nrofDownlinkSlots);
    printf("  nrofDownlinkSymbols: %u\n", config->scc.nrofDownlinkSymbols);
    printf("  nrofUplinkSlots: %u\n", config->scc.nrofUplinkSlots);
    printf("  nrofUplinkSymbols: %u\n", config->scc.nrofUplinkSymbols);
    printf("  ssPBCH_BlockPower: %d\n", config->scc.ssPBCH_BlockPower);
    printf("\n");

    // MAC Timers
    printf("MAC Timers:\n");
    printf("  sr_ProhibitTimer: %d\n", config->timer_config.sr_ProhibitTimer);
    printf("  sr_TransMax: %d\n", config->timer_config.sr_TransMax);
    printf("  sr_ProhibitTimer_v1700: %d\n", config->timer_config.sr_ProhibitTimer_v1700);
    printf("  t300: %d\n", config->timer_config.t300);
    printf("  t301: %d\n", config->timer_config.t301);
    printf("  t310: %d\n", config->timer_config.t310);
    printf("  n310: %d\n", config->timer_config.n310);
    printf("  t311: %d\n", config->timer_config.t311);
    printf("  n311: %d\n", config->timer_config.n311);
    printf("  t319: %d\n", config->timer_config.t319);
    printf("\n");

    // Beamforming weights
    printf("Beamforming Weights:\n");
    printf("  nb_bfw[0]: %d\n", config->nb_bfw[0]);
    printf("  nb_bfw[1]: %d\n", config->nb_bfw[1]);
    printf("\n");

    // Bandwidth list
    // printf("Bandwidth List (size: %d):\n", config->bw_list_size);
    // for (int i = 0; i < config->bw_list_size; i++) {
    //     printf("  bw_list[%d]: %d\n", i, config->bw_list[i]);
    // }
    // printf("\n");

    // Aggregation level candidates
    printf("Aggregation Level Candidates:\n");
    for (int i = 0; i < NUM_PDCCH_AGG_LEVELS; i++) {
        printf("  num_agg_level_candidates[%d]: %d\n", i, config->num_agg_level_candidates[i]);
    }
    printf("\n");

    // RedCap configuration
    if (config->redcap) {
        printf("RedCap Configuration:\n");
        printf("  cellBarredRedCap1Rx_r17: %d\n", config->redcap->cellBarredRedCap1Rx_r17);
        printf("  cellBarredRedCap2Rx_r17: %d\n", config->redcap->cellBarredRedCap2Rx_r17);
        printf("  intraFreqReselectionRedCap_r17: %u\n", config->redcap->intraFreqReselectionRedCap_r17);
        printf("\n");
    } else {
        printf("RedCap Configuration: NULL\n\n");
    }
}

void print_config(const nr_model_config_t *config) {
    if (config == NULL) {
        return;
    }

    printf("Config params\n{\n");
    printf("UEs: %d\n", config->num_UEs);
    for (int i = 0; i < config->num_UEs; i++) {
        printf("UE ID: %d\n", config->UEs[i].ue_id);
        if (config->UEs[i].rlc) {
            print_config_rlc(config->UEs[i].rlc);
        }

        if (config->UEs[i].mac) {
            // print_ue_mac(config->UEs[i].mac);
        }
    }
    printf("\n");

    printf("gNBs: %d\n", config->num_gNBs);
    for (int i = 0; i < config->num_gNBs; i++) {
        printf("gNB ID: %d\n", config->gNBs[i].gNB_id);
        if (config->gNBs[i].rlc) {
            print_config_rlc(config->gNBs[i].rlc);
        }
        if (config->gNBs[i].mac) {
            print_config_gnb_mac(config->gNBs[i].mac);
        }
    }

    printf("}\n");
}