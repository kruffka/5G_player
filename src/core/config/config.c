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
        if (v < TRAFFIC_OFF || v > TRAFFIC_CBR)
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
            entity->t_poll_retransmit = cJSON_GetObjectItem(entity_json, "t_poll_retransmit")->valueint;
            entity->poll_pdu = cJSON_GetObjectItem(entity_json, "poll_pdu")->valueint;
            entity->poll_byte = cJSON_GetObjectItem(entity_json, "poll_byte")->valueint;
            entity->max_retx_threshold = cJSON_GetObjectItem(entity_json, "max_retx_threshold")->valueint;
        } // fallthrough
        case RLC_MODE_UM:
            entity->t_reassembly = cJSON_GetObjectItem(entity_json, "t_reassembly")->valueint;
            entity->sn_field_length = cJSON_GetObjectItem(entity_json, "sn_field_length")->valueint;
            entity->rx_maxsize = cJSON_GetObjectItem(entity_json, "rx_maxsize")->valueint;
            // fallthrough
        case RLC_MODE_TM:
            entity->tx_maxsize = cJSON_GetObjectItem(entity_json, "tx_maxsize")->valueint;
            break;
        default:
            break;
    }

    /* Динамические таймеры RLC AM — опционально, по умолчанию выключено.
     * alpha (t_SP = alpha*RTT) — параметр исследования: по умолчанию 0.1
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
    return phy;
}

/* Разбор массива component_carriers: массив объектов с тем же набором полей,
 * что и "scc" (NRconfig_servingCellConfigCommon_t). Заполняет scc_list и
 * возвращает число CC. Вызывать до обращения к элементам списка. */
static int parse_component_carriers(cJSON *cc_json, NRconfig_servingCellConfigCommon_t scc_list[])
{
    if (!cc_json || !cJSON_IsArray(cc_json))
        return 0;
    int n = 0;
    cJSON *item = NULL;
    cJSON_ArrayForEach(item, cc_json) {
        if (n >= MAX_CC_CONFIG)
            break;
        parse_serving_cell_config(item, &scc_list[n]);
        n++;
    }
    return n;
}

ue_mac_config_t *parse_ue_mac_config(cJSON *mac_config) {

    ue_mac_config_t *mac = calloc(1, sizeof(ue_mac_config_t));
    if (mac == NULL) {
        return NULL;
    }
    
    mac->dl_CarrierFreq = (uint64_t)cJSON_GetObjectItem(mac_config, "dl_CarrierFreq")->valuedouble;
    mac->N_RB_DL = cJSON_GetObjectItem(mac_config, "N_RB_DL")->valueint;
    mac->numerology = cJSON_GetObjectItem(mac_config, "numerology")->valueint;

    /* Опционально: список component_carriers [{dl_CarrierFreq, N_RB_DL}, ...].
     * Первый элемент по построению согласован с полями CC0 выше. */
    {
        cJSON *ccs = cJSON_GetObjectItem(mac_config, "component_carriers");
        if (ccs && cJSON_IsArray(ccs)) {
            int n = 0;
            cJSON *item = NULL;
            cJSON_ArrayForEach(item, ccs) {
                if (n >= MAX_CC_CONFIG)
                    break;
                cJSON *j_f = cJSON_GetObjectItem(item, "dl_CarrierFreq");
                cJSON *j_rb = cJSON_GetObjectItem(item, "N_RB_DL");
                mac->dl_CarrierFreq_list[n] = j_f && cJSON_IsNumber(j_f) ? (uint64_t)j_f->valuedouble : mac->dl_CarrierFreq;
                mac->N_RB_DL_list[n] = j_rb && cJSON_IsNumber(j_rb) ? j_rb->valueint : mac->N_RB_DL;
                n++;
            }
            if (n == 0) {
                mac->dl_CarrierFreq_list[0] = mac->dl_CarrierFreq;
                mac->N_RB_DL_list[0] = mac->N_RB_DL;
                n = 1;
            }
            mac->num_cc = n;
        } else {
            mac->dl_CarrierFreq_list[0] = mac->dl_CarrierFreq;
            mac->N_RB_DL_list[0] = mac->N_RB_DL;
            mac->num_cc = 1;
        }
        cJSON *j_cci = cJSON_GetObjectItem(mac_config, "cc_index");
        mac->cc_index = (j_cci && cJSON_IsNumber(j_cci)) ? j_cci->valueint : 0;
        if (mac->cc_index < 0)
            mac->cc_index = 0;
        if (mac->cc_index >= mac->num_cc)
            mac->cc_index = mac->num_cc - 1;
    }

    /* Опциональная поддержка нескольких CC у UE:
     * component_carriers: [{dl_CarrierFreq, N_RB_DL}, ...] (CC0 = dl_CarrierFreq/N_RB_DL).
     * cc_index — сота (CC), к которой подключается UE (по умолчанию 0). */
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

    scc->physCellId = cJSON_GetObjectItem(scc_json, "physCellId")->valueint;
    scc->n_TimingAdvanceOffset = cJSON_GetObjectItem(scc_json, "n_TimingAdvanceOffset")->valueint;
    scc->ssbSubcarrierSpacing = cJSON_GetObjectItem(scc_json, "ssbSubcarrierSpacing")->valueint;
    scc->absoluteFrequencySSB = cJSON_GetObjectItem(scc_json, "absoluteFrequencySSB")->valueint;
    scc->dl_frequencyBand = cJSON_GetObjectItem(scc_json, "dl_frequencyBand")->valueint;
    scc->dl_absoluteFrequencyPointA = cJSON_GetObjectItem(scc_json, "dl_absoluteFrequencyPointA")->valueint;
    scc->dl_offsetToCarrier = cJSON_GetObjectItem(scc_json, "dl_offsetToCarrier")->valueint;
    scc->dl_subcarrierSpacing = cJSON_GetObjectItem(scc_json, "dl_subcarrierSpacing")->valueint;
    scc->dl_carrierBandwidth = cJSON_GetObjectItem(scc_json, "dl_carrierBandwidth")->valueint;
    scc->initialDLBWPlocationAndBandwidth = cJSON_GetObjectItem(scc_json, "initialDLBWPlocationAndBandwidth")->valueint;
    scc->initialDLBWPsubcarrierSpacing = cJSON_GetObjectItem(scc_json, "initialDLBWPsubcarrierSpacing")->valueint;
    scc->initialDLBWPcontrolResourceSetZero = cJSON_GetObjectItem(scc_json, "initialDLBWPcontrolResourceSetZero")->valueint;
    scc->initialDLBWPsearchSpaceZero = cJSON_GetObjectItem(scc_json, "initialDLBWPsearchSpaceZero")->valueint;
    scc->ul_frequencyBand = cJSON_GetObjectItem(scc_json, "ul_frequencyBand")->valueint;
    scc->ul_absoluteFrequencyPointA = cJSON_GetObjectItem(scc_json, "ul_absoluteFrequencyPointA")->valueint;
    scc->ul_offsetToCarrier = cJSON_GetObjectItem(scc_json, "ul_offsetToCarrier")->valueint;
    scc->ul_subcarrierSpacing = cJSON_GetObjectItem(scc_json, "ul_subcarrierSpacing")->valueint;
    scc->ul_carrierBandwidth = cJSON_GetObjectItem(scc_json, "ul_carrierBandwidth")->valueint;
    scc->pMax = cJSON_GetObjectItem(scc_json, "pMax")->valueint;
    scc->initialULBWPlocationAndBandwidth = cJSON_GetObjectItem(scc_json, "initialULBWPlocationAndBandwidth")->valueint;
    scc->initialULBWPsubcarrierSpacing = cJSON_GetObjectItem(scc_json, "initialULBWPsubcarrierSpacing")->valueint;
    scc->prach_ConfigurationIndex = cJSON_GetObjectItem(scc_json, "prach_ConfigurationIndex")->valueint;
    scc->prach_msg1_FDM = cJSON_GetObjectItem(scc_json, "prach_msg1_FDM")->valueint;
    scc->prach_msg1_FrequencyStart = cJSON_GetObjectItem(scc_json, "prach_msg1_FrequencyStart")->valueint;
    scc->zeroCorrelationZoneConfig = cJSON_GetObjectItem(scc_json, "zeroCorrelationZoneConfig")->valueint;
    scc->preambleReceivedTargetPower = cJSON_GetObjectItem(scc_json, "preambleReceivedTargetPower")->valueint;
    scc->preambleTransMax = cJSON_GetObjectItem(scc_json, "preambleTransMax")->valueint;
    scc->powerRampingStep = cJSON_GetObjectItem(scc_json, "powerRampingStep")->valueint;
    scc->ra_ResponseWindow = cJSON_GetObjectItem(scc_json, "ra_ResponseWindow")->valueint;
    scc->ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR = cJSON_GetObjectItem(scc_json, "ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR")->valueint;
    scc->ssb_perRACH_OccasionAndCB_PreamblesPerSSB = cJSON_GetObjectItem(scc_json, "ssb_perRACH_OccasionAndCB_PreamblesPerSSB")->valueint;
    scc->ra_ContentionResolutionTimer = cJSON_GetObjectItem(scc_json, "ra_ContentionResolutionTimer")->valueint;
    scc->rsrp_ThresholdSSB = cJSON_GetObjectItem(scc_json, "rsrp_ThresholdSSB")->valueint;
    scc->prach_RootSequenceIndex_PR = cJSON_GetObjectItem(scc_json, "prach_RootSequenceIndex_PR")->valueint;
    scc->prach_RootSequenceIndex = cJSON_GetObjectItem(scc_json, "prach_RootSequenceIndex")->valueint;
    scc->msg1_SubcarrierSpacing = cJSON_GetObjectItem(scc_json, "msg1_SubcarrierSpacing")->valueint;
    scc->restrictedSetConfig = cJSON_GetObjectItem(scc_json, "restrictedSetConfig")->valueint;
    scc->msg3_DeltaPreamble = cJSON_GetObjectItem(scc_json, "msg3_DeltaPreamble")->valueint;
    scc->p0_NominalWithGrant = cJSON_GetObjectItem(scc_json, "p0_NominalWithGrant")->valueint;
    scc->pucchGroupHopping = cJSON_GetObjectItem(scc_json, "pucchGroupHopping")->valueint;
    scc->hoppingId = cJSON_GetObjectItem(scc_json, "hoppingId")->valueint;
    scc->p0_nominal = cJSON_GetObjectItem(scc_json, "p0_nominal")->valueint;
    scc->ssb_periodicityServingCell = cJSON_GetObjectItem(scc_json, "ssb_periodicityServingCell")->valueint;
    scc->dmrs_TypeA_Position = cJSON_GetObjectItem(scc_json, "dmrs_TypeA_Position")->valueint;
    scc->subcarrierSpacing = cJSON_GetObjectItem(scc_json, "subcarrierSpacing")->valueint;
    scc->referenceSubcarrierSpacing = cJSON_GetObjectItem(scc_json, "referenceSubcarrierSpacing")->valueint;
    scc->dl_UL_TransmissionPeriodicity = cJSON_GetObjectItem(scc_json, "dl_UL_TransmissionPeriodicity")->valueint;
    scc->nrofDownlinkSlots = cJSON_GetObjectItem(scc_json, "nrofDownlinkSlots")->valueint;
    scc->nrofDownlinkSymbols = cJSON_GetObjectItem(scc_json, "nrofDownlinkSymbols")->valueint;
    scc->nrofUplinkSlots = cJSON_GetObjectItem(scc_json, "nrofUplinkSlots")->valueint;
    scc->nrofUplinkSymbols = cJSON_GetObjectItem(scc_json, "nrofUplinkSymbols")->valueint;
    scc->ssPBCH_BlockPower = cJSON_GetObjectItem(scc_json, "ssPBCH_BlockPower")->valueint;
}

static void parse_pdsch_antenna_ports(cJSON* pdsch_json, nr_pdsch_AntennaPorts_t* pdsch) {
    if (!pdsch_json) return;

    pdsch->N1 = cJSON_GetObjectItem(pdsch_json, "N1")->valueint;
    pdsch->N2 = cJSON_GetObjectItem(pdsch_json, "N2")->valueint;
    pdsch->XP = cJSON_GetObjectItem(pdsch_json, "XP")->valueint;
}

static void parse_mac_timers(cJSON* timer_json, nr_mac_timers_t* timer) {
    if (!timer_json) return;

    timer->sr_ProhibitTimer = cJSON_GetObjectItem(timer_json, "sr_ProhibitTimer")->valueint;
    timer->sr_TransMax = cJSON_GetObjectItem(timer_json, "sr_TransMax")->valueint;
    timer->sr_ProhibitTimer_v1700 = cJSON_GetObjectItem(timer_json, "sr_ProhibitTimer_v1700")->valueint;
    timer->t300 = cJSON_GetObjectItem(timer_json, "t300")->valueint;
    timer->t301 = cJSON_GetObjectItem(timer_json, "t301")->valueint;
    timer->t310 = cJSON_GetObjectItem(timer_json, "t310")->valueint;
    timer->n310 = cJSON_GetObjectItem(timer_json, "n310")->valueint;
    timer->t311 = cJSON_GetObjectItem(timer_json, "t311")->valueint;
    timer->n311 = cJSON_GetObjectItem(timer_json, "n311")->valueint;
    timer->t319 = cJSON_GetObjectItem(timer_json, "t319")->valueint;
}

static void parse_redcap_config(cJSON* redcap_json, nr_redcap_config_t* redcap) {
    if (!redcap_json) return;

    redcap->cellBarredRedCap1Rx_r17 = cJSON_GetObjectItem(redcap_json, "cellBarredRedCap1Rx_r17")->valueint;
    redcap->cellBarredRedCap2Rx_r17 = cJSON_GetObjectItem(redcap_json, "cellBarredRedCap2Rx_r17")->valueint;
    redcap->intraFreqReselectionRedCap_r17 = cJSON_GetObjectItem(redcap_json, "intraFreqReselectionRedCap_r17")->valueint;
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
    // Опционально: массив component_carriers (индексы 0..3) — независимые соты
    {
        NRconfig_servingCellConfigCommon_t tmp[MAX_CC_CONFIG] = {0};
        int n = parse_component_carriers(cJSON_GetObjectItem(mac_config, "component_carriers"), tmp);
        mac->num_cc = n > 0 ? n : 1;
        for (int i = 0; i < mac->num_cc; i++)
            mac->scc_list[i] = tmp[i];
        if (n == 0)
            mac->scc_list[0] = mac->scc;
        else
            mac->scc = mac->scc_list[0];
        LOG_I(CONFIG, "gNB %u: num_cc = %d\n", mac->id, mac->num_cc);
    }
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
    cJSON* beam_json = cJSON_GetObjectItem(mac_config, "beam_config");
    if (beam_json && cJSON_IsObject(beam_json)) {
        cJSON* bim_num  = cJSON_GetObjectItem(beam_json, "num_beams");
        cJSON* bim_dur  = cJSON_GetObjectItem(beam_json, "duration_slots");
        mac->beam_num        = bim_num ? bim_num->valueint : 0;
        mac->beam_duration   = bim_dur ? bim_dur->valueint : 0;
    }
    // Парсинг списка обслуживаемых сот (опционально): [{lat, lon, beam, time_s}, ...]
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
            mac->beam_cells[idx].lat  = j_lat  && cJSON_IsNumber(j_lat)  ? j_lat->valuedouble  : 0.0;
            mac->beam_cells[idx].lon  = j_lon  && cJSON_IsNumber(j_lon)  ? j_lon->valuedouble  : 0.0;
            mac->beam_cells[idx].beam = j_beam && cJSON_IsNumber(j_beam) ? j_beam->valueint    : -1;
            mac->beam_cells[idx].time_s = j_time && cJSON_IsNumber(j_time) ? j_time->valuedouble : -1.0;
            idx++;
        }
        mac->num_beam_cells = idx;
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
    printf("  dl_min_mcs: %d\n", config->dl_min_mcs);
    printf("  dl_max_mcs: %d\n", config->dl_max_mcs);
    printf("  ul_min_mcs: %d\n", config->ul_min_mcs);
    printf("  ul_max_mcs: %d\n", config->ul_max_mcs);
    printf("  do_SINR: %s\n", config->do_SINR ? "true" : "false");
    printf("  keep_ue_stats_on_rlf: %s\n", config->keep_ue_stats_on_rlf ? "true" : "false");
    printf("  disable_rlf: %s\n", config->disable_rlf ? "true" : "false");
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