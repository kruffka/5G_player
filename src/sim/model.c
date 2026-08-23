#include <stdlib.h>
#include <string.h>
#include "gui/gui.h"
#include "config.h"
#include "model.h"
#include "stack/mac_nr/resource_grid_if.h"
#include "ntn_channel.h"

/* ==================== NTN MAC link: DL через конверт ====================
 * NR_Sched_Rsp_t очень большой (>1МБ). Чтобы не копировать его по кольцу
 * задержки, в очередь кладётся указатель на конверт, содержащий borrowed-
 * указатель на блок rsp из model->pool + refcnt = число UE, которым нужен
 * этот rsp. UE читает тот же блок, а освобождение rsp происходит, когда
 * refcnt достигнет нуля. */
typedef struct {
    uint32_t frame;
    uint32_t slot;
    NR_Sched_Rsp_t *rsp;
    int refcnt;
} mac_ntn_dl_snap_t;


static void nr_model_dl_tick_mac(nr_model_t *model);
static void nr_model_ul_tick_mac(nr_model_t *model);
static void nr_model_dl_tick_phy(nr_model_t *model);
static void nr_model_ul_tick_phy(nr_model_t *model);

// Вспомогательная функция для измерения мощности сигнала
static void log_signal_power(const char *prefix, void *data, int samples, int frame, int slot) {
    uint32_t pwr = signal_energy_nodc((const c16_t *)data, samples);
    if (pwr > 0) {
        LOG_I(MODEL, "[%s] frame=%d slot=%d samples=%d power=%u (%.1f dB)\n", 
              prefix, frame, slot, samples, pwr, 10*log10((double)pwr));
    }
}

nr_model_t *nr_model_init(const char *cfg_filepath) {

    LOG_I(TEST_RLC, "Version: TODO\n");

    nr_model_t *model = calloc(1, sizeof(nr_model_t)); 
    if (model == NULL) {
        LOG_E(NR_MODEL, "Error calloc model\n");
        return NULL;
    }

    /* NR_Sched_Rsp_t > 1МБ: gnb_tx_tick() пишет его в элемент пула, поэтому
     * элемент пула должен вмещать всю структуру (иначе чтение/копирование
     * членов структуры выходит за границы блока пула). */
    const size_t rsp_size = sizeof(NR_Sched_Rsp_t);
    size_t main_item_size = 256 * 1024;
    if (rsp_size > main_item_size)
        main_item_size = (rsp_size + 4095) & ~(size_t)4095;

    model->cfg = parse_json_file(cfg_filepath);
    if (model->cfg == NULL) {
        LOG_E(NR_MODEL, "Error parsing json file config! filepath: %s\n", cfg_filepath);
        memory_pool_destroy(&model->pool);
        free(model);
        return NULL;
    }
    print_config(model->cfg);

    nr_model_config_t *cfg = model->cfg;

    /* NTN: внедрение cellSpecificKoffset.
     * Точное значение задержки канала (в слотах) передаётся gNB через
     * mac->cellSpecificKoffset_slots (см. ниже, после создания линка) и
     * используется для внутренней компенсации таймингов (RA-RNTI, HARQ
     * feedback, таймеры RA). cellSpecificKoffset_r17 (SIB19 -> UE) сознательно
     * НЕ модифицируется: квантование << numerology сдвигало бы планирование
     * UE и вызывало конфликты ресурсов PUCCH/PRACH. */
    for (int i = 0; i < cfg->num_gNBs; i++) {
        gnb_mac_config_t *mc = cfg->gNBs[i].mac;
        if (!mc || (mc->static_delay_slots <= 0 && mc->cellSpecificKoffset_r17 <= 0))
            continue;
        // Режим задержки: 1 - статическая (static_delay_slots),
        // 2 - динамическая по орбите (cellSpecificKoffset_r17 > 0)
        mc->ntn_delay_mode = (mc->cellSpecificKoffset_r17 > 0) ? 2 : 1;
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

    model->slots_per_frame = model->gNBs[0]->stack.mac->frame_structure.numb_slots_frame;
    model->time_of_tick_s = 0.001f / (1 << model->cfg->gNBs[0].mac->numerology);
    model->elapsed_time_s = 0;
    model->step_size = model->time_of_tick_s;

    // Скретч-буферы для NTN MAC-канала. Размеры пулов (env_pool/ul_pool)
    // зависят от задержки канала и инициализируются после цикла каналов ниже.
        /* mac_dl_scratch — пустой rsp для warmup-интервала (когда сигнал ещё
     * в полёте); выделяется после init пулов. */
    model->mac_dl_scratch = calloc(1, main_item_size);
    model->mac_dl_snap = calloc(1, sizeof(nr_model_dl_envelope_t));
    model->mac_ul_scratch = calloc(1, sizeof(ul_model_request_t));
    if (!model->mac_dl_scratch || !model->mac_dl_snap || !model->mac_ul_scratch) {
        LOG_E(NR_MODEL, "Error calloc NTN MAC scratch buffers\n");
        nr_model_deinit(model);
        return NULL;
    }

    if (model->gNBs[0]->stack.phy) {
        model->dl_tick = nr_model_dl_tick_phy;
        model->ul_tick = nr_model_ul_tick_phy;
    } else if (model->gNBs[0]->stack.mac) {
        model->dl_tick = nr_model_dl_tick_mac;
        model->ul_tick = nr_model_ul_tick_mac;
    }

    for (int i = 0; i < cfg->num_gNBs; i++) {
        // Инициализация NTN каналов
        double max_delay_samples = 0;
        for (int j = 0; j < cfg->num_UEs; j++) {
            nr_channel_t *ch = &model->channel[i][j];
            if (model->gNBs[i]->cell_id == model->UEs[j]->cell_id) {
                int slots_delay = model->gNBs[i]->stack.mac->mac_config->static_delay_slots;
                if (model->UEs[j]->stack.phy) {                
                    model->UEs[j]->stack.phy->static_delay_slots = slots_delay; // временно
                    
                }
                if (model->gNBs[i]->stack.phy) {
                    NR_DL_FRAME_PARMS *fp = &model->gNBs[i]->stack.phy->frame_parms;

                    double sample_rate = fp->samples_per_subframe * 1000.0;
                    int target_delay_samples = fp->get_samples_slot_timestamp(slots_delay, fp, 0);  // ровно 1 слот
                    double distance_for_one_slot = (target_delay_samples * SPEED_OF_LIGHT) / sample_rate;
                
                    ntn_params_t prm_dl = {
                        .carrier_freq_hz = fp->dl_CarrierFreq,
                        .sample_rate_hz  = sample_rate,
                        .distance_m      = distance_for_one_slot,
                        .velocity_ms     = 0.0,
                        .tx_power_scale  = 1.0,
                    };
                    ntn_params_t prm_ul = {
                        .carrier_freq_hz = fp->ul_CarrierFreq,
                        .sample_rate_hz  = sample_rate,
                        .distance_m      = distance_for_one_slot,
                        .velocity_ms     = 0.0,
                        .tx_power_scale  = 1.0,
                    };
                    model->gNBs[i]->stack.mac->cellSpecificKoffset_slots = model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17 << fp->numerology_index;
                    printf("=== NTN Channel Config ===\n");
                    printf("cellSpecificKoffset_r17 = %d\n", model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17);
                    printf("numerology_index (mu) = %d\n", fp->numerology_index);
                    printf("slots_delay = %d << %d = %d slots\n", 
                        model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17, 
                        fp->numerology_index, 
                        slots_delay);
                    ntn_link_init(&ch->ul, &prm_ul);
                    ntn_link_init(&ch->dl, &prm_dl);
                    if (ch->dl.delay_samples > max_delay_samples) {
                        max_delay_samples = ch->dl.delay_samples;
                    }
                } else if (model->gNBs[i]->stack.mac && model->UEs[j]->stack.mac
                           && model->gNBs[i]->stack.mac->mac_config->ntn_delay_mode > 0) {
                    /* NTN задержка на уровне MAC (по аналогии с PHY ntn_link).
                     * Параметры переиспользуются из конфига gnb mac_config:
                     *   static_delay_slots      - статическая задержка в слотах
                     *   cellSpecificKoffset_r17 - признак NTN-конфигурации (включает динамику)
                     * ВАЖНО: линк создаётся ТОЛЬКО если в конфиге задана NTN-задержка.
                     * Иначе канал добавлял искусственную задержку в 1 слот даже для
                     * наземной конфигурации, что ломало процедуру RA: UE вычисляет
                     * RA-RNTI по слоту передачи PRACH, а gNB - по слоту приёма,
                     * который теперь запаздывает -> RAR не декодируется UE. */
                    gnb_mac_config_t *mac_cfg = model->gNBs[i]->stack.mac->mac_config;
                    int numerology = mac_cfg->numerology;

                    // Динамика (по орбите) только при явной NTN-конфигурации
                    // (cellSpecificKoffset_r17 > 0 в конфиге). Если задан только
                    // static_delay_slots - задержка фиксированная, статическая.
                    bool dynamic = (mac_cfg->ntn_delay_mode == 2);

                    // Максимальная наклонная дальность по орбите (апогей + радиус Земли)
                    orbital_elements_t *orb = &model->gNBs[i]->orbit;
                    double max_dist_m = (orb->semi_major_axis * (1.0 + orb->eccentricity)
                                         + EARTH_RADIUS_KM) * 1000.0;

                    // Начальная дистанция: ECEF спутника на t=0 против позиции UE
                    double sx, sy, sz, svx, svy, svz;
                    calculate_satellite_ecef_state(orb, 0.0, &sx, &sy, &sz, &svx, &svy, &svz);
                    double lat = DEG2RAD(cfg->UEs[j].latitude);
                    double lon = DEG2RAD(cfg->UEs[j].longitude);
                    double r_km = EARTH_RADIUS_KM;
                    double dx = sx - r_km * cos(lat) * cos(lon);
                    double dy = sy - r_km * cos(lat) * sin(lon);
                    double dz = sz - r_km * sin(lat);
                    double init_dist_m = sqrt(dx * dx + dy * dy + dz * dz) * 1000.0;

                    int rc_ml = ntn_mac_link_init(&ch->mac_link, numerology,
                                                  init_dist_m, max_dist_m,
                                                  mac_cfg->static_delay_slots, dynamic);
                    if (rc_ml == 0) {
                        ntn_mac_link_set_ue_position(&ch->mac_link,
                                                     cfg->UEs[j].latitude,
                                                     cfg->UEs[j].longitude, 0.0);
                                                rc_ml = ntn_mac_link_alloc_queues(&ch->mac_link,
                                                          sizeof(void *),
                                                          sizeof(void *));
                    }
                    if (rc_ml != 0) {
                        LOG_E(NR_MODEL, "Error init MAC NTN link (gNB %d -> UE %d)\n", i, j);
                        nr_model_deinit(model);
                        return NULL;
                    }

                    /* Точное значение задержки канала (в слотах) для стека gNB:
                     * используется для выравнивания RA-RNTI по слоту передачи
                     * PRACH и расширения таймеров RA. cellSpecificKoffset_r17
                     * уже задан заранее (см. nr_model_init) и доносится до UE
                     * через SIB19. */
                    model->gNBs[i]->stack.mac->cellSpecificKoffset_slots = ch->mac_link.delay_slots;

                    printf("=== NTN MAC Link Init (gNB %d -> UE %d) ===\n", i, j);
                    printf("static_delay_slots: %d\n", mac_cfg->static_delay_slots);
                    printf("dynamic delay:      %s\n", dynamic ? "enabled" : "disabled");
                    printf("Init distance:      %.2f km\n", init_dist_m / 1000.0);
                    printf("Max distance:       %.2f km\n", max_dist_m / 1000.0);
                    printf("Slot duration:      %.4f ms\n", ch->mac_link.slot_duration_s * 1000.0);
                    printf("Delay:              %d slots (%.2f ms)\n",
                           ch->mac_link.delay_slots,
                           ch->mac_link.delay_slots * ch->mac_link.slot_duration_s * 1000.0);
                    printf("Queue depth:        %d slots\n", ch->mac_link.max_delay_slots);
                    printf("==========================================\n\n");
                }
                ch->is_active = true;
            } else {
                ch->is_active = false;
            }
            printf("%d ", ch->is_active);
        }
        printf("\n");
        
    
#if ENABLE_GUI
        if (model->gNBs[0]->stack.phy) {
            NR_DL_FRAME_PARMS *fp = &model->gNBs[0]->stack.phy->frame_parms;
            nr_waterfall_setup(fp->ofdm_symbol_size, fp->nb_antennas_tx, fp->symbols_per_slot, 
                            fp->samples_per_frame_wCP, fp->slots_per_frame);
        }
#endif
    }
    // // Прогрев канала
    // if (max_delay_samples > 0) {
    //     int samples_per_slot = model->gNBs[0]->stack.phy->frame_parms.get_samples_per_slot(
    //                             0, &model->gNBs[0]->stack.phy->frame_parms);
    //     int warmup_slots = (int)ceil(max_delay_samples / samples_per_slot) + 10;
        
    //     LOG_I(MODEL, "Warming up channel: %d slots (max delay %.1f samples, %.2f ms)\n", 
    //           warmup_slots, max_delay_samples, 
    //           max_delay_samples / (model->gNBs[0]->stack.phy->frame_parms.samples_per_subframe * 1000.0) * 1000.0);
        
    //     int slots_per_frame = model->gNBs[0]->stack.phy->frame_parms.slots_per_frame;
    //     for (int i = 0; i < warmup_slots; i++) {
    //         model->tick = i;
            
    //         int slot = model->tick % slots_per_frame;
    //         int frame = (model->tick / slots_per_frame) % 1024;
            
    //         // Генерируем данные gNB и пропускаем через канал
    //         for (int g = 0; g < cfg->num_gNBs; g++) {
    //             nr_gnb_t *gNB = model->gNBs[g];
    //             int samps = gNB->stack.phy->frame_parms.get_samples_per_slot(
    //                           slot, &gNB->stack.phy->frame_parms);
                
    //             void *gnb_data = memory_pool_alloc(&model->pool);
    //             if (!gnb_data) { LOG_E(MODEL, "pool alloc\n"); abort(); }
    //             memset(gnb_data, 0, samps * sizeof(int32_t));
    //             gnb_tx_tick(gNB, gnb_data, frame, slot);
                
    //             // Пропускаем через канал для всех активных UE
    //             for (int u = 0; u < cfg->num_UEs; u++) {
    //                 nr_channel_t *ch = &model->channel[g][u];
    //                 if (!ch->is_active) continue;
                    
    //                 void *ue_data = memory_pool_alloc(&model->pool);
    //                 if (!ue_data) { LOG_E(MODEL, "pool alloc\n"); abort(); }
    //                 memset(ue_data, 0, samps * sizeof(int32_t));
                    
    //                 ntn_link_apply(&ch->dl, ue_data, gnb_data, samps);
                    
    //                 memory_pool_free(&model->pool, ue_data);
    //             }
                
    //             memory_pool_free(&model->pool, gnb_data);
    //         }
    //     }
        
    //     model->tick = 0;
    //     LOG_I(MODEL, "Channel warmup complete\n");
        // }

    /* Размеры пулов зависят от задержки канала (известна после цикла каналов).
     * Пул model->pool держит задержанные rsp-блоки gNB; env_pool и ul_pool —
     * короткие записи для DL/UL соответственно. Всё работает за счёт
     * pointer-based передачи через очередь задержки (байты структур не копируются). */
    {
        int max_delay = 0;
        for (int i = 0; i < cfg->num_gNBs; i++)
            for (int j = 0; j < cfg->num_UEs; j++)
                if (model->channel[i][j].mac_link.active &&
                    model->channel[i][j].mac_link.max_delay_slots > max_delay)
                    max_delay = model->channel[i][j].mac_link.max_delay_slots;

        size_t dl_blocks = (size_t)cfg->num_gNBs * (max_delay + 2); /* rsp в полёте */
        size_t dl_extra  = (size_t)cfg->num_gNBs + 4;               /* немедленные */
        size_t dl_items  = dl_blocks + dl_extra;

        size_t ul_items  = (size_t)cfg->num_UEs * (max_delay + 2) + cfg->num_UEs + 4;
        size_t env_items = dl_blocks + cfg->num_gNBs + 4;

        if (dl_items < 24) dl_items = 24;
        if (ul_items < 24) ul_items = 24;

        if (memory_pool_init(&model->pool, main_item_size, dl_items) != 0) {
            fprintf(stderr, "Failed to initialize memory pool\n");
            free(model);
            return NULL;
        }
        memory_pool_init(&model->env_pool, sizeof(nr_model_dl_envelope_t), env_items);
        memory_pool_init(&model->ul_pool,  sizeof(ul_model_request_t),  ul_items);

        printf("Memory pools: rsp_blocks=%zu env=%zu ul_req=%zu (max_delay=%d)\n",
               dl_items, env_items, ul_items, max_delay);
    }

    return model;
}

void nr_model_deinit(nr_model_t *model) {
    if (model == NULL) {
        return;
    }

    free(model->mac_dl_scratch);
    free(model->mac_dl_snap);
    free(model->mac_ul_scratch);
    model->mac_dl_scratch = NULL;
    model->mac_dl_snap = NULL;
    model->mac_ul_scratch = NULL;

    nr_model_config_t *cfg = model->cfg;

    if (model->UEs) {
        for (int i = 0; i < cfg->num_UEs; i++) {
            if (model->UEs[i]) {
                nr_ue_app_deinit(model->UEs[i]);
            }
        }
        free(model->UEs);
    }

    if (model->gNBs) {
        for (int i = 0; i < cfg->num_gNBs; i++) {
            if (model->gNBs[i]) {
                nr_gnb_app_deinit(model->gNBs[i]);
            }
        }
        free(model->gNBs);
    }

    if (model->channel) {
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
    }

    // if (model->cfg) {
    //     free_config(model->cfg);
    // }

    size_t total, used, free_blocks;
    memory_pool_stats(&model->pool, &total, &used, &free_blocks);
    printf("Final stats: total=%zu, used=%zu, free=%zu\n", total, used, free_blocks);
    
    memory_pool_destroy(&model->pool);
    printf("Memory pool destroyed\n");
    
    free(model);
}

static void nr_model_dl_tick_mac(nr_model_t *model) {
    if (!model->channel) return;

    nr_model_config_t *cfg = model->cfg;
    int slot = model->slot;
    int frame = model->frame;

    /* Генерация DL от всех gNB. Если gNB имеет подписчиков (UE с активным
     * MAC-каналом), блок rsp не освобождается здесь: конверт берёт borrow-
     * указатель и освободит rsp после доставки последнему UE (refcnt==0). */
    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        NR_Sched_Rsp_t *gnb_data = memory_pool_alloc(&model->pool);
        if (!gnb_data) { LOG_E(MODEL, "pool alloc DL\n"); abort(); }

        gnb_tx_tick(gNB, gnb_data);

        int n_subs = 0;
        for (int u = 0; u < cfg->num_UEs; u++)
            if (ntn_mac_link_active(&model->channel[g][u].mac_link))
                n_subs++;

        nr_model_dl_envelope_t *env = NULL;
        if (n_subs > 0) {
            env = (nr_model_dl_envelope_t *)memory_pool_alloc(&model->env_pool);
            if (!env) { LOG_E(MODEL, "env pool alloc\n"); abort(); }
            env->rsp = gnb_data;
            env->frame = frame;
            env->slot = slot;
            env->refcnt = n_subs;
        }

        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_ue_t *UE = model->UEs[u];
            nr_channel_t *ch = &model->channel[g][u];

            if (ntn_mac_link_active(&ch->mac_link)) {
                /* в очередь кладётся указатель на конверт (8 байт) */
                ntn_mac_dl_push(&ch->mac_link, &env, model->tick);
                continue;
            }

            bool has_active_channel = false;
            for (int g2 = 0; g2 < cfg->num_gNBs; g2++)
                if (model->channel[g2][u].is_active)
                    has_active_channel = true;

            if (!has_active_channel) continue;
            ue_rx_tick((void *)UE, gnb_data);
        }

        if (n_subs == 0)
            memory_pool_free(&model->pool, gnb_data);
    }

    /* Доставка задержанных DL PDU до UE */
    for (int u = 0; u < cfg->num_UEs; u++) {
        nr_ue_t *UE = model->UEs[u];
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ntn_mac_link_active(&ch->mac_link)) continue;

            nr_model_dl_envelope_t *env = NULL;
            if (ntn_mac_dl_pop(&ch->mac_link, model->tick, &env)) {
                NR_Sched_Rsp_t *rsp = env->rsp;
                /* время приёма = текущее время модели */
                rsp->frame = frame;
                rsp->slot = slot;
                rsp->DL_req.SFN = frame;
                rsp->DL_req.Slot = slot;
                rsp->UL_dci_req.SFN = frame;
                rsp->UL_dci_req.Slot = slot;
                ue_rx_tick((void *)UE, rsp);

                if (--env->refcnt == 0) {
                    memory_pool_free(&model->pool, env->rsp);
                    memory_pool_free(&model->env_pool, env);
                }
            } else {
                /* канал ещё «в полёте» (warmup): UE получает пустой слот */
                NR_Sched_Rsp_t *rsp = (NR_Sched_Rsp_t *)model->mac_dl_scratch;
                memset(rsp, 0, sizeof(*rsp));
                rsp->frame = frame;
                rsp->slot = slot;
                ue_rx_tick((void *)UE, rsp);
            }
        }
    }
}

static void nr_model_ul_tick_mac(nr_model_t *model);
static void nr_model_dl_tick_phy(nr_model_t *model);
static void nr_model_ul_tick_phy(nr_model_t *model);

// Вспомогательная функция для измерения мощности сигнала
static void log_signal_power(const char *prefix, void *data, int samples, int frame, int slot) {
    uint32_t pwr = signal_energy_nodc((const c16_t *)data, samples);
    if (pwr > 0) {
        LOG_I(MODEL, "[%s] frame=%d slot=%d samples=%d power=%u (%.1f dB)\n", 
              prefix, frame, slot, samples, pwr, 10*log10((double)pwr));
    }
}

nr_model_t *nr_model_init(const char *cfg_filepath) {

    LOG_I(TEST_RLC, "Version: TODO\n");

    nr_model_t *model = calloc(1, sizeof(nr_model_t)); 
    if (model == NULL) {
        LOG_E(NR_MODEL, "Error calloc model\n");
        return NULL;
    }

    /* NR_Sched_Rsp_t > 1МБ: gnb_tx_tick() пишет его в элемент пула, поэтому
     * элемент пула должен вмещать всю структуру (иначе чтение/копирование
     * членов структуры выходит за границы блока пула). */
    const size_t rsp_size = sizeof(NR_Sched_Rsp_t);
    size_t main_item_size = 256 * 1024;
    if (rsp_size > main_item_size)
        main_item_size = (rsp_size + 4095) & ~(size_t)4095;

    model->cfg = parse_json_file(cfg_filepath);
    if (model->cfg == NULL) {
        LOG_E(NR_MODEL, "Error parsing json file config! filepath: %s\n", cfg_filepath);
        memory_pool_destroy(&model->pool);
        free(model);
        return NULL;
    }
    print_config(model->cfg);

    nr_model_config_t *cfg = model->cfg;

    /* NTN: внедрение cellSpecificKoffset.
     * Точное значение задержки канала (в слотах) передаётся gNB через
     * mac->cellSpecificKoffset_slots (см. ниже, после создания линка) и
     * используется для внутренней компенсации таймингов (RA-RNTI, HARQ
     * feedback, таймеры RA). cellSpecificKoffset_r17 (SIB19 -> UE) сознательно
     * НЕ модифицируется: квантование << numerology сдвигало бы планирование
     * UE и вызывало конфликты ресурсов PUCCH/PRACH. */
    for (int i = 0; i < cfg->num_gNBs; i++) {
        gnb_mac_config_t *mc = cfg->gNBs[i].mac;
        if (!mc || (mc->static_delay_slots <= 0 && mc->cellSpecificKoffset_r17 <= 0))
            continue;
        // Режим задержки: 1 - статическая (static_delay_slots),
        // 2 - динамическая по орбите (cellSpecificKoffset_r17 > 0)
        mc->ntn_delay_mode = (mc->cellSpecificKoffset_r17 > 0) ? 2 : 1;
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

    model->slots_per_frame = model->gNBs[0]->stack.mac->frame_structure.numb_slots_frame;
    model->time_of_tick_s = 0.001f / (1 << model->cfg->gNBs[0].mac->numerology);
    model->elapsed_time_s = 0;
    model->step_size = model->time_of_tick_s;

    // Скретч-буферы для NTN MAC-канала. Размеры пулов (env_pool/ul_pool)
    // зависят от задержки канала и инициализируются после цикла каналов ниже.
        /* mac_dl_scratch — пустой rsp для warmup-интервала (когда сигнал ещё
     * в полёте); выделяется после init пулов. */
    model->mac_dl_scratch = calloc(1, main_item_size);
    model->mac_dl_snap = calloc(1, sizeof(nr_model_dl_envelope_t));
    model->mac_ul_scratch = calloc(1, sizeof(ul_model_request_t));
    if (!model->mac_dl_scratch || !model->mac_dl_snap || !model->mac_ul_scratch) {
        LOG_E(NR_MODEL, "Error calloc NTN MAC scratch buffers\n");
        nr_model_deinit(model);
        return NULL;
    }

    if (model->gNBs[0]->stack.phy) {
        model->dl_tick = nr_model_dl_tick_phy;
        model->ul_tick = nr_model_ul_tick_phy;
    } else if (model->gNBs[0]->stack.mac) {
        model->dl_tick = nr_model_dl_tick_mac;
        model->ul_tick = nr_model_ul_tick_mac;
    }

    for (int i = 0; i < cfg->num_gNBs; i++) {
        // Инициализация NTN каналов
        double max_delay_samples = 0;
        for (int j = 0; j < cfg->num_UEs; j++) {
            nr_channel_t *ch = &model->channel[i][j];
            if (model->gNBs[i]->cell_id == model->UEs[j]->cell_id) {
                int slots_delay = model->gNBs[i]->stack.mac->mac_config->static_delay_slots;
                if (model->UEs[j]->stack.phy) {                
                    model->UEs[j]->stack.phy->static_delay_slots = slots_delay; // временно
                    
                }
                if (model->gNBs[i]->stack.phy) {
                    NR_DL_FRAME_PARMS *fp = &model->gNBs[i]->stack.phy->frame_parms;

                    double sample_rate = fp->samples_per_subframe * 1000.0;
                    int target_delay_samples = fp->get_samples_slot_timestamp(slots_delay, fp, 0);  // ровно 1 слот
                    double distance_for_one_slot = (target_delay_samples * SPEED_OF_LIGHT) / sample_rate;
                
                    ntn_params_t prm_dl = {
                        .carrier_freq_hz = fp->dl_CarrierFreq,
                        .sample_rate_hz  = sample_rate,
                        .distance_m      = distance_for_one_slot,
                        .velocity_ms     = 0.0,
                        .tx_power_scale  = 1.0,
                    };
                    ntn_params_t prm_ul = {
                        .carrier_freq_hz = fp->ul_CarrierFreq,
                        .sample_rate_hz  = sample_rate,
                        .distance_m      = distance_for_one_slot,
                        .velocity_ms     = 0.0,
                        .tx_power_scale  = 1.0,
                    };
                    model->gNBs[i]->stack.mac->cellSpecificKoffset_slots = model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17 << fp->numerology_index;
                    printf("=== NTN Channel Config ===\n");
                    printf("cellSpecificKoffset_r17 = %d\n", model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17);
                    printf("numerology_index (mu) = %d\n", fp->numerology_index);
                    printf("slots_delay = %d << %d = %d slots\n", 
                        model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17, 
                        fp->numerology_index, 
                        slots_delay);
                    ntn_link_init(&ch->ul, &prm_ul);
                    ntn_link_init(&ch->dl, &prm_dl);
                    if (ch->dl.delay_samples > max_delay_samples) {
                        max_delay_samples = ch->dl.delay_samples;
                    }
                } else if (model->gNBs[i]->stack.mac && model->UEs[j]->stack.mac
                           && model->gNBs[i]->stack.mac->mac_config->ntn_delay_mode > 0) {
                    /* NTN задержка на уровне MAC (по аналогии с PHY ntn_link).
                     * Параметры переиспользуются из конфига gnb mac_config:
                     *   static_delay_slots      - статическая задержка в слотах
                     *   cellSpecificKoffset_r17 - признак NTN-конфигурации (включает динамику)
                     * ВАЖНО: линк создаётся ТОЛЬКО если в конфиге задана NTN-задержка.
                     * Иначе канал добавлял искусственную задержку в 1 слот даже для
                     * наземной конфигурации, что ломало процедуру RA: UE вычисляет
                     * RA-RNTI по слоту передачи PRACH, а gNB - по слоту приёма,
                     * который теперь запаздывает -> RAR не декодируется UE. */
                    gnb_mac_config_t *mac_cfg = model->gNBs[i]->stack.mac->mac_config;
                    int numerology = mac_cfg->numerology;

                    // Динамика (по орбите) только при явной NTN-конфигурации
                    // (cellSpecificKoffset_r17 > 0 в конфиге). Если задан только
                    // static_delay_slots - задержка фиксированная, статическая.
                    bool dynamic = (mac_cfg->ntn_delay_mode == 2);

                    // Максимальная наклонная дальность по орбите (апогей + радиус Земли)
                    orbital_elements_t *orb = &model->gNBs[i]->orbit;
                    double max_dist_m = (orb->semi_major_axis * (1.0 + orb->eccentricity)
                                         + EARTH_RADIUS_KM) * 1000.0;

                    // Начальная дистанция: ECEF спутника на t=0 против позиции UE
                    double sx, sy, sz, svx, svy, svz;
                    calculate_satellite_ecef_state(orb, 0.0, &sx, &sy, &sz, &svx, &svy, &svz);
                    double lat = DEG2RAD(cfg->UEs[j].latitude);
                    double lon = DEG2RAD(cfg->UEs[j].longitude);
                    double r_km = EARTH_RADIUS_KM;
                    double dx = sx - r_km * cos(lat) * cos(lon);
                    double dy = sy - r_km * cos(lat) * sin(lon);
                    double dz = sz - r_km * sin(lat);
                    double init_dist_m = sqrt(dx * dx + dy * dy + dz * dz) * 1000.0;

                    int rc_ml = ntn_mac_link_init(&ch->mac_link, numerology,
                                                  init_dist_m, max_dist_m,
                                                  mac_cfg->static_delay_slots, dynamic);
                    if (rc_ml == 0) {
                        ntn_mac_link_set_ue_position(&ch->mac_link,
                                                     cfg->UEs[j].latitude,
                                                     cfg->UEs[j].longitude, 0.0);
                                                rc_ml = ntn_mac_link_alloc_queues(&ch->mac_link,
                                                          sizeof(void *),
                                                          sizeof(void *));
                    }
                    if (rc_ml != 0) {
                        LOG_E(NR_MODEL, "Error init MAC NTN link (gNB %d -> UE %d)\n", i, j);
                        nr_model_deinit(model);
                        return NULL;
                    }

                    /* Точное значение задержки канала (в слотах) для стека gNB:
                     * используется для выравнивания RA-RNTI по слоту передачи
                     * PRACH и расширения таймеров RA. cellSpecificKoffset_r17
                     * уже задан заранее (см. nr_model_init) и доносится до UE
                     * через SIB19. */
                    model->gNBs[i]->stack.mac->cellSpecificKoffset_slots = ch->mac_link.delay_slots;

                    printf("=== NTN MAC Link Init (gNB %d -> UE %d) ===\n", i, j);
                    printf("static_delay_slots: %d\n", mac_cfg->static_delay_slots);
                    printf("dynamic delay:      %s\n", dynamic ? "enabled" : "disabled");
                    printf("Init distance:      %.2f km\n", init_dist_m / 1000.0);
                    printf("Max distance:       %.2f km\n", max_dist_m / 1000.0);
                    printf("Slot duration:      %.4f ms\n", ch->mac_link.slot_duration_s * 1000.0);
                    printf("Delay:              %d slots (%.2f ms)\n",
                           ch->mac_link.delay_slots,
                           ch->mac_link.delay_slots * ch->mac_link.slot_duration_s * 1000.0);
                    printf("Queue depth:        %d slots\n", ch->mac_link.max_delay_slots);
                    printf("==========================================\n\n");
                }
                ch->is_active = true;
            } else {
                ch->is_active = false;
            }
            printf("%d ", ch->is_active);
        }
        printf("\n");
        
    
#if ENABLE_GUI
        if (model->gNBs[0]->stack.phy) {
            NR_DL_FRAME_PARMS *fp = &model->gNBs[0]->stack.phy->frame_parms;
            nr_waterfall_setup(fp->ofdm_symbol_size, fp->nb_antennas_tx, fp->symbols_per_slot, 
                            fp->samples_per_frame_wCP, fp->slots_per_frame);
        }
#endif
    }
    // // Прогрев канала
    // if (max_delay_samples > 0) {
    //     int samples_per_slot = model->gNBs[0]->stack.phy->frame_parms.get_samples_per_slot(
    //                             0, &model->gNBs[0]->stack.phy->frame_parms);
    //     int warmup_slots = (int)ceil(max_delay_samples / samples_per_slot) + 10;
        
    //     LOG_I(MODEL, "Warming up channel: %d slots (max delay %.1f samples, %.2f ms)\n", 
    //           warmup_slots, max_delay_samples, 
    //           max_delay_samples / (model->gNBs[0]->stack.phy->frame_parms.samples_per_subframe * 1000.0) * 1000.0);
        
    //     int slots_per_frame = model->gNBs[0]->stack.phy->frame_parms.slots_per_frame;
    //     for (int i = 0; i < warmup_slots; i++) {
    //         model->tick = i;
            
    //         int slot = model->tick % slots_per_frame;
    //         int frame = (model->tick / slots_per_frame) % 1024;
            
    //         // Генерируем данные gNB и пропускаем через канал
    //         for (int g = 0; g < cfg->num_gNBs; g++) {
    //             nr_gnb_t *gNB = model->gNBs[g];
    //             int samps = gNB->stack.phy->frame_parms.get_samples_per_slot(
    //                           slot, &gNB->stack.phy->frame_parms);
                
    //             void *gnb_data = memory_pool_alloc(&model->pool);
    //             if (!gnb_data) { LOG_E(MODEL, "pool alloc\n"); abort(); }
    //             memset(gnb_data, 0, samps * sizeof(int32_t));
    //             gnb_tx_tick(gNB, gnb_data, frame, slot);
                
    //             // Пропускаем через канал для всех активных UE
    //             for (int u = 0; u < cfg->num_UEs; u++) {
    //                 nr_channel_t *ch = &model->channel[g][u];
    //                 if (!ch->is_active) continue;
                    
    //                 void *ue_data = memory_pool_alloc(&model->pool);
    //                 if (!ue_data) { LOG_E(MODEL, "pool alloc\n"); abort(); }
    //                 memset(ue_data, 0, samps * sizeof(int32_t));
                    
    //                 ntn_link_apply(&ch->dl, ue_data, gnb_data, samps);
                    
    //                 memory_pool_free(&model->pool, ue_data);
    //             }
                
    //             memory_pool_free(&model->pool, gnb_data);
    //         }
    //     }
        
    //     model->tick = 0;
    //     LOG_I(MODEL, "Channel warmup complete\n");
        // }

    /* Размеры пулов зависят от задержки канала (известна после цикла каналов).
     * Пул model->pool держит задержанные rsp-блоки gNB; env_pool и ul_pool —
     * короткие записи для DL/UL соответственно. Всё работает за счёт
     * pointer-based передачи через очередь задержки (байты структур не копируются). */
    {
        int max_delay = 0;
        for (int i = 0; i < cfg->num_gNBs; i++)
            for (int j = 0; j < cfg->num_UEs; j++)
                if (model->channel[i][j].mac_link.active &&
                    model->channel[i][j].mac_link.max_delay_slots > max_delay)
                    max_delay = model->channel[i][j].mac_link.max_delay_slots;

        size_t dl_blocks = (size_t)cfg->num_gNBs * (max_delay + 2); /* rsp в полёте */
        size_t dl_extra  = (size_t)cfg->num_gNBs + 4;               /* немедленные */
        size_t dl_items  = dl_blocks + dl_extra;

        size_t ul_items  = (size_t)cfg->num_UEs * (max_delay + 2) + cfg->num_UEs + 4;
        size_t env_items = dl_blocks + cfg->num_gNBs + 4;

        if (dl_items < 24) dl_items = 24;
        if (ul_items < 24) ul_items = 24;

        if (memory_pool_init(&model->pool, main_item_size, dl_items) != 0) {
            fprintf(stderr, "Failed to initialize memory pool\n");
            free(model);
            return NULL;
        }
        memory_pool_init(&model->env_pool, sizeof(nr_model_dl_envelope_t), env_items);
        memory_pool_init(&model->ul_pool,  sizeof(ul_model_request_t),  ul_items);

        printf("Memory pools: rsp_blocks=%zu env=%zu ul_req=%zu (max_delay=%d)\n",
               dl_items, env_items, ul_items, max_delay);
    }

    return model;
}

void nr_model_deinit(nr_model_t *model) {
    if (model == NULL) {
        return;
    }

    free(model->mac_dl_scratch);
    free(model->mac_dl_snap);
    free(model->mac_ul_scratch);
    model->mac_dl_scratch = NULL;
    model->mac_dl_snap = NULL;
    model->mac_ul_scratch = NULL;

    nr_model_config_t *cfg = model->cfg;

    if (model->UEs) {
        for (int i = 0; i < cfg->num_UEs; i++) {
            if (model->UEs[i]) {
                nr_ue_app_deinit(model->UEs[i]);
            }
        }
        free(model->UEs);
    }

    if (model->gNBs) {
        for (int i = 0; i < cfg->num_gNBs; i++) {
            if (model->gNBs[i]) {
                nr_gnb_app_deinit(model->gNBs[i]);
            }
        }
        free(model->gNBs);
    }

    if (model->channel) {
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
    }

    // if (model->cfg) {
    //     free_config(model->cfg);
    // }

    size_t total, used, free_blocks;
    memory_pool_stats(&model->pool, &total, &used, &free_blocks);
    printf("Final stats: total=%zu, used=%zu, free=%zu\n", total, used, free_blocks);
    
    memory_pool_destroy(&model->pool);
    printf("Memory pool destroyed\n");
    
    free(model);
}

static void nr_model_dl_tick_mac(nr_model_t *model) {
    if (!model->channel) return;
    
    nr_model_config_t *cfg = model->cfg;
    int slot = model->slot;
    int frame = model->frame;
    
    // Генерация DL от всех gNB и постановка в очередь задержки канала
    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        void *gnb_data = memory_pool_alloc(&model->pool);
        if (!gnb_data) { LOG_E(MODEL, "pool alloc\n"); abort(); }
        
        gnb_tx_tick(gNB, gnb_data);
    
        // Передача через NTN канал каждому UE
        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_ue_t *UE = model->UEs[u];
            nr_channel_t *ch = &model->channel[g][u];

            if (ntn_mac_link_active(&ch->mac_link)) {
                // Кладём снимок PDU в канал: UE получит его через mac_link.delay_slots
                mac_ntn_dl_pack((mac_ntn_dl_snap_t *)model->mac_dl_snap,
                                (const NR_Sched_Rsp_t *)gnb_data);
                ntn_mac_dl_push(&ch->mac_link, model->mac_dl_snap, model->tick);
                continue;
            }

            bool has_active_channel = false;
            for (int g2 = 0; g2 < cfg->num_gNBs; g2++) {
                if (model->channel[g2][u].is_active) {
                    has_active_channel = true;
                }
            }
            
            if (!has_active_channel) continue;

            // Без канала - прямая передача с оригинальными frame/slot
            ue_rx_tick((void *)UE, gnb_data);
        }

        memory_pool_free(&model->pool, gnb_data);
    }

    // Доставка задержанных DL PDU до UE
    for (int u = 0; u < cfg->num_UEs; u++) {
        nr_ue_t *UE = model->UEs[u];
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ntn_mac_link_active(&ch->mac_link)) continue;

            NR_Sched_Rsp_t *rsp = model->mac_dl_scratch;
            mac_ntn_dl_snap_t *snap = (mac_ntn_dl_snap_t *)model->mac_dl_snap;

            if (ntn_mac_dl_pop(&ch->mac_link, model->tick, snap)) {
                mac_ntn_dl_unpack(rsp, snap);
            } else {
                // Канал ещё "в полёте" (warmup): UE получает пустой слот
                memset(rsp, 0, sizeof(*rsp));
            }
            // Сигнал отправлен N слотов назад и приходит сейчас:
            // время приёма = текущее время модели
            rsp->frame = frame;
            rsp->slot = slot;
            rsp->DL_req.SFN = frame;
            rsp->DL_req.Slot = slot;
            rsp->UL_dci_req.SFN = frame;
            rsp->UL_dci_req.Slot = slot;

            ue_rx_tick((void *)UE, rsp);
        }
    }
}

static void nr_model_ul_tick_mac(nr_model_t *model) {
    if (!model->channel) return;
    
    nr_model_config_t *cfg = model->cfg;

    // Генерация UL от всех UE и постановка в очередь задержки канала
    for (int u = 0; u < cfg->num_UEs; u++) {
        ul_model_request_t *ue_data = memory_pool_alloc(&model->pool);
        if (!ue_data) { LOG_E(MODEL, "pool alloc\n"); abort(); }
        ue_data->header = NRMODEL_MAGIC;

        nr_ue_t *UE = model->UEs[u];
        ue_tx_tick((void *)UE, ue_data);
    
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_channel_t *ch = &model->channel[g][u];

            if (ntn_mac_link_active(&ch->mac_link)) {
                // Кладём запрос в канал: gNB получит его через mac_link.delay_slots
                ntn_mac_ul_push(&ch->mac_link, ue_data, model->tick);
                continue;
            }

            bool has_active_channel = false;
            for (int u2 = 0; u2 < cfg->num_UEs; u2++) {
                if (model->channel[g][u2].is_active) {
                    has_active_channel = true;
                    break;
                }
            }
            
            if (!has_active_channel) continue;
            gnb_rx_tick(model->gNBs[g], ue_data);
        }
        memory_pool_free(&model->pool, ue_data);
    }

    // Доставка задержанных UL PDU до gNB
    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ntn_mac_link_active(&ch->mac_link)) continue;

            ul_model_request_t *req = model->mac_ul_scratch;
            memset(req, 0, sizeof(*req));
            req->header = NRMODEL_MAGIC;

            ntn_mac_ul_pop(&ch->mac_link, model->tick, req);

            /* Указатель uci_list внутри запроса ссылался на память оригинального
             * элемента пула UE; после доставки через канал он должен указывать
             * на массив внутри самой копии запроса. */
            for (int p = 0; p < req->nPDUs; p++) {
                if (req->ul_req_body[p].PDUType == NR_MODEL_MAC_UCI_IND_PDU)
                    req->ul_req_body[p].uci_ind.uci_list = &req->uci_list_pdu[0];
            }

            // Запрос отправлен N слотов назад и приходит сейчас:
            // время приёма = текущее rx-время gNB (проверка синхронизации в mac_gnb_rx_tick)
            req->SFN = gNB->frame_rx;
            req->Slot = gNB->slot_rx;

            gnb_rx_tick(gNB, req);
        }

        gNB->slot_rx = (gNB->slot_rx + 1) % model->slots_per_frame;
        if (gNB->slot_rx == 0) {
            gNB->frame_rx = (gNB->frame_rx + 1) % 1024;
        }
    }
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

        // Динамическая NTN задержка на MAC-уровне: пересчёт по наклонной дальности
        if (model->channel) {
            for (int u = 0; u < model->cfg->num_UEs; u++) {
                ntn_mac_link_t *ml = &model->channel[g][u].mac_link;
                if (ntn_mac_link_active(ml) && ml->dynamic) {
                    int old_slots = ml->delay_slots;
                    ntn_mac_link_update_distance(ml, x_ecef, y_ecef, z_ecef);
                    // Точное (в слотах) значение koffset для стека gNB
                    if (old_slots != ml->delay_slots && model->gNBs[g]->stack.mac)
                        model->gNBs[g]->stack.mac->cellSpecificKoffset_slots = ml->delay_slots;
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