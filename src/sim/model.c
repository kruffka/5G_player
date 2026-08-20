#include <stdlib.h>
#include "gui/gui.h"
#include "config.h"
#include "model.h"
#include "stack/mac_nr/resource_grid_if.h"
#include "ntn_channel.h"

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

#define ITEM_SIZE 256*1024
#define POOL_SIZE 20

    if (memory_pool_init(&model->pool, ITEM_SIZE, POOL_SIZE) != 0) {
        fprintf(stderr, "Failed to initialize memory pool\n");
        free(model);
        return NULL;
    }
    
    printf("Memory pool initialized: item_size=%zu, pool_size=%zu\n", 
           model->pool.item_size, model->pool.pool_size);

    model->cfg = parse_json_file(cfg_filepath);
    if (model->cfg == NULL) {
        LOG_E(NR_MODEL, "Error parsing json file config! filepath: %s\n", cfg_filepath);
        memory_pool_destroy(&model->pool);
        free(model);
        return NULL;
    }
    print_config(model->cfg);

    nr_model_config_t *cfg = model->cfg;
    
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

    return model;
}

void nr_model_deinit(nr_model_t *model) {
    if (model == NULL) {
        return;
    }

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
    
    // Получаем данные от всех gNB
    void *gnb_data[cfg->num_gNBs];
    int samples_per_slot[cfg->num_gNBs];
    
    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        gnb_data[g] = memory_pool_alloc(&model->pool);
        if (!gnb_data[g]) { LOG_E(MODEL, "pool alloc\n"); abort(); }
        
        gnb_tx_tick(gNB, gnb_data[g]);
    
        // Передаём данные через NTN канал каждому UE
        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_ue_t *UE = model->UEs[u];        
            
            bool has_active_channel = false;
            for (int g = 0; g < cfg->num_gNBs; g++) {
                if (model->channel[g][u].is_active) {
                    has_active_channel = true;
                }
            }
            
            if (!has_active_channel) continue;

            // Задержка уже учтена в канале, передаём с оригинальными frame/slot
            ue_rx_tick((void *)UE, gnb_data[g]);
        }

        memory_pool_free(&model->pool, gnb_data[g]);
    }
}

static void nr_model_ul_tick_mac(nr_model_t *model) {
    if (!model->channel) return;
    
    nr_model_config_t *cfg = model->cfg;
    int slot = model->slot;
    int frame = model->frame;
    ul_model_request_t *ue_data[cfg->num_UEs];
    
    for (int u = 0; u < cfg->num_UEs; u++) {
        ue_data[u] = memory_pool_alloc(&model->pool);
        if (!ue_data[u]) { LOG_E(MODEL, "pool alloc\n"); abort(); }
        ue_data[u]->header = NRMODEL_MAGIC;

        nr_ue_t *UE = model->UEs[u];
        ue_tx_tick((void *)UE, ue_data[u]);
    
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_gnb_t *gNB = model->gNBs[g];
            bool has_active_channel = false;
            for (int u = 0; u < cfg->num_UEs; u++) {
                if (model->channel[g][u].is_active) {
                    has_active_channel = true;
                    break;
                }
            }
            
            if (!has_active_channel) continue;
            gnb_rx_tick(gNB, ue_data[u]);
        }
        memory_pool_free(&model->pool, ue_data[u]);
    }
    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        gNB[g].slot_rx = (gNB[g].slot_rx + 1) % gNB[g].stack.mac->frame_structure.numb_slots_frame;
        if (gNB[g].slot_rx == 0) {
            gNB[g].frame_rx = (gNB[g].frame_rx + 1) % 1024;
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
        
        // Получаем орбитальные параметры
        orbital_elements_t *orb = &gNB->orbit;
        
        // Расчет позиции в ECI
        double x_eci, y_eci, z_eci;
        calculate_satellite_position(orb, time_sec, &x_eci, &y_eci, &z_eci);

        // Преобразование ECI -> ECEF (с учетом вращения Земли)
        double x_ecef, y_ecef, z_ecef;
        eci_to_ecef(x_eci, y_eci, z_eci, time_sec, &x_ecef, &y_ecef, &z_ecef);
        
        // Сохраняем ECEF координаты
        gNB->x_ecef = x_ecef;
        gNB->y_ecef = y_ecef;
        gNB->z_ecef = z_ecef;
        
        // Преобразование ECEF -> LLA для визуализации
        double lat, lon, alt;
        ecef_to_lla(x_ecef, y_ecef, z_ecef, &lat, &lon, &alt);
        gNB->latitude = lat;
        gNB->longitude = lon;
        gNB->altitude_km = alt;
        
        // Расчет скорости (численное дифференцирование для следующего шага)
        // Сохраняем текущую позицию для расчета скорости в следующем тике
        gNB->prev_x_ecef = gNB->x_ecef;
        gNB->prev_y_ecef = gNB->y_ecef;
        gNB->prev_z_ecef = gNB->z_ecef;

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
    
    // Расчет скорости (после обновления всех позиций)
    double dt = model->time_of_tick_s;
    for (int g = 0; g < model->cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        
        // Скорость [км/с]
        gNB->vx_ecef = (gNB->x_ecef - gNB->prev_x_ecef) / dt;
        gNB->vy_ecef = (gNB->y_ecef - gNB->prev_y_ecef) / dt;
        gNB->vz_ecef = (gNB->z_ecef - gNB->prev_z_ecef) / dt;
    }
    
    // ============================================================
    // 2. ОБНОВЛЕНИЕ ПАРАМЕТРОВ КАНАЛА (расстояние, доплер)
    // ============================================================
    // update_channel_parameters(model);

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