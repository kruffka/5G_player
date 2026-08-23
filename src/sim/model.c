#include <stdlib.h>
#include <string.h>
#include "gui/gui.h"
#include "config.h"
#include "model.h"
#include "stack/mac_nr/resource_grid_if.h"
#include "ntn_channel.h"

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

/* Empty DL slot without wiping the whole NR_Sched_Rsp_t (~1MB+). */
static inline void nr_sched_rsp_clear_counts(NR_Sched_Rsp_t *rsp, int frame, int slot)
{
    rsp->frame = frame;
    rsp->slot = slot;
    rsp->DL_req.SFN = frame;
    rsp->DL_req.Slot = slot;
    rsp->DL_req.dl_tti_request_body.nPDUs = 0;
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

    /* NTN: ntn_delay_mode from config. cellSpecificKoffset_r17 is not rewritten
     * (would break UE scheduling vs SIB19). Exact slot delay goes to
     * mac->cellSpecificKoffset_slots after link init. */
    for (int i = 0; i < cfg->num_gNBs; i++) {
        gnb_mac_config_t *mc = cfg->gNBs[i].mac;
        if (!mc || (mc->static_delay_slots <= 0 && mc->cellSpecificKoffset_r17 <= 0))
            continue;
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

    /* One empty DL rsp for channel warmup (counts only; allocated once). */
    model->mac_dl_scratch = calloc(1, main_item_size);
    if (!model->mac_dl_scratch) {
        LOG_E(NR_MODEL, "Error calloc NTN MAC DL scratch\n");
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
        double max_delay_samples = 0;
        for (int j = 0; j < cfg->num_UEs; j++) {
            nr_channel_t *ch = &model->channel[i][j];
            if (model->gNBs[i]->cell_id == model->UEs[j]->cell_id) {
                int slots_delay = model->gNBs[i]->stack.mac->mac_config->static_delay_slots;
                if (model->UEs[j]->stack.phy) {
                    model->UEs[j]->stack.phy->static_delay_slots = slots_delay;
                }
                if (model->gNBs[i]->stack.phy) {
                    NR_DL_FRAME_PARMS *fp = &model->gNBs[i]->stack.phy->frame_parms;

                    double sample_rate = fp->samples_per_subframe * 1000.0;
                    int target_delay_samples = fp->get_samples_slot_timestamp(slots_delay, fp, 0);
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
                    model->gNBs[i]->stack.mac->cellSpecificKoffset_slots =
                        model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17 << fp->numerology_index;
                    printf("=== NTN Channel Config ===\n");
                    printf("cellSpecificKoffset_r17 = %d\n", model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17);
                    printf("numerology_index (mu) = %d\n", fp->numerology_index);
                    printf("slots_delay = %d << %d = %d slots\n",
                        model->gNBs[i]->stack.mac->mac_config->cellSpecificKoffset_r17,
                        fp->numerology_index,
                        slots_delay);
                    ntn_link_init(&ch->ul, &prm_ul);
                    ntn_link_init(&ch->dl, &prm_dl);
                    if (ch->dl.delay_samples > max_delay_samples)
                        max_delay_samples = ch->dl.delay_samples;
                } else if (model->gNBs[i]->stack.mac && model->UEs[j]->stack.mac
                           && model->gNBs[i]->stack.mac->mac_config->ntn_delay_mode > 0) {
                    /* MAC-level NTN delay only when configured (static_delay_slots
                     * and/or cellSpecificKoffset_r17). Queues hold pointers only. */
                    gnb_mac_config_t *mac_cfg = model->gNBs[i]->stack.mac->mac_config;
                    int numerology = mac_cfg->numerology;
                    bool dynamic = (mac_cfg->ntn_delay_mode == 2);

                    orbital_elements_t *orb = &model->gNBs[i]->orbit;
                    double max_dist_m = (orb->semi_major_axis * (1.0 + orb->eccentricity)
                                         + EARTH_RADIUS_KM) * 1000.0;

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
        (void)max_delay_samples;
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

    return model;
}

void nr_model_deinit(nr_model_t *model) {
    if (model == NULL)
        return;

    free(model->mac_dl_scratch);
    model->mac_dl_scratch = NULL;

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

static void nr_model_dl_tick_mac(nr_model_t *model) {
    if (!model->channel) return;

    nr_model_config_t *cfg = model->cfg;
    int slot = model->slot;
    int frame = model->frame;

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

            bool has_active_channel = false;
            for (int g2 = 0; g2 < cfg->num_gNBs; g2++) {
                if (model->channel[g2][u].is_active) {
                    has_active_channel = true;
                    break;
                }
            }
            if (!has_active_channel) continue;
            ue_rx_tick((void *)UE, gnb_data);
        }

        if (n_subs == 0)
            memory_pool_free(&model->pool, gnb_data);
    }

    /* Deliver delayed DL */
    for (int u = 0; u < cfg->num_UEs; u++) {
        nr_ue_t *UE = model->UEs[u];
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_channel_t *ch = &model->channel[g][u];
            if (!ntn_mac_link_active(&ch->mac_link)) continue;

            nr_model_dl_envelope_t *env = NULL;
            if (ntn_mac_dl_pop(&ch->mac_link, model->tick, &env) && env && env->rsp) {
                NR_Sched_Rsp_t *rsp = env->rsp;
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
                /* Warmup / empty: no multi-MB memset */
                NR_Sched_Rsp_t *rsp = model->mac_dl_scratch;
                nr_sched_rsp_clear_counts(rsp, frame, slot);
                ue_rx_tick((void *)UE, rsp);
            }
        }
    }
}

static void nr_model_ul_tick_mac(nr_model_t *model) {
    if (!model->channel) return;

    nr_model_config_t *cfg = model->cfg;

    for (int u = 0; u < cfg->num_UEs; u++) {
        ul_model_request_t *ue_data = memory_pool_alloc(&model->ul_pool);
        if (!ue_data) { LOG_E(MODEL, "ul pool alloc\n"); abort(); }
        /* Only clear header fields that producers rely on; payload is filled by UE. */
        ue_data->header = NRMODEL_MAGIC;
        ue_data->nPDUs = 0;
        ue_data->SFN = 0;
        ue_data->Slot = 0;

        nr_ue_t *UE = model->UEs[u];
        ue_tx_tick((void *)UE, ue_data);

        bool delayed = false;
        for (int g = 0; g < cfg->num_gNBs; g++) {
            nr_channel_t *ch = &model->channel[g][u];

            if (ntn_mac_link_active(&ch->mac_link)) {
                /* Store pointer — PDU stays in ul_pool until pop. */
                ntn_mac_ul_push(&ch->mac_link, &ue_data, model->tick);
                delayed = true;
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

        if (!delayed)
            memory_pool_free(&model->ul_pool, ue_data);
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
                memory_pool_free(&model->ul_pool, req);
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