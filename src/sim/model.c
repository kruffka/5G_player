#include <stdlib.h>
#include "gui/gui.h"
#include "config.h"
#include "model.h"
#include "stack/mac_nr/resource_grid_if.h"

nr_model_t *nr_model_init(const char *cfg_filepath) {

    LOG_I(TEST_RLC, "Version: TODO\n");

    nr_model_t *model = calloc(1, sizeof(nr_model_t)); 
    if (model == NULL) {
        LOG_E(NR_MODEL, "Error calloc model\n");
        // todo free cfg
        return NULL;
    }

#define ITEM_SIZE 256*1024
#define POOL_SIZE 20

    // Инициализация пула
    if (memory_pool_init(&model->pool, ITEM_SIZE, POOL_SIZE) != 0) {
        fprintf(stderr, "Failed to initialize memory pool\n");
        return 1;
    }
    
    printf("Memory pool initialized: item_size=%zu, pool_size=%zu\n", 
           model->pool.item_size, model->pool.pool_size);


    model->cfg = parse_json_file(cfg_filepath);
    if (model->cfg == NULL) {
        LOG_E(NR_MODEL, "Error parsing json file config! filepath: %s\n", cfg_filepath);
        return NULL;
    }
    print_config(model->cfg);

    nr_model_config_t *cfg = model->cfg;
    
    model->gNBs = calloc(cfg->num_gNBs, sizeof(nr_ue_t));
    if (model->gNBs == NULL) {
        LOG_E(NR_MODEL, "model->gNBs error calloc\n");
        return NULL;
    }
    for (int i = 0; i < cfg->num_gNBs; i++) {
        model->gNBs[i] = nr_gnb_app_init(&cfg->gNBs[i]);
        if (model->gNBs[i] == NULL) {
            LOG_E(NR_MODEL, "model->gNBs[%d] error init\n", i);
            return NULL;
        }
    }

    model->channel = calloc(cfg->num_gNBs, sizeof(*model->channel));
    if (model->channel == NULL) {
        LOG_E(NR_MODEL, "model->channel error calloc\n");
        return NULL;
    }
    for (int i = 0; i < cfg->num_gNBs; i++) {
        model->channel[i] = calloc(cfg->num_UEs, sizeof(**model->channel));
        if (model->channel[i] == NULL) {
            LOG_E(NR_MODEL, "model->channel[%d] error init\n", i);
            return NULL;
        }
    }

    model->UEs = calloc(cfg->num_UEs, sizeof(*model->UEs));
    if (model->UEs == NULL) {
        LOG_E(NR_MODEL, "model->UEs error calloc\n");
        return NULL;
    }
    for (int i = 0; i < cfg->num_UEs; i++) {
        model->UEs[i] = nr_ue_app_init(&cfg->UEs[i]);
        if (model->UEs[i] == NULL) {
            LOG_E(NR_MODEL, "model->UEs[%d] error init\n", i);
            return NULL;
        }
    }

    for (int i = 0; i < cfg->num_gNBs; i++) {
        printf("[gNB#%d] ", i);
        for (int j = 0; j < cfg->num_UEs; j++) {
            if (model->gNBs[i]->cell_id == model->UEs[j]->cell_id) {
                model->channel[i][j].is_active = true;
                // model->channel[i][j].channel_apply_dl = ntn_channel;
                // model->channel[i][j].channel_apply_ul = ntn_channel;
            } else {
                model->channel[i][j].is_active = false;
                model->channel[i][j].channel_apply_dl = NULL;
                model->channel[i][j].channel_apply_ul = NULL;
            }
            printf("%d ", model->channel[i][j].is_active);
        }
        printf("\n");
    }
#if ENABLE_GUI 
    NR_DL_FRAME_PARMS *fp = &model->gNBs[0]->stack.phy->frame_parms;
    nr_waterfall_setup(fp->ofdm_symbol_size, fp->nb_antennas_tx, fp->symbols_per_slot, fp->samples_per_frame_wCP, fp->slots_per_frame);
#endif

    if (1) {        // local mode
        // ue->rx_tick = rlc_rx_tick;
        // ue->tx_tick = rlc_tx_tick;
        // ue->data = (void *)ue->stack.rlc;
    } else if (2) { // tcp

    } else if (3) { // usrp

    } else {        // no mode
        
    }

    return model;
}

void nr_model_deinit(nr_model_t *model) {

    if (model == NULL) {
        return;
    }

    nr_model_config_t *cfg = model->cfg;

    for (int i = 0; i < cfg->num_UEs; i++) {
       nr_ue_app_deinit(model->UEs[i]);
    }

    for (int i = 0; i < cfg->num_gNBs; i++) {
       nr_gnb_app_deinit(model->gNBs[i]);
    }

    // Вывод статистики
    size_t total, used, free;
    memory_pool_stats(&model->pool, &total, &used, &free);
    printf("Final stats: total=%zu, used=%zu, free=%zu\n", total, used, free);
    
    // Освобождение пула
    memory_pool_destroy(&model->pool);
    printf("Memory pool destroyed\n");
}

static void dl_tick_only_gnb(nr_model_t *model) {
     if (!model->channel) {
        return;
    }
    nr_model_config_t *cfg = model->cfg;
    void *data[cfg->num_gNBs];

    int numb_slots_frame = model->gNBs[0]->stack.mac->frame_structure.numb_slots_frame;
    int slot = model->tick % numb_slots_frame;
    int frame = (model->tick / numb_slots_frame) % 1024;
    
    // Recv data from alls gNBs
    for (int i = 0; i < cfg->num_gNBs; i++) {    
        data[i] = memory_pool_alloc(&model->pool);
        if (data[i] == NULL) {
            LOG_E(MODEL, "memory pool alloc returned zero\n");
            abort();
        }        
        nr_gnb_t *gNB = model->gNBs[i];
        gnb_tx_tick(gNB, data[i], frame, slot);
    }
    for (int i = 0; i < cfg->num_gNBs; i++) {
        memory_pool_free(&model->pool, data[i]);
    }
}

//channel
static void dl_tick(nr_model_t *model) {
    if (!model->channel) {
        return;
    }
    nr_model_config_t *cfg = model->cfg;
    void *data[cfg->num_gNBs];

    int numb_slots_frame = model->gNBs[0]->stack.mac->frame_structure.numb_slots_frame;
    int slot = model->tick % numb_slots_frame;
    int frame = (model->tick / numb_slots_frame) % 1024;
    
    // Recv data from alls gNBs
    for (int g = 0; g < cfg->num_gNBs; g++) {    
        data[g] = memory_pool_alloc(&model->pool);
        if (data[g] == NULL) {
            LOG_E(MODEL, "memory pool alloc returned zero\n");
            abort();
        }        
        nr_gnb_t *gNB = model->gNBs[g];
        gnb_tx_tick(gNB, data[g], frame, slot);
    }

    // Channel TODO
    // todo concat data

    // RX to all UEs
    for (int g = 0; g < cfg->num_gNBs; g++) {
        // Send to UEs in same cell id
        for (int u = 0; u < cfg->num_UEs; u++) {
            nr_ue_t *UE = model->UEs[u];
            if (model->channel[g][u].is_active) {
                LOG_D(MODEL, "from gnb#%d to ue#%d with data %p\n", g, u, data[g]);
                ue_rx_tick((void *)UE, data[g], frame, slot);
            }
        }
    }
    for (int g = 0; g < cfg->num_gNBs; g++) {
        memory_pool_free(&model->pool, data[g]);
    }
    
}

#include <immintrin.h>
#include <stdint.h>

/**
 * Быстрое суммирование I/Q сэмплов (int16_t) с насыщением.
 * @param dst - куда суммируем (gNB buffer)
 * @param src - откуда берем (UE buffer)
 * @param len - количество сэмплов (1 сэмпл = I + Q = 32 бита)
 */
void add_iq_signals_fast(int32_t *dst, int32_t *src, uint32_t len) {
    // В одном __m128i помещается 8 чисел int16_t (т.е. 4 I/Q сэмпла)
    __m128i *dst128 = (__m128i *)dst;
    __m128i *src128 = (__m128i *)src;
    
    // Количество итераций (делим общее кол-во сэмплов на 4)
    uint32_t n_iter = len >> 2; 

    for (uint32_t i = 0; i < n_iter; i++) {
        // Загружаем 128 бит данных
        __m128i v_dst = _mm_loadu_si128(&dst128[i]);
        __m128i v_src = _mm_loadu_si128(&src128[i]);
        
        // Сложение с насыщением (PADDQS): если результат > 32767, станет 32767
        // Это критично для радиосигнала, чтобы избежать "заворота" фазы
        __m128i v_res = _mm_adds_epi16(v_dst, v_src);
        
        // Сохраняем обратно
        _mm_storeu_si128(&dst128[i], v_res);
    }

    // Обработка остатка, если len не кратно 4
    for (uint32_t i = n_iter << 2; i < len; i++) {
        int16_t *d = (int16_t *)&dst[i];
        int16_t *s = (int16_t *)&src[i];
        d[0] = _mm_extract_epi16(_mm_adds_epi16(_mm_cvtsi32_si128(*(int32_t*)d), _mm_cvtsi32_si128(*(int32_t*)s)), 0);
        // Упрощенно для остатка:
        // d[0] = SATURATE_ADD(d[0], s[0]); 
        // d[1] = SATURATE_ADD(d[1], s[1]);
    }
}


static void ul_tick(nr_model_t *model) {
    
    if (!model->channel) {
        return;
    }
    nr_model_config_t *cfg = model->cfg;
    void *data[cfg->num_UEs];

    int numb_slots_frame = model->gNBs[0]->stack.mac->frame_structure.numb_slots_frame;
    int slot = model->tick % numb_slots_frame;
    int frame = (model->tick / numb_slots_frame) % 1024;

    // Recv from all UEs
    for (int u = 0; u < cfg->num_UEs; u++) {
        data[u] = memory_pool_alloc(&model->pool);
        if (data[u] == NULL) {
            LOG_E(MODEL, "memory pool alloc returned zero\n");
            abort();
        }
        nr_ue_t *UE = model->UEs[u];
        ue_tx_tick((void *)UE, data[u], frame, slot);
    }

    // Send to gNBs
    for (int g = 0; g < cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        int samples_per_slot = gNB->stack.phy->frame_parms.get_samples_per_slot(slot, &gNB->stack.phy->frame_parms);
        void *gNB_data = memory_pool_alloc(&model->pool);
        if (gNB_data == NULL) {
            LOG_E(MODEL, "memory pool alloc returned zero\n");
            abort();
        }

    // CHANNEL
    for (int u = 0; u < cfg->num_UEs; u++) {
        if (!model->channel[g][u].is_active) continue;
        if (model->channel[g][u].channel_apply_ul) {
            model->channel[g][u].channel_apply_ul(gNB_data, data[u], samples_per_slot);
        } else {
            add_iq_signals_fast(gNB_data, data[u], samples_per_slot);
        }
    }

        // gNB RX        
        gnb_rx_tick(gNB, gNB_data, frame, slot);

        memory_pool_free(&model->pool, gNB_data);
    }

    for (int u = 0; u < cfg->num_UEs; u++) {
        memory_pool_free(&model->pool, data[u]);
    }
    
}

void nr_model_prepare(nr_model_t *model) {
    if (model == NULL) {
        LOG_E(NR_MODEL, "empty model in tick\n");
        return;
    }
    for (model->tick = model->gNBs[0]->stack.phy->RU_list[0]->sl_ahead; model->tick < model->gNBs[0]->stack.phy->frame_parms.slots_per_frame; ++model->tick) {
        dl_tick_only_gnb(model);
    }
    model->tick = 0;
}

void nr_model_tick(nr_model_t *model) {
    if (model == NULL) {
        LOG_E(NR_MODEL, "empty model in tick\n");
        return;
    }
    
    dl_tick(model);
    ul_tick(model);

    ++model->tick;
}