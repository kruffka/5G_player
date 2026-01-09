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

#define ITEM_SIZE 1024*1024
#define POOL_SIZE 4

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
            } else {
                model->channel[i][j].is_active = false;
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
    for (int i = 0; i < cfg->num_gNBs; i++) {    
        data[i] = memory_pool_alloc(&model->pool);
        if (data[i] == NULL) {
            LOG_E(MODEL, "memory pool alloc returned zero\n");
            abort();
        }        
        nr_gnb_t *gNB = model->gNBs[i];
        gnb_tx_tick(gNB, data[i], frame, slot);
    }

    // Channel TODO
    // todo concat data

    // RX to all UEs
    for (int i = 0; i < cfg->num_gNBs; i++) {
        // Send to UEs in same cell id
        for (int j = 0; j < cfg->num_UEs; j++) {
            nr_ue_t *UE = model->UEs[j];
            if (model->channel[i][j].is_active) {
                LOG_D(MODEL, "from gnb#%d to ue#%d with data\n", i, j);
                ue_rx_tick((void *)UE, data[i], frame, slot);
            }
        }
    }
    for (int i = 0; i < cfg->num_gNBs; i++) {
        memory_pool_free(&model->pool, data[i]);
    }
    
}

static void ul_tick(nr_model_t *model) {
    
    if (!model->channel) {
        return;
    }
    nr_model_config_t *cfg = model->cfg;
    void *data[cfg->num_gNBs];

    int numb_slots_frame = model->gNBs[0]->stack.mac->frame_structure.numb_slots_frame;
    int slot = model->tick % numb_slots_frame;
    int frame = (model->tick / numb_slots_frame) % 1024;

    // Recv from all UEs
    for (int i = 0; i < cfg->num_UEs; i++) {
        data[i] = memory_pool_alloc(&model->pool);
        if (data[i] == NULL) {
            LOG_E(MODEL, "memory pool alloc returned zero\n");
            abort();
        }
        nr_ue_t *UE = model->UEs[i];
        ue_tx_tick((void *)UE, (ul_model_request_t *)data[i], frame, slot);
    }

    // Channel TODO

    // Send to gNBs
    for (int i = 0; i < cfg->num_gNBs; i++) {
        nr_gnb_t *gNB = model->gNBs[i];
        for (int j = 0; j < cfg->num_UEs; j++) {
            if (model->channel[i][j].is_active) {
                LOG_D(MODEL, "to gnb#%d from ue#%d with data\n", i, j);
                gnb_rx_tick(gNB, data[i], frame, slot);
            }        
        }
    }

    for (int i = 0; i < cfg->num_UEs; i++) {
        memory_pool_free(&model->pool, data[i]);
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