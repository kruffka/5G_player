#include <stdlib.h>
#include "gui/gui.h"
#include "config.h"
#include "model.h"

nr_model_t *nr_model_init(const char *cfg_filepath) {

    LOG_I(TEST_RLC, "Version: TODO\n");

    nr_model_t *model = calloc(1, sizeof(nr_model_t)); 
    if (model == NULL) {
        LOG_E(NR_MODEL, "Error calloc model\n");
        // todo free cfg
        return NULL;
    }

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

    model->channel = calloc(cfg->num_gNBs, sizeof(uint8_t *));
    if (model->channel == NULL) {
        LOG_E(NR_MODEL, "model->channel error calloc\n");
        return NULL;
    }
    for (int i = 0; i < cfg->num_gNBs; i++) {
        model->channel[i] = calloc(cfg->num_UEs, sizeof(uint8_t));
        if (model->channel[i] == NULL) {
            LOG_E(NR_MODEL, "model->channel[%d] error init\n", i);
            return NULL;
        }
    }

    model->UEs = calloc(cfg->num_UEs, sizeof(nr_ue_t));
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
}

/* TODO // todo play with pointers instead of copy
#include "mempool.h"

#define ITEM_SIZE 65536
#define POOL_SIZE 10
static memory_pool_t pool;
static bool is_pool_inited = false;
  if (!is_pool_inited) {
    is_pool_inited = true;
    // Инициализация пула
    if (memory_pool_init(&pool, ITEM_SIZE, POOL_SIZE) != 0) {
        fprintf(stderr, "Failed to initialize memory pool\n");
        return 1;
    }
    
    printf("Memory pool initialized: item_size=%zu, pool_size=%zu\n", 
           pool.item_size, pool.pool_size);

  }
*/

//channel
static void dl_tick(nr_model_t *model) {
    if (!model->channel) {
        return;
    }
    nr_model_config_t *cfg = model->cfg;
    size_t size[cfg->num_gNBs];
    uint8_t data[cfg->num_gNBs][32768];

    // Recv data from alls gNBs
    for (int i = 0; i < cfg->num_gNBs; i++) {
        nr_gnb_t *gNB = model->gNBs[i];

        if (gNB->stack.mac) {
            size[i] = gnb_tx_tick((void *)gNB, data[i], sizeof(data[i]));
        }
    }

    // Channel TODO
    // todo concat data

    // RX to all UEs
    for (int i = 0; i < cfg->num_gNBs; i++) {
        // Send to UEs in same cell id
        for (int j = 0; j < cfg->num_UEs; j++) {
            nr_ue_t *UE = model->UEs[j];
            if (model->channel[i][j].is_active) {
                LOG_D(MODEL, "from gnb#%d to ue#%d with data size %lu\n", i, j, size[i]);
                if (UE->stack.mac) {
                    ue_rx_tick((void *)UE, data[i], sizeof(data[i]));
                }
            }
        }
    }
}

static void ul_tick(nr_model_t *model) {
    
    if (!model->channel) {
        return;
    }
    nr_model_config_t *cfg = model->cfg;
    size_t size[cfg->num_gNBs];
    uint8_t data[cfg->num_gNBs][8192];

    // Recv from all UEs
    for (int i = 0; i < cfg->num_UEs; i++) {
        nr_ue_t *UE = model->UEs[i];
        size[i] = ue_tx_tick((void *)(void*)UE, data[i], sizeof(data[i]));
    }

    // Channel TODO

    // Send to gNBs
    for (int i = 0; i < cfg->num_gNBs; i++) {
        nr_gnb_t *gNB = model->gNBs[i];
        for (int j = 0; j < cfg->num_UEs; j++) {
            if (model->channel[i][j].is_active) {
                LOG_D(MODEL, "to gnb#%d from ue#%d with data size %lu\n", i, j, size[i]);
                gnb_rx_tick((void *)gNB, data[i], size[i]);
            }        
        }
    }
}

void nr_model_tick(nr_model_t *model) {
    if (model == NULL) {
        LOG_E(NR_MODEL, "empty model in tick\n");
        return;
    }

    dl_tick(model);
    ul_tick(model);

}