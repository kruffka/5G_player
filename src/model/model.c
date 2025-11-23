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

    model->comm_matrix = calloc(cfg->num_gNBs, sizeof(uint8_t *));
    if (model->comm_matrix == NULL) {
        LOG_E(NR_MODEL, "model->comm_matrix error calloc\n");
        return NULL;
    }
    for (int i = 0; i < cfg->num_gNBs; i++) {
        model->comm_matrix[i] = calloc(cfg->num_UEs, sizeof(uint8_t));
        if (model->comm_matrix[i] == NULL) {
            LOG_E(NR_MODEL, "model->comm_matrix[%d] error init\n", i);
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
                model->comm_matrix[i][j] = 1;
            } else {
                model->comm_matrix[i][j] = 0;
            }
            printf("%d ", model->comm_matrix[i][j]);
        }
        printf("\n");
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
    
    nr_model_config_t *cfg = model->cfg;
    size_t size[cfg->num_gNBs];
    uint8_t data[cfg->num_gNBs][32768];

    for (int i = 0; i < cfg->num_gNBs; i++) {
        nr_gnb_t *gNB = model->gNBs[i];
        if (gNB->tx_tick == NULL)  {
            continue;
        }

        // Recv data from gNB
        size[i] = gNB->tx_tick(gNB->data, data[i], sizeof(data[i]));

        // Send to UEs in same cell id
        for (int j = 0; j < cfg->num_UEs; j++) {
            nr_ue_t *UE = model->UEs[j];
            if (model->comm_matrix[i][j] && UE->rx_tick) {
                LOG_D(MODEL, "from gnb#%d to ue#%d with data size %lu\n", i, j, size[i]);
                UE->rx_tick(UE->data, data[i], size[i]);
            }
        }
    }
}

static void ul_tick(nr_model_t *model) {
    
    nr_model_config_t *cfg = model->cfg;
    size_t size[cfg->num_gNBs];
    uint8_t data[cfg->num_gNBs][8192];

    // Recv from all UEs
    for (int i = 0; i < cfg->num_UEs; i++) {
        nr_ue_t *UE = model->UEs[i];
        if (UE->tx_tick) {
            size[i] = UE->tx_tick(UE->data, data[i], sizeof(data[i]));
        } else {
            size[i] = 0;
        }

    }

    // Send to gNBs
    for (int i = 0; i < cfg->num_gNBs; i++) {
        nr_gnb_t *gNB = model->gNBs[i];
        for (int j = 0; j < cfg->num_UEs; j++) {
            if (model->comm_matrix[i][j] && gNB->rx_tick) {
                LOG_D(MODEL, "to gnb#%d from ue#%d with data size %lu\n", i, j, size[i]);
                gNB->rx_tick(gNB->data, data[i], size[i]);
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