#ifndef _NR_MODEL_H_
#define _NR_MODEL_H_

#include "config.h"
#include "ue/ue_api.h"
#include "gnb/gnb_api.h"
#include "channel.h"

typedef struct model_app_s {
    nr_ue_t **UEs;
    nr_gnb_t **gNBs;
    nr_model_config_t *cfg;
    channel_t **channel; // channel matrix
} nr_model_t;

nr_model_t *nr_model_init(const char *cfg_filepath);

void nr_model_deinit(nr_model_t *model);

void nr_model_tick(nr_model_t *model);

#endif // _NR_MODEL_H_