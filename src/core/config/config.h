#ifndef _CONFIG_H_
#define _CONFIG_H_

#include "src/ue/ue_api.h"
#include "src/gnb/gnb_api.h"

typedef struct nr_model_config_s {
    int num_UEs;
    int num_gNBs;
    nr_ue_config_t *UEs;
    nr_gNB_config_t *gNBs;
} nr_model_config_t;

nr_model_config_t* parse_json_file(const char *filename);
int save_json_file(nr_model_config_t **config_p, const char *filename);

void print_config(const nr_model_config_t *config);

#endif // _CONFIG_H_