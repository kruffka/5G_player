#ifndef _CONFIG_H_
#define _CONFIG_H_

#include "cJSON.h"
#include "stack/rlc_nr/rlc_config.h"

rlc_entity_conf_t* parse_rlc_entity(cJSON *entity_json);
void free_rlc_config(rlc_config_t *config, int num_ues);
rlc_config_t* parse_json_file(const char *filename, int *num_ues);
void print_config(const rlc_config_t *config, int num_ues);

#endif // _CONFIG_H_