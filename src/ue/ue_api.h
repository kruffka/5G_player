#ifndef _UE_API_H_
#define _UE_API_H_

#include "utils/log.h"
#include "stack/rlc_nr/nr_rlc_api.h"

typedef struct nr_ue_mac_s {} nr_ue_mac_t;
typedef struct nr_ue_phy_s {} nr_ue_phy_t;

typedef struct nr_ue_config_s {
    rlc_config_t *rlc;
    void *mac;
    void *phy;
} nr_ue_config_t;

typedef struct nr_ue_stack_s {
    nr_rlc_ue_t *rlc;
    nr_ue_mac_t *mac;
    nr_ue_phy_t *phy;
} nr_ue_stack_t;

typedef struct nr_ue_s {
    nr_ue_stack_t stack;
} nr_ue_t;

void nr_ue_app_deinit(nr_ue_t *ue);

nr_ue_t *nr_ue_app_init(nr_ue_config_t *ue_cfg);

#endif // _UE_API_H_