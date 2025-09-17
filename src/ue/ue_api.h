#ifndef _UE_API_H_
#define _UE_API_H_

#include "utils/log.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "stack/mac_nr/nr_mac_api.h"
#include "common.h"

typedef struct nr_ue_mac_s {} nr_ue_mac_t;
typedef struct nr_ue_phy_s {} nr_ue_phy_t;

typedef struct nr_ue_config_s {
    uint32_t ue_id;
    int32_t cell_id;
    rlc_config_t *rlc;
    ue_mac_config_t *mac;
    void *phy;
} nr_ue_config_t;

typedef struct nr_ue_stack_s {
    nr_rlc_t *rlc;
    nr_ue_mac_t *mac;
    nr_ue_phy_t *phy;
} nr_ue_stack_t;

typedef struct nr_ue_s {
    uint32_t ue_id;
    uint32_t cell_id;
    nr_ue_stack_t stack;
    rx_func rx_tick;
    tx_func tx_tick;
    void *data;
} nr_ue_t;

void nr_ue_app_deinit(nr_ue_t *ue);

nr_ue_t *nr_ue_app_init(nr_ue_config_t *ue_cfg);

#endif // _UE_API_H_