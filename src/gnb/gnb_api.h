#ifndef _GNB_API_H_
#define _GNB_API_H_

#include "utils/log.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "stack/mac_nr/mac_config.h"
#include "common.h"

typedef struct nr_gNB_mac_s {} nr_gNB_mac_t;
typedef struct nr_gNB_phy_s {} nr_gNB_phy_t;

typedef struct nr_gNB_config_s {
    uint32_t cell_id;
    uint32_t gNB_id;
    rlc_config_t *rlc;
    mac_config_t *mac;
    void *phy;
} nr_gNB_config_t;

typedef struct nr_gNB_stack_s {
    nr_rlc_t *rlc; // gnb
    void *mac;
    void *phy;
} nr_gNB_stack_t;

typedef struct nr_gNB_s {
    uint32_t cell_id;
    uint32_t gNB_id;
    nr_gNB_stack_t stack;
    rx_func rx;
    tx_func tx;
    void *data;
} nr_gnb_t;


void nr_gnb_app_deinit(nr_gnb_t *gNB);

nr_gnb_t *nr_gnb_app_init(nr_gNB_config_t *gNB_cfg);

#endif // _GNB_API_H_