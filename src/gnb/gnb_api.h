#ifndef _GNB_API_H_
#define _GNB_API_H_

#include "log.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "stack/mac_nr/nr_mac_api.h"
#include "stack/phy_nr/nr_phy_api.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_mac_gNB.h"
#include "stack/phy_nr/PHY/defs_gNB.h"

typedef struct nr_gNB_config_s {
    uint32_t cell_id;
    uint32_t gNB_id;
    rlc_config_t *rlc;
    gnb_mac_config_t *mac;
    phy_config_t *phy;
} nr_gNB_config_t;

typedef struct nr_gNB_stack_s {
    nr_rlc_t *rlc; // gnb
    nr_mac_gnb_t *mac;
    PHY_VARS_gNB *phy;
    nr_gNB_config_t *gnb_cfg;
} nr_gNB_stack_t;

typedef struct nr_gNB_s {
    uint32_t cell_id;
    uint32_t gNB_id;
    int frame_tx;
    int slot_tx;
    int frame_rx;
    int slot_rx;
    nr_gNB_stack_t stack;
} nr_gnb_t;


void nr_gnb_app_deinit(nr_gnb_t *gNB);

nr_gnb_t *nr_gnb_app_init(nr_gNB_config_t *gNB_cfg);

// MAC
void gNB_dl_scheduler(nr_mac_gnb_t *gNB, frame_t frame, slot_t slot, NR_Sched_Rsp_t *sched_info);
void gNB_ul_scheduler(nr_mac_gnb_t *gNB, frame_t frame, slot_t slot, NR_Sched_Rsp_t *sched_info);

// stack
void gnb_tx_tick(nr_gnb_t *gNB, void *data);
void gnb_rx_tick(nr_gnb_t *gNB, void *data);

#endif // _GNB_API_H_