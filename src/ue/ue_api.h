#ifndef _UE_API_H_
#define _UE_API_H_

#include "log.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "stack/mac_nr/nr_mac_api.h"
#include "stack/phy_nr/nr_phy_api.h"
#include "stack/mac_nr/nr_rrc_ue_defs.h"

typedef struct nr_ue_config_s {
    uint32_t ue_id;
    int32_t cell_id;
    rlc_config_t *rlc;
    ue_mac_config_t *mac;
    phy_config_t  *phy;

    double latitude;      // [градусы] - начальная широта UE
    double longitude;     // [градусы] - начальная долгота UE
} nr_ue_config_t;

typedef struct nr_ue_stack_s {
    nr_rrc_ue_t *rrc;
    nr_rlc_t *rlc;
    nr_mac_ue_t *mac;
    PHY_VARS_NR_UE *phy;
} nr_ue_stack_t;

typedef struct nr_ue_s {
    uint32_t ue_id;
    uint32_t cell_id;
    nr_ue_stack_t stack;
    int frame_rx;
    int slot_rx;
    int frame_tx;
    int slot_tx;
    int slots_per_frame;
} nr_ue_t;

void nr_ue_app_deinit(nr_ue_t *ue);

nr_ue_t *nr_ue_app_init(nr_ue_config_t *ue_cfg);

void ue_rx_tick(void *arg, void *data_in);
void ue_tx_tick(void *arg, void *data_out);

#endif // _UE_API_H_