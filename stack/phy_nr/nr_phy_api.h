#ifndef _NR_PHY_API_H_
#define _NR_PHY_API_H_

#include "stack/phy_nr/phy_config.h"
#include "stack/phy_nr/nr_phy_entity.h"
#include "stack/phy_nr/PHY/defs_gNB.h"
#include "stack/phy_nr/PHY/defs_nr_UE.h"

#define SPEED_OF_LIGHT 299792458.0

int new_nr_gnb_phy_entity(PHY_VARS_gNB *gNB, phy_config_t *phy_cfg);
void phy_gnb_tx_tick(PHY_VARS_gNB *gNB, void *data_out, int frame, int slot);
void phy_gnb_rx_tick(PHY_VARS_gNB *gNB, void *data_in, int frame, int slot);

PHY_VARS_NR_UE *new_nr_ue_phy_entity(phy_config_t *phy_cfg);
void phy_ue_rx_tick(PHY_VARS_NR_UE *UE, void *data_in, int frame, int slot);
void phy_ue_tx_tick(PHY_VARS_NR_UE *UE, void *data_out, int frame, int slot);
#endif // _NR_PHY_API_H_