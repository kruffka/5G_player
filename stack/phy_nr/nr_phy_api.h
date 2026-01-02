#ifndef _NR_PHY_API_H_
#define _NR_PHY_API_H_

#include "stack/phy_nr/phy_config.h"
#include "stack/phy_nr/nr_phy_entity.h"
#include "stack/phy_nr/PHY/defs_gNB.h"

nr_phy_t *new_nr_phy_entity(phy_config_t *phy_cfg);
int new_nr_gnb_phy_entity(PHY_VARS_gNB *gNB, phy_config_t *phy_cfg);
void phy_gnb_tx_tick(PHY_VARS_gNB *gNB, void *data_out, int frame, int slot);

#endif // _NR_PHY_API_H_