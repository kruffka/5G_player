#ifndef _NR_PHY_API_H_
#define _NR_PHY_API_H_

#include "stack/phy_nr/phy_config.h"
#include "stack/phy_nr/nr_phy_entity.h"

nr_phy_t *new_nr_phy_entity(phy_config_t *phy_cfg);
size_t phy_tx_tick(void *arg, void *data_out, size_t size_out);
void phy_rx_tick(void *arg, void *data_in, size_t size_in);

#endif // _NR_PHY_API_H_