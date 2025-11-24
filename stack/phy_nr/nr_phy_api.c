#include <stdio.h>
#include "stack/phy_nr/nr_phy_api.h"
#include "log.h"
#include <stdlib.h>

nr_phy_t *new_nr_phy_entity(phy_config_t *phy_cfg) {
    
  nr_phy_t *phy = calloc(1, sizeof(nr_phy_t));
  if (phy == NULL) {
    LOG_E(PHY, "Error calloc phy ue\n");
    return NULL;
  }

}

void phy_gnb_tx_tick(nr_phy_t *gNB, void *data_out, int frame, int slot) {
  // LOG_I({HY_gNB, "phy tx tick\n");

  // Schedule from sched resp from l1 fapi

}