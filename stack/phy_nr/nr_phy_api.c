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

size_t phy_tx_tick(void *arg, void *data_out, size_t size_out) {

  LOG_D(PHY, "phy_tx_tick()\n");
  if (arg == NULL) {
    LOG_E(PHY, "data arg is NULL\n");
    return 0;
  }
  nr_phy_t *phy = (nr_phy_t *)arg;
  
  // GNB tx first


  size_t size = 0;

  return size;

}


void phy_rx_tick(void *arg, void *data_in, size_t size_in) {

  LOG_D(PHY, "phy_rx_tick()\n");
  if (arg == NULL) {
    LOG_E(PHY, "data arg is NULL\n");
    return;
  }

  nr_phy_t *phy = (nr_phy_t *)arg;


}