#include <stdio.h>
#include "stack/phy_nr/nr_phy_api.h"
#include "log.h"
#include <stdlib.h>
#include "defs_gNB.h"

nr_phy_t *new_nr_phy_entity(phy_config_t *phy_cfg) {
    
  nr_phy_t *phy = calloc(1, sizeof(nr_phy_t));
  if (phy == NULL) {
    LOG_E(PHY, "Error calloc phy ue\n");
    return NULL;
  }

  PHY_VARS_gNB *gNB = calloc(1, sizeof(PHY_VARS_gNB));

  notifiedFIFO_elt_t *msgL1Tx = newNotifiedFIFO_elt(sizeof(processingData_L1tx_t), 0, &gNB->L1_tx_out, NULL);
  processingData_L1tx_t *msgDataTx = (processingData_L1tx_t *)NotifiedFifoData(msgL1Tx);
  memset(msgDataTx, 0, sizeof(processingData_L1tx_t));
  init_DLSCH_struct(gNB, msgDataTx);
  memset(msgDataTx->ssb, 0, 64 * sizeof(NR_gNB_SSB_t));
  // this will be removed when the msgDataTx is not necessary anymore
  gNB->msgDataTx = msgDataTx;

}

void phy_gnb_tx_tick(nr_phy_t *gNB, void *data_out, int frame, int slot) {
  // LOG_I({HY_gNB, "phy tx tick\n");

  // Schedule from sched resp from l1 fapi

}