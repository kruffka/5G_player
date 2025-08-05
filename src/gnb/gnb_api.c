#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "gnb_api.h"

void nr_gnb_app_deinit(nr_gnb_t *gnb) {
    if (gnb) {
        free(gnb->stack.rlc);
        free(gnb->stack.mac);
        free(gnb->stack.phy);
    }
    free(gnb);
}

nr_gnb_t *nr_gnb_app_init(nr_gNB_config_t *gnb_cfg) {

    // init l1/l2
    nr_gnb_t *gnb = calloc(1, sizeof(nr_gnb_t));
    if (gnb == NULL) {
        LOG_E(gNB_APP, "Error calloc NR gNB vars\n");
        goto exit;
    }

    int channel_mode = -1;
    
    // rlc
    if (gnb_cfg->rlc) {
        LOG_D(gNB_APP, "RLC enabled\n");

        gnb->stack.rlc = new_nr_rlc_entity(gnb_cfg->rlc);
        if (gnb->stack.rlc == NULL) {
            LOG_E(gNB_APP, "Error calloc RLC vars\n");
            goto exit;
        }
        channel_mode = RLC_TRX;
    }

    // mac
    if (gnb_cfg->mac) {
        LOG_I(gNB_APP, "MAC enabled\n");

        gnb->stack.mac = calloc(1, sizeof(nr_gNB_mac_t));
        if (gnb->stack.mac == NULL) {
            LOG_E(gNB_APP, "Error calloc MAC vars\n");
            goto exit;
        }
        channel_mode = MAC_TRX;
    }

    // phy
    if (gnb_cfg->phy) {
        LOG_I(gNB_APP, "PHY enabled\n");

        gnb->stack.phy = calloc(1, sizeof(nr_gNB_phy_t));
        if (gnb->stack.phy == NULL) {
            LOG_E(gNB_APP, "Error calloc PHY vars\n");
            goto exit;
        }
        channel_mode = PHY_TRX;
    }

    // Select channel model
    switch (channel_mode) {
        case RLC_TRX:
            LOG_D(gNB_APP, "Select RLC_TRX mode\n")
            gnb->rx = rlc_rx_tick;
            gnb->tx = rlc_tx_tick;
            gnb->data = (void *)gnb->stack.rlc;
        break;
        case MAC_TRX:
            // gnb->rx = ;
            // gnb->tx = ;
        break;
        case PHY_TRX:
            // gnb->rx = ;
            // gnb->tx = ;
        break;
        default:
            LOG_E(gNB_APP, "Unknown channel mode %d\n", channel_mode);
    }


    return gnb;

exit:
    nr_gnb_app_deinit(gnb);
    return NULL;

}
