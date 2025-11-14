#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "ue_api.h"

void nr_ue_app_deinit(nr_ue_t *ue) {
    if (ue) {
        free(ue->stack.rlc);
        free(ue->stack.mac);
        free(ue->stack.phy);
    }
    free(ue);
}

nr_ue_t *nr_ue_app_init(nr_ue_config_t *ue_cfg) {

    // init l1/l2
    nr_ue_t *ue = calloc(1, sizeof(nr_ue_t));
    if (ue == NULL) {
        LOG_E(UE_APP, "Error calloc NR UE vars\n");
        goto exit;
    }

    int channel_mode = NONE;

    // rlc
    if (ue_cfg->rlc) {
        LOG_D(UE_APP, "RLC enabled\n");

        ue->stack.rlc = new_nr_rlc_entity(ue_cfg->rlc);
        if (ue->stack.rlc == NULL) {
            LOG_E(UE_APP, "Error calloc RLC vars\n");
            goto exit;
        }
        channel_mode = RLC_TRX;
    }

    // mac
    if (ue_cfg->mac) {
        LOG_I(UE_APP, "MAC enabled\n");

        ue->stack.mac = new_nr_ue_mac_entity(ue_cfg->mac);
        if (ue->stack.mac == NULL) {
            LOG_E(UE_APP, "Error calloc MAC vars\n");
            goto exit;
        }
        channel_mode = MAC_TRX;
    }

    // phy
    if (ue_cfg->phy) {
        LOG_I(UE_APP, "PHY enabled\n");

        ue->stack.phy = new_nr_phy_entity(ue_cfg->phy);
        if (ue->stack.phy == NULL) {
            LOG_E(UE_APP, "Error calloc PHY vars\n");
            goto exit;
        }
        channel_mode = PHY_TRX;
    }

    // Select channel model
    switch (channel_mode) {
        case RLC_TRX:
            LOG_D(UE_APP, "Select RLC_TRX mode\n");
            ue->rx_tick = rlc_rx_tick;
            ue->tx_tick = rlc_tx_tick;
            ue->data = (void *)ue->stack.rlc;
        break;
        case MAC_TRX:
            LOG_D(UE_APP, "Select MAC_TRX mode\n");
            ue->rx_tick = mac_ue_rx_tick;
            ue->tx_tick = mac_ue_tx_tick;
            ue->data = (void *)ue->stack.mac;
        break;
        case PHY_TRX:
            LOG_D(UE_APP, "Select PHY_TRX mode\n");
            ue->rx_tick = phy_rx_tick;
            ue->tx_tick = phy_tx_tick;
            ue->data = (void *)ue->stack.phy;
        break;
        case NONE:
            LOG_W(UE_APP, "Got channel mode 'NONE'\n");
            goto exit;
            break;
        default:
            LOG_E(UE_APP, "Unknown channel mode %d\n", channel_mode);
    }


    return ue;

exit:
    nr_ue_app_deinit(ue);
    return NULL;

}
