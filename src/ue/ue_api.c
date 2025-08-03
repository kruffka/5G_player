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

    // rlc
    if (ue_cfg->rlc) {
        LOG_D(UE_APP, "RLC enabled\n");

        ue->stack.rlc = new_nr_rlc_ue(ue_cfg->rlc);
        if (ue->stack.rlc == NULL) {
            LOG_E(UE_APP, "Error calloc RLC vars\n");
            goto exit;
        }
    }

    // mac
    if (ue_cfg->mac) {
        LOG_I(UE_APP, "MAC enabled\n");

        ue->stack.mac = calloc(1, sizeof(nr_ue_mac_t));
        if (ue->stack.mac == NULL) {
            LOG_E(UE_APP, "Error calloc MAC vars\n");
            goto exit;
        }
    }

    // phy
    if (ue_cfg->phy) {
        LOG_I(UE_APP, "PHY enabled\n");

        ue->stack.phy = calloc(1, sizeof(nr_ue_phy_t));
        if (ue->stack.phy == NULL) {
            LOG_E(UE_APP, "Error calloc PHY vars\n");
            goto exit;
        }
    }

    return ue;

exit:
    nr_ue_app_deinit(ue);
    return NULL;

}
