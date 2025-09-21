#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "gnb_api.h"
#include "stack/mac_nr/NR_MAC_gNB/mac_proto.h"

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

    int channel_mode = NONE;
    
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

        gnb->stack.mac = new_nr_gnb_mac_entity(gnb_cfg->mac);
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
            LOG_D(gNB_APP, "Select RLC_TRX mode\n");
            gnb->rx_tick = rlc_rx_tick;
            gnb->tx_tick = rlc_tx_tick;
            gnb->data = (void *)gnb->stack.rlc;
        break;
        case MAC_TRX:
            LOG_D(gNB_APP, "Select MAC_TRX mode\n");
            gnb->rx_tick = mac_gnb_rx_tick;
            gnb->tx_tick = mac_gnb_tx_tick;
            gnb->data = (void *)gnb->stack.mac;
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

void gNB_dl_scheduler(nr_mac_gnb_t *gNB, frame_t frame, slot_t slot, NR_Sched_Rsp_t *sched_info)
{
    NR_SCHED_LOCK(&gNB->sched_lock);
    
    sched_info->DL_req.SFN = frame;
    sched_info->DL_req.Slot = slot;

    // clear vrb_maps
    NR_COMMON_channels_t *cc = gNB->common_channels;
    int num_beams = 1;
    if(gNB->beam_info.beam_allocation)
      num_beams = gNB->beam_info.beams_per_period;
    for (int i = 0; i < num_beams; i++)
      memset(cc[0].vrb_map[i], 0, sizeof(uint16_t) * MAX_BWP_SIZE);

    // This schedules MIB
    schedule_nr_mib(gNB, frame, slot, &sched_info->DL_req);

    // This schedules SIB1
    // SIB19 will be scheduled if ntn_Config_r17 is initialized
    schedule_nr_sib1(gNB, frame, slot, &sched_info->DL_req, &sched_info->TX_req);
    schedule_nr_other_sib(gNB, frame, slot, &sched_info->DL_req, &sched_info->TX_req);
    NR_SCHED_UNLOCK(&gNB->sched_lock);
}