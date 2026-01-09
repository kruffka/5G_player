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
    
    // rlc
    if (gnb_cfg->rlc) {
        LOG_D(gNB_APP, "RLC enabled\n");

        gnb->stack.rlc = new_nr_rlc_entity(gnb_cfg->rlc);
        if (gnb->stack.rlc == NULL) {
            LOG_E(gNB_APP, "Error calloc RLC vars\n");
            goto exit;
        }
    }

    // mac
    if (gnb_cfg->mac) {
        LOG_I(gNB_APP, "MAC enabled\n");

        gnb->stack.mac = calloc(1, sizeof(nr_mac_gnb_t));
        gnb->stack.phy = calloc(1, sizeof(PHY_VARS_gNB));
        gnb->stack.mac->phy_p = gnb->stack.phy;

        int rc = new_nr_gnb_mac_entity(gnb->stack.mac, gnb_cfg->mac);
        if (rc < 0) {
            LOG_E(gNB_APP, "Error init MAC vars\n");
            goto exit;
        }
    }

    // phy
    // if (gnb_cfg->phy) {
        LOG_I(gNB_APP, "PHY enabled\n");
        phy_config_t phy_cfg = {.id = gnb_cfg->gNB_id};
        int rc = new_nr_gnb_phy_entity(gnb->stack.phy, &phy_cfg);
        if (rc < 0) {
            LOG_E(gNB_APP, "Error init PHY vars\n");
            goto exit;
        }
        gnb->stack.phy->mac_p = gnb->stack.mac;
    // }

    return gnb;

exit:
    nr_gnb_app_deinit(gnb);
    return NULL;

}

void clear_nr_nfapi_information(nr_mac_gnb_t *gNB,
                                int CC_idP,
                                frame_t frameP,
                                slot_t slotP,
                                nfapi_nr_dl_tti_request_t *DL_req,
                                nfapi_nr_tx_data_request_t *TX_req,
                                nfapi_nr_ul_dci_request_t *UL_dci_req)
{
  /* called below and in simulators, so we assume a lock but don't require it */
  const int num_slots = gNB->frame_structure.numb_slots_frame;
  UL_tti_req_ahead_initialization(gNB, num_slots, CC_idP, frameP, slotP);

  nfapi_nr_dl_tti_pdcch_pdu_rel15_t **pdcch = (nfapi_nr_dl_tti_pdcch_pdu_rel15_t **)gNB->pdcch_pdu_idx[CC_idP];

  gNB->pdu_index[CC_idP] = 0;

  DL_req[CC_idP].SFN = frameP;
  DL_req[CC_idP].Slot = slotP;
  DL_req[CC_idP].dl_tti_request_body.nPDUs             = 0;
  DL_req[CC_idP].dl_tti_request_body.nGroup = 0;
  memset(pdcch, 0, sizeof(*pdcch) * MAX_NUM_CORESET);

  UL_dci_req[CC_idP].SFN = frameP;
  UL_dci_req[CC_idP].Slot = slotP;
  UL_dci_req[CC_idP].numPdus = 0;

  /* advance last round's future UL_tti_req to be ahead of current frame/slot */
  const int size = gNB->UL_tti_req_ahead_size;
  const int prev_slot = frameP * num_slots + slotP + size - 1;
  nfapi_nr_ul_tti_request_t *future_ul_tti_req = &gNB->UL_tti_req_ahead[CC_idP][prev_slot % size];
  future_ul_tti_req->SFN = (prev_slot / num_slots) % 1024;
  LOG_D(NR_MAC, "%d.%d UL_tti_req_ahead SFN.slot = %d.%d for index %d \n", frameP, slotP, future_ul_tti_req->SFN, future_ul_tti_req->Slot, prev_slot % size);
  /* future_ul_tti_req->Slot is fixed! */
  for (int i = 0; i < future_ul_tti_req->n_pdus; i++) {
    future_ul_tti_req->pdus_list[i].pdu_type = 0;
    future_ul_tti_req->pdus_list[i].pdu_size = 0;
  }
  future_ul_tti_req->n_pdus = 0;
  future_ul_tti_req->n_ulsch = 0;
  future_ul_tti_req->n_ulcch = 0;
  future_ul_tti_req->n_group = 0;

  TX_req[CC_idP].Number_of_PDUs = 0;
}

void gNB_dl_scheduler(nr_mac_gnb_t *gNB, frame_t frame, slot_t slot, NR_Sched_Rsp_t *sched_info)
{
    NR_SCHED_LOCK(&gNB->sched_lock);
    
    sched_info->DL_req.SFN = frame;
    sched_info->DL_req.Slot = slot;
    int slots_frame = gNB->frame_structure.numb_slots_frame;

    // clear vrb_maps
    NR_COMMON_channels_t *cc = gNB->common_channels;
    for (int CC_id = 0; CC_id < MAX_NUM_CCs; CC_id++) {
        int num_beams = 1;
        if(gNB->beam_info.beam_allocation)
            num_beams = gNB->beam_info.beams_per_period;
        // clear vrb_maps
        for (int i = 0; i < num_beams; i++)
            memset(cc[CC_id].vrb_map[i], 0, sizeof(uint16_t) * MAX_BWP_SIZE);
        // clear last scheduled slot's content (only)!
        const int size = gNB->vrb_map_UL_size;
        const int prev_slot = frame * slots_frame + slot + size - 1;
        for (int i = 0; i < num_beams; i++) {
            uint16_t *vrb_map_UL = cc[CC_id].vrb_map_UL[i];
            memcpy(&vrb_map_UL[prev_slot % size * MAX_BWP_SIZE], &gNB->ulprbbl, sizeof(uint16_t) * MAX_BWP_SIZE);
        }
        clear_nr_nfapi_information(gNB, CC_id, frame, slot, &sched_info->DL_req, &sched_info->TX_req, &sched_info->UL_dci_req);
    }
    // This schedules MIB
    schedule_nr_mib(gNB, frame, slot, &sched_info->DL_req);

    // This schedules SIB1
    // SIB19 will be scheduled if ntn_Config_r17 is initialized
    schedule_nr_sib1(gNB, frame, slot, &sched_info->DL_req, &sched_info->TX_req);
    schedule_nr_other_sib(gNB, frame, slot, &sched_info->DL_req, &sched_info->TX_req);

    nr_schedule_RA(gNB, frame, slot, &sched_info->UL_dci_req, &sched_info->DL_req, &sched_info->TX_req);
#if ENABLE_GUI
    if (gNB->updateGrid) {
        gNB->updateGrid(sched_info, frame, slot);
    }
#endif
    NR_SCHED_UNLOCK(&gNB->sched_lock);
}

/* the structure nfapi_nr_ul_tti_request_t is very big, let's copy only what is necessary */
static void copy_ul_tti_req(nfapi_nr_ul_tti_request_t *to, nfapi_nr_ul_tti_request_t *from)
{
  int i;

  to->header = from->header;
  to->SFN = from->SFN;
  to->Slot = from->Slot;
  to->n_pdus = from->n_pdus;
  to->rach_present = from->rach_present;
  to->n_ulsch = from->n_ulsch;
  to->n_ulcch = from->n_ulcch;
  to->n_group = from->n_group;

  for (i = 0; i < from->n_pdus; i++) {
    to->pdus_list[i].pdu_type = from->pdus_list[i].pdu_type;
    to->pdus_list[i].pdu_size = from->pdus_list[i].pdu_size;

    switch (from->pdus_list[i].pdu_type) {
      case NFAPI_NR_UL_CONFIG_PRACH_PDU_TYPE:
        to->pdus_list[i].prach_pdu = from->pdus_list[i].prach_pdu;
        break;
      case NFAPI_NR_UL_CONFIG_PUSCH_PDU_TYPE:
        to->pdus_list[i].pusch_pdu = from->pdus_list[i].pusch_pdu;
        break;
      case NFAPI_NR_UL_CONFIG_PUCCH_PDU_TYPE:
        to->pdus_list[i].pucch_pdu = from->pdus_list[i].pucch_pdu;
        break;
      case NFAPI_NR_UL_CONFIG_SRS_PDU_TYPE:
        to->pdus_list[i].srs_pdu = from->pdus_list[i].srs_pdu;
        break;
    }
  }

  for (i = 0; i < from->n_group; i++)
    to->groups_list[i] = from->groups_list[i];
}
void gNB_ul_scheduler(nr_mac_gnb_t *gNB, frame_t frame, slot_t slot, NR_Sched_Rsp_t *sched_info) {
    NR_SCHED_LOCK(&gNB->sched_lock);

    NR_COMMON_channels_t *cc = &gNB->common_channels[0];
    NR_ServingCellConfigCommon_t *scc = cc->ServingCellConfigCommon;
    int slots_frame = gNB->frame_structure.numb_slots_frame;

    const int n_slots_ahead = slots_frame - cc->prach_len + get_NTN_Koffset(scc);
    const frame_t f = (frame + (slot + n_slots_ahead) / slots_frame) % 1024;
    const slot_t s = (slot + n_slots_ahead) % slots_frame;
    schedule_nr_prach(gNB, f, s);

    // nr_schedule_RA(module_idP, frame, slot, &sched_info->UL_dci_req, &sched_info->DL_req, &sched_info->TX_req);
    /* TODO: we copy from gNB->UL_tti_req_ahead[0][current_index], ie. CC_id == 0,
    * is more than 1 CC supported?
    */
    AssertFatal(MAX_NUM_CCs == 1, "only 1 CC supported\n");
    const int current_index = ul_buffer_index(frame, slot, slots_frame, gNB->UL_tti_req_ahead_size);
    copy_ul_tti_req(&sched_info->UL_tti_req, &gNB->UL_tti_req_ahead[0][current_index]);

    NR_SCHED_UNLOCK(&gNB->sched_lock);
}

void gnb_tx_tick(nr_gnb_t *gNB, void *data, int frame, int slot) {

    // rlc
    if (gNB->stack.rlc) {
        // rlc_tx_tick();
    }

    // mac
    if (gNB->stack.mac) {
        nr_mac_gnb_t *mac = gNB->stack.mac;
        mac->tx_frame = frame;
        mac->tx_slot = slot;// (slot + gNB->stack.phy->RU_list[0]->sl_ahead) % gNB->stack.phy->frame_parms.slots_per_frame;
        mac_gnb_tx_tick(mac, (NR_Sched_Rsp_t *)data);
    }

    // phy
    if (gNB->stack.phy) {
        PHY_VARS_gNB *phy = gNB->stack.phy;
        phy_gnb_tx_tick(phy, data, frame, slot);
    }
}


void gnb_rx_tick(nr_gnb_t *gNB, void *data, int frame, int slot) {

    // rlc

    // mac
    // if (gNB->stack.mac) {
    //     nr_mac_gnb_t *mac = gNB->stack.mac;
    //     mac->rx_frame = frame;
    //     mac->rx_slot = slot;
    //     mac_gnb_rx_tick(gNB->stack.mac, (ul_model_request_t *)data);
    // }

    // phy
    if (gNB->stack.phy) {
        PHY_VARS_gNB *phy = gNB->stack.phy;
        phy_gnb_rx_tick(phy, data, frame, slot);
    }
}