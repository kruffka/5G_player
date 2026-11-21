/*
 * Licensed to the OpenAirInterface (OAI) Software Alliance under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.
 * The OpenAirInterface Software Alliance licenses this file to You under
 * the OAI Public License, Version 1.1  (the "License"); you may not use this file
 * except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.openairinterface.org/?page_id=698
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *-------------------------------------------------------------------------------
 * For more information about the OpenAirInterface (OAI) Software Alliance:
 *      contact@openairinterface.org
 */

/*! \file       gNB_scheduler_dlsch.c
 * \brief       procedures related to gNB for the DLSCH transport channel
 * \author      Guido Casati
 * \date        2019
 * \email:      guido.casati@iis.fraunhofe.de
 * \version     1.0
 * @ingroup     _mac

 */

#include "nr_common.h"
#include <stdlib.h>   /* getenv: SIM_PF_FILL (абляция T6) */
/*MAC*/
#include "nr_mac.h"
#include "NR_MAC_gNB/nr_mac_gNB.h"
#include "NR_MAC_gNB/mac_proto.h"
#include "NR_MAC_gNB/cell_hop_ul_gate.h"
#include "gnb/gnb_api.h"
/*TAG*/
#include "NR_TAG-Id.h"

/*Softmodem params*/
#include "../../../nfapi/oai_integration/vendor_ext.h"

////////////////////////////////////////////////////////
/////* DLSCH MAC PDU generation (6.1.2 TS 38.321) */////
////////////////////////////////////////////////////////
#define OCTET 8
#define HALFWORD 16
#define WORD 32
//#define SIZE_OF_POINTER sizeof (void *)

int get_dl_tda(const nr_mac_gnb_t *nrmac, int slot)
{
  /* we assume that this function is mutex-protected from outside */
  const frame_structure_t *fs = &nrmac->frame_structure;

  // Use special TDA in case of CSI-RS
  if (nrmac->UE_info.sched_csirs > 0)
    return 1;

  int tda_index = nrmac->default_dl_tda_idx;

  if (fs->frame_type == TDD) {
    int s = get_slot_idx_in_period(slot, fs);
    // if there is a mixed slot where we can transmit DL
    const tdd_bitmap_t *tdd_slot_bitmap = fs->period_cfg.tdd_slot_bitmap;
    if (tdd_slot_bitmap[s].num_dl_symbols > 1 && is_mixed_slot(s, fs)) {
      tda_index = 2;
    }
  }

  /* Clamp the selected TDA index against the DL TDA list that the UE has
   * actually received. If the list was built without a mixed-slot TDA entry
   * (this BWP has no mixed slot in the common config), requesting index 2
   * would overflow on the UE side and the corresponding DCI (Msg2/Msg4/DLSCH)
   * would be silently dropped, stalling RA. Fall back to the default TDA when
   * the slot-specific choice is out of range. */
    NR_PDSCH_TimeDomainResourceAllocationList_t *tdalist = NULL;
  const NR_ServingCellConfigCommon_t *scc = nrmac->common_channels[0].ServingCellConfigCommon;
  if (scc && scc->downlinkConfigCommon && scc->downlinkConfigCommon->initialDownlinkBWP &&
      scc->downlinkConfigCommon->initialDownlinkBWP->pdsch_ConfigCommon &&
      scc->downlinkConfigCommon->initialDownlinkBWP->pdsch_ConfigCommon->present ==
          NR_SetupRelease_PDSCH_ConfigCommon_PR_setup) {
    tdalist = scc->downlinkConfigCommon->initialDownlinkBWP->pdsch_ConfigCommon->choice.setup
                  ->pdsch_TimeDomainAllocationList;
  }
  if (tdalist && tda_index >= tdalist->list.count) {
    LOG_W(NR_MAC,
          "%4d.%2d requested DL TDA index %d but only %d entries configured, clamping to %d\n",
          nrmac->frame,
          slot,
          tda_index,
          (int)tdalist->list.count,
          nrmac->default_dl_tda_idx);
    tda_index = nrmac->default_dl_tda_idx;
  }

  return tda_index;
}

// Compute and write all MAC CEs and subheaders, and return number of written
// bytes
int nr_write_ce_dlsch_pdu(nr_mac_gnb_t *gNB,
                          const NR_UE_sched_ctrl_t *ue_sched_ctl,
                          unsigned char *mac_pdu,
                          unsigned char drx_cmd,
                          unsigned char *ue_cont_res_id)
{
  /* already mutex protected: called below and in _RA.c */
  NR_SCHED_ENSURE_LOCKED(&gNB->sched_lock);

  NR_MAC_SUBHEADER_FIXED *mac_pdu_ptr = (NR_MAC_SUBHEADER_FIXED *) mac_pdu;
  uint8_t last_size = 0;
  int offset = 0, mac_ce_size, i, timing_advance_cmd, tag_id = 0;
  // MAC CEs
  uint8_t mac_header_control_elements[16], *ce_ptr;
  ce_ptr = &mac_header_control_elements[0];

  // DRX command subheader (MAC CE size 0)
  if (drx_cmd != 255) {
    mac_pdu_ptr->R = 0;
    mac_pdu_ptr->LCID = DL_SCH_LCID_DRX;
    //last_size = 1;
    mac_pdu_ptr++;
  }

  // Timing Advance subheader
  /* This was done only when timing_advance_cmd != 31
  // now TA is always send when ta_timer resets regardless of its value
  // this is done to avoid issues with the timeAlignmentTimer which is
  // supposed to monitor if the UE received TA or not */
  if (ue_sched_ctl->ta_apply) {
    mac_pdu_ptr->R = 0;
    mac_pdu_ptr->LCID = DL_SCH_LCID_TA_COMMAND;
    //last_size = 1;
    mac_pdu_ptr++;
    // TA MAC CE (1 octet)
    timing_advance_cmd = ue_sched_ctl->ta_update;
    AssertFatal(timing_advance_cmd < 64, "timing_advance_cmd %d > 63\n", timing_advance_cmd);
    ((NR_MAC_CE_TA *) ce_ptr)->TA_COMMAND = timing_advance_cmd;    //(timing_advance_cmd+31)&0x3f;

    tag_id = gNB->tag->tag_Id;
    ((NR_MAC_CE_TA *) ce_ptr)->TAGID = tag_id;

    LOG_D(NR_MAC, "NR MAC CE timing advance command = %d (%d) TAG ID = %d\n", timing_advance_cmd, ((NR_MAC_CE_TA *) ce_ptr)->TA_COMMAND, tag_id);
    mac_ce_size = sizeof(NR_MAC_CE_TA);
    // Copying  bytes for MAC CEs to the mac pdu pointer
    memcpy((void *) mac_pdu_ptr, (void *) ce_ptr, mac_ce_size);
    ce_ptr += mac_ce_size;
    mac_pdu_ptr += (unsigned char) mac_ce_size;
  }

  // Contention resolution fixed subheader and MAC CE
  if (ue_cont_res_id) {
    mac_pdu_ptr->R = 0;
    mac_pdu_ptr->LCID = DL_SCH_LCID_CON_RES_ID;
    mac_pdu_ptr++;
    //last_size = 1;
    // contention resolution identity MAC ce has a fixed 48 bit size
    // this contains the UL CCCH SDU. If UL CCCH SDU is longer than 48 bits,
    // it contains the first 48 bits of the UL CCCH SDU
    LOG_D(NR_MAC,
          "[gNB ][RAPROC] Generate contention resolution msg: %x.%x.%x.%x.%x.%x\n",
          ue_cont_res_id[0],
          ue_cont_res_id[1],
          ue_cont_res_id[2],
          ue_cont_res_id[3],
          ue_cont_res_id[4],
          ue_cont_res_id[5]);
    // Copying bytes (6 octects) to CEs pointer
    mac_ce_size = 6;
    memcpy(ce_ptr, ue_cont_res_id, mac_ce_size);
    // Copying bytes for MAC CEs to mac pdu pointer
    memcpy((void *) mac_pdu_ptr, (void *) ce_ptr, mac_ce_size);
    ce_ptr += mac_ce_size;
    mac_pdu_ptr += (unsigned char) mac_ce_size;
  }

  //TS 38.321 Sec 6.1.3.15 TCI State indication for UE Specific PDCCH MAC CE SubPDU generation
  if (ue_sched_ctl->UE_mac_ce_ctrl.pdcch_state_ind.is_scheduled) {
    //filling subheader
    mac_pdu_ptr->R = 0;
    mac_pdu_ptr->LCID = DL_SCH_LCID_TCI_STATE_IND_UE_SPEC_PDCCH;
    mac_pdu_ptr++;
    //Creating the instance of CE structure
    NR_TCI_PDCCH  nr_UESpec_TCI_StateInd_PDCCH;
    //filling the CE structre
    nr_UESpec_TCI_StateInd_PDCCH.CoresetId1 = ((ue_sched_ctl->UE_mac_ce_ctrl.pdcch_state_ind.coresetId) & 0xF) >> 1; //extracting MSB 3 bits from LS nibble
    nr_UESpec_TCI_StateInd_PDCCH.ServingCellId = (ue_sched_ctl->UE_mac_ce_ctrl.pdcch_state_ind.servingCellId) & 0x1F; //extracting LSB 5 Bits
    nr_UESpec_TCI_StateInd_PDCCH.TciStateId = (ue_sched_ctl->UE_mac_ce_ctrl.pdcch_state_ind.tciStateId) & 0x7F; //extracting LSB 7 bits
    nr_UESpec_TCI_StateInd_PDCCH.CoresetId2 = (ue_sched_ctl->UE_mac_ce_ctrl.pdcch_state_ind.coresetId) & 0x1; //extracting LSB 1 bit
    LOG_D(NR_MAC, "NR MAC CE TCI state indication for UE Specific PDCCH = %d \n", nr_UESpec_TCI_StateInd_PDCCH.TciStateId);
    mac_ce_size = sizeof(NR_TCI_PDCCH);
    // Copying  bytes for MAC CEs to the mac pdu pointer
    memcpy((void *) mac_pdu_ptr, (void *)&nr_UESpec_TCI_StateInd_PDCCH, mac_ce_size);
    //incrementing the PDU pointer
    mac_pdu_ptr += (unsigned char) mac_ce_size;
  }

  //TS 38.321 Sec 6.1.3.16, SP CSI reporting on PUCCH Activation/Deactivation MAC CE
  if (ue_sched_ctl->UE_mac_ce_ctrl.SP_CSI_reporting_pucch.is_scheduled) {
    //filling the subheader
    mac_pdu_ptr->R = 0;
    mac_pdu_ptr->LCID = DL_SCH_LCID_SP_CSI_REP_PUCCH_ACT;
    mac_pdu_ptr++;
    //creating the instance of CE structure
    NR_PUCCH_CSI_REPORTING nr_PUCCH_CSI_reportingActDeact;
    //filling the CE structure
    nr_PUCCH_CSI_reportingActDeact.BWP_Id = (ue_sched_ctl->UE_mac_ce_ctrl.SP_CSI_reporting_pucch.bwpId) & 0x3; //extracting LSB 2 bibs
    nr_PUCCH_CSI_reportingActDeact.ServingCellId = (ue_sched_ctl->UE_mac_ce_ctrl.SP_CSI_reporting_pucch.servingCellId) & 0x1F; //extracting LSB 5 bits
    nr_PUCCH_CSI_reportingActDeact.S0 = ue_sched_ctl->UE_mac_ce_ctrl.SP_CSI_reporting_pucch.s0tos3_actDeact[0];
    nr_PUCCH_CSI_reportingActDeact.S1 = ue_sched_ctl->UE_mac_ce_ctrl.SP_CSI_reporting_pucch.s0tos3_actDeact[1];
    nr_PUCCH_CSI_reportingActDeact.S2 = ue_sched_ctl->UE_mac_ce_ctrl.SP_CSI_reporting_pucch.s0tos3_actDeact[2];
    nr_PUCCH_CSI_reportingActDeact.S3 = ue_sched_ctl->UE_mac_ce_ctrl.SP_CSI_reporting_pucch.s0tos3_actDeact[3];
    nr_PUCCH_CSI_reportingActDeact.R2 = 0;
    mac_ce_size = sizeof(NR_PUCCH_CSI_REPORTING);
    // Copying MAC CE data to the mac pdu pointer
    memcpy((void *) mac_pdu_ptr, (void *)&nr_PUCCH_CSI_reportingActDeact, mac_ce_size);
    //incrementing the PDU pointer
    mac_pdu_ptr += (unsigned char) mac_ce_size;
  }

  //TS 38.321 Sec 6.1.3.14, TCI State activation/deactivation for UE Specific PDSCH MAC CE
  if (ue_sched_ctl->UE_mac_ce_ctrl.pdsch_TCI_States_ActDeact.is_scheduled) {
    //Computing the number of octects to be allocated for Flexible array member
    //of MAC CE structure
    uint8_t num_octects = (ue_sched_ctl->UE_mac_ce_ctrl.pdsch_TCI_States_ActDeact.highestTciStateActivated) / 8 + 1; //Calculating the number of octects for allocating the memory
    //filling the subheader
    ((NR_MAC_SUBHEADER_SHORT *) mac_pdu_ptr)->R = 0;
    ((NR_MAC_SUBHEADER_SHORT *) mac_pdu_ptr)->F = 0;
    ((NR_MAC_SUBHEADER_SHORT *) mac_pdu_ptr)->LCID = DL_SCH_LCID_TCI_STATE_ACT_UE_SPEC_PDSCH;
    ((NR_MAC_SUBHEADER_SHORT *) mac_pdu_ptr)->L = sizeof(NR_TCI_PDSCH_APERIODIC_CSI) + num_octects * sizeof(uint8_t);
    last_size = 2;
    //Incrementing the PDU pointer
    mac_pdu_ptr += last_size;
    //allocating memory for CE Structure
    NR_TCI_PDSCH_APERIODIC_CSI *nr_UESpec_TCI_StateInd_PDSCH = (NR_TCI_PDSCH_APERIODIC_CSI *)malloc(sizeof(NR_TCI_PDSCH_APERIODIC_CSI) + num_octects * sizeof(uint8_t));
    //initializing to zero
    memset((void *)nr_UESpec_TCI_StateInd_PDSCH, 0, sizeof(NR_TCI_PDSCH_APERIODIC_CSI) + num_octects * sizeof(uint8_t));
    //filling the CE Structure
    nr_UESpec_TCI_StateInd_PDSCH->BWP_Id = (ue_sched_ctl->UE_mac_ce_ctrl.pdsch_TCI_States_ActDeact.bwpId) & 0x3; //extracting LSB 2 Bits
    nr_UESpec_TCI_StateInd_PDSCH->ServingCellId = (ue_sched_ctl->UE_mac_ce_ctrl.pdsch_TCI_States_ActDeact.servingCellId) & 0x1F; //extracting LSB 5 bits

    for(i = 0; i < (num_octects * 8); i++) {
      if(ue_sched_ctl->UE_mac_ce_ctrl.pdsch_TCI_States_ActDeact.tciStateActDeact[i])
        nr_UESpec_TCI_StateInd_PDSCH->T[i / 8] = nr_UESpec_TCI_StateInd_PDSCH->T[i / 8] | (1 << (i % 8));
    }

    mac_ce_size = sizeof(NR_TCI_PDSCH_APERIODIC_CSI) + num_octects * sizeof(uint8_t);
    //Copying  bytes for MAC CEs to the mac pdu pointer
    memcpy((void *) mac_pdu_ptr, (void *)nr_UESpec_TCI_StateInd_PDSCH, mac_ce_size);
    //incrementing the mac pdu pointer
    mac_pdu_ptr += (unsigned char) mac_ce_size;
    //freeing the allocated memory
    free(nr_UESpec_TCI_StateInd_PDSCH);
  }

  //TS38.321 Sec 6.1.3.13 Aperiodic CSI Trigger State Subselection MAC CE
  if (ue_sched_ctl->UE_mac_ce_ctrl.aperi_CSI_trigger.is_scheduled) {
    //Computing the number of octects to be allocated for Flexible array member
    //of MAC CE structure
    uint8_t num_octects = (ue_sched_ctl->UE_mac_ce_ctrl.aperi_CSI_trigger.highestTriggerStateSelected) / 8 + 1; //Calculating the number of octects for allocating the memory
    //filling the subheader
    ((NR_MAC_SUBHEADER_SHORT *) mac_pdu_ptr)->R = 0;
    ((NR_MAC_SUBHEADER_SHORT *) mac_pdu_ptr)->F = 0;
    ((NR_MAC_SUBHEADER_SHORT *) mac_pdu_ptr)->LCID = DL_SCH_LCID_APERIODIC_CSI_TRI_STATE_SUBSEL;
    ((NR_MAC_SUBHEADER_SHORT *) mac_pdu_ptr)->L = sizeof(NR_TCI_PDSCH_APERIODIC_CSI) + num_octects * sizeof(uint8_t);
    last_size = 2;
    //Incrementing the PDU pointer
    mac_pdu_ptr += last_size;
    //allocating memory for CE structure
    NR_TCI_PDSCH_APERIODIC_CSI *nr_Aperiodic_CSI_Trigger = (NR_TCI_PDSCH_APERIODIC_CSI *)malloc(sizeof(NR_TCI_PDSCH_APERIODIC_CSI) + num_octects * sizeof(uint8_t));
    //initializing to zero
    memset((void *)nr_Aperiodic_CSI_Trigger, 0, sizeof(NR_TCI_PDSCH_APERIODIC_CSI) + num_octects * sizeof(uint8_t));
    //filling the CE Structure
    nr_Aperiodic_CSI_Trigger->BWP_Id = (ue_sched_ctl->UE_mac_ce_ctrl.aperi_CSI_trigger.bwpId) & 0x3; //extracting LSB 2 bits
    nr_Aperiodic_CSI_Trigger->ServingCellId = (ue_sched_ctl->UE_mac_ce_ctrl.aperi_CSI_trigger.servingCellId) & 0x1F; //extracting LSB 5 bits
    nr_Aperiodic_CSI_Trigger->R = 0;

    for(i = 0; i < (num_octects * 8); i++) {
      if(ue_sched_ctl->UE_mac_ce_ctrl.aperi_CSI_trigger.triggerStateSelection[i])
        nr_Aperiodic_CSI_Trigger->T[i / 8] = nr_Aperiodic_CSI_Trigger->T[i / 8] | (1 << (i % 8));
    }

    mac_ce_size = sizeof(NR_TCI_PDSCH_APERIODIC_CSI) + num_octects * sizeof(uint8_t);
    // Copying  bytes for MAC CEs to the mac pdu pointer
    memcpy((void *) mac_pdu_ptr, (void *)nr_Aperiodic_CSI_Trigger, mac_ce_size);
    //incrementing the mac pdu pointer
    mac_pdu_ptr += (unsigned char) mac_ce_size;
    //freeing the allocated memory
    free(nr_Aperiodic_CSI_Trigger);
  }

  if (ue_sched_ctl->UE_mac_ce_ctrl.sp_zp_csi_rs.is_scheduled) {
    ((NR_MAC_SUBHEADER_FIXED *) mac_pdu_ptr)->R = 0;
    ((NR_MAC_SUBHEADER_FIXED *) mac_pdu_ptr)->LCID = DL_SCH_LCID_SP_ZP_CSI_RS_RES_SET_ACT;
    mac_pdu_ptr++;
    ((NR_MAC_CE_SP_ZP_CSI_RS_RES_SET *) mac_pdu_ptr)->A_D = ue_sched_ctl->UE_mac_ce_ctrl.sp_zp_csi_rs.act_deact;
    ((NR_MAC_CE_SP_ZP_CSI_RS_RES_SET *) mac_pdu_ptr)->CELLID = ue_sched_ctl->UE_mac_ce_ctrl.sp_zp_csi_rs.serv_cell_id & 0x1F; //5 bits
    ((NR_MAC_CE_SP_ZP_CSI_RS_RES_SET *) mac_pdu_ptr)->BWPID = ue_sched_ctl->UE_mac_ce_ctrl.sp_zp_csi_rs.bwpid & 0x3; //2 bits
    ((NR_MAC_CE_SP_ZP_CSI_RS_RES_SET *) mac_pdu_ptr)->CSIRS_RSC_ID = ue_sched_ctl->UE_mac_ce_ctrl.sp_zp_csi_rs.rsc_id & 0xF; //4 bits
    ((NR_MAC_CE_SP_ZP_CSI_RS_RES_SET *) mac_pdu_ptr)->R = 0;
    LOG_D(NR_MAC, "NR MAC CE of ZP CSIRS Serv cell ID = %d BWPID= %d Rsc set ID = %d\n", ue_sched_ctl->UE_mac_ce_ctrl.sp_zp_csi_rs.serv_cell_id, ue_sched_ctl->UE_mac_ce_ctrl.sp_zp_csi_rs.bwpid,
          ue_sched_ctl->UE_mac_ce_ctrl.sp_zp_csi_rs.rsc_id);
    mac_ce_size = sizeof(NR_MAC_CE_SP_ZP_CSI_RS_RES_SET);
    mac_pdu_ptr += (unsigned char) mac_ce_size;
  }

  if (ue_sched_ctl->UE_mac_ce_ctrl.csi_im.is_scheduled) {
    mac_pdu_ptr->R = 0;
    mac_pdu_ptr->LCID = DL_SCH_LCID_SP_CSI_RS_CSI_IM_RES_SET_ACT;
    mac_pdu_ptr++;
    CSI_RS_CSI_IM_ACT_DEACT_MAC_CE csi_rs_im_act_deact_ce;
    csi_rs_im_act_deact_ce.A_D = ue_sched_ctl->UE_mac_ce_ctrl.csi_im.act_deact;
    csi_rs_im_act_deact_ce.SCID = ue_sched_ctl->UE_mac_ce_ctrl.csi_im.serv_cellid & 0x3F;//gNB_PHY -> ssb_pdu.ssb_pdu_rel15.PhysCellId;
    csi_rs_im_act_deact_ce.BWP_ID = ue_sched_ctl->UE_mac_ce_ctrl.csi_im.bwp_id;
    csi_rs_im_act_deact_ce.R1 = 0;
    csi_rs_im_act_deact_ce.IM = ue_sched_ctl->UE_mac_ce_ctrl.csi_im.im;// IF set CSI IM Rsc id will presesent else CSI IM RSC ID is abscent
    csi_rs_im_act_deact_ce.SP_CSI_RSID = ue_sched_ctl->UE_mac_ce_ctrl.csi_im.nzp_csi_rsc_id;

    if ( csi_rs_im_act_deact_ce.IM ) { //is_scheduled if IM is 1 else this field will not present
      csi_rs_im_act_deact_ce.R2 = 0;
      csi_rs_im_act_deact_ce.SP_CSI_IMID = ue_sched_ctl->UE_mac_ce_ctrl.csi_im.csi_im_rsc_id;
      mac_ce_size = sizeof ( csi_rs_im_act_deact_ce ) - sizeof ( csi_rs_im_act_deact_ce.TCI_STATE );
    } else {
      mac_ce_size = sizeof ( csi_rs_im_act_deact_ce ) - sizeof ( csi_rs_im_act_deact_ce.TCI_STATE ) - 1;
    }

    memcpy ((void *) mac_pdu_ptr, (void *) & ( csi_rs_im_act_deact_ce), mac_ce_size);
    mac_pdu_ptr += (unsigned char) mac_ce_size;

    if (csi_rs_im_act_deact_ce.A_D ) { //Following IE is_scheduled only if A/D is 1
      mac_ce_size = sizeof ( struct TCI_S);

      for ( i = 0; i < ue_sched_ctl->UE_mac_ce_ctrl.csi_im.nb_tci_resource_set_id; i++) {
        csi_rs_im_act_deact_ce.TCI_STATE.R = 0;
        csi_rs_im_act_deact_ce.TCI_STATE.TCI_STATE_ID = ue_sched_ctl->UE_mac_ce_ctrl.csi_im.tci_state_id [i] & 0x7F;
        memcpy ((void *) mac_pdu_ptr, (void *) & (csi_rs_im_act_deact_ce.TCI_STATE), mac_ce_size);
        mac_pdu_ptr += (unsigned char) mac_ce_size;
      }
    }
  }

  // compute final offset
  offset = ((unsigned char *) mac_pdu_ptr - mac_pdu);
  //printf("Offset %d \n", ((unsigned char *) mac_pdu_ptr - mac_pdu));
  return offset;
}

static void nr_store_dlsch_buffer(nr_mac_gnb_t *mac, frame_t frame, slot_t slot)
{
  UE_iterator(mac->UE_info.connected_ue_list, UE) {
    NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
    sched_ctrl->num_total_bytes = 0;
    sched_ctrl->dl_pdus_total = 0;

    /* loop over all activated logical channels */
    // Note: DL_SCH_LCID_DCCH, DL_SCH_LCID_DCCH1, DL_SCH_LCID_DTCH
    for (int i = 0; i < seq_arr_size(&sched_ctrl->lc_config); ++i) {
      const nr_lc_config_t *c = seq_arr_at(&sched_ctrl->lc_config, i);
      const int lcid = c->lcid;
      const uint16_t rnti = UE->rnti;
      LOG_D(NR_MAC, "In %s: UE %x: LCID %d\n", __FUNCTION__, rnti, lcid);
      memset(&sched_ctrl->rlc_status[lcid], 0, sizeof(sched_ctrl->rlc_status[lcid]));
      if (c->suspended)
        continue;
      if (lcid == DL_SCH_LCID_DTCH && nr_timer_is_active(&sched_ctrl->transm_interrupt))
        continue;
      if (mac->stack_p && mac->stack_p->rlc) {
        sched_ctrl->rlc_status[lcid] = nr_mac_rlc_status_ind(UE->rlc_inst, frame, lcid);
      } else {
        sched_ctrl->rlc_status[lcid].bytes_in_buffer = 0;
      }
      if (sched_ctrl->rlc_status[lcid].bytes_in_buffer == 0)
        continue;

      sched_ctrl->dl_pdus_total += sched_ctrl->rlc_status[lcid].pdus_in_buffer;
      sched_ctrl->num_total_bytes += sched_ctrl->rlc_status[lcid].bytes_in_buffer;
      LOG_D(MAC,
            "[gNB %d][%4d.%2d] %s%d->DLSCH, RLC status for UE %d: %d bytes in buffer, total DL buffer size = %d bytes, %d total PDU bytes, %s TA command\n",
            mac->id,
            frame,
            slot,
            lcid < 4 ? "DCCH":"DTCH",
            lcid,
            UE->rnti,
            sched_ctrl->rlc_status[lcid].bytes_in_buffer,
            sched_ctrl->num_total_bytes,
            sched_ctrl->dl_pdus_total,
            sched_ctrl->ta_apply ? "send":"do not send");
    }
  }
}

void finish_nr_dl_harq(NR_UE_sched_ctrl_t *sched_ctrl, int harq_pid)
{
  NR_UE_harq_t *harq = &sched_ctrl->harq_processes[harq_pid];

  harq->ndi ^= 1;
  harq->round = 0;

  add_tail_nr_list(&sched_ctrl->available_dl_harq, harq_pid);
}

void abort_nr_dl_harq(NR_UE_info_t* UE, int8_t harq_pid)
{
  /* already mutex protected through handle_dl_harq() */
  NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;

  finish_nr_dl_harq(sched_ctrl, harq_pid);
  UE->mac_stats.dl.errors++;
}

bwp_info_t get_pdsch_bwp_start_size(nr_mac_gnb_t *nr_mac, NR_UE_info_t *UE)
{
  bwp_info_t bwp_info;
  if (!UE) {
    bwp_info.bwpStart = nr_mac->cset0_bwp_start;
    bwp_info.bwpSize = nr_mac->cset0_bwp_size;
    return bwp_info;
  }
  NR_UE_DL_BWP_t *dl_bwp = &UE->current_DL_BWP;
  NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
  // 3GPP TS 38.214 Section 5.1.2.2 Resource allocation in frequency domain
  // For a PDSCH scheduled with a DCI format 1_0 in any type of PDCCH common search space, regardless of which bandwidth part is the
  // active bandwidth part, RB numbering starts from the lowest RB of the CORESET in which the DCI was received; otherwise RB
  // numbering starts from the lowest RB in the determined downlink bandwidth part.
  //
  // 3GPP TS 38.214 Section 5.1.2.2.2 Downlink resource allocation type 1
  // In downlink resource allocation of type 1, the resource block assignment information indicates to a scheduled UE a set of
  // contiguously allocated non-interleaved or interleaved virtual resource blocks within the active bandwidth part of size   PRBs
  // except for the case when DCI format 1_0 is decoded in any common search space in which case the size of CORESET 0 shall be
  // used if CORESET 0 is configured for the cell and the size of initial DL bandwidth part shall be used if CORESET 0 is not
  // configured for the cell.
  if (dl_bwp->dci_format == NR_DL_DCI_FORMAT_1_0 && sched_ctrl->search_space->searchSpaceType
      && sched_ctrl->search_space->searchSpaceType->present == NR_SearchSpace__searchSpaceType_PR_common) {
    if (sched_ctrl->coreset->controlResourceSetId == 0) {
      bwp_info.bwpStart = nr_mac->cset0_bwp_start;
    } else {
      bwp_info.bwpStart = dl_bwp->BWPStart + sched_ctrl->sched_pdcch.rb_start;
    }
    if (nr_mac->cset0_bwp_size > 0) {
      bwp_info.bwpSize = min(dl_bwp->BWPSize - bwp_info.bwpStart, nr_mac->cset0_bwp_size);
    } else {
      bwp_info.bwpSize = min(dl_bwp->BWPSize - bwp_info.bwpStart, UE->sc_info.initial_dl_BWPSize);
    }
  } else {
    bwp_info.bwpSize = dl_bwp->BWPSize;
    bwp_info.bwpStart = dl_bwp->BWPStart;
  }
  return bwp_info;
}

static bool allocate_dl_retransmission(nr_mac_gnb_t *nr_mac,
                                       frame_t frame,
                                       slot_t slot,
                                       int *n_rb_sched,
                                       NR_UE_info_t *UE,
                                       int beam_idx,
                                       int current_harq_pid)
{

  int CC_id = UE->UE_CC_id;   /* сота UE (не вывод из луча: см. nr_initiate_ra_proc) */
  const NR_ServingCellConfigCommon_t *scc = nr_mac->common_channels[CC_id].ServingCellConfigCommon;
  NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
  NR_UE_DL_BWP_t *dl_bwp = &UE->current_DL_BWP;
  NR_UE_UL_BWP_t *ul_bwp = &UE->current_UL_BWP;
  NR_sched_pdsch_t *retInfo = &sched_ctrl->harq_processes[current_harq_pid].sched_pdsch;
  NR_sched_pdsch_t *curInfo = &sched_ctrl->sched_pdsch;

  // If the RI changed between current rtx and a previous transmission
  // we need to verify if it is not decreased
  // othwise it wouldn't be possible to transmit the same TBS
  int layers = (curInfo->nrOfLayers < retInfo->nrOfLayers) ? curInfo->nrOfLayers : retInfo->nrOfLayers;
  int pm_index = (curInfo->nrOfLayers < retInfo->nrOfLayers) ? curInfo->pm_index : retInfo->pm_index;

  const int coresetid = sched_ctrl->coreset->controlResourceSetId;
  const int tda = get_dl_tda(nr_mac, slot);
  AssertFatal(tda >= 0,"Unable to find PDSCH time domain allocation in list\n");

  /* Check first whether the old TDA can be reused
  * this helps allocate retransmission when TDA changes (e.g. new nrOfSymbols > old nrOfSymbols) */
  NR_tda_info_t temp_tda = get_dl_tda_info(dl_bwp,
                                           sched_ctrl->search_space->searchSpaceType->present,
                                           tda,
                                           scc->dmrs_TypeA_Position,
                                           1,
                                           TYPE_C_RNTI_,
                                           coresetid,
                                           false);
  if (!temp_tda.valid_tda)
    return false;

  bool reuse_old_tda = (retInfo->tda_info.startSymbolIndex == temp_tda.startSymbolIndex) && (retInfo->tda_info.nrOfSymbols <= temp_tda.nrOfSymbols);
  LOG_D(NR_MAC, "[UE %x] %s old TDA, %s number of layers\n",
        UE->rnti,
        reuse_old_tda ? "reuse" : "do not reuse",
        layers == retInfo->nrOfLayers ? "same" : "different");

  uint16_t *rballoc_mask = nr_mac->common_channels[CC_id].vrb_map[beam_idx];

  bwp_info_t bwp_info = get_pdsch_bwp_start_size(nr_mac, UE);
  int rbStart = bwp_info.bwpStart;
  int rbStop = bwp_info.bwpStart + bwp_info.bwpSize - 1;
  int rbSize = 0;

  if (reuse_old_tda && layers == retInfo->nrOfLayers) {
    /* Check that there are enough resources for retransmission */
    while (rbSize < retInfo->rbSize) {
      rbStart += rbSize; /* last iteration rbSize was not enough, skip it */
      rbSize = 0;

      const uint16_t slbitmap = SL_to_bitmap(retInfo->tda_info.startSymbolIndex, retInfo->tda_info.nrOfSymbols);
      while (rbStart < rbStop && (rballoc_mask[rbStart] & slbitmap))
        rbStart++;

      if (rbStart >= rbStop) {
        LOG_D(NR_MAC, "[UE %04x][%4d.%2d] could not allocate DL retransmission: no resources\n", UE->rnti, frame, slot);
        return false;
      }

      while (rbStart + rbSize <= rbStop && !(rballoc_mask[rbStart + rbSize] & slbitmap) && rbSize < retInfo->rbSize)
        rbSize++;
    }
  } else {
    /* the retransmission will use a different time domain allocation, check
     * that we have enough resources */
    NR_pdsch_dmrs_t temp_dmrs = get_dl_dmrs_params(scc, dl_bwp, &temp_tda, layers);

    const uint16_t slbitmap = SL_to_bitmap(temp_tda.startSymbolIndex, temp_tda.nrOfSymbols);
    while (rbStart < rbStop && (rballoc_mask[rbStart] & slbitmap))
      rbStart++;

    while (rbStart + rbSize <= rbStop && !(rballoc_mask[rbStart + rbSize] & slbitmap))
      rbSize++;

    uint32_t new_tbs;
    uint16_t new_rbSize;
    bool success = nr_find_nb_rb(retInfo->Qm,
                                 retInfo->R,
                                 1, // no transform precoding for DL
                                 layers,
                                 temp_tda.nrOfSymbols,
                                 temp_dmrs.N_PRB_DMRS * temp_dmrs.N_DMRS_SLOT,
                                 retInfo->tb_size,
                                 1, /* minimum of 1RB: need to find exact TBS, don't preclude any number */
                                 rbSize,
                                 &new_tbs,
                                 &new_rbSize);

    if (!success || new_tbs != retInfo->tb_size) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] allocation of DL retransmission failed: new TBS %d of new TDA does not match old TBS %d\n",
            UE->rnti,
            frame,
            slot,
            new_tbs,
            retInfo->tb_size);
      return false; /* the maximum TBsize we might have is smaller than what we need */
    }

    /* we can allocate it. Overwrite the time_domain_allocation, the number
     * of RBs, and the new TB size. The rest is done below */
    retInfo->tb_size = new_tbs;
    retInfo->rbSize = new_rbSize;
    retInfo->time_domain_allocation = tda;
    retInfo->nrOfLayers = layers;
    retInfo->pm_index = pm_index;
    retInfo->dmrs_parms = temp_dmrs;
    retInfo->tda_info = temp_tda;
  }

  /* Find a free CCE */
  int CCEIndex = get_cce_index(nr_mac,
                               CC_id,
                               slot,
                               UE->rnti,
                               &sched_ctrl->aggregation_level,
                               beam_idx,
                               sched_ctrl->search_space,
                               sched_ctrl->coreset,
                               &sched_ctrl->sched_pdcch,
                               false,
                               sched_ctrl->pdcch_cl_adjust);
  if (CCEIndex<0) {
    LOG_D(NR_MAC, "[UE %04x][%4d.%2d] could not find free CCE for DL DCI retransmission\n", UE->rnti, frame, slot);
    return false;
  }

  /* Find PUCCH occasion: if it fails, undo CCE allocation (undoing PUCCH
   * allocation after CCE alloc fail would be more complex) */

  int alloc = -1;
  if (!get_FeedbackDisabled(UE->sc_info.downlinkHARQ_FeedbackDisabled_r17, current_harq_pid)) {
    int r_pucch = nr_get_pucch_resource(sched_ctrl->coreset, ul_bwp->pucch_Config, CCEIndex);
    alloc = nr_acknack_scheduling(nr_mac, UE, frame, slot, UE->UE_beam_index, r_pucch, 0);
    if (alloc < 0) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] could not find PUCCH for DL DCI retransmission\n", UE->rnti, frame, slot);
      return false;
    }
  }

  sched_ctrl->cce_index = CCEIndex;
  fill_pdcch_vrb_map(nr_mac, CC_id, &sched_ctrl->sched_pdcch, CCEIndex, sched_ctrl->aggregation_level, beam_idx, UE->rnti, slot);
  /* just reuse from previous scheduling opportunity, set new start RB */
  sched_ctrl->sched_pdsch = *retInfo;
  sched_ctrl->sched_pdsch.rbStart = rbStart - bwp_info.bwpStart;
  sched_ctrl->sched_pdsch.pucch_allocation = alloc;
  sched_ctrl->sched_pdsch.bwp_info = bwp_info;
  sched_ctrl->sched_pdsch.beam_idx = beam_idx;
  /* retransmissions: directly allocate */
  *n_rb_sched -= sched_ctrl->sched_pdsch.rbSize;

  for (int rb = rbStart; rb < sched_ctrl->sched_pdsch.rbSize; rb++)
    rballoc_mask[rb] |= SL_to_bitmap(retInfo->tda_info.startSymbolIndex, retInfo->tda_info.nrOfSymbols);
  fill_resourceGridData(&nr_mac->resourceGridData, 1, CHANNEL_PDSCH, UE->rnti, rbStart, sched_ctrl->sched_pdsch.rbSize, retInfo->tda_info.startSymbolIndex, retInfo->tda_info.nrOfSymbols, slot);
  set_last_allocation_beam(&nr_mac->resourceGridData, beam_idx);

  return true;
}

static uint32_t pf_tbs[3][29]; // pre-computed, approximate TBS values for PF coefficient
typedef struct UEsched_s {
  float coef;
  NR_UE_info_t * UE;
} UEsched_t;

static int comparator(const void *p, const void *q) {
  const UEsched_t *a = (const UEsched_t *)p;
  const UEsched_t *b = (const UEsched_t *)q;
  /* пустые слоты массива (UE==NULL, coef=0) всегда в конец: если их
   * перемешать с реальными UE, цикл аллокации остановится рано */
  if (a->UE == NULL && b->UE == NULL)
    return 0;
  if (a->UE == NULL)
    return 1;
  if (b->UE == NULL)
    return -1;
  const float fa = a->coef;
  const float fb = b->coef;
  /* NaN (coef = 0/0, напр. tbs==0 при ещё не настроенной MCS) считаем
   * наименьшим, чтобы он не "размазывал" порядок и не ломал аллокацию */
  const bool na = (fa != fa);
  const bool nb = (fb != fb);
  if (na && nb)
    return 0;
  if (na)
    return 1;
  if (nb)
    return -1;
  /* убывание: первыми обслуживаем UE с наибольшим коэффициентом PF, т.е.
   * наименее обслуживаемые (минимальный dl_thr_ue). Правильный 3-way
   * компаратор: предыдущий `return a < b;` нарушал контракт qsort. */
  return (fa < fb) - (fa > fb);
}

static void pf_dl(nr_mac_gnb_t *mac,
                  frame_t frame,
                  slot_t slot,
                  NR_UE_info_t **UE_list,
                  int max_num_ue,
                  int num_beams,
                  int n_rb_sched[num_beams])
{
  NR_ServingCellConfigCommon_t *scc=mac->common_channels[0].ServingCellConfigCommon;
  // UEs that could be scheduled
  UEsched_t UE_sched[MAX_MOBILES_PER_GNB + 1] = {0};
  int remainUEs[num_beams];
  /* Число UE, реально претендующих на новую DL-передачу, по каждому лучу.
   * Полоса (bwpSize) и бюджет RB (n_rb_sched[beam], vrb_map[beam]) — свои на
   * луч/CC, поэтому делить полосу на ВСЕ UE gNB нельзя: при 10 UE на 4 CC
   * каждый получал ceil(66/10)=7 RB, и большая часть сетки простаивала. */
  int queued_per_beam[MAX_NUM_BEAM_PERIODS] = {0};
  /* Сколько UE вообще можно запланировать на луч за слот (DCI/PDU/CCE limit).
   * Нужно, чтобы при избытке очередников делить полосу на число реально
   * обслуживаемых, а не на всех сразу. */
  int sched_cap_per_beam[MAX_NUM_BEAM_PERIODS] = {0};
  for (int i = 0; i < num_beams; i++) {
    remainUEs[i] = max_num_ue;
    sched_cap_per_beam[i] = max_num_ue;
  }
  int curUE = 0;
  int CC_id = 0; /* переназначается по лучу UE в цикле (луч -> CC) */
  int slots_per_frame = mac->frame_structure.numb_slots_frame;
  /* Внутрисотовый планировщик UE (mac_config.ue_sched_policy, task A5):
   * pf — дефолт и прежнее поведение; остальные ветки включаются только
   * не-дефолтным ключом. */
  const int ue_pol = mac->mac_config ? mac->mac_config->ue_sched_policy : NR_UE_SCHED_PF;

  /* Loop UE_info->list to check retransmission */
  UE_iterator(UE_list, UE) {
    NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
    NR_UE_DL_BWP_t *current_BWP = &UE->current_DL_BWP;

    /* Решение этого слота считается заново: не оставляем rbSize от прошлой
     * выдачи. Раньше rbSize обнулялся только после успешной выдачи PDSCH
     * (nr_schedule_ue_spec) или при переполнении FAPI, поэтому UE, пропущенный
     * препроцессором (не тот CC, нет данных/HARQ/ресурсов, гейт луча/соты),
     * уходил в nr_schedule_ue_spec со старым грантом и bwp_info прошлого слота.
     * После смены BWP/набора поиска (RRC Reconfiguration) такой грант давал DL
     * DCI 66 PRB в окне RIV 48 (CORESET#0) — AssertFatal в
     * PRBalloc_to_locationandbandwidth0 и падение кампании (дефект A5). */
    sched_ctrl->sched_pdsch.rbSize = 0;

    if (sched_ctrl->ul_failure)
      continue;
    if (!nr_beam_hop_active(mac, UE->UE_beam_index, frame, slot, slots_per_frame))
      continue;
    if (!nr_cell_hop_active(mac, UE->UE_beam_index, UE->UE_cell_index, frame, slot, slots_per_frame))
      continue;

    const NR_mac_dir_stats_t *stats = &UE->mac_stats.dl;
    NR_sched_pdsch_t *sched_pdsch = &sched_ctrl->sched_pdsch;
    /* Решение этого слота считается заново: не оставляем rbSize от прошлой
     * выдачи. Раньше rbSize обнулялся только после успешной выдачи PDSCH
     * (nr_schedule_ue_spec) или при переполнении FAPI, поэтому UE, пропущенный
     * препроцессором (нет данных/HARQ/ресурсов, чужой CC), уходил в
     * nr_schedule_ue_spec со старым грантом и bwp_info прошлого слота. После
     * смены BWP/набора поиска (RRC Reconfiguration) такой грант давал DL DCI
     * 66 PRB в окне RIV 48 (CORESET#0) — AssertFatal в
     * PRBalloc_to_locationandbandwidth0 и падение кампании (дефект A5). */
    /* get the PID of a HARQ process awaiting retrnasmission, or -1 otherwise */
    sched_pdsch->dl_harq_pid = sched_ctrl->retrans_dl_harq.head;

    /* Update the PF service-rate EWMA from a scheduler-owned monotonic counter.
     * The GUI statistics collector may reset current_bytes between slots.
     * ВНИМАНИЕ: mac_stats.dl.total_bytes инкрементируется только на initial
     * TX (retx не входят) — это темп выданных новых TBS, не RLC goodput. */
    const float a = 0.01f;
    const uint64_t total_dl_bytes = UE->mac_stats.dl.total_bytes;
    const uint64_t previous_dl_bytes = sched_ctrl->last_dl_pf_bytes;
    const uint64_t served_dl_bytes = total_dl_bytes >= previous_dl_bytes
                       ? total_dl_bytes - previous_dl_bytes
                       : total_dl_bytes;
    sched_ctrl->last_dl_pf_bytes = total_dl_bytes;
    UE->dl_thr_ue = (1 - a) * UE->dl_thr_ue + a * (float)served_dl_bytes;

    int total_rem_ues = 0;
    for (int i = 0; i < num_beams; i++)
      total_rem_ues += remainUEs[i];
    if (total_rem_ues == 0)
      continue;

    /* retransmission */
    if (sched_pdsch->dl_harq_pid >= 0) {
      NR_beam_alloc_t beam = beam_allocation_procedure(&mac->beam_info, frame, slot, UE->UE_beam_index, slots_per_frame);
      bool sch_ret = beam.idx >= 0;
      /* Allocate retransmission */
      if (sch_ret)
        sch_ret = allocate_dl_retransmission(mac, frame, slot, &n_rb_sched[beam.idx], UE, beam.idx, sched_pdsch->dl_harq_pid);
      if (!sch_ret) {
        LOG_D(NR_MAC, "[UE %04x][%4d.%2d] DL retransmission could not be allocated\n", UE->rnti, frame, slot);
        reset_beam_status(&mac->beam_info, frame, slot, UE->UE_beam_index, slots_per_frame, beam.new_beam);
        continue;
      }
      /* reduce max_num_ue once we are sure UE can be allocated, i.e., has CCE */
      remainUEs[beam.idx]--;

    } else {
      /* skip this UE if there are no free HARQ processes. This can happen e.g.
       * if the UE disconnected in L2sim, in which case the gNB is not notified
       * (this can be considered a design flaw) */
      if (sched_ctrl->available_dl_harq.head < 0) {
        LOG_D(NR_MAC, "[UE %04x][%4d.%2d] UE has no free DL HARQ process, skipping\n",
              UE->rnti,
              frame,
              slot);
        continue;
      }

      /* Check DL buffer and skip this UE if no bytes and no TA necessary */
      if (sched_ctrl->num_total_bytes == 0 && frame != (sched_ctrl->ta_frame + 100) % 1024)
        continue;

      /* Calculate coeff */
      const NR_bler_options_t *bo = &mac->dl_bler;
      const int max_mcs_table = current_BWP->mcsTableIdx == 1 ? 27 : 28;
      const int max_mcs = min(sched_ctrl->dl_max_mcs, max_mcs_table);
      if (sched_ctrl->mcs_override_dl >= 0) {
        /* Прямое управление MCS внешним контроллером (пилот): обход внутренней
         * петли BLER. По умолчанию -1 => поведение не меняется. */
        sched_pdsch->mcs = min((int)sched_ctrl->mcs_override_dl, max_mcs);
        sched_ctrl->dl_bler_stats.mcs = sched_pdsch->mcs;
      } else if (!bo->adaptive_mcs) {
        sched_pdsch->mcs = min(bo->max_mcs, max_mcs);
        sched_ctrl->dl_bler_stats.mcs = sched_pdsch->mcs;
      } else {
        sched_pdsch->mcs = get_mcs_from_bler(bo, stats, &sched_ctrl->dl_bler_stats, max_mcs, frame,
                                             sched_ctrl->channel_bler_dl);
      }
      if (sched_pdsch->mcs < sched_ctrl->dl_min_mcs) {
        sched_pdsch->mcs = sched_ctrl->dl_min_mcs;
      }
      sched_ctrl->last_mcs_dl = sched_pdsch->mcs;
      sched_pdsch->nrOfLayers = get_dl_nrOfLayers(sched_ctrl, current_BWP->dci_format);
      sched_pdsch->pm_index =
          get_pm_index(mac, UE, current_BWP->dci_format, sched_pdsch->nrOfLayers, mac->radio_config.pdsch_AntennaPorts.XP);
      const uint8_t Qm = nr_get_Qm_dl(sched_pdsch->mcs, current_BWP->mcsTableIdx);
      const uint16_t R = nr_get_code_rate_dl(sched_pdsch->mcs, current_BWP->mcsTableIdx);
      uint32_t tbs = nr_compute_tbs(Qm,
                                    R,
                                    1, /* rbSize */
                                    10, /* hypothetical number of slots */
                                    0, /* N_PRB_DMRS * N_DMRS_SLOT */
                                    0 /* N_PRB_oh, 0 for initialBWP */,
                                    0 /* tb_scaling */,
                                    sched_pdsch->nrOfLayers) >> 3;
      /* Внутрисотовый планировщик UE (task A5): коэффициент, по которому
       * qsort выбирает UE внутри освещённой соты. pf — формула
       * tbs/max(thr,1)·w_starve; остальные ветки включаются только
       * mac_config.ue_sched_policy != pf.
       * НЕ «бит-в-бит» с прежним кодом: thr теперь считается по дельтам
       * монотонного счётчика (а не по current_bytes), а now_slot для
       * starvation-веса — по монотонному слоту, а не по периодическому
       * frame*slots_per_frame+slot (после оборота SFN веса различаются). */
      const uint64_t now_slot = nr_sched_now_abs_slot(
          mac->beam_info.cell_hop_abs_slot, mac->beam_info.cell_hop_clock_valid,
          frame, slot, slots_per_frame);
      const gnb_mac_config_t *cfg_dl = mac->mac_config;
      float coeff_ue;
      if (ue_pol == NR_UE_SCHED_RR) {
        /* rr: порядок задаёт круговой курсор — coef выставим после сбора
         * списка кандидатов (нужно знать их число). */
        coeff_ue = 0.0f;
      } else if (ue_pol == NR_UE_SCHED_MAXCI) {
        /* max-CI: приоритет по мгновенной скорости (tbs), без истории thr */
        coeff_ue = (float)tbs;
      } else if (ue_pol == NR_UE_SCHED_DRR) {
        /* drr: дефицитный счётчик, квант ∝ backlog (байт). D копится за
         * слоты ожидания и списывается выданным TBS в момент гранта. */
        int q = (int)(sched_ctrl->num_total_bytes / NR_DRR_QUANTUM_DIV);
        if (q < 1)
          q = 1;
        int def = sched_ctrl->drr_deficit_dl + q;
        if (def > NR_DRR_DEFICIT_MAX)
          def = NR_DRR_DEFICIT_MAX;
        sched_ctrl->drr_deficit_dl = def;
        coeff_ue = (float)def;
      } else {
        /* starvation-aware PF: множитель голода сохраняет метрику tbs/thr, но
         * не даёт одному UE (первому в списке при равенстве коэффициентов)
         * монополизировать ресурсы — гарантирует bounded scheduling latency. */
        const float starve_w = nr_pf_starvation_weight(
            now_slot,
            &sched_ctrl->last_dl_sched_slot,
            cfg_dl ? (float)cfg_dl->pf_starvation_alpha : NR_PF_STARVATION_ALPHA_DEFAULT,
            cfg_dl ? (float)cfg_dl->pf_starvation_max : NR_PF_STARVATION_MAX_DEFAULT);
        double thr_den = (double)UE->dl_thr_ue;
        if (cfg_dl && cfg_dl->joint_fairness)
          thr_den += cfg_dl->joint_fairness_kappa * (double)UE->ul_thr_ue;
        if (thr_den < 1.0)
          thr_den = 1.0;
        coeff_ue = (float) tbs / (float)thr_den * starve_w;
        /* Risk-aware PF ((23)): приоритет по ОЖИДАЕМОЙ полезной скорости,
         * а не номинальной. Абонент с неопределённым/плохим каналом реально
         * доставит меньше, поэтому его вес умножается на (1 − Ē), где Ē —
         * ожидаемый BLER из правила (channel_bler_dl). При штатном режиме
         * (канал ~ nominal) множитель близок к 1 и поведение почти не меняется. */
        sched_ctrl->risk_aware_pf = (mac->mac_config && mac->mac_config->risk_aware_pf);
        sched_ctrl->risk_aware_pf_alpha =
            (mac->mac_config && mac->mac_config->risk_aware_pf_alpha > 0.0)
                ? mac->mac_config->risk_aware_pf_alpha : 1.0;
        if (sched_ctrl->risk_aware_pf) {
          double e_bler = sched_ctrl->channel_bler_dl;
          if (e_bler < 0.0) e_bler = 0.0;
          if (e_bler > 1.0) e_bler = 1.0;
          /* α = 1 — точно прежняя ветка (бит-в-бит, без вызова pow). */
          coeff_ue *= (sched_ctrl->risk_aware_pf_alpha == 1.0)
                          ? (float)(1.0 - e_bler)
                          : (float)pow(1.0 - e_bler, sched_ctrl->risk_aware_pf_alpha);
        }
      }
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] b %d, thr_ue %f, tbs %d, coeff_ue %f\n",
            UE->rnti,
            frame,
            slot,
            b,
            UE->dl_thr_ue,
            tbs,
            coeff_ue);
      /* Create UE_sched list for UEs eligible for new transmission*/
      UE_sched[curUE].coef=coeff_ue;
      UE_sched[curUE].UE=UE;
      curUE++;
      const int qb = UE->UE_beam_index;
      if (qb >= 0 && qb < num_beams)
        queued_per_beam[qb]++;
    }
  }

  /* rr: переставить порядок по круговому курсору. Курсор хранится на mac
   * (ue_rr_cursor_dl) и сдвигается на 1 за слот: при равных прочих условиях
   * UE обслуживаются по кругу, а не «первый в списке». */
  if (ue_pol == NR_UE_SCHED_RR && curUE > 0) {
    const int n = curUE;
    const int cur = ((mac->ue_rr_cursor_dl % n) + n) % n;
    for (int i = 0; i < n; i++)
      UE_sched[i].coef = (float)(n - ((i - cur + n) % n));
    mac->ue_rr_cursor_dl = (cur + 1) % n;
  }

  qsort(UE_sched, sizeofArray(UE_sched), sizeof(UEsched_t), comparator);
  UEsched_t *iterator = UE_sched;

  const int min_rbSize = 5;

  /* Loop UE_sched to find max coeff and allocate transmission */
  while (iterator->UE != NULL) {

    NR_UE_sched_ctrl_t *sched_ctrl = &iterator->UE->UE_sched_ctrl;
    const uint16_t rnti = iterator->UE->rnti;

    NR_UE_DL_BWP_t *dl_bwp = &iterator->UE->current_DL_BWP;
    NR_UE_UL_BWP_t *ul_bwp = &iterator->UE->current_UL_BWP;

    if (sched_ctrl->available_dl_harq.head < 0) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] UE has no free DL HARQ process, skipping\n",
            iterator->UE->rnti,
            frame,
            slot);
      iterator++;
      continue;
    }

    NR_beam_alloc_t beam = beam_allocation_procedure(&mac->beam_info, frame, slot, iterator->UE->UE_beam_index, slots_per_frame);

    if (beam.idx < 0) {
      // no available beam
      iterator++;
      continue;
    }
    if (remainUEs[beam.idx] == 0 || n_rb_sched[beam.idx] < min_rbSize) {
      reset_beam_status(&mac->beam_info, frame, slot, iterator->UE->UE_beam_index, slots_per_frame, beam.new_beam);
      iterator++;
      continue;
    }

    /* каждый UE работает в своей соте (CC) со своей ресурсной сеткой */
    CC_id = iterator->UE->UE_CC_id;

    NR_sched_pdsch_t *sched_pdsch = &sched_ctrl->sched_pdsch;
    sched_pdsch->dl_harq_pid = sched_ctrl->available_dl_harq.head;

    /* MCS has been set above */
    sched_pdsch->time_domain_allocation = get_dl_tda(mac, slot);
    AssertFatal(sched_pdsch->time_domain_allocation>=0,"Unable to find PDSCH time domain allocation in list\n");

    const int coresetid = sched_ctrl->coreset->controlResourceSetId;
    sched_pdsch->tda_info = get_dl_tda_info(dl_bwp,
                                            sched_ctrl->search_space->searchSpaceType->present,
                                            sched_pdsch->time_domain_allocation,
                                            scc->dmrs_TypeA_Position,
                                            1,
                                            TYPE_C_RNTI_,
                                            coresetid,
                                            false);
    AssertFatal(sched_pdsch->tda_info.valid_tda, "Invalid TDA from get_dl_tda_info\n");

    NR_tda_info_t *tda_info = &sched_pdsch->tda_info;

    const uint16_t slbitmap = SL_to_bitmap(tda_info->startSymbolIndex, tda_info->nrOfSymbols);

    uint16_t *rballoc_mask = mac->common_channels[CC_id].vrb_map[beam.idx];
    sched_pdsch->bwp_info = get_pdsch_bwp_start_size(mac, iterator->UE);
    int rbStart = 0; // WRT BWP start
    int rbStop = sched_pdsch->bwp_info.bwpSize - 1;
    /* Частотное переиспользование: луч получает только свой поддиапазон PRB.
     * I6: при prb_order=stagger нечётный луч заполняется сверху вниз (start>stop). */
    nr_beam_freq_range(mac, iterator->UE->UE_beam_index,
                       sched_pdsch->bwp_info.bwpSize, &rbStart, &rbStop);
    const int fill_dir = (rbStart <= rbStop) ? 1 : -1;
    int bwp_start = sched_pdsch->bwp_info.bwpStart;
    // Freq-demain allocation
    while ((fill_dir > 0 ? rbStart < rbStop : rbStart > rbStop) &&
           (rballoc_mask[rbStart + bwp_start] & slbitmap))
      rbStart += fill_dir;

    uint16_t max_rbSize = 1;

    while ((fill_dir > 0 ? rbStart + max_rbSize <= rbStop
                         : rbStart - max_rbSize >= rbStop) &&
           !(rballoc_mask[rbStart + fill_dir * (int)max_rbSize + bwp_start] & slbitmap))
      max_rbSize++;

    /* Нормализация: rbStart = младший PRB гранта (для vrb_map/fillResourceGrid). */
    if (fill_dir < 0)
      rbStart = rbStart - (int)max_rbSize + 1;

    /* Fairness-ограничение новой DL-передачи одного UE: если в этом слоте
     * несколько UE стоят в очереди на данные, делим полосу МЕЖДУ НИМИ НА ЭТОМ
     * ЖЕ ЛУЧЕ/CC. Без ограничения одно UE с большим буфером и максимальным
     * приоритетом PF забирает весь PDSCH-ресурс (до 66 PRB из 66), а остальные
     * connected UE не получают ни одного PDSCH -> их RLF watchdog (декодируется
     * только PDSCH) объявляет RLF -> вечная перерегистрация «всех кроме одного».
     *
     * ВАЖНО: раньше здесь стоял глобальный queued_ues (все UE всех лучей/CC),
     * поэтому при 10 UE и 4 CC каждый получал ceil(66/10)=7 RB даже на CC, где
     * его обслуживает один луч. Это и было причиной простоя сетки.
     * Делитель = min(очередь на луче, сколько UE реально влезает в слот):
     * при избытке очередников последние всё равно не получат DCI/PDU, поэтому
     * им нет смысла резервировать долю полосы. */
    const int phys_b = iterator->UE->UE_beam_index;
    const int queued_b =
        (phys_b >= 0 && phys_b < num_beams) ? queued_per_beam[phys_b] : 0;
    const int cap_b =
        (phys_b >= 0 && phys_b < num_beams && sched_cap_per_beam[phys_b] > 0)
            ? sched_cap_per_beam[phys_b] : 1;
    const int divisor = (queued_b > 0 && queued_b < cap_b) ? queued_b : cap_b;
    int share_b = 0;
    if (divisor > 1) {
      share_b = (sched_pdsch->bwp_info.bwpSize + divisor - 1) / divisor;
      if (share_b < min_rbSize)
        share_b = min_rbSize;
      if (max_rbSize > share_b)
        max_rbSize = share_b;
    }
    LOG_D(NR_MAC,
          "[PF/DL] %4d.%2d cc%d beam%d UE %04x: queued_b=%d cap=%d share=%d "
          "rbStart=%d rbMax=%d bytes=%d\n",
          frame, slot, CC_id, beam.idx, rnti, queued_b, cap_b, share_b,
          rbStart, max_rbSize, sched_ctrl->num_total_bytes);

    if (max_rbSize < min_rbSize) {
      LOG_D(NR_MAC,
            "(%d.%d) Cannot schedule RNTI %04x, rbStart %d, rbSize %d, rbStop %d\n",
            frame,
            slot,
            rnti,
            rbStart,
            max_rbSize,
            rbStop);
      iterator++;
      continue;
    }

    int CCEIndex = get_cce_index(mac,
                                 CC_id,
                                 slot,
                                 iterator->UE->rnti,
                                 &sched_ctrl->aggregation_level,
                                 beam.idx,
                                 sched_ctrl->search_space,
                                 sched_ctrl->coreset,
                                 &sched_ctrl->sched_pdcch,
                                 false,
                                 sched_ctrl->pdcch_cl_adjust);
    if (CCEIndex < 0) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] could not find free CCE for DL DCI\n", rnti, frame, slot);
      reset_beam_status(&mac->beam_info, frame, slot, iterator->UE->UE_beam_index, slots_per_frame, beam.new_beam);
      iterator++;
      continue;
    }

    /* Find PUCCH occasion: if it fails, undo CCE allocation (undoing PUCCH
    * allocation after CCE alloc fail would be more complex) */

    int alloc = -1;
    if (!get_FeedbackDisabled(iterator->UE->sc_info.downlinkHARQ_FeedbackDisabled_r17, sched_pdsch->dl_harq_pid)) {
      int r_pucch = nr_get_pucch_resource(sched_ctrl->coreset, ul_bwp->pucch_Config, CCEIndex);
      alloc = nr_acknack_scheduling(mac, iterator->UE, frame, slot, iterator->UE->UE_beam_index, r_pucch, 0);
      if (alloc < 0) {
        LOG_D(NR_MAC, "[UE %04x][%4d.%2d] could not find PUCCH for DL DCI\n", rnti, frame, slot);
        reset_beam_status(&mac->beam_info, frame, slot, iterator->UE->UE_beam_index, slots_per_frame, beam.new_beam);
        iterator++;
        continue;
      }
    }

    sched_ctrl->cce_index = CCEIndex;
    fill_pdcch_vrb_map(mac, CC_id, &sched_ctrl->sched_pdcch, CCEIndex, sched_ctrl->aggregation_level, beam.idx, iterator->UE->rnti, slot);

    sched_pdsch->dmrs_parms = get_dl_dmrs_params(scc, dl_bwp, tda_info, sched_pdsch->nrOfLayers);
    sched_pdsch->Qm = nr_get_Qm_dl(sched_pdsch->mcs, dl_bwp->mcsTableIdx);
    sched_pdsch->R = nr_get_code_rate_dl(sched_pdsch->mcs, dl_bwp->mcsTableIdx);
    sched_pdsch->pucch_allocation = alloc;
    uint32_t TBS = 0;
    uint16_t rbSize;
    // Fix me: currently, the RLC does not give us the total number of PDUs
    // awaiting. Therefore, for the time being, we put a fixed overhead of 12
    // (for 4 PDUs) and optionally + 2 for TA. Once RLC gives the number of
    // PDUs, we replace with 3 * numPDUs
    const int oh = 3 * 4 + 2 * (frame == (sched_ctrl->ta_frame + 100) % 1024);
    //const int oh = 3 * sched_ctrl->dl_pdus_total + 2 * (frame == (sched_ctrl->ta_frame + 100) % 1024);
    nr_find_nb_rb(sched_pdsch->Qm,
                  sched_pdsch->R,
                  1, // no transform precoding for DL
                  sched_pdsch->nrOfLayers,
                  tda_info->nrOfSymbols,
                  sched_pdsch->dmrs_parms.N_PRB_DMRS * sched_pdsch->dmrs_parms.N_DMRS_SLOT,
                  sched_ctrl->num_total_bytes + oh,
                  min_rbSize,
                  max_rbSize,
                  &TBS,
                  &rbSize);
    sched_pdsch->rbSize = rbSize;
    sched_pdsch->rbStart = rbStart;
    sched_pdsch->tb_size = TBS;
    sched_pdsch->beam_idx = beam.idx;
    /* starvation-aware PF: отмечаем фактическую выдачу DL-гранта.
     * Здесь же копим метрики планировщика по каждому UE:
     *  - Scheduling Opportunity Gap: интервал между последовательными
     *    фактическими DL-грантами данного UE (простой ресурса «для этого UE»);
     *  - «потери гранта»: выданный TBS против фактически отправленных данных
     *    (разница — паддинг/недозагрузка). */
    {
      const uint64_t now_slot = nr_sched_now_abs_slot(
          mac->beam_info.cell_hop_abs_slot, mac->beam_info.cell_hop_clock_valid,
          frame, slot, slots_per_frame);
      __typeof__(mac->counters.ue_stats[0]) *uc =
          &mac->counters.ue_stats[iterator->UE->uid];
      if (sched_ctrl->last_dl_sched_slot > 0 &&
          now_slot > sched_ctrl->last_dl_sched_slot) {
        /* Микросекунды: при μ=3 слот = 125 мкс, целых миллисекунд мало. */
        const uint32_t gap_us =
            (uint32_t)((now_slot - sched_ctrl->last_dl_sched_slot) * 10000ull /
                       (uint64_t)slots_per_frame);
        uc->sched_opportunity_gap_us = gap_us;
        uc->total_sched_opportunity_gap_us += gap_us;
        uc->sched_opportunity_gap_count++;
        if (gap_us > uc->sched_opportunity_gap_max_us)
          uc->sched_opportunity_gap_max_us = gap_us;
      }
      const int data_bytes = (sched_ctrl->num_total_bytes > 0)
                                 ? (sched_ctrl->num_total_bytes < (int)TBS
                                        ? sched_ctrl->num_total_bytes : (int)TBS)
                                 : 0;
      uc->dl_granted_bytes += TBS;
      uc->dl_grant_count++;
      uc->dl_useful_bytes += (uint64_t)data_bytes;
      sched_ctrl->last_dl_sched_slot = now_slot;
      /* drr: списываем выданный TBS из дефицита (D = max(0, D − TBS)).
       * При pf/rr/maxci счётчик не трогаем. */
      if (ue_pol == NR_UE_SCHED_DRR) {
        sched_ctrl->drr_deficit_dl -= (int)TBS;
        if (sched_ctrl->drr_deficit_dl < 0)
          sched_ctrl->drr_deficit_dl = 0;
      }
    }
    /* transmissions: directly allocate */
    n_rb_sched[beam.idx] -= sched_pdsch->rbSize;

    for (int rb = 0; rb < sched_pdsch->rbSize; rb++)
      rballoc_mask[rb + sched_pdsch->rbStart + bwp_start] |= slbitmap;
    fill_resourceGridData(&mac->resourceGridData, 1, CHANNEL_PDSCH, iterator->UE->rnti, bwp_start + sched_pdsch->rbStart, sched_pdsch->rbSize, tda_info->startSymbolIndex, tda_info->nrOfSymbols, slot);
    set_last_allocation_beam(&mac->resourceGridData, beam.idx);

    remainUEs[beam.idx]--;
    iterator++;
  }

  /* ---- Второй проход: дозаполнить свободные RB луча -----------------------
   * Деление по queued_per_beam/sched_cap_per_beam уже отдаёт остаток полосы
   * последнему UE, но если у него маленькая очередь, часть RB остаётся
   * свободной, хотя у ранее запланированных UE данных ещё много. Расширяем
   * такой грант вправо, пока есть непрерывный свободный участок и backlog не
   * исчерпан. Ретрансмиссии не трогаем: их TBS должен совпадать с исходным.
   *
   * Абляция T6 (E10): SIM_PF_FILL=0 отключает второй проход. По умолчанию
   * поведение не меняется (флаг не задан → проход включён). */
  static int sim_pf_fill = -1;
  if (sim_pf_fill < 0) {
    const char *e = getenv("SIM_PF_FILL");
    sim_pf_fill = (e && e[0] == '0') ? 0 : 1;
    LOG_I(NR_MAC, "[PF-FILL] second pass %s (SIM_PF_FILL=%s)\n",
          sim_pf_fill ? "ON" : "OFF", e ? e : "unset");
  }
  for (UEsched_t *it = UE_sched; it->UE != NULL; it++) {
    if (!sim_pf_fill)
      break;
    NR_UE_info_t *UE = it->UE;
    NR_UE_sched_ctrl_t *sc = &UE->UE_sched_ctrl;
    NR_sched_pdsch_t *p = &sc->sched_pdsch;
    if (p->rbSize == 0 || p->dl_harq_pid < 0)
      continue;
    if (sc->harq_processes[p->dl_harq_pid].round > 0)
      continue; /* ретрансмиссия: размер/TBS менять нельзя */
    const int b = p->beam_idx; /* именно beam.idx, а не UE_beam_index */
    const int cc = UE->UE_CC_id;
    if (b < 0 || b >= num_beams || cc < 0 || cc >= mac->num_cc)
      continue;
    const int bwp_start = p->bwp_info.bwpStart;
    const int bwp_size = p->bwp_info.bwpSize;
    const int rb_end = p->rbStart + p->rbSize; /* WRT BWP */
    if (rb_end >= bwp_size)
      continue;
    const uint16_t slbitmap =
        SL_to_bitmap(p->tda_info.startSymbolIndex, p->tda_info.nrOfSymbols);
    uint16_t *rballoc_mask = mac->common_channels[cc].vrb_map[b];
    int free_run = 0;
    while (rb_end + free_run < bwp_size &&
           !(rballoc_mask[rb_end + free_run + bwp_start] & slbitmap))
      free_run++;
    if (free_run <= 0)
      continue;
    const int oh = 3 * 4 + 2 * (frame == (sc->ta_frame + 100) % 1024);
    const uint32_t need =
        (uint32_t)(sc->num_total_bytes > 0 ? sc->num_total_bytes : 0) + (uint32_t)oh;
    if (need <= p->tb_size)
      continue; /* выданный TBS уже покрывает очередь */
    const uint8_t Qm = nr_get_Qm_dl(p->mcs, UE->current_DL_BWP.mcsTableIdx);
    const uint16_t R = nr_get_code_rate_dl(p->mcs, UE->current_DL_BWP.mcsTableIdx);
    uint32_t tbs = 0;
    uint16_t rbSize = p->rbSize;
    nr_find_nb_rb(Qm, R, 1, p->nrOfLayers, p->tda_info.nrOfSymbols,
                  p->dmrs_parms.N_PRB_DMRS * p->dmrs_parms.N_DMRS_SLOT,
                  need, p->rbSize + 1, p->rbSize + free_run, &tbs, &rbSize);
    if (rbSize <= p->rbSize)
      continue;
    const int delta = rbSize - p->rbSize;
    for (int rb = rb_end; rb < rb_end + delta; rb++)
      rballoc_mask[rb + bwp_start] |= slbitmap;
    fill_resourceGridData(&mac->resourceGridData, 1, CHANNEL_PDSCH, UE->rnti,
                          bwp_start + rb_end, delta, p->tda_info.startSymbolIndex,
                          p->tda_info.nrOfSymbols, slot);
    set_last_allocation_beam(&mac->resourceGridData, b);
    p->rbSize = rbSize;
    p->tb_size = tbs;
    n_rb_sched[b] -= delta;
  }
}

/* ============================================================================
 * Runtime DL cell-selection policy
 * ----------------------------------------------------------------------------
 * В cell-hop режиме (beam_hopping_mode == 3) data-фазы расписания задают со-
 * ты лучей из *.sched.json (круговой обход). При mac_config.cell_hop_policy
 * != 0 сота каждого луча на data-фазе выбирается ПЛАНИРОВЩИКОМ из допустимых:
 *   - сота c закреплена за лучом b: beam_cells[c].beam == b;
 *   - у соты есть непереданные DL-байты (num_total_bytes > 0 хотя бы у одного
 *     подключённого UE этой соты).
 * Обязательные фазы bc/prach (тип 0/2) НЕ трогаем — SSB/PRACH-дедлайны сохра-
 * няются; политика влияет только на data-фазы (тип 1).
 *
 * r_c (ожидаемая мгновенная скорость СОТЫ) оценивается по MCS последнего
 * гранта её абонентов: tbs_per_slot ≈ pf_tbs[mcs_table][mcs]/10 (как в PF-
 * коэффициенте, где tbs считается на 1 RB × 10 слотов), затем усредняется по
 * числу абонентов соты. При засветке сота получает всю полосу независимо от
 * числа абонентов, поэтому сумма их скоростей завысила бы соту с двумя
 * абонентами в n_c раз; усреднение оставляет в r_c разницу качества каналов,
 * но не числа абонентов. Единицы — байт/слот на 1 RB: это НЕ абсолютная
 * скорость соты (у неё вся полоса). Для argmax общий масштаб сокращается,
 * поэтому сравнение сот корректно; абсолютные значения калибровке не подлежат.
 * r_c используется только правилами 2, 3 и 4; pfue (5) и канонический drr (6)
 * принимают решение по другим величинам.
 * R̄_c — EWMA выданного DL TBS соты на слот (не RLC goodput):
 *   R̄_c ← (1−α)·R̄_c + α·Δ(TBS_c)/Δslots, α=0.01.
 * Формулы выбора:
 *   rr    : следующая допустимая сота по кругу (курсор на луч);
 *   pf    : max r_c / max(R̄_c, ε), ε = 1e-3 scheduled байт/слот;
 *   maxci : max r_c;
 *   drr   : custom rate-weighted deficit heuristic (policy 4); это не
 *           классический DRR. Квант и оценка обслуживания равны T_фазы·r_c,
 *           поэтому кредит накапливается пропорционально скорости и медленные
 *           соты могут голодать.
 *   cdrr  : канонический DRR (policy 6) — равный квант на соту за фазу, остаток
 *           дефицита переносится; при полном буфере даёт равную долю фаз.
 * Кэш — на ФАЗУ (не на слот): пересчёт только при смене индекса фазы.
 * Диагностика решений: env SIM_HOP_POLICY_LOG=1 (LOG_I на пересчёт; по умолча-
 * нию молчит => логи/поведение при policy=0 не меняются).
 * ========================================================================== */
#define NR_HOP_MAX_CELLS 4096
#define NR_HOP_MAX_UE    64   /* pfue: PF по абонентам (индекс — uid) */
typedef struct {
  double   rbar[NR_HOP_MAX_CELLS];      /* EWMA scheduled TBS/slot по сотам */
  double   deficit[NR_HOP_MAX_CELLS];   /* drr */
  uint64_t last_bytes[NR_HOP_MAX_CELLS];/* накопленные байты соты на прошлом пересчёте */
  uint64_t acc[NR_HOP_MAX_CELLS];       /* накопитель scheduled TBS */
  /* Рабочие массивы одного пересчёта. Держим в состоянии, а не на стеке:
   * три массива по NR_HOP_MAX_CELLS — это ~69 КБ кадра (2×8 + 1 байт на
   * соту), а функция вызывается каждый слот из главного тика; на потоке с
   * малым стеком это был бы риск, да и обнулять их на стеке дороже. */
  double   backlog_c[NR_HOP_MAX_CELLS];
  double   r_c[NR_HOP_MAX_CELLS];
  uint8_t  used[NR_HOP_MAX_CELLS];
  /* pfue (policy 5): PF по абонентам. rate_u — оценка скорости UE по его MCS,
   * rbar_ue — сглаженный scheduled TBS UE, score5_c — сумма r_u/R̄_u по соте. */
  double   rate_u[NR_HOP_MAX_UE];
  double   rbar_ue[NR_HOP_MAX_UE];
  double   score5_c[NR_HOP_MAX_CELLS];
  int      nue_c[NR_HOP_MAX_CELLS];   /* число абонентов соты для нормировки pfue */
  uint64_t acc_ue[NR_HOP_MAX_UE];
  uint64_t last_bytes_ue[NR_HOP_MAX_UE];
  uint64_t last_sched_bytes_ue[NR_HOP_MAX_UE];
  uint64_t last_slot;                   /* абсолютный слот прошлого пересчёта */
  int      rr_cursor[MAX_NUM_BEAM_PERIODS];
} nr_hop_policy_state_t;
static nr_hop_policy_state_t g_hop;

/* Записать в кольцевую историю, какую соту луч b реально обслуживал в слоте
 * abs_slot: для data-фаз динамических политик — выбранную (rt-кэш), иначе —
 * соту расписания. Нужно для UL-наведения: UL-луч в слоте s повторяет
 * DL-выбор из слота s − K. */
static void nr_cell_hop_record_dl_hist(nr_mac_gnb_t *mac, uint64_t abs_slot, int p)
{
  NR_beam_info_t *bi = &mac->beam_info;
  if (!bi->cell_hop_enabled || bi->cell_hop_period_slots <= 0)
    return;
  const int idx = (int)(abs_slot % (uint64_t)bi->cell_hop_period_slots);
  if (idx < 0 || idx >= NR_HOP_HIST_MAX)
    return;
  const int policy = mac->mac_config ? mac->mac_config->cell_hop_policy : 0;
  const int ty = bi->cell_hop_phase_type[p];
  const bool use_rt = (policy != 0 && ty == 1 && bi->cell_hop_rt_phase == p);
  const int nb = bi->beams_per_period;
  for (int b = 0; b < nb && b < MAX_NUM_BEAM_PERIODS; b++) {
    bi->cell_hop_dl_hist[b][idx] = use_rt ? bi->cell_hop_rt_cell[b]
                                          : bi->cell_hop_cells[p][b];
  }
}

void nr_cell_hop_update_selection(nr_mac_gnb_t *mac, frame_t frame, slot_t slot,
                                  uint64_t absolute_slot)
{
  NR_beam_info_t *bi = &mac->beam_info;
  gnb_mac_config_t *mc = mac->mac_config;
  bi->cell_hop_abs_slot = absolute_slot;
  bi->cell_hop_clock_valid = true;
  if (mc == NULL || !bi->cell_hop_enabled || bi->cell_hop_n_phases <= 0 ||
      bi->cell_hop_period_slots <= 0)
    return;
  const int policy = mc->cell_hop_policy;
  if (policy == 0) {
    /* schedule: кэш не используется, но история нужна follow_dl */
    int s0 = (int)(absolute_slot % (uint64_t)bi->cell_hop_period_slots);
    int p0 = 0;
    for (; p0 < bi->cell_hop_n_phases; p0++) {
      if (s0 < bi->cell_hop_phase_slots[p0])
        break;
      s0 -= bi->cell_hop_phase_slots[p0];
    }
    if (p0 < bi->cell_hop_n_phases)
      nr_cell_hop_record_dl_hist(mac, absolute_slot, p0);
    return;   /* поведение прежнее */
  }

  /* Снимаем дельту монотонного TBS-счётчика: GUI statistics thread сбрасывает
   * current_bytes, поэтому этот scheduler-owned счётчик не должен от него
   * зависеть. Это allocated/served TBS, не подтверждённый RLC goodput. */
  UE_iterator(mac->UE_info.connected_ue_list, UEacc) {
    const int ca = UEacc->UE_cell_index;
    if (UEacc->uid >= NR_HOP_MAX_UE)
      continue;
    const uint64_t current = UEacc->mac_stats.dl.total_bytes;
    const uint64_t previous = g_hop.last_sched_bytes_ue[UEacc->uid];
    const uint64_t delta = current >= previous ? current - previous : current;
    g_hop.last_sched_bytes_ue[UEacc->uid] = current;
    if (ca >= 0 && ca < NR_HOP_MAX_CELLS)
      g_hop.acc[ca] += delta;
    g_hop.acc_ue[UEacc->uid] += delta;
  }

  const uint64_t abs_slot = absolute_slot;
  int s = (int)(abs_slot % (uint64_t)bi->cell_hop_period_slots);
  int p = 0;
  for (; p < bi->cell_hop_n_phases; p++) {
    if (s < bi->cell_hop_phase_slots[p])
      break;
    s -= bi->cell_hop_phase_slots[p];
  }
  if (p >= bi->cell_hop_n_phases)
    p = bi->cell_hop_n_phases - 1;
  if (p == bi->cell_hop_rt_phase) {
    nr_cell_hop_record_dl_hist(mac, abs_slot, p);
    return;   /* кэш валиден до конца фазы */
  }
  bi->cell_hop_rt_phase = p;

  /* Обязательные фазы (bc/prach) — из расписания, кэш не используется. */
  if (bi->cell_hop_phase_type[p] != 1) {
    for (int b = 0; b < MAX_NUM_BEAM_PERIODS; b++)
      bi->cell_hop_rt_cell[b] = -1;
    nr_cell_hop_record_dl_hist(mac, abs_slot, p);
    return;
  }

  const int nb = mac->beam_info.beams_per_period;
  const int n_cells = mc->num_beam_cells;

  /* --- 1) собрать допустимые соты и их backlog / r_c --------------------- */
  /* Чистим только первые n_cells: индексы >= n_cells не читаются ни здесь,
   * ни в выборе (оба цикла ограничены n_cells), поэтому обнуление всего
   * массива было лишней работой на каждой границе фазы. */
  if (n_cells > 0 && n_cells <= NR_HOP_MAX_CELLS) {
    memset(g_hop.backlog_c, 0, sizeof(double) * (size_t)n_cells);
    memset(g_hop.r_c, 0, sizeof(double) * (size_t)n_cells);
    memset(g_hop.nue_c, 0, sizeof(int) * (size_t)n_cells);
    memset(g_hop.used, 0, (size_t)n_cells);
  }
  UE_iterator(mac->UE_info.connected_ue_list, UE) {
    const int c = UE->UE_cell_index;
    if (c < 0 || c >= NR_HOP_MAX_CELLS || c >= n_cells)
      continue;
    g_hop.used[c] = 1;
    g_hop.nue_c[c] += 1;
    g_hop.backlog_c[c] += (double)UE->UE_sched_ctrl.num_total_bytes;
    /* Ожидаемая скорость соты — из свежего периодического CQI (4 бита), который
     * модель обновляет для всех UE независимо от грантов, а не из MCS последнего
     * гранта, замирающей у давно не обслуживавшихся сот. CQI -> MCS -> TBS. */
    const int cqi = (int)UE->UE_sched_ctrl.dl_cqi;
    int tbl = UE->current_DL_BWP.mcsTableIdx;
    if (tbl < 0 || tbl > 2) tbl = 0;
    const int mcs = get_mcs_from_cqi(tbl, tbl, cqi > 0 ? cqi : 1);
    const int mi = (mcs < 0 || mcs > 28) ? 0 : mcs;
    const int tbs10 = (int)pf_tbs[tbl][mi];
    g_hop.r_c[c] += (double)(tbs10 > 0 ? tbs10 : 1) / 10.0;
    if (UE->uid < NR_HOP_MAX_UE)
      g_hop.rate_u[UE->uid] = (double)(tbs10 > 0 ? tbs10 : 1) / 10.0;
  }

  /* --- 1b) нормировка r_c на число абонентов соты ------------------------ */
  /* Правила уровня соты (pf, maxci, drr с весом) сравнивают СОТЫ по их
   * скорости. При засветке сота получает всю полосу B независимо от числа
   * абонентов (они делят её между собой), поэтому сумма их скоростей
   * завышала бы быструю оценку соты с двумя абонентами ровно в n_c раз: PF
   * тогда «уравнивал» бы скорость абонента, а не соты, и Jain по абонентам
   * оказывался завышенным (0,956 вместо ~0,89). Для правил 5 (pfue) и 6
   * (канонический drr) r_c не используется в решении, нормировка им не нужна. */
  if (policy == 2 || policy == 3 || policy == 4) {
    for (int c = 0; c < n_cells && c < NR_HOP_MAX_CELLS; c++)
      if (g_hop.nue_c[c] > 1)
        g_hop.r_c[c] /= (double)g_hop.nue_c[c];
  }

  /* --- 2) EWMA R̄_c по выданному TBS с прошлого пересчёта ----------------- */
  /* Интервал считается по монотонному simulation tick, не по оборачивающемуся
   * 10-bit SFN/frame. */
  const double alpha = (mc->cell_hop_pf_alpha > 0.0) ? mc->cell_hop_pf_alpha : 0.01;
  const uint64_t dt_slots =
      (abs_slot > g_hop.last_slot) ? abs_slot - g_hop.last_slot : 0;
  if (dt_slots > 0) {
    for (int c = 0; c < n_cells && c < NR_HOP_MAX_CELLS; c++) {
      const uint64_t prev = g_hop.last_bytes[c];
      const uint64_t cur = g_hop.acc[c];
      const double dbytes = (cur >= prev) ? (double)(cur - prev) : 0.0;
      const double rate = dbytes / (double)dt_slots;   /* scheduled bytes/slot */
      g_hop.rbar[c] = (1.0 - alpha) * g_hop.rbar[c] + alpha * rate;
      g_hop.last_bytes[c] = cur;
    }
    for (int u = 0; u < NR_HOP_MAX_UE; u++) {
      const uint64_t prev_u = g_hop.last_bytes_ue[u];
      const uint64_t cur_u = g_hop.acc_ue[u];
      const double dbytes_u = (cur_u >= prev_u) ? (double)(cur_u - prev_u) : 0.0;
      const double rate_u = dbytes_u / (double)dt_slots;
      g_hop.rbar_ue[u] = (1.0 - alpha) * g_hop.rbar_ue[u] + alpha * rate_u;
      g_hop.last_bytes_ue[u] = cur_u;
    }
    g_hop.last_slot = abs_slot;
  }

  /* --- 2b) pfue: вес соты = сумма r_u / R̄_u по её абонентам --------------- */
  if (policy == 5) {
    if (n_cells > 0 && n_cells <= NR_HOP_MAX_CELLS) {
      memset(g_hop.score5_c, 0, sizeof(double) * (size_t)n_cells);
      memset(g_hop.nue_c, 0, sizeof(int) * (size_t)n_cells);
    }
    const double eps = (mc->cell_hop_pfue_eps > 0.0) ? mc->cell_hop_pfue_eps : 1.0;
    UE_iterator(mac->UE_info.connected_ue_list, UE5) {
      const int c5 = UE5->UE_cell_index;
      if (c5 < 0 || c5 >= NR_HOP_MAX_CELLS || c5 >= n_cells)
        continue;
      if (UE5->uid >= NR_HOP_MAX_UE)
        continue;
      /* Порог eps (байт/слот) — параметр сценария: при 1,0 «голодный» абонент
       * на краю (единицы байт/слот) упирается в пол и не поднимается наверх. */
      double rb = g_hop.rbar_ue[UE5->uid] > eps ? g_hop.rbar_ue[UE5->uid] : eps;
      if (mc->cell_hop_pfue_k > 0.0) {
        /* относительный порог: eps_u = k * r_u, отношение ограничено 1/k */
        const double rel = mc->cell_hop_pfue_k * g_hop.rate_u[UE5->uid];
        if (rel > rb) rb = rel;
      }
      g_hop.score5_c[c5] += g_hop.rate_u[UE5->uid] / rb;
      g_hop.nue_c[c5] += 1;
    }
    if (mc->cell_hop_pfue_norm) {
      for (int c = 0; c < n_cells && c < NR_HOP_MAX_CELLS; c++)
        if (g_hop.nue_c[c] > 0)
          g_hop.score5_c[c] /= (double)g_hop.nue_c[c];
    }
  }

  /* --- 3) выбор соты для каждого луча ----------------------------------- */
  /* квант data-фазы в байтах: длительность фазы × средняя скорость луча */
  const double phase_slots = (double)bi->cell_hop_phase_slots[p];
  const int pol_log = (getenv("SIM_HOP_POLICY_LOG") != NULL);
  for (int b = 0; b < nb && b < MAX_NUM_BEAM_PERIODS; b++) {
    int best = -1;
    double best_m = -1e300;
    for (int c = 0; c < n_cells && c < NR_HOP_MAX_CELLS; c++) {
      if ((int)mc->beam_cells[c].beam != b)
        continue;
      if (!g_hop.used[c] || g_hop.backlog_c[c] <= 0.0)
        continue;   /* нет непереданных DL-байт — соту не выбираем */
      double m;
      switch (policy) {
        case 1: /* rr: первая допустимая после курсора */
          m = (c > g_hop.rr_cursor[b]) ? (double)(n_cells - c) : (double)(-c);
          break;
        case 2: /* PF: score = rate / moving average. С жёстким floor 1.0
                 * метрика деградирует в max-CI при малом Rbar_c и быстрых
                 * изменениях качества/загрузки; поэтому оставляем только очень
                 * маленький epsilon вместо искусственного «минимума в 1 Б/слот».
                 * Это сохраняет принцип PF и не подавляет новые/недообслуженные
                 * соты в начале окна. */
          {
            const double pf_eps = 1e-3;
            const double rbar = g_hop.rbar[c];
            const double pf_exp = (mc->cell_hop_pf_exp > 0.0) ? mc->cell_hop_pf_exp : 1.0;
            m = g_hop.r_c[c] / pow(rbar > pf_eps ? rbar : pf_eps, pf_exp);
          }
          break;
        case 3: /* maxci */
          m = g_hop.r_c[c];
          break;
        case 4: { /* drr: дефицит + квант = T_фазы·r_c (weighted DRR) */
          const double quantum = phase_slots * g_hop.r_c[c];
          g_hop.deficit[c] += quantum;
          m = g_hop.deficit[c];
          break; }
        case 5: /* pfue: PF по абонентам — соту, где сумма r_u/R̄_u максимальна */
          m = g_hop.score5_c[c];
          break;
        case 6: { /* drr: КАНОНИЧЕСКИЙ Deficit Round Robin — равный квант на
                   * соту за фазу (единица — фаза), поэтому часть времени соты
                   * одинакова, а давно не обслуженная сота рано или поздно
                   * выигрывает. Вариант 4 отличается: там квант пропорционален
                   * скорости соты, и медленные соты могут голодать. */
          g_hop.deficit[c] += 1.0;
          m = g_hop.deficit[c];
          break; }
        default:
          m = 0;
          break;
      }
      if (m > best_m) { best_m = m; best = c; }
    }
    bi->cell_hop_rt_cell[b] = best;
    bi->cell_hop_rt_metric_x100[b] = (best_m > 1e6) ? 1000000000 : (int)(best_m * 100.0);
    if (policy == 1 && best >= 0)
      g_hop.rr_cursor[b] = best;
    if (policy == 4 || policy == 6) {
      if (best >= 0) {
        /* выдали квант: списываем стоимость обслуживания.
         * 4 (drr с весом): стоимость = T_фазы·r_c — кредит пропорционален
         *   скорости соты (поощряет быстрые соты);
         * 6 (канонический drr): квант = стоимость = одна фаза, поэтому сота
         *   получает равную долю фаз (то же, что rr, но через дефицит). */
        const double spent = (policy == 6) ? 1.0 : phase_slots * g_hop.r_c[best];
        g_hop.deficit[best] -= spent;
      }
      /* Нормировка «дефицита». Списание выданного ровно равно кванту, который
       * сота получила в этой же фазе, поэтому D_c выбранной соты не убывает, а
       * у остальных растёт на квант каждую фазу: D — это накопленный «недоданный
       * квант», и без нормировки он растёт линейно по времени (на 5 с: 3.6e3 →
       * 1.2e4; на 120-с кампании — ~1e7). Вычитаем ОБЩИЙ для луча минимум:
       * разности D_c − D_c' (а значит и выбор, и порядок тай-брейка) не
       * меняются, но значения остаются порядка одного кванта фазы. Сдвигаем
       * только ДОПУСТИМЫЕ соты луча (те, кому начислен квант): недопустимая
       * сота квант не получала, и её D при возврате сравнивается с уже
       * сдвинутыми — то есть возвращается «как новая очередь», без штрафа. */
      double dmin = 1e300;
      for (int c = 0; c < n_cells && c < NR_HOP_MAX_CELLS; c++) {
        if ((int)mc->beam_cells[c].beam != b)
          continue;
        /* Минимум — только по ДОПУСТИМЫМ сотам: у сот без backlog квант в этой
         * фазе не начислялся, их D=0 обнулил бы сдвиг (проверено: так и было
         * в первой версии нормировки — Dmax продолжал расти). */
        if (!g_hop.used[c] || g_hop.backlog_c[c] <= 0.0)
          continue;
        if (g_hop.deficit[c] < dmin)
          dmin = g_hop.deficit[c];
      }
      if (dmin > -1e299 && dmin < 1e299) {
        for (int c = 0; c < n_cells && c < NR_HOP_MAX_CELLS; c++) {
          if ((int)mc->beam_cells[c].beam != b)
            continue;
          if (!g_hop.used[c] || g_hop.backlog_c[c] <= 0.0)
            continue;   /* квант в этой фазе не начислялся — не сдвигаем */
          g_hop.deficit[c] -= dmin;
        }
      }
    }
    if (pol_log && best >= 0)
      LOG_I(NR_MAC,
            "[hop policy] %d.%d phase=%d beam=%d cell=%d metric=%.3f "
            "(r_c=%.1f Rbar=%.3f backlog=%.0f D=%.0f pol=%d)\n",
            frame, slot, p, b, best, best_m, g_hop.r_c[best], g_hop.rbar[best],
            g_hop.backlog_c[best], g_hop.deficit[best], policy);
  }
  bi->cell_hop_rt_updates++;
  nr_cell_hop_record_dl_hist(mac, abs_slot, p);
  if (pol_log)
    LOG_I(NR_MAC, "[hop policy] recompute at phase %d: slot %llu, dt=%llu slots, "
                  "alpha=%.3f\n", p, (unsigned long long)abs_slot,
          (unsigned long long)dt_slots, alpha);
}

static void nr_dlsch_preprocessor(nr_mac_gnb_t *mac, frame_t frame, slot_t slot)
{
  NR_UEs_t *UE_info = &mac->UE_info;

  if (UE_info->connected_ue_list[0] == NULL)
    return;

  int num_beams = mac->beam_info.beam_allocation ? mac->beam_info.beams_per_period : 1;
  int n_rb_sched[num_beams];
  for (int i = 0; i < num_beams; i++) {
    /* бюджет RB на луч = полная полоса соты (CC), в которой работает луч */
    const int cc = beam_to_cc(mac, i);
    NR_ServingCellConfigCommon_t *scc_cc = mac->common_channels[cc].ServingCellConfigCommon;
    n_rb_sched[i] = scc_cc->downlinkConfigCommon->frequencyInfoDL->scs_SpecificCarrierList.list.array[0]->carrierBandwidth;
  }

  /* Retrieve amount of data to send for this UE */
  nr_store_dlsch_buffer(mac, frame, slot);

  /* Runtime beam-time policy (task-10): выбор соты на data-фазе считается
   * РАНЬШЕ — в nr_model_tick_sched(), ДО SDM/наведения луча (см. объявление
   * nr_cell_hop_update_selection в nr_mac_gNB.h). Здесь читается только кэш
   * через nr_cell_hop_active(); второй вызов на слот удвоил бы накопитель
   * доставленных байт EWMA, поэтому его тут нет. */

  /* Число UE, которые в этом слоте реально претендуют на PDSCH: ретрансмиссии,
   * либо новая передача (есть DL-данные или пора слать TA). Ограничиваем это
   * число физической вместимостью PDCCH (CCE/CORESET при самом низком
   * настроенном aggregation level) и размером DCI-массива в FAPI PDU. */
  int cap_dci = nr_get_pdcch_dci_capacity(mac);
  int max_sched_ues = 0;
  UE_iterator(UE_info->connected_ue_list, UE) {
    NR_UE_sched_ctrl_t *sc = &UE->UE_sched_ctrl;
    if (sc->retrans_dl_harq.head >= 0 || sc->num_total_bytes > 0 ||
        frame == (sc->ta_frame + 100) % 1024)
      max_sched_ues++;
  }
  if (max_sched_ues > cap_dci)
    max_sched_ues = cap_dci;
  if (max_sched_ues > MAX_DCI_CORESET)
    max_sched_ues = MAX_DCI_CORESET;
  /* FAPI TX data request (TX_req) имеет всего NFAPI_NR_MAX_TX_REQUEST_PDUS
   * слотов pdu_list[], и nr_schedule_ue_spec() пишет по одной data-PDU на
   * каждое запланированное UE без дополнительных проверок. Если выбрать UE
   * больше, чем вмещает массив, запись уходит за его границы (элемент ~300 КБ)
   * прямо в стек -> segfault. Поэтому число UE/слот ограничиваем и по размеру
   * FAPI-массива, а не только по MAX_DCI_CORESET. */
  if (max_sched_ues > NFAPI_NR_MAX_TX_REQUEST_PDUS)
    max_sched_ues = NFAPI_NR_MAX_TX_REQUEST_PDUS;
  /* держим прежний минимум 2 UE/слот, чтобы TA/управление всегда могли пройти */
  if (max_sched_ues < 2)
    max_sched_ues = 2;
  /* Не выходим за FAPI TX_req: в этом слоте часть слотов pdu_list[] уже могли
   * занять SIB1/otherSIB/RA (число свободных слотов приходит из
   * gNB_dl_scheduler через dl_tx_pdu_slots_cc — по каждому CC). Иначе лишние UE
   * будут отсечены guard'ом в nr_schedule_ue_spec() с предупреждением.
   * Мульти-CC: у каждого CC свой TX_req, луч берёт значение своего CC; для
   * общего (по всем лучам) лимита используем минимум по задействованным CC. */
  {
    int min_free_tx = NFAPI_NR_MAX_TX_REQUEST_PDUS;
    for (int i = 0; i < num_beams; i++) {
      const int cc = beam_to_cc(mac, i);
      const int free_tx = mac->dl_tx_pdu_slots_cc[cc];
      if (free_tx < min_free_tx)
        min_free_tx = free_tx;
    }
    if (max_sched_ues > min_free_tx)
      max_sched_ues = min_free_tx;
  }
  if (max_sched_ues < 0)
    max_sched_ues = 0;

  /* proportional fair scheduling algorithm */
  pf_dl(mac, frame, slot, UE_info->connected_ue_list, max_sched_ues, num_beams, n_rb_sched);
}

nr_pp_impl_dl nr_init_dlsch_preprocessor(int CC_id) {
  /* during initialization: no mutex needed */
  /* in the PF algorithm, we have to use the TBsize to compute the coefficient.
   * This would include the number of DMRS symbols, which in turn depends on
   * the time domain allocation. In case we are in a mixed slot, we do not want
   * to recalculate all these values just, and therefore we provide a look-up
   * table which should approximately give us the TBsize */
  for (int mcsTableIdx = 0; mcsTableIdx < 3; ++mcsTableIdx) {
    for (int mcs = 0; mcs < 29; ++mcs) {
      if (mcs > 27 && mcsTableIdx == 1)
        continue;

      const uint8_t Qm = nr_get_Qm_dl(mcs, mcsTableIdx);
      const uint16_t R = nr_get_code_rate_dl(mcs, mcsTableIdx);
      pf_tbs[mcsTableIdx][mcs] = nr_compute_tbs(Qm,
                                                R,
                                                1, /* rbSize */
                                                10, /* hypothetical number of slots */
                                                0, /* N_PRB_DMRS * N_DMRS_SLOT */
                                                0 /* N_PRB_oh, 0 for initialBWP */,
                                                0 /* tb_scaling */,
                                                1 /* nrOfLayers */) >> 3;
    }
  }

  return nr_dlsch_preprocessor;
}
uint8_t nr_get_rv(int rel_round)
{
  const uint8_t nr_rv_round_map[4] = {0, 2, 3, 1};
  AssertFatal(rel_round < 4, "Invalid index %d for rv\n", rel_round);
  return nr_rv_round_map[rel_round];
}

nfapi_nr_dl_tti_pdsch_pdu_rel15_t *prepare_pdsch_pdu(nfapi_nr_dl_tti_request_pdu_t *dl_tti_pdsch_pdu,
                                                     const nr_mac_gnb_t *mac,
                                                     const NR_UE_info_t *UE,
                                                     const NR_sched_pdsch_t *sched_pdsch,
                                                     const NR_PDSCH_Config_t *pdsch_Config,
                                                     bool is_sib1,
                                                     int harq_round,
                                                     int rnti,
                                                     int beam_index,
                                                     int nl_tbslbrm,
                                                     int pdu_index)
{
  const NR_UE_DL_BWP_t *dl_bwp = UE ? &UE->current_DL_BWP : NULL;
  const NR_ServingCellConfigCommon_t *scc = mac->common_channels[0].ServingCellConfigCommon;
  nfapi_nr_dl_tti_pdsch_pdu_rel15_t *pdsch_pdu = &dl_tti_pdsch_pdu->pdsch_pdu.pdsch_pdu_rel15;
  pdsch_pdu->pduBitmap = 0;
  pdsch_pdu->rnti = rnti;
  pdsch_pdu->pduIndex = pdu_index;
  pdsch_pdu->BWPSize  = sched_pdsch->bwp_info.bwpSize;
  pdsch_pdu->BWPStart = sched_pdsch->bwp_info.bwpStart;
  pdsch_pdu->SubcarrierSpacing = dl_bwp ? dl_bwp->scs : *scc->ssbSubcarrierSpacing;
  pdsch_pdu->CyclicPrefix = dl_bwp && dl_bwp->cyclicprefix ? *dl_bwp->cyclicprefix : 0;
  // Codeword information
  pdsch_pdu->NrOfCodewords = 1;
  pdsch_pdu->targetCodeRate[0] = sched_pdsch->R;
  pdsch_pdu->qamModOrder[0] = sched_pdsch->Qm;
  pdsch_pdu->mcsIndex[0] = sched_pdsch->mcs;
  pdsch_pdu->mcsTable[0] = dl_bwp ? dl_bwp->mcsTableIdx : 0;
  // pdsch_pdu->rvIndex[0] = nr_get_rv(harq_round % 4);
  pdsch_pdu->TBSize[0] = sched_pdsch->tb_size;
  pdsch_pdu->dataScramblingId = pdsch_Config && pdsch_Config->dataScramblingIdentityPDSCH ? *pdsch_Config->dataScramblingIdentityPDSCH : *scc->physCellId;
  pdsch_pdu->nrOfLayers = sched_pdsch->nrOfLayers;
  pdsch_pdu->transmissionScheme = 0;
  pdsch_pdu->refPoint = is_sib1;
  pdsch_pdu->harq_pid = sched_pdsch->dl_harq_pid;
  // DMRS
  const NR_pdsch_dmrs_t *dmrs_parms = &sched_pdsch->dmrs_parms;
  pdsch_pdu->dlDmrsSymbPos = dmrs_parms->dl_dmrs_symb_pos;
  pdsch_pdu->dmrsConfigType = dmrs_parms->dmrsConfigType;
  pdsch_pdu->SCID = dmrs_parms->n_scid;
  pdsch_pdu->dlDmrsScramblingId = dmrs_parms->scrambling_id;
  pdsch_pdu->numDmrsCdmGrpsNoData = dmrs_parms->numDmrsCdmGrpsNoData;
  pdsch_pdu->dmrsPorts = (1 << sched_pdsch->nrOfLayers) - 1;  // FIXME with a better implementation
  // Pdsch Allocation in frequency domain
  pdsch_pdu->resourceAlloc = 1;
  pdsch_pdu->rbStart = sched_pdsch->rbStart;
  pdsch_pdu->rbSize = sched_pdsch->rbSize;
  pdsch_pdu->VRBtoPRBMapping = 0; // non-interleaved
  // Resource Allocation in time domain
  const NR_tda_info_t *tda_info = &sched_pdsch->tda_info;
  pdsch_pdu->StartSymbolIndex = tda_info->startSymbolIndex;
  pdsch_pdu->NrOfSymbols = tda_info->nrOfSymbols;
  /* Check and validate PTRS values */
  if (dmrs_parms->phaseTrackingRS) {
    bool valid_ptrs_setup = set_dl_ptrs_values(dmrs_parms->phaseTrackingRS,
                                               pdsch_pdu->rbSize,
                                               pdsch_pdu->mcsIndex[0],
                                               pdsch_pdu->mcsTable[0],
                                               &pdsch_pdu->PTRSFreqDensity,
                                               &pdsch_pdu->PTRSTimeDensity,
                                               &pdsch_pdu->PTRSPortIndex,
                                               &pdsch_pdu->nEpreRatioOfPDSCHToPTRS,
                                               &pdsch_pdu->PTRSReOffset,
                                               pdsch_pdu->NrOfSymbols);
    if (valid_ptrs_setup)
      pdsch_pdu->pduBitmap |= 0x1; // Bit 0: pdschPtrs - Indicates PTRS included (FR2)
  }
  int dl_bw_tbslbrm = UE ? UE->sc_info.dl_bw_tbslbrm : sched_pdsch->bwp_info.bwpSize;
  pdsch_pdu->maintenance_parms_v3.tbSizeLbrmBytes = nr_compute_tbslbrm(pdsch_pdu->mcsTable[0], dl_bw_tbslbrm, nl_tbslbrm);
  pdsch_pdu->maintenance_parms_v3.ldpcBaseGraph = get_BG(sched_pdsch->tb_size << 3, sched_pdsch->R);
  // Precoding and beamforming
  pdsch_pdu->precodingAndBeamforming.num_prgs = 0;
  pdsch_pdu->precodingAndBeamforming.prg_size = pdsch_pdu->rbSize;
  pdsch_pdu->precodingAndBeamforming.dig_bf_interfaces = 0;
  pdsch_pdu->precodingAndBeamforming.prgs_list[0].pm_idx = sched_pdsch->pm_index;
  pdsch_pdu->precodingAndBeamforming.prgs_list[0].dig_bf_interface_list[0].beam_idx = beam_index;
  return pdsch_pdu;
}

void nr_schedule_ue_spec(nr_mac_gnb_t *gNB_mac,
                         frame_t frame,
                         slot_t slot,
                         int CC_id,
                         nfapi_nr_dl_tti_request_t *DL_req,
                         nfapi_nr_tx_data_request_t *TX_req)
{
  /* already mutex protected: held in gNB_dlsch_ulsch_scheduler() */
  AssertFatal(pthread_mutex_trylock(&gNB_mac->sched_lock) == EBUSY,
              "this function should be called with the scheduler mutex locked\n");

  if (!is_dl_slot(slot, &gNB_mac->frame_structure))
    return;

  /* Препроцессор вызывается ОДИН раз за слот в gNB_dl_scheduler() (он раздаёт
   * RB по лучам с учётом бюджета и карт их собственных CC). Здесь только
   * "пост-обработка": выдача nFAPI PDU для UE, чей CC == CC_id. */
  NR_ServingCellConfigCommon_t *scc = gNB_mac->common_channels[CC_id].ServingCellConfigCommon;
  NR_UEs_t *UE_info = &gNB_mac->UE_info;
  nfapi_nr_dl_tti_request_body_t *dl_req = &DL_req->dl_tti_request_body;

  const NR_BWP_t *initialDL = &scc->downlinkConfigCommon->initialDownlinkBWP->genericParameters;
  gNB_mac->mac_stats.total_prb_aggregate += NRRIV2BW(initialDL->locationAndBandwidth, MAX_BWP_SIZE);

  UE_iterator(UE_info->connected_ue_list, UE) {
    NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
    NR_UE_DL_BWP_t *current_BWP = &UE->current_DL_BWP;

    /* Мульти-CC: выдаём только UE этой соты (UE_CC_id = CC принятой преамбулы). */
    if (UE->UE_CC_id != CC_id) {
      UE->mac_stats.dl.current_bytes = 0;
      UE->mac_stats.dl.current_rbs = 0;
      continue;
    }

    UE->mac_stats.dl.current_bytes = 0;
    UE->mac_stats.dl.current_rbs = 0;

    if (sched_ctrl->ul_failure)
      continue;

    NR_sched_pdsch_t *sched_pdsch = &sched_ctrl->sched_pdsch;
    /* update TA and set ta_apply every 100 frames.
     * Possible improvement: take the periodicity from input file.
     * If such UE is not scheduled now, it will be by the preprocessor later.
     * If we add the CE, ta_apply will be reset */
    if (frame == ((sched_ctrl->ta_frame + 100) % 1024) && !nr_timer_is_active(&sched_ctrl->transm_interrupt)) {
      sched_ctrl->ta_apply = true; /* the timer is reset once TA CE is scheduled */
      LOG_D(NR_MAC, "[UE %04x][%d.%d] UL timing alignment procedures: setting flag for Timing Advance command\n", UE->rnti, frame, slot);
    }

    if (sched_pdsch->rbSize <= 0)
      continue;

    /* Инвариант «грант внутри окна RIV» (тот же расчёт, что в
     * prepare_dci_dl_payload()). Если грант в окно не влезает — устаревший
     * sched_pdsch после смены BWP/набора поиска или ошибка препроцессора, —
     * DCI закодировать нельзя: раньше это был AssertFatal и падение всей
     * кампании (репро: /tmp/cfg_pf_nowatchdog.json, 66 PRB при окне 48 =
     * CORESET#0). Отменяем грант этого слота до распределения HARQ/CCE/PUCCH:
     * данные остаются в RLC, метрики не портятся, прогон продолжается. */
    if (sched_ctrl->search_space && sched_ctrl->search_space->searchSpaceType) {
      const NR_SearchSpace__searchSpaceType_PR ss_type =
          sched_ctrl->search_space->searchSpaceType->present;
      const int riv_bwp = dci_riv_bwp_dl(gNB_mac, UE, sched_pdsch->bwp_info.bwpSize, ss_type);
      if (sched_pdsch->rbStart + sched_pdsch->rbSize > riv_bwp) {
        LOG_W(NR_MAC,
              "%d.%d [DCI BWP guard] DL rnti %04x: grant rbStart %d + rbSize %d "
              "does not fit the RIV window %d (bwp_info %d, dci_fmt %d, ss_type %d) - "
              "grant cancelled\n",
              frame, slot, UE->rnti, sched_pdsch->rbStart, sched_pdsch->rbSize,
              riv_bwp, sched_pdsch->bwp_info.bwpSize,
              (int)UE->current_DL_BWP.dci_format, (int)ss_type);
        sched_pdsch->rbSize = 0;
        continue;
      }
    }

    /* Защита от переполнения FAPI TX data request: массив pdu_list[] имеет
     * ровно NFAPI_NR_MAX_TX_REQUEST_PDUS слотов, и каждый запланированный UE
     * добавляет туда одну data-PDU. Планировщик (pf_dl/препроцессор) и так
     * ограничен препроцессором, но SIB1/RA (Msg3/Msg4) могут делить тот же
     * TX_req в этом слоте, поэтому проверяем и здесь: иначе запись
     * pdu_list[Number_of_PDUs] уйдёт за массив (элемент ~300 КБ) в стек ->
     * segfault. Отменяем грант этого слота, данные останутся в RLC и будут
     * перепланированы в следующем слоте. */
    if (TX_req->Number_of_PDUs >= NFAPI_NR_MAX_TX_REQUEST_PDUS) {
      LOG_W(NR_MAC,
            "%d.%d: FAPI TX data request full (%d PDUs), cannot schedule UE %04x\n",
            frame, slot, NFAPI_NR_MAX_TX_REQUEST_PDUS, UE->rnti);
      sched_pdsch->rbSize = 0;
      continue;
    }

    const rnti_t rnti = UE->rnti;
    /* CC (сота) UE: уже проверено выше, что он совпадает с CC_id параметром */
    const uint8_t nrOfLayers = sched_pdsch->nrOfLayers;
    const uint32_t TBS = sched_pdsch->tb_size;
    int8_t current_harq_pid = sched_pdsch->dl_harq_pid;

    if (current_harq_pid < 0) {
      /* PP has not selected a specific HARQ Process, get a new one */
      current_harq_pid = sched_ctrl->available_dl_harq.head;
      AssertFatal(current_harq_pid >= 0,
                  "no free HARQ process available for UE %04x\n",
                  UE->rnti);
      remove_front_nr_list(&sched_ctrl->available_dl_harq);
      sched_pdsch->dl_harq_pid = current_harq_pid;
    } else {
      /* PP selected a specific HARQ process. Check whether it will be a new
       * transmission or a retransmission, and remove from the corresponding
       * list */
      if (sched_ctrl->harq_processes[current_harq_pid].round == 0)
        remove_nr_list(&sched_ctrl->available_dl_harq, current_harq_pid);
      else
        remove_nr_list(&sched_ctrl->retrans_dl_harq, current_harq_pid);
    }

    NR_tda_info_t *tda_info = &sched_pdsch->tda_info;
    NR_pdsch_dmrs_t *dmrs_parms = &sched_pdsch->dmrs_parms;
    NR_UE_harq_t *harq = &sched_ctrl->harq_processes[current_harq_pid];
    NR_sched_pucch_t *pucch = NULL;
    DevAssert(!harq->is_waiting);
    if (sched_pdsch->pucch_allocation < 0) {
      finish_nr_dl_harq(sched_ctrl, current_harq_pid);
    } else {
      pucch = &sched_ctrl->sched_pucch[sched_pdsch->pucch_allocation];
      add_tail_nr_list(&sched_ctrl->feedback_dl_harq, current_harq_pid);
      harq->feedback_frame = pucch->frame;
      harq->feedback_slot = pucch->ul_slot;
      harq->is_waiting = true;
    }
    UE->mac_stats.dl.rounds[harq->round]++;
    LOG_D(NR_MAC,
          "%4d.%2d [DLSCH/PDSCH/PUCCH] RNTI %04x DCI L %d start %3d RBs %3d startSymbol %2d nb_symbol %2d dmrspos %x MCS %2d nrOfLayers %d TBS %4d HARQ PID %2d round %d RV %d NDI %d dl_data_to_ULACK %d (%d.%d) PUCCH allocation %d TPC %d\n",
          frame,
          slot,
          rnti,
          sched_ctrl->aggregation_level,
          sched_pdsch->rbStart,
          sched_pdsch->rbSize,
          tda_info->startSymbolIndex,
          tda_info->nrOfSymbols,
          dmrs_parms->dl_dmrs_symb_pos,
          sched_pdsch->mcs,
          nrOfLayers,
          TBS,
          current_harq_pid,
          harq->round,
          nr_get_rv(harq->round % 4),
          harq->ndi,
          pucch ? pucch->timing_indicator : 0,
          pucch ? pucch->frame : 0,
          pucch ? pucch->ul_slot : 0,
          sched_pdsch->pucch_allocation,
          sched_ctrl->tpc1);

    const int bwp_id = current_BWP->bwp_id;
    const int coresetid = sched_ctrl->coreset->controlResourceSetId;

    /* look up the PDCCH PDU for this CC, BWP, and CORESET. If it does not exist, create it */
    nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu = gNB_mac->pdcch_pdu_idx[CC_id][coresetid];

    if (!pdcch_pdu) {
      LOG_D(NR_MAC, "creating pdcch pdu, pdcch_pdu = NULL. \n");
      nfapi_nr_dl_tti_request_pdu_t *dl_tti_pdcch_pdu = &dl_req->dl_tti_pdu_list[dl_req->nPDUs];
      memset(dl_tti_pdcch_pdu, 0, sizeof(nfapi_nr_dl_tti_request_pdu_t));
      dl_tti_pdcch_pdu->PDUType = NFAPI_NR_DL_TTI_PDCCH_PDU_TYPE;
      dl_tti_pdcch_pdu->PDUSize = (uint8_t)(2+sizeof(nfapi_nr_dl_tti_pdcch_pdu));
      dl_req->nPDUs += 1;
      pdcch_pdu = &dl_tti_pdcch_pdu->pdcch_pdu.pdcch_pdu_rel15;
      LOG_D(NR_MAC,"Trying to configure DL pdcch for UE %04x, bwp %d, cs %d\n", UE->rnti, bwp_id, coresetid);
      NR_ControlResourceSet_t *coreset = sched_ctrl->coreset;
      nr_configure_pdcch(pdcch_pdu, coreset, &sched_ctrl->sched_pdcch);
      gNB_mac->pdcch_pdu_idx[CC_id][coresetid] = pdcch_pdu;
    }

    nfapi_nr_dl_tti_request_pdu_t *dl_tti_pdsch_pdu = &dl_req->dl_tti_pdu_list[dl_req->nPDUs];
    memset(dl_tti_pdsch_pdu, 0, sizeof(nfapi_nr_dl_tti_request_pdu_t));
    dl_tti_pdsch_pdu->PDUType = NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE;
    dl_tti_pdsch_pdu->PDUSize = (uint8_t)(2 + sizeof(nfapi_nr_dl_tti_pdsch_pdu));
    dl_req->nPDUs += 1;
    /* SCF222: PDU index incremented for each PDSCH PDU sent in TX control
     * message. This is used to associate control information to data and is
     * reset every slot. */
    const int pduindex = gNB_mac->pdu_index[CC_id]++;
    // TODO: verify the case where maxMIMO_Layers is NULL, in which case
    //       in principle maxMIMO_layers should be given by the maximum number of layers
    //       for PDSCH supported by the UE for the serving cell (5.4.2.1 of 38.212)
    long maxMIMO_Layers = UE->sc_info.maxMIMO_Layers_PDSCH ? *UE->sc_info.maxMIMO_Layers_PDSCH : 1;
    const int nl_tbslbrm = min(maxMIMO_Layers, 4);
    nfapi_nr_dl_tti_pdsch_pdu_rel15_t *pdsch_pdu = prepare_pdsch_pdu(dl_tti_pdsch_pdu,
                                                                     gNB_mac,
                                                                     UE,
                                                                     sched_pdsch,
                                                                     current_BWP->pdsch_Config,
                                                                     false,
                                                                     harq->round,
                                                                     rnti,
                                                                     UE->UE_beam_index,
                                                                     nl_tbslbrm,
                                                                     pduindex);


    LOG_D(NR_MAC,"Configuring DCI/PDCCH in %d.%d at CCE %d, rnti %x\n", frame,slot,sched_ctrl->cce_index,rnti);
    /* Fill PDCCH DL DCI PDU */
    nfapi_nr_dl_dci_pdu_t *dci_pdu = prepare_dci_pdu(pdcch_pdu,
                                                     scc,
                                                     sched_ctrl->search_space,
                                                     sched_ctrl->coreset,
                                                     sched_ctrl->aggregation_level,
                                                     sched_ctrl->cce_index,
                                                     UE->UE_beam_index,
                                                     rnti);
    pdcch_pdu->numDlDci++;

    /* DCI payload */
    const int rnti_type = TYPE_C_RNTI_;
    dci_pdu_rel15_t dci_payload = prepare_dci_dl_payload(gNB_mac,
                                                         UE,
                                                         rnti_type,
                                                         sched_ctrl->search_space->searchSpaceType->present,
                                                         pdsch_pdu,
                                                         sched_pdsch,
                                                         pucch,
                                                         current_harq_pid,
                                                         0,
                                                         false);

    // Reset TPC to 0 dB to not request new gain multiple times before computing new value for SNR
    sched_ctrl->tpc1 = 1;
    NR_PDSCH_Config_t *pdsch_Config = current_BWP->pdsch_Config;
    AssertFatal(pdsch_Config == NULL
                || pdsch_Config->resourceAllocation == NR_PDSCH_Config__resourceAllocation_resourceAllocationType1,
                "Only frequency resource allocation type 1 is currently supported\n");

    LOG_D(NR_MAC,
          "%4d.%2d DCI type 1 payload: freq_alloc %d (%d,%d,%d), "
          "nrOfLayers %d, time_alloc %d, vrb to prb %d, mcs %d tb_scaling %d ndi %d rv %d tpc %d ti %d\n",
          frame,
          slot,
          dci_payload.frequency_domain_assignment.val,
          pdsch_pdu->rbStart,
          pdsch_pdu->rbSize,
          pdsch_pdu->BWPSize,
          pdsch_pdu->nrOfLayers,
          dci_payload.time_domain_assignment.val,
          dci_payload.vrb_to_prb_mapping.val,
          dci_payload.mcs,
          dci_payload.tb_scaling,
          dci_payload.ndi,
          dci_payload.rv,
          dci_payload.tpc,
          pucch ? pucch->timing_indicator : 0);

    fill_dci_pdu_rel15(&UE->sc_info,
                       current_BWP,
                       &UE->current_UL_BWP,
                       dci_pdu,
                       &dci_payload,
                       current_BWP->dci_format,
                       rnti_type,
                       bwp_id,
                       sched_ctrl->search_space,
                       sched_ctrl->coreset,
                       UE->pdsch_HARQ_ACK_Codebook,
                       gNB_mac->cset0_bwp_size);

    LOG_D(NR_MAC,
          "coreset params: FreqDomainResource %llx, start_symbol %d  n_symb %d\n",
          (unsigned long long)pdcch_pdu->FreqDomainResource,
          pdcch_pdu->StartSymbolIndex,
          pdcch_pdu->DurationSymbols);

    if (harq->round != 0) { /* retransmission */
      /* we do not have to do anything, since we do not require to get data
       * from RLC or encode MAC CEs. The TX_req structure is filled below
       * or copy data to FAPI structures */
      LOG_D(NR_MAC,
            "%d.%2d DL retransmission RNTI %04x HARQ PID %d round %d NDI %d\n",
            frame,
            slot,
            rnti,
            current_harq_pid,
            harq->round,
            harq->ndi);
      AssertFatal(harq->sched_pdsch.tb_size == TBS,
                  "UE %04x mismatch between scheduled TBS and buffered TB for HARQ PID %d\n",
                  UE->rnti,
                  current_harq_pid);
      // T(T_GNB_MAC_RETRANSMISSION_DL_PDU_WITH_DATA, T_INT(module_id), T_INT(CC_id), T_INT(rnti),
      //   T_INT(frame), T_INT(slot), T_INT(current_harq_pid), T_INT(harq->round), T_BUFFER(harq->transportBlock.buf, TBS));
      UE->mac_stats.dl.total_rbs_retx += sched_pdsch->rbSize;
      gNB_mac->mac_stats.used_prb_aggregate += sched_pdsch->rbSize;
    } else { /* initial transmission */
      LOG_D(NR_MAC, "Initial HARQ transmission in %d.%d\n", frame, slot);
      uint8_t *buf = allocate_transportBlock_buffer(&harq->transportBlock, TBS);
      /* first, write all CEs that might be there */
      int written = nr_write_ce_dlsch_pdu(gNB_mac,
                                          sched_ctrl,
                                          (unsigned char *)buf,
                                          255, // no drx
                                          NULL); // contention res id
      buf += written;
      uint8_t *bufEnd = buf + TBS - written;
      DevAssert(TBS > written);
      int dlsch_total_bytes = 0;
      /* next, get RLC data */
      start_meas(&gNB_mac->rlc_data_req);
      int sdus = 0;

      if (sched_ctrl->num_total_bytes > 0) {
        /* loop over all activated logical channels */
        for (int i = 0; i < seq_arr_size(&sched_ctrl->lc_config); ++i) {
          const nr_lc_config_t *c = seq_arr_at(&sched_ctrl->lc_config, i);
          const int lcid = c->lcid;

          if (sched_ctrl->rlc_status[lcid].bytes_in_buffer == 0)
            continue; // no data for this LC        tbs_size_t len = 0;

          int lcid_bytes=0;
          while (bufEnd-buf > sizeof(NR_MAC_SUBHEADER_LONG) + 1 ) {
            // we do not know how much data we will get from RLC, i.e., whether it
            // will be longer than 256B or not. Therefore, reserve space for long header, then
            // fetch data, then fill real length
            NR_MAC_SUBHEADER_LONG *header = (NR_MAC_SUBHEADER_LONG *) buf;
            /* limit requested number of bytes to what preprocessor specified, or
             * such that TBS is full */
            const rlc_buffer_occupancy_t ndata = min(sched_ctrl->rlc_status[lcid].bytes_in_buffer,
                                                     bufEnd-buf-sizeof(NR_MAC_SUBHEADER_LONG));
            tbs_size_t len = nr_mac_rlc_data_req(UE->rlc_inst,
                                                 lcid,
                                                 rnti,
                                                 ndata,
                                                 (char *)buf+sizeof(NR_MAC_SUBHEADER_LONG));
            LOG_D(NR_MAC,
                  "%4d.%2d RNTI %04x: %d bytes from %s %d (ndata %d, remaining size %ld)\n",
                  frame,
                  slot,
                  rnti,
                  len,
                  lcid < 4 ? "DCCH" : "DTCH",
                  lcid,
                  ndata,
                  bufEnd-buf-sizeof(NR_MAC_SUBHEADER_LONG));

            if (len == 0)
              break;

            header->R = 0;
            header->F = 1;
            header->LCID = lcid;
            header->L = htons(len);
            buf += len+sizeof(NR_MAC_SUBHEADER_LONG);
            dlsch_total_bytes += len;
            lcid_bytes += len;
            sdus += 1;
          }

          UE->mac_stats.dl.lc_bytes[lcid] += lcid_bytes;
        }
      } else { // if (get_softmodem_params()->phy_test || get_softmodem_params()->do_ra)
        /* we will need the large header, phy-test typically allocates all
         * resources and fills to the last byte below */
        LOG_D(NR_MAC, "Configuring DL_TX in %d.%d: TBS %d of random data\n", frame, slot, TBS);

        if (bufEnd-buf > sizeof(NR_MAC_SUBHEADER_LONG) ) {
          NR_MAC_SUBHEADER_LONG *header = (NR_MAC_SUBHEADER_LONG *) buf;
          // fill dlsch_buffer with random data
          header->R = 0;
          header->F = 1;
          header->LCID = DL_SCH_LCID_PADDING;
          buf += sizeof(NR_MAC_SUBHEADER_LONG);
          header->L = htons(bufEnd-buf);

          for (; ((intptr_t)buf) % 4; buf++)
            *buf = lrand48() & 0xff;
          for (; buf < bufEnd - 3; buf += 4) {
            uint32_t *buf32 = (uint32_t *)buf;
            *buf32 = lrand48();
          }
          for (; buf < bufEnd; buf++)
            *buf = lrand48() & 0xff;
          sdus +=1;
        }
      }

      stop_meas(&gNB_mac->rlc_data_req);

      // Add padding header and zero rest out if there is space left
      if (bufEnd-buf > 0) {
        NR_MAC_SUBHEADER_FIXED *padding = (NR_MAC_SUBHEADER_FIXED *) buf;
        padding->R = 0;
        padding->LCID = DL_SCH_LCID_PADDING;
        buf += 1;
        memset(buf,0,bufEnd-buf);
        buf=bufEnd;
      }

      UE->mac_stats.dl.total_bytes += TBS;
      UE->mac_stats.dl.current_bytes = TBS;
      UE->mac_stats.dl.total_rbs += sched_pdsch->rbSize;
      gNB_mac->counters.cc_dl_rbs[CC_id] += sched_pdsch->rbSize;
      UE->mac_stats.dl.num_mac_sdu += sdus;
      UE->mac_stats.dl.current_rbs = sched_pdsch->rbSize;
      UE->mac_stats.dl.total_sdu_bytes += dlsch_total_bytes;
      gNB_mac->mac_stats.used_prb_aggregate += sched_pdsch->rbSize;

      /* save retransmission information */
      harq->sched_pdsch = *sched_pdsch;
      /* save which time allocation has been used, to be used on
       * retransmissions */
      harq->sched_pdsch.time_domain_allocation = sched_pdsch->time_domain_allocation;

      // ta command is sent, values are reset
      if (sched_ctrl->ta_apply) {
        sched_ctrl->ta_apply = false;
        sched_ctrl->ta_frame = frame;
        LOG_D(NR_MAC, "%d.%2d UE %04x TA scheduled, resetting TA frame\n", frame, slot, UE->rnti);
      }

      // T(T_GNB_MAC_DL_PDU_WITH_DATA, T_INT(module_id), T_INT(CC_id), T_INT(rnti),
      //   T_INT(frame), T_INT(slot), T_INT(current_harq_pid), T_BUFFER(harq->transportBlock.buf, TBS));
    }

    const int ntx_req = TX_req->Number_of_PDUs;
    nfapi_nr_pdu_t *tx_req = &TX_req->pdu_list[ntx_req];
    tx_req->PDU_index  = pduindex;
    tx_req->num_TLV = 1;
    tx_req->TLVs[0].length = TBS;
    tx_req->PDU_length = compute_PDU_length(tx_req->num_TLV, tx_req->TLVs[0].length);
    AssertFatal(TBS <= sizeof(tx_req->TLVs[0].value.direct),
                "PDSCH TB %u > TLV buffer %zu (NFAPI_NR_MAX_TX_TLV_WORDS)\n",
                TBS, sizeof(tx_req->TLVs[0].value.direct));
    memcpy(tx_req->TLVs[0].value.direct, harq->transportBlock.buf, TBS);
    TX_req->Number_of_PDUs++;
    TX_req->SFN = frame;
    TX_req->Slot = slot;
    /* mark UE as scheduled */
    sched_pdsch->rbSize = 0;
  }
}
