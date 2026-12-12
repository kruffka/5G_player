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

/*! \file gNB_scheduler_ulsch.c
 * \brief gNB procedures for the ULSCH transport channel
 * \author Navid Nikaein and Raymond Knopp, Guido Casati
 * \date 2019
 * \email: guido.casati@iis.fraunhofer.de
 * \version 1.0
 * @ingroup _mac
 */


#include "NR_MAC_gNB/mac_proto.h"
#include "NR_MAC_gNB/ul_inflight.h"
#include "NR_MAC_gNB/cell_hop_ul_gate.h"
#include "nr_common.h"
#include "utils.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "gnb/gnb_api.h"
#include "stack/rrc_nr/rrc.h"

int cpu_meas_enabled = 0;

//#define SRS_IND_DEBUG

int get_ul_tda(nr_mac_gnb_t *nr_mac, int frame, int slot)
{
  /* we assume that this function is mutex-protected from outside */
  NR_SCHED_ENSURE_LOCKED(&nr_mac->sched_lock);

  /* there is a mixed slot only when in TDD */
  frame_structure_t *fs = &nr_mac->frame_structure;

  if (fs->frame_type == TDD) {
    // if there is uplink symbols in mixed slot
    int s = get_slot_idx_in_period(slot, fs);
    tdd_bitmap_t *tdd_slot_bitmap = fs->period_cfg.tdd_slot_bitmap;
    if ((tdd_slot_bitmap[s].num_ul_symbols > 1) && is_mixed_slot(s, fs)) {
      return 2;
    }
  }

  // Avoid slots with the SRS
  UE_iterator(nr_mac->UE_info.connected_ue_list, UE) {
    NR_sched_srs_t sched_srs = UE->UE_sched_ctrl.sched_srs;
    if(sched_srs.srs_scheduled && sched_srs.frame == frame && sched_srs.slot == slot)
      return 1;
  }

  return 0; // if FDD or not mixed slot in TDD, for now use default TDA (TODO handle CSI-RS slots)
}

bwp_info_t get_pusch_bwp_start_size(NR_UE_info_t *UE)
{
  NR_UE_UL_BWP_t *ul_bwp = &UE->current_UL_BWP;
  NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
  bwp_info_t bwp_info;
  bwp_info.bwpStart = ul_bwp->BWPStart;

  // 3GPP TS 38.214 Section 6.1.2.2.2 Uplink resource allocation type 1
  // In uplink resource allocation of type 1, the resource block assignment information indicates to a scheduled UE a set of
  // contiguously allocated non-interleaved virtual resource blocks within the active bandwidth part of size   PRBs except for the
  // case when DCI format 0_0 is decoded in any common search space in which case the size of the initial UL bandwidth part shall
  // be used.
  if (ul_bwp->dci_format == NR_UL_DCI_FORMAT_0_0 && sched_ctrl->search_space->searchSpaceType
      && sched_ctrl->search_space->searchSpaceType->present == NR_SearchSpace__searchSpaceType_PR_common) {
    bwp_info.bwpSize = min(ul_bwp->BWPSize, UE->sc_info.initial_ul_BWPSize);
  } else {
    bwp_info.bwpSize = ul_bwp->BWPSize;
  }
  return bwp_info;
}

static int compute_ph_factor(int mu, int tbs_bits, int rb, int n_layers, int n_symbols, int n_dmrs, long *deltaMCS, bool include_bw)
{
  // 38.213 7.1.1
  // if the PUSCH transmission is over more than one layer delta_tf = 0
  float delta_tf = 0;
  if(deltaMCS != NULL && n_layers == 1) {
    const int n_re = (NR_NB_SC_PER_RB * n_symbols - n_dmrs) * rb;
    const float BPRE = (float) tbs_bits/n_re;  //TODO change for PUSCH with CSI
    const float f = pow(2, BPRE * 1.25);
    const float beta = 1.0f; //TODO change for PUSCH with CSI
    delta_tf = (10 * log10((f - 1) * beta));
    LOG_D(NR_MAC,
          "PH factor delta_tf %f (n_re %d, n_rb %d, n_dmrs %d, n_symbols %d, tbs %d BPRE %f f %f)\n",
          delta_tf,
          n_re,
          rb,
          n_dmrs,
          n_symbols,
          tbs_bits,
          BPRE,
          f);
  }
  const float bw_factor = (include_bw) ? 10 * log10(rb << mu) : 0;
  return ((int)roundf(delta_tf + bw_factor));
}

/* \brief over-estimate the BSR index, given real_index.
 *
 * BSR does not account for headers, so we need to estimate. See 38.321
 * 6.1.3.1: "The size of the RLC headers and MAC subheaders are not considered
 * in the buffer size computation." */
static int overestim_bsr_index(int real_index)
{
  /* if UE reports BSR 0, it means "no data"; otherwise, overestimate to
   * account for headers */
  const int add_overestim = 1;
  return real_index > 0 ? real_index + add_overestim : real_index;
}

static int estimate_ul_buffer_short_bsr(const NR_BSR_SHORT *bsr)
{
  /* NOTE: the short BSR might be for different LCGID than 0, but we do not
   * differentiate them */
  int rep_idx = bsr->Buffer_size;
  int estim_idx = overestim_bsr_index(rep_idx);
  int max = NR_SHORT_BSR_TABLE_SIZE - 1;
  int idx = min(estim_idx, max);
  int estim_size = get_short_bsr_value(idx);
  LOG_D(NR_MAC, "short BSR LCGID %d index %d estim index %d size %d\n", bsr->LcgID, rep_idx, estim_idx, estim_size);
  return estim_size;
}

static int estimate_ul_buffer_long_bsr(const NR_BSR_LONG *bsr)
{
  LOG_D(NR_MAC,
        "LONG BSR, LCG ID(7-0) %d/%d/%d/%d/%d/%d/%d/%d\n",
        bsr->LcgID7,
        bsr->LcgID6,
        bsr->LcgID5,
        bsr->LcgID4,
        bsr->LcgID3,
        bsr->LcgID2,
        bsr->LcgID1,
        bsr->LcgID0);
  bool bsr_active[8] = {bsr->LcgID0 != 0, bsr->LcgID1 != 0, bsr->LcgID2 != 0, bsr->LcgID3 != 0, bsr->LcgID4 != 0, bsr->LcgID5 != 0, bsr->LcgID6 != 0, bsr->LcgID7 != 0};

  int estim_size = 0;
  int max = NR_LONG_BSR_TABLE_SIZE - 1;
  uint8_t *payload = ((uint8_t*) bsr) + 1;
  int m = 0;
  const int total_lcgids = 8; /* see 38.321 6.1.3.1 */
  for (int n = 0; n < total_lcgids; n++) {
    if (!bsr_active[n])
      continue;
    int rep_idx = payload[m];
    int estim_idx = overestim_bsr_index(rep_idx);
    int idx = min(estim_idx, max);
    estim_size += get_long_bsr_value(idx);

    LOG_D(NR_MAC, "LONG BSR LCGID/m %d/%d Index %d estim index %d size %d", n, m, rep_idx, estim_idx, estim_size);
    m++;
  }
  return estim_size;
}

//  For both UL-SCH except:
//   - UL-SCH: fixed-size MAC CE(known by LCID)
//   - UL-SCH: padding
//   - UL-SCH: MSG3 48-bits
//  |0|1|2|3|4|5|6|7|  bit-wise
//  |R|F|   LCID    |
//  |       L       |
//  |0|1|2|3|4|5|6|7|  bit-wise
//  |R|F|   LCID    |
//  |       L       |
//  |       L       |
//
//  For:
//   - UL-SCH: fixed-size MAC CE(known by LCID)
//   - UL-SCH: padding, for single/multiple 1-oct padding CE(s)
//   - UL-SCH: MSG3 48-bits
//  |0|1|2|3|4|5|6|7|  bit-wise
//  |R|R|   LCID    |
//
//  LCID: The Logical Channel ID field identifies the logical channel instance of the corresponding MAC SDU or the type of the corresponding MAC CE or padding as described in Tables 6.2.1-1 and 6.2.1-2 for the DL-SCH and UL-SCH respectively. There is one LCID field per MAC subheader. The LCID field size is 6 bits;
//  L: The Length field indicates the length of the corresponding MAC SDU or variable-sized MAC CE in bytes. There is one L field per MAC subheader except for subheaders corresponding to fixed-sized MAC CEs and padding. The size of the L field is indicated by the F field;
//  F: length of L is 0:8 or 1:16 bits wide
//  R: Reserved bit, set to zero.

// return: length of subPdu header
// 3GPP TS 38.321 Section 6
uint8_t decode_ul_mac_sub_pdu_header(uint8_t *pduP, uint8_t *lcid, uint16_t *length)
{
  uint16_t mac_subheader_len = 1;
  *lcid = pduP[0] & 0x3F;

  switch (*lcid) {
    case UL_SCH_LCID_CCCH_64_BITS:
      *length = 8;
      break;
    case UL_SCH_LCID_SRB1:
    case UL_SCH_LCID_SRB2:
    case UL_SCH_LCID_DTCH ...(UL_SCH_LCID_DTCH + 28):
    case UL_SCH_LCID_L_TRUNCATED_BSR:
    case UL_SCH_LCID_L_BSR:
      if (pduP[0] & 0x40) { // F = 1
        mac_subheader_len = 3;
        *length = (pduP[1] << 8) + pduP[2];
      } else { // F = 0
        mac_subheader_len = 2;
        *length = pduP[1];
      }
      break;
    case UL_SCH_LCID_CCCH_48_BITS_REDCAP:
    case UL_SCH_LCID_CCCH_48_BITS:
      *length = 6;
      break;
    case UL_SCH_LCID_SINGLE_ENTRY_PHR:
    case UL_SCH_LCID_C_RNTI:
      *length = 2;
      break;
    case UL_SCH_LCID_S_TRUNCATED_BSR:
    case UL_SCH_LCID_S_BSR:
      *length = 1;
      break;
    case UL_SCH_LCID_PADDING:
      // Nothing to do
      break;
    default:
      LOG_E(NR_MAC, "LCID %0x not handled yet!\n", *lcid);
      break;
  }

  LOG_D(NR_MAC, "Decoded LCID 0x%X, header bytes: %d, payload bytes %d\n", *lcid, mac_subheader_len, *length);

  return mac_subheader_len;
}

static rnti_t lcid_crnti_lookahead(uint8_t *pdu, uint32_t pdu_len)
{
  while (pdu_len > 0) {
    uint16_t mac_len = 0;
    uint8_t lcid = 0;
    uint16_t mac_subheader_len = decode_ul_mac_sub_pdu_header(pdu, &lcid, &mac_len);
    // Check for valid PDU
    if (mac_subheader_len + mac_len > pdu_len) {
      LOG_E(NR_MAC,
            "Invalid PDU! mac_subheader_len: %d, mac_len: %d, remaining pdu_len: %d\n",
            mac_subheader_len,
            mac_len,
            pdu_len);

      LOG_E(NR_MAC, "Residual UL MAC PDU: ");
      uint32_t print_len = pdu_len > 30 ? 30 : pdu_len; // Only printf 1st - 30nd bytes
      for (int i = 0; i < print_len; i++)
        printf("%02x ", pdu[i]);
      printf("\n");
      return 0;
    }

    if (lcid == UL_SCH_LCID_C_RNTI) {
      // Extract C-RNTI value
      rnti_t crnti = ((pdu[1] & 0xFF) << 8) | (pdu[2] & 0xFF);
      LOG_D(NR_MAC, "Received a MAC CE for C-RNTI with %04x\n", crnti);
      return crnti;
    } else if (lcid == UL_SCH_LCID_PADDING) {
      // End of MAC PDU, can ignore the remaining bytes
      return 0;
    }

    pdu += mac_len + mac_subheader_len;
    pdu_len -= mac_len + mac_subheader_len;
  }
  return 0;
}

/* Обновление BSR-оценки (определение ниже, нужно до nr_process_mac_pdu). */
static void update_bsr_estimate(NR_UE_sched_ctrl_t *sched_ctrl,
                                uint32_t new_buffer, uint64_t slot,
                                uint64_t useful_bytes);



static int nr_process_mac_pdu(const nr_mac_gnb_t *nr_macP,
                              NR_UE_info_t *UE,
                              uint8_t CC_id,
                              frame_t frameP,
                              slot_t slot,
                              uint8_t *pduP,
                              uint32_t pdu_len,
                              const int8_t harq_pid)
{
  int sdus = 0;
  NR_UE_UL_BWP_t *ul_bwp = &UE->current_UL_BWP;
  NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;

  // if (pduP[0] != UL_SCH_LCID_PADDING) {
  //   ws_trace_t tmp = {.nr = true,
  //                     .direction = DIRECTION_UPLINK,
  //                     .pdu_buffer = pduP,
  //                     .pdu_buffer_size = pdu_len,
  //                     .ueid = 0,
  //                     .rntiType = WS_C_RNTI,
  //                     .rnti = UE->rnti,
  //                     .sysFrame = frameP,
  //                     .subframe = slot,
  //                     .harq_pid = harq_pid};
  //   trace_pdu(&tmp);
  // }

#ifdef ENABLE_MAC_PAYLOAD_DEBUG
  LOG_I(NR_MAC, "In %s: dumping MAC PDU in %d.%d:\n", __func__, frameP, slot);
  log_dump(NR_MAC, pduP, pdu_len, LOG_DUMP_CHAR, "\n");
#endif

  while (pdu_len > 0) {
    uint16_t mac_len = 0;
    uint8_t lcid = 0;

    uint16_t mac_subheader_len = decode_ul_mac_sub_pdu_header(pduP, &lcid, &mac_len);
    // Check for valid PDU
    if (mac_subheader_len + mac_len > pdu_len) {
      LOG_E(NR_MAC,
            "Invalid PDU in %d.%d for RNTI %04X! mac_subheader_len: %d, mac_len: %d, remaining pdu_len: %d\n",
            frameP,
            slot,
            UE->rnti,
            mac_subheader_len,
            mac_len,
            pdu_len);

      LOG_E(NR_MAC, "Residual UL MAC PDU: ");
      int print_len = pdu_len > 30 ? 30 : pdu_len; // Only printf 1st - 30nd bytes
      for (int i = 0; i < print_len; i++)
        printf("%02x ", pduP[i]);
      printf("\n");
      return 0;
    }

    LOG_D(NR_MAC,
          "Received UL-SCH sub-PDU with LCID 0x%X in %d.%d for RNTI %04X (remaining PDU length %d)\n",
          lcid,
          frameP,
          slot,
          UE->rnti,
          pdu_len);

    unsigned char *ce_ptr;

    switch (lcid) {
      case UL_SCH_LCID_CCCH_64_BITS:
      case UL_SCH_LCID_CCCH_48_BITS_REDCAP:
      case UL_SCH_LCID_CCCH_48_BITS:
        if (lcid == UL_SCH_LCID_CCCH_64_BITS) {
          // Check if it is a valid CCCH1 message, we get all 00's messages very often
          bool valid_pdu = false;
          for (int i = 0; i < (mac_subheader_len + mac_len); i++) {
            if (pduP[i] != 0) {
              valid_pdu = true;
              break;
            }
          }
          if (!valid_pdu) {
            LOG_D(NR_MAC, "%s() Invalid CCCH1 message!, pdu_len: %d\n", __func__, pdu_len);
            return 0;
          }
        }

        LOG_I(MAC, "[RAPROC] Received SDU for CCCH length %d for UE %04x\n", mac_len, UE->rnti);

        if (lcid == UL_SCH_LCID_CCCH_48_BITS_REDCAP) {
          LOG_I(MAC, "UE with RNTI %04x is RedCap\n", UE->rnti);
          UE->is_redcap = true;
        }

        if (prepare_initial_ul_rrc_message(nr_macP, UE)) {
          // RLC TM SRB0
          if (nr_macP->stack_p && nr_macP->stack_p->rlc) {
            UE->rlc_inst->UE_info = UE;
            nr_mac_rlc_data_ind(UE->rlc_inst, 0, (char *)(pduP + mac_subheader_len), mac_len);
          } else {
            nr_rrc_gnb_proc_msg3_send_msg4(nr_macP->stack_p, UE, (char *)(pduP + mac_subheader_len), mac_len);
          }
        } else {
          LOG_E(NR_MAC, "prepare_initial_ul_rrc_message() returned false, cannot forward CCCH message\n");
        }
        break;

      case UL_SCH_LCID_SRB1:
      case UL_SCH_LCID_SRB2:
        /* CellGroup на gNB проставляется RRC-потоком при генерации RRCSetup,
         * а SRB1 PDU (RRCSetupComplete) может прийти по UL раньше, чем это
         * произошло - это нормальная гонка, а не фатальная ошибка.  Раньше
         * здесь был AssertFatal, убивавший всю симуляцию на шторме
         * re-attach.  Отбрасываем PDU: UE-сторона перешлёт его по RLC. */
        if (!UE->CellGroup) {
          LOG_W(NR_MAC, "UE %04x %d.%d: Received LCID %d but CellGroup is not configured yet, dropping %d bytes\n",
                UE->rnti, frameP, slot, lcid, mac_len);
          break;
        }

        const nr_lc_config_t *srbc = nr_mac_get_lc_config(sched_ctrl, lcid);
        if (!srbc || srbc->suspended) {
          LOG_I(NR_MAC, "RNTI %04x LCID %d: ignoring %d bytes\n", UE->rnti, lcid, mac_len);
        } else {
          nr_mac_rlc_data_ind(UE->rlc_inst, lcid, (char *)(pduP + mac_subheader_len), mac_len);

          UE->mac_stats.ul.total_sdu_bytes += mac_len;
          UE->mac_stats.ul.lc_bytes[lcid] += mac_len;
          if (sched_ctrl->min_grant_verdict_slot != 0 &&
              sched_ctrl->min_grant_target_slot ==
                  nr_sched_now_abs_slot(
                      nr_macP->beam_info.cell_hop_abs_slot,
                      nr_macP->beam_info.cell_hop_clock_valid, frameP, slot,
                      nr_macP->frame_structure.numb_slots_frame))
            sched_ctrl->min_grant_useful = true;
          sched_ctrl->ul_useful_bytes += mac_len;   /* честный счётчик полезного */
        }
        break;

      case UL_SCH_LCID_DTCH ...(UL_SCH_LCID_DTCH + 28):
        LOG_D(NR_MAC,
              "[UE %04x] %d.%d : ULSCH -> UL-%s %d (gNB %ld, %d bytes)\n",
              UE->rnti,
              frameP,
              slot,
              lcid < 4 ? "DCCH" : "DTCH",
              lcid,
              nr_macP,
              mac_len);
        const nr_lc_config_t *c = nr_mac_get_lc_config(sched_ctrl, lcid);
        if (!c || c->suspended) {
          LOG_I(NR_MAC, "RNTI %04x LCID %d: ignoring %d bytes\n", UE->rnti, lcid, mac_len);
        } else {
          UE->mac_stats.ul.lc_bytes[lcid] += mac_len;
          if (sched_ctrl->min_grant_verdict_slot != 0 &&
              sched_ctrl->min_grant_target_slot ==
                  nr_sched_now_abs_slot(
                      nr_macP->beam_info.cell_hop_abs_slot,
                      nr_macP->beam_info.cell_hop_clock_valid, frameP, slot,
                      nr_macP->frame_structure.numb_slots_frame))
            sched_ctrl->min_grant_useful = true;
          sched_ctrl->ul_useful_bytes += mac_len;   /* честный счётчик полезного */

          nr_mac_rlc_data_ind(UE->rlc_inst, lcid, (char *)(pduP + mac_subheader_len), mac_len);

          sdus += 1;
          /* Updated estimated buffer when receiving data */
          if (sched_ctrl->estimated_ul_buffer >= mac_len)
            sched_ctrl->estimated_ul_buffer -= mac_len;
          else
            sched_ctrl->estimated_ul_buffer = 0;
        }
        break;

      case UL_SCH_LCID_RECOMMENDED_BITRATE_QUERY:
        // 38.321 Ch6.1.3.20
        break;

      case UL_SCH_LCID_MULTI_ENTRY_PHR_4_OCT:
        LOG_E(NR_MAC, "Multi entry PHR not supported\n");
        break;

      case UL_SCH_LCID_CONFIGURED_GRANT_CONFIRMATION:
        // 38.321 Ch6.1.3.7
        break;

      case UL_SCH_LCID_MULTI_ENTRY_PHR_1_OCT:
        LOG_E(NR_MAC, "Multi entry PHR not supported\n");
        break;

      case UL_SCH_LCID_SINGLE_ENTRY_PHR:
        if (harq_pid < 0) {
          LOG_E(NR_MAC, "Invalid HARQ PID %d\n", harq_pid);
          return 0;
        }
        NR_sched_pusch_t *sched_pusch = &sched_ctrl->ul_harq_processes[harq_pid].sched_pusch;

        /* Extract SINGLE ENTRY PHR elements for PHR calculation */
        ce_ptr = &pduP[mac_subheader_len];
        NR_SINGLE_ENTRY_PHR_MAC_CE *phr = (NR_SINGLE_ENTRY_PHR_MAC_CE *)ce_ptr;
        /* Save the phr info */
        int PH;
        const int PCMAX = phr->PCMAX;
        /* 38.133 Table10.1.17.1-1 */
        if (phr->PH < 55) {
          PH = phr->PH - 32;
        } else if (phr->PH < 63) {
          PH = 24 + (phr->PH - 55) * 2;
        } else {
          PH = 38;
        }
        // in sched_ctrl we set normalized PH wrt MCS and PRBs
        long *deltaMCS = ul_bwp->pusch_Config ? ul_bwp->pusch_Config->pusch_PowerControl->deltaMCS : NULL;
        sched_ctrl->ph = PH
                         + compute_ph_factor(ul_bwp->scs,
                                             sched_pusch->tb_size << 3,
                                             sched_pusch->rbSize,
                                             sched_pusch->nrOfLayers,
                                             sched_pusch->tda_info.nrOfSymbols, // n_symbols
                                             sched_pusch->dmrs_info.num_dmrs_symb * sched_pusch->dmrs_info.N_PRB_DMRS, // n_dmrs
                                             deltaMCS,
                                             true);
        sched_ctrl->ph0 = PH;
        /* 38.133 Table10.1.18.1-1 */
        sched_ctrl->pcmax = PCMAX - 29;
        LOG_D(NR_MAC,
              "SINGLE ENTRY PHR %d.%d R1 %d PH %d (%d dB) R2 %d PCMAX %d (%d dBm)\n",
              frameP,
              slot,
              phr->R1,
              PH,
              sched_ctrl->ph,
              phr->R2,
              PCMAX,
              sched_ctrl->pcmax);
        break;

      case UL_SCH_LCID_C_RNTI:
        if (UE->ra && UE->ra->ra_state == nrRA_gNB_IDLE) {
          // Extract C-RNTI value
          rnti_t crnti = ((pduP[1] & 0xFF) << 8) | (pduP[2] & 0xFF);
          AssertFatal(false,
                      "Received MAC CE for C-RNTI %04x without RA running, procedure exists? Or is it a bug while decoding the "
                      "MAC PDU?\n",
                      crnti);
        }
        break;

      case UL_SCH_LCID_S_TRUNCATED_BSR:
      case UL_SCH_LCID_S_BSR:
        /* Extract short BSR value */
        ce_ptr = &pduP[mac_subheader_len];
        {
          const uint32_t new_buf = estimate_ul_buffer_short_bsr((NR_BSR_SHORT *)ce_ptr);
          sched_ctrl->estimated_ul_buffer = new_buf;
          update_bsr_estimate(sched_ctrl, new_buf,
                              nr_sched_now_abs_slot(
                                  nr_macP->beam_info.cell_hop_abs_slot,
                                  nr_macP->beam_info.cell_hop_clock_valid,
                                  frameP, slot,
                                  nr_macP->frame_structure.numb_slots_frame),
                              sched_ctrl->ul_useful_bytes);
        }
        LOG_D(NR_MAC, "SHORT BSR at %4d.%2d, est buf %d\n", frameP, slot, sched_ctrl->estimated_ul_buffer);
        break;

      case UL_SCH_LCID_L_TRUNCATED_BSR:
      case UL_SCH_LCID_L_BSR:
        /* Extract long BSR value */
        ce_ptr = &pduP[mac_subheader_len];
        {
          const uint32_t new_buf = estimate_ul_buffer_long_bsr((NR_BSR_LONG *)ce_ptr);
          sched_ctrl->estimated_ul_buffer = new_buf;
          update_bsr_estimate(sched_ctrl, new_buf,
                              nr_sched_now_abs_slot(
                                  nr_macP->beam_info.cell_hop_abs_slot,
                                  nr_macP->beam_info.cell_hop_clock_valid,
                                  frameP, slot,
                                  nr_macP->frame_structure.numb_slots_frame),
                              sched_ctrl->ul_useful_bytes);
        }
        LOG_D(NR_MAC, "LONG BSR at %4d.%2d, estim buf %d\n", frameP, slot, sched_ctrl->estimated_ul_buffer);
        break;

      case UL_SCH_LCID_PADDING:
        // End of MAC PDU, can ignore the rest.
        return 0;

      default:
        LOG_E(NR_MAC, "RNTI %0x [%d.%d], received unknown MAC header (LCID = 0x%02x)\n", UE->rnti, frameP, slot, lcid);
        return -1;
        break;
    }

#ifdef ENABLE_MAC_PAYLOAD_DEBUG
    if (lcid < 45 || lcid == 52 || lcid == 63) {
      LOG_I(NR_MAC, "In %s: dumping UL MAC SDU sub-header with length %d (LCID = 0x%02x):\n", __func__, mac_subheader_len, lcid);
      log_dump(NR_MAC, pduP, mac_subheader_len, LOG_DUMP_CHAR, "\n");
      LOG_I(NR_MAC, "In %s: dumping UL MAC SDU with length %d (LCID = 0x%02x):\n", __func__, mac_len, lcid);
      log_dump(NR_MAC, pduP + mac_subheader_len, mac_len, LOG_DUMP_CHAR, "\n");
    } else {
      LOG_I(NR_MAC, "In %s: dumping UL MAC CE with length %d (LCID = 0x%02x):\n", __func__, mac_len, lcid);
      log_dump(NR_MAC, pduP + mac_subheader_len + mac_len, mac_len, LOG_DUMP_CHAR, "\n");
    }
#endif

    pduP += (mac_subheader_len + mac_len);
    pdu_len -= (mac_subheader_len + mac_len);
  }

  UE->mac_stats.ul.num_mac_sdu += sdus;

  return 0;
}

/* UL HARQ перестаёт ограничивать частоту грантов, когда процесс освобождается
 * сразу на выдаче (как при disable_harq). Штатно процесс занят до прихода
 * PUSCH-фидбека, поэтому при большом RTT число одновременных грантов
 * ограничено nrofHARQ и UL держится на ~nrofHARQ/RTT слотов (~20% для 32
 * процессов), даже если данных (BSR/full-buffer) хватает на каждый слот.
 * Включается штатным radio_config.disable_harq либо опцией ul_full_buffer
 * (режим "загрузить UL как DL full buffer"). */
static inline bool ul_harq_disabled(const nr_mac_gnb_t *nr_mac)
{
  return nr_mac->radio_config.disable_harq ||
         (nr_mac->mac_config && nr_mac->mac_config->ul_full_buffer);
}

static void finish_nr_ul_harq(NR_UE_sched_ctrl_t *sched_ctrl, int harq_pid)
{
  NR_UE_ul_harq_t *harq = &sched_ctrl->ul_harq_processes[harq_pid];

  harq->ndi ^= 1;
  harq->round = 0;

  add_tail_nr_list(&sched_ctrl->available_ul_harq, harq_pid);
}

/* Вернуть в бюджет «выдано, но ещё не принято» (sched_ul_bytes) объём
 * неудачной UL-передачи. Окно BSR в ul_effective_backlog() считается как
 * estimated_ul_buffer − sched_ul_bytes, поэтому невозвращённый остаток
 * монотонно съедает окно: после нескольких процентов ошибок B схлопывается
 * в 0, и UL деградирует, хотя каждая отдельная ошибка единичная.
 * Контракт счётчика — stack/mac_nr/NR_MAC_gNB/ul_inflight.h. */
static void release_ul_inflight(NR_UE_sched_ctrl_t *sched_ctrl, uint32_t bytes)
{
  sched_ctrl->sched_ul_bytes = nr_ul_inflight_release(sched_ctrl->sched_ul_bytes, bytes);
}

static void abort_nr_ul_harq(NR_UE_info_t *UE, int8_t harq_pid)
{
  NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
  NR_UE_ul_harq_t *harq = &sched_ctrl->ul_harq_processes[harq_pid];

  finish_nr_ul_harq(sched_ctrl, harq_pid);
  UE->mac_stats.ul.errors++;

  /* the transmission failed: the UE won't send the data we expected initially,
   * so retrieve to correctly schedule after next BSR */
  release_ul_inflight(sched_ctrl, harq->sched_pusch.tb_size);
}

static void handle_nr_ul_harq(nr_mac_gnb_t *nr_mac,
                              NR_UE_info_t *UE,
                              frame_t frame,
                              slot_t slot,
                              rnti_t rnti,
                              int crc_harq_id,
                              bool crc_status,
                              uint32_t rx_tb_bytes)
{
  if (ul_harq_disabled(nr_mac)) {
    LOG_D(NR_MAC, "skipping UL feedback handling as HARQ is disabled\n");
    /* HARQ-ретрансмиссий нет: процесс уже завершён в момент планирования
     * (nr_schedule_ulsch), retx-раунд (rounds[1]) никогда не инкрементируется.
     * Чтобы адаптивная MCS по BLER видела реальные потери, считаем ошибки
     * (crc_status == true <=> sduP == NULL, см. nr_rx_sdu). */
    if (crc_status) {
      UE->mac_stats.ul.errors++;
      /* Симметрия со штатной веткой ниже (abort_nr_ul_harq()): неудачная
       * передача не должна навсегда занимать бюджет in-flight. Иначе при
       * disable_harq (radio_config.disable_harq) каждая CRC-ошибка оставляет
       * в sched_ul_bytes полный tb_size, окно BSR схлопывается и UL падает в
       * разы — регрессия воспроизводится как [UL legacy] inflight ≫ B_bsr при
       * B_eff=0. Процесс к моменту фидбека уже мог быть переиспользован под
       * новый грант, поэтому берём размер принятого TB (rx_tb_bytes), а запись
       * процесса — только как fallback. */
      uint32_t lost = rx_tb_bytes;
      if (lost == 0 && crc_harq_id >= 0 && crc_harq_id < NR_MAX_HARQ_PROCESSES &&
          UE->UE_sched_ctrl.ul_harq_processes[crc_harq_id].sched_pusch.tb_size > 0)
        lost = (uint32_t)UE->UE_sched_ctrl.ul_harq_processes[crc_harq_id].sched_pusch.tb_size;
      release_ul_inflight(&UE->UE_sched_ctrl, lost);
    }
    return;
  }

  NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
  int8_t harq_pid = sched_ctrl->feedback_ul_harq.head;
  LOG_D(NR_MAC, "Comparing crc harq_id vs feedback harq_pid = %d %d\n", crc_harq_id, harq_pid);
  while (crc_harq_id != harq_pid || harq_pid < 0) {
    LOG_W(NR_MAC, "Unexpected ULSCH HARQ PID %d (have %d) for RNTI 0x%04x\n", crc_harq_id, harq_pid, rnti);
    if (harq_pid < 0)
      return;

    remove_front_nr_list(&sched_ctrl->feedback_ul_harq);
    sched_ctrl->ul_harq_processes[harq_pid].is_waiting = false;

    if(sched_ctrl->ul_harq_processes[harq_pid].round >= nr_mac->ul_bler.harq_round_max - 1) {
      abort_nr_ul_harq(UE, harq_pid);
    } else {
      sched_ctrl->ul_harq_processes[harq_pid].round++;
      add_tail_nr_list(&sched_ctrl->retrans_ul_harq, harq_pid);
    }
    harq_pid = sched_ctrl->feedback_ul_harq.head;
  }
  remove_front_nr_list(&sched_ctrl->feedback_ul_harq);
  NR_UE_ul_harq_t *harq = &sched_ctrl->ul_harq_processes[harq_pid];
  DevAssert(harq->is_waiting);
  harq->feedback_slot = -1;
  harq->is_waiting = false;
  if (!crc_status) {
    finish_nr_ul_harq(sched_ctrl, harq_pid);
    LOG_D(NR_MAC,
          "Ulharq id %d crc passed for RNTI %04x\n",
          harq_pid,
          rnti);
  } else if (harq->round >= nr_mac->ul_bler.harq_round_max  - 1) {
    abort_nr_ul_harq(UE, harq_pid);
    LOG_D(NR_MAC,
          "RNTI %04x: Ulharq id %d crc failed in all rounds\n",
          rnti,
          harq_pid);
  } else {
    harq->round++;
    LOG_D(NR_MAC,
          "Ulharq id %d crc failed for RNTI %04x\n",
          harq_pid,
          rnti);
    add_tail_nr_list(&sched_ctrl->retrans_ul_harq, harq_pid);
  }
}

static void handle_msg3_failed_rx(nr_mac_gnb_t *mac, NR_RA_t *ra, rnti_t rnti, int harq_round_max)
{
  // for CFRA (NSA) do not schedule retransmission of msg3
  if (ra->cfra) {
    LOG_W(NR_MAC, "UE %04x RA failed at state %s (NSA msg3 reception failed)\n", rnti, nrra_text[ra->ra_state]);
    nr_release_ra_UE(mac, rnti);
    return;
  }

  if (ra->msg3_round >= harq_round_max - 1) {
    LOG_W(NR_MAC, "UE %04x RA failed at state %s (Reached msg3 max harq rounds)\n", rnti, nrra_text[ra->ra_state]);
    nr_release_ra_UE(mac, rnti);
    return;
  }

  LOG_D(NR_MAC, "UE %04x Msg3 CRC did not pass\n", rnti);
  ra->msg3_round++;
  ra->ra_state = nrRA_Msg3_retransmission;
}

static void nr_rx_ra_sdu(nr_mac_gnb_t *mac,
                         const frame_t frame,
                         const sub_frame_t slot,
                         rnti_t rnti,
                         uint8_t *sdu,
                         const uint32_t sdu_len,
                         const uint16_t timing_advance,
                         const uint8_t ul_cqi,
                         const uint16_t rssi)
{
  NR_UE_info_t *UE = find_ra_UE(&mac->UE_info, rnti);
  if (!UE) {
    /* Нормально после RLF/смены RNTI: UL-данные старого UE ещё в полёте
     * (NTN RTT) и приходят после того, как контекст уже удалён. */
    LOG_D(NR_MAC, "UL SDU discarded. Couldn't find UE with RNTI %04x \n", rnti);
    return;
  }

  NR_RA_t *ra = UE->ra;
  if (ra->ra_type == RA_4_STEP && ra->ra_state != nrRA_WAIT_Msg3) {
    LOG_W(NR_MAC, "UL SDU discarded for RNTI %04x RA state not waiting for PUSCH\n", UE->rnti);
    return;
  }

  const int target_snrx10 = 0;//mac->pusch_target_snrx10;
  if (!sdu) { // NACK
    mac->counters.nof_pusch_nack_received++;

    if (ra->ra_state != nrRA_WAIT_Msg3)
      return;

    if((frame!=ra->Msg3_frame) || (slot!=ra->Msg3_slot))
      return;

    if (ul_cqi != 0xff)
      ra->msg3_TPC = nr_get_tpc(target_snrx10, ul_cqi, 30, 0);

    handle_msg3_failed_rx(mac, ra, rnti, mac->ul_bler.harq_round_max);
    return;
  }

  mac->counters.nof_pusch_ack_received++;

  bool no_sig = true;
  for (uint32_t k = 0; k < sdu_len; k++) {
    if (sdu[k] != 0) {
      no_sig = false;
      break;
    }
  }

  // T(T_GNB_MAC_UL_PDU_WITH_DATA, T_INT(mod_id), T_INT(CC_id),
  //   T_INT(rnti), T_INT(frame), T_INT(slot), T_INT(-1) /* harq_pid */,
  //   T_BUFFER(sdu, sdu_len));


  if (no_sig) {
    LOG_W(NR_MAC, "MSG3 ULSCH with no signal\n");
    handle_msg3_failed_rx(mac, ra, rnti, mac->ul_bler.harq_round_max);
    return;
  }
  if (ra->ra_type == RA_2_STEP) {
    // random access pusch with RA-RNTI
    if (ra->RA_rnti != rnti) {
      LOG_E(NR_MAC, "expected TC_RNTI %04x to match current RNTI %04x\n", ra->RA_rnti, rnti);
      return;
    }
  }

  // re-initialize ta update variables after RA procedure completion
  UE->UE_sched_ctrl.ta_frame = frame;

  LOG_D(NR_MAC, "%4d.%2d PUSCH with TC_RNTI 0x%04x received correctly\n", frame, slot, rnti);

  NR_UE_sched_ctrl_t *UE_scheduling_control = &UE->UE_sched_ctrl;
  if (ul_cqi != 0xff) {
    UE_scheduling_control->tpc0 = nr_get_tpc(target_snrx10, ul_cqi, 30, UE_scheduling_control->sched_pusch.phr_txpower_calc);
    UE_scheduling_control->pusch_snrx10 = ul_cqi * 5 - 640 - UE_scheduling_control->sched_pusch.phr_txpower_calc * 10;
  }
  if (timing_advance != 0xffff)
    UE_scheduling_control->ta_update = timing_advance;
  UE_scheduling_control->raw_rssi = rssi;
  LOG_D(NR_MAC, "[UE %04x] PUSCH TPC %d and TA %d\n", UE->rnti, UE_scheduling_control->tpc0, UE_scheduling_control->ta_update);
  NR_ServingCellConfigCommon_t *scc = mac->common_channels[0].ServingCellConfigCommon;
  if (ra->cfra) {
    LOG_D(NR_MAC, "(rnti 0x%04x) CFRA procedure succeeded!\n", UE->rnti);
    nr_mac_reset_ul_failure(UE_scheduling_control);
    reset_dl_harq_list(UE_scheduling_control);
    reset_ul_harq_list(UE_scheduling_control);
    process_addmod_bearers_cellGroupConfig(&UE->UE_sched_ctrl, UE->CellGroup->rlc_BearerToAddModList);
    int ss_type;
    // we configure the UE using common search space with DCIX0 while waiting for a reconfiguration in SA
    // in NSA (or do-ra) there is no reconfiguration in NR
    // if (IS_SA_MODE(get_softmodem_params()))
      ss_type = NR_SearchSpace__searchSpaceType_PR_common;
    // else
    //   ss_type = NR_SearchSpace__searchSpaceType_PR_ue_Specific;
    configure_UE_BWP(mac, scc, UE, false, ss_type, -1, -1);
    if (!transition_ra_connected_nr_ue(mac, UE)) {
      LOG_E(NR_MAC, "cannot add UE %04x: list is full\n", UE->rnti);
      delete_nr_ue_data(UE, NULL, &mac->UE_info.uid_allocator);
      return;
    }
  } else {
    LOG_D(NR_MAC, "[RAPROC] Received %s:\n", ra->ra_type == RA_2_STEP ? "MsgA-PUSCH" : "Msg3");
    for (uint32_t k = 0; k < sdu_len; k++) {
      LOG_D(NR_MAC, "(%i): 0x%x\n", k, sdu[k]);
    }

    // 3GPP TS 38.321 Section 5.4.3 Multiplexing and assembly
    // Logical channels shall be prioritised in accordance with the following order (highest priority listed first):
    // - MAC CE for C-RNTI, or data from UL-CCCH;
    // This way, we need to process MAC CE for C-RNTI if RA is active and it is present in the MAC PDU
    // Search for MAC CE for C-RNTI
    rnti_t crnti = lcid_crnti_lookahead(sdu, sdu_len);
    if (crnti != 0) { // 3GPP TS 38.321 Table 7.1-1: RNTI values, RNTI 0x0000: N/A
      // Replace the current UE by the UE identified by C-RNTI
      NR_UE_info_t *old_UE = find_nr_UE(&mac->UE_info, crnti);
      if (!old_UE) {
        // The UE identified by C-RNTI no longer exists at the gNB
        // Let's abort the current RA, so the UE will trigger a new RA later but using RRCSetupRequest instead. A better
        // solution may be implemented
        LOG_W(NR_MAC, "No UE found with C-RNTI %04x, ignoring Msg3 to have UE come back with new RA attempt\n", UE->rnti);
        nr_release_ra_UE(mac, rnti);
        return;
      }
      // in case UE beam has changed
      old_UE->UE_beam_index = UE->UE_beam_index;
      // Reset UL failure for old UE
      nr_mac_reset_ul_failure(&old_UE->UE_sched_ctrl);
      // Reset HARQ processes
      reset_dl_harq_list(&old_UE->UE_sched_ctrl);
      reset_ul_harq_list(&old_UE->UE_sched_ctrl);

      // Only trigger RRCReconfiguration if UE is not performing RRCReestablishment
      // The RRCReconfiguration will be triggered by the RRCReestablishmentComplete
      if (!old_UE->reconfigSpCellConfig) {
        LOG_I(NR_MAC, "Received UL_SCH_LCID_C_RNTI with C-RNTI 0x%04x, triggering RRC Reconfiguration\n", crnti);
        // Trigger RRCReconfiguration
        nr_mac_trigger_reconfiguration(mac, old_UE);
        // we configure the UE using common search space with DCIX0 while waiting for a reconfiguration
        configure_UE_BWP(mac, scc, old_UE, false, NR_SearchSpace__searchSpaceType_PR_common, -1, -1);
      }
      nr_release_ra_UE(mac, rnti);
      LOG_D(NR_MAC, "%4d.%2d RA with C-RNTI %04x complete\n", frame, slot, crnti);

      // Decode the entire MAC PDU
      // It may have multiple MAC subPDUs, for example, a MAC subPDU with LCID 1 caring a RRCReestablishmentComplete
      nr_process_mac_pdu(mac, old_UE, 0, frame, slot, sdu, sdu_len, -1);
      return;
    }

    // UE Contention Resolution Identity
    // Store the first 48 bits belonging to the uplink CCCH SDU within Msg3 to fill in Msg4
    // First byte corresponds to R/LCID MAC sub-header
    memcpy(ra->cont_res_id, &sdu[1], sizeof(uint8_t) * 6);

    // Decode MAC PDU
    // the function is only called to decode the contention resolution sub-header
    // harq_pid set a non-valid value because it is not used in this call
    nr_process_mac_pdu(mac, UE, 0, frame, slot, sdu, sdu_len, -1);

    LOG_I(NR_MAC,
          "Activating scheduling %s for TC_RNTI 0x%04x (state %s)\n",
          ra->ra_type == RA_2_STEP ? "MsgB" : "Msg4",
          UE->rnti,
          nrra_text[ra->ra_state]);
    ra->ra_state = ra->ra_type == RA_2_STEP ? nrRA_MsgB : nrRA_Msg4;
    LOG_D(NR_MAC, "TC_RNTI 0x%04x next RA state %s\n", UE->rnti, nrra_text[ra->ra_state]);
    return;
  }
}

static void _nr_rx_sdu(nr_mac_gnb_t *nr_mac,
                       const frame_t frameP,
                       const slot_t slotP,
                       const rnti_t rntiP,
                       uint8_t *sduP,
                       const uint32_t sdu_lenP,
                       const int8_t harq_pid,
                       const uint16_t timing_advance,
                       const uint8_t ul_cqi,
                       const uint16_t rssi)
{
  ;
  const int current_rnti = rntiP;
  LOG_D(NR_MAC, "rx_sdu for rnti %04x\n", current_rnti);
  const int target_snrx10 = nr_mac->pusch_target_snrx10;
  const int rssi_threshold =nr_mac->pusch_rssi_threshold;
  const int pusch_failure_thres = nr_mac->pusch_failure_thres;
  NR_UE_info_t *UE = find_nr_UE(&nr_mac->UE_info, current_rnti);
  if (UE) {
    NR_UE_sched_ctrl_t *UE_scheduling_control = &UE->UE_sched_ctrl;
    // if (sduP)
    //   T(T_GNB_MAC_UL_PDU_WITH_DATA, T_INT(nr_mac), T_INT(CC_idP),
    //     T_INT(rntiP), T_INT(frameP), T_INT(slotP), T_INT(harq_pid),
    //     T_BUFFER(sduP, sdu_lenP));
    UE->mac_stats.ul.total_bytes += sdu_lenP;
    LOG_D(NR_MAC, "[gNB %d][PUSCH %d] %d.%d Received ULSCH sdu from PHY (rnti %04x) ul_cqi %d TA %d sduP %p, rssi %d\n",
          nr_mac->id,
          harq_pid,
          frameP,
          slotP,
          current_rnti,
          ul_cqi,
          timing_advance,
          sduP,
          rssi);
    if (harq_pid < 0) {
      LOG_E(NR_MAC, "UE %04x received ULSCH when feedback UL HARQ %d (unexpected ULSCH transmission)\n", rntiP, harq_pid);
      return;
    }

    // if not missed detection (10dB threshold for now)
    if (rssi > 0) {
      int txpower_calc = UE_scheduling_control->ul_harq_processes[harq_pid].sched_pusch.phr_txpower_calc;
      UE->mac_stats.deltaMCS = txpower_calc;
      UE->mac_stats.NPRB = UE_scheduling_control->ul_harq_processes[harq_pid].sched_pusch.rbSize;
      if (ul_cqi != 0xff)
        UE_scheduling_control->tpc0 = nr_get_tpc(target_snrx10, ul_cqi, 30, txpower_calc);
      if (UE_scheduling_control->ph < 0 && UE_scheduling_control->tpc0 > 1)
        UE_scheduling_control->tpc0 = 1;

      UE_scheduling_control->tpc0 = nr_limit_tpc(UE_scheduling_control->tpc0, rssi, rssi_threshold);

      if (timing_advance != 0xffff)
        UE_scheduling_control->ta_update = timing_advance;
      UE_scheduling_control->raw_rssi = rssi;
      UE_scheduling_control->pusch_snrx10 = ul_cqi * 5 - 640 - (txpower_calc * 10);
      if (UE_scheduling_control->tpc0 > 1)
        LOG_D(NR_MAC,
              "[UE %04x] %d.%d. PUSCH TPC %d and TA %d pusch_snrx10 %d rssi %d phrx_tx_power %d PHR (1PRB) %d mcs %d, nb_rb %d\n",
              UE->rnti,
              frameP,
              slotP,
              UE_scheduling_control->tpc0,
              UE_scheduling_control->ta_update,
              UE_scheduling_control->pusch_snrx10,
              UE_scheduling_control->raw_rssi,
              txpower_calc,
              UE_scheduling_control->ph,
              UE_scheduling_control->ul_harq_processes[harq_pid].sched_pusch.mcs,
              UE_scheduling_control->ul_harq_processes[harq_pid].sched_pusch.rbSize);

      NR_UE_ul_harq_t *cur_harq = &UE_scheduling_control->ul_harq_processes[harq_pid];
      if (cur_harq->round == 0)
        UE->mac_stats.pusch_snrx10 = UE_scheduling_control->pusch_snrx10;
      LOG_D(NR_MAC, "[UE %04x] PUSCH TPC %d and TA %d\n",UE->rnti,UE_scheduling_control->tpc0,UE_scheduling_control->ta_update);
    }
    else{
      LOG_D(NR_MAC,"[UE %04x] Detected DTX : increasing UE TX power\n",UE->rnti);
      UE_scheduling_control->tpc0 = 1;
    }

#if defined(ENABLE_MAC_PAYLOAD_DEBUG)

    LOG_I(NR_MAC, "Printing received UL MAC payload at gNB side: %d \n");
    for (uint32_t i = 0; i < sdu_lenP; i++) {
      // harq_process_ul_ue->a[i] = (unsigned char) rand();
      // printf("a[%d]=0x%02x\n",i,harq_process_ul_ue->a[i]);
      printf("%02x ", (unsigned char)sduP[i]);
    }
    printf("\n");

#endif

    if (sduP != NULL) {
      nr_mac->counters.nof_pusch_ack_received++;
      LOG_D(NR_MAC, "Received PDU at MAC gNB %d\n", sdu_lenP);      
      UE->UE_sched_ctrl.pusch_consecutive_dtx_cnt = 0;
      UE_scheduling_control->sched_ul_bytes -= sdu_lenP;
      if (UE_scheduling_control->sched_ul_bytes < 0)
        UE_scheduling_control->sched_ul_bytes = 0;

      nr_process_mac_pdu(nr_mac, UE, 0, frameP, slotP, sduP, sdu_lenP, harq_pid);
    } else {
      nr_mac->counters.nof_pusch_nack_received++;
      if (ul_cqi == 0xff || ul_cqi <= 128) {
        UE->UE_sched_ctrl.pusch_consecutive_dtx_cnt++;
        UE->mac_stats.ulsch_DTX++;
      }

      if (UE->UE_sched_ctrl.pusch_consecutive_dtx_cnt >= pusch_failure_thres) {
        LOG_W(NR_MAC,
              "UE %04x: Detected UL Failure on PUSCH after %d PUSCH DTX, stopping scheduling\n",
              UE->rnti,
              UE->UE_sched_ctrl.pusch_consecutive_dtx_cnt);
        nr_mac_trigger_ul_failure(&UE->UE_sched_ctrl, UE->current_UL_BWP.scs);
      }
    }
    /* sdu_lenP — размер принятого TB (= зарезервированный под грант tb_size);
     * нужен ветке без HARQ-фидбека, чтобы вернуть бюджет in-flight при ошибке. */
    handle_nr_ul_harq(nr_mac, UE, frameP, slotP, current_rnti, harq_pid,
                      sduP == NULL, sdu_lenP);
  } else { 
    nr_rx_ra_sdu(nr_mac, frameP, slotP, current_rnti, sduP, sdu_lenP, timing_advance, ul_cqi, rssi);
  }
}

void nr_rx_sdu(nr_mac_gnb_t *nr_mac,
               const frame_t frameP,
               const slot_t slotP,
               const rnti_t rntiP,
               uint8_t *sduP,
               const uint32_t sdu_lenP,
               const int8_t harq_pid,
               const uint16_t timing_advance,
               const uint8_t ul_cqi,
               const uint16_t rssi)
{
  NR_SCHED_LOCK(&nr_mac->sched_lock);
  // start_meas(&nr_mac->rx_ulsch_sdu);
  _nr_rx_sdu(nr_mac, frameP, slotP, rntiP, sduP, sdu_lenP, harq_pid, timing_advance, ul_cqi, rssi);
  // stop_meas(&nr_mac->rx_ulsch_sdu);
  NR_SCHED_UNLOCK(&nr_mac->sched_lock);
}

static uint32_t calc_power_complex(const int16_t *x, const int16_t *y, const uint32_t size)
{
  // Real part value
  int64_t sum_x = 0;
  int64_t sum_x2 = 0;
  for(int k = 0; k<size; k++) {
    sum_x = sum_x + x[k];
    sum_x2 = sum_x2 + x[k]*x[k];
  }
  uint32_t power_re = sum_x2/size - (sum_x/size)*(sum_x/size);

  // Imaginary part power
  int64_t sum_y = 0;
  int64_t sum_y2 = 0;
  for(int k = 0; k<size; k++) {
    sum_y = sum_y + y[k];
    sum_y2 = sum_y2 + y[k]*y[k];
  }
  uint32_t power_im = sum_y2/size - (sum_y/size)*(sum_y/size);

  return power_re+power_im;
}

static c16_t nr_h_times_w(c16_t h, char w)
{
  c16_t output;
    switch (w) {
      case '0': // 0
        output.r = 0;
        output.i = 0;
        break;
      case '1': // 1
        output.r = h.r;
        output.i = h.i;
        break;
      case 'n': // -1
        output.r = -h.r;
        output.i = -h.i;
        break;
      case 'j': // j
        output.r = -h.i;
        output.i = h.r;
        break;
      case 'o': // -j
        output.r = h.i;
        output.i = -h.r;
        break;
      default:
        AssertFatal(1==0,"Invalid precoder value %c\n", w);
    }
  return output;
}

static uint8_t get_max_tpmi(const NR_PUSCH_Config_t *pusch_Config,
                            const uint16_t num_ue_srs_ports,
                            const uint8_t *nrOfLayers,
                            int *additional_max_tpmi)
{
  uint8_t max_tpmi = 0;

  if (!pusch_Config
      || (pusch_Config->txConfig != NULL && *pusch_Config->txConfig == NR_PUSCH_Config__txConfig_nonCodebook)
      || num_ue_srs_ports == 1)
    return max_tpmi;

  long max_rank = *pusch_Config->maxRank;
  long *ul_FullPowerTransmission = pusch_Config->ext1 ? pusch_Config->ext1->ul_FullPowerTransmission_r16 : NULL;
  long *codebookSubset = pusch_Config->codebookSubset;

  if (num_ue_srs_ports == 2) {

    if (max_rank == 1) {
      if (ul_FullPowerTransmission && *ul_FullPowerTransmission == NR_PUSCH_Config__ext1__ul_FullPowerTransmission_r16_fullpowerMode1) {
        max_tpmi = 2;
      } else {
        if (codebookSubset && *codebookSubset == NR_PUSCH_Config__codebookSubset_nonCoherent) {
          max_tpmi = 1;
        } else {
          max_tpmi = 5;
        }
      }
    } else {
      if (ul_FullPowerTransmission && *ul_FullPowerTransmission == NR_PUSCH_Config__ext1__ul_FullPowerTransmission_r16_fullpowerMode1) {
        max_tpmi = *nrOfLayers == 1 ? 2 : 0;
      } else {
        if (codebookSubset && *codebookSubset == NR_PUSCH_Config__codebookSubset_nonCoherent) {
          max_tpmi = *nrOfLayers == 1 ? 1 : 0;
        } else {
          max_tpmi = *nrOfLayers == 1 ? 5 : 2;
        }
      }
    }

  } else if (num_ue_srs_ports == 4) {

    if (max_rank == 1) {
      if (ul_FullPowerTransmission && *ul_FullPowerTransmission == NR_PUSCH_Config__ext1__ul_FullPowerTransmission_r16_fullpowerMode1) {
        if (codebookSubset && *codebookSubset == NR_PUSCH_Config__codebookSubset_nonCoherent) {
          max_tpmi = 3;
          *additional_max_tpmi = 13;
        } else {
          max_tpmi = 15;
        }
      } else {
        if (codebookSubset && *codebookSubset == NR_PUSCH_Config__codebookSubset_nonCoherent) {
          max_tpmi = 3;
        } else if (codebookSubset && *codebookSubset == NR_PUSCH_Config__codebookSubset_partialAndNonCoherent) {
          max_tpmi = 11;
        } else {
          max_tpmi = 27;
        }
      }
    } else {
      if (ul_FullPowerTransmission && *ul_FullPowerTransmission == NR_PUSCH_Config__ext1__ul_FullPowerTransmission_r16_fullpowerMode1) {
        if (max_rank == 2) {
          if (codebookSubset && *codebookSubset == NR_PUSCH_Config__codebookSubset_nonCoherent) {
            max_tpmi = *nrOfLayers == 1 ? 3 : 6;
            if (*nrOfLayers == 1) {
              *additional_max_tpmi = 13;
            }
          } else {
            max_tpmi = *nrOfLayers == 1 ? 15 : 13;
          }
        } else {
          if (codebookSubset && *codebookSubset == NR_PUSCH_Config__codebookSubset_nonCoherent) {
            switch (*nrOfLayers) {
              case 1:
                max_tpmi = 3;
                *additional_max_tpmi = 13;
                break;
              case 2:
                max_tpmi = 6;
                break;
              case 3:
                max_tpmi = 1;
                break;
              case 4:
                max_tpmi = 0;
                break;
              default:
                LOG_E(NR_MAC,"Number of layers %d is invalid!\n", *nrOfLayers);
            }
          } else {
            switch (*nrOfLayers) {
              case 1:
                max_tpmi = 15;
                break;
              case 2:
                max_tpmi = 13;
                break;
              case 3:
              case 4:
                max_tpmi = 2;
                break;
              default:
                LOG_E(NR_MAC,"Number of layers %d is invalid!\n", *nrOfLayers);
            }
          }
        }
      } else {
        if (codebookSubset && *codebookSubset == NR_PUSCH_Config__codebookSubset_nonCoherent) {
          switch (*nrOfLayers) {
            case 1:
              max_tpmi = 3;
              break;
            case 2:
              max_tpmi = 5;
              break;
            case 3:
            case 4:
              max_tpmi = 0;
              break;
            default:
              LOG_E(NR_MAC,"Number of layers %d is invalid!\n", *nrOfLayers);
          }
        } else if (codebookSubset && *codebookSubset == NR_PUSCH_Config__codebookSubset_partialAndNonCoherent) {
          switch (*nrOfLayers) {
            case 1:
              max_tpmi = 11;
              break;
            case 2:
              max_tpmi = 13;
              break;
            case 3:
            case 4:
              max_tpmi = 2;
              break;
            default:
              LOG_E(NR_MAC,"Number of layers %d is invalid!\n", *nrOfLayers);
          }
        } else {
          switch (*nrOfLayers) {
            case 1:
              max_tpmi = 28;
              break;
            case 2:
              max_tpmi = 22;
              break;
            case 3:
              max_tpmi = 7;
              break;
            case 4:
              max_tpmi = 5;
              break;
            default:
              LOG_E(NR_MAC,"Number of layers %d is invalid!\n", *nrOfLayers);
          }
        }
      }
    }

  }

  return max_tpmi;
}

// TS 38.211 - Table 6.3.1.5-1: Precoding matrix W for single-layer transmission using two antenna ports, 'n' = -1 and 'o' = -j
const char table_38211_6_3_1_5_1[6][2][1] = {
    {{'1'}, {'0'}}, // tpmi 0
    {{'0'}, {'1'}}, // tpmi 1
    {{'1'}, {'1'}}, // tpmi 2
    {{'1'}, {'n'}}, // tpmi 3
    {{'1'}, {'j'}}, // tpmi 4
    {{'1'}, {'o'}}  // tpmi 5
};

// TS 38.211 - Table 6.3.1.5-2: Precoding matrix W for single-layer transmission using four antenna ports with transform precoding enabled, 'n' = -1 and 'o' = -j
const char table_38211_6_3_1_5_2[28][4][1] = {
    {{'1'}, {'0'}, {'0'}, {'0'}}, // tpmi 0
    {{'0'}, {'1'}, {'0'}, {'0'}}, // tpmi 1
    {{'0'}, {'0'}, {'1'}, {'0'}}, // tpmi 2
    {{'0'}, {'0'}, {'0'}, {'1'}}, // tpmi 3
    {{'1'}, {'0'}, {'1'}, {'0'}}, // tpmi 4
    {{'1'}, {'0'}, {'n'}, {'0'}}, // tpmi 5
    {{'1'}, {'0'}, {'j'}, {'0'}}, // tpmi 6
    {{'1'}, {'0'}, {'o'}, {'0'}}, // tpmi 7
    {{'0'}, {'1'}, {'0'}, {'1'}}, // tpmi 8
    {{'0'}, {'1'}, {'0'}, {'n'}}, // tpmi 9
    {{'0'}, {'1'}, {'0'}, {'j'}}, // tpmi 10
    {{'0'}, {'1'}, {'0'}, {'o'}}, // tpmi 11
    {{'1'}, {'1'}, {'1'}, {'n'}}, // tpmi 12
    {{'1'}, {'1'}, {'j'}, {'j'}}, // tpmi 13
    {{'1'}, {'1'}, {'n'}, {'1'}}, // tpmi 14
    {{'1'}, {'1'}, {'o'}, {'o'}}, // tpmi 15
    {{'1'}, {'j'}, {'1'}, {'j'}}, // tpmi 16
    {{'1'}, {'j'}, {'j'}, {'1'}}, // tpmi 17
    {{'1'}, {'j'}, {'n'}, {'o'}}, // tpmi 18
    {{'1'}, {'j'}, {'o'}, {'n'}}, // tpmi 19
    {{'1'}, {'n'}, {'1'}, {'1'}}, // tpmi 20
    {{'1'}, {'n'}, {'j'}, {'o'}}, // tpmi 21
    {{'1'}, {'n'}, {'n'}, {'n'}}, // tpmi 22
    {{'1'}, {'n'}, {'o'}, {'j'}}, // tpmi 23
    {{'1'}, {'o'}, {'1'}, {'o'}}, // tpmi 24
    {{'1'}, {'o'}, {'j'}, {'n'}}, // tpmi 25
    {{'1'}, {'o'}, {'n'}, {'j'}}, // tpmi 26
    {{'1'}, {'o'}, {'o'}, {'1'}}  // tpmi 27
};

// TS 38.211 - Table 6.3.1.5-3: Precoding matrix W for single-layer transmission using four antenna ports with transform precoding disabled, 'n' = -1 and 'o' = -j
const char table_38211_6_3_1_5_3[28][4][1] = {
    {{'1'}, {'0'}, {'0'}, {'0'}}, // tpmi 0
    {{'0'}, {'1'}, {'0'}, {'0'}}, // tpmi 1
    {{'0'}, {'0'}, {'1'}, {'0'}}, // tpmi 2
    {{'0'}, {'0'}, {'0'}, {'1'}}, // tpmi 3
    {{'1'}, {'0'}, {'1'}, {'0'}}, // tpmi 4
    {{'1'}, {'0'}, {'n'}, {'0'}}, // tpmi 5
    {{'1'}, {'0'}, {'j'}, {'0'}}, // tpmi 6
    {{'1'}, {'0'}, {'o'}, {'0'}}, // tpmi 7
    {{'0'}, {'1'}, {'0'}, {'1'}}, // tpmi 8
    {{'0'}, {'1'}, {'0'}, {'n'}}, // tpmi 9
    {{'0'}, {'1'}, {'0'}, {'j'}}, // tpmi 10
    {{'0'}, {'1'}, {'0'}, {'o'}}, // tpmi 11
    {{'1'}, {'1'}, {'1'}, {'1'}}, // tpmi 12
    {{'1'}, {'1'}, {'j'}, {'j'}}, // tpmi 13
    {{'1'}, {'1'}, {'n'}, {'n'}}, // tpmi 14
    {{'1'}, {'1'}, {'o'}, {'o'}}, // tpmi 15
    {{'1'}, {'j'}, {'1'}, {'j'}}, // tpmi 16
    {{'1'}, {'j'}, {'j'}, {'n'}}, // tpmi 17
    {{'1'}, {'j'}, {'n'}, {'o'}}, // tpmi 18
    {{'1'}, {'j'}, {'o'}, {'1'}}, // tpmi 19
    {{'1'}, {'n'}, {'1'}, {'n'}}, // tpmi 20
    {{'1'}, {'n'}, {'j'}, {'o'}}, // tpmi 21
    {{'1'}, {'n'}, {'n'}, {'1'}}, // tpmi 22
    {{'1'}, {'n'}, {'o'}, {'j'}}, // tpmi 23
    {{'1'}, {'o'}, {'1'}, {'o'}}, // tpmi 24
    {{'1'}, {'o'}, {'j'}, {'1'}}, // tpmi 25
    {{'1'}, {'o'}, {'n'}, {'j'}}, // tpmi 26
    {{'1'}, {'o'}, {'o'}, {'n'}}  // tpmi 27
};

// TS 38.211 - Table 6.3.1.5-4: Precoding matrix W for two-layer transmission using two antenna ports, 'n' = -1 and 'o' = -j
const char table_38211_6_3_1_5_4[3][2][2] = {
    {{'1', '0'}, {'0', '1'}}, // tpmi 0
    {{'1', '1'}, {'1', 'n'}}, // tpmi 1
    {{'1', '1'}, {'j', 'o'}}  // tpmi 2
};

// TS 38.211 - Table 6.3.1.5-5: Precoding matrix W for two-layer transmission using four antenna ports, 'n' = -1 and 'o' = -j
const char table_38211_6_3_1_5_5[22][4][2] = {
    {{'1', '0'}, {'0', '1'}, {'0', '0'}, {'0', '0'}}, // tpmi 0
    {{'1', '0'}, {'0', '0'}, {'0', '1'}, {'0', '0'}}, // tpmi 1
    {{'1', '0'}, {'0', '0'}, {'0', '0'}, {'0', '1'}}, // tpmi 2
    {{'0', '0'}, {'1', '0'}, {'0', '1'}, {'0', '0'}}, // tpmi 3
    {{'0', '0'}, {'1', '0'}, {'0', '0'}, {'0', '1'}}, // tpmi 4
    {{'0', '0'}, {'0', '0'}, {'1', '0'}, {'0', '1'}}, // tpmi 5
    {{'1', '0'}, {'0', '1'}, {'1', '0'}, {'0', 'o'}}, // tpmi 6
    {{'1', '0'}, {'0', '1'}, {'1', '0'}, {'0', 'j'}}, // tpmi 7
    {{'1', '0'}, {'0', '1'}, {'o', '0'}, {'0', '1'}}, // tpmi 8
    {{'1', '0'}, {'0', '1'}, {'o', '0'}, {'0', 'n'}}, // tpmi 9
    {{'1', '0'}, {'0', '1'}, {'n', '0'}, {'0', 'o'}}, // tpmi 10
    {{'1', '0'}, {'0', '1'}, {'n', '0'}, {'0', 'j'}}, // tpmi 11
    {{'1', '0'}, {'0', '1'}, {'j', '0'}, {'0', '1'}}, // tpmi 12
    {{'1', '0'}, {'0', '1'}, {'j', '0'}, {'0', 'n'}}, // tpmi 13
    {{'1', '1'}, {'1', '1'}, {'1', 'n'}, {'1', 'n'}}, // tpmi 14
    {{'1', '1'}, {'1', '1'}, {'j', 'o'}, {'j', 'o'}}, // tpmi 15
    {{'1', '1'}, {'j', 'j'}, {'1', 'n'}, {'j', 'o'}}, // tpmi 16
    {{'1', '1'}, {'j', 'j'}, {'j', 'o'}, {'n', '1'}}, // tpmi 17
    {{'1', '1'}, {'n', 'n'}, {'1', 'n'}, {'n', '1'}}, // tpmi 18
    {{'1', '1'}, {'n', 'n'}, {'j', 'o'}, {'o', 'j'}}, // tpmi 19
    {{'1', '1'}, {'o', 'o'}, {'1', 'n'}, {'o', 'j'}}, // tpmi 20
    {{'1', '1'}, {'o', 'o'}, {'j', 'o'}, {'1', 'n'}}  // tpmi 21
};

static void get_precoder_matrix_coef(char *w,
                                     const uint8_t ul_ri,
                                     const uint16_t num_ue_srs_ports,
                                     const long transform_precoding,
                                     const uint8_t tpmi,
                                     const uint8_t uI,
                                     int layer_idx)
{
  if (ul_ri == 0) {
    if (num_ue_srs_ports == 2) {
      *w = table_38211_6_3_1_5_1[tpmi][uI][layer_idx];
    } else {
      if (transform_precoding == NR_PUSCH_Config__transformPrecoder_enabled) {
        *w = table_38211_6_3_1_5_2[tpmi][uI][layer_idx];
      } else {
        *w = table_38211_6_3_1_5_3[tpmi][uI][layer_idx];
      }
    }
  } else if (ul_ri == 1) {
    if (num_ue_srs_ports == 2) {
      *w = table_38211_6_3_1_5_4[tpmi][uI][layer_idx];
    } else {
      *w = table_38211_6_3_1_5_5[tpmi][uI][layer_idx];
    }
  } else {
    AssertFatal(1 == 0, "Function get_precoder_matrix_coef() does not support %i layers yet!\n", ul_ri + 1);
  }
}

static int nr_srs_tpmi_estimation(const NR_PUSCH_Config_t *pusch_Config,
                                  const long transform_precoding,
                                  const uint8_t *channel_matrix,
                                  const uint8_t normalized_iq_representation,
                                  const uint16_t num_gnb_antenna_elements,
                                  const uint16_t num_ue_srs_ports,
                                  const uint16_t prg_size,
                                  const uint16_t num_prgs,
                                  const uint8_t ul_ri)
{
  if (ul_ri > 1) {
    LOG_D(NR_MAC, "TPMI computation for ul_ri %i is not implemented yet!\n", ul_ri);
    return 0;
  }

  uint8_t tpmi_sel = 0;
  const uint8_t nrOfLayers = ul_ri + 1;
  int16_t precoded_channel_matrix_re[num_prgs * num_gnb_antenna_elements];
  int16_t precoded_channel_matrix_im[num_prgs * num_gnb_antenna_elements];
  c16_t *channel_matrix16 = (c16_t *)channel_matrix;
  uint32_t max_precoded_signal_power = 0;
  int additional_max_tpmi = -1;
  char w;

  uint8_t max_tpmi = get_max_tpmi(pusch_Config, num_ue_srs_ports, &nrOfLayers, &additional_max_tpmi);
  uint8_t end_tpmi_loop = additional_max_tpmi > max_tpmi ? additional_max_tpmi : max_tpmi;

  //                      channel_matrix                          x   precoder_matrix
  // [ (gI=0,uI=0) (gI=0,uI=1) ... (gI=0,uI=num_ue_srs_ports-1) ] x   [uI=0]
  // [ (gI=1,uI=0) (gI=1,uI=1) ... (gI=1,uI=num_ue_srs_ports-1) ]     [uI=1]
  // [ (gI=2,uI=0) (gI=2,uI=1) ... (gI=2,uI=num_ue_srs_ports-1) ]     [uI=2]
  //                           ...                                     ...

  for (uint8_t tpmi = 0; tpmi <= end_tpmi_loop && end_tpmi_loop > 0; tpmi++) {
    if (tpmi > max_tpmi) {
      tpmi = end_tpmi_loop;
    }

    for (int pI = 0; pI < num_prgs; pI++) {
      for (int gI = 0; gI < num_gnb_antenna_elements; gI++) {
        uint16_t index_gI_pI = gI * num_prgs + pI;
        precoded_channel_matrix_re[index_gI_pI] = 0;
        precoded_channel_matrix_im[index_gI_pI] = 0;

        for (int uI = 0; uI < num_ue_srs_ports; uI++) {
          for (int layer_idx = 0; layer_idx < nrOfLayers; layer_idx++) {
            uint16_t index = uI * num_gnb_antenna_elements * num_prgs + index_gI_pI;
            get_precoder_matrix_coef(&w, ul_ri, num_ue_srs_ports, transform_precoding, tpmi, uI, layer_idx);
            c16_t h_times_w = nr_h_times_w(channel_matrix16[index], w);

            precoded_channel_matrix_re[index_gI_pI] += h_times_w.r;
            precoded_channel_matrix_im[index_gI_pI] += h_times_w.i;

#ifdef SRS_IND_DEBUG
            LOG_I(NR_MAC, "(pI %i, gI %i,  uI %i, layer_idx %i) w = %c, channel_matrix --> real %i, imag %i\n",
                  pI, gI, uI, layer_idx, w, channel_matrix16[index].r, channel_matrix16[index].i);
#endif
          }
        }

#ifdef SRS_IND_DEBUG
        LOG_I(NR_MAC, "(pI %i, gI %i) precoded_channel_coef --> real %i, imag %i\n",
              pI, gI, precoded_channel_matrix_re[index_gI_pI], precoded_channel_matrix_im[index_gI_pI]);
#endif
      }
    }

    uint32_t precoded_signal_power = calc_power_complex(precoded_channel_matrix_re,
                                                        precoded_channel_matrix_im,
                                                        num_prgs * num_gnb_antenna_elements);

#ifdef SRS_IND_DEBUG
    LOG_I(NR_MAC, "(tpmi %i) precoded_signal_power = %i\n", tpmi, precoded_signal_power);
#endif

    if (precoded_signal_power > max_precoded_signal_power) {
      max_precoded_signal_power = precoded_signal_power;
      tpmi_sel = tpmi;
    }
  }

  return tpmi_sel;
}

void handle_nr_srs_measurements(const nr_mac_gnb_t *nr_mac,
                                const frame_t frame,
                                const slot_t slot,
                                nfapi_nr_srs_indication_pdu_t *srs_ind)
{
  
  NR_SCHED_LOCK(&nr_mac->sched_lock);
  LOG_D(NR_MAC, "(%d.%d) Received SRS indication for UE %04x\n", frame, slot, srs_ind->rnti);

#ifdef SRS_IND_DEBUG
  LOG_I(NR_MAC, "frame = %i\n", frame);
  LOG_I(NR_MAC, "slot = %i\n", slot);
  LOG_I(NR_MAC, "srs_ind->rnti = %04x\n", srs_ind->rnti);
  LOG_I(NR_MAC, "srs_ind->timing_advance_offset = %i\n", srs_ind->timing_advance_offset);
  LOG_I(NR_MAC, "srs_ind->timing_advance_offset_nsec = %i\n", srs_ind->timing_advance_offset_nsec);
  LOG_I(NR_MAC, "srs_ind->srs_usage = %i\n", srs_ind->srs_usage);
  LOG_I(NR_MAC, "srs_ind->report_type = %i\n", srs_ind->report_type);
#endif

  NR_UE_info_t *UE = find_nr_UE(&nr_mac->UE_info, srs_ind->rnti);
  if (!UE) {
    LOG_W(NR_MAC, "Could not find UE for RNTI %04x\n", srs_ind->rnti);
    NR_SCHED_UNLOCK(&nr_mac->sched_lock);
    return;
  }

  if (srs_ind->timing_advance_offset == 0xFFFF) {
    LOG_W(NR_MAC, "Invalid timing advance offset for RNTI %04x\n", srs_ind->rnti);
    NR_SCHED_UNLOCK(&nr_mac->sched_lock);
    return;
  }

  
  NR_mac_stats_t *stats = &UE->mac_stats;
  nfapi_srs_report_tlv_t *report_tlv = &srs_ind->report_tlv;

  switch (srs_ind->srs_usage) {
    case NR_SRS_ResourceSet__usage_beamManagement: {
      nfapi_nr_srs_beamforming_report_t nr_srs_bf_report;
      unpack_nr_srs_beamforming_report(report_tlv->value,
                                       report_tlv->length,
                                       &nr_srs_bf_report,
                                       sizeof(nfapi_nr_srs_beamforming_report_t));

      if (nr_srs_bf_report.wide_band_snr == 0xFF) {
        LOG_W(NR_MAC, "Invalid wide_band_snr for RNTI %04x\n", srs_ind->rnti);
        NR_SCHED_UNLOCK(&nr_mac->sched_lock);
        return;
      }

      int wide_band_snr_dB = (nr_srs_bf_report.wide_band_snr >> 1) - 64;

#ifdef SRS_IND_DEBUG
      LOG_I(NR_MAC, "nr_srs_bf_report.prg_size = %i\n", nr_srs_bf_report.prg_size);
      LOG_I(NR_MAC, "nr_srs_bf_report.num_symbols = %i\n", nr_srs_bf_report.num_symbols);
      LOG_I(NR_MAC, "nr_srs_bf_report.wide_band_snr = %i (%i dB)\n", nr_srs_bf_report.wide_band_snr, wide_band_snr_dB);
      LOG_I(NR_MAC, "nr_srs_bf_report.num_reported_symbols = %i\n", nr_srs_bf_report.num_reported_symbols);
      LOG_I(NR_MAC, "nr_srs_bf_report.reported_symbol_list[0].num_prgs = %i\n", nr_srs_bf_report.reported_symbol_list[0].num_prgs);
      for (int prg_idx = 0; prg_idx < nr_srs_bf_report.reported_symbol_list[0].num_prgs; prg_idx++) {
        LOG_I(NR_MAC,
              "nr_srs_bf_report.reported_symbol_list[0].prg_list[%3i].rb_snr = %i (%i dB)\n",
              prg_idx,
              nr_srs_bf_report.reported_symbol_list[0].prg_list[prg_idx].rb_snr,
              (nr_srs_bf_report.reported_symbol_list[0].prg_list[prg_idx].rb_snr >> 1) - 64);
      }
#endif

      sprintf(stats->srs_stats, "UL-SNR %i dB", wide_band_snr_dB);
      const int ul_prbblack_SNR_threshold = nr_mac->ul_prbblack_SNR_threshold;
      uint16_t *ulprbbl = nr_mac->ulprbbl;

      uint16_t num_rbs = nr_srs_bf_report.prg_size * nr_srs_bf_report.reported_symbol_list[0].num_prgs;
      memset(ulprbbl, 0, num_rbs * sizeof(uint16_t));
      for (int rb = 0; rb < num_rbs; rb++) {
        int snr = (nr_srs_bf_report.reported_symbol_list[0].prg_list[rb / nr_srs_bf_report.prg_size].rb_snr >> 1) - 64;
        if (snr < wide_band_snr_dB - ul_prbblack_SNR_threshold) {
          ulprbbl[rb] = 0x3FFF; // all symbols taken
        }
        LOG_D(NR_MAC, "ulprbbl[%3i] = 0x%x\n", rb, ulprbbl[rb]);
      }

      break;
    }

    case NR_SRS_ResourceSet__usage_codebook: {
      nfapi_nr_srs_normalized_channel_iq_matrix_t nr_srs_channel_iq_matrix;
      unpack_nr_srs_normalized_channel_iq_matrix(report_tlv->value,
                                                 report_tlv->length,
                                                 &nr_srs_channel_iq_matrix,
                                                 sizeof(nfapi_nr_srs_normalized_channel_iq_matrix_t));

#ifdef SRS_IND_DEBUG
      LOG_I(NR_MAC, "nr_srs_channel_iq_matrix.normalized_iq_representation = %i\n", nr_srs_channel_iq_matrix.normalized_iq_representation);
      LOG_I(NR_MAC, "nr_srs_channel_iq_matrix.num_gnb_antenna_elements = %i\n", nr_srs_channel_iq_matrix.num_gnb_antenna_elements);
      LOG_I(NR_MAC, "nr_srs_channel_iq_matrix.num_ue_srs_ports = %i\n", nr_srs_channel_iq_matrix.num_ue_srs_ports);
      LOG_I(NR_MAC, "nr_srs_channel_iq_matrix.prg_size = %i\n", nr_srs_channel_iq_matrix.prg_size);
      LOG_I(NR_MAC, "nr_srs_channel_iq_matrix.num_prgs = %i\n", nr_srs_channel_iq_matrix.num_prgs);
      c16_t *channel_matrix16 = (c16_t *)nr_srs_channel_iq_matrix.channel_matrix;
      c8_t *channel_matrix8 = (c8_t *)nr_srs_channel_iq_matrix.channel_matrix;
      for (int uI = 0; uI < nr_srs_channel_iq_matrix.num_ue_srs_ports; uI++) {
        for (int gI = 0; gI < nr_srs_channel_iq_matrix.num_gnb_antenna_elements; gI++) {
          for (int pI = 0; pI < nr_srs_channel_iq_matrix.num_prgs; pI++) {
            uint16_t index = uI * nr_srs_channel_iq_matrix.num_gnb_antenna_elements * nr_srs_channel_iq_matrix.num_prgs + gI * nr_srs_channel_iq_matrix.num_prgs + pI;
            LOG_I(NR_MAC,
                  "(uI %i, gI %i, pI %i) channel_matrix --> real %i, imag %i\n",
                  uI,
                  gI,
                  pI,
                  nr_srs_channel_iq_matrix.normalized_iq_representation == 0 ? channel_matrix8[index].r : channel_matrix16[index].r,
                  nr_srs_channel_iq_matrix.normalized_iq_representation == 0 ? channel_matrix8[index].i : channel_matrix16[index].i);
          }
        }
      }
#endif

      NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
      NR_UE_UL_BWP_t *current_BWP = &UE->current_UL_BWP;
      sched_ctrl->srs_feedback.sri = NR_SRS_SRI_0;

      start_meas(&nr_mac->nr_srs_ri_computation_timer);
      nr_srs_ri_computation(nr_mac, &nr_srs_channel_iq_matrix, current_BWP, &sched_ctrl->srs_feedback.ul_ri);
      stop_meas(&nr_mac->nr_srs_ri_computation_timer);

      start_meas(&nr_mac->nr_srs_tpmi_computation_timer);
      sched_ctrl->srs_feedback.tpmi = nr_srs_tpmi_estimation(current_BWP->pusch_Config,
                                                             current_BWP->transform_precoding,
                                                             nr_srs_channel_iq_matrix.channel_matrix,
                                                             nr_srs_channel_iq_matrix.normalized_iq_representation,
                                                             nr_srs_channel_iq_matrix.num_gnb_antenna_elements,
                                                             nr_srs_channel_iq_matrix.num_ue_srs_ports,
                                                             nr_srs_channel_iq_matrix.prg_size,
                                                             nr_srs_channel_iq_matrix.num_prgs,
                                                             sched_ctrl->srs_feedback.ul_ri);
      stop_meas(&nr_mac->nr_srs_tpmi_computation_timer);

      sprintf(stats->srs_stats, "UL-RI %d, TPMI %d", sched_ctrl->srs_feedback.ul_ri + 1, sched_ctrl->srs_feedback.tpmi);

      break;
    }

    case NR_SRS_ResourceSet__usage_nonCodebook:
    case NR_SRS_ResourceSet__usage_antennaSwitching:
      LOG_W(NR_MAC, "MAC procedures for this SRS usage are not implemented yet!\n");
      break;

    default:
      AssertFatal(1 == 0, "Invalid SRS usage\n");
  }
  NR_SCHED_UNLOCK(&nr_mac->sched_lock);
}

long get_K2(NR_PUSCH_TimeDomainResourceAllocationList_t *tdaList,
            int time_domain_assignment,
            int mu,
            const NR_ServingCellConfigCommon_t *scc)
{
  /* we assume that this function is mutex-protected from outside */
  NR_PUSCH_TimeDomainResourceAllocation_t *tda = tdaList->list.array[time_domain_assignment];
  const int NTN_gNB_Koffset = get_NTN_Koffset(scc);

  if (tda->k2)
    return *tda->k2 + NTN_gNB_Koffset;
  else if (mu < 2)
    return 1 + NTN_gNB_Koffset;
  else if (mu == 2)
    return 2 + NTN_gNB_Koffset;
  else
    return 3 + NTN_gNB_Koffset;
}

/* Эффективное ограничение UL-backlog (байт) для планирования новой передачи.
 *
 * Штатно gNB выдаёт UL-гранты не больше, чем ему заявил UE по BSR
 * (estimated_ul_buffer), за вычетом уже выданного, но ещё не принятого
 * (sched_ul_bytes). При большом RTT это заставляет UL идти пачками и держит
 * утилизацию PRB ~20% даже при full-buffer у UE.
 *
 * Опции конфига gNB (mac_config, см. gnb_mac_config_t):
 *   ul_full_buffer       — окно убрано: B не ограничен (полный UL-грант каждый
 *                          слот, UL грузится как DL);
 *   ul_bsr_window_scale  — окно расширено в scale раз (ослабление, scale > 1).
 * По умолчанию (ключи отсутствуют) поведение не меняется. Возвращает значение,
 * которое передаётся в nr_find_nb_rb() как требуемый объём данных (в байтах). */
/* Обновление оценки BSR: абсолютное значение + EWMA темпа прихода.
 * Вызывается при приёме short/long BSR; не меняет поведение, пока
 * ul_bsr_age_comp выключен (поля только накапливаются). */
static void update_bsr_estimate(NR_UE_sched_ctrl_t *sched_ctrl,
                                uint32_t new_buffer, uint64_t slot,
                                uint64_t useful_bytes)
{
  const double alpha = 0.2;
  if (sched_ctrl->have_bsr && slot > sched_ctrl->last_bsr_slot) {
    const double dt = (double)(slot - sched_ctrl->last_bsr_slot);
    /* Темп прихода оцениваем по фактически принятым полезным UL-байтам:
     * разность BSR ненадёжна (буфер одновременно опустошается передачей). */
    const double delta = (useful_bytes >= sched_ctrl->last_bsr_useful_bytes)
                             ? (double)(useful_bytes - sched_ctrl->last_bsr_useful_bytes)
                             : 0.0;
    const double rate = delta / dt; /* байт/слот */
    sched_ctrl->bsr_rate_ewma = (sched_ctrl->bsr_rate_ewma > 0.0)
                                    ? (1.0 - alpha) * sched_ctrl->bsr_rate_ewma + alpha * rate
                                    : rate;
  }
  sched_ctrl->last_bsr_value = new_buffer;
  sched_ctrl->last_bsr_slot = slot;
  sched_ctrl->last_bsr_useful_bytes = useful_bytes;
  sched_ctrl->have_bsr = true;
}

static int ul_effective_backlog(const nr_mac_gnb_t *nr_mac,
                                NR_UE_sched_ctrl_t *sched_ctrl,
                                uint64_t now_slot)
{
  const gnb_mac_config_t *cfg = nr_mac->mac_config;
  /* Reset the diagnostic watermark only when a simulation is restarted. */
  if (now_slot < sched_ctrl->ul_pred_log_slot)
    sched_ctrl->ul_pred_log_slot = 0;
  if (cfg && cfg->ul_full_buffer) {
    const uint64_t log_period = (uint64_t)nr_mac->frame_structure.numb_slots_frame * 100;
    if (log_period > 0 && now_slot >= sched_ctrl->ul_pred_log_slot + log_period) {
      sched_ctrl->ul_pred_log_slot = now_slot;
      LOG_I(NR_MAC,
            "[UL full] slot=%llu granted=%llu useful=%llu waste=%.1f%%\n",
            (unsigned long long)now_slot,
            (unsigned long long)sched_ctrl->ul_granted_bytes,
            (unsigned long long)sched_ctrl->ul_useful_bytes,
            sched_ctrl->ul_granted_bytes > 0
                ? 100.0 * (1.0 - (double)sched_ctrl->ul_useful_bytes /
                                     (double)sched_ctrl->ul_granted_bytes)
                : 0.0);
    }
    return INT32_MAX; /* окно убрано: всегда "есть данные" под полный грант */
  }

  const double scale = (cfg && cfg->ul_bsr_window_scale > 0.0)
                           ? cfg->ul_bsr_window_scale : 1.0;
  double b = (double)sched_ctrl->estimated_ul_buffer * scale -
             (double)sched_ctrl->sched_ul_bytes;

  /* Возраст BSR — от физического слота приёма до текущего решения. */
  double age = 0.0;
  if (sched_ctrl->have_bsr && now_slot >= sched_ctrl->last_bsr_slot) {
    age = (double)(now_slot - sched_ctrl->last_bsr_slot);
    if (age > 1.0e6)
      age = 1.0e6;
  }
  sched_ctrl->bsr_age_slots = age;

  if (cfg && cfg->ul_pred_grant_mode) {
    /* DAAG: прогноз объёма на горизонте RTT, а не компенсация возраста BSR.
     * B_bsr — снимок на момент последнего отчёта, поэтому сначала вычитаем
     * всё, что уже принято с этого момента (served). Ожидаемые новые приходы
     * lambda*H не складываем с BSR, а берём max: иначе BSR и поток
     * учитываются дважды и получается пере-грант. */
    double served = 0.0;
    if (sched_ctrl->have_bsr &&
        sched_ctrl->ul_useful_bytes >= sched_ctrl->last_bsr_useful_bytes)
      served = (double)(sched_ctrl->ul_useful_bytes -
                        sched_ctrl->last_bsr_useful_bytes);

    /* estimated_ul_buffer уже уменьшается в nr_process_mac_pdu() на каждый
     * принятый байт. Поэтому это текущий остаток очереди, а не снимок BSR:
     * повторно вычитать served нельзя (иначе объём вычитается дважды). */
    double bsr_rem = (double)sched_ctrl->estimated_ul_buffer * scale;
    if (bsr_rem < 0.0)
      bsr_rem = 0.0;

    /* H_rtt: один RTT = 2 * односторонняя задержка; множитель — из конфига. */
    double h_rtt = 0.0;
    if (nr_mac->cellSpecificKoffset_slots > 0) {
      h_rtt = (double)nr_mac->cellSpecificKoffset_slots;  /* RTT (по стандарту) */
      if (cfg->ul_pred_horizon_rtt > 0.0)
        h_rtt *= cfg->ul_pred_horizon_rtt;
    }
    double lambda = sched_ctrl->have_ul_rate ? sched_ctrl->ul_rate_ewma : 0.0;
    if (lambda < 0.0)
      lambda = 0.0;

    /* Не складываем BSR и λH: если в очереди уже больше, чем ожидается за
     * RTT, добавка только раздувает грант. Предвыделяем МАКСИМУМ из
     * «остаток BSR» и «ожидаемые новые приходы», а не сумму. */
    const double pred_arrivals = lambda * h_rtt;
    const double demand = (bsr_rem > pred_arrivals) ? bsr_rem : pred_arrivals;
    b = demand - (double)sched_ctrl->sched_ul_bytes +
        cfg->ul_pred_margin_bytes;

    sched_ctrl->ul_pred_served_bytes = served;
    sched_ctrl->ul_pred_h_slots = h_rtt;
    sched_ctrl->ul_pred_lambda = lambda;
    sched_ctrl->ul_pred_bhat_bytes = b;

    /* Диагностика: раз в секунду на UE. Помогает отличить «прогноз не
     * включился» от «прогноз дал тот же объём, что и BSR». */
    const uint64_t log_period = (uint64_t)nr_mac->frame_structure.numb_slots_frame * 100;
    if (log_period > 0 && now_slot >= sched_ctrl->ul_pred_log_slot + log_period) {
      sched_ctrl->ul_pred_log_slot = now_slot;
      LOG_I(NR_MAC,
            "[DAAG] slot=%llu B_bsr=%d served=%.0f B rem=%.0f lambda=%.2f B/sl "
            "H=%.0f sl pred_arr=%.0f inflight=%d margin=%.0f B_eff=%.0f "
            "granted=%llu useful=%llu waste=%.1f%%\n",
            (unsigned long long)now_slot,
            sched_ctrl->estimated_ul_buffer,
            served, bsr_rem, lambda, h_rtt, lambda * h_rtt,
            sched_ctrl->sched_ul_bytes,
            cfg->ul_pred_margin_bytes, b,
            (unsigned long long)sched_ctrl->ul_granted_bytes,
            (unsigned long long)sched_ctrl->ul_useful_bytes,
            sched_ctrl->ul_granted_bytes > 0
                ? 100.0 * (1.0 - (double)sched_ctrl->ul_useful_bytes /
                                     (double)sched_ctrl->ul_granted_bytes)
                : 0.0);
    }
  } else if (cfg && cfg->ul_bsr_age_comp && sched_ctrl->have_bsr) {
    double age_eff = age;
    if (cfg->ul_bsr_age_max_slots > 0 &&
        age_eff > (double)cfg->ul_bsr_age_max_slots)
      age_eff = (double)cfg->ul_bsr_age_max_slots;
    /* Темп берём из фактического полезного UL-потока (ul_rate_ewma), а не из
     * разности BSR: буфер между отчётами опустошается передачей. */
    b = (double)sched_ctrl->estimated_ul_buffer +
        sched_ctrl->ul_rate_ewma * age_eff -
        (double)sched_ctrl->sched_ul_bytes +
        cfg->ul_bsr_margin_bytes;
  }
  if (b < 0.0)
    b = 0.0;
  if (b > (double)INT32_MAX)
    b = (double)INT32_MAX;
  sched_ctrl->bsr_bhat_bytes = b;

  /* Контрольная диагностика для legacy: те же честные счётчики granted/useful,
   * что и у DAAG, чтобы сравнивать не «TP UL» (это выданное), а полезное. */
  if (cfg && !cfg->ul_pred_grant_mode) {
    const uint64_t log_period = (uint64_t)nr_mac->frame_structure.numb_slots_frame * 100;
    if (log_period > 0 && now_slot >= sched_ctrl->ul_pred_log_slot + log_period) {
      sched_ctrl->ul_pred_log_slot = now_slot;
      LOG_I(NR_MAC,
            "[UL legacy] slot=%llu B_bsr=%d inflight=%d B_eff=%.0f "
            "granted=%llu useful=%llu waste=%.1f%%\n",
            (unsigned long long)now_slot,
            sched_ctrl->estimated_ul_buffer,
            sched_ctrl->sched_ul_bytes, b,
            (unsigned long long)sched_ctrl->ul_granted_bytes,
            (unsigned long long)sched_ctrl->ul_useful_bytes,
            sched_ctrl->ul_granted_bytes > 0
                ? 100.0 * (1.0 - (double)sched_ctrl->ul_useful_bytes /
                                     (double)sched_ctrl->ul_granted_bytes)
                : 0.0);
    }
  }
  return (int)b;
}

static bool nr_UE_is_to_be_scheduled(const frame_structure_t *fs,
                                     NR_UE_info_t *UE,
                                     frame_t frame,
                                     slot_t slot,
                                     uint32_t ulsch_max_frame_inactivity,
                                     bool ul_full_buffer)
{
  const int n = fs->numb_slots_frame;
  const int now = frame * n + slot;

  const NR_UE_sched_ctrl_t *sched_ctrl =&UE->UE_sched_ctrl;
  /**
   * Force the default transmission in a full slot as early
   * as possible in the UL portion of TDD period (last_ul_slot) */
  int num_slots_per_period = fs->numb_slots_period;
  int last_ul_slot = fs->frame_type == TDD ? get_first_ul_slot(fs, false) : sched_ctrl->last_ul_slot;
  const int last_ul_sched = sched_ctrl->last_ul_frame * n + last_ul_slot;
  const int diff = (now - last_ul_sched + 1024 * n) % (1024 * n);
  /* UE is to be scheduled if
   * (1) we think the UE has more bytes awaiting than what we scheduled
   *     (или окно убрано: ul_full_buffer)
   * (2) there is a scheduling request
   * (3) or we did not schedule it in more than 10 frames */
  const bool has_data = ul_full_buffer ||
                        sched_ctrl->estimated_ul_buffer > sched_ctrl->sched_ul_bytes;
  const bool high_inactivity = diff >= (ulsch_max_frame_inactivity > 0 ? ulsch_max_frame_inactivity * n : num_slots_per_period);
  LOG_D(NR_MAC,
        "%4d.%2d UL inactivity %d slots has_data %d SR %d\n",
        frame,
        slot,
        diff,
        has_data,
        sched_ctrl->SR);
  return has_data || sched_ctrl->SR || high_inactivity;
}

static void update_ul_ue_R_Qm(int mcs, int mcs_table, const NR_PUSCH_Config_t *pusch_Config, uint16_t *R, uint8_t *Qm)
{
  *R = nr_get_code_rate_ul(mcs, mcs_table);
  *Qm = nr_get_Qm_ul(mcs, mcs_table);

  if (pusch_Config && pusch_Config->tp_pi2BPSK && ((mcs_table == 3 && mcs < 2) || (mcs_table == 4 && mcs < 6))) {
    *R >>= 1;
    *Qm <<= 1;
  }
}

static void nr_ue_max_mcs_min_rb(int mu,
                                 int ph_limit,
                                 NR_sched_pusch_t *sched_pusch,
                                 NR_UE_UL_BWP_t *ul_bwp,
                                 uint16_t minRb,
                                 uint32_t tbs,
                                 uint16_t *Rb,
                                 uint8_t *mcs)
{
  AssertFatal(*Rb >= minRb, "illegal Rb %d < minRb %d\n", *Rb, minRb);
  AssertFatal(*mcs >= 0 && *mcs <= 28, "illegal MCS %d\n", *mcs);

  int tbs_bits = tbs << 3;
  uint16_t R;
  uint8_t Qm;
  update_ul_ue_R_Qm(*mcs, ul_bwp->mcs_table, ul_bwp->pusch_Config, &R, &Qm);

  long *deltaMCS = ul_bwp->pusch_Config ? ul_bwp->pusch_Config->pusch_PowerControl->deltaMCS : NULL;
  tbs_bits = nr_compute_tbs(Qm, R, *Rb,
                              sched_pusch->tda_info.nrOfSymbols,
                              sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                              0, // nb_rb_oh
                              0,
                              sched_pusch->nrOfLayers);

  int tx_power = compute_ph_factor(mu,
                                   tbs_bits,
                                   *Rb,
                                   sched_pusch->nrOfLayers,
                                   sched_pusch->tda_info.nrOfSymbols,
                                   sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                                   deltaMCS,
                                   true);

  while (ph_limit < tx_power && *Rb > minRb) {
    (*Rb)--;
    tbs_bits = nr_compute_tbs(Qm, R, *Rb,
                              sched_pusch->tda_info.nrOfSymbols,
                              sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                              0, // nb_rb_oh
                              0,
                              sched_pusch->nrOfLayers);
    tx_power = compute_ph_factor(mu,
                                 tbs_bits,
                                 *Rb,
                                 sched_pusch->nrOfLayers,
                                 sched_pusch->tda_info.nrOfSymbols,
                                 sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                                 deltaMCS,
                                 true);
    LOG_D(NR_MAC, "Checking %d RBs, MCS %d, ph_limit %d, tx_power %d\n",*Rb,*mcs,ph_limit,tx_power);
  }

  while (ph_limit < tx_power && *mcs > 0) {
    (*mcs)--;
    update_ul_ue_R_Qm(*mcs, ul_bwp->mcs_table, ul_bwp->pusch_Config, &R, &Qm);
    tbs_bits = nr_compute_tbs(Qm, R, *Rb,
                              sched_pusch->tda_info.nrOfSymbols,
                              sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                              0, // nb_rb_oh
                              0,
                              sched_pusch->nrOfLayers);
    tx_power = compute_ph_factor(mu,
                                 tbs_bits,
                                 *Rb,
                                 sched_pusch->nrOfLayers,
                                 sched_pusch->tda_info.nrOfSymbols,
                                 sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                                 deltaMCS,
                                 true);
    LOG_D(NR_MAC, "Checking %d RBs, MCS %d, ph_limit %d, tx_power %d\n",*Rb,*mcs,ph_limit,tx_power);
  }

  if (ph_limit < tx_power)
    LOG_D(NR_MAC, "Normalized power %d based on current resources (RBs %d, MCS %d) exceed reported PHR %d (normalized value)\n",
          tx_power, *Rb, *mcs, ph_limit);
}

static bool allocate_ul_retransmission(nr_mac_gnb_t *nr_mac,
				       frame_t frame,
				       slot_t slot,
				       uint16_t *rballoc_mask,
				       int *n_rb_sched,
				       int dci_beam_idx,
				       NR_UE_info_t* UE,
				       int harq_pid,
				       const NR_ServingCellConfigCommon_t *scc,
				       const int tda)
{
  NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
  NR_sched_pusch_t *retInfo = &sched_ctrl->ul_harq_processes[harq_pid].sched_pusch;
  NR_UE_UL_BWP_t *ul_bwp = &UE->current_UL_BWP;

  int rbStart = 0; // wrt BWP start
  bwp_info_t bwp_info = get_pusch_bwp_start_size(UE);
  const uint32_t bwpSize = bwp_info.bwpSize;
  const uint32_t bwpStart = bwp_info.bwpStart;
  const uint8_t nrOfLayers = retInfo->nrOfLayers;
  LOG_D(NR_MAC,"retInfo->time_domain_allocation = %d, tda = %d\n", retInfo->time_domain_allocation, tda);
  LOG_D(NR_MAC,"tbs %d\n",retInfo->tb_size);
  NR_tda_info_t tda_info = get_ul_tda_info(ul_bwp,
                                           sched_ctrl->coreset->controlResourceSetId,
                                           sched_ctrl->search_space->searchSpaceType->present,
                                           TYPE_C_RNTI_,
                                           tda);
  if (!tda_info.valid_tda)
    return false;

  bool reuse_old_tda = (retInfo->tda_info.startSymbolIndex == tda_info.startSymbolIndex) && (retInfo->tda_info.nrOfSymbols <= tda_info.nrOfSymbols);
  if (reuse_old_tda && nrOfLayers == retInfo->nrOfLayers) {
    /* Check the resource is enough for retransmission */
    const uint16_t slbitmap = SL_to_bitmap(retInfo->tda_info.startSymbolIndex, retInfo->tda_info.nrOfSymbols);
    while (rbStart < bwpSize && (rballoc_mask[rbStart + bwpStart] & slbitmap))
      rbStart++;
    if (rbStart + retInfo->rbSize > bwpSize) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] could not allocate UL retransmission: no resources (rbStart %d, retInfo->rbSize %d, bwpSize %d) \n",
            UE->rnti,
            frame,
            slot,
            rbStart,
            retInfo->rbSize,
            bwpSize);
      return false;
    }
    LOG_D(NR_MAC, "Retransmission keeping TDA %d and TBS %d\n", tda, retInfo->tb_size);
  } else {
    NR_pusch_dmrs_t dmrs_info = get_ul_dmrs_params(scc, ul_bwp, &tda_info, nrOfLayers);
    /* the retransmission will use a different time domain allocation, check
     * that we have enough resources */
    const uint16_t slbitmap = SL_to_bitmap(tda_info.startSymbolIndex, tda_info.nrOfSymbols);
    while (rbStart < bwpSize && (rballoc_mask[rbStart + bwpStart] & slbitmap))
      rbStart++;
    int rbSize = 0;
    while (rbStart + rbSize < bwpSize && !(rballoc_mask[rbStart + bwpStart + rbSize] & slbitmap))
      rbSize++;
    uint32_t new_tbs;
    uint16_t new_rbSize;
    bool success = nr_find_nb_rb(retInfo->Qm,
                                 retInfo->R,
                                 UE->current_UL_BWP.transform_precoding,
                                 nrOfLayers,
                                 tda_info.nrOfSymbols,
                                 dmrs_info.N_PRB_DMRS * dmrs_info.num_dmrs_symb,
                                 retInfo->tb_size,
                                 1, /* minimum of 1RB: need to find exact TBS, don't preclude any number */
                                 rbSize,
                                 &new_tbs,
                                 &new_rbSize);
    if (!success || new_tbs != retInfo->tb_size) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] allocation of UL retransmission failed: new TBsize %d of new TDA does not match old TBS %d \n",
            UE->rnti,
            frame,
            slot,
            new_tbs,
            retInfo->tb_size);
      return false; /* the maximum TBsize we might have is smaller than what we need */
    }
    LOG_D(NR_MAC, "Retransmission with TDA %d->%d and TBS %d -> %d\n", retInfo->time_domain_allocation, tda, retInfo->tb_size, new_tbs);
    /* we can allocate it. Overwrite the time_domain_allocation, the number
     * of RBs, and the new TB size. The rest is done below */
    retInfo->tb_size = new_tbs;
    retInfo->rbSize = new_rbSize;
    retInfo->time_domain_allocation = tda;
    retInfo->dmrs_info = dmrs_info;
    retInfo->tda_info = tda_info;
  }

  /* Find a free CCE */
  int CCEIndex = get_cce_index(nr_mac, 0,
                               slot,
                               UE->rnti,
                               &sched_ctrl->aggregation_level,
                               dci_beam_idx,
                               sched_ctrl->search_space,
                               sched_ctrl->coreset,
                               &sched_ctrl->sched_pdcch,
                               false,
                               sched_ctrl->pdcch_cl_adjust);
  if (CCEIndex<0) {
    LOG_D(NR_MAC, "[UE %04x][%4d.%2d] no free CCE for retransmission UL DCI UE\n", UE->rnti, frame, slot);
    return false;
  }

  sched_ctrl->cce_index = CCEIndex;
  fill_pdcch_vrb_map(nr_mac, UE->UE_CC_id, &sched_ctrl->sched_pdcch,
                     CCEIndex, sched_ctrl->aggregation_level, dci_beam_idx, UE->rnti, slot);
  int slots_frame = nr_mac->frame_structure.numb_slots_frame;
  retInfo->frame = (frame + (slot + tda_info.k2 + get_NTN_Koffset(scc)) / slots_frame) % MAX_FRAME_NUMBER;
  retInfo->slot = (slot + tda_info.k2 + get_NTN_Koffset(scc)) % slots_frame;
  /* Get previous PSUCH field info */
  sched_ctrl->sched_pusch = *retInfo;
  NR_sched_pusch_t *sched_pusch = &sched_ctrl->sched_pusch;

  LOG_D(NR_MAC,
        "%4d.%2d Allocate UL retransmission RNTI %04x sched %4d.%2d (%d RBs)\n",
        frame,
        slot,
        UE->rnti,
        sched_pusch->frame,
        sched_pusch->slot,
        sched_pusch->rbSize);

  sched_pusch->bwp_info = bwp_info;
  sched_pusch->rbStart = rbStart;
  /* no need to recompute the TBS, it will be the same */

  /* Mark the corresponding RBs as used */
  n_rb_sched -= sched_pusch->rbSize;
  for (int rb = 0; rb < sched_ctrl->sched_pusch.rbSize; rb++)
    rballoc_mask[rb + sched_ctrl->sched_pusch.rbStart + bwpStart] |= SL_to_bitmap(sched_pusch->tda_info.startSymbolIndex, sched_pusch->tda_info.nrOfSymbols);
  fill_resourceGridData(&nr_mac->resourceGridData, 0, CHANNEL_PUSCH, UE->rnti, bwpStart + sched_ctrl->sched_pusch.rbStart, sched_ctrl->sched_pusch.rbSize, sched_pusch->tda_info.startSymbolIndex, sched_pusch->tda_info.nrOfSymbols,
                        ul_buffer_index(sched_pusch->frame, sched_pusch->slot,
                                        nr_mac->frame_structure.numb_slots_frame,
                                        nr_mac->vrb_map_UL_size));
  nr_mac->counters.nof_pusch_scheduled++;
  return true;
}

static uint32_t ul_pf_tbs[5][29]; // pre-computed, approximate TBS values for PF coefficient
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
  /* NaN (coef = 0/0) считаем наименьшим, чтобы он не "размазывал" порядок */
  const bool na = (fa != fa);
  const bool nb = (fb != fb);
  if (na && nb)
    return 0;
  if (na)
    return 1;
  if (nb)
    return -1;
  /* убывание: первыми обслуживаем UE с наибольшим коэффициентом PF.
   * Правильный 3-way компаратор: предыдущий `return a < b;` нарушал контракт qsort. */
  return (fa < fb) - (fa > fb);
}

static void pf_ul(nr_mac_gnb_t *nr_mac,
                  frame_t frame,
                  int slot,
                  frame_t sched_frame,
                  int sched_slot,
                  NR_UE_info_t *UE_list[],
                  int max_num_ue,
                  int num_beams,
                  int n_rb_sched[num_beams])
{
  NR_ServingCellConfigCommon_t *scc = nr_mac->common_channels[0].ServingCellConfigCommon;
  int CC_id = 0;
  int slots_per_frame = nr_mac->frame_structure.numb_slots_frame;
  const int min_rb = nr_mac->min_grant_prb;
  /* Окно "BSR vs уже выданное" снято/ослаблено конфигом (см.
   * ul_effective_backlog / gnb_mac_config_t): UL грузится как DL full buffer. */
  const bool ul_full_buffer = nr_mac->mac_config && nr_mac->mac_config->ul_full_buffer;
  /* Внутрисотовый планировщик UE (mac_config.ue_sched_policy, task A5):
   * pf — дефолт и прежнее поведение; остальные ветки включаются только
   * не-дефолтным ключом (нужен и при списании drr-дефицита после гранта). */
  const int ue_pol = nr_mac->mac_config ? nr_mac->mac_config->ue_sched_policy
                                        : NR_UE_SCHED_PF;
  // UEs that could be scheduled
  UEsched_t UE_sched[MAX_MOBILES_PER_GNB + 1] = {0};
  int remainUEs[num_beams];
  /* См. pf_dl: полоса/бюджет RB — на луч/CC, поэтому и очередь считаем по
   * лучу, а не по всем UE gNB (иначе UL-гранты режутся в num_cc раз). */
  int queued_per_beam[MAX_NUM_BEAM_PERIODS] = {0};
  int sched_cap_per_beam[MAX_NUM_BEAM_PERIODS] = {0};
  for (int i = 0; i < num_beams; i++) {
    remainUEs[i] = max_num_ue;
    sched_cap_per_beam[i] = max_num_ue;
  }
  int curUE = 0;

  /* Loop UE_list to calculate throughput and coeff */
  UE_iterator(UE_list, UE) {

    NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;
    nr_mac_d2_ul_event(UE->uid, 8);   /* D2: UE дошёл до цикла pf_ul */
    if (sched_ctrl->ul_failure) {
      nr_mac_d2_ul_event(UE->uid, 6);   /* D2: ul_failure */
      continue;
    }
    if (!nr_beam_hop_active(nr_mac, UE->UE_beam_index, sched_frame, sched_slot, slots_per_frame)) {
      nr_mac_d2_ul_event(UE->uid, 7);   /* D2: beam hop active */
      continue;
    }
        /* UL следует за DL-выбором (FDD, единственный режим): UL-луч в слоте s
     * повторяет DL-выбор из слота s − K (K = cellSpecificKoffset_r17). Цель
     * PUSCH s = t + k2 + K, поэтому UL-луч в s копирует DL-выбор из t + k2.
     * Если t + k2 лежит в ТЕКУЩЕЙ DL-фазе, выбор уже сделан (rt-кэш) и пара
     * DCI→PUSCH выполнима для той же соты, что прошла DL-гейт; если цель
     * уходит в будущую фазу, выбор ещё неизвестен — грант не выдаём (хвост k2
     * на границе фазы, ~10 %). DL-гейт обязателен в любом случае: UE должно
     * принять UL-DCI по нисходящему лучу. */
    if (!nr_cell_hop_active(nr_mac, UE->UE_beam_index, UE->UE_cell_index, frame, slot, slots_per_frame)) {
      nr_mac_d2_ul_event(UE->uid, 0);   /* D2: луч не на соте UE сейчас */
      continue;
    }
    const uint64_t now_abs_slot =
        nr_sched_now_abs_slot(
          nr_mac->beam_info.cell_hop_abs_slot, nr_mac->beam_info.cell_hop_clock_valid,
          frame, slot, slots_per_frame);
    const uint64_t target_abs_slot = nr_sfn_slot_to_absolute(
      now_abs_slot, nr_mac->beam_info.cell_hop_clock_valid,
      sched_frame, sched_slot, slots_per_frame);
    /* s − Koffset = t + k2: вычесть K из целевого слота. */
    const int koff_ms = nr_mac->mac_config->cellSpecificKoffset_r17;
    const int k2_slots = (nr_mac->mac_config->pusch_k2_slots > 0)
                             ? nr_mac->mac_config->pusch_k2_slots : 6;
    const int koff_slots = (slots_per_frame / 10) * koff_ms + k2_slots;
    if (nr_mac->beam_info.cell_hop_enabled) {
      const uint64_t back_slot = (target_abs_slot > (uint64_t)koff_slots)
                                     ? target_abs_slot - (uint64_t)koff_slots
                                     : 0;
      if (nr_mac->beam_info.cell_hop_period_slots <= 0) {
        /* Обход сот ВКЛЮЧЁН, но период не задан: без периода гейт согласования
         * неприменим и деление на ноль недопустимо. */
        LOG_E(NR_MAC, "[UL-GATE] period<=0 enabled=%d n_phases=%d mc_period=%d\n",
              nr_mac->beam_info.cell_hop_enabled, nr_mac->beam_info.cell_hop_n_phases,
              nr_mac->mac_config ? nr_mac->mac_config->cell_hop_period_slots : -1);
        continue;
      }
      const int s_back = (int)(back_slot % (uint64_t)nr_mac->beam_info.cell_hop_period_slots);
      int p_back = 0, s0 = s_back;
      for (; p_back < nr_mac->beam_info.cell_hop_n_phases; p_back++) {
        if (s0 < nr_mac->beam_info.cell_hop_phase_slots[p_back])
          break;
        s0 -= nr_mac->beam_info.cell_hop_phase_slots[p_back];
      }
      bool ul_target_ok = false;
      if (p_back < nr_mac->beam_info.cell_hop_n_phases) {
        if (nr_mac->mac_config->cell_hop_policy == 0) {
          /* schedule: выбор = расписание, известен для любой фазы */
          ul_target_ok = (nr_mac->beam_info.cell_hop_cells[p_back][UE->UE_beam_index] ==
                          UE->UE_cell_index);
        } else if (p_back == nr_mac->beam_info.cell_hop_rt_phase) {
          /* та же фаза, что и сейчас: DL-гейт уже доказал, что сота совпадает */
          ul_target_ok = true;
        }
      }
      if (!ul_target_ok) {
        nr_mac_d2_ul_event(UE->uid, 1);   /* D2: луч не на соте UE в слоте PUSCH */
        continue;
      }
    }


    /* EWMA фактического темпа прихода UL: (принятые полезные байты)/слот.
     * Нужен для age-aware BSR; обновляется на каждом вызове pf_ul, поэтому
     * не зависит от редкого периода BSR. */
    {
      const uint64_t now_rate =
          nr_sched_now_abs_slot(
          nr_mac->beam_info.cell_hop_abs_slot, nr_mac->beam_info.cell_hop_clock_valid,
          frame, slot, slots_per_frame);
      if (sched_ctrl->have_ul_rate && now_rate > sched_ctrl->last_ul_rate_slot) {
        const double dt = (double)(now_rate - sched_ctrl->last_ul_rate_slot);
        const double delta = (sched_ctrl->ul_useful_bytes >= sched_ctrl->last_ul_rate_bytes)
                                 ? (double)(sched_ctrl->ul_useful_bytes - sched_ctrl->last_ul_rate_bytes)
                                 : 0.0;
        const double rate = delta / dt;
        /* В DAAG окно оценки задаётся ul_pred_rate_tau_ms (для Пуассона
         * 0.5-2 с). Без DAAG сохраняем историческое окно ~125 мс. */
        double alpha = 0.001;
        const gnb_mac_config_t *rcfg = nr_mac->mac_config;
        if (rcfg && rcfg->ul_pred_grant_mode && rcfg->ul_pred_rate_tau_ms > 0.0) {
          const double slots_per_s = (double)slots_per_frame * 100.0;
          const double tau_slots = rcfg->ul_pred_rate_tau_ms * slots_per_s / 1000.0;
          if (tau_slots > 0.0) {
            alpha = 1.0 - exp(-dt / tau_slots);
            if (alpha < 1.0e-6)
              alpha = 1.0e-6;
            if (alpha > 1.0)
              alpha = 1.0;
          }
        }
        sched_ctrl->ul_rate_ewma = (sched_ctrl->ul_rate_ewma > 0.0)
                                       ? (1.0 - alpha) * sched_ctrl->ul_rate_ewma + alpha * rate
                                       : rate;
      }
      sched_ctrl->last_ul_rate_slot = now_rate;
      sched_ctrl->last_ul_rate_bytes = sched_ctrl->ul_useful_bytes;
      sched_ctrl->have_ul_rate = true;
    }

    /* --- Проактивный минимальный UL-грант (см. gnb_mac_config_t) -------------
     * В NTN первый байт всплеска ждёт «данные -> SR/BSR -> грант», а это
     * порядка RTT. Здесь планировщик сам выдаёт малый
     * грант, когда вероятность активности UE высока, а доля пустых грантов
     * удерживается онлайн-корректором порога на цель w* ((27)-(30)).
     * Всё состояние — несколько целых счётчиков на UE, никаких аллокаций;
     * функция выключена по умолчанию (ul_min_grant_mode = 0). */
    const gnb_mac_config_t *umc = nr_mac->mac_config;
    if (umc && umc->ul_min_grant_mode > 0) {
      /* ДЕЙСТВУЮЩЕЕ время — ФИЗИЧЕСКИЙ слот (frame, slot), а не целевой
       * (sched_frame, sched_slot): целевой слот «прыгает» по K2, из-за чего
       * условие периода `now > last && now - last >= T_min` выполнялось в ~10
       * раз чаще и минимальные гранты выдавались чаще настройки (проверено:
       * T_min = 40 слотов давал ≈2000 грантов/с на UE вместо ≈200). Все
       * временные метки решения (период, дедлайн вердикта) — по физическому
       * слоту; для самого распределения ресурса по-прежнему используется
       * sched_frame/sched_slot. */
      const uint64_t now_min =
          nr_sched_now_abs_slot(
          nr_mac->beam_info.cell_hop_abs_slot, nr_mac->beam_info.cell_hop_clock_valid,
          frame, slot, slots_per_frame);

      /* (1) Наблюдение активности: пришли полезные UL-байты (данные/BSR). */
      const bool got_useful = sched_ctrl->ul_useful_bytes > sched_ctrl->ul_useful_seen;
      sched_ctrl->ul_useful_seen = sched_ctrl->ul_useful_bytes;
      const bool act_obs = got_useful || sched_ctrl->estimated_ul_buffer > 0;
      if (got_useful) {
        sched_ctrl->act_last_useful_slot = now_min;
      }
      if (act_obs != sched_ctrl->act_on) {
        if (act_obs)
          sched_ctrl->act_N01++;
        else
          sched_ctrl->act_N10++;
        sched_ctrl->act_on = act_obs;
        sched_ctrl->act_last_change_slot = now_min;
      }
      if (act_obs)
        sched_ctrl->act_N1++;
      else
        sched_ctrl->act_N0++;

      /* (2) Вердикт по ранее выданному минимальному гранту. Полезность
       * отмечается только при принятии SDU в назначенном PUSCH-слоте.
       * Пустые (и только они) двигают порог: theta += eta*(waste - w*). */
      if (sched_ctrl->min_grant_verdict_slot &&
          now_min >= sched_ctrl->min_grant_verdict_slot) {
        if (!sched_ctrl->min_grant_is_status_only) {
          const double waste = sched_ctrl->min_grant_useful ? 0.0 : 1.0;
          sched_ctrl->pro_th_theta += umc->ul_proactive_eta * (waste - umc->ul_proactive_w_target);
          if (sched_ctrl->pro_th_theta > 6.0)
            sched_ctrl->pro_th_theta = 6.0;
          if (sched_ctrl->pro_th_theta < -6.0)
            sched_ctrl->pro_th_theta = -6.0;
          if (sched_ctrl->min_grant_useful)
            sched_ctrl->pro_grants_useful++;
          else
            sched_ctrl->pro_grants_waste++;
        }
        sched_ctrl->min_grant_verdict_slot = 0;
      }

      /* (3) Решение: выдавать ли минимальный грант в этом слоте. */
      const uint64_t prd = (umc->ul_min_grant_prd > 0)
                               ? (uint64_t)umc->ul_min_grant_prd : 1;
      /* due: слот решения. Условие строго по возрастанию номера слота — иначе
       * при перестановке (frame,slot) разных sub-slot-планирований решение
       * срабатывало по несколько раз за период и счётчики раздувались. */
      const bool due = (sched_ctrl->min_grant_last_slot == 0) ||
                       (now_min > sched_ctrl->min_grant_last_slot &&
                        now_min - sched_ctrl->min_grant_last_slot >= prd);
      if (due) {
        /* Режим 2: STATUS-минимум для UE с активным DL-потоком — канал
         * обратной связи RLC (иначе STATUS не получает UL-грант вовремя и
         * таймерные повторы t-PollRetransmit уводят UE в RLF). Прогноз не нужен. */
        const bool status_only = (umc->ul_min_grant_mode == 2) &&
                                 (sched_ctrl->num_total_bytes > 0);
        bool want = status_only;
        if (!status_only) {
          /* Прогноз активности (28): p_on = pi + (a - pi)*(1-alpha-beta)^tau.
           * alpha, beta — оценки переходов по наблюдениям gNB, tau — горизонт
           * до следующего возможного гранта (период). */
          const double n0 = (double)sched_ctrl->act_N0 + 1.0;
          const double n1 = (double)sched_ctrl->act_N1 + 1.0;
          const double al = (double)sched_ctrl->act_N01 / n0;
          const double be = (double)sched_ctrl->act_N10 / n1;
          double rr = 1.0 - al - be;
          if (rr < 0.0) rr = 0.0;
          if (rr > 1.0) rr = 1.0;
          const double pi = (al + be > 0.0) ? al / (al + be) : 0.5;
          const double a = sched_ctrl->act_on ? 1.0 : 0.0;
          const double p_on = pi + (a - pi) * pow(rr, (double)prd);
          const double p_th = 1.0 / (1.0 + exp(-sched_ctrl->pro_th_theta));
          want = (p_on >= p_th);
          if (!want)
            sched_ctrl->pro_skip_low_p++;
        }

        if (want) {
          /* Флаг потребляется ниже: UE попадает в список кандидатов даже при
           * BSR = 0 (иначе грант не выдать), а размер получается либо
           * nr_mac->min_grant_prb, либо адаптивным soft-CG объёмом. */
          sched_ctrl->min_grant_pending = true;
          sched_ctrl->min_grant_is_status_only = status_only;
          sched_ctrl->min_grant_last_slot = now_min;
          sched_ctrl->min_grant_bytes = 0;
          if (!status_only && umc->ul_min_grant_adaptive) {
            /* Soft CG: ожидаемый приход за период T_min. Это не RTT-горизонт
             * DAAG, а объём одного периодического гранта; при on/off он
             * покрывает первый пакет после OFF, если p_on выше порога. */
            const double pred = sched_ctrl->ul_rate_ewma * (double)prd;
            if (pred > 0.0 && pred < 4.0e6)
              sched_ctrl->min_grant_bytes = (int)pred;
          }
          /* verdict_slot/useful выставляются в момент ФАКТИЧЕСКОЙ выдачи
           * (ветка «B == 0 && do_sched» ниже), иначе вердикт мог бы считаться по
           * гранту, который не удалось разместить. */
        }
      }
    }

    LOG_D(NR_MAC,"pf_ul: preparing UL scheduling for UE %04x\n",UE->rnti);
    NR_UE_UL_BWP_t *current_BWP = &UE->current_UL_BWP;

    NR_sched_pusch_t *sched_pusch = &sched_ctrl->sched_pusch;
    const NR_mac_dir_stats_t *stats = &UE->mac_stats.ul;

    /* Update the PF service-rate EWMA from accepted UL bytes. The GUI statistics
     * collector may reset current_bytes between slots.
     * ВНИМАНИЕ: mac_stats.ul.total_bytes — длина принятого MAC PDU (payload +
     * CE/паддинг), т.е. доставленные UL байты, а не выданный грант; на DL-PF
     * это не симметрично (там initial-TX TBS). */
    const float a = 0.01f;
    const uint64_t total_ul_bytes = stats->total_bytes;
    const uint64_t previous_ul_bytes = sched_ctrl->last_ul_pf_bytes;
    const uint64_t useful_ul_bytes = total_ul_bytes >= previous_ul_bytes
                       ? total_ul_bytes - previous_ul_bytes
                       : total_ul_bytes;
    sched_ctrl->last_ul_pf_bytes = total_ul_bytes;
    UE->ul_thr_ue = (1 - a) * UE->ul_thr_ue + a * (float)useful_ul_bytes;

    int total_rem_ues = 0;
    for (int i = 0; i < num_beams; i++)
      total_rem_ues += remainUEs[i];
    if (total_rem_ues == 0)
      continue;

    NR_beam_alloc_t dci_beam = beam_allocation_procedure(&nr_mac->beam_info, frame, slot, UE->UE_beam_index, slots_per_frame);
    if (dci_beam.idx < 0) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] Beam could not be allocated\n", UE->rnti, frame, slot);
      continue;
    }

    NR_beam_alloc_t beam = beam_allocation_procedure(&nr_mac->beam_info, sched_frame, sched_slot, UE->UE_beam_index, slots_per_frame);
    if (beam.idx < 0) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] Beam could not be allocated\n", UE->rnti, frame, slot);
      reset_beam_status(&nr_mac->beam_info, frame, slot, UE->UE_beam_index, slots_per_frame, dci_beam.new_beam);
      continue;
    }
    const int index = ul_buffer_index(sched_frame, sched_slot, slots_per_frame, nr_mac->vrb_map_UL_size);
    uint16_t *rballoc_mask = &nr_mac->common_channels[UE->UE_CC_id].vrb_map_UL[beam.idx][index * MAX_BWP_SIZE];

    /* Check if retransmission is necessary */
    sched_pusch->ul_harq_pid = sched_ctrl->retrans_ul_harq.head;
    LOG_D(NR_MAC,"pf_ul: UE %04x harq_pid %d\n", UE->rnti, sched_pusch->ul_harq_pid);
    if (sched_pusch->ul_harq_pid >= 0) {
      /* Allocate retransmission*/
      const int tda = get_ul_tda(nr_mac, sched_frame, sched_slot);
      bool r = allocate_ul_retransmission(nr_mac,
                                          frame,
                                          slot,
                                          rballoc_mask,
                                          &n_rb_sched[beam.idx],
                                          dci_beam.idx,
                                          UE,
                                          sched_pusch->ul_harq_pid,
                                          scc,
                                          tda);
      if (!r) {
        LOG_D(NR_MAC, "[UE %04x][%4d.%2d] UL retransmission could not be allocated\n", UE->rnti, frame, slot);
        reset_beam_status(&nr_mac->beam_info, sched_frame, sched_slot, UE->UE_beam_index, slots_per_frame, beam.new_beam);
        reset_beam_status(&nr_mac->beam_info, frame, slot, UE->UE_beam_index, slots_per_frame, dci_beam.new_beam);
        continue;
      }
      else
        LOG_D(NR_MAC,"%4d.%2d UL Retransmission UE RNTI %04x to be allocated, max_num_ue %d\n", frame, slot, UE->rnti,max_num_ue);

      /* annotate the just-allocated UL retransmission PUSCH with its beam */
      set_last_allocation_beam(&nr_mac->resourceGridData, beam.idx);

      /* reduce max_num_ue once we are sure UE can be allocated, i.e., has CCE */
      remainUEs[beam.idx]--;
      /* Ретрансмиссия уже даёт UE UL-ресурс, поэтому отложенное решение о
       * минимальном гранте снимаем: иначе «залипший» флаг выдал бы лишний
       * минимальный грант в одном из следующих слотов. */
      sched_ctrl->min_grant_pending = false;
      continue;
    }

    /* skip this UE if there are no free HARQ processes. This can happen e.g.
     * if the UE disconnected in L2sim, in which case the gNB is not notified
     * (this can be considered a design flaw) */
    if (sched_ctrl->available_ul_harq.head < 0) {
      reset_beam_status(&nr_mac->beam_info, sched_frame, sched_slot, UE->UE_beam_index, slots_per_frame, beam.new_beam);
      reset_beam_status(&nr_mac->beam_info, frame, slot, UE->UE_beam_index, slots_per_frame, dci_beam.new_beam);
      nr_mac_d2_ul_event(UE->uid, 2);   /* D2: нет свободного UL HARQ */
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] has no free UL HARQ process, skipping\n", UE->rnti, frame, slot);
      continue;
    }

    const int B = ul_effective_backlog(
        nr_mac, sched_ctrl,
        nr_sched_now_abs_slot(nr_mac->beam_info.cell_hop_abs_slot,
                             nr_mac->beam_info.cell_hop_clock_valid, frame, slot,
                             slots_per_frame));
    /* preprocessor computed sched_frame/sched_slot */
    bool do_sched = nr_UE_is_to_be_scheduled(&nr_mac->frame_structure,
                                             UE,
                                             sched_frame,
                                             sched_slot,
                                             nr_mac->ulsch_max_frame_inactivity,
                                             ul_full_buffer);
    /* Проактивный минимальный грант: решение принято выше (предиктор активности
     * + корректор доли пустых грантов). Такой UE обязан попасть в кандидаты
     * даже при BSR = 0 — иначе грант не выдать; размер получается ровно
     * nr_mac->min_grant_prb (ветка «B == 0 && do_sched» ниже). Флаг одноразовый. */
    const bool proactive_poll = sched_ctrl->min_grant_pending;
    if (proactive_poll) {
      do_sched = true;
      sched_ctrl->min_grant_pending = false;
    }

    LOG_D(NR_MAC,"pf_ul: do_sched UE %04x => %s\n", UE->rnti, do_sched ? "yes" : "no");
    if ((B == 0 && !do_sched) || nr_timer_is_active(&sched_ctrl->transm_interrupt)) {
      reset_beam_status(&nr_mac->beam_info, sched_frame, sched_slot, UE->UE_beam_index, slots_per_frame, beam.new_beam);
      reset_beam_status(&nr_mac->beam_info, frame, slot, UE->UE_beam_index, slots_per_frame, dci_beam.new_beam);
      nr_mac_d2_ul_event(UE->uid, 3);   /* D2: нет данных и нечего опрашивать */
      continue;
    }

    const NR_bler_options_t *bo = &nr_mac->ul_bler;
    const int max_mcs_table = (current_BWP->mcs_table == 0 || current_BWP->mcs_table == 2) ? 28 : 27;
    const int max_mcs = min(sched_ctrl->ul_max_mcs, max_mcs_table); /* no per-user maximum MCS yet */
    if (sched_ctrl->mcs_override_ul >= 0) {
      /* Прямое управление MCS UL внешним контроллером (пилот): см. DL-ветвь. */
      sched_pusch->mcs = min((int)sched_ctrl->mcs_override_ul, max_mcs);
      sched_ctrl->last_mcs_ul = sched_pusch->mcs;
      sched_ctrl->ul_bler_stats.mcs = sched_pusch->mcs;
    } else if (!bo->adaptive_mcs) {
      sched_pusch->mcs = max_mcs;
      sched_ctrl->last_mcs_ul = sched_pusch->mcs;
      sched_ctrl->ul_bler_stats.mcs = sched_pusch->mcs;
    } else {
      sched_pusch->mcs = get_mcs_from_bler(bo, stats, &sched_ctrl->ul_bler_stats, max_mcs, frame,
                                            sched_ctrl->channel_bler_ul);
      LOG_D(NR_MAC, "%d.%d starting mcs %d bler %f\n", frame, slot, sched_pusch->mcs, sched_ctrl->ul_bler_stats.bler);
    }
    if (sched_pusch->mcs < sched_ctrl->ul_min_mcs) {
      sched_pusch->mcs = sched_ctrl->ul_min_mcs;
    }
    sched_ctrl->last_mcs_ul = sched_pusch->mcs;
    /* Schedule UE on SR or UL inactivity and no data (otherwise, will be scheduled
     * based on data to transmit) */
    if (B == 0 && do_sched) {
      /* if no data, pre-allocate 5RB */
      /* Find a free CCE */
      int CCEIndex = get_cce_index(nr_mac,
                                   CC_id, slot, UE->rnti,
                                   &sched_ctrl->aggregation_level,
                                   dci_beam.idx,
                                   sched_ctrl->search_space,
                                   sched_ctrl->coreset,
                                   &sched_ctrl->sched_pdcch,
                                   false,
                                   sched_ctrl->pdcch_cl_adjust);
      if (CCEIndex < 0) {
        LOG_D(NR_MAC, "[UE %04x][%4d.%2d] no free CCE for UL DCI (BSR 0)\n", UE->rnti, frame, slot);
        reset_beam_status(&nr_mac->beam_info, sched_frame, sched_slot, UE->UE_beam_index, slots_per_frame, beam.new_beam);
        reset_beam_status(&nr_mac->beam_info, frame, slot, UE->UE_beam_index, slots_per_frame, dci_beam.new_beam);
        continue;
      }

      sched_pusch->nrOfLayers = get_ul_nrOfLayers(sched_ctrl, current_BWP->dci_format);
      sched_pusch->time_domain_allocation = get_ul_tda(nr_mac, sched_frame, sched_slot);
      sched_pusch->tda_info = get_ul_tda_info(current_BWP,
                                              sched_ctrl->coreset->controlResourceSetId,
                                              sched_ctrl->search_space->searchSpaceType->present,
                                              TYPE_C_RNTI_,
                                              sched_pusch->time_domain_allocation);
      AssertFatal(sched_pusch->tda_info.valid_tda, "Invalid TDA from get_ul_tda_info\n");
      sched_pusch->dmrs_info = get_ul_dmrs_params(scc, current_BWP, &sched_pusch->tda_info, sched_pusch->nrOfLayers);

      int rbStart = 0; // wrt BWP start
      LOG_D(NR_MAC,
            "Looking for min_rb %d RBs, starting at %d num_dmrs_cdm_grps_no_data %d\n",
            min_rb,
            rbStart,
            sched_pusch->dmrs_info.num_dmrs_cdm_grps_no_data);
      bwp_info_t bwp_info = get_pusch_bwp_start_size(UE);
      const uint32_t bwpStart = bwp_info.bwpStart;
      const uint32_t bwpSize = bwp_info.bwpSize;
      const uint16_t slbitmap = SL_to_bitmap(sched_pusch->tda_info.startSymbolIndex, sched_pusch->tda_info.nrOfSymbols);
      while (rbStart < bwpSize && (rballoc_mask[rbStart + bwpStart] & slbitmap))
        rbStart++;
      if (rbStart + min_rb > bwpSize) {
        LOG_D(NR_MAC,
              "[UE %04x][%4d.%2d] could not allocate continuous UL data: no resources (rbStart %d, min_rb %d, bwpSize %d)\n",
              UE->rnti,
              frame,
              slot,
              rbStart,
              min_rb,
              bwpSize);
        reset_beam_status(&nr_mac->beam_info, sched_frame, sched_slot, UE->UE_beam_index, slots_per_frame, beam.new_beam);
        reset_beam_status(&nr_mac->beam_info, frame, slot, UE->UE_beam_index, slots_per_frame, dci_beam.new_beam);
        continue;
      }

      sched_ctrl->cce_index = CCEIndex;
      fill_pdcch_vrb_map(nr_mac, CC_id, &sched_ctrl->sched_pdcch, CCEIndex, sched_ctrl->aggregation_level, dci_beam.idx, UE->rnti, slot);

      NR_sched_pusch_t *sched_pusch = &sched_ctrl->sched_pusch;
      update_ul_ue_R_Qm(sched_pusch->mcs, current_BWP->mcs_table, current_BWP->pusch_Config, &sched_pusch->R, &sched_pusch->Qm);
      sched_pusch->rbStart = rbStart;
      sched_pusch->rbSize = min_rb;
      sched_pusch->bwp_info = bwp_info;
      sched_pusch->frame = sched_frame;
      sched_pusch->slot = sched_slot;
      sched_pusch->tb_size = nr_compute_tbs(sched_pusch->Qm,
                                            sched_pusch->R,
                                            sched_pusch->rbSize,
                                            sched_pusch->tda_info.nrOfSymbols,
                                            sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                                            0, // nb_rb_oh
                                            0,
                                            sched_pusch->nrOfLayers) >> 3;

      /* Адаптивный soft-CG: если включён ul_min_grant_adaptive, подбираем
       * rbSize под ожидаемый объём lambda*T_min. Без ключа остаётся ровно
       * min_rb и прежнее поведение. */
      const int soft_bytes = proactive_poll ? sched_ctrl->min_grant_bytes : 0;
      if (soft_bytes > 0 && bwpSize > rbStart) {
        uint32_t soft_tbs = 0;
        uint16_t soft_rb = min_rb;
        if (nr_find_nb_rb(sched_pusch->Qm,
                          sched_pusch->R,
                          current_BWP->transform_precoding,
                          sched_pusch->nrOfLayers,
                          sched_pusch->tda_info.nrOfSymbols,
                          sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                          soft_bytes,
                          min_rb,
                          bwpSize - rbStart,
                          &soft_tbs,
                          &soft_rb) &&
            soft_rb > 0) {
          sched_pusch->rbSize = soft_rb;
          sched_pusch->tb_size = soft_tbs;
        }
      }
      sched_ctrl->min_grant_bytes = 0;

      long *deltaMCS = current_BWP->pusch_Config ? current_BWP->pusch_Config->pusch_PowerControl->deltaMCS : NULL;

      sched_pusch->phr_txpower_calc = compute_ph_factor(current_BWP->scs,
                                                        sched_pusch->tb_size << 3,
                                                        sched_pusch->rbSize,
                                                        sched_pusch->nrOfLayers,
                                                        sched_pusch->tda_info.nrOfSymbols,
                                                        sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                                                        deltaMCS,
                                                        false);
      LOG_D(NR_MAC,
            "pf_ul %d.%d UE %x Scheduling PUSCH (no data) nrb %d mcs %d tbs %d bits phr_txpower %d\n",
            frame,
            slot,
            UE->rnti,
            sched_pusch->rbSize,
            sched_pusch->mcs,
            sched_pusch->tb_size << 3,
            sched_pusch->phr_txpower_calc);
      /* Mark the corresponding RBs as used */
      n_rb_sched[beam.idx] -= sched_pusch->rbSize;
      for (int rb = 0; rb < sched_ctrl->sched_pusch.rbSize; rb++)
        rballoc_mask[rb + sched_ctrl->sched_pusch.rbStart + bwpStart] |= slbitmap;
      fill_resourceGridData(&nr_mac->resourceGridData, 0, CHANNEL_PUSCH, UE->rnti, bwpStart + sched_ctrl->sched_pusch.rbStart, sched_ctrl->sched_pusch.rbSize, sched_pusch->tda_info.startSymbolIndex, sched_pusch->tda_info.nrOfSymbols,
                ul_buffer_index(sched_pusch->frame, sched_pusch->slot,
                    nr_mac->frame_structure.numb_slots_frame,
                    nr_mac->vrb_map_UL_size));
      set_last_allocation_beam(&nr_mac->resourceGridData, beam.idx);
      nr_mac->counters.nof_pusch_scheduled++;

      /* Фактическая выдача минимального гранта: только здесь считаем «issued» и
       * заводим вердикт «полезен/пуст» для корректора порога (см. выше). */
      if (proactive_poll) {
        /* Дедлайн вердикта — тоже по физическому слоту (см. теперь now_min). */
        const uint64_t now_b =
            nr_sched_now_abs_slot(
          nr_mac->beam_info.cell_hop_abs_slot, nr_mac->beam_info.cell_hop_clock_valid,
          frame, slot, slots_per_frame);
        const uint64_t prd_b = (umc && umc->ul_min_grant_prd > 0)
                                   ? (uint64_t)umc->ul_min_grant_prd : 1;
        sched_ctrl->pro_grants++;
        sched_ctrl->min_grant_useful = false;
        sched_ctrl->min_grant_verdict_slot = now_b + prd_b;
        sched_ctrl->min_grant_target_slot = nr_sfn_slot_to_absolute(
          now_b, nr_mac->beam_info.cell_hop_clock_valid,
          sched_pusch->frame, sched_pusch->slot, slots_per_frame);
      }

      remainUEs[beam.idx]--;
      continue;
    }

    /* Create UE_sched for UEs eligibale for new data transmission*/
    /* Calculate coefficient*/
    const uint32_t tbs = ul_pf_tbs[current_BWP->mcs_table][sched_pusch->mcs];
    const uint64_t now_slot =
        nr_sched_now_abs_slot(
          nr_mac->beam_info.cell_hop_abs_slot, nr_mac->beam_info.cell_hop_clock_valid,
          frame, slot, slots_per_frame);
    const gnb_mac_config_t *cfg_ul = nr_mac->mac_config;
    /* Внутрисотовый планировщик UE (task A5): pf — дефолт и прежняя формула
     * (бит-в-бит); остальные ветки включаются только ue_sched_policy != pf. */
    float coeff_ue;
    if (ue_pol == NR_UE_SCHED_RR) {
      /* rr: порядок задаёт круговой курсор — coef выставим после сбора списка */
      coeff_ue = 0.0f;
    } else if (ue_pol == NR_UE_SCHED_MAXCI) {
      /* max-CI: приоритет по мгновенной скорости (tbs) */
      coeff_ue = (float)tbs;
    } else if (ue_pol == NR_UE_SCHED_DRR) {
      /* drr: дефицитный счётчик, квант ∝ backlog (байт B). Списание — по
       * выданному TBS в момент гранта. */
      int q = B / NR_DRR_QUANTUM_DIV;
      if (q < 1)
        q = 1;
      int def = sched_ctrl->drr_deficit_ul + q;
      if (def > NR_DRR_DEFICIT_MAX)
        def = NR_DRR_DEFICIT_MAX;
      sched_ctrl->drr_deficit_ul = def;
      coeff_ue = (float)def;
    } else {
      /* starvation-aware PF: множитель голода сохраняет метрику tbs/thr, но
       * не даёт одному UE монополизировать UL-ресурсы (bounded latency). */
      const float starve_w = nr_pf_starvation_weight(
          now_slot,
          &sched_ctrl->last_ul_sched_slot,
          cfg_ul ? (float)cfg_ul->pf_starvation_alpha : NR_PF_STARVATION_ALPHA_DEFAULT,
          cfg_ul ? (float)cfg_ul->pf_starvation_max : NR_PF_STARVATION_MAX_DEFAULT);
      /* BSR-aware UL: при ul_bsr_age_comp вес считается по оценке буфера B_hat
       * (возраст BSR + темп + in-flight), а не по гипотетическому TBS. */
      double thr_den = (double)UE->ul_thr_ue;
      if (cfg_ul && cfg_ul->joint_fairness)
        thr_den += cfg_ul->joint_fairness_kappa * (double)UE->dl_thr_ue;
      if (thr_den < 1.0)
        thr_den = 1.0;
      double coeff_num = (cfg_ul && cfg_ul->ul_bsr_age_comp) ? (double)B : (double)tbs;
      if (coeff_num > 1.0e9)
        coeff_num = 1.0e9;
      coeff_ue = (float)(coeff_num / thr_den) * starve_w;
      /* Risk-aware PF ((23)): см. DL-ветку — вес по ожидаемой полезной
       * скорости, (1 − Ē) на BLER UL. Включается ключом risk_aware_pf. */
      sched_ctrl->risk_aware_pf = (nr_mac->mac_config && nr_mac->mac_config->risk_aware_pf);
      sched_ctrl->risk_aware_pf_alpha =
          (nr_mac->mac_config && nr_mac->mac_config->risk_aware_pf_alpha > 0.0)
              ? nr_mac->mac_config->risk_aware_pf_alpha : 1.0;
      if (sched_ctrl->risk_aware_pf) {
        double e_bler = sched_ctrl->channel_bler_ul;
        if (e_bler < 0.0) e_bler = 0.0;
        if (e_bler > 1.0) e_bler = 1.0;
        /* α = 1 — точно прежняя ветка (бит-в-бит, без вызова pow). */
        coeff_ue *= (sched_ctrl->risk_aware_pf_alpha == 1.0)
                        ? (float)(1.0 - e_bler)
                        : (float)pow(1.0 - e_bler, sched_ctrl->risk_aware_pf_alpha);
      }
    }
    LOG_D(NR_MAC, "[UE %04x][%4d.%2d] b %d, ul_thr_ue %f, tbs %d, coeff_ue %f\n",
          UE->rnti,
          frame,
          slot,
          b,
          UE->ul_thr_ue,
          tbs,
          coeff_ue);
    UE_sched[curUE].coef = coeff_ue;
    UE_sched[curUE].UE = UE;
    curUE++;
    const int qb = UE->UE_beam_index;
    if (qb >= 0 && qb < num_beams)
      queued_per_beam[qb]++;
  }

  /* rr: круговой порядок от курсора mac->ue_rr_cursor_ul (см. pf_dl). */
  if (ue_pol == NR_UE_SCHED_RR && curUE > 0) {
    const int n = curUE;
    const int cur = ((nr_mac->ue_rr_cursor_ul % n) + n) % n;
    for (int i = 0; i < n; i++)
      UE_sched[i].coef = (float)(n - ((i - cur + n) % n));
    nr_mac->ue_rr_cursor_ul = (cur + 1) % n;
  }

  qsort(UE_sched, sizeofArray(UE_sched), sizeof(UEsched_t), comparator);
  UEsched_t *iterator=UE_sched;

  /* Loop UE_sched to find max coeff and allocate transmission */
  while (iterator->UE != NULL) {
    NR_UE_UL_BWP_t *current_BWP = &iterator->UE->current_UL_BWP;
    NR_UE_sched_ctrl_t *sched_ctrl = &iterator->UE->UE_sched_ctrl;
    NR_sched_pusch_t *sched_pusch = &sched_ctrl->sched_pusch;

    NR_beam_alloc_t beam = beam_allocation_procedure(&nr_mac->beam_info, sched_frame, sched_slot, iterator->UE->UE_beam_index, slots_per_frame);
    if (beam.idx < 0) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] Beam could not be allocated\n", iterator->UE->rnti, frame, slot);
      iterator++;
      continue;
    }

    if (remainUEs[beam.idx] == 0 || n_rb_sched[beam.idx] < min_rb) {
      reset_beam_status(&nr_mac->beam_info, sched_frame, sched_slot, iterator->UE->UE_beam_index, slots_per_frame, beam.new_beam);
      iterator++;
      continue;
    }

    NR_beam_alloc_t dci_beam = beam_allocation_procedure(&nr_mac->beam_info, frame, slot, iterator->UE->UE_beam_index, slots_per_frame);
    if (dci_beam.idx < 0) {
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] Beam could not be allocated\n", iterator->UE->rnti, frame, slot);
      reset_beam_status(&nr_mac->beam_info, sched_frame, sched_slot, iterator->UE->UE_beam_index, slots_per_frame, beam.new_beam);
      iterator++;
      continue;
    }

    int CCEIndex = get_cce_index(nr_mac,
                                 CC_id, slot, iterator->UE->rnti,
                                 &sched_ctrl->aggregation_level,
                                 dci_beam.idx,
                                 sched_ctrl->search_space,
                                 sched_ctrl->coreset,
                                 &sched_ctrl->sched_pdcch,
                                 false,
                                 sched_ctrl->pdcch_cl_adjust);

    if (CCEIndex < 0) {
      reset_beam_status(&nr_mac->beam_info, frame, slot, iterator->UE->UE_beam_index, slots_per_frame, dci_beam.new_beam);
      reset_beam_status(&nr_mac->beam_info, sched_frame, sched_slot, iterator->UE->UE_beam_index, slots_per_frame, beam.new_beam);
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] no free CCE for UL DCI\n", iterator->UE->rnti, frame, slot);
      iterator++;
      continue;
    }
    else
      LOG_D(NR_MAC, "%4d.%2d free CCE for UL DCI UE %04x\n", frame, slot, iterator->UE->rnti);



    sched_pusch->nrOfLayers = get_ul_nrOfLayers(sched_ctrl, current_BWP->dci_format);
    sched_pusch->time_domain_allocation = get_ul_tda(nr_mac, sched_frame, sched_slot);
    sched_pusch->tda_info = get_ul_tda_info(current_BWP,
                                            sched_ctrl->coreset->controlResourceSetId,
                                            sched_ctrl->search_space->searchSpaceType->present,
                                            TYPE_C_RNTI_,
                                            sched_pusch->time_domain_allocation);
    AssertFatal(sched_pusch->tda_info.valid_tda, "Invalid TDA from get_ul_tda_info\n");
    sched_pusch->dmrs_info = get_ul_dmrs_params(scc, current_BWP, &sched_pusch->tda_info, sched_pusch->nrOfLayers);

    const int index = ul_buffer_index(sched_frame, sched_slot, slots_per_frame, nr_mac->vrb_map_UL_size);
    uint16_t *rballoc_mask = &nr_mac->common_channels[iterator->UE->UE_CC_id].vrb_map_UL[beam.idx][index * MAX_BWP_SIZE];

    int rbStart = 0;
    const uint32_t slbitmap = SL_to_bitmap(sched_pusch->tda_info.startSymbolIndex, sched_pusch->tda_info.nrOfSymbols);
    bwp_info_t bwp_info = get_pusch_bwp_start_size(iterator->UE);
    const uint32_t bwpStart = bwp_info.bwpStart;
    const uint32_t bwpSize = bwp_info.bwpSize;
    while (rbStart < bwpSize && (rballoc_mask[rbStart + bwpStart] & slbitmap))
      rbStart++;
    sched_pusch->rbStart = rbStart;
    uint16_t max_rbSize = 1;
    while (rbStart + max_rbSize < bwpSize && !(rballoc_mask[rbStart + bwpStart + max_rbSize] & slbitmap))
      max_rbSize++;

    /* Fairness-ограничение новой UL-передачи одного UE: если в этом слоте
     * несколько UE стоят в очереди на данные, делим UL-полосу МЕЖДУ НИМИ НА
     * ЭТОМ ЖЕ ЛУЧЕ/CC (а не между всеми UE gNB — см. pf_dl). Без ограничения
     * одно UE с большим буфером забирает весь PUSCH-ресурс, и остальные
     * connected UE не получают UL-грантов под свои данные: их RLC STATUS/ACK
     * для DL RLC AM gNB не доходит, у gNB копится max RLC retx на DL и он
     * выгружает UE («остаются подключёнными только одно-два UE»). */
    const int phys_b = iterator->UE->UE_beam_index;
    const int queued_b =
        (phys_b >= 0 && phys_b < num_beams) ? queued_per_beam[phys_b] : 0;
    const int cap_b =
        (phys_b >= 0 && phys_b < num_beams && sched_cap_per_beam[phys_b] > 0)
            ? sched_cap_per_beam[phys_b] : 1;
    const int divisor = (queued_b > 0 && queued_b < cap_b) ? queued_b : cap_b;
    if (divisor > 1) {
      int share = (bwpSize + divisor - 1) / divisor;
      if (share < min_rb)
        share = min_rb;
      if (max_rbSize > share)
        max_rbSize = share;
    }

    if (rbStart + min_rb > bwpSize || max_rbSize < min_rb) {
      reset_beam_status(&nr_mac->beam_info, frame, slot, iterator->UE->UE_beam_index, slots_per_frame, dci_beam.new_beam);
      reset_beam_status(&nr_mac->beam_info, sched_frame, sched_slot, iterator->UE->UE_beam_index, slots_per_frame, beam.new_beam);
      LOG_D(NR_MAC, "[UE %04x][%4d.%2d] could not allocate UL data: no resources (rbStart %d, min_rb %d, bwpSize %d)\n",
            iterator->UE->rnti,
            frame,
            slot,
            rbStart,
            min_rb,
            bwpSize);
      iterator++;
      continue;
    } else
      LOG_D(NR_MAC,
            "allocating UL data for RNTI %04x (rbStart %d, min_rb %d, max_rbSize %d, bwpSize %d)\n",
            iterator->UE->rnti,
            rbStart,
            min_rb,
            max_rbSize,
            bwpSize);

    /* Calculate the current scheduling bytes (окно BSR может быть снято/ослаблено
     * конфигом ul_full_buffer / ul_bsr_window_scale — см. ul_effective_backlog) */
    const int B = ul_effective_backlog(
        nr_mac, sched_ctrl,
        nr_sched_now_abs_slot(nr_mac->beam_info.cell_hop_abs_slot,
                             nr_mac->beam_info.cell_hop_clock_valid, frame, slot,
                             slots_per_frame));
    /* adjust rbSize and MCS according to PHR and BPRE */
#if 0 // Здесь пока не понятно, зациклен с PH расчетом на rb, что здесь же скедулит, еще FR2 не сделан p_max там хардкод 23
    if(sched_ctrl->pcmax != 0 || sched_ctrl->ph != 0) // verify if the PHR related parameter have been initialized
      nr_ue_max_mcs_min_rb(current_BWP->scs, sched_ctrl->ph, sched_pusch, current_BWP, min_rb, B, &max_rbSize, &sched_pusch->mcs);
#endif
    if (sched_pusch->mcs < sched_ctrl->ul_bler_stats.mcs)
      sched_ctrl->ul_bler_stats.mcs = sched_pusch->mcs; /* force estimated MCS down */

    update_ul_ue_R_Qm(sched_pusch->mcs, current_BWP->mcs_table, current_BWP->pusch_Config, &sched_pusch->R, &sched_pusch->Qm);
    uint16_t rbSize = 0;
    uint32_t TBS = 0;
    nr_find_nb_rb(sched_pusch->Qm,
                  sched_pusch->R,
                  current_BWP->transform_precoding,
                  sched_pusch->nrOfLayers,
                  sched_pusch->tda_info.nrOfSymbols,
                  sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                  B,
                  min_rb,
                  max_rbSize,
                  &TBS,
                  &rbSize);

    // Calacualte the normalized tx_power for PHR
    long *deltaMCS = current_BWP->pusch_Config ? current_BWP->pusch_Config->pusch_PowerControl->deltaMCS : NULL;
    int tbs_bits = TBS << 3;

    sched_pusch->phr_txpower_calc = compute_ph_factor(current_BWP->scs,
                                                      tbs_bits,
                                                      rbSize,
                                                      sched_pusch->nrOfLayers,
                                                      sched_pusch->tda_info.nrOfSymbols,
                                                      sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                                                      deltaMCS,
                                                      false);

    sched_pusch->rbSize = rbSize;
    sched_pusch->tb_size = TBS;
    sched_pusch->bwp_info = bwp_info;
    sched_pusch->frame = sched_frame;
    sched_pusch->slot = sched_slot;
    LOG_D(NR_MAC,
          "rbSize %d (max_rbSize %d), TBS %d, est buf %d, sched_ul %d, B %d, CCE %d, num_dmrs_symb %d, N_PRB_DMRS %d\n",
          rbSize,
          max_rbSize,
          sched_pusch->tb_size,
          sched_ctrl->estimated_ul_buffer,
          sched_ctrl->sched_ul_bytes,
          B,
          sched_ctrl->cce_index,
          sched_pusch->dmrs_info.num_dmrs_symb,
          sched_pusch->dmrs_info.N_PRB_DMRS);

    /* Mark the corresponding RBs as used */

    sched_ctrl->cce_index = CCEIndex;
    fill_pdcch_vrb_map(nr_mac, CC_id, &sched_ctrl->sched_pdcch, CCEIndex, sched_ctrl->aggregation_level, dci_beam.idx, iterator->UE->rnti, slot);

    n_rb_sched[beam.idx] -= sched_pusch->rbSize;
    for (int rb = 0; rb < sched_ctrl->sched_pusch.rbSize; rb++)
      rballoc_mask[rb + sched_ctrl->sched_pusch.rbStart + bwpStart] |= slbitmap;
    fill_resourceGridData(&nr_mac->resourceGridData, 0, CHANNEL_PUSCH, iterator->UE->rnti, bwpStart + sched_ctrl->sched_pusch.rbStart, sched_ctrl->sched_pusch.rbSize, sched_pusch->tda_info.startSymbolIndex, sched_pusch->tda_info.nrOfSymbols,
                ul_buffer_index(sched_pusch->frame, sched_pusch->slot,
                        nr_mac->frame_structure.numb_slots_frame,
                        nr_mac->vrb_map_UL_size));
    set_last_allocation_beam(&nr_mac->resourceGridData, beam.idx);
    nr_mac->counters.nof_pusch_scheduled++;
    /* starvation-aware PF: отмечаем фактическую выдачу UL-гранта.
     * Если у UE был необработанный SR, закрываем метрику SR→грант. */
    {
      const uint64_t now_slot =
        nr_sched_now_abs_slot(
          nr_mac->beam_info.cell_hop_abs_slot, nr_mac->beam_info.cell_hop_clock_valid,
          frame, slot, slots_per_frame);
      if (sched_ctrl->sr_rx_slot > 0 && now_slot > sched_ctrl->sr_rx_slot) {
        /* Микросекунды (см. DL-ветвь: при μ=3 слот = 125 мкс). */
        const uint32_t d_us = (uint32_t)((now_slot - sched_ctrl->sr_rx_slot) * 10000ull /
                                         (uint64_t)slots_per_frame);
        __typeof__(nr_mac->counters.ue_stats[0]) *uc =
            &nr_mac->counters.ue_stats[iterator->UE->uid];
        uc->total_sr_to_grant_delay_us += d_us;
        uc->nof_sr_served++;
        if (d_us > uc->sr_to_grant_delay_max_us)
          uc->sr_to_grant_delay_max_us = d_us;
        sched_ctrl->sr_rx_slot = 0;
      }
      sched_ctrl->last_ul_sched_slot = now_slot;
      /* drr: списываем выданный TBS из UL-дефицита (D = max(0, D − TBS)).
       * При pf/rr/maxci счётчик не трогаем. */
      if (ue_pol == NR_UE_SCHED_DRR) {
        sched_ctrl->drr_deficit_ul -= (int)TBS;
        if (sched_ctrl->drr_deficit_ul < 0)
          sched_ctrl->drr_deficit_ul = 0;
      }
    }
    /* reduce max_num_ue once we are sure UE can be allocated, i.e., has CCE */
    remainUEs[beam.idx]--;
    iterator++;
  }
}

nfapi_nr_pusch_pdu_t *prepare_pusch_pdu(nfapi_nr_ul_tti_request_t *future_ul_tti_req,
                                        const NR_UE_info_t *UE,
                                        const NR_ServingCellConfigCommon_t *scc,
                                        const NR_sched_pusch_t *sched_pusch,
                                        int transform_precoding,
                                        int harq_id,
                                        int harq_round,
                                        int fh,
                                        int rnti)
{
  nfapi_nr_pusch_pdu_t *pusch_pdu = &future_ul_tti_req->pdus_list[future_ul_tti_req->n_pdus].pusch_pdu;
  memset(pusch_pdu, 0, sizeof(nfapi_nr_pusch_pdu_t));
  const NR_UE_UL_BWP_t *ul_bwp = &UE->current_UL_BWP;

  pusch_pdu->pdu_bit_map = PUSCH_PDU_BITMAP_PUSCH_DATA;
  pusch_pdu->rnti = rnti;
  pusch_pdu->handle = 0; //not yet used
  pusch_pdu->bwp_size = sched_pusch->bwp_info.bwpSize;
  pusch_pdu->bwp_start = sched_pusch->bwp_info.bwpStart;
  pusch_pdu->subcarrier_spacing = ul_bwp->scs;
  pusch_pdu->cyclic_prefix = 0;
  pusch_pdu->target_code_rate = sched_pusch->R;
  pusch_pdu->qam_mod_order = sched_pusch->Qm;
  pusch_pdu->mcs_index = sched_pusch->mcs;
  pusch_pdu->mcs_table = ul_bwp->mcs_table;
  pusch_pdu->transform_precoding = transform_precoding;
  if (ul_bwp->pusch_Config && ul_bwp->pusch_Config->dataScramblingIdentityPUSCH)
    pusch_pdu->data_scrambling_id = *ul_bwp->pusch_Config->dataScramblingIdentityPUSCH;
  else
    pusch_pdu->data_scrambling_id = *scc->physCellId;
  pusch_pdu->nrOfLayers = sched_pusch->nrOfLayers;
  // DMRS
  pusch_pdu->num_dmrs_cdm_grps_no_data = sched_pusch->dmrs_info.num_dmrs_cdm_grps_no_data;
  pusch_pdu->dmrs_ports = ((1 << sched_pusch->nrOfLayers) - 1);
  pusch_pdu->ul_dmrs_symb_pos = sched_pusch->dmrs_info.ul_dmrs_symb_pos;
  pusch_pdu->dmrs_config_type = sched_pusch->dmrs_info.dmrs_config_type;
  pusch_pdu->scid = sched_pusch->dmrs_info.scid; // DMRS sequence initialization [TS38.211, sec 6.4.1.1.1]
  pusch_pdu->pusch_identity = sched_pusch->dmrs_info.pusch_identity;
  pusch_pdu->ul_dmrs_scrambling_id = sched_pusch->dmrs_info.dmrs_scrambling_id;
  /* Allocation in frequency domain */
  pusch_pdu->resource_alloc = 1; //type 1
  pusch_pdu->rb_start = sched_pusch->rbStart;
  pusch_pdu->rb_size = sched_pusch->rbSize;
  pusch_pdu->vrb_to_prb_mapping = 0;
  pusch_pdu->frequency_hopping = fh;
  /* Resource Allocation in time domain */
  pusch_pdu->start_symbol_index = sched_pusch->tda_info.startSymbolIndex;
  pusch_pdu->nr_of_symbols = sched_pusch->tda_info.nrOfSymbols;
  /* PUSCH PDU */
  // pusch_pdu->pusch_data.rv_index = nr_get_rv(harq_round % 4);
  pusch_pdu->pusch_data.harq_process_id = harq_id;
  pusch_pdu->pusch_data.new_data_indicator = (harq_round == 0) ? 1 : 0; // not NDI but indicator for new transmission
  pusch_pdu->pusch_data.tb_size = sched_pusch->tb_size;
  pusch_pdu->pusch_data.num_cb = 0; // CBG not supported
  // Beamforming
  pusch_pdu->beamforming.num_prgs = 0;
  pusch_pdu->beamforming.prg_size = 0; // bwp_size;
  pusch_pdu->beamforming.dig_bf_interface = 1;
  pusch_pdu->beamforming.prgs_list[0].dig_bf_interface_list[0].beam_idx = UE->UE_beam_index;
  /* TRANSFORM PRECODING --------------------------------------------------------*/
  if (pusch_pdu->transform_precoding == NR_PUSCH_Config__transformPrecoder_enabled) {
    // U as specified in section 6.4.1.1.1.2 in 38.211, if sequence hopping and group hopping are disabled
    pusch_pdu->dfts_ofdm.low_papr_group_number = sched_pusch->dmrs_info.pusch_identity % 30;
    pusch_pdu->dfts_ofdm.low_papr_sequence_number = sched_pusch->dmrs_info.low_papr_sequence_number;
  }


  pusch_pdu->maintenance_parms_v3.ldpcBaseGraph = get_BG(sched_pusch->tb_size << 3, sched_pusch->R);
  pusch_pdu->maintenance_parms_v3.tbSizeLbrmBytes = 0;
  if (UE->sc_info.rateMatching_PUSCH) {
    // TBS_LBRM according to section 5.4.2.1 of 38.212
    long *maxMIMO_Layers = UE->sc_info.maxMIMO_Layers_PUSCH;
    if (!maxMIMO_Layers && ul_bwp && ul_bwp->pusch_Config)
      maxMIMO_Layers = ul_bwp->pusch_Config->maxRank;
    AssertFatal (maxMIMO_Layers != NULL,"Option with max MIMO layers not configured is not supported\n");
    pusch_pdu->maintenance_parms_v3.tbSizeLbrmBytes = nr_compute_tbslbrm(ul_bwp->mcs_table,
                                                                         UE->sc_info.ul_bw_tbslbrm,
                                                                         *maxMIMO_Layers);
  }
  /* PUSCH PTRS */
  if (sched_pusch->dmrs_info.ptrsConfig) {
    bool valid_ptrs_setup = false;
    pusch_pdu->pusch_ptrs.ptrs_ports_list = calloc_or_fail(2, sizeof(nfapi_nr_ptrs_ports_t));
    valid_ptrs_setup = set_ul_ptrs_values(sched_pusch->dmrs_info.ptrsConfig,
                                          pusch_pdu->rb_size,
                                          pusch_pdu->mcs_index,
                                          pusch_pdu->mcs_table,
                                          &pusch_pdu->pusch_ptrs.ptrs_freq_density,
                                          &pusch_pdu->pusch_ptrs.ptrs_time_density,
                                          &pusch_pdu->pusch_ptrs.ptrs_ports_list->ptrs_re_offset,
                                          &pusch_pdu->pusch_ptrs.num_ptrs_ports,
                                          &pusch_pdu->pusch_ptrs.ul_ptrs_power,
                                          pusch_pdu->nr_of_symbols);
    if (valid_ptrs_setup == true)
      pusch_pdu->pdu_bit_map |= PUSCH_PDU_BITMAP_PUSCH_PTRS; // enable PUSCH PTRS
  } else
    pusch_pdu->pdu_bit_map &= ~PUSCH_PDU_BITMAP_PUSCH_PTRS; // disable PUSCH PTRS
  return pusch_pdu;
}

static bool nr_ulsch_preprocessor(nr_mac_gnb_t *nr_mac, frame_t frame, slot_t slot)
{
  // no UEs
  if (nr_mac->UE_info.connected_ue_list[0] == NULL)
    return false;

  NR_COMMON_channels_t *cc = nr_mac->common_channels;
  NR_ServingCellConfigCommon_t *scc = cc->ServingCellConfigCommon;
  const NR_SIB1_t *sib1 = nr_mac->common_channels[0].sib1 ? nr_mac->common_channels[0].sib1->message.choice.c1->choice.systemInformationBlockType1 : NULL;
  NR_ServingCellConfigCommonSIB_t *scc_sib1 = sib1 ? sib1->servingCellConfigCommon : NULL;
  AssertFatal(scc || scc_sib1, "We need one serving cell config common\n");
  const int slots_frame = nr_mac->frame_structure.numb_slots_frame;
  // TODO we assume the same K2 for all UEs
  const int K2 = nr_mac->radio_config.minRXTXTIME + get_NTN_Koffset(scc);
  const int sched_frame = (frame + (slot + K2) / slots_frame) % MAX_FRAME_NUMBER;
  const int sched_slot = (slot + K2) % slots_frame;
  if (!is_ul_slot(sched_slot, &nr_mac->frame_structure))
    return false;

  int num_beams = nr_mac->beam_info.beam_allocation ? nr_mac->beam_info.beams_per_period : 1;
  int len[num_beams];
  /* бюджет RB на луч = полоса CC (соты), в которой работает луч */
  for (int i = 0; i < num_beams; i++) {
    const int cc_i = beam_to_cc(nr_mac, i);
    NR_ServingCellConfigCommon_t *scc_i = nr_mac->common_channels[cc_i].ServingCellConfigCommon;
    len[i] = scc_i->uplinkConfigCommon->frequencyInfoUL->scs_SpecificCarrierList.list.array[0]->carrierBandwidth;
  }

  /* Число UE, которым в этом слоте реально нужен UL-грант (ретрансмиссия,
   * данные/SR/долгая неактивность). Ограничиваем физической вместимостью
   * PDCCH (CCE/CORESET при самом низком настроенном aggregation level) и
   * размером DCI-массива в FAPI PDU, аналогично DL. */
  int cap_dci = nr_get_pdcch_dci_capacity(nr_mac);
  int max_sched_ues = 0;
  /* ul_full_buffer: окно BSR снято — каждый UE считается "нуждающимся" в UL-гранте,
   * как при DL full buffer (см. ul_effective_backlog). */
  const bool ul_full_buffer = nr_mac->mac_config && nr_mac->mac_config->ul_full_buffer;
  const bool ul_pred_mode = nr_mac->mac_config && nr_mac->mac_config->ul_pred_grant_mode;
  const uint64_t now_pred_slot = (uint64_t)frame * slots_frame + slot;
  UE_iterator(nr_mac->UE_info.connected_ue_list, UE) {
    NR_UE_sched_ctrl_t *sc = &UE->UE_sched_ctrl;
    if (sc->ul_failure)
      continue;
    /* DAAG: UE с положительным прогнозным backlog должен попасть в кандидаты
     * даже при estimated_ul_buffer == sched_ul_bytes (например, BSR=0, но
     * уже известен темп lambda). */
    const int pred_B = ul_pred_mode
                           ? ul_effective_backlog(nr_mac, sc, now_pred_slot)
                           : 0;
    if (sc->retrans_ul_harq.head >= 0 || ul_full_buffer ||
        sc->estimated_ul_buffer > sc->sched_ul_bytes ||
        (ul_pred_mode && pred_B > 0) ||
        sc->SR || nr_UE_is_to_be_scheduled(&nr_mac->frame_structure, UE, sched_frame, sched_slot,
                                           nr_mac->ulsch_max_frame_inactivity, ul_full_buffer))
      max_sched_ues++;
  }
  if (max_sched_ues > cap_dci)
    max_sched_ues = cap_dci;
  if (max_sched_ues > MAX_DCI_CORESET)
    max_sched_ues = MAX_DCI_CORESET;
  if (max_sched_ues < 2)
    max_sched_ues = 2;

  /* proportional fair scheduling algorithm */
   pf_ul(nr_mac, frame, slot, sched_frame, sched_slot, nr_mac->UE_info.connected_ue_list, max_sched_ues, num_beams, len);
  return true;
}

nr_pp_impl_ul nr_init_ulsch_preprocessor(int CC_id)
{
  /* during initialization: no mutex needed */
  /* in the PF algorithm, we have to use the TBsize to compute the coefficient.
   * This would include the number of DMRS symbols, which in turn depends on
   * the time domain allocation. In case we are in a mixed slot, we do not want
   * to recalculate all these values, and therefore we provide a look-up table
   * which should approximately(!) give us the TBsize. In particular, the
   * number of symbols, the number of DMRS symbols, and the exact Qm and R, are
   * not correct*/
  for (int mcsTableIdx = 0; mcsTableIdx < 5; ++mcsTableIdx) {
    for (int mcs = 0; mcs < 29; ++mcs) {
      if (mcs > 27 && (mcsTableIdx == 1 || mcsTableIdx == 3 || mcsTableIdx == 4))
        continue;
      const uint8_t Qm = nr_get_Qm_ul(mcs, mcsTableIdx);
      const uint16_t R = nr_get_code_rate_ul(mcs, mcsTableIdx);
      /* note: we do not update R/Qm based on low MCS or pi2BPSK */
      ul_pf_tbs[mcsTableIdx][mcs] = nr_compute_tbs(Qm,
                                                   R,
                                                   1, /* rbSize */
                                                   10, /* hypothetical number of slots */
                                                   0, /* N_PRB_DMRS * N_DMRS_SLOT */
                                                   0 /* N_PRB_oh, 0 for initialBWP */,
                                                   0 /* tb_scaling */,
                                                   1 /* nrOfLayers */)
                                    >> 3;
    }
  }
  return nr_ulsch_preprocessor;
}

void nr_schedule_ulsch(nr_mac_gnb_t *nr_mac, frame_t frame, slot_t slot,
                       nfapi_nr_ul_dci_request_t *ul_dci_req_all)
{
  /* already mutex protected: held in gNB_dlsch_ulsch_scheduler() */
  NR_SCHED_ENSURE_LOCKED(&nr_mac->sched_lock);

  /* Uplink data ONLY can be scheduled when the current slot is downlink slot,
   * because we have to schedule the DCI0 first before schedule uplink data */
  if (!is_dl_slot(slot, &nr_mac->frame_structure)) {
    LOG_D(NR_MAC, "Current slot %d is NOT DL slot, cannot schedule DCI0 for UL data\n", slot);
    return;
  }
  bool do_sched = nr_mac->pre_processor_ul(nr_mac, frame, slot);
  if (!do_sched)
    return;

  /* Мульти-CC: ul_dci_req_all — МАССИВ по CC (NFAPI_CC_MAX). DCI каждого UE
   * уходит в запрос ЕГО соты: CC_id = UE->UE_CC_id (принятая преамбула). */
  for (int cc = 0; cc < nr_mac->num_cc; cc++) {
    ul_dci_req_all[cc].SFN = frame;
    ul_dci_req_all[cc].Slot = slot;
  }
  /* a PDCCH PDU groups DCIs per BWP and CORESET. Save a pointer to each
   * allocated PDCCH so we can easily allocate UE's DCIs independent of any
   * CORESET order */
  nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu_coreset[MAX_NUM_CORESET] = {0};


  NR_UEs_t *UE_info = &nr_mac->UE_info;
  UE_iterator(UE_info->connected_ue_list, UE) {
    NR_UE_sched_ctrl_t *sched_ctrl = &UE->UE_sched_ctrl;

    UE->mac_stats.ul.current_bytes = 0;
    UE->mac_stats.ul.current_rbs = 0;

    if (sched_ctrl->ul_failure)
      continue;

    /* CC (сота) этого UE: его UL DCI пишется в запрос этого CC */
    const int CC_id = UE->UE_CC_id;
    if (CC_id < 0 || CC_id >= nr_mac->num_cc)
      continue;
    nfapi_nr_ul_dci_request_t *ul_dci_req = &ul_dci_req_all[CC_id];
    NR_ServingCellConfigCommon_t *scc = nr_mac->common_channels[CC_id].ServingCellConfigCommon;

    NR_UE_UL_BWP_t *current_BWP = &UE->current_UL_BWP;

    /* dynamic PUSCH values (RB alloc, MCS, hence R, Qm, TBS) that change in
     * every TTI are pre-populated by the preprocessor and used below */
    NR_sched_pusch_t *sched_pusch = &sched_ctrl->sched_pusch;
    LOG_D(NR_MAC,"UE %04x : sched_pusch->rbSize %d\n",UE->rnti,sched_pusch->rbSize);
    if (sched_pusch->rbSize <= 0)
      continue;

    /* Инвариант «грант внутри окна RIV» — тот же расчёт, что в config_uldci().
     * Если грант в окно не влезает (устаревший sched_pusch после смены BWP
     * или перенастройки), UL DCI закодировать нельзя: раньше это давало
     * AssertFatal в PRBalloc_to_locationandbandwidth0 и падение кампании.
     * Отменяем грант этого слота до распределения HARQ: данные остаются в
     * RLC/буфере UE, метрики не портятся. */
    if (sched_ctrl->search_space && sched_ctrl->search_space->searchSpaceType) {
      const NR_SearchSpace__searchSpaceType_PR ss_type =
          sched_ctrl->search_space->searchSpaceType->present;
      const uint16_t riv_bwp = dci_riv_bwp_ul(&UE->sc_info, current_BWP, ss_type);
      if (sched_pusch->rbStart + sched_pusch->rbSize > riv_bwp) {
        LOG_W(NR_MAC,
              "%d.%d [DCI BWP guard] UL rnti %04x: grant rbStart %d + rbSize %d "
              "does not fit the RIV window %d (bwp_size %d, dci_fmt %d, ss_type %d) - "
              "grant cancelled\n",
              frame, slot, UE->rnti, sched_pusch->rbStart, sched_pusch->rbSize,
              (int)riv_bwp, (int)current_BWP->BWPSize,
              (int)current_BWP->dci_format, (int)ss_type);
        sched_pusch->rbSize = 0;
        continue;
      }
    }

    uint16_t rnti = UE->rnti;
    sched_ctrl->SR = false;
    nr_mac_d2_ul_event(UE->uid, 4);   /* D2: UL-грант выдан (данные) */
    int8_t harq_id = sched_pusch->ul_harq_pid;
    if (harq_id < 0) {
      /* PP has not selected a specific HARQ Process, get a new one */
      harq_id = sched_ctrl->available_ul_harq.head;
      AssertFatal(harq_id >= 0,
                  "no free HARQ process available for UE %04x\n",
                  UE->rnti);
      remove_front_nr_list(&sched_ctrl->available_ul_harq);
      sched_pusch->ul_harq_pid = harq_id;
    } else {
      /* PP selected a specific HARQ process. Check whether it will be a new
       * transmission or a retransmission, and remove from the corresponding
       * list */
      if (sched_ctrl->ul_harq_processes[harq_id].round == 0)
        remove_nr_list(&sched_ctrl->available_ul_harq, harq_id);
      else
        remove_nr_list(&sched_ctrl->retrans_ul_harq, harq_id);
    }
    NR_UE_ul_harq_t *cur_harq = &sched_ctrl->ul_harq_processes[harq_id];
    DevAssert(!cur_harq->is_waiting);
    if (ul_harq_disabled(nr_mac)) {
      finish_nr_ul_harq(sched_ctrl, harq_id);
    } else {
      add_tail_nr_list(&sched_ctrl->feedback_ul_harq, harq_id);
      cur_harq->feedback_slot = sched_pusch->slot;
      cur_harq->is_waiting = true;
    }

    /* Statistics */
    AssertFatal(cur_harq->round < nr_mac->ul_bler.harq_round_max, "Indexing ulsch_rounds[%d] is out of bounds\n", cur_harq->round);
    UE->mac_stats.ul.rounds[cur_harq->round]++;
    if (cur_harq->round == 0) {
      UE->mac_stats.ulsch_total_bytes_scheduled += sched_pusch->tb_size;
      /* Save information on MCS, TBS etc for the current initial transmission
       * so we have access to it when retransmitting */
      cur_harq->sched_pusch = *sched_pusch;
      /* save which time allocation and nrOfLayers have been used, to be used on
       * retransmissions */
      cur_harq->sched_pusch.time_domain_allocation = sched_pusch->time_domain_allocation;
      cur_harq->sched_pusch.nrOfLayers = sched_pusch->nrOfLayers;
      cur_harq->sched_pusch.tpmi = sched_pusch->tpmi;
      sched_ctrl->sched_ul_bytes += sched_pusch->tb_size;
      sched_ctrl->ul_granted_bytes += sched_pusch->tb_size;  /* честный счётчик */
      UE->mac_stats.ul.total_rbs += sched_pusch->rbSize;
      nr_mac->counters.cc_ul_rbs[CC_id] += sched_pusch->rbSize;
    } else {
      LOG_D(NR_MAC,
            "%d.%2d UL retransmission RNTI %04x sched %d.%2d HARQ PID %d round %d NDI %d\n",
            frame,
            slot,
            rnti,
            sched_pusch->frame,
            sched_pusch->slot,
            harq_id,
            cur_harq->round,
            cur_harq->ndi);
      UE->mac_stats.ul.total_rbs_retx += sched_pusch->rbSize;
    }
    UE->mac_stats.ul.current_bytes = sched_pusch->tb_size;
    UE->mac_stats.ul.current_rbs = sched_pusch->rbSize;
    sched_ctrl->last_ul_frame = sched_pusch->frame;
    sched_ctrl->last_ul_slot = sched_pusch->slot;

    LOG_D(NR_MAC,
          "ULSCH/PUSCH: %4d.%2d RNTI %04x UL sched %4d.%2d DCI L %d start %2d RBS %3d startSymbol %2d nb_symbol %2d dmrs_pos %x MCS Table %2d MCS %2d nrOfLayers %2d num_dmrs_cdm_grps_no_data %2d TBS %4d HARQ PID %2d round %d RV %d NDI %d est %6d sched %6d est BSR %6d TPC %d\n",
          frame,
          slot,
          rnti,
          sched_pusch->frame,
          sched_pusch->slot,
          sched_ctrl->aggregation_level,
          sched_pusch->rbStart,
          sched_pusch->rbSize,
          sched_pusch->tda_info.startSymbolIndex,
          sched_pusch->tda_info.nrOfSymbols,
          sched_pusch->dmrs_info.ul_dmrs_symb_pos,
          current_BWP->mcs_table,
          sched_pusch->mcs,
          sched_pusch->nrOfLayers,
          sched_pusch->dmrs_info.num_dmrs_cdm_grps_no_data,
          sched_pusch->tb_size,
          harq_id,
          cur_harq->round,
          1, // nr_get_rv(cur_harq->round % 4)
          cur_harq->ndi,
          sched_ctrl->estimated_ul_buffer,
          sched_ctrl->sched_ul_bytes,
          sched_ctrl->estimated_ul_buffer - sched_ctrl->sched_ul_bytes,
          sched_ctrl->tpc0);

    /* PUSCH in a later slot, but corresponding DCI now! */
    const int index = ul_buffer_index(sched_pusch->frame,
                                      sched_pusch->slot,
                                      nr_mac->frame_structure.numb_slots_frame,
                                      nr_mac->UL_tti_req_ahead_size);
    nfapi_nr_ul_tti_request_t *future_ul_tti_req =
        &nr_mac->UL_tti_req_ahead[UE->UE_CC_id][index];
    if (future_ul_tti_req->SFN != sched_pusch->frame || future_ul_tti_req->Slot != sched_pusch->slot)
      LOG_W(NR_MAC,
            "%d.%d future UL_tti_req's frame.slot %d.%d does not match PUSCH %d.%d\n",
            frame, slot,
            future_ul_tti_req->SFN,
            future_ul_tti_req->Slot,
            sched_pusch->frame,
            sched_pusch->slot);
    AssertFatal(future_ul_tti_req->n_pdus <
                sizeof(future_ul_tti_req->pdus_list) / sizeof(future_ul_tti_req->pdus_list[0]),
                "Invalid future_ul_tti_req->n_pdus %d\n", future_ul_tti_req->n_pdus);

    future_ul_tti_req->pdus_list[future_ul_tti_req->n_pdus].pdu_type = NFAPI_NR_UL_CONFIG_PUSCH_PDU_TYPE;
    future_ul_tti_req->pdus_list[future_ul_tti_req->n_pdus].pdu_size = sizeof(nfapi_nr_pusch_pdu_t);  
    nfapi_nr_pusch_pdu_t *pusch_pdu = prepare_pusch_pdu(future_ul_tti_req,
                                                        UE,
                                                        scc,
                                                        sched_pusch,
                                                        current_BWP->transform_precoding,
                                                        harq_id,
                                                        cur_harq->round,
                                                        current_BWP->pusch_Config && current_BWP->pusch_Config->frequencyHopping,
                                                        rnti);
    future_ul_tti_req->n_pdus += 1;

    LOG_D(NR_MAC,
          "%4d.%2d Scheduling UE specific PUSCH for sched %d.%d, ul_tti_req %d.%d\n",
          frame,
          slot,
          sched_pusch->frame,
          sched_pusch->slot,
          future_ul_tti_req->SFN,
          future_ul_tti_req->Slot);


    // Calacualte the normalized tx_power for PHR
    long *deltaMCS = current_BWP->pusch_Config ? current_BWP->pusch_Config->pusch_PowerControl->deltaMCS : NULL;
    int tbs_bits = pusch_pdu->pusch_data.tb_size << 3;
    sched_pusch->phr_txpower_calc = compute_ph_factor(current_BWP->scs,
                                                      tbs_bits,
                                                      sched_pusch->rbSize,
                                                      sched_pusch->nrOfLayers,
                                                      sched_pusch->tda_info.nrOfSymbols,
                                                      sched_pusch->dmrs_info.N_PRB_DMRS * sched_pusch->dmrs_info.num_dmrs_symb,
                                                      deltaMCS,
                                                      false);

    /* look up the PDCCH PDU for this BWP and CORESET. If it does not exist,
     * create it */
    NR_SearchSpace_t *ss = sched_ctrl->search_space;
    NR_ControlResourceSet_t *coreset = sched_ctrl->coreset;
    const int coresetid = coreset->controlResourceSetId;
    nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu = pdcch_pdu_coreset[coresetid];
    if (!pdcch_pdu) {
      nfapi_nr_ul_dci_request_pdus_t *ul_dci_request_pdu = &ul_dci_req->ul_dci_pdu_list[ul_dci_req->numPdus];
      memset(ul_dci_request_pdu, 0, sizeof(nfapi_nr_ul_dci_request_pdus_t));
      ul_dci_request_pdu->PDUType = NFAPI_NR_DL_TTI_PDCCH_PDU_TYPE;
      ul_dci_request_pdu->PDUSize = (uint8_t)(4+sizeof(nfapi_nr_dl_tti_pdcch_pdu));
      pdcch_pdu = &ul_dci_request_pdu->pdcch_pdu.pdcch_pdu_rel15;
      ul_dci_req->numPdus += 1;
      nr_configure_pdcch(pdcch_pdu, coreset, &sched_ctrl->sched_pdcch);
      pdcch_pdu_coreset[coresetid] = pdcch_pdu;
    }

    LOG_D(NR_MAC,"Configuring ULDCI/PDCCH in %d.%d at CCE %d, rnti %04x\n", frame,slot,sched_ctrl->cce_index,rnti);

    /* Fill PDCCH DL DCI PDU */
    nfapi_nr_dl_dci_pdu_t *dci_pdu = prepare_dci_pdu(pdcch_pdu,
                                                     scc,
                                                     ss,
                                                     coreset,
                                                     sched_ctrl->aggregation_level,
                                                     sched_ctrl->cce_index,
                                                     UE->UE_beam_index,
                                                     rnti);
    pdcch_pdu->numDlDci++;

    dci_pdu_rel15_t uldci_payload;
    memset(&uldci_payload, 0, sizeof(uldci_payload));
    if (current_BWP->dci_format == NR_UL_DCI_FORMAT_0_1)
      LOG_D(NR_MAC_DCI,
            "add ul dci harq %d for %d.%d %d.%d round %d\n",
            harq_id,
            frame,
            slot,
            sched_pusch->frame,
            sched_pusch->slot,
            sched_ctrl->ul_harq_processes[harq_id].round);

    // If nrOfLayers is the same as in srs_feedback, we use the best TPMI, i.e. the one in srs_feedback.
    // Otherwise, we use the valid TPMI that we saved in the first transmission.
    int *tpmi = NULL;
    if (pusch_pdu->nrOfLayers != (sched_ctrl->srs_feedback.ul_ri + 1))
      tpmi = &sched_pusch->tpmi;
    config_uldci(&UE->sc_info,
                 pusch_pdu,
                 &uldci_payload,
                 &sched_ctrl->srs_feedback,
                 tpmi,
                 sched_pusch->time_domain_allocation,
                 UE->UE_sched_ctrl.tpc0,
                 cur_harq->ndi,
                 current_BWP,
                 ss->searchSpaceType->present);

    // Reset TPC to 0 dB to not request new gain multiple times before computing new value for SNR
    UE->UE_sched_ctrl.tpc0 = 1;

    fill_dci_pdu_rel15(&UE->sc_info,
                       &UE->current_DL_BWP,
                       current_BWP,
                       dci_pdu,
                       &uldci_payload,
                       current_BWP->dci_format,
                       TYPE_C_RNTI_,
                       current_BWP->bwp_id,
                       ss,
                       coreset,
                       UE->pdsch_HARQ_ACK_Codebook,
                       nr_mac->cset0_bwp_size);

    memset(sched_pusch, 0, sizeof(*sched_pusch));
  }
}
