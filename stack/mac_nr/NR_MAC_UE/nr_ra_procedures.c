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

/*! \file ra_procedures.c
 * \brief Routines for UE MAC-layer Random Access procedures (TS 38.321, Release 15)
 * \author R. Knopp, Navid Nikaein, Guido Casati
 * \date 2019
 * \version 0.1
 * \company Eurecom
 * \email: knopp@eurecom.fr navid.nikaein@eurecom.fr, guido.casati@iis.fraunhofer.de
 * \note
 * \warning
 */

/* RRC */
// #include "RRC/NR_UE/L2_interface_ue.h"

/* MAC */
#include "nr_mac.h"
#include "mac_proto.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "time_meas.h"
#include "nr_rrc_ue_defs.h"

#include <math.h>
#include "ue/ue_api.h"
#include "NR_UL-CCCH-Message.h"
#include "stack/rrc_nr/rrc.h"

int16_t get_prach_tx_power(nr_mac_ue_t *mac)
{
  RA_config_t *ra = &mac->ra;
  int16_t pathloss = compute_nr_SSB_PL(mac, mac->ssb_measurements.ssb_rsrp_dBm);
  int16_t ra_preamble_rx_power = (int16_t)(ra->prach_resources.ra_preamble_rx_target_power + pathloss);
  return min(ra->prach_resources.Pc_max, ra_preamble_rx_power);
}

static void set_preambleTransMax(RA_config_t *ra, long preambleTransMax)
{
  switch (preambleTransMax) {
    case 0:
      ra->preambleTransMax = 3;
      break;
    case 1:
      ra->preambleTransMax = 4;
      break;
    case 2:
      ra->preambleTransMax = 5;
      break;
    case 3:
      ra->preambleTransMax = 6;
      break;
    case 4:
      ra->preambleTransMax = 7;
      break;
    case 5:
      ra->preambleTransMax = 8;
      break;
    case 6:
      ra->preambleTransMax = 10;
      break;
    case 7:
      ra->preambleTransMax = 20;
      break;
    case 8:
      ra->preambleTransMax = 50;
      break;
    case 9:
      ra->preambleTransMax = 100;
      break;
    case 10:
      ra->preambleTransMax = 200;
      break;
    default:
      AssertFatal(false, "Invalid preambleTransMax\n");
  }
}

static int get_Msg3SizeGroupA(long ra_Msg3SizeGroupA)
{
  int bits = 0;
  switch (ra_Msg3SizeGroupA) {
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b56:
      bits = 56;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b144:
      bits = 144;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b208:
      bits = 208;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b256:
      bits = 256;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b282:
      bits = 282;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b480:
      bits = 480;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b640:
      bits = 640;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b800:
      bits = 800;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b1000:
      bits = 1000;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__ra_Msg3SizeGroupA_b72:
      bits = 72;
      break;
    default:
      AssertFatal(false, "Unknown ra-Msg3SizeGroupA %lu\n", ra_Msg3SizeGroupA);
  }
  return bits / 8; // returning bytes
}

static int get_messagePowerOffsetGroupB(long messagePowerOffsetGroupB)
{
  int pow_offset = 0;
  switch (messagePowerOffsetGroupB) {
    case NR_RACH_ConfigCommon__groupBconfigured__messagePowerOffsetGroupB_minusinfinity:
      pow_offset = INT_MIN;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__messagePowerOffsetGroupB_dB0:
      pow_offset = 0;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__messagePowerOffsetGroupB_dB5:
      pow_offset = 5;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__messagePowerOffsetGroupB_dB8:
      pow_offset = 8;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__messagePowerOffsetGroupB_dB10:
      pow_offset = 10;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__messagePowerOffsetGroupB_dB12:
      pow_offset = 12;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__messagePowerOffsetGroupB_dB15:
      pow_offset = 15;
      break;
    case NR_RACH_ConfigCommon__groupBconfigured__messagePowerOffsetGroupB_dB18:
      pow_offset = 18;
      break;
    default:
      AssertFatal(false, "Unknown messagePowerOffsetGroupB %lu\n", messagePowerOffsetGroupB);
  }
  return pow_offset;
}

static void select_preamble_group(nr_mac_ue_t *mac)
{
  RA_config_t *ra = &mac->ra;
  // TODO if the RA_TYPE is switched from 2-stepRA to 4-stepRA

  if (!ra->Msg3_buffer) { // if Msg3 buffer is empty
    NR_RACH_ConfigCommon_t *nr_rach_ConfigCommon = mac->current_UL_BWP->rach_ConfigCommon;
    if (nr_rach_ConfigCommon && nr_rach_ConfigCommon->groupBconfigured) { // if Random Access Preambles group B is configured
      struct NR_RACH_ConfigCommon__groupBconfigured *groupB = nr_rach_ConfigCommon->groupBconfigured;
      // if the potential Msg3 size (UL data available for transmission plus MAC subheader(s) and,
      // where required, MAC CEs) is greater than ra-Msg3SizeGroupA
      // if the pathloss is less than PCMAX (of the Serving Cell performing the Random Access Procedure)
      // – preambleReceivedTargetPower – msg3-DeltaPreamble – messagePowerOffsetGroupB
      int groupB_pow_offset = get_messagePowerOffsetGroupB(groupB->messagePowerOffsetGroupB);
      int PLThreshold = ra->prach_resources.Pc_max - ra->preambleRxTargetPower - ra->msg3_deltaPreamble - groupB_pow_offset;
      int pathloss = compute_nr_SSB_PL(mac, mac->ssb_measurements.ssb_rsrp_dBm);
      // TODO if the Random Access procedure was initiated for the CCCH logical channel and the CCCH SDU size
      // plus MAC subheader is greater than ra-Msg3SizeGroupA
      if (ra->Msg3_size > get_Msg3SizeGroupA(groupB->ra_Msg3SizeGroupA) && pathloss < PLThreshold)
        ra->RA_GroupA = false;
      else
        ra->RA_GroupA = true;
    } else
      ra->RA_GroupA = true;
  }
  // else if Msg3 is being retransmitted, we keep what used in first transmission of Msg3
}

static ssb_ro_preambles_t get_ssb_ro_preambles_4step(struct NR_RACH_ConfigCommon__ssb_perRACH_OccasionAndCB_PreamblesPerSSB *config)
{
  ssb_ro_preambles_t ret = {0};
  switch (config->present) {
    case NR_RACH_ConfigCommon__ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR_oneEighth:
      ret.ssb_per_ro = 0.125;
      ret.preambles_per_ssb = (config->choice.oneEighth + 1) << 2;
      break;
    case NR_RACH_ConfigCommon__ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR_oneFourth:
      ret.ssb_per_ro = 0.25;
      ret.preambles_per_ssb = (config->choice.oneFourth + 1) << 2;
      break;
    case NR_RACH_ConfigCommon__ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR_oneHalf:
      ret.ssb_per_ro = 0.5;
      ret.preambles_per_ssb = (config->choice.oneHalf + 1) << 2;
      break;
    case NR_RACH_ConfigCommon__ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR_one:
      ret.ssb_per_ro = 1;
      ret.preambles_per_ssb = (config->choice.one + 1) << 2;
      break;
    case NR_RACH_ConfigCommon__ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR_two:
      ret.ssb_per_ro = 2;
      ret.preambles_per_ssb = (config->choice.two + 1) << 2;
      break;
    case NR_RACH_ConfigCommon__ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR_four:
      ret.ssb_per_ro = 4;
      ret.preambles_per_ssb = config->choice.four;
      break;
    case NR_RACH_ConfigCommon__ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR_eight:
      ret.ssb_per_ro = 8;
      ret.preambles_per_ssb = config->choice.eight;
      break;
    case NR_RACH_ConfigCommon__ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR_sixteen:
      ret.ssb_per_ro = 16;
      ret.preambles_per_ssb = config->choice.sixteen;
      break;
    default:
      AssertFatal(false, "Invalid ssb_perRACH_OccasionAndCB_PreamblesPerSSB\n");
  }
  LOG_D(NR_MAC, "SSB per RO %f preambles per SSB %d\n", ret.ssb_per_ro, ret.preambles_per_ssb);
  return ret;
}

static ssb_ro_preambles_t get_ssb_ro_preambles_2step(struct NR_RACH_ConfigCommonTwoStepRA_r16__msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16 *config)
{
  ssb_ro_preambles_t ret = {0};
  switch (config->present) {
    case NR_RACH_ConfigCommonTwoStepRA_r16__msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16_PR_oneEighth :
      ret.ssb_per_ro = 0.125;
      ret.preambles_per_ssb = (config->choice.oneEighth + 1) << 2;
      break;
    case NR_RACH_ConfigCommonTwoStepRA_r16__msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16_PR_oneFourth :
      ret.ssb_per_ro = 0.25;
      ret.preambles_per_ssb = (config->choice.oneFourth + 1) << 2;
      break;
    case NR_RACH_ConfigCommonTwoStepRA_r16__msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16_PR_oneHalf :
      ret.ssb_per_ro = 0.5;
      ret.preambles_per_ssb = (config->choice.oneHalf + 1) << 2;
      break;
    case NR_RACH_ConfigCommonTwoStepRA_r16__msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16_PR_one :
      ret.ssb_per_ro = 1;
      ret.preambles_per_ssb = (config->choice.one + 1) << 2;
      break;
    case NR_RACH_ConfigCommonTwoStepRA_r16__msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16_PR_two :
      ret.ssb_per_ro = 2;
      ret.preambles_per_ssb = (config->choice.two + 1) << 2;
      break;
    case NR_RACH_ConfigCommonTwoStepRA_r16__msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16_PR_four :
      ret.ssb_per_ro = 4;
      ret.preambles_per_ssb = config->choice.four;
      break;
    case NR_RACH_ConfigCommonTwoStepRA_r16__msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16_PR_eight :
      ret.ssb_per_ro = 8;
      ret.preambles_per_ssb = config->choice.eight;
      break;
    case NR_RACH_ConfigCommonTwoStepRA_r16__msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16_PR_sixteen :
      ret.ssb_per_ro = 16;
      ret.preambles_per_ssb = config->choice.sixteen;
      break;
    default :
      AssertFatal(false, "Invalid msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16\n");
  }
  return ret;
}

/* Следующее псевдослучайное число RA-процедур UE (детерминированный
 * xorshift32). state инициализируется ненулевым seed'ом по id UE, поэтому
 * выбор преамбулы/RO воспроизводим между прогонами. */
static inline uint32_t ra_rng_next(uint32_t *state, uint32_t seed_fallback)
{
  uint32_t x = *state ? *state : (0x9E3779B9u ^ seed_fallback);
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  *state = x;
  return x;
}

static void config_preamble_index(nr_mac_ue_t *mac)
{
  RA_config_t *ra = &mac->ra;
  /* Псевдослучайный, но детерминированный выбор преамбулы: раньше seed брался
   * из rdtsc() (реальное время CPU) — прогоны одного конфига расходились. */

  /* RACH-конфигурация читается из активной UL BWP, а если её там нет
   * (dedicated BWP после RRCSetup/restore) — из initial UL BWP (bwp-Id 0),
   * ровно как в init_RA() и в PHY-конфиге PRACH (config_ue.c читает
   * scc->uplinkConfigCommon->initialUplinkBWP). */
  NR_UE_UL_BWP_t *rach_bwp = mac->current_UL_BWP;
  if (!rach_bwp || !rach_bwp->rach_ConfigCommon)
    rach_bwp = get_ul_bwp_structure(mac, 0, false);
  NR_RACH_ConfigCommon_t *nr_rach_ConfigCommon =
      rach_bwp ? rach_bwp->rach_ConfigCommon : NULL;
  /* Защита от NULL: RA не должен ронять прогон. Если конфигурации нет ни в
   * активной, ни в initial BWP — это ошибка конфигурирования, а не повод для
   * SIGSEGV; выбираем безопасный детерминированный минимум и продолжаем. */
  if (!nr_rach_ConfigCommon) {
    LOG_E(MAC,
          "[UE %d] RA: rach-ConfigCommon is NULL in active and initial UL BWP — "
          "using fallback 1 SSB/RO, 1 preamble\n",
          mac->id);
    ra->ssb_ro_config = (ssb_ro_preambles_t){.ssb_per_ro = 1, .preambles_per_ssb = 1};
    ra->RA_GroupA = true;
    ra->ra_PreambleIndex = 1;
    return;
  }
  int nb_of_preambles = 64;
  bool groupBconfigured = false;
  int preamb_ga = 0;
  if (ra->ra_type == RA_4_STEP) {
    AssertFatal(nr_rach_ConfigCommon->ssb_perRACH_OccasionAndCB_PreamblesPerSSB,
                "Not expeting ssb_perRACH_OccasionAndCB_PreamblesPerSSB to be NULL here\n");
    ra->ssb_ro_config = get_ssb_ro_preambles_4step(nr_rach_ConfigCommon->ssb_perRACH_OccasionAndCB_PreamblesPerSSB);
    if (nr_rach_ConfigCommon->totalNumberOfRA_Preambles)
      nb_of_preambles = *nr_rach_ConfigCommon->totalNumberOfRA_Preambles;
    // Amongst the contention-based Random Access Preambles associated with an SSB the first numberOfRA-PreamblesGroupA
    // included in groupBconfigured Random Access Preambles belong to Random Access Preambles group A.
    // The remaining Random Access Preambles associated with the SSB belong to Random Access Preambles group B (if configured)
    select_preamble_group(mac);
    if (nr_rach_ConfigCommon->groupBconfigured) {
      groupBconfigured = true;
      preamb_ga = nr_rach_ConfigCommon->groupBconfigured->numberOfRA_PreamblesGroupA;
    }
  } else {
    AssertFatal(rach_bwp->msgA_ConfigCommon_r16,
                "2-step RA without msgA-ConfigCommon in UL BWP (UE %d)\n", mac->id);
    NR_RACH_ConfigCommonTwoStepRA_r16_t *twostep = &rach_bwp->msgA_ConfigCommon_r16->rach_ConfigCommonTwoStepRA_r16;
    AssertFatal(twostep->groupB_ConfiguredTwoStepRA_r16 == NULL, "GroupB preambles not supported for 2-step RA\n");
    ra->RA_GroupA = true;
    // The field is mandatory present if the 2-step random access type occasions are shared with 4-step random access type,
    // otherwise the field is not present
    bool sharedROs = twostep->msgA_CB_PreamblesPerSSB_PerSharedRO_r16 != NULL;
    AssertFatal(sharedROs == false, "Shared ROs between 2- and 4-step RA not supported\n");

    // For Type-2 random access procedure with separate configuration of PRACH occasions with Type-1 random access procedure
    // configuration by msgA-SSB-PerRACH-OccasionAndCB-PreamblesPerSSB when provided;
    // otherwise, by ssb-perRACH-OccasionAndCB-PreamblesPerSSB
    if (twostep->msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16)
      ra->ssb_ro_config = get_ssb_ro_preambles_2step(twostep->msgA_SSB_PerRACH_OccasionAndCB_PreamblesPerSSB_r16);
    else
      ra->ssb_ro_config = get_ssb_ro_preambles_4step(nr_rach_ConfigCommon->ssb_perRACH_OccasionAndCB_PreamblesPerSSB);
    if (twostep->msgA_TotalNumberOfRA_Preambles_r16)
      nb_of_preambles = *twostep->msgA_TotalNumberOfRA_Preambles_r16;
  }

  int groupOffset = 0;
  if (groupBconfigured) {
    AssertFatal(preamb_ga < nb_of_preambles, "Nb of preambles for groupA not compatible with total number of preambles\n");
    if (!ra->RA_GroupA) { // groupB
      groupOffset = preamb_ga;
      nb_of_preambles = nb_of_preambles - preamb_ga;
    } else {
      nb_of_preambles = preamb_ga;
    }
  }
  int pream_per_ssb = min(ra->ssb_ro_config.preambles_per_ssb, nb_of_preambles);
  int rand_preamb = (int)(ra_rng_next(&ra->proc_rng, (uint32_t)(mac->id + 1)) % (uint32_t)pream_per_ssb);
  if (ra->ssb_ro_config.ssb_per_ro < 1)
    ra->ra_PreambleIndex = groupOffset + rand_preamb;
  else {
    int ssb_pr_idx = mac->ssb_list.nb_ssb_per_index[mac->mib_ssb] % (int)ra->ssb_ro_config.ssb_per_ro;
    ra->ra_PreambleIndex = groupOffset + (ssb_pr_idx * ra->ssb_ro_config.preambles_per_ssb) + rand_preamb;
  }
}

static void configure_ra_preamble(nr_mac_ue_t *mac)
{
  RA_config_t *ra = &mac->ra;
  int ssb = -1; // init as not selected
  ra->ro_mask_index = -1; // init as not selected
  NR_RACH_ConfigDedicated_t *rach_ConfigDedicated = ra->rach_ConfigDedicated;
  if (ra->ra_type == RA_4_STEP) {
    // TODO if the Random Access procedure was initiated for SpCell beam failure recovery
    // TODO if the Random Access procedure was initiated for SI request

    if (ra->pdcch_order.active && ra->pdcch_order.preamble_index != 0xb000000) {
      // set the PREAMBLE_INDEX to the signalled ra-PreambleIndex;
      ra->ra_PreambleIndex = ra->pdcch_order.preamble_index;
      // select the SSB signalled by PDCCH
      ssb = ra->pdcch_order.ssb_index;
      ra->ro_mask_index = ra->pdcch_order.prach_mask;
    } else if (rach_ConfigDedicated && rach_ConfigDedicated->cfra) {
      NR_CFRA_t *cfra = rach_ConfigDedicated->cfra;
      AssertFatal(cfra->occasions == NULL, "Dedicated PRACH occasions for CFRA not supported\n");
      AssertFatal(cfra->resources.present == NR_CFRA__resources_PR_ssb, "SSB-based CFRA supported only\n");
      struct NR_CFRA__resources__ssb *ssb_list = cfra->resources.choice.ssb;
      for (int i = 0; i < ssb_list->ssb_ResourceList.list.count; i++) {
        NR_CFRA_SSB_Resource_t *res = ssb_list->ssb_ResourceList.list.array[i];
        // TODO select an SSB with SS-RSRP above rsrp-ThresholdSSB amongst the associated SSBs
        if (res->ssb == mac->mib_ssb) {
          ssb = mac->mib_ssb;
          // set the PREAMBLE_INDEX to a ra-PreambleIndex corresponding to the selected SSB
          ra->ra_PreambleIndex = res->ra_PreambleIndex;
          ra->ro_mask_index = ssb_list->ra_ssb_OccasionMaskIndex;
          break;
        }
      }
        } else { // for the contention-based Random Access preamble selection
      // TODO if at least one of the SSBs with SS-RSRP above rsrp-ThresholdSSB is available
      // else select any SSB
      /* Multi-beam / multi-CC: steer the UE onto the SSB that maps to its
       * configured cell (cc_index == desired beam for beam-count <= 4). */
      ssb = (mac->cc_index >= 0 && mac->cc_index < mac->ssb_list.nb_tx_ssb)
                ? mac->cc_index
                : mac->mib_ssb;
      config_preamble_index(mac);
    }
  } else { // 2-step RA
    // if the contention-free 2-step RA type Resources associated with SSBs have been explicitly provided in rach-ConfigDedicated
    // TODO and at least one SSB with SS-RSRP above msgA-RSRP-ThresholdSSB amongst the associated SSBs is available
    if (ra->cfra) {
      AssertFatal(rach_ConfigDedicated->ext1 && rach_ConfigDedicated->ext1->cfra_TwoStep_r16,
                  "Two-step CFRA should be configured here\n");
      NR_CFRA_TwoStep_r16_t *cfra = rach_ConfigDedicated->ext1->cfra_TwoStep_r16;
      AssertFatal(cfra->occasionsTwoStepRA_r16 == NULL, "Dedicated PRACH occasions for CFRA not supported\n");
      for (int i = 0; i < cfra->resourcesTwoStep_r16.ssb_ResourceList.list.count; i++) {
        NR_CFRA_SSB_Resource_t *res = cfra->resourcesTwoStep_r16.ssb_ResourceList.list.array[i];
        if (res->ssb == mac->mib_ssb) {
          ssb = mac->mib_ssb;
          // set the PREAMBLE_INDEX to a ra-PreambleIndex corresponding to the selected SSB
          ra->ra_PreambleIndex = res->ra_PreambleIndex;
          ra->ro_mask_index = cfra->resourcesTwoStep_r16.ra_ssb_OccasionMaskIndex;
          break;
        }
      }
        } else { // for the contention-based Random Access Preamble selection
      // TODO if at least one of the SSBs with SS-RSRP above msgA-RSRP-ThresholdSSB is available
      // else select any SSB
      ssb = (mac->cc_index >= 0 && mac->cc_index < mac->ssb_list.nb_tx_ssb)
                ? mac->cc_index
                : mac->mib_ssb;
      config_preamble_index(mac);
    }
  }
  AssertFatal(ssb >= 0, "Something wrong! RA resource selection didn't set any SSB\n");
  // setting the RA ssb value as the progressive number of SSB transmitted
  // non-transmitted SSBs are not taken into account
  int ssb_idx = mac->ssb_list.nb_ssb_per_index[ssb];
  ra->new_ssb = ssb != ssb_idx ? true : false;
  ra->ra_ssb = ssb_idx;

  // TODO not sure how to handle the RO mask when it is limiting the RO occasions
  AssertFatal(ra->ro_mask_index <= 0, "Handling of RACH occasion masking indication not implemented\n");
}

static bool check_mixed_slot_prach(frame_structure_t *fs, int slot, int start_prach, int end_prach)
{
  bool is_mixed = is_mixed_slot(slot, fs);
  if (is_mixed) {
    tdd_bitmap_t *bitmap = &fs->period_cfg.tdd_slot_bitmap[slot % fs->numb_slots_period];
    if (bitmap->num_ul_symbols == 0)
      return false;
    int ul_end = NR_NUMBER_OF_SYMBOLS_PER_SLOT - 1;
    int ul_start = NR_NUMBER_OF_SYMBOLS_PER_SLOT - bitmap->num_ul_symbols;
    if (start_prach < ul_start || end_prach > ul_end)
      return false;
  }
  return true;
}

static void select_prach_occasion(RA_config_t *ra,
                                  int nb_tx_ssb,
                                  int n,
                                  prach_occasion_info_t ra_occasions_period[n],
                                  int num_ra_occasions_period,
                                  int ue_id)
{
  /* Выбор RO псевдослучайный, но детерминированный (раньше — rdtsc-seed). */
  int num_ros_per_ssb = 0;
  int idx_ssb = 0;
  int temp_idx = 0;
  if (ra->ssb_ro_config.ssb_per_ro < 1) {
    num_ros_per_ssb = (int)(1 / ra->ssb_ro_config.ssb_per_ro);
    idx_ssb = (int)(ra_rng_next(&ra->proc_rng, (uint32_t)(ue_id + 1)) % (uint32_t)num_ros_per_ssb);
    temp_idx = ra->ra_ssb * num_ros_per_ssb + idx_ssb;
  } else {
    int ssb_per_ro = nb_tx_ssb < ra->ssb_ro_config.ssb_per_ro ? nb_tx_ssb : ra->ssb_ro_config.ssb_per_ro;
    num_ros_per_ssb = ra->association_periods * ssb_per_ro * num_ra_occasions_period / nb_tx_ssb;
    idx_ssb = (int)(ra_rng_next(&ra->proc_rng, (uint32_t)(ue_id + 1)) % (uint32_t)num_ros_per_ssb);
    int eq_ssb = ra->ra_ssb + (idx_ssb * nb_tx_ssb);
    temp_idx = eq_ssb / ra->ssb_ro_config.ssb_per_ro;
  }
  int ro_index = temp_idx % num_ra_occasions_period;
  int ass_period_idx = temp_idx / num_ra_occasions_period;
  /* Развести UE по разным PRACH-occasion'ам: gNB формирует RAR (Msg2) с одним
   * RAPID на RA-RNTI, поэтому если два UE выбирают один occasion (одинаковый
   * RA-RNTI), один из них получит чужой RAPID и не сможет завершить RA.
   * Смещение по ue_id делает occasion'ы различных UE несовпадающими. */
  if (num_ra_occasions_period > 0)
    ro_index = (ro_index + ue_id) % num_ra_occasions_period;
  ra->sched_ro_info = ra_occasions_period[ro_index];
  ra->sched_ro_info.association_period_idx = ass_period_idx;
}

static void configure_prach_occasions(nr_mac_ue_t *mac, int scs)
{
  RA_config_t *ra = &mac->ra;
  int num_ra_occasions_period = 0;
  frame_structure_t *fs = &mac->frame_structure;
  nr_prach_info_t prach_info =  get_nr_prach_occasion_info_from_index(ra->ra_config_index, mac->frequency_range, fs->frame_type);
  int max_num_occasions = prach_info.N_RA_sfn * prach_info.N_t_slot * prach_info.N_RA_slot * ra->num_fd_occasions;
  prach_occasion_info_t ra_occasions_period[max_num_occasions];
  // Number of PRACH slots within a subframe (or 60kHz slot) to be taken into account only for 30 and 120kHz
  // as defined in 5.3.2 of 211
  int prach_slots_in_sf = (scs == 1 || scs == 3) ? prach_info.N_RA_slot : 1;
  uint64_t temp_s_map = prach_info.s_map;
  int n_frames = prach_info.y2 == -1 ? 1 : 2;
  for (int n = 0; n < n_frames; n++) {
    int sf = 0;
    for (int s = 0; s < prach_info.N_RA_sfn; s++) { // subframe/60kHz slot occasions in period
      while (((temp_s_map >> sf) & 0x01) == 0)
        sf++;
      int sl = sf;
      for (int i = 0; i < prach_slots_in_sf; i++) { // slot per subframe/60kHz slot
        int add_slot = i;
        if (scs == 1 || scs == 3) {
          sl *= 2;
          // if only 1 slot per subframe (or 60kHz slot) in case of 30 or 120kHz it's the odd one
          // as defined in 5.3.2 of 211
          if (((prach_info.format & 0xff) > 3) && prach_slots_in_sf == 1)
            add_slot = 1;
        }
        int slot = sl + add_slot;
        if (!is_ul_slot(slot, fs))
          continue; // valid PRACH occasion only if slot is UL
        for (int t = 0; t < prach_info.N_t_slot; t++) { // td occasions within a slot
          // see 5.3.2 in 211
          int temp_format = prach_info.format >> 8; // B1, B2 or B3 if A1/B1, A2/B2 or A3/B3 formats in tables
          if (t != prach_info.N_t_slot - 1 || temp_format == 0xff)
            temp_format = prach_info.format & 0xff;
          int start_symbol = prach_info.start_symbol + t * prach_info.N_dur;
          int end_symbol = start_symbol + prach_info.N_dur;
          // valid occasion only if PRACH symbols are UL symbols in mixed slot
          if (fs->frame_type == TDD && !check_mixed_slot_prach(fs, slot, start_symbol, end_symbol))
            continue;
          for (int f = 0; f < ra->num_fd_occasions; f++) { // fd occasions
            ra_occasions_period[num_ra_occasions_period] =
                (prach_occasion_info_t){.slot = slot,
                                        .frame_info[0] = prach_info.x,
                                        .frame_info[1] = n == 0 ? prach_info.y : prach_info.y2,
                                        .start_symbol = start_symbol,
                                        .fdm = f,
                                        .format = temp_format};
            LOG_D(NR_MAC,
                  "RA occasion %d: slot %d start symbol %d fd occasion %d\n",
                  num_ra_occasions_period,
                  slot,
                  start_symbol,
                  f);
            num_ra_occasions_period++;
          }
        }
      }
      sf++;
    }
  }

  int config_period = prach_info.x; // configuration period
  ra->association_periods = 1;
  int nb_eq_ssb = mac->ssb_list.nb_tx_ssb;
  if (ra->ssb_ro_config.ssb_per_ro < 1)
    nb_eq_ssb *= (int)(1 / ra->ssb_ro_config.ssb_per_ro);
  int nb_eq_ro = num_ra_occasions_period;
  if (ra->ssb_ro_config.ssb_per_ro > 1)
    nb_eq_ro *= (int)ra->ssb_ro_config.ssb_per_ro;
  while (nb_eq_ssb > nb_eq_ro) {
    // not enough PRACH occasions -> need to increase association period
    ra->association_periods <<= 1;
    AssertFatal(ra->association_periods * config_period <= 16,
                "Cannot find an association period for %d SSB and %d RO with %f SSB per RO\n",
                mac->ssb_list.nb_tx_ssb,
                num_ra_occasions_period,
                ra->ssb_ro_config.ssb_per_ro);
    nb_eq_ro <<= 1; // doubling the association period -> doubling ROs
  }
  LOG_D(NR_MAC, "PRACH configuration period %d association period %d\n", config_period, ra->association_periods);

  select_prach_occasion(ra, mac->ssb_list.nb_tx_ssb, max_num_occasions, ra_occasions_period, num_ra_occasions_period, mac->id);
}

/* TS 38.321 subclause 7.3 - return DELTA_PREAMBLE values in dB */
static int nr_get_delta_preamble(int scs, int prach_format)
{
  int delta = 0;
  switch (prach_format) {
    case 0:
    case 3:
      delta = 0;
      break;
    case 1:
      delta = -3;
      break;
    case 2:
      delta = -6;
      break;
    case 0xa1:
    case 0xb1:
      delta = 8 + 3 * scs;
      break;
    case 0xa2:
    case 0xb2:
    case 0xc2:
      delta = 5 + 3 * scs;
      break;
    case 0xa3:
    case 0xb3:
      delta = 3 + 3 * scs;
      break;
    case 0xb4:
      delta = 3 * scs;
      break;
    case 0xc0:
      delta = 11 + 3 * scs;
      break;
    default:
      AssertFatal(false, "Invalid preamble format %x\n", prach_format);
  }
  return delta;
}

static int get_ra_preamble_rx_target_power(RA_config_t *ra, int scs)
{
  NR_PRACH_RESOURCES_t *prach_resources = &ra->prach_resources;
  int delta_preamble = nr_get_delta_preamble(scs, ra->sched_ro_info.format);
  int tp = ra->preambleReceivedTargetPower_config + delta_preamble + prach_resources->power_offset_2step;
  tp += (prach_resources->preamble_power_ramping_cnt - 1) * prach_resources->preamble_power_ramping_step;
  return tp;
}

// 38.321 Sections 5.1.3 and .3a
static void ra_preamble_msga_transmission(RA_config_t *ra, int scs)
{
  NR_PRACH_RESOURCES_t *prach_resources = &ra->prach_resources;
  if (prach_resources->preamble_tx_counter > 1) {
    // TODO if the notification of suspending power ramping counter has not been received from lower layers (not implemented)
    //      this happens if the L1 does not transmit PRACH of if the spacial filter changed (UE transmitting in another beam)
    // TODO if LBT failure indication was not received from lower layers (LBT not implemented)
    // if SSB or CSI-RS selected is not changed from the selection in the last Random Access Preamble transmission
    if (!ra->new_ssb)
      prach_resources->preamble_power_ramping_cnt++;
  }


  prach_resources->ra_preamble_rx_target_power = get_ra_preamble_rx_target_power(ra, scs);

  // 3GPP TS 38.321 Section 5.1.3 says t_id for RA-RNTI depends on mu as specified in clause 5.3.2 in TS 38.211
  // so mu = 0 for prach format < 4.
  const int slot = ((ra->sched_ro_info.format & 0xff) < 4) ? ra->sched_ro_info.slot >> scs : ra->sched_ro_info.slot;
  ra->ra_rnti = nr_get_ra_rnti(ra->sched_ro_info.start_symbol, slot, ra->sched_ro_info.fdm, 0);
  if (ra->ra_type == RA_2_STEP)
    ra->MsgB_rnti = nr_get_MsgB_rnti(ra->sched_ro_info.start_symbol, slot, ra->sched_ro_info.fdm, 0);
}

// 38.321 Section 5.1.2 Random Access Resource selection
void ra_resource_selection(nr_mac_ue_t *mac)
{
  configure_ra_preamble(mac);
  const NR_UE_UL_BWP_t *current_UL_BWP = mac->current_UL_BWP;
  /* init_RA() уже переключил активные BWP на ту, где есть rach-ConfigCommon,
   * но оставляем fallback на initial UL BWP: без него mu-расчёт разыменовывал
   * NULL в nr_get_prach_or_ul_mu(). */
  const NR_RACH_ConfigCommon_t *rach = current_UL_BWP ? current_UL_BWP->rach_ConfigCommon : NULL;
  if (!rach) {
    const NR_UE_UL_BWP_t *bwp0 = get_ul_bwp_structure(mac, 0, false);
    if (bwp0) {
      current_UL_BWP = bwp0;
      rach = bwp0->rach_ConfigCommon;
    }
  }
  const int ul_mu = current_UL_BWP ? current_UL_BWP->scs : mac->numerology;
  const int mu = rach
                     ? nr_get_prach_or_ul_mu(current_UL_BWP->msgA_ConfigCommon_r16, rach, ul_mu)
                     : ul_mu;
  configure_prach_occasions(mac, mu);
  ra_preamble_msga_transmission(&mac->ra, mu);
}

static int nr_get_RA_window_2Step_v17(long msgB_ResponseWindow)
{
  switch (msgB_ResponseWindow) {
    case NR_RACH_ConfigGenericTwoStepRA_r16__ext1__msgB_ResponseWindow_v1700_sl240:
      return 240;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__ext1__msgB_ResponseWindow_v1700_sl640:
      return 640;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__ext1__msgB_ResponseWindow_v1700_sl960:
      return 960;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__ext1__msgB_ResponseWindow_v1700_sl1280:
      return 1280;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__ext1__msgB_ResponseWindow_v1700_sl1920:
      return 1920;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__ext1__msgB_ResponseWindow_v1700_sl2560:
      return 2590;
    default:
      AssertFatal(false, "illegal msgB_responseWindow value %ld\n", msgB_ResponseWindow);
      break;
  }
  return 0;
}

static int nr_get_RA_window_2Step_v16(long msgB_ResponseWindow)
{
  switch (msgB_ResponseWindow) {
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl1:
      return 1;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl2:
      return 2;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl4:
      return 4;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl8:
      return 8;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl10:
      return 10;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl20:
      return 20;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl40:
      return 40;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl80:
      return 80;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl160:
      return 160;
      break;
    case NR_RACH_ConfigGenericTwoStepRA_r16__msgB_ResponseWindow_r16_sl320:
      return 360;
      break;
    default:
      AssertFatal(false, "illegal msgB_responseWindow value %ld\n", msgB_ResponseWindow);
      break;
  }
  return 0;
}

static int nr_get_RA_window_4Step_v16(long ra_ResponseWindow)
{
  switch (ra_ResponseWindow) {
    case NR_RACH_ConfigGeneric__ext1__ra_ResponseWindow_v1610_sl60:
      return 60;
    case NR_RACH_ConfigGeneric__ext1__ra_ResponseWindow_v1610_sl160:
      return 160;
    default:
      AssertFatal(false, "illegal ra_ResponseWindow value %ld\n", ra_ResponseWindow);
  }
  return 0;
}

static int nr_get_RA_window_4Step_v17(long ra_ResponseWindow)
{
  switch (ra_ResponseWindow) {
    case NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl240:
      return 240;
    case NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl320:
      return 320;
    case NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl640:
      return 640;
    case NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl960:
      return 960;
    case NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl1280:
      return 1280;
    case NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl1920:
      return 1920;
    case NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl2560:
      return 2590;
    default:
      AssertFatal(false, "illegal msgB_responseWindow value %ld\n", ra_ResponseWindow);
  }
  return 0;
}

static int nr_get_RA_window_4Step(long ra_ResponseWindow)
{
  switch (ra_ResponseWindow) {
    case NR_RACH_ConfigGeneric__ra_ResponseWindow_sl1:
      return 1;
      break;
    case NR_RACH_ConfigGeneric__ra_ResponseWindow_sl2:
      return 2;
      break;
    case NR_RACH_ConfigGeneric__ra_ResponseWindow_sl4:
      return 4;
      break;
    case NR_RACH_ConfigGeneric__ra_ResponseWindow_sl8:
      return 8;
      break;
    case NR_RACH_ConfigGeneric__ra_ResponseWindow_sl10:
      return 10;
      break;
    case NR_RACH_ConfigGeneric__ra_ResponseWindow_sl20:
      return 20;
      break;
    case NR_RACH_ConfigGeneric__ra_ResponseWindow_sl40:
      return 40;
      break;
    case NR_RACH_ConfigGeneric__ra_ResponseWindow_sl80:
      return 80;
      break;
    default:
      AssertFatal(false, "illegal ra_ResponseWindow value %ld\n", ra_ResponseWindow);
      break;
  }
  return 0;
}

static void setup_ra_response_window(nr_mac_ue_t *mac,
                                     RA_config_t *ra,
                                     NR_RACH_ConfigGeneric_t *configGeneric,
                                     NR_RACH_ConfigGenericTwoStepRA_r16_t *twostep)
{
  const int slots_per_frame = mac->frame_structure.numb_slots_frame;
  int respwind_value = 0;
  if (ra->ra_type == RA_2_STEP) {
    long *msgB_ResponseWindow = twostep->msgB_ResponseWindow_r16;
    if (msgB_ResponseWindow)
      respwind_value = nr_get_RA_window_2Step_v16(*msgB_ResponseWindow);
    if (twostep->ext1 && twostep->ext1->msgB_ResponseWindow_v1700) {
      AssertFatal(msgB_ResponseWindow == NULL,
                  "The network does not configure msgB-ResponseWindow-r16 simultaneously with msgB-ResponseWindow-v1700\n");
      msgB_ResponseWindow = twostep->ext1->msgB_ResponseWindow_v1700;
      if (msgB_ResponseWindow)
        respwind_value = nr_get_RA_window_2Step_v17(*msgB_ResponseWindow);
    }
    // The network configures a value lower than or equal to 40ms
    int slots_40ms = 4 * slots_per_frame;
    AssertFatal(respwind_value != 0 && respwind_value <= slots_40ms, "Invalid MSGB response window value\n");
  } else {
    AssertFatal(ra->ra_type == RA_4_STEP, "Invalid RA type\n");
    if (configGeneric->ext1 && configGeneric->ext1->ra_ResponseWindow_v1610) {
      respwind_value = nr_get_RA_window_4Step_v16(*configGeneric->ext1->ra_ResponseWindow_v1610);
    } else if (configGeneric->ext2 && configGeneric->ext2->ra_ResponseWindow_v1700) {
      respwind_value = nr_get_RA_window_4Step_v17(*configGeneric->ext2->ra_ResponseWindow_v1700);
    } else {
      respwind_value = nr_get_RA_window_4Step(configGeneric->ra_ResponseWindow);
    }
    // The network configures a value lower than or equal to 10ms
    AssertFatal(respwind_value != 0, "Invalid RAR response window value\n");
  }

  const int ntn_ue_koffset = GET_NTN_UE_K_OFFSET(&mac->phy_config.config_req.ntn_config, mac->current_UL_BWP->scs);
  ra->response_window_setup_time = respwind_value + ntn_ue_koffset;
}

// Random Access procedure initialization as per 5.1.1 and initialization of variables specific
// to Random Access type as specified in clause 5.1.1a (3GPP TS 38.321 version 16.2.1 Release 16)
bool init_RA(nr_mac_ue_t *mac)
{
  RA_config_t *ra = &mac->ra;
  LOG_D(NR_MAC, "Initialization of RA\n");
  ra->ra_state = nrRA_GENERATE_PREAMBLE;

  // TODO this piece of code is required to compute MSG3_size that is used by ra_preambles_config function
  // Not a good implementation, it needs improvements
  int size_sdu = 0;

  // Concerning the C-RNTI MAC CE,
  // it has to be included if the UL transmission (Msg3) is not being made for the CCCH logical channel.
  // Therefore it has been assumed that this event only occurs only when RA is done and it is not SA mode.
//  if (!IS_SA_MODE(get_softmodem_params()))
//     ra->Msg3_size = sizeof(uint16_t) + sizeof(NR_MAC_SUBHEADER_FIXED);

  // Random acces procedure initialization
  mac->state = UE_PERFORMING_RA;
  ra->RA_active = true;
  NR_PRACH_RESOURCES_t *prach_resources = &ra->prach_resources;
  fapi_nr_config_request_t *cfg = &mac->phy_config.config_req;
  // flush MSG3 buffer
  free_and_zero(ra->Msg3_buffer);
  // set the PREAMBLE_TRANSMISSION_COUNTER to 1
  prach_resources->preamble_tx_counter = 1;
  // set the PREAMBLE_POWER_RAMPING_COUNTER to 1
  prach_resources->preamble_power_ramping_cnt = 1;
  // set POWER_OFFSET_2STEP_RA to 0 dB
  prach_resources->power_offset_2step = 0;

  const NR_UE_UL_BWP_t *current_UL_BWP = mac->current_UL_BWP;
  // perform the BWP operation as specified in clause 5.15
  // if PRACH occasions are not configured for the active UL BWP
  if (!current_UL_BWP->rach_ConfigCommon) {
    /* TS 38.321 §5.15: переключаем АКТИВНЫЕ UL/DL BWP на initial (bwp-Id 0).
     * Раньше переключалась только локальная переменная, а
     * config_preamble_index()/ra_resource_selection()/nr_Msg3_transmitted()
     * читают mac->current_UL_BWP->rach_ConfigCommon. В MAC-only стенде после
     * nr_ra_succeeded() восстановлен dedicated BWP (без rach-ConfigCommon),
     * поэтому следующий RA разыменовывал NULL (SIGSEGV в
     * config_preamble_index, nr_ra_procedures.c:308). Переключаем состояние
     * MAC, а не только локальный указатель; обратно на dedicated BWP его
     * вернёт restore-код после успешного RA. */
    NR_UE_UL_BWP_t *init_ul = get_ul_bwp_structure(mac, 0, false);
    NR_UE_DL_BWP_t *init_dl = get_dl_bwp_structure(mac, 0, false);
    AssertFatal(init_ul && init_ul->rach_ConfigCommon,
                "initial UL BWP with rach-ConfigCommon not found for UE %d\n", mac->id);
    mac->current_UL_BWP = init_ul;
    if (init_dl)
      mac->current_DL_BWP = init_dl;
    current_UL_BWP = init_ul;
    LOG_I(MAC,
          "[UE %d] RA: active BWP has no rach-ConfigCommon -> switched to "
          "initial UL/DL BWP id=0 (TS 38.321 5.15)\n",
          mac->id);
  } else {
    // if the active DL BWP does not have the same bwp-Id as the active UL BWP
    if (current_UL_BWP->bwp_id != mac->current_DL_BWP->bwp_id) {
      /* TS 38.321 §5.15: DL BWP должен совпадать по bwp-Id с UL, иначе RAR не
       * декодируется. Берём DL BWP с тем же bwp-Id, если он сконфигурирован. */
      NR_UE_DL_BWP_t *dl_match = get_dl_bwp_structure(mac, current_UL_BWP->bwp_id, false);
      if (dl_match)
        mac->current_DL_BWP = dl_match;
    }
  }

  NR_RACH_ConfigCommon_t *nr_rach_ConfigCommon = current_UL_BWP->rach_ConfigCommon;
  AssertFatal(nr_rach_ConfigCommon, "rach-ConfigCommon should be configured here\n");
  // stop the bwp-InactivityTimer associated with the active DL BWP of this Serving Cell, if running
  // TODO bwp-InactivityTimer not implemented

  // if the carrier to use for the Random Access procedure is explicitly signalled (always the case for us)
  // PRACH shall be as specified for QPSK modulated DFT-s-OFDM of equivalent RB allocation (38.101-1)
  NR_SubcarrierSpacing_t prach_scs;
  int scs_for_pcmax; // for long prach the UL BWP SCS is used for calculating RA_PCMAX
  NR_RACH_ConfigGeneric_t *rach_ConfigGeneric = &nr_rach_ConfigCommon->rach_ConfigGeneric;
  if (nr_rach_ConfigCommon->msg1_SubcarrierSpacing) {
    prach_scs = *nr_rach_ConfigCommon->msg1_SubcarrierSpacing;
    scs_for_pcmax = prach_scs;
  } else {
    const unsigned int index = rach_ConfigGeneric->prach_ConfigurationIndex;
    const unsigned int unpaired = mac->phy_config.config_req.cell_config.frame_duplex_type;
    const unsigned int format = get_format0(index, unpaired, mac->frequency_range);
    prach_scs = get_delta_f_RA_long(format);
    scs_for_pcmax = mac->current_UL_BWP->scs;
  }
  int n_prbs = get_N_RA_RB(prach_scs, current_UL_BWP->scs);
  int start_prb = rach_ConfigGeneric->msg1_FrequencyStart + current_UL_BWP->BWPStart;
  prach_resources->Pc_max = nr_get_Pcmax(mac->p_Max,
                                         mac->nr_band,
                                         mac->frame_structure.frame_type,
                                         mac->frequency_range,
                                         current_UL_BWP->channel_bandwidth,
                                         2,
                                         false,
                                         scs_for_pcmax,
                                         cfg->carrier_config.dl_grid_size[scs_for_pcmax],
                                         true,
                                         n_prbs,
                                         start_prb);


  // TODO if the Random Access procedure was initiated for SI request
  // and the Random Access Resources for SI request have been explicitly provided by RRC

  // TODO if the Random Access procedure was initiated for SpCell beam failure recovery
  // and if the contention-free Random Access Resources for beam failure recovery request for 4-step RA type
  // have been explicitly provided by RRC for the BWP selected for Random Access procedure

  NR_RACH_ConfigCommonTwoStepRA_r16_t *twostep_conf = NULL;
  NR_RACH_ConfigDedicated_t *rach_Dedicated = ra->rach_ConfigDedicated;

  // if the Random Access procedure is initiated by PDCCH order
  // and if the ra-PreambleIndex explicitly provided by PDCCH is not 0b000000
  bool pdcch_order = (ra->pdcch_order.active && ra->pdcch_order.preamble_index != 0xb000000) ? true : false;
  // or if the Random Access procedure was initiated for reconfiguration with sync and
  // if the contention-free Random Access Resources for 4-step RA type have been explicitly provided
  // in rach-ConfigDedicated for the BWP selected for Random Access procedure
  if ((rach_Dedicated && rach_Dedicated->cfra) || pdcch_order) {
    LOG_I(MAC, "[UE %d] Initialization of 4-Step CFRA procedure\n", mac->id);
    ra->ra_type = RA_4_STEP;
    ra->cfra = true;
  } else {
    bool twostep_cfra = (rach_Dedicated && rach_Dedicated->ext1) ? (rach_Dedicated->ext1->cfra_TwoStep_r16 ? true : false) : false;
    if (twostep_cfra) {
      // if the Random Access procedure was initiated for reconfiguration with sync and
      // if the contention-free Random Access Resources for 2-step RA type have been explicitly provided in rach-ConfigDedicated
      LOG_I(MAC, "Initialization of 2-Step CFRA procedure\n");
      ra->ra_type = RA_2_STEP;
      ra->cfra = true;
    } else {
      bool twostep = false;
      if (current_UL_BWP->msgA_ConfigCommon_r16) {
        twostep_conf = &current_UL_BWP->msgA_ConfigCommon_r16->rach_ConfigCommonTwoStepRA_r16;
        if (nr_rach_ConfigCommon) {
          // if the BWP selected for Random Access procedure is configured with both 2- and 4-step RA type Random Access Resources
          // and the RSRP of the downlink pathloss reference is above msgA-RSRP-Threshold
          AssertFatal(twostep_conf->msgA_RSRP_Threshold_r16,
                      "msgA_RSRP_Threshold_r16 is mandatory present if both 2-step and 4-step random access types are configured\n");
          // For thresholds the RSRP value is (IE value – 156) dBm except for the IE 127 in which case the actual value is infinity
          int rsrp_msga_thr = *twostep_conf->msgA_RSRP_Threshold_r16 - 156;
          if (*twostep_conf->msgA_RSRP_Threshold_r16 != 127 && mac->ssb_measurements.ssb_rsrp_dBm > rsrp_msga_thr)
            twostep = true;
        } else {
          // if the BWP selected for Random Access procedure is only configured with 2-step RA type Random Access
          twostep = true;
        }
      }
      if (twostep) {
        LOG_I(MAC, "Initialization of 2-Step CBRA procedure\n");
        ra->ra_type = RA_2_STEP;
        ra->cfra = false;
      } else {
        LOG_W(MAC, "[UE %d] Initialization of 4-Step CBRA procedure\n", mac->id);
        ra->ra_type = RA_4_STEP;
        ra->cfra = false;
      }
    }
  }

  // need to ask RRC to send the MSG3 data to transmit if needed (CBRA originating from upper layers)
  // if (!mac->msg3_C_RNTI && ra->cfra == false)
    // nr_mac_rrc_msg3_ind(mac->ue_id, 0, true);

  NR_RACH_ConfigGenericTwoStepRA_r16_t *twostep_generic = twostep_conf ? &twostep_conf->rach_ConfigGenericTwoStepRA_r16 : NULL;
  if (ra->ra_type == RA_2_STEP && twostep_generic && twostep_generic->msgA_PreamblePowerRampingStep_r16)
    prach_resources->preamble_power_ramping_step = *twostep_generic->msgA_PreamblePowerRampingStep_r16 << 1;
  else
    prach_resources->preamble_power_ramping_step = rach_ConfigGeneric->powerRampingStep << 1;

  ra->scaling_factor_bi = 1;

  if (ra->ra_type == RA_2_STEP && twostep_generic && twostep_generic->msgA_PreambleReceivedTargetPower_r16)
    ra->preambleReceivedTargetPower_config = *twostep_generic->msgA_PreambleReceivedTargetPower_r16;
  else
    ra->preambleReceivedTargetPower_config = rach_ConfigGeneric->preambleReceivedTargetPower;

  if (ra->ra_type == RA_2_STEP && twostep_generic && twostep_generic->preambleTransMax_r16)
    set_preambleTransMax(ra, *twostep_generic->preambleTransMax_r16);
  else
    set_preambleTransMax(ra, rach_ConfigGeneric->preambleTransMax);

  if (ra->ra_type == RA_2_STEP && twostep_generic && twostep_generic->msgA_ZeroCorrelationZoneConfig_r16)
    ra->zeroCorrelationZoneConfig = *twostep_generic->msgA_ZeroCorrelationZoneConfig_r16;
  else
    ra->zeroCorrelationZoneConfig = rach_ConfigGeneric->zeroCorrelationZoneConfig;
  if (ra->ra_type == RA_2_STEP && twostep_conf && twostep_conf->msgA_RestrictedSetConfig_r16)
    ra->restricted_set_config = *twostep_conf->msgA_RestrictedSetConfig_r16;
  else
    ra->restricted_set_config = nr_rach_ConfigCommon->restrictedSetConfig;

  // TODO msgA-TransMax not implemented
  // TODO ra-Prioritization not implemented

  if (ra->ra_type == RA_2_STEP && twostep_generic && twostep_generic->msgA_PreambleReceivedTargetPower_r16)
    ra->preambleRxTargetPower = *twostep_generic->msgA_PreambleReceivedTargetPower_r16;
  else
    ra->preambleRxTargetPower = rach_ConfigGeneric->preambleReceivedTargetPower;

  if (ra->ra_type == RA_2_STEP
      && current_UL_BWP->msgA_ConfigCommon_r16
      && current_UL_BWP->msgA_ConfigCommon_r16->msgA_PUSCH_Config_r16
      && current_UL_BWP->msgA_ConfigCommon_r16->msgA_PUSCH_Config_r16->msgA_DeltaPreamble_r16)
    ra->msg3_deltaPreamble = *current_UL_BWP->msgA_ConfigCommon_r16->msgA_PUSCH_Config_r16->msgA_DeltaPreamble_r16 << 1;
  else
    ra->msg3_deltaPreamble = mac->current_UL_BWP->msg3_DeltaPreamble ? *mac->current_UL_BWP->msg3_DeltaPreamble << 1 : 0;

  ra->new_ssb = false;

  if (ra->ra_type == RA_2_STEP && twostep_generic && twostep_generic->msgA_PRACH_ConfigurationIndex_r16)
    ra->ra_config_index = *twostep_generic->msgA_PRACH_ConfigurationIndex_r16;
  else {
    if (rach_ConfigGeneric->ext1 && rach_ConfigGeneric->ext1->prach_ConfigurationIndex_v1610)
      ra->ra_config_index = *rach_ConfigGeneric->ext1->prach_ConfigurationIndex_v1610;
    else
      ra->ra_config_index = rach_ConfigGeneric->prach_ConfigurationIndex;
  }

  if (ra->ra_type == RA_2_STEP && twostep_generic && twostep_generic->msgA_RO_FDM_r16)
    ra->num_fd_occasions = 1 << *twostep_generic->msgA_RO_FDM_r16;
  else
    ra->num_fd_occasions = 1 << rach_ConfigGeneric->msg1_FDM;

  setup_ra_response_window(mac, ra, rach_ConfigGeneric, twostep_generic);

  return true;
}

void nr_Msg3_transmitted(nr_mac_ue_t *mac, frame_t frameP, slot_t slotP)
{
  RA_config_t *ra = &mac->ra;
  NR_RACH_ConfigCommon_t *nr_rach_ConfigCommon = mac->current_UL_BWP->rach_ConfigCommon;
  const int ntn_ue_koffset = GET_NTN_UE_K_OFFSET(&mac->phy_config.config_req.ntn_config, mac->current_UL_BWP->scs);
  const int slots_per_ms = mac->frame_structure.numb_slots_frame / 10;

  // start contention resolution timer
  const int RA_contention_resolution_timer_ms = (nr_rach_ConfigCommon->ra_ContentionResolutionTimer + 1) << 3;
  const int RA_contention_resolution_timer_slots = RA_contention_resolution_timer_ms * slots_per_ms;

  /* NTN (TS 38.321 5.1.5; TS 38.331 cellSpecificKoffset-r17). Таймер
   * запускается после передачи Msg3 и должен покрыть весь путь Msg3 -> Msg4:
   * проход канала в UL, обработку и планирование Msg4 на gNB, проход канала в
   * DL. Перечислитель ra-ContentionResolutionTimer даёт максимум sf64 = 64 мс
   * и задержку не покрывает, поэтому к нему добавляется K_offset — два прохода
   * канала плюс запас на обработку на gNB. Тот же приём использован в
   * gNB-таймере (start_ra_contention_resolution_timer: «4 * ntn_koffset», он
   * отсчитывается от Msg2 и потому включает ещё проход ACK Msg4 в UL). Без
   * масштабирования таймер истекал раньше прихода Msg4, UE уходило в
   * preambleTransMax, а gNB снимал UE по своему таймеру: MEO (RTT ≈ 53 мс) и
   * GEO (RTT ≈ 238 мс) не подключались вовсе (разд. 7.6/7.9). */
  const int NTN_RA_CONTENTION_KOFFSET_HOPS = 3;
  const int RA_contention_resolution_ntn_extra = NTN_RA_CONTENTION_KOFFSET_HOPS * ntn_ue_koffset;

  // timer step 1 slot and timer target given by ra_ContentionResolutionTimer + ta-Common-r17
  nr_timer_setup(&ra->contention_resolution_timer,
                 RA_contention_resolution_timer_slots + RA_contention_resolution_ntn_extra,
                 1);
  nr_timer_start(&ra->contention_resolution_timer);

  ra->ra_state = nrRA_WAIT_CONTENTION_RESOLUTION;
}

static uint8_t *fill_msg3_crnti_pdu(RA_config_t *ra, uint8_t *pdu, uint16_t crnti)
{
  // RA triggered by UE MAC with C-RNTI in MAC CE
  LOG_D(NR_MAC, "Generating MAC CE with C-RNTI for MSG3 %x\n", crnti);
  *(NR_MAC_SUBHEADER_FIXED *)pdu = (NR_MAC_SUBHEADER_FIXED){.LCID = UL_SCH_LCID_C_RNTI, .R = 0};
  pdu += sizeof(NR_MAC_SUBHEADER_FIXED);

  // C-RNTI MAC CE (2 octets)
  uint16_t rnti_pdu = ((crnti & 0xFF) << 8) | ((crnti >> 8) & 0xFF);
  memcpy(pdu, &rnti_pdu, sizeof(rnti_pdu));
  pdu += sizeof(rnti_pdu);
  ra->t_crnti = crnti;
  return pdu;
}

// this is from random pcap file, 3gpp asn.1, contention res bytes hardcoded. TODO..
static uint8_t msg3_payload[] = {0x1f, 0x75, 0x16, 0x37, 0x66, 0xa6};


static uint8_t *fill_msg3_pdu_from_rlc(nr_mac_ue_t *mac, uint8_t *pdu, int TBS_max)
{
  RA_config_t *ra = &mac->ra;
  // regular Msg3/MsgA_PUSCH with PDU coming from higher layers
  *(NR_MAC_SUBHEADER_FIXED *)pdu = (NR_MAC_SUBHEADER_FIXED){.LCID = UL_SCH_LCID_CCCH_48_BITS};
  pdu += sizeof(NR_MAC_SUBHEADER_FIXED);
  tbs_size_t len = 0;
  
  if (mac->stack_p && mac->stack_p->rlc) {
    nr_rrc_ue_prepare_RRCSetupRequest(mac->stack_p); // RRC -> RLC
    // MAC <- RLC
    len = nr_mac_rlc_data_req(mac->stack_p->rlc,
                               0, // SRB0 for messages sent in MSG3
                               mac->id,
                               TBS_max - sizeof(NR_MAC_SUBHEADER_FIXED), /* size of mac_ce above */
                               (char *)pdu);
  } else {
    if (sizeof(msg3_payload) <= TBS_max - sizeof(NR_MAC_SUBHEADER_FIXED)) {
      len = sizeof(msg3_payload);
    }
    memcpy(pdu, msg3_payload, len);
  }
  AssertFatal(len > 0, "no data for Msg3/MsgA_PUSCH\n");
  // UE Contention Resolution Identity
  // Store the first 48 bits belonging to the uplink CCCH SDU within Msg3 to determine whether or not the
  // Random Access Procedure has been successful after reception of Msg4
  // We copy from persisted memory to another persisted memory
  memcpy(ra->cont_res_id, pdu, sizeof(uint8_t) * 6);
  pdu += len;
  return pdu;
}

void nr_get_Msg3_MsgA_PUSCH_payload(nr_mac_ue_t *mac, uint8_t *buf, int TBS_max)
{
  RA_config_t *ra = &mac->ra;

  // we already stored MSG3 in the buffer, we can use that
  if (ra->Msg3_buffer) {
    memcpy(buf, ra->Msg3_buffer, sizeof(uint8_t) * TBS_max);
    return;
  }

  uint8_t *pdu = buf;
  if (mac->msg3_C_RNTI)
    pdu = fill_msg3_crnti_pdu(ra, pdu, mac->crnti);
  else
    pdu = fill_msg3_pdu_from_rlc(mac, pdu, TBS_max);

  AssertFatal(TBS_max >= pdu - buf, "Allocated resources are not enough for Msg3/MsgA_PUSCH!\n");
  // Padding: fill remainder with 0
  LOG_D(NR_MAC, "Remaining %ld bytes, filling with padding\n", pdu - buf);
  while (pdu < buf + TBS_max - sizeof(NR_MAC_SUBHEADER_FIXED)) {
    *(NR_MAC_SUBHEADER_FIXED *)pdu = (NR_MAC_SUBHEADER_FIXED){.LCID = UL_SCH_LCID_PADDING};
    pdu += sizeof(NR_MAC_SUBHEADER_FIXED);
  }
  ra->Msg3_buffer = calloc(TBS_max, sizeof(uint8_t));
  memcpy(ra->Msg3_buffer, buf, sizeof(uint8_t) * TBS_max);
}

// Handlig successful RA completion @ MAC layer
// according to section 5 of 3GPP TS 38.321 version 16.2.1 Release 16
// todo:
// - complete handling of received contention-based RA preamble
void nr_ra_succeeded(nr_mac_ue_t *mac, const frame_t frame, const int slot)
{
  RA_config_t *ra = &mac->ra;

  /* ---- D2: сброс DL HARQ-состояния UE на успешном RA ---------------------
   * gNB на каждый attach создаёт НОВЫЙ RLC/MAC-контекст со свежими HARQ-
   * процессами (ndi=0, TBS=0), а UE между (пере)входами хранит last_ndi/TBS от
   * прошлого соединения. Тогда первый выделенный DL сразу после attach несёт
   * тот же ndi, что UE уже видел, и трактуется как ретрансляция со сверкой TBS
   * => предупреждение «NDI indicates re-transmission but computed TBS …» и
   * неверный soft-buffer. 38.321 5.12 предписывает сбросить DL HARQ при
   * (re)установлении; делаем это по ключу mac_config.ue_harq_reset_on_ra
   * (по умолчанию 0 — поведение прежнее, бит-в-бит). */
  if (mac->ue_harq_reset_on_ra) {
    memset(mac->dl_harq_info, 0, sizeof(mac->dl_harq_info));
    for (int k = 0; k < NR_MAX_HARQ_PROCESSES; k++)
      mac->dl_harq_info[k].last_ndi = -1;  /* первая передача = всегда новая */
  }

  /* Б4: момент первого успешного доступа (RA завершён) — второй конец
   * метрики обнаружения. См. [discovery] в src/sim/model.c и
   * mac_config.discovery_report. Выключено => поле не пишется. */
  if ((mac->prach_gate.enabled || mac->prach_gate.report) &&
      mac->prach_gate.t_first_access_ms < 0.0)
    mac->prach_gate.t_first_access_ms = mac->prach_gate.now_ms;

  if (ra->cfra) {
    LOG_I(MAC, "[UE %d][%d.%d][RAPROC] RA procedure succeeded. CFRA: RAR successfully received.\n", mac->id, frame, slot);
  } else {
    LOG_I(MAC,
          "[UE %d][%d.%d][RAPROC] %d-Step RA procedure succeeded. CBRA: Contention Resolution is successful.\n",
          mac->id,
          frame,
          slot,
          ra->ra_type == RA_2_STEP ? 2 : 4);
    mac->crnti = ra->t_crnti;
    ra->t_crnti = 0;
    nr_timer_stop(&ra->contention_resolution_timer);
  }

  ra->RA_active = false;
  mac->msg3_C_RNTI = false;
  ra->ra_state = nrRA_SUCCEEDED;
  mac->state = UE_CONNECTED;
  free_and_zero(ra->Msg3_buffer);
  nr_ue_rlf_watchdog_reset(mac); /* (re)arm the RLF watchdog for the new connection */

  /* MAC-only стенд: реального RRC нет. После RLF→RA UE переключается на
   * initial BWP (без pdsch_Config), DCI 1_1 отбрасывается, и UE перестаёт
   * получать DL. Возвращаем dedicated BWP из конфигурации — первый BWP,
   * у которого заполнен pdsch_Config (и, если есть, UL BWP с тем же bwp_id). */
  if (mac->current_DL_BWP && !mac->current_DL_BWP->pdsch_Config) {
    for (int i = 0; i < mac->dl_BWPs.count; i++) {
      NR_UE_DL_BWP_t *b = mac->dl_BWPs.array[i];
      if (b && b->pdsch_Config) {
        LOG_I(MAC, "[UE %d] restore dedicated DL BWP id=%d after RA (MAC-only)\n",
              mac->id, b->bwp_id);
        mac->current_DL_BWP = b;
        for (int j = 0; j < mac->ul_BWPs.count; j++) {
          if (mac->ul_BWPs.array[j] && mac->ul_BWPs.array[j]->bwp_id == b->bwp_id) {
            mac->current_UL_BWP = mac->ul_BWPs.array[j];
            break;
          }
        }
        break;
      }
    }
  }
  // nr_mac_rrc_ra_ind(mac->ue_id, true); // rrc timers
}

void nr_ra_backoff_setting(nr_mac_ue_t *mac)
{
  RA_config_t *ra = &mac->ra;
  /* select a random backoff time according to a uniform distribution
   * between 0 and the PREAMBLE_BACKOFF.
   * Детерминированно: раньше seed брался из rdtsc() (реальное время CPU),
   * поэтому прогоны одного конфига расходились. Теперь — per-UE xorshift,
   * засидированный id UE. */
  uint32_t x = ra->backoff_rng ? ra->backoff_rng
                               : (0x9E3779B9u ^ (uint32_t)(mac->id + 1));
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  ra->backoff_rng = x;
  uint32_t random_backoff = ra->RA_backoff_limit
                                ? x % (uint32_t)ra->RA_backoff_limit
                                : 0; // in slots
  nr_timer_setup(&ra->RA_backoff_timer, random_backoff, 1);
  nr_timer_start(&ra->RA_backoff_timer);
}

static void nr_ra_preamble_trans_max_reached(nr_mac_ue_t *mac)
{
  RA_config_t *ra = &mac->ra;
  if (mac->disable_rlf) {
    LOG_W(MAC, "UE %d: RA problem (preambleTransMax=%d reached), disable_rlf -> "
               "restarting RA attempts\n", mac->id, ra->preambleTransMax);
    ra->prach_resources.preamble_tx_counter = 1;
    nr_ra_backoff_setting(mac);
  } else {
    LOG_W(MAC, "UE %d: RA problem (preambleTransMax=%d reached) -> declaring RLF, "
               "re-attaching\n", mac->id, ra->preambleTransMax);
    nr_ue_declare_rlf(mac);
  }
}

void nr_ra_contention_resolution_failed(nr_mac_ue_t *mac)
{
  LOG_W(MAC, "[UE %d] Contention resolution failed\n", mac->id);
  RA_config_t *ra = &mac->ra;
  // discard the TEMPORARY_C-RNTI
  ra->t_crnti = 0;
  // flush MSG3 buffer
  free_and_zero(ra->Msg3_buffer);
  // nr_mac_rrc_msg3_ind(mac->ue_id, 0, true);
  NR_PRACH_RESOURCES_t *prach_resources = &ra->prach_resources;
  prach_resources->preamble_tx_counter++;
  if (prach_resources->preamble_tx_counter >= ra->preambleTransMax + 1) {
    // indicate a Random Access problem to upper layers
    nr_ra_preamble_trans_max_reached(mac);
  } else {
    // TODO handle msgA-TransMax (go back to 4-step if the threshold is reached)
    // starting backoff time
    nr_ra_backoff_setting(mac);
  }
}

void nr_rar_not_successful(nr_mac_ue_t *mac)
{
  LOG_W(MAC, "[UE %d] RAR reception failed\n", mac->id);
  RA_config_t *ra = &mac->ra;
  NR_PRACH_RESOURCES_t *prach_resources = &ra->prach_resources;
  prach_resources->preamble_tx_counter++;
  if (prach_resources->preamble_tx_counter >= ra->preambleTransMax + 1) {
    /* Исчерпаны попытки преамбулы: сообщаем о random access problem.
     * Ветвление по disable_rlf — см. nr_ra_preamble_trans_max_reached(). */
    nr_ra_preamble_trans_max_reached(mac);
    return;
  }
  // 38.321 5.1.5: неуспешный приём RAR -> backoff и повторная попытка
  nr_ra_backoff_setting(mac);
}

void trigger_MAC_UE_RA(nr_mac_ue_t *mac, dci_pdu_rel15_t *pdcch_order)
{
  LOG_W(NR_MAC, "Triggering new RA procedure for UE with RNTI %x\n", mac->crnti);
  mac->state = UE_PERFORMING_RA;
  reset_ra(mac, false);
  RA_config_t *ra = &mac->ra;
  mac->msg3_C_RNTI = true;
  if (pdcch_order) {
    ra->pdcch_order.active = true;
    ra->pdcch_order.preamble_index = pdcch_order->ra_preamble_index;
    ra->pdcch_order.ssb_index = pdcch_order->ss_pbch_index;
    ra->pdcch_order.prach_mask = pdcch_order->prach_mask_index;
  }
}


void nr_ue_declare_rlf(nr_mac_ue_t *mac)
{
  LOG_W(MAC, "UE %d: RLF declared (radio link lost), re-attaching from scratch "
             "(crnti %04x, dl_mac_pdus_ok=%llu)\n", mac->id, mac->crnti,
        (unsigned long long)mac->dl_mac_pdus_ok);
  mac->dl_mac_pdus_ok = 0;
  /* Notify the serving gNB so it releases the stale UE context for the
   * current C-RNTI: with no SR/PUSCH coming anymore, the gNB cannot detect
   * the loss itself (no PUSCH DTX => no ul_failure) and the old context
   * would stay in connected_ue_list forever. The notification goes through
   * the gNB's deferred RLF release queue (nr_mac_process_pending_rlf()),
   * executed under the scheduler lock. Must run while mac->crnti is still
   * valid, i.e. before the MAC reset below. */
  if (mac->crnti != 0 && mac->rlf_notify != NULL)
    mac->rlf_notify(mac->crnti, mac->serving_gnb_mac);
  /* full MAC reset (38.321 5.12) and back to cell search; the gNB releases
   * the old UE context upon RLF, so a fresh initial attach is performed:
   * UE_NOT_SYNC -> MIB -> SIB1 -> RA (RRCSetupRequest). */
  reset_ra(mac, true);
  reset_mac_inst(mac);
  nr_ue_reset_sync_state(mac);

  /* Note: we intentionally do NOT free the dedicated (post-RRCSetup)
   * configuration here.  nr_ue_declare_rlf() runs from the UL scheduler
   * thread while the DL thread may still be using the same structures
   * (si_SchedInfo, BWP/PUCCH config, ...).  The stale dedicated BWPs are
   * released later, synchronously in the DL context, when the next
   * RRCSetup/CellGroupConfig is applied (see configure_BWPs()). */
  nr_ue_mac_default_configs(mac);

  /* back to the initial BWP for the next (re)attach */
  mac->current_DL_BWP = get_dl_bwp_structure(mac, 0, false);
  mac->current_UL_BWP = get_ul_bwp_structure(mac, 0, false);
  if (mac->current_DL_BWP) {
    mac->sc_info.initial_dl_BWPSize = mac->current_DL_BWP->BWPSize;
    mac->sc_info.initial_dl_BWPStart = mac->current_DL_BWP->BWPStart;
  }
  if (mac->current_UL_BWP) {
    mac->sc_info.initial_ul_BWPSize = mac->current_UL_BWP->BWPSize;
    mac->sc_info.initial_ul_BWPStart = mac->current_UL_BWP->BWPStart;
  }

  /* suspend all RBs except SRB0 until the new attach reconfigures them */
  for (int j = 0; j < mac->lc_ordered_list.count; j++) {
    nr_lcordered_info_t *lc = mac->lc_ordered_list.array[j];
    if (lc->rb.type == NR_LCID_SRB && lc->rb.choice.srb_id == 0)
      continue;
    lc->rb_suspended = true;
  }

  /* Re-establish RLC (NR RLC, re-establishment, TS 38.322 §5.1.3): UE-инстанс
   * RLC персистентный, а gNB создаёт новый на каждый attach (SN с 0). Без
   * сброса SN UE хранит старый rx_next, отбрасывает SN 0 нового инстанса gNB как
   * «старый» (растёт rxpdu_ow_pkts), а его собственные UL-SDU не попадают в
   * RX-окно нового контекста gNB — это и есть дефект A1 «расхождение по нулевому
   * SN после повторного подключения».
   *
   * Сброс выполняется НЕ здесь: nr_ue_declare_rlf() вызывается в том числе из
   * max_retx_reached(), то есть ИЗ RLC-кода, обходящего wait_list/retransmit_list;
   * немедленное освобождение списков давало use-after-free (проверено, см.
   *  §9.3). nr_rlc_request_reestablish_all() только
   * взводит флаг, а сам сброс SN/окон/таймеров применяется в начале следующего
   * RLC-тика. */
  if (mac->rlc_inst)
    nr_rlc_request_reestablish_all((nr_rlc_t *)mac->rlc_inst);
  mac->crnti = 0;
  mac->msg3_C_RNTI = false;
  mac->state = UE_NOT_SYNC;
  mac->ra.ra_state = nrRA_UE_IDLE;
  mac->rlf_watchdog_slots = nr_ue_rlf_watchdog_timeout(mac);
}

/* UE-side RLF handler, mirrors the gNB-side nr_mac_gnb_rlc_rlf().
 *
 * Registered as rlf_handler on the UE's own RLC instance (ue->stack.rlc, see
 * nr_ue_app_init()/ue_api.c).  When that RLC exhausts retransmissions (small
 * RLC timers / lost link), the UE declares RLF and re-attaches from scratch
 * instead of silently waiting in UE_CONNECTED.  rnti is not a gNB-side RNTI
 * on the UE (0); the owning MAC is reached through rlc->stack_p. */
void nr_ue_rlc_rlf(int rnti, void *rlc_p)
{
  (void)rnti;
  nr_rlc_t *rlc = (nr_rlc_t *)rlc_p;
  if (rlc == NULL || rlc->stack_p == NULL)
    return;
  nr_ue_stack_t *stack = (nr_ue_stack_t *)rlc->stack_p;
  if (stack->mac != NULL) {
    /* disable_rlf: RLF выключен сценарием — UE остаётся в соте и НЕ уходит в
     * re-attach. Иначе gNB освобождает контекст по «radio link lost»
     * (nr_mac_process_pending_rlf, origin == UE-MAC), UE получает новый C-RNTI,
     * и прогон превращается в churn: 1–2 реконнекта в секунду, DL рвётся на
     * каждом (замер: 27 Remove NR rnti / 43 Activated srb0 за 30 с).
     * Сброс/перевзвод защёлки нужен и здесь: без него следующий эпизод
     * max-retx молчал бы до конца прогона. */
    if (stack->mac->disable_rlf) {
      LOG_W(MAC, "UE %d: RLC max retx, but disable_rlf -> stay attached "
                 "(no re-attach)\n", stack->mac->id);
      nr_rlc_reset_rlf_reported(rlc);
      return;
    }
    LOG_W(MAC, "UE %d: RLC max retx -> declaring RLF, re-attaching\n", stack->mac->id);
    nr_ue_declare_rlf(stack->mac);
    /* UE-инстанс RLC персистентный: re-arm защёлку rlf_reported, чтобы
     * следующий эпизод max-retx снова доложился в MAC (на gNB-стороне RLC
     * создаётся заново на каждый attach, там сброс не нужен). */
    nr_rlc_reset_rlf_reported(rlc);
  }
}

void nr_ue_rlf_watchdog_reset(nr_mac_ue_t *mac)
{
  mac->rlf_watchdog_slots = nr_ue_rlf_watchdog_timeout(mac);
}

void nr_ue_rlf_watchdog_tick(nr_mac_ue_t *mac)
{
  if (mac->state != UE_CONNECTED)
    return;
  /* lazy init (e.g. phy-test/sim setups entering CONNECTED directly) */
  if (mac->rlf_watchdog_slots <= 0) {
    mac->rlf_watchdog_slots = nr_ue_rlf_watchdog_timeout(mac);
    return;
  }
  if (--mac->rlf_watchdog_slots == 0) {
    /* disable_rlf: watchdog — это эвристика «UE молчит дольше N слотов», а при
     * обходе сот UE штатно не получает DL дольше секунды. Пока RLF выключен
     * сценарием, сторож перевзводится, а не рвёт соединение (иначе тот же churn,
     * что и по RLC max retx). */
    if (mac->disable_rlf) {
      LOG_W(MAC, "UE %d: RLF watchdog expired, but disable_rlf -> re-arming "
                 "(no re-attach)\n", mac->id);
      nr_ue_rlf_watchdog_reset(mac);
      return;
    }
    LOG_D(MAC, "UE %d: RLF watchdog expired\n", mac->id);
    nr_ue_declare_rlf(mac);
  }
}

void reset_ra(nr_mac_ue_t *nr_mac, bool free_prach)
{
  RA_config_t *ra = &nr_mac->ra;
  // if (ra->rach_ConfigDedicated)
    // asn1cFreeStruc(asn_DEF_NR_RACH_ConfigDedicated, ra->rach_ConfigDedicated);
  /* drop any Msg4/MsgB HARQ-ACK PUCCH prepared for the previous RA attempt */
  if (ra->ra_pucch)
    LOG_D(NR_MAC, "[UE %d] dropping Msg4/MsgB HARQ-ACK PUCCH prepared for %d.%d\n",
          nr_mac->id, ra->ra_pucch->sched_frame, ra->ra_pucch->sched_slot);
  free_and_zero(ra->ra_pucch);
  memset(ra, 0, sizeof(RA_config_t));

  if (!free_prach)
    return;
}
