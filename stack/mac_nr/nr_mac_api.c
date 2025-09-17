#include "nr_mac_api.h"
#include "log.h"
#include "stack/mac_nr/NR_MAC_UE/mac_proto.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_mac_gNB.h"
#include "src/gnb/gnb_api.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_radio_config.h"
#include "stack/mac_nr/NR_MAC_gNB/mac_proto.h"

nr_mac_ue_t *new_nr_ue_mac_entity(gnb_mac_config_t *mac_cfg) {

  nr_mac_ue_t *mac = calloc(1, sizeof(nr_mac_ue_t));
  if (mac == NULL) {
    LOG_E(MAC, "Error calloc mac ue\n");
    return NULL;
  }

  // mac->id = mac_cfg->id;
  // nr_ue_init_mac(&mac->mac_inst);
  // mac->mac_inst.numerology = mac_cfg->numerology;
  // int ret = pthread_mutex_init(&mac->mac_inst.if_mutex, NULL);
  // AssertFatal(ret == 0, "Mutex init failed\n");
  // nr_ue_mac_default_configs(mac);
  // ue_init_config_request(mac, mac_cfg->numerology);

  return mac;
}

/**
 * @brief Helper define to allocate and initialize SetupRelease structures
 */
#define INIT_SETUP_RELEASE(type, element)                                    \
  do {                                                                       \
    element = calloc_or_fail(1, sizeof(*element));                           \
    (element)->present = NR_SetupRelease_##type##_PR_setup;                  \
    (element)->choice.setup = CALLOC(1, sizeof(*((element)->choice.setup))); \
  } while (0)

#define ALLOC_AND_SET(target, source, element)                                \
  do {                                                                        \
    target->element = calloc_or_fail(1, sizeof(*target->element));            \
    *target->element = source->element;                                       \
  } while(0)

#define ALLOC_AND_SET_ELEM(target, source)                                    \
  do {                                                                        \
    target = calloc_or_fail(1, sizeof(*target));                              \
    *target = source;                                                         \
  } while(0)


/**
 * Allocate memory and initialize ServingCellConfigCommon struct members
 */
void alloc_and_set_scc(NR_ServingCellConfigCommon_t *scc, NRconfig_servingCellConfigCommon_t *config)
{
  // NR_ServingCellConfigCommon
  ALLOC_AND_SET(scc, config, physCellId);
  ALLOC_AND_SET(scc, config, n_TimingAdvanceOffset);
  ALLOC_AND_SET(scc, config, ssb_periodicityServingCell);
  ALLOC_AND_SET(scc, config, ssbSubcarrierSpacing);

  if (config->dl_absoluteFrequencyPointA == config->ul_absoluteFrequencyPointA) { // TDD
    scc->tdd_UL_DL_ConfigurationCommon = calloc_or_fail(1, sizeof(*scc->tdd_UL_DL_ConfigurationCommon));
    
    struct NR_TDD_UL_DL_ConfigCommon *tdd = scc->tdd_UL_DL_ConfigurationCommon;
    tdd->pattern1.ext1 = calloc_or_fail(1, sizeof(*tdd->pattern1.ext1));
    tdd->pattern1.ext1->dl_UL_TransmissionPeriodicity_v1530 =
        calloc_or_fail(1, sizeof(*tdd->pattern1.ext1->dl_UL_TransmissionPeriodicity_v1530));

    tdd->pattern1.dl_UL_TransmissionPeriodicity = config->dl_UL_TransmissionPeriodicity;
    tdd->pattern1.nrofDownlinkSlots = config->nrofDownlinkSlots;
    tdd->pattern1.nrofDownlinkSymbols = config->nrofDownlinkSymbols;
    tdd->pattern1.nrofUplinkSlots = config->nrofUplinkSlots;
    tdd->pattern1.nrofUplinkSymbols = config->nrofUplinkSymbols;
  }
  

  scc->ssb_PositionsInBurst = calloc_or_fail(1, sizeof(*scc->ssb_PositionsInBurst));

  scc->downlinkConfigCommon = calloc_or_fail(1, sizeof(*scc->downlinkConfigCommon));
  scc->downlinkConfigCommon->frequencyInfoDL = calloc_or_fail(1, sizeof(*scc->downlinkConfigCommon->frequencyInfoDL));
  scc->downlinkConfigCommon->initialDownlinkBWP = calloc_or_fail(1, sizeof(*scc->downlinkConfigCommon->initialDownlinkBWP));

  NR_FrequencyInfoDL_t *frequencyInfoDL = scc->downlinkConfigCommon->frequencyInfoDL;
  ALLOC_AND_SET(frequencyInfoDL, config, absoluteFrequencySSB);

  NR_FreqBandIndicatorNR_t *dl_frequencyBand = NULL;
  ALLOC_AND_SET_ELEM(dl_frequencyBand, config->dl_frequencyBand);
  asn1cSeqAdd(&frequencyInfoDL->frequencyBandList.list, dl_frequencyBand);

  NR_SCS_SpecificCarrier_t *dl_subcarrierSpacing = calloc_or_fail(1, sizeof(*dl_subcarrierSpacing));
  dl_subcarrierSpacing->subcarrierSpacing = config->dl_subcarrierSpacing;
  dl_subcarrierSpacing->carrierBandwidth = config->dl_carrierBandwidth;
  dl_subcarrierSpacing->offsetToCarrier = config->dl_offsetToCarrier;
  asn1cSeqAdd(&frequencyInfoDL->scs_SpecificCarrierList.list, dl_subcarrierSpacing);
  frequencyInfoDL->absoluteFrequencyPointA = config->dl_absoluteFrequencyPointA;

  INIT_SETUP_RELEASE(PDCCH_ConfigCommon, scc->downlinkConfigCommon->initialDownlinkBWP->pdcch_ConfigCommon);
  NR_SetupRelease_PDCCH_ConfigCommon_t *pdcch_ConfigCommon = scc->downlinkConfigCommon->initialDownlinkBWP->pdcch_ConfigCommon;
  struct NR_PDCCH_ConfigCommon *pdcchCCSetup = pdcch_ConfigCommon->choice.setup;
  pdcchCCSetup->controlResourceSetZero = calloc_or_fail(1, sizeof(*pdcchCCSetup->controlResourceSetZero));
  pdcchCCSetup->searchSpaceZero = calloc_or_fail(1, sizeof(*pdcchCCSetup->searchSpaceZero));
  pdcchCCSetup->commonControlResourceSet = NULL;

  INIT_SETUP_RELEASE(PDSCH_ConfigCommon, scc->downlinkConfigCommon->initialDownlinkBWP->pdsch_ConfigCommon);
  NR_SetupRelease_PDSCH_ConfigCommon_t *pdsch_ConfigCommon = scc->downlinkConfigCommon->initialDownlinkBWP->pdsch_ConfigCommon;
  pdsch_ConfigCommon->choice.setup->pdsch_TimeDomainAllocationList =
      calloc_or_fail(1, sizeof(*pdsch_ConfigCommon->choice.setup->pdsch_TimeDomainAllocationList));

  scc->uplinkConfigCommon = calloc_or_fail(1, sizeof(*scc->uplinkConfigCommon));
  scc->uplinkConfigCommon->frequencyInfoUL = calloc_or_fail(1, sizeof(*scc->uplinkConfigCommon->frequencyInfoUL));
  scc->uplinkConfigCommon->initialUplinkBWP = calloc_or_fail(1, sizeof(*scc->uplinkConfigCommon->initialUplinkBWP));

  NR_FrequencyInfoUL_t *frequencyInfoUL = scc->uplinkConfigCommon->frequencyInfoUL;

  NR_FreqBandIndicatorNR_t *ul_frequencyBand = NULL;
  ALLOC_AND_SET_ELEM(ul_frequencyBand, config->ul_frequencyBand);
  frequencyInfoUL->frequencyBandList = calloc_or_fail(1, sizeof(*frequencyInfoUL->frequencyBandList));
  asn1cSeqAdd(&frequencyInfoUL->frequencyBandList->list, ul_frequencyBand);

  ALLOC_AND_SET_ELEM(frequencyInfoUL->absoluteFrequencyPointA, config->ul_absoluteFrequencyPointA);
  frequencyInfoUL->p_Max = calloc_or_fail(1, sizeof(*frequencyInfoUL->p_Max));

  struct NR_SCS_SpecificCarrier *ul_subcarrierSpacing = calloc_or_fail(1, sizeof(*ul_subcarrierSpacing));
  ul_subcarrierSpacing->subcarrierSpacing = config->ul_subcarrierSpacing;
  ul_subcarrierSpacing->carrierBandwidth = config->ul_carrierBandwidth;
  ul_subcarrierSpacing->offsetToCarrier = config->ul_offsetToCarrier;
  asn1cSeqAdd(&frequencyInfoUL->scs_SpecificCarrierList.list, ul_subcarrierSpacing);

  INIT_SETUP_RELEASE(RACH_ConfigCommon, scc->uplinkConfigCommon->initialUplinkBWP->rach_ConfigCommon);
  NR_SetupRelease_RACH_ConfigCommon_t *rach_ConfigCommon = scc->uplinkConfigCommon->initialUplinkBWP->rach_ConfigCommon;
  struct NR_RACH_ConfigCommon *rachCCSetup = rach_ConfigCommon->choice.setup;
  rachCCSetup->ssb_perRACH_OccasionAndCB_PreamblesPerSSB =
      calloc_or_fail(1, sizeof(*rachCCSetup->ssb_perRACH_OccasionAndCB_PreamblesPerSSB));
  rachCCSetup->ssb_perRACH_OccasionAndCB_PreamblesPerSSB->present = config->ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR;
  rach_ConfigCommon->choice.setup->ssb_perRACH_OccasionAndCB_PreamblesPerSSB->choice.one = config->ssb_perRACH_OccasionAndCB_PreamblesPerSSB;
      
  rachCCSetup->rsrp_ThresholdSSB = calloc_or_fail(1, sizeof(*rachCCSetup->rsrp_ThresholdSSB));
  rachCCSetup->msg1_SubcarrierSpacing = calloc_or_fail(1, sizeof(*rachCCSetup->msg1_SubcarrierSpacing));
  rachCCSetup->msg3_transformPrecoder = calloc_or_fail(1, sizeof(*rachCCSetup->msg3_transformPrecoder));
  *rachCCSetup->msg3_transformPrecoder = NR_PUSCH_Config__transformPrecoder_disabled;

  INIT_SETUP_RELEASE(PUSCH_ConfigCommon, scc->uplinkConfigCommon->initialUplinkBWP->pusch_ConfigCommon);
  NR_SetupRelease_PUSCH_ConfigCommon_t *pusch_ConfigCommon = scc->uplinkConfigCommon->initialUplinkBWP->pusch_ConfigCommon;
  struct NR_PUSCH_ConfigCommon *puschCCSetup = pusch_ConfigCommon->choice.setup;
  puschCCSetup->groupHoppingEnabledTransformPrecoding = NULL;
  puschCCSetup->pusch_TimeDomainAllocationList = calloc_or_fail(1, sizeof(*puschCCSetup->pusch_TimeDomainAllocationList));
  puschCCSetup->msg3_DeltaPreamble = calloc_or_fail(1, sizeof(*puschCCSetup->msg3_DeltaPreamble));
  puschCCSetup->p0_NominalWithGrant = calloc_or_fail(1, sizeof(*puschCCSetup->p0_NominalWithGrant));

  INIT_SETUP_RELEASE(PUCCH_ConfigCommon, scc->uplinkConfigCommon->initialUplinkBWP->pucch_ConfigCommon);
  NR_SetupRelease_PUCCH_ConfigCommon_t *pucch_ConfigCommon = scc->uplinkConfigCommon->initialUplinkBWP->pucch_ConfigCommon;
  struct NR_PUCCH_ConfigCommon *pucchCCSetup = pucch_ConfigCommon->choice.setup;
  pucchCCSetup->p0_nominal = calloc_or_fail(1, sizeof(*pucchCCSetup->p0_nominal));
  pucchCCSetup->pucch_ResourceCommon = calloc_or_fail(1, sizeof(*pucchCCSetup->pucch_ResourceCommon));
  pucchCCSetup->hoppingId = calloc_or_fail(1, sizeof(*pucchCCSetup->hoppingId));

  scc->ext2 = calloc_or_fail(1, sizeof(*scc->ext2));
  scc->ext2->ntn_Config_r17 = calloc_or_fail(1, sizeof(*scc->ext2->ntn_Config_r17));
  scc->ext2->ntn_Config_r17->ntn_UlSyncValidityDuration_r17 = calloc_or_fail(1, sizeof(long));
  scc->ext2->ntn_Config_r17->cellSpecificKoffset_r17 = calloc_or_fail(1, sizeof(*scc->ext2->ntn_Config_r17->cellSpecificKoffset_r17));

  scc->ext2->ntn_Config_r17->ephemerisInfo_r17 = calloc_or_fail(1, sizeof(*scc->ext2->ntn_Config_r17->ephemerisInfo_r17));
  scc->ext2->ntn_Config_r17->ta_Info_r17 = calloc_or_fail(1, sizeof(*scc->ext2->ntn_Config_r17->ta_Info_r17));
  scc->ext2->ntn_Config_r17->ta_Info_r17->ta_Common_r17 = -1;
  scc->ext2->ntn_Config_r17->ta_Info_r17->ta_CommonDrift_r17 = calloc_or_fail(1, sizeof(*scc->ext2->ntn_Config_r17->ta_Info_r17->ta_CommonDrift_r17));

  scc->ext2->ntn_Config_r17->ephemerisInfo_r17->present = NR_EphemerisInfo_r17_PR_positionVelocity_r17;
  scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17 =
      calloc_or_fail(1, sizeof(*scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17));
  scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->positionX_r17 = LONG_MAX;
  scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->positionY_r17 = LONG_MAX;
  scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->positionZ_r17 = LONG_MAX;
  scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->velocityVX_r17 = LONG_MAX;
  scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->velocityVY_r17 = LONG_MAX;
  scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->velocityVZ_r17 = LONG_MAX;
}

static void fix_tdd_pattern(NR_ServingCellConfigCommon_t *scc)
{
  if (scc->tdd_UL_DL_ConfigurationCommon == NULL) {
    return;
  }
  NR_TDD_UL_DL_Pattern_t *pattern1 = &scc->tdd_UL_DL_ConfigurationCommon->pattern1;
  int pattern_ext = pattern1->dl_UL_TransmissionPeriodicity - 8;
  // Check if the pattern1 extension is configured and set the value accordingly
  if (pattern_ext >= 0) {
    *pattern1->ext1->dl_UL_TransmissionPeriodicity_v1530 = pattern_ext;
    pattern1->dl_UL_TransmissionPeriodicity = 5;
  } else {
    free(pattern1->ext1->dl_UL_TransmissionPeriodicity_v1530);
    free(pattern1->ext1);
    pattern1->ext1 = NULL;
  }
  struct NR_TDD_UL_DL_Pattern *pattern2 = scc->tdd_UL_DL_ConfigurationCommon->pattern2;
  if (pattern2 != NULL) {
    /* The pattern2 is not configured free the memory these shall not be encoded with default values in SIB1 */
    if (pattern2->dl_UL_TransmissionPeriodicity == -1) {
      free(pattern2);
      pattern2 = NULL;
    } else {
      // Check if the pattern2 extension is configured and set the value accordingly
      pattern_ext = pattern2->dl_UL_TransmissionPeriodicity - 8;
      if (pattern_ext >= 0) {
        pattern2->ext1 = calloc_or_fail(1, sizeof(*pattern2->ext1));
        pattern2->ext1->dl_UL_TransmissionPeriodicity_v1530 =
            CALLOC(1, sizeof(*pattern2->ext1->dl_UL_TransmissionPeriodicity_v1530));
        *pattern2->ext1->dl_UL_TransmissionPeriodicity_v1530 = pattern_ext;
        pattern2->dl_UL_TransmissionPeriodicity = 5;
      } else {
        pattern2->ext1 = NULL;
      }
    }
  }
}

static int get_ulsyncvalidityduration_enum_value(int val)
{
  int retval = -1;

  switch (val) {
    case 5:
    case 10:
    case 15:
    case 20:
    case 25:
    case 30:
    case 35:
    case 40:
    case 45:
    case 50:
    case 55:
      retval = val / 5 - 1;
      break;
    case 60:
    case 120:
    case 180:
    case 240:
      retval = 10 + val / 60;
      break;
    case 900:
      retval = 15;
      break;
    default:
      AssertFatal(1 == 0, "ulsyncvalidityDuration in SIB19 set to invalid value in Conf file\n");
      break;
  }
  return retval;
}


// Section 4.1 in 38.213
NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR get_ssb_len(NR_ServingCellConfigCommon_t *scc)
{
  NR_FrequencyInfoDL_t *frequencyInfoDL = scc->downlinkConfigCommon->frequencyInfoDL;
  int scs = *scc->ssbSubcarrierSpacing;
  int nr_band = *frequencyInfoDL->frequencyBandList.list.array[0];
  long freq = from_nrarfcn(nr_band, scs, frequencyInfoDL->absoluteFrequencyPointA);
  frame_type_t frame_type = get_frame_type(nr_band, scs);
  if (scs == 0) {
    if (freq < 3000000000)
      return NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR_shortBitmap;
    else
      return NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR_mediumBitmap;
  }
  if (scs == 1) {
    if (nr_band == 5 || nr_band == 24 || nr_band == 66 || frame_type == FDD) { // case B or paired spectrum
      if (freq < 3000000000)
        return NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR_shortBitmap;
      else
        return NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR_mediumBitmap;
    }
    else {  // case C and unpaired spectrum
      if (freq < 1880000000)
        return NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR_shortBitmap;
      else
        return NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR_mediumBitmap;
    }
  }
  // FR2
  return NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR_longBitmap;
}

void fix_scc(NR_ServingCellConfigCommon_t *scc, uint64_t ssbmap)
{
  scc->ssb_PositionsInBurst->present = get_ssb_len(scc);
  uint8_t curr_bit;

  // changing endianicity of ssbmap and filling the ssb_PositionsInBurst buffers
  if(scc->ssb_PositionsInBurst->present == NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR_shortBitmap) {
    scc->ssb_PositionsInBurst->choice.shortBitmap.size = 1;
    scc->ssb_PositionsInBurst->choice.shortBitmap.bits_unused = 4;
    scc->ssb_PositionsInBurst->choice.shortBitmap.buf = CALLOC(1, 1);
    scc->ssb_PositionsInBurst->choice.shortBitmap.buf[0] = 0;
    for (int i = 0; i < 8; i++) {
      if (i<scc->ssb_PositionsInBurst->choice.shortBitmap.bits_unused)
        curr_bit = 0;
      else
        curr_bit = (ssbmap >> (7 - i)) & 0x01;
      scc->ssb_PositionsInBurst->choice.shortBitmap.buf[0] |= curr_bit << i;
    }
  } else if(scc->ssb_PositionsInBurst->present == NR_ServingCellConfigCommon__ssb_PositionsInBurst_PR_mediumBitmap) {
    scc->ssb_PositionsInBurst->choice.mediumBitmap.size = 1;
    scc->ssb_PositionsInBurst->choice.mediumBitmap.bits_unused = 0;
    scc->ssb_PositionsInBurst->choice.mediumBitmap.buf = CALLOC(1, 1);
    scc->ssb_PositionsInBurst->choice.mediumBitmap.buf[0] = 0;
    for (int i = 0; i < 8; i++)
      scc->ssb_PositionsInBurst->choice.mediumBitmap.buf[0] |= (((ssbmap >> (7 - i)) & 0x01) << i);
  } else {
    scc->ssb_PositionsInBurst->choice.longBitmap.size = 8;
    scc->ssb_PositionsInBurst->choice.longBitmap.bits_unused = 0;
    scc->ssb_PositionsInBurst->choice.longBitmap.buf = CALLOC(1, 8);
    for (int j = 0; j < 8; j++) {
       scc->ssb_PositionsInBurst->choice.longBitmap.buf[j] = 0;
       curr_bit = (ssbmap >> (j << 3)) & 0xff;
       for (int i = 0; i < 8; i++)
         scc->ssb_PositionsInBurst->choice.longBitmap.buf[j] |= (((curr_bit >> (7 - i)) & 0x01) << i);
    }
  }

  // fix SS0 and Coreset0
  NR_DownlinkConfigCommon_t *dlcc = scc->downlinkConfigCommon;
  NR_PDCCH_ConfigCommon_t *pdcch_cc = dlcc->initialDownlinkBWP->pdcch_ConfigCommon->choice.setup;
  if((int)*pdcch_cc->searchSpaceZero == -1) {
    free(pdcch_cc->searchSpaceZero);
    pdcch_cc->searchSpaceZero = NULL;
  }
  if((int)*pdcch_cc->controlResourceSetZero == -1) {
    free(pdcch_cc->controlResourceSetZero);
    pdcch_cc->controlResourceSetZero = NULL;
  }

  // fix UL absolute frequency
  if ((int)*scc->uplinkConfigCommon->frequencyInfoUL->absoluteFrequencyPointA==-1) {
     free(scc->uplinkConfigCommon->frequencyInfoUL->absoluteFrequencyPointA);
     scc->uplinkConfigCommon->frequencyInfoUL->absoluteFrequencyPointA = NULL;
  }

  NR_RACH_ConfigCommon_t *rach_ConfigCommon = scc->uplinkConfigCommon->initialUplinkBWP->rach_ConfigCommon->choice.setup;
  long config_index = rach_ConfigCommon->rach_ConfigGeneric.prach_ConfigurationIndex;
  frequency_range_t freq_range = get_freq_range_from_arfcn(dlcc->frequencyInfoDL->absoluteFrequencyPointA);
  frame_type_t frame_type = get_frame_type((int)*dlcc->frequencyInfoDL->frequencyBandList.list.array[0], *scc->ssbSubcarrierSpacing);
  nr_prach_info_t prach_info =  get_nr_prach_occasion_info_from_index(config_index, freq_range, frame_type);
  AssertFatal(prach_info.start_symbol + prach_info.N_t_slot * prach_info.N_dur < 14,
              "PRACH with configuration index %ld goes to the last symbol of the slot, for optimal performance pick another index. "
              "See Tables 6.3.3.2-2 to 6.3.3.2-4 in 38.211\n",
              config_index);
  // default value for msg3 precoder is NULL (0 means enabled)
  if (*rach_ConfigCommon->msg3_transformPrecoder != 0) {
    free(rach_ConfigCommon->msg3_transformPrecoder);
    rach_ConfigCommon->msg3_transformPrecoder = NULL;
  }

  // prepare DL Allocation lists
  nr_rrc_config_dl_tda(dlcc->initialDownlinkBWP->pdsch_ConfigCommon->choice.setup->pdsch_TimeDomainAllocationList,
                       frame_type,
                       scc->tdd_UL_DL_ConfigurationCommon,
                       dlcc->frequencyInfoDL->scs_SpecificCarrierList.list.array[0]->carrierBandwidth);

  if (frame_type == FDD) {
    ASN_STRUCT_FREE(asn_DEF_NR_TDD_UL_DL_ConfigCommon, scc->tdd_UL_DL_ConfigurationCommon);
    scc->tdd_UL_DL_ConfigurationCommon = NULL;
  } else { // TDD
    fix_tdd_pattern(scc);
  }

  if ((int)*rach_ConfigCommon->msg1_SubcarrierSpacing == -1) {
    free(rach_ConfigCommon->msg1_SubcarrierSpacing);
    rach_ConfigCommon->msg1_SubcarrierSpacing = NULL;
  }

  if (scc->uplinkConfigCommon->initialUplinkBWP->ext1
      && (int)scc->uplinkConfigCommon->initialUplinkBWP->ext1->msgA_ConfigCommon_r16->choice.setup->msgA_PUSCH_Config_r16
                 ->msgA_PUSCH_ResourceGroupA_r16->msgA_PUSCH_TimeDomainOffset_r16
             == 0) {
    NR_BWP_UplinkCommon_t *ulcc = scc->uplinkConfigCommon->initialUplinkBWP;
    ASN_STRUCT_FREE(asn_DEF_NR_SetupRelease_MsgA_ConfigCommon_r16, ulcc->ext1->msgA_ConfigCommon_r16);
    free(ulcc->ext1);
    ulcc->ext1 = NULL;
  }

  if ((int)*scc->n_TimingAdvanceOffset == -1) {
    free(scc->n_TimingAdvanceOffset);
    scc->n_TimingAdvanceOffset = NULL;
  }

  // check pucch_ResourceConfig
  AssertFatal(*scc->uplinkConfigCommon->initialUplinkBWP->pucch_ConfigCommon->choice.setup->pucch_ResourceCommon < 2,
	      "pucch_ResourceConfig should be 0 or 1 for now\n");

  if (*scc->ext2->ntn_Config_r17->ntn_UlSyncValidityDuration_r17 == 0) {
    free(scc->ext2->ntn_Config_r17->ntn_UlSyncValidityDuration_r17);
    scc->ext2->ntn_Config_r17->ntn_UlSyncValidityDuration_r17 = NULL;
  } else {
    int val = get_ulsyncvalidityduration_enum_value(*scc->ext2->ntn_Config_r17->ntn_UlSyncValidityDuration_r17);
    *scc->ext2->ntn_Config_r17->ntn_UlSyncValidityDuration_r17 = val;
  }
  if (*scc->ext2->ntn_Config_r17->cellSpecificKoffset_r17 == 0) {
    free(scc->ext2->ntn_Config_r17->cellSpecificKoffset_r17);
    scc->ext2->ntn_Config_r17->cellSpecificKoffset_r17 = NULL;
  }
  if (*scc->ext2->ntn_Config_r17->ta_Info_r17->ta_CommonDrift_r17 == 0) {
    free(scc->ext2->ntn_Config_r17->ta_Info_r17->ta_CommonDrift_r17);
    scc->ext2->ntn_Config_r17->ta_Info_r17->ta_CommonDrift_r17 = NULL;
  }
  if (scc->ext2->ntn_Config_r17->ta_Info_r17->ta_Common_r17 == -1) {
    free(scc->ext2->ntn_Config_r17->ta_Info_r17->ta_CommonDrift_r17);
    free(scc->ext2->ntn_Config_r17->ta_Info_r17);
    scc->ext2->ntn_Config_r17->ta_Info_r17 = NULL;
  }
  if (scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->positionX_r17 == LONG_MAX
      && scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->positionY_r17 == LONG_MAX
      && scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->positionZ_r17 == LONG_MAX
      && scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->velocityVX_r17 == LONG_MAX
      && scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->velocityVY_r17 == LONG_MAX
      && scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17->velocityVZ_r17 == LONG_MAX) {
    free(scc->ext2->ntn_Config_r17->ephemerisInfo_r17->choice.positionVelocity_r17);
    free(scc->ext2->ntn_Config_r17->ephemerisInfo_r17);
    scc->ext2->ntn_Config_r17->ephemerisInfo_r17 = NULL;
  }

  if (!scc->ext2->ntn_Config_r17->ntn_UlSyncValidityDuration_r17 &&
      !scc->ext2->ntn_Config_r17->cellSpecificKoffset_r17 &&
      !scc->ext2->ntn_Config_r17->ta_Info_r17 &&
      !scc->ext2->ntn_Config_r17->ephemerisInfo_r17) {
    free(scc->ext2->ntn_Config_r17);
    free(scc->ext2);
    scc->ext2 = NULL;
  }
}


static NR_ServingCellConfigCommon_t *get_scc_config(gnb_mac_config_t *mac_cfg)
{
  NR_ServingCellConfigCommon_t *scc = calloc_or_fail(1, sizeof(*scc));
  alloc_and_set_scc(scc, &mac_cfg->scc);

  struct NR_FrequencyInfoDL *frequencyInfoDL = scc->downlinkConfigCommon->frequencyInfoDL;
  LOG_I(RRC,
        "Read in ServingCellConfigCommon (PhysCellId %d, ABSFREQSSB %d, DLBand %d, ABSFREQPOINTA %d, DLBW "
        "%d,RACH_TargetReceivedPower %d\n",
        (int)*scc->physCellId,
        (int)*frequencyInfoDL->absoluteFrequencySSB,
        (int)*frequencyInfoDL->frequencyBandList.list.array[0],
        (int)frequencyInfoDL->absoluteFrequencyPointA,
        (int)frequencyInfoDL->scs_SpecificCarrierList.list.array[0]->carrierBandwidth,
        (int)scc->uplinkConfigCommon->initialUplinkBWP->rach_ConfigCommon->choice.setup->rach_ConfigGeneric
            .preambleReceivedTargetPower);

  // SSB of the PCell is always on the sync raster
  uint64_t ssb_freq = from_nrarfcn(*frequencyInfoDL->frequencyBandList.list.array[0],
                                     *scc->ssbSubcarrierSpacing,
                                     *frequencyInfoDL->absoluteFrequencySSB);
  LOG_I(RRC, "absoluteFrequencySSB %ld corresponds to %lu Hz\n", *frequencyInfoDL->absoluteFrequencySSB, ssb_freq);
  check_ssb_raster(ssb_freq, *frequencyInfoDL->frequencyBandList.list.array[0], *scc->ssbSubcarrierSpacing);
  fix_scc(scc, 0xff);
  
  nr_rrc_config_ul_tda(scc, mac_cfg->minRXTXTIME);

  // the gNB uses the servingCellConfigCommon everywhere, even when it should use the servingCellConfigCommonSIB.
  // previously (before this commit), the following fields were indirectly populated through get_SIB1_NR().
  // since this might lead to memory problems (e.g., double frees), it has been moved here.
  // note that the "right solution" would be to not populate the servingCellConfigCommon here, and use
  // an "abstraction struct" that contains the corresponding values, from which SCC/SIB1/... is generated.
  NR_PDCCH_ConfigCommon_t *pcc = scc->downlinkConfigCommon->initialDownlinkBWP->pdcch_ConfigCommon->choice.setup;
  AssertFatal(pcc != NULL && pcc->commonSearchSpaceList == NULL, "memory leak\n");
  pcc->commonSearchSpaceList = calloc_or_fail(1, sizeof(*pcc->commonSearchSpaceList));

  // TODO: Make CSS aggregation levels configurable
  int css_num_agg_level_candidates[NUM_PDCCH_AGG_LEVELS];
  css_num_agg_level_candidates[PDCCH_AGG_LEVEL1] = NR_SearchSpace__nrofCandidates__aggregationLevel1_n0;
  css_num_agg_level_candidates[PDCCH_AGG_LEVEL2] = NR_SearchSpace__nrofCandidates__aggregationLevel2_n0;
  css_num_agg_level_candidates[PDCCH_AGG_LEVEL4] = NR_SearchSpace__nrofCandidates__aggregationLevel4_n2;
  css_num_agg_level_candidates[PDCCH_AGG_LEVEL8] = NR_SearchSpace__nrofCandidates__aggregationLevel8_n0;
  css_num_agg_level_candidates[PDCCH_AGG_LEVEL16] = NR_SearchSpace__nrofCandidates__aggregationLevel16_n0;

  NR_SearchSpace_t *ss1 = rrc_searchspace_config(true, 1, 0, css_num_agg_level_candidates);
  asn1cSeqAdd(&pcc->commonSearchSpaceList->list, ss1);
  NR_SearchSpace_t *ss2 = rrc_searchspace_config(true, 2, 0, css_num_agg_level_candidates);
  asn1cSeqAdd(&pcc->commonSearchSpaceList->list, ss2);
  NR_SearchSpace_t *ss3 = rrc_searchspace_config(true, 3, 0, css_num_agg_level_candidates);
  asn1cSeqAdd(&pcc->commonSearchSpaceList->list, ss3);

  asn1cCallocOne(pcc->searchSpaceSIB1,  0);
  asn1cCallocOne(pcc->ra_SearchSpace, 1);
  asn1cCallocOne(pcc->pagingSearchSpace, 2);
  asn1cCallocOne(pcc->searchSpaceOtherSystemInformation, 3);

  return scc;
}


nr_mac_gnb_t *new_nr_gnb_mac_entity(gnb_mac_config_t *mac_cfg) {

  nr_mac_gnb_t *mac = calloc(1, sizeof(nr_mac_gnb_t));
  mac->cur_frame = 0; 
  mac->cur_slot = 0;

  mac->common_channels[0].ServingCellConfigCommon = get_scc_config(mac_cfg);
  mac->common_channels[0].mib = get_new_MIB_NR(mac->common_channels[0].ServingCellConfigCommon);
  
  mac->sib1_tda = mac_cfg->sib1_tda;
  nr_mac_config_scc(mac, mac_cfg);

  return mac;
}

void mac_ue_rx_tick(void *arg, void *data_in, size_t size_in) {

  nr_mac_ue_t *UE = (nr_mac_ue_t *)arg;

  // LOG_D(MAC_UE, "mac rx tick\n");
  nfapi_nr_dl_tti_request_t *dl_req = (nfapi_nr_dl_tti_request_t *)data_in;

  if (size_in < sizeof(*dl_req)) {
    LOG_W(MAC_UE, "Got invalid data in rx\n");
    return;
  }

  for (int pdu = 0; pdu < dl_req->dl_tti_request_body.nPDUs; pdu++) {
    LOG_D(MAC_UE, "Process pdu %d out of %d\n", pdu + 1, dl_req->dl_tti_request_body.nPDUs);
    switch (dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].PDUType) {
      case NFAPI_NR_DL_TTI_PDCCH_PDU_TYPE:
        nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu = &dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].pdcch_pdu.pdcch_pdu_rel15;

        for (int dci = 0; dci < pdcch_pdu->numDlDci; dci++) {
          LOG_I(MAC_UE, "[%d.%d] Got PDCCH (%d/%d): rnti 0x%x symb %d:%d payload 0x%lx (%d bits)\n", 
                      dl_req->SFN, dl_req->Slot, dci + 1, pdcch_pdu->numDlDci,
                      pdcch_pdu->dci_pdu[dci].RNTI,
                      pdcch_pdu->StartSymbolIndex, pdcch_pdu->DurationSymbols - 1,
                      *((uint64_t *)pdcch_pdu->dci_pdu[dci].Payload), pdcch_pdu->dci_pdu[dci].PayloadSizeBits);
        }

      break;

      case NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE:
        nfapi_nr_dl_tti_pdsch_pdu_rel15_t *pdsch_pdu = &dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].pdsch_pdu.pdsch_pdu_rel15;
        LOG_I(MAC_UE, "[%d.%d] Got PDSCH: rnti 0x%x, rbs %d:%d, symb %d:%d mcs %d, TBS %d bytes\n", 
                      dl_req->SFN, dl_req->Slot, 
                      pdsch_pdu->rnti,
                      pdsch_pdu->rbStart, pdsch_pdu->rbSize,
                      pdsch_pdu->StartSymbolIndex, pdsch_pdu->NrOfSymbols - 1,
                      pdsch_pdu->mcsIndex[0], pdsch_pdu->TBSize[0] + pdsch_pdu->TBSize[1]);
        // TODO TX req

      break;

      case NFAPI_NR_DL_TTI_SSB_PDU_TYPE:
        nfapi_nr_dl_tti_ssb_pdu_rel15_t *ssb_pdu = &dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].ssb_pdu.ssb_pdu_rel15;

        LOG_I(MAC_UE, "[%d.%d] Got SSB: payload 0x%x, PhysCellId %d, SSB idx %d, RSRP %d\n", 
                      dl_req->SFN, dl_req->Slot, 
                      ssb_pdu->bchPayload, ssb_pdu->PhysCellId,
                      ssb_pdu->SsbBlockIndex, ssb_pdu->ssbRsrp);
          
        break;
      default:
        LOG_E(MAC_UE, "Got unknown PDUtype %d\n", dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].PDUType);
    }

  }

}

size_t mac_ue_tx_tick(void *arg, void *data_out, size_t size_out) {
  // LOG_D(MAC_UE, "mac tx tick\n");

  return 0;
}

void mac_gnb_rx_tick(void *arg, void *data_in, size_t size_in) {
  // LOG_I(MAC_gNB, "mac rx tick\n");


}

size_t mac_gnb_tx_tick(void *arg, void *data_out, size_t size_out) {
  // LOG_I(MAC_gNB, "mac tx tick\n");

  NR_Sched_Rsp_t sched_info = {}; // sched response (todo maybe take from pool)

  if (sizeof(sched_info.DL_req) > size_out) {
    LOG_W(MAC_gNB, "Cannot copy sched info into tx buffer\n");
    return -1;
  }
  // clear_sched info
  nr_mac_gnb_t *gNB = (nr_mac_gnb_t *)arg;
  gNB_dlsch_scheduler(gNB, gNB->cur_frame, gNB->cur_slot, &sched_info);

  memcpy(data_out, (void *)&sched_info.DL_req, sizeof(sched_info.DL_req)); // todo play with pointers instead of copy

  // slot ind
  gNB->cur_frame = (gNB->cur_frame + 1) % 1024;
  gNB->cur_slot = (gNB->cur_slot + 1) % gNB->frame_structure.numb_slots_frame;

  return sizeof(sched_info.DL_req);
}