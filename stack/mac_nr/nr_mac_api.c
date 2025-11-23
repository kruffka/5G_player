#include "nr_mac_api.h"
#include "log.h"
#include "stack/mac_nr/NR_MAC_UE/mac_proto.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_mac_gNB.h"
#include "src/gnb/gnb_api.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_radio_config.h"
#include "stack/mac_nr/NR_MAC_gNB/mac_proto.h"
#include "resource_grid_if.h"
    
nr_mac_ue_t *new_nr_ue_mac_entity(ue_mac_config_t *mac_cfg) {

  nr_mac_ue_t *mac = calloc(1, sizeof(nr_mac_ue_t));
  if (mac == NULL) {
    LOG_E(MAC, "Error calloc mac ue\n");
    return NULL;
  }

  mac->N_RB_DL = mac_cfg->N_RB_DL;
  mac->numerology = mac_cfg->numerology;

  mac->get_sib1 = true;

  // Предположим что ssb посередине полосы.. assume ssb in middle
  mac->ssb_start_subcarrier = (mac->N_RB_DL / 2 - 10) * 12; // 10 - половина блока SSB, 12 - число поднесущих в rb

  int ret = pthread_mutex_init(&mac->dl_if, NULL);
  AssertFatal(ret == 0, "Mutex init failed\n");
  ret = pthread_mutex_init(&mac->ul_if, NULL);
  AssertFatal(ret == 0, "Mutex init failed\n");


  mac->id = mac_cfg->id;
  nr_ue_init_mac(mac);
  ue_init_config_request(mac, get_slots_per_frame_from_scs(mac->numerology));
  // nr_ue_mac_default_configs(mac);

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
  scc->dmrs_TypeA_Position = config->dmrs_TypeA_Position;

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
  scc->downlinkConfigCommon->initialDownlinkBWP->genericParameters.locationAndBandwidth = config->initialDLBWPlocationAndBandwidth;
  scc->downlinkConfigCommon->initialDownlinkBWP->genericParameters.subcarrierSpacing = config->initialDLBWPsubcarrierSpacing;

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
  *pdcchCCSetup->controlResourceSetZero = config->initialDLBWPcontrolResourceSetZero;
  pdcchCCSetup->searchSpaceZero = calloc_or_fail(1, sizeof(*pdcchCCSetup->searchSpaceZero));
  pdcchCCSetup->commonControlResourceSet = NULL;

  INIT_SETUP_RELEASE(PDSCH_ConfigCommon, scc->downlinkConfigCommon->initialDownlinkBWP->pdsch_ConfigCommon);
  NR_SetupRelease_PDSCH_ConfigCommon_t *pdsch_ConfigCommon = scc->downlinkConfigCommon->initialDownlinkBWP->pdsch_ConfigCommon;
  pdsch_ConfigCommon->choice.setup->pdsch_TimeDomainAllocationList =
      calloc_or_fail(1, sizeof(*pdsch_ConfigCommon->choice.setup->pdsch_TimeDomainAllocationList));
  
  NR_PDSCH_TimeDomainResourceAllocation_t *pdsch_TimeDomainAllocationList = calloc_or_fail(1, sizeof(*pdsch_TimeDomainAllocationList));
  pdsch_TimeDomainAllocationList->startSymbolAndLength = 27; // 0:13
  asn1cSeqAdd(&pdsch_ConfigCommon->choice.setup->pdsch_TimeDomainAllocationList->list, pdsch_TimeDomainAllocationList);


  scc->uplinkConfigCommon = calloc_or_fail(1, sizeof(*scc->uplinkConfigCommon));
  scc->uplinkConfigCommon->frequencyInfoUL = calloc_or_fail(1, sizeof(*scc->uplinkConfigCommon->frequencyInfoUL));
  scc->uplinkConfigCommon->initialUplinkBWP = calloc_or_fail(1, sizeof(*scc->uplinkConfigCommon->initialUplinkBWP));
  scc->uplinkConfigCommon->initialUplinkBWP->genericParameters.locationAndBandwidth = config->initialULBWPlocationAndBandwidth;
  scc->uplinkConfigCommon->initialUplinkBWP->genericParameters.subcarrierSpacing = config->initialULBWPsubcarrierSpacing;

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

  rachCCSetup->rach_ConfigGeneric.preambleReceivedTargetPower = config->preambleReceivedTargetPower;
  rachCCSetup->rach_ConfigGeneric.zeroCorrelationZoneConfig = config->zeroCorrelationZoneConfig;
  rachCCSetup->prach_RootSequenceIndex.present = NR_RACH_ConfigCommon__prach_RootSequenceIndex_PR_l839;
  rachCCSetup->prach_RootSequenceIndex.choice.l839 = 1;
  rachCCSetup->rach_ConfigGeneric.ra_ResponseWindow = config->ra_ResponseWindow;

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
  fix_scc(scc, mac_cfg->ssb_bitmap);
  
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
  mac->mac_config = mac_cfg;
  mac->tx_frame = mac->tx_slot = mac->rx_frame = mac->rx_slot = 0;

  mac->common_channels[0].ServingCellConfigCommon = get_scc_config(mac_cfg);
  mac->common_channels[0].mib = get_new_MIB_NR(mac->common_channels[0].ServingCellConfigCommon);

  f1ap_served_cell_info_t info = {};
  info.tac = malloc(sizeof(*info.tac));
  
  mac->sib1_tda = mac_cfg->sib1_tda;
  mac->ssb_bitmap = mac_cfg->ssb_bitmap;
  mac->minRXTXTIME = mac_cfg->minRXTXTIME;
  nr_mac_config_scc(mac, mac_cfg);
  nr_mac_configure_sib1(mac, &info.plmn, info.nr_cellid, *info.tac);

  mac->stack_p = NULL;
#if ENABLE_GUI 
  mac->updateGrid = nr_grid_update;
#else
  mac->updateGrid = NULL;
#endif

  return mac;
}

static void handle_ssb_meas(NR_SSB_meas_t *ssb_measurements, uint8_t ssb_index, int16_t rsrp_dbm, float_t sinr_dB)
{
  ssb_measurements->ssb_index = ssb_index;
  ssb_measurements->ssb_rsrp_dBm = rsrp_dbm;
  ssb_measurements->ssb_sinr_dB = sinr_dB;
}



typedef struct UE_RRC_SI_INFO_NR_r17_s {
  bool sib15_validity;
  NR_timer_t sib15_timer;
  bool sib16_validity;
  NR_timer_t sib16_timer;
  bool sib17_validity;
  NR_timer_t sib17_timer;
  bool sib18_validity;
  NR_timer_t sib18_timer;
  bool sib19_validity;
  NR_timer_t sib19_timer;
  bool sib20_validity;
  NR_timer_t sib20_timer;
  bool sib21_validity;
  NR_timer_t sib21_timer;
} NR_UE_RRC_SI_INFO_r17;
typedef struct UE_RRC_SI_INFO_NR_s {
  bool sib_pending;
  uint32_t default_otherSI_map[MAX_SI_GROUPS];
  bool sib1_validity;
  NR_timer_t sib1_timer;
  bool sib2_validity;
  NR_timer_t sib2_timer;
  bool sib3_validity;
  NR_timer_t sib3_timer;
  bool sib4_validity;
  NR_timer_t sib4_timer;
  bool sib5_validity;
  NR_timer_t sib5_timer;
  bool sib6_validity;
  NR_timer_t sib6_timer;
  bool sib7_validity;
  NR_timer_t sib7_timer;
  bool sib8_validity;
  NR_timer_t sib8_timer;
  bool sib9_validity;
  NR_timer_t sib9_timer;
  bool sib10_validity;
  NR_timer_t sib10_timer;
  bool sib11_validity;
  NR_timer_t sib11_timer;
  bool sib12_validity;
  NR_timer_t sib12_timer;
  bool sib13_validity;
  NR_timer_t sib13_timer;
  bool sib14_validity;
  NR_timer_t sib14_timer;
  NR_UE_RRC_SI_INFO_r17 SInfo_r17;
  // Extracted from SIB1
  int scs;
  int sib19_periodicity;
  int sib19_windowposition;
  int si_windowlength;
} NR_UE_RRC_SI_INFO;
typedef struct nr_rrc_ue_s {

  int ue_id;
  int phyCellID;

  void *stack_p;
  NR_UE_RRC_SI_INFO SInfo;
} nr_rrc_ue_t;
static void my_nr_ue_decode_mib(nr_mac_ue_t *mac)
{
  LOG_D(MAC,"[L2][MAC] decode mib\n");

  if (mac->mib->cellBarred == NR_MIB__cellBarred_barred) {
    LOG_W(MAC, "Cell is barred. Going back to sync mode.\n");
    // mac->synch_request.Mod_id = mac->ue_id;
    // mac->synch_request.synch_req.target_Nid_cell = -1;
    // mac->if_module->synch_request(&mac->synch_request);
    return;
  }

  uint16_t frame = (mac->mib->systemFrameNumber.buf[0] >> mac->mib->systemFrameNumber.bits_unused);
  uint16_t frame_number_4lsb = 0;

  int extra_bits = mac->mib_additional_bits;
  for (int i = 0; i < 4; i++)
    frame_number_4lsb |= ((extra_bits >> i) & 1) << (3 - i);

  uint8_t ssb_subcarrier_offset_msb = (extra_bits >> 5) & 0x1;    //	extra bits[5]
  uint8_t ssb_subcarrier_offset = (uint8_t)mac->mib->ssb_SubcarrierOffset;

  frame = frame << 4;
  mac->mib_frame = frame | frame_number_4lsb;
  if (mac->frequency_range == FR2) {
    for (int i = 0; i < 3; i++)
      mac->mib_ssb += (((extra_bits >> (7 - i)) & 0x01) << (3 + i));
  } else{
    if(ssb_subcarrier_offset_msb)
      ssb_subcarrier_offset = ssb_subcarrier_offset | 0x10;
  }

#ifdef DEBUG_MIB
  uint8_t half_frame_bit = (extra_bits >> 4) & 0x1; //	extra bits[4]
  LOG_I(MAC,"system frame number(6 MSB bits): %d\n",  mac->mib->systemFrameNumber.buf[0]);
  LOG_I(MAC,"system frame number(with LSB): %d\n", (int) mac->mib_frame);
  LOG_I(MAC,"subcarrier spacing (0=15or60, 1=30or120): %d\n", (int)mac->mib->subCarrierSpacingCommon);
  LOG_I(MAC,"ssb carrier offset(with MSB):  %d\n", (int)ssb_subcarrier_offset);
  LOG_I(MAC,"dmrs type A position (0=pos2,1=pos3): %d\n", (int)mac->mib->dmrs_TypeA_Position);
  LOG_I(MAC,"controlResourceSetZero: %d\n", (int)mac->mib->pdcch_ConfigSIB1.controlResourceSetZero);
  LOG_I(MAC,"searchSpaceZero: %d\n", (int)mac->mib->pdcch_ConfigSIB1.searchSpaceZero);
  LOG_I(MAC,"cell barred (0=barred,1=notBarred): %d\n", (int)mac->mib->cellBarred);
  LOG_I(MAC,"intra frequency reselection (0=allowed,1=notAllowed): %d\n", (int)mac->mib->intraFreqReselection);
  LOG_I(MAC,"half frame bit(extra bits):    %d\n", (int)half_frame_bit);
  LOG_I(MAC,"ssb index(extra bits):         %d\n", (int)mac->mib_ssb);
#endif

  mac->ssb_subcarrier_offset = ssb_subcarrier_offset;
  mac->dmrs_TypeA_Position = mac->mib->dmrs_TypeA_Position;

  if (mac->get_sib1) {
    fapi_nr_dl_config_request_t dl_config = {};
    ue_dci_configuration(mac, &dl_config, mac->mib_frame, 0);
  }
}

static void update_mib_conf(NR_MIB_t *target, NR_MIB_t *source)
{
  target->systemFrameNumber.size = source->systemFrameNumber.size;
  target->systemFrameNumber.bits_unused = source->systemFrameNumber.bits_unused;
  if (!target->systemFrameNumber.buf)
    target->systemFrameNumber.buf = calloc(target->systemFrameNumber.size, sizeof(*target->systemFrameNumber.buf));
  for (int i = 0; i < target->systemFrameNumber.size; i++)
    target->systemFrameNumber.buf[i] = source->systemFrameNumber.buf[i];
  target->subCarrierSpacingCommon = source->subCarrierSpacingCommon;
  target->ssb_SubcarrierOffset = source->ssb_SubcarrierOffset;
  target->dmrs_TypeA_Position = source->dmrs_TypeA_Position;
  target->pdcch_ConfigSIB1 = source->pdcch_ConfigSIB1;
  target->cellBarred = source->cellBarred;
  target->intraFreqReselection = source->intraFreqReselection;
}


static void my_nr_rrc_mac_config_req_mib(nr_mac_ue_t *mac, NR_MIB_t *mib,  bool barred)
{
  int ret = pthread_mutex_lock(&mac->dl_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);
  AssertFatal(mib, "MIB should not be NULL\n");
  if (!mac->mib)
    mac->mib = calloc(1, sizeof(*mac->mib));
  if (barred)
    mac->state = UE_BARRED;
  else if (mac->state == UE_BARRED) {
    // it is synched as we received MIB
    // my_nr_ue_decode_mib is transitionining to the correct state
    mac->state = UE_NOT_SYNC;
  }
  update_mib_conf(mac->mib, mib);

  my_nr_ue_decode_mib(mac);

  if (mac->state == UE_NOT_SYNC) {
      mac->state = UE_RECEIVING_SIB;
  }

  ret = pthread_mutex_unlock(&mac->dl_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);
}


/*brief decode BCCH-BCH (MIB) message*/
static void nr_rrc_ue_decode_NR_BCCH_BCH_Message(nr_rrc_ue_t *rrc,
                                                 const uint32_t phycellid,
                                                 uint8_t *const bufferP,
                                                 const uint8_t buffer_len)
{
  NR_BCCH_BCH_Message_t *bcch_message = NULL;
  rrc->phyCellID = phycellid;

  asn_dec_rval_t dec_rval = uper_decode_complete(NULL,
                                                 &asn_DEF_NR_BCCH_BCH_Message,
                                                 (void **)&bcch_message,
                                                 (const void *)bufferP,
                                                 buffer_len);

  if ((dec_rval.code != RC_OK) || (dec_rval.consumed == 0)) {
    LOG_E(NR_RRC, "NR_BCCH_BCH decode error\n");
    return;
  }
  if (0)
    xer_fprint(stdout, &asn_DEF_NR_BCCH_BCH_Message, (void *)bcch_message);
    
  bool barred = bcch_message->message.choice.mib->cellBarred == NR_MIB__cellBarred_barred;

  if (bcch_message->message.present == NR_BCCH_BCH_MessageType_PR_mib) {
          my_nr_rrc_mac_config_req_mib(rrc->stack_p,
                                bcch_message->message.choice.mib,
                                barred);
  } else {
    LOG_E(NR_RRC, "RRC-received BCCH message is not a MIB\n");
    ASN_STRUCT_FREE(asn_DEF_NR_BCCH_BCH_Message, bcch_message);
  }
  return;
}


static void nr_rrc_configure_default_SI(NR_UE_RRC_SI_INFO *SI_info,
                                        NR_SI_SchedulingInfo_t *si_SchedulingInfo,
                                        NR_SI_SchedulingInfo_v1700_t *si_SchedulingInfo_v1700)
{
  for (int i = 0; i < MAX_SI_GROUPS; i++)
    SI_info->default_otherSI_map[i] = 0;
  int nb_groups = 0;
  if (si_SchedulingInfo) {
    nb_groups = si_SchedulingInfo->schedulingInfoList.list.count;
    AssertFatal(nb_groups <= MAX_SI_GROUPS, "Exceeding max number of SI groups configured\n");
    for (int i = 0; i < nb_groups; i++) {
      NR_SchedulingInfo_t *schedulingInfo = si_SchedulingInfo->schedulingInfoList.list.array[i];
      for (int j = 0; j < schedulingInfo->sib_MappingInfo.list.count; j++) {
        NR_SIB_TypeInfo_t *sib_Type = schedulingInfo->sib_MappingInfo.list.array[j];
        SI_info->default_otherSI_map[i] |= 1 << sib_Type->type;
      }
    }
  }

  if (si_SchedulingInfo_v1700) {
    int start_idx = nb_groups;
    nb_groups += si_SchedulingInfo_v1700->schedulingInfoList2_r17.list.count;
    AssertFatal(nb_groups <= MAX_SI_GROUPS, "Exceeding max number of SI groups configured\n");
    for (int i = 0; i < si_SchedulingInfo_v1700->schedulingInfoList2_r17.list.count; i++) {
      NR_SchedulingInfo2_r17_t *schedulingInfo2 = si_SchedulingInfo_v1700->schedulingInfoList2_r17.list.array[i];
      for (int j = 0; j < schedulingInfo2->sib_MappingInfo_r17.list.count; j++) {
        NR_SIB_TypeInfo_v1700_t *sib_TypeInfo_v1700 = schedulingInfo2->sib_MappingInfo_r17.list.array[j];
        if (sib_TypeInfo_v1700->sibType_r17.present == NR_SIB_TypeInfo_v1700__sibType_r17_PR_type1_r17) {
          SI_info->default_otherSI_map[start_idx + i] |= 1 << (sib_TypeInfo_v1700->sibType_r17.choice.type1_r17 + 13);
        }
      }
    }
  }
}
static void nr_rrc_process_sib1(nr_rrc_ue_t *rrc, NR_UE_RRC_SI_INFO *SI_info, NR_SIB1_t *sib1)
{
  if(0)
    xer_fprint(stdout, &asn_DEF_NR_SIB1, (const void *) sib1);
  LOG_D(NR_RRC, "SIB1 decoded\n");
  // nr_timer_start(&SI_info->sib1_timer);
  SI_info->sib1_validity = true;
  // if (rrc->nrRrcState == RRC_STATE_IDLE_NR) {
  //   rrc->ra_trigger = RRC_CONNECTION_SETUP;
  // }

  NR_SIB1_v1700_IEs_t *sib1_v1700 = NULL;
  NR_SI_SchedulingInfo_v1700_t *si_SchedInfo_v1700 = NULL;
  if (sib1->nonCriticalExtension
      && sib1->nonCriticalExtension->nonCriticalExtension
      && sib1->nonCriticalExtension->nonCriticalExtension->nonCriticalExtension) {
    sib1_v1700 = sib1->nonCriticalExtension->nonCriticalExtension->nonCriticalExtension;
    si_SchedInfo_v1700 = sib1_v1700->si_SchedulingInfo_v1700;
  }

  AssertFatal(sib1->servingCellConfigCommon, "configuration issue in SIB1\n");
  SI_info->scs = sib1->servingCellConfigCommon->downlinkConfigCommon.initialDownlinkBWP.genericParameters.subcarrierSpacing;
  SI_info->si_windowlength = (sib1->si_SchedulingInfo) ? sib1->si_SchedulingInfo->si_WindowLength : 0;
  // configure default SI
  nr_rrc_configure_default_SI(SI_info, sib1->si_SchedulingInfo, si_SchedInfo_v1700);
  // rrc->is_NTN_UE = verify_NTN_access(SI_info, sib1_v1700);
  // if (rrc->is_NTN_UE)
  //   get_sib19_schedinfo(SI_info, si_SchedInfo_v1700);

  // configure timers and constant
  // nr_rrc_set_sib1_timers_and_constants(&rrc->timers_and_constants, sib1);
  // RRC storage of SIB1 timers and constants (eg needed in re-establishment)
  // UPDATE_IE(rrc->timers_and_constants.sib1_TimersAndConstants, sib1->ue_TimersAndConstants, NR_UE_TimersAndConstants_t);
  nr_rrc_mac_config_req_sib1(rrc->stack_p, sib1, true /* can start ra? */);


}

static void nr_rrc_ue_decode_NR_BCCH_DL_SCH_Message(nr_rrc_ue_t *rrc,
                                                    uint8_t *const Sdu,
                                                    const uint8_t Sdu_len)
{
  NR_UE_RRC_SI_INFO *SI_info = &rrc->SInfo;
  SI_info->sib_pending = false;
  if (Sdu_len == 0) // decoding failed in L2
    return;

  NR_BCCH_DL_SCH_Message_t *bcch_message = NULL;
  asn_dec_rval_t dec_rval = uper_decode_complete(NULL,
                                                 &asn_DEF_NR_BCCH_DL_SCH_Message,
                                                 (void **)&bcch_message,
                                                 (const void *)Sdu,
                                                 Sdu_len);

  if ((dec_rval.code != RC_OK) && (dec_rval.consumed == 0)) {
    LOG_E(NR_RRC, "[UE %ld] Failed to decode BCCH_DLSCH_MESSAGE (%zu bits)\n", rrc->ue_id, dec_rval.consumed);
    // log_dump(NR_RRC, Sdu, Sdu_len, LOG_DUMP_CHAR,"   Received bytes:\n");
    // free the memory
    SEQUENCE_free(&asn_DEF_NR_BCCH_DL_SCH_Message, (void *)bcch_message, 1);
    return;
  }

  if (0) {
    xer_fprint(stdout, &asn_DEF_NR_BCCH_DL_SCH_Message,(void *)bcch_message);
  }

  if (bcch_message->message.present == NR_BCCH_DL_SCH_MessageType_PR_c1) {
    switch (bcch_message->message.choice.c1->present) {
      case NR_BCCH_DL_SCH_MessageType__c1_PR_systemInformationBlockType1:
        nr_rrc_process_sib1(rrc, SI_info, bcch_message->message.choice.c1->choice.systemInformationBlockType1);
        // mac layer will free after usage the sib1
        bcch_message->message.choice.c1->choice.systemInformationBlockType1 = NULL;
        break;
      case NR_BCCH_DL_SCH_MessageType__c1_PR_systemInformation:
        LOG_E(NR_RRC, "[UE %ld] Decoding SI TODO\n", rrc->ue_id);
        // NR_SystemInformation_t *si = bcch_message->message.choice.c1->choice.systemInformation;
        // nr_decode_SI(SI_info, si, rrc);
        break;
      case NR_BCCH_DL_SCH_MessageType__c1_PR_NOTHING:
      default:
        break;
    }
  }
  SEQUENCE_free(&asn_DEF_NR_BCCH_DL_SCH_Message, bcch_message, ASFM_FREE_EVERYTHING);
}

// mac -> rrc
int8_t nr_mac_rrc_data_ind_ue(const void *stack_p,
                              const int channel,
                              const uint8_t *pduP,
                              const sdu_size_t pdu_len)
{

  nr_rrc_ue_t rrc_ue = {.stack_p = stack_p};
  switch (channel) {
    case NR_BCCH_BCH:
        nr_rrc_ue_decode_NR_BCCH_BCH_Message(&rrc_ue, ((nr_mac_ue_t*)rrc_ue.stack_p)->physCellId, pduP, pdu_len);
      break;
    case NR_BCCH_DL_SCH:
        nr_rrc_ue_decode_NR_BCCH_DL_SCH_Message(&rrc_ue, pduP, pdu_len);
      break;

    default:
      LOG_W(NR_RRC, "Unknown channel %d\n", channel);

  }
  return 0;
}

//  L2 Abstraction Layer
static int handle_bcch_bch(nr_mac_ue_t *mac,
                           uint8_t *pduP,
                           unsigned int additional_bits,
                           uint32_t ssb_index,
                           uint16_t physCellId)
{
  mac->mib_ssb = ssb_index;
  mac->physCellId = physCellId;
  mac->mib_additional_bits = additional_bits;
  // if(ssb_length == 64) // lmax
  //   mac->frequency_range = FR2;
  // else
    mac->frequency_range = FR1;

  //  fixed 3 bytes MIB PDU
  nr_mac_rrc_data_ind_ue(mac, NR_BCCH_BCH, (uint8_t *)pduP, 3);
  return 0;
}



static int handle_dci(nr_mac_ue_t *mac, int frame, int slot, int dci_idx, nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu) {

    fapi_nr_dci_indication_pdu_t dci = {.coreset_type = pdcch_pdu->CoreSetType, .cset_start = 0, .dci_format = 0,
     .N_CCE = pdcch_pdu->dci_pdu[dci_idx].AggregationLevel, .n_CCE = pdcch_pdu->dci_pdu[dci_idx].CceIndex,
      .payloadSize = pdcch_pdu->dci_pdu[dci_idx].PayloadSizeBits, .rnti = pdcch_pdu->dci_pdu[dci_idx].RNTI, .ss_type = NR_SearchSpace__searchSpaceType_PR_common,
    };
    memcpy(dci.payloadBits, pdcch_pdu->dci_pdu[dci_idx].Payload, 8);
    int ret = nr_ue_process_dci_indication_pdu(mac, frame, slot, &dci);

    return ret;
}


void nr_ue_decode_BCCH_DL_SCH(nr_mac_ue_t *mac,
                              uint8_t *pduP,
                              uint32_t pdu_len)
{
    LOG_D(NR_MAC, "Decoding NR-BCCH-DL-SCH-Message (SIB1 or SI)\n");
    nr_mac_rrc_data_ind_ue(mac, NR_BCCH_DL_SCH, pduP, pdu_len);
    if (mac->get_sib1)
      mac->get_sib1 = false;
    for (int i = 0; i < MAX_SI_GROUPS; i++) {
      if (mac->get_otherSI[i])
        mac->get_otherSI[i] = false;
    }
    mac->si_SchedInfo.si_window_start = -1;
    // T(T_NRUE_MAC_DL_PDU_WITH_DATA,
    //   T_INT(SI_RNTI),
    //   T_INT(-1 /* frame, unavailable here */),
    //   T_INT(-1 /* slot, unavailable here */),
    //   T_INT(0 /* harq_pid */),
    //   T_BUFFER(pduP, pdu_len));

}

//  L2 Abstraction Layer (SIB and SI)
static int handle_bcch_dlsch(nr_mac_ue_t *mac,
                             uint8_t ack_nack,
                             uint8_t *pduP,
                             uint32_t pdu_len)
{
  if (!ack_nack) {
    LOG_E(NR_MAC, "Got NACK on NR-BCCH-DL-SCH-Message (%s)\n", mac->get_sib1 ? "SIB1" : "other SI");
    return 0;
  }
  
  nr_ue_decode_BCCH_DL_SCH(mac, pduP, pdu_len);
  return 0;
}

// L2 Abstraction Layer (ANY DLSCH but SIB)
// Note: sdu should always be processed because data and timing advance updates are transmitted by the UE
static int handle_rar(nr_mac_ue_t *mac,
                      uint8_t ack_nack,
                      uint8_t *pduP,
                      uint32_t pdu_len)
{
  if (!ack_nack) {
    LOG_W(NR_MAC,"[UE %d][RAPROC][%d.%d] CRC check failed on RAR (NAK)\n", mac->id, mac->frame, mac->slot);
    return 0;
  }
  
  nr_ue_process_rar(mac, pduP, pdu_len);

  return 0;
}


// L2 Abstraction Layer
// Note: sdu should always be processed because data and timing advance updates are transmitted by the UE
static int8_t handle_dlsch(nr_mac_ue_t *mac,
                          int harq_pid,
                          uint8_t ack_nack,
                          uint8_t *pduP,
                          uint32_t pdu_len)
{
    update_harq_status(mac,
                       harq_pid,
                       ack_nack);
  if (!ack_nack) {
    return 0;
  }

  nr_ue_process_mac_pdu(mac, pduP, pdu_len);

  return 0;
}

void mac_ue_rx_tick(void *arg, void *data_in, size_t size_in) {

  nr_mac_ue_t *mac = (nr_mac_ue_t *)arg;

  // LOG_D(MAC_UE, "mac rx tick\n");
  nfapi_nr_dl_tti_request_t *dl_req = (nfapi_nr_dl_tti_request_t *)data_in;

  // slot ind
  mac->frame = dl_req->SFN;
  mac->slot = dl_req->Slot;

  if (size_in < sizeof(*dl_req)) {
    LOG_W(MAC_UE, "Got invalid data in rx\n");
    return;
  }
  uint32_t ret_mask = 0x0;
  int dl_dci_cnt = 0;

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

          nr_dci_format_t dci_format = handle_dci(mac,
                                                  dl_req->SFN,
                                                  dl_req->Slot,
                                                  dci,
                                                  pdcch_pdu);

          if (dci_format <= NR_DL_DCI_FORMAT_2_3) {
            ++dl_dci_cnt;
          }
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

          --dl_dci_cnt;
        
        uint8_t *payload = ((uint8_t *)data_in) + sizeof(nfapi_nr_dl_tti_request_t);
        for (int i = 0; i < pdsch_pdu->TBSize[0]; i++) {
          printf("0x%02x, ", payload[i]);
        }
        printf("\n");

          if (pdsch_pdu->rnti == 0xffff) {
            ret_mask |= (handle_bcch_dlsch(mac,
                                          1, // ack_nack,
                                          payload,
                                          pdsch_pdu->TBSize[0])) << FAPI_NR_RX_PDU_TYPE_SIB;
          } else if (pdsch_pdu->rnti == mac->ra.ra_rnti) {
            // if (!dl_info->rx_ind->rx_indication_body[i].pdsch_pdu.ack_nack) {
            //   LOG_W(PHY, "Received a RAR-Msg2 but LDPC decode failed\n");
            //   // resume RAR response window timer if MSG2 decoding failed
            //   nr_timer_suspension(&mac->ra.response_window_timer);
            // } else {
              LOG_I(PHY, "Got RAR-MSG2\n");
            // }
            ret_mask |= (handle_rar(mac, 1 /* ack_nack */, payload, pdsch_pdu->TBSize[0])) << FAPI_NR_RX_PDU_TYPE_RAR;
          } else {
            int harq_pid = mac->def_dci_pdu_rel15[dl_req->Slot][NR_DL_DCI_FORMAT_1_0].harq_pid.val;
            ret_mask |= (handle_dlsch(mac, harq_pid, 1 /* ack_nack */, payload, pdsch_pdu->TBSize[0])) << FAPI_NR_RX_PDU_TYPE_DLSCH;
          }

          break;

      break;

      case NFAPI_NR_DL_TTI_SSB_PDU_TYPE:
        nfapi_nr_dl_tti_ssb_pdu_rel15_t *ssb_pdu = &dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].ssb_pdu.ssb_pdu_rel15;

        LOG_I(MAC_UE, "[%d.%d] Got SSB: payload 0x%x, PhysCellId %d, SSB idx %d, RSRP %d\n", 
                      dl_req->SFN, dl_req->Slot, 
                      ssb_pdu->bchPayload, ssb_pdu->PhysCellId,
                      ssb_pdu->SsbBlockIndex, ssb_pdu->ssbRsrp);
          // handle_rlm(rx_indication_body.ssb_pdu.radiolink_monitoring,
          //  dl_info->frame,
          //  mac);
          handle_ssb_meas(&mac->ssb_measurements,
                            ssb_pdu->SsbBlockIndex,
                            ssb_pdu->ssbRsrp,
                            123); // sinr_dB
          ret_mask |= (handle_bcch_bch(mac,
                                        &ssb_pdu->bchPayload,
                                        ssb_pdu->bchPayloadFlag,
                                        ssb_pdu->SsbBlockIndex,
                                        ssb_pdu->PhysCellId)) << FAPI_NR_RX_PDU_TYPE_SSB;
          
        break;
      default:
        LOG_E(MAC_UE, "Got unknown PDUtype %d\n", dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].PDUType);
    }

  }

}

enum {
  NR_MODEL_MAC_PRACH_PDU = 0,
  NR_MODEL_MAC_RX_IND_PDU = 1,
  NR_MODEL_MAC_UCI_IND_PDU = 2,
};

typedef struct ul_request_pdu_s {
  uint16_t PDUType;
  uint32_t PDUSize;
  union {
    nfapi_nr_prach_indication_pdu_t prach_pdu;
    nfapi_nr_rx_data_pdu_t rx_ind;
    nfapi_nr_uci_pucch_pdu_format_0_1_t uci_ind;
  };
} ul_request_pdu_t;

#define NRMODEL_NR_MAX_UL_PDUS (1)
#define NRMODEL_MAGIC (0xC0FFEE)
typedef struct ul_model_request_s {
  uint32_t header;
  /// System Frame Number (0-1023)
  uint16_t SFN;
  /// Slot number (0-19)
  uint16_t Slot;
    /// Number of PDUs that are included in this message. All PDUs in the message are numbered in order. Value 0 -> 255
  uint8_t nPDUs;
  /// List containing PDUs
  ul_request_pdu_t ul_req_body[NRMODEL_NR_MAX_UL_PDUS];
} ul_model_request_t;

ul_model_request_t ul_model_req = {};


size_t mac_ue_tx_tick(void *arg, void *data_out, size_t size_out) {

  // LOG_D(MAC_UE, "mac tx tick\n");
  nr_mac_ue_t *mac = (nr_mac_ue_t *)arg;
  if (sizeof(ul_model_req) > size_out) {
    LOG_W(MAC_gNB, "Cannot copy sched info into tx buffer\n");
    return -1;
  }

  ul_model_req.header = NRMODEL_MAGIC; // magic
  ul_model_req.nPDUs = 0; // вместо memset пока что так
  ul_model_req.SFN = mac->frame; // rx == tx пока что (не на перед планируем)
  ul_model_req.Slot = mac->slot;

  if (mac->ra.RA_active) {
    LOG_D(MAC_UE, "[UE %d] RA is active\n", mac->id);

    bool is_prach_in_slot = nr_ue_prach_scheduler(mac, ul_model_req.SFN, ul_model_req.Slot);
    if (is_prach_in_slot) {
      fapi_nr_ul_config_request_t *ul_config_req = &mac->ul_config_request[ul_model_req.Slot];

      ul_model_req.ul_req_body[ul_model_req.nPDUs].PDUType = NR_MODEL_MAC_PRACH_PDU;
      ul_model_req.ul_req_body[ul_model_req.nPDUs].PDUSize = sizeof(nfapi_nr_prach_indication_pdu_t);
      nfapi_nr_prach_indication_pdu_t *prach_pdu = &ul_model_req.ul_req_body[ul_model_req.nPDUs].prach_pdu;
      ++ul_model_req.nPDUs;

      fapi_nr_ul_config_prach_pdu *ue_prach_pdu = &ul_config_req->ul_config_list[0].prach_config_pdu;

      prach_pdu->avg_rssi = 0; // todo in channel
      prach_pdu->avg_snr = 0; // todo in channel
      prach_pdu->freq_index = 0; //ue_prach_pdu->freq_msg1;
      prach_pdu->num_preamble = 1;
      prach_pdu->phy_cell_id = ue_prach_pdu->phys_cell_id;
      prach_pdu->slot_index = ue_prach_pdu->prach_slot;
      prach_pdu->symbol_index = ue_prach_pdu->prach_start_symbol;
      prach_pdu->preamble_list[0].preamble_index = ue_prach_pdu->ra_PreambleIndex;
      prach_pdu->preamble_list[0].preamble_pwr = 0; // todo in channel
      prach_pdu->preamble_list[0].timing_advance = 0; // todo in channel

      LOG_I(MAC_UE, "[UE %d] Send prach with preamble %d in slot %d, PhysCellId %d, rnti 0x%x\n", mac->id, ue_prach_pdu->ra_PreambleIndex, ue_prach_pdu->prach_slot, ue_prach_pdu->phys_cell_id, mac->ra.ra_rnti);

    }
  }

  if (mac->ul_pdus_to_send > 0) {
      fapi_nr_ul_config_request_pdu_t *lockGet_ul_iterator(nr_mac_ue_t *mac, frame_t frame_tx, int slot_tx);
      fapi_nr_ul_config_request_pdu_t *ulcfg_pdu = lockGet_ul_iterator(mac, mac->frame, mac->slot);
      while (ulcfg_pdu && ulcfg_pdu->pdu_type != FAPI_NR_END) {
        switch (ulcfg_pdu->pdu_type)
        {
        case FAPI_NR_UL_CONFIG_TYPE_PUCCH: 
        {
          fapi_nr_ul_config_pucch_pdu *pdu = &ulcfg_pdu->pucch_config_pdu;
          LOG_I(MAC_UE, "Send ULCCH with pdu %llu\n", pdu->payload);
          
          ul_model_req.ul_req_body[ul_model_req.nPDUs].PDUType = NR_MODEL_MAC_UCI_IND_PDU;
          ul_model_req.ul_req_body[ul_model_req.nPDUs].PDUSize = sizeof(nfapi_nr_uci_indication_t);
          nfapi_nr_uci_indication_t *uci_ind = &ul_model_req.ul_req_body[ul_model_req.nPDUs].uci_ind;
          ++ul_model_req.nPDUs;

          uci_ind->num_ucis = 1;
          uci_ind->uci_list = CALLOC(uci_ind->num_ucis, sizeof(nfapi_nr_uci_t)); // free in gNB
          nfapi_nr_uci_pucch_pdu_format_0_1_t *pucch = &uci_ind->uci_list[0].pucch_pdu_format_0_1;
          uci_ind->uci_list[0].pdu_type = NFAPI_NR_UCI_FORMAT_0_1_PDU_TYPE;
          uci_ind->uci_list[0].pdu_size = sizeof(nfapi_nr_uci_pucch_pdu_format_0_1_t);
          uci_ind->sfn = mac->frame;
          uci_ind->slot = mac->slot;
          pucch->harq.num_harq = 1;
          pucch->harq.harq_list[0].harq_value = 0; // 0 = ack //pdu->harq_pid;
          pucch->harq.harq_confidence_level = 0;
          pucch->pucch_format = pdu->format_type;
          pucch->rnti = mac->crnti;
          pucch->pduBitmap = 2; // 0b10 -> harq, 0b01 -> SR

          release_ul_config(ulcfg_pdu, true);
          break;
        }
        case FAPI_NR_UL_CONFIG_TYPE_PUSCH:
        {
          nfapi_nr_ue_pusch_pdu_t *pdu = &ulcfg_pdu->pusch_config_pdu;
          LOG_I(MAC_UE, "Send ULSCH with pdu len %d\n", pdu->tx_request_body.pdu_length);
          
          ul_model_req.ul_req_body[ul_model_req.nPDUs].PDUType = NR_MODEL_MAC_RX_IND_PDU;
          ul_model_req.ul_req_body[ul_model_req.nPDUs].PDUSize = sizeof(nfapi_nr_rx_data_pdu_t);
          nfapi_nr_rx_data_pdu_t *rx = &ul_model_req.ul_req_body[ul_model_req.nPDUs].rx_ind;
          ++ul_model_req.nPDUs;
  
          rx->handle = 0; // not used?
          rx->rnti = pdu->rnti;
          rx->pdu_length = pdu->tx_request_body.pdu_length;
          rx->pdu = pdu->tx_request_body.fapiTxPdu;

          release_ul_config(ulcfg_pdu, true);
          break;
        }
        default:
          break;
        }

        ulcfg_pdu++;
      }

  }


  memcpy(data_out, (void *)&ul_model_req, sizeof(ul_model_req)); // todo play with pointers instead of copy

  return sizeof(ul_model_req);
}

static void handle_nr_rach(nr_mac_gnb_t *gNB, nfapi_nr_prach_indication_pdu_t *rach, int sfn, int slot) {
    LOG_D(MAC_gNB, "Calling initiate_ra_proc RACH:SFN/SLOT:%d/%d\n", sfn, slot);

      if (rach->num_preamble > 1) {
        LOG_E(MAC_gNB, "Not more than 1 preamble per RACH PDU supported, ignoring the rest\n");
      }
      nr_initiate_ra_proc(gNB,
                          sfn,
                          slot,
                          rach->preamble_list[0].preamble_index,
                          rach->freq_index,
                          rach->symbol_index,
                          rach->preamble_list[0].timing_advance,
                          rach->preamble_list[0].preamble_pwr);
}

static void handle_nr_ulsch(nr_mac_gnb_t *gNB, nfapi_nr_rx_data_pdu_t *rx, int sfn, int slot)
{
      LOG_D(NR_MAC, "%4d.%2d Calling rx_sdu\n", sfn, slot);

      /* if CRC passes, pass PDU, otherwise pass NULL as error indication */
      nr_rx_sdu(gNB,
                sfn,
                slot,
                rx->rnti,
                rx->pdu ? rx->pdu : NULL,
                rx->pdu_length,
                rx->harq_id,
                rx->timing_advance,
                rx->ul_cqi,
                rx->rssi);
}


void handle_nr_uci(nr_mac_gnb_t *mac, nfapi_nr_uci_indication_t *uci_ind, const frame_t frame, const slot_t slot)
{
  // if(NFAPI_MODE == NFAPI_MODE_PNF) {
  //   if (uci_ind->num_ucis > 0) {
  //     LOG_D(PHY,"PNF Sending UL_info->num_ucis:%d PDU_type: %d, SFN/SF:%d.%d \n", uci_ind->num_ucis, uci_ind->uci_list[0].pdu_type ,UL_info->frame, UL_info->slot);
  //     oai_nfapi_nr_uci_indication(&UL_info->uci_ind);
  //     uci_ind->num_ucis = 0;
  //   }
  //   return;
  // }

  int num_ucis = uci_ind->num_ucis;
  nfapi_nr_uci_t *uci_list = uci_ind->uci_list;

  for (int i = 0; i < num_ucis; i++) {
    switch (uci_list[i].pdu_type) {
      case NFAPI_NR_UCI_PUSCH_PDU_TYPE:
        LOG_E(MAC, "%s(): unhandled NFAPI_NR_UCI_PUSCH_PDU_TYPE\n", __func__);
        break;

      case NFAPI_NR_UCI_FORMAT_0_1_PDU_TYPE: {
        const nfapi_nr_uci_pucch_pdu_format_0_1_t *uci_pdu = &uci_list[i].pucch_pdu_format_0_1;
        LOG_D(NR_MAC, "The received uci has sfn slot %d %d, num_ucis %d and pdu_size %d\n",
                uci_ind->sfn, uci_ind->slot, num_ucis, uci_list[i].pdu_size);
        handle_nr_uci_pucch_0_1(mac, frame, slot, uci_pdu);
        break;
      }

      case NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE: {
        const nfapi_nr_uci_pucch_pdu_format_2_3_4_t *uci_pdu = &uci_list[i].pucch_pdu_format_2_3_4;
        handle_nr_uci_pucch_2_3_4(mac, frame, slot, uci_pdu);
        break;
      }
    }
    LOG_D(MAC, "UCI handled\n");
  }

  uci_ind->num_ucis = 0;

}


void mac_gnb_rx_tick(void *arg, void *data_in, size_t size_in) {
  // LOG_I(MAC_gNB, "mac rx tick\n");
  ul_model_request_t *ul_req = (ul_model_request_t *)data_in;

  if (ul_model_req.header != NRMODEL_MAGIC) {
    LOG_W(MAC_gNB, "Something went wrong with ul request to gNB\n");
    return;
  }
  
  nr_mac_gnb_t *gNB = (nr_mac_gnb_t *)arg;
  if (gNB->rx_frame != ul_req->SFN || gNB->rx_slot != ul_req->Slot) {
    LOG_I(MAC_gNB, "Not syncd! gNB cur frame.slot [%d.%d] is not equal to ul req frame.slot [%d.%d]\n", gNB->rx_frame, gNB->rx_slot, ul_req->SFN, ul_req->Slot);
    return;
  }

  for (int pdu = 0; pdu < ul_req->nPDUs; pdu++) {
    switch (ul_req->ul_req_body[pdu].PDUType)
    {
    case NR_MODEL_MAC_PRACH_PDU:
      nfapi_nr_prach_indication_pdu_t *prach = &ul_req->ul_req_body[pdu].prach_pdu;
      if (prach->num_preamble > 0) {
        LOG_I(MAC_gNB, "Got prach with preamble idx %d\n", prach->preamble_list[0].preamble_index);
        handle_nr_rach(gNB, prach, gNB->rx_frame, gNB->rx_slot);
      }
      break;
    
    case NR_MODEL_MAC_RX_IND_PDU:
      // TODO check if scheduled..
      nfapi_nr_rx_data_pdu_t *rx_ind = &ul_req->ul_req_body[pdu].rx_ind;
      LOG_I(MAC_gNB, "Got rx indication with crc status %s\n", rx_ind->pdu == NULL ? "NOK" : "OK");
      handle_nr_ulsch(gNB, rx_ind, gNB->rx_frame, gNB->rx_slot);
      break;
    
    case NR_MODEL_MAC_UCI_IND_PDU:
      nfapi_nr_uci_indication_t *uci_ind = &ul_req->ul_req_body[pdu].uci_ind;
      LOG_I(MAC_gNB, "Got UCI indication list with %d ucis\n", uci_ind->num_ucis);
      handle_nr_uci(gNB, uci_ind, gNB->rx_frame, gNB->rx_slot);

      free(uci_ind->uci_list);
      break;
  
    default:
      LOG_W(MAC_gNB, "Got unknown pdu type %d\n", ul_req->ul_req_body[pdu].PDUType);
      break;
    }
  }

  // slot ind rx
  gNB->rx_slot = (gNB->rx_slot + 1) % gNB->frame_structure.numb_slots_frame;
  if (gNB->rx_slot == 0) {
      gNB->rx_frame = (gNB->rx_frame + 1) % 1024;
  } else {
      gNB->rx_frame = gNB->rx_frame;
  }
}

NR_Sched_Rsp_t sched_info = {}; // sched response (todo maybe take from pool)
size_t mac_gnb_tx_tick(void *arg, void *data_out, size_t size_out) {
  // LOG_I(MAC_gNB, "mac tx tick\n");

  if (sizeof(sched_info.DL_req) > size_out) {
    LOG_W(MAC_gNB, "Cannot copy sched info into tx buffer\n");
    return -1;
  }
  nr_mac_gnb_t *gNB = (nr_mac_gnb_t *)arg;
  sched_info.DL_req.dl_tti_request_body.nPDUs = 0;
  sched_info.TX_req.Number_of_PDUs = 0;

  // clear_sched info
  gNB_dl_scheduler(gNB, gNB->tx_frame, gNB->tx_slot, &sched_info);
  // gNB_ul_scheduler(gNB, gNB->rx_frame, gNB->rx_slot, &sched_info); // TODO

  memcpy(data_out, (void *)&sched_info.DL_req, sizeof(sched_info.DL_req)); // todo play with pointers instead of copy

  if (sched_info.TX_req.Number_of_PDUs > 0 && sched_info.TX_req.pdu_list[0].num_TLV > 0) {
    memcpy(((uint8_t *)data_out) + sizeof(sched_info.DL_req), (void *)sched_info.TX_req.pdu_list[0].TLVs[0].value.direct, sched_info.TX_req.pdu_list[0].TLVs[0].length); // todo play with pointers instead of copy
    LOG_D(MAC_gNB, "Copying tx req from gnb pdu len %d\n", sched_info.TX_req.pdu_list[0].TLVs[0].length);
    for (int i = 0; i < sched_info.TX_req.pdu_list[0].TLVs[0].length; i++) {
      printf("0x%02x, ", ((uint8_t *)sched_info.TX_req.pdu_list[0].TLVs[0].value.direct)[i]);
    }
    printf("\n");
  }

  // slot ind tx
  gNB->tx_slot = (gNB->tx_slot + 1) % gNB->frame_structure.numb_slots_frame;
  if (gNB->tx_slot == 0) {
      gNB->tx_frame = (gNB->tx_frame + 1) % 1024;
  } else {
      gNB->tx_frame = gNB->tx_frame;
  }

  return sizeof(sched_info.DL_req);
}