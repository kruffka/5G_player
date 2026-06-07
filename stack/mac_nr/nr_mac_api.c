#include "nr_mac_api.h"
#include "log.h"
#include "stack/mac_nr/NR_MAC_UE/mac_proto.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_mac_gNB.h"
#include "src/gnb/gnb_api.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_radio_config.h"
#include "stack/mac_nr/NR_MAC_gNB/mac_proto.h"
#include "resource_grid_if.h"
#include "SCHED_NR/fapi_nr_l1.h"    
#include "NR_DL-CCCH-Message.h"
#include "stack/mac_nr/nr_rrc_ue_defs.h"

bool print_asn1 = false;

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
  mac->ssb_start_subcarrier = 168;
  LOG_W(MAC, "Hardcoded ssb start subcarrier %d\n", mac->ssb_start_subcarrier);

  int ret = pthread_mutex_init(&mac->dl_if, NULL);
  AssertFatal(ret == 0, "Mutex init failed\n");
  ret = pthread_mutex_init(&mac->ul_if, NULL);
  AssertFatal(ret == 0, "Mutex init failed\n");


  mac->id = mac_cfg->id;
  nr_ue_init_mac(mac);
  ue_init_config_request(mac, get_slots_per_frame_from_scs(mac->numerology));
  // nr_ue_mac_default_configs(mac);
  mac->if_module = nr_ue_if_module_init(mac->id);
  mac->rrc_ue = calloc(1, sizeof(nr_rrc_ue_t));
  ((nr_rrc_ue_t *)mac->rrc_ue)->stack_p = mac;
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
  pdcchCCSetup->commonControlResourceSet = calloc_or_fail(1, sizeof(*pdcchCCSetup->commonControlResourceSet));
  pdcchCCSetup->commonControlResourceSet->controlResourceSetId = 1;
  pdcchCCSetup->commonControlResourceSet->frequencyDomainResources.buf = CALLOC(1, 6);
  pdcchCCSetup->commonControlResourceSet->frequencyDomainResources.buf[0] = 0xff;
  pdcchCCSetup->commonControlResourceSet->frequencyDomainResources.buf[1] = 0;
  pdcchCCSetup->commonControlResourceSet->frequencyDomainResources.buf[2] = 0;
  pdcchCCSetup->commonControlResourceSet->frequencyDomainResources.buf[3] = 0;
  pdcchCCSetup->commonControlResourceSet->frequencyDomainResources.buf[4] = 0;
  pdcchCCSetup->commonControlResourceSet->frequencyDomainResources.buf[5] = 0;
  pdcchCCSetup->commonControlResourceSet->frequencyDomainResources.size = 6;
  pdcchCCSetup->commonControlResourceSet->duration = 2;
  pdcchCCSetup->commonControlResourceSet->cce_REG_MappingType.present = NR_ControlResourceSet__cce_REG_MappingType_PR_interleaved;
  pdcchCCSetup->commonControlResourceSet->cce_REG_MappingType.choice.interleaved = calloc_or_fail(1, sizeof(*pdcchCCSetup->commonControlResourceSet->cce_REG_MappingType.choice.interleaved));
  pdcchCCSetup->commonControlResourceSet->cce_REG_MappingType.choice.interleaved->interleaverSize = NR_ControlResourceSet__cce_REG_MappingType__interleaved__interleaverSize_n2;
  pdcchCCSetup->commonControlResourceSet->cce_REG_MappingType.choice.interleaved->shiftIndex = calloc_or_fail(1, sizeof(*pdcchCCSetup->commonControlResourceSet->cce_REG_MappingType.choice.interleaved->shiftIndex));
  *pdcchCCSetup->commonControlResourceSet->cce_REG_MappingType.choice.interleaved->shiftIndex = *scc->physCellId;
  pdcchCCSetup->commonControlResourceSet->cce_REG_MappingType.choice.interleaved->reg_BundleSize = NR_ControlResourceSet__cce_REG_MappingType__interleaved__reg_BundleSize_n6;
  // pdcchCCSetup->commonControlResourceSet->cce_REG_MappingType.choice.nonInterleaved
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
  rachCCSetup->prach_RootSequenceIndex.present = NR_RACH_ConfigCommon__prach_RootSequenceIndex_PR_l139;
  rachCCSetup->prach_RootSequenceIndex.choice.l139 = 1;
  rachCCSetup->rach_ConfigGeneric.ra_ResponseWindow = config->ra_ResponseWindow;
  rach_ConfigCommon->choice.setup->rach_ConfigGeneric.prach_ConfigurationIndex = config->prach_ConfigurationIndex;

  rachCCSetup->rsrp_ThresholdSSB = calloc_or_fail(1, sizeof(*rachCCSetup->rsrp_ThresholdSSB));
  *rachCCSetup->rsrp_ThresholdSSB = config->rsrp_ThresholdSSB;
  rachCCSetup->msg1_SubcarrierSpacing = calloc_or_fail(1, sizeof(*rachCCSetup->msg1_SubcarrierSpacing));
  *rachCCSetup->msg1_SubcarrierSpacing = config->msg1_SubcarrierSpacing;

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
    
    NR_NTN_Config_r17_t *ntn = scc->ext2->ntn_Config_r17;
    
    // ntn_UlSyncValidityDuration_r17
    ntn->ntn_UlSyncValidityDuration_r17 = calloc_or_fail(1, sizeof(long));
    *ntn->ntn_UlSyncValidityDuration_r17 = 10;
    
    // cellSpecificKoffset_r17
    ntn->cellSpecificKoffset_r17 = calloc_or_fail(1, sizeof(*ntn->cellSpecificKoffset_r17));
    *ntn->cellSpecificKoffset_r17 = 1;
    
    // kmac_r17
    ntn->kmac_r17 = calloc_or_fail(1, sizeof(*ntn->kmac_r17));
    *ntn->kmac_r17 = 1;
    
    // Эфемериды
    ntn->ephemerisInfo_r17 = calloc_or_fail(1, sizeof(*ntn->ephemerisInfo_r17));
    ntn->ephemerisInfo_r17->present = NR_EphemerisInfo_r17_PR_positionVelocity_r17;
    ntn->ephemerisInfo_r17->choice.positionVelocity_r17 =
        calloc_or_fail(1, sizeof(*ntn->ephemerisInfo_r17->choice.positionVelocity_r17));
    
    NR_PositionVelocity_r17_t *posVel = ntn->ephemerisInfo_r17->choice.positionVelocity_r17;
    posVel->positionX_r17 = 6971000;
    posVel->positionY_r17 = 0;
    posVel->positionZ_r17 = 0;
    posVel->velocityVX_r17 = 0;
    posVel->velocityVY_r17 = 7500;
    posVel->velocityVZ_r17 = 0;
    
    // TA информация
    ntn->ta_Info_r17 = calloc_or_fail(1, sizeof(*ntn->ta_Info_r17));
    ntn->ta_Info_r17->ta_Common_r17 = -1;
    ntn->ta_Info_r17->ta_CommonDrift_r17 = 
        calloc_or_fail(1, sizeof(*ntn->ta_Info_r17->ta_CommonDrift_r17));
    *ntn->ta_Info_r17->ta_CommonDrift_r17 = 0;
    ntn->ta_Info_r17->ta_CommonDriftVariant_r17 = 
        calloc_or_fail(1, sizeof(*ntn->ta_Info_r17->ta_CommonDriftVariant_r17));
    *ntn->ta_Info_r17->ta_CommonDriftVariant_r17 = 0;
    
    // Поляризация
    ntn->ntn_PolarizationDL_r17 = calloc_or_fail(1, sizeof(*ntn->ntn_PolarizationDL_r17));
    *ntn->ntn_PolarizationDL_r17 = NR_NTN_Config_r17__ntn_PolarizationDL_r17_rhcp;
    
    ntn->ntn_PolarizationUL_r17 = calloc_or_fail(1, sizeof(*ntn->ntn_PolarizationUL_r17));
    *ntn->ntn_PolarizationUL_r17 = NR_NTN_Config_r17__ntn_PolarizationUL_r17_rhcp;
    
    LOG_I(NR_MAC, "SCC ext2->ntn_Config_r17 filled successfully\n");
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

void nr_mac_fill_du_sibs_with_sib19(nr_mac_gnb_t *nrmac)
{
    NR_COMMON_channels_t *cc = &nrmac->common_channels[0];
    seq_arr_t *du_SIBs = cc->du_SIBs;
    
    // Инициализируем du_SIBs если ещё не создан
    if (du_SIBs == NULL) {
        du_SIBs = calloc(1, sizeof(*du_SIBs));
        AssertFatal(du_SIBs != NULL, "Cannot allocate du_SIBs\n");
        seq_arr_init(du_SIBs, sizeof(nr_SIBs_t));
        cc->du_SIBs = du_SIBs;
    }
    
    // Проверяем, нет ли уже SIB19
    for (int i = 0; i < du_SIBs->size; i++) {
        nr_SIBs_t *sib = (nr_SIBs_t *)seq_arr_at(du_SIBs, i);
        if (sib->SIB_type == 19) {
            LOG_W(NR_MAC, "SIB19 already exists in du_SIBs at index %d\n", i);
            return;
        }
    }
    
    // Создаём SIB19
    NR_SIB19_r17_t *sib19 = calloc(1, sizeof(NR_SIB19_r17_t));
    AssertFatal(sib19 != NULL, "Cannot allocate SIB19\n");
    
    // NTN конфигурация
    sib19->ntn_Config_r17 = calloc(1, sizeof(*sib19->ntn_Config_r17));
    AssertFatal(sib19->ntn_Config_r17 != NULL, "Cannot allocate ntn_Config\n");
    
    NR_NTN_Config_r17_t *ntn = sib19->ntn_Config_r17;
    
    // Эфемериды
    ntn->ephemerisInfo_r17 = calloc(1, sizeof(*ntn->ephemerisInfo_r17));
    AssertFatal(ntn->ephemerisInfo_r17 != NULL, "Cannot allocate ephemerisInfo\n");
    
    ntn->ephemerisInfo_r17->present = NR_EphemerisInfo_r17_PR_positionVelocity_r17;
    ntn->ephemerisInfo_r17->choice.positionVelocity_r17 = calloc(1, sizeof(NR_PositionVelocity_r17_t));
    AssertFatal(ntn->ephemerisInfo_r17->choice.positionVelocity_r17 != NULL, 
                "Cannot allocate positionVelocity\n");

    NR_PositionVelocity_r17_t *posVel = ntn->ephemerisInfo_r17->choice.positionVelocity_r17;
    posVel->positionX_r17 = 7000000;
    posVel->positionY_r17 = 0;
    posVel->positionZ_r17 = 0;
    posVel->velocityVX_r17 = 0;
    posVel->velocityVY_r17 = 7500;
    posVel->velocityVZ_r17 = 0;
    
    // TA информация
    ntn->ta_Info_r17 = calloc(1, sizeof(*ntn->ta_Info_r17));
    AssertFatal(ntn->ta_Info_r17 != NULL, "Cannot allocate ta_Info\n");
    ntn->ta_Info_r17->ta_Common_r17 = 0;
    ntn->ta_Info_r17->ta_CommonDrift_r17 = 0;
    ntn->ta_Info_r17->ta_CommonDriftVariant_r17 = 0;
    
    // Поляризация
    ntn->ntn_PolarizationDL_r17 = calloc(1, sizeof(*ntn->ntn_PolarizationDL_r17));
    *ntn->ntn_PolarizationDL_r17 = NR_NTN_Config_r17__ntn_PolarizationDL_r17_rhcp;
    
    ntn->ntn_PolarizationUL_r17 = calloc(1, sizeof(*ntn->ntn_PolarizationUL_r17));
    *ntn->ntn_PolarizationUL_r17 = NR_NTN_Config_r17__ntn_PolarizationUL_r17_rhcp;
    
    if (ntn->kmac_r17 == NULL) {
        ntn->kmac_r17 = calloc(1, sizeof(*ntn->kmac_r17));
        AssertFatal(ntn->kmac_r17 != NULL, "Cannot allocate kmac_r17\n");
    }
    *ntn->kmac_r17 = 1;
    
    // cellSpecificKoffset_r17 - это указатель
    if (ntn->cellSpecificKoffset_r17 == NULL) {
        ntn->cellSpecificKoffset_r17 = calloc(1, sizeof(*ntn->cellSpecificKoffset_r17));
        AssertFatal(ntn->cellSpecificKoffset_r17 != NULL, "Cannot allocate cellSpecificKoffset_r17\n");
    }
    *ntn->cellSpecificKoffset_r17 = 0;
    // T-Service
    sib19->t_Service_r17 = 0;
    
    // Добавляем в массив du_SIBs
    nr_SIBs_t sib_entry = {0};
    sib_entry.SIB_type = 19;
    
    seq_arr_push_back(du_SIBs, &sib_entry, sizeof(nr_SIBs_t));
    
    LOG_I(NR_MAC, "SIB19 added to du_SIBs. Total DU SIBs: %d\n", du_SIBs->size);
}

static void RCconfig_nr_macrlc(nr_mac_gnb_t *gNB, gnb_mac_config_t *mac_cfg)
{
  gNB->pre_processor_dl = nr_init_dlsch_preprocessor(0);
  gNB->pre_processor_ul = nr_init_ulsch_preprocessor(0);
  gNB->radio_config.minRXTXTIME = mac_cfg->minRXTXTIME;
  LOG_I(GNB_APP, "minTXRXTIME %d\n", mac_cfg->minRXTXTIME);
 
  if (mac_cfg->disable_harq)
    LOG_W(GNB_APP, "\"disable_harq\" is a REL17 feature and is incompatible with REL15 and REL16 UEs!\n");

}
int new_nr_gnb_mac_entity(nr_mac_gnb_t *mac, gnb_mac_config_t *mac_cfg) {

  if (mac == NULL || mac_cfg == NULL) {
    return -1;
  }
  mac->mac_config = mac_cfg;
  mac->tx_frame = mac->tx_slot = mac->rx_frame = mac->rx_slot = 0;
  mac->min_grant_prb = 6;
  NR_bler_options_t *dl_bler_options = &mac->dl_bler;
  NR_bler_options_t *ul_bler_options = &mac->ul_bler;
  mac->mac_config->num_agg_level_candidates[PDCCH_AGG_LEVEL1] = NR_SearchSpace__nrofCandidates__aggregationLevel1_n0;
  mac->mac_config->num_agg_level_candidates[PDCCH_AGG_LEVEL2] = NR_SearchSpace__nrofCandidates__aggregationLevel2_n0;
  mac->mac_config->num_agg_level_candidates[PDCCH_AGG_LEVEL4] = NR_SearchSpace__nrofCandidates__aggregationLevel4_n1;
  mac->mac_config->num_agg_level_candidates[PDCCH_AGG_LEVEL8] = NR_SearchSpace__nrofCandidates__aggregationLevel8_n0;
  mac->mac_config->num_agg_level_candidates[PDCCH_AGG_LEVEL16] = NR_SearchSpace__nrofCandidates__aggregationLevel16_n0;

  if (0) //disable_harq)
    dl_bler_options->harq_round_max = 1;
  else 
    dl_bler_options->harq_round_max = 4; // todo config
  if (0) //disable_harq)
    ul_bler_options->harq_round_max = 1;
  else
    ul_bler_options->harq_round_max = 4;// todo config

  RCconfig_nr_macrlc(mac, mac_cfg);

  mac->common_channels[0].ServingCellConfigCommon = get_scc_config(mac_cfg);
  mac->common_channels[0].mib = get_new_MIB_NR(mac->common_channels[0].ServingCellConfigCommon);

  f1ap_served_cell_info_t info = {};
  info.tac = malloc(sizeof(*info.tac));
  
  mac->sib1_tda = mac_cfg->sib1_tda;
  mac->ssb_bitmap = mac_cfg->ssb_bitmap;
  mac->minRXTXTIME = mac_cfg->minRXTXTIME;
  mac->pusch_failure_thres = 100;
  mac->pucch_failure_thres = 100;
  mac->pusch_target_snrx10 = 300;
  mac->pucch_target_snrx10 = 250;
  
  mac->default_dl_tda_idx = 1; 
  LOG_W(MAC, "Set default TDA idx for PDSCH = %d\n", mac->default_dl_tda_idx);

  mac->fapi = calloc(1, sizeof(NR_IF_Module_t));
  mac->fapi->CC_mask=0;
  mac->fapi->NR_UL_indication = NR_UL_indication;
  // if (NFAPI_MODE == NFAPI_MONOLITHIC)
    // gnb_*x_tick() вместо slot ind
    mac->fapi->NR_slot_indication = NULL; // run_scheduler_monolithic;
  // else if (NFAPI_MODE == NFAPI_MODE_PNF)
  //   mac->fapi->NR_slot_indication = pnf_send_slot_ind;
  // else // NFAPI_MODE_VNF
  //     NULL;

  LOG_D(PHY, "Installing callbacks for FAPI\n");

  AssertFatal(pthread_mutex_init(&mac->fapi->if_mutex,NULL)==0,
              "allocation of fapi->if_mutex fails\n");

  LOG_I(NR_PHY, "Registered with MAC interface module (%p)\n", mac->fapi);
  mac->fapi->NR_Schedule_response = nr_schedule_response;
  mac->fapi->NR_PHY_config_req = nr_phy_config_request;

  nr_mac_config_scc(mac, mac_cfg);
  nr_mac_configure_sib1(mac, &info.plmn, info.nr_cellid, *info.tac);
  nr_mac_fill_du_sibs_with_sib19(mac);
  nr_mac_configure_other_sib(mac, 0, NULL);
  mac->stack_p = NULL;
#if ENABLE_GUI 
  mac->updateGrid = nr_grid_update;
#else
  mac->updateGrid = NULL;
#endif


  LOG_D(MAC, "Allocating shared L1/L2 interface structure for instance\n");

  // mac->prach_energy_counter = 0;

  return 0;
}

static void handle_ssb_meas(NR_SSB_meas_t *ssb_measurements, uint8_t ssb_index, int16_t rsrp_dbm, float_t sinr_dB)
{
  ssb_measurements->ssb_index = ssb_index;
  ssb_measurements->ssb_rsrp_dBm = rsrp_dbm;
  ssb_measurements->ssb_sinr_dB = sinr_dB;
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


bool check_si_validity(NR_UE_RRC_SI_INFO *SI_info, int si_type)
{
  switch (si_type) {
    case NR_SIB_TypeInfo__type_sibType2:
      if (!SI_info->sib2_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType3:
      if (!SI_info->sib3_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType4:
      if (!SI_info->sib4_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType5:
      if (!SI_info->sib5_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType6:
      if (!SI_info->sib6_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType7:
      if (!SI_info->sib7_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType8:
      if (!SI_info->sib8_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType9:
      if (!SI_info->sib9_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType10_v1610:
      if (!SI_info->sib10_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType11_v1610:
      if (!SI_info->sib11_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType12_v1610:
      if (!SI_info->sib12_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType13_v1610:
      if (!SI_info->sib13_validity)
        return false;
      break;
    case NR_SIB_TypeInfo__type_sibType14_v1610:
      if (!SI_info->sib14_validity)
        return false;
      break;
    default :
      AssertFatal(false, "Invalid SIB type %d\n", si_type);
  }
  return true;
}

bool check_si_validity_r17(NR_UE_RRC_SI_INFO_r17 *SI_info, int si_type)
{
  switch (si_type) {
    case NR_SIB_TypeInfo_v1700__sibType_r17__type1_r17_sibType15:
      if (!SI_info->sib15_validity)
        return false;
      break;
    case NR_SIB_TypeInfo_v1700__sibType_r17__type1_r17_sibType16:
      if (!SI_info->sib16_validity)
        return false;
      break;
    case NR_SIB_TypeInfo_v1700__sibType_r17__type1_r17_sibType17:
      if (!SI_info->sib17_validity)
        return false;
      break;
    case NR_SIB_TypeInfo_v1700__sibType_r17__type1_r17_sibType18:
      if (!SI_info->sib18_validity)
        return false;
      break;
    case NR_SIB_TypeInfo_v1700__sibType_r17__type1_r17_sibType19:
      if (!SI_info->sib19_validity)
        return false;
      break;
    case NR_SIB_TypeInfo_v1700__sibType_r17__type1_r17_sibType20:
      if (!SI_info->sib20_validity)
        return false;
      break;
    case NR_SIB_TypeInfo_v1700__sibType_r17__type1_r17_sibType21:
      if (!SI_info->sib21_validity)
        return false;
      break;
    default :
      AssertFatal(false, "Invalid SIB r17 type %d\n", si_type);
  }
  return true;
}

static int check_si_status(NR_UE_RRC_SI_INFO *SI_info)
{
  // schedule reception of SIB1 if RRC doesn't have it
  if (!SI_info->sib1_validity)
    return 1;
  else {
    for (int j = 0; j < MAX_SI_GROUPS; j++) {
      if (!SI_info->default_otherSI_map[j])
        continue;
      // Check if RRC has configured default SI
      // TODO can be used for on demand SI when (if) implemented
      for (int i = 2; i < 22; i++) {
        if (!((SI_info->default_otherSI_map[j] >> (i - 2)) & 0x01))
          continue;
        // if RRC has no valid version of one of the default configured SI
        // Then schedule reception of otherSI
        if (i < 15) {
          if (!check_si_validity(SI_info, i - 2))
            return 2 + j;
        } else {
          if (!check_si_validity_r17(&SI_info->SInfo_r17, i - 15))
            return 2 + j;
        }
      }
    }
  }
  return 0;
}

bool is_cset0_present(frequency_range_t const fr, uint8_t const kssb)
{
  // TS 38.213 4.1 defines if CORESET 0 is present or not based on Kssb
  return (fr == FR1) ? (kssb < 24) : (kssb < 12);
}

void nr_rrc_mac_sched_sib(nr_mac_ue_t *mac, int sched_sib)
{
  if (sched_sib == 1) {
    bool const is_c0 = is_cset0_present(mac->frequency_range, mac->ssb_subcarrier_offset);
    mac->get_sib1 = is_c0;
    AssertFatal(is_c0, "RRC scheduling SIB1 reception but MIB indicates no SIB1 present in current cell\n");
  } else if (sched_sib > 1)
    mac->get_otherSI[sched_sib - 2] = true;

  if (mac->state == UE_NOT_SYNC && mac->get_sib1)
    mac->state = UE_RECEIVING_SIB;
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
  if (print_asn1)
    xer_fprint(stdout, &asn_DEF_NR_BCCH_BCH_Message, (void *)bcch_message);
    
  bool barred = bcch_message->message.choice.mib->cellBarred == NR_MIB__cellBarred_barred;
  int sched_sib = false;
  NR_UE_RRC_SI_INFO *SI_info = &rrc->SInfo;
  int get_sib = 0;
  if (
    !SI_info->sib_pending
      && bcch_message->message.present == NR_BCCH_BCH_MessageType_PR_mib
      && !barred
      && rrc->nrRrcState != RRC_STATE_DETACH_NR) {
    // to schedule MAC to get SI if required
    get_sib = check_si_status(SI_info);
  }

  if (bcch_message->message.present == NR_BCCH_BCH_MessageType_PR_mib) {
      nr_rrc_mac_config_req_mib(rrc->stack_p,
                                bcch_message->message.choice.mib,
                                sched_sib,
                                barred);

    if (get_sib) {
      SI_info->sib_pending = true;
      nr_rrc_mac_sched_sib(rrc->stack_p, get_sib);
    }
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


static bool verify_NTN_access(const NR_UE_RRC_SI_INFO *SI_info, const NR_SIB1_v1700_IEs_t *sib1_v1700)
{
  // SIB1 indicates if NTN access is present in the cell
  bool ntn_access = false;
  if (sib1_v1700 && sib1_v1700->cellBarredNTN_r17
      && *sib1_v1700->cellBarredNTN_r17 == NR_SIB1_v1700_IEs__cellBarredNTN_r17_notBarred)
    ntn_access = true;

  uint32_t sib19_mask = 1 << (NR_SIB_TypeInfo_v1700__sibType_r17__type1_r17_sibType19 + 13);
  int sib19_present = false;
  for (int i = 0; i < MAX_SI_GROUPS; i++) {
    sib19_present = SI_info->default_otherSI_map[i] & sib19_mask;
    if (sib19_present)
      break;
  }
  AssertFatal(!ntn_access || sib19_present, "NTN cell, but SIB19 not configured.\n");
  return ntn_access && sib19_present;
}

static void get_sib19_schedinfo(NR_UE_RRC_SI_INFO *SI_info, NR_SI_SchedulingInfo_v1700_t *si_SchedInfo_v1700)
{
  // Find the SIB19 periodicity configured in the scheduling info
  if (si_SchedInfo_v1700) {
    int count_v17 = si_SchedInfo_v1700->schedulingInfoList2_r17.list.count;
    for (int i = 0; i < count_v17; i++) {
      struct NR_SchedulingInfo2_r17 *schedulingInfo2 = si_SchedInfo_v1700->schedulingInfoList2_r17.list.array[i];
      for (int j = 0; j < schedulingInfo2->sib_MappingInfo_r17.list.count; j++) {
        struct NR_SIB_TypeInfo_v1700 *sib_TypeInfo_v1700 = schedulingInfo2->sib_MappingInfo_r17.list.array[j];
        if (sib_TypeInfo_v1700->sibType_r17.present == NR_SIB_TypeInfo_v1700__sibType_r17_PR_type1_r17) {
          if (sib_TypeInfo_v1700->sibType_r17.choice.type1_r17 == NR_SIB_TypeInfo_v1700__sibType_r17__type1_r17_sibType19) {
            SI_info->sib19_periodicity = 8 << schedulingInfo2->si_Periodicity_r17;
            SI_info->sib19_windowposition = schedulingInfo2->si_WindowPosition_r17;
            return;
          }
        }
      }
    }
  }
}

static void nr_rrc_process_sib1(nr_rrc_ue_t *rrc, NR_UE_RRC_SI_INFO *SI_info, NR_SIB1_t *sib1)
{
  if (print_asn1)
    xer_fprint(stdout, &asn_DEF_NR_SIB1, (const void *)sib1);
  LOG_I(NR_RRC, "SIB1 decoded\n");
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
  rrc->is_NTN_UE = verify_NTN_access(SI_info, sib1_v1700);
  if (rrc->is_NTN_UE)
    get_sib19_schedinfo(SI_info, si_SchedInfo_v1700);


  // configure timers and constant
  // nr_rrc_set_sib1_timers_and_constants(&rrc->timers_and_constants, sib1);
  // RRC storage of SIB1 timers and constants (eg needed in re-establishment)
  // UPDATE_IE(rrc->timers_and_constants.sib1_TimersAndConstants, sib1->ue_TimersAndConstants, NR_UE_TimersAndConstants_t);
  nr_rrc_mac_config_req_sib1(rrc->stack_p, sib1, !rrc->is_NTN_UE /* can start ra? */);

}

static int get_ulsyncvalidityduration_timer_value(NR_NTN_Config_r17_t *ntncfg)
{
  int retval = 0;
  AssertFatal(ntncfg, "NTN-Config IE not present\n");

  if (ntncfg->ntn_UlSyncValidityDuration_r17) {
    const int values[] = {5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 120, 180, 240, 900};
    retval = values[*ntncfg->ntn_UlSyncValidityDuration_r17];
  }

  return retval;
}

static void get_epochtime_from_sib19scheduling(NR_UE_RRC_SI_INFO *SI_info, int *frame, int *subframe)
{
  // TS 38.331 section 5.2.2.3.2
  // SI-window starts at the slot #a, where a = x mod N
  // x = (si-WindowPosition -1) × w, where w is the si-WindowLength;
  // N is the number of slots in a radio frame
  int wl_slots = 5 << SI_info->si_windowlength;
  int x = (SI_info->sib19_windowposition - 1) * wl_slots;
  int slots_per_subframe = 1 << SI_info->scs;
  int N = slots_per_subframe * 10;
  int slot_end_sib19_window = (x % N) + wl_slots;

  *frame += (slot_end_sib19_window / N);
  int slot = slot_end_sib19_window % N;
  *subframe = ceil(slot / slots_per_subframe);

  LOG_I(NR_RRC,
        "Get EPOCHTIME: x:%d, N:%d, slot_endw:%d, frame:%d, subframe:%d , slot:%d\n",
        x,
        N,
        slot_end_sib19_window,
        *frame,
        *subframe,
        slot);
}

static int eval_epoch_time(NR_UE_RRC_SI_INFO *SI_info, NR_NTN_Config_r17_t *ntncfg, int frame, bool is_targetcell)
{
  int epoch_frame = 0, epoch_subframe = 0;
  int diff_frames = 0;
  AssertFatal(frame >= 0, "Frame Incorrect, results in incorrect EPOCH time evaluation\n");
  if (ntncfg->epochTime_r17) {
    epoch_frame = ntncfg->epochTime_r17->sfn_r17;
    epoch_subframe = ntncfg->epochTime_r17->subFrameNR_r17;
  } else {
    // EPOCH time is optional in case of SIB19. This case happens only in case of SIB19 NTN config
    // If no EPOCH time is sent, epochtime points to SIB19 window end slot in the current scheduling window
    epoch_frame = frame;
    epoch_subframe = 0;
    get_epochtime_from_sib19scheduling(SI_info, &epoch_frame, &epoch_subframe);
    // Adding epochTime IE in SIB19, later MAC will use it.
    ntncfg->epochTime_r17 = CALLOC(1, sizeof(NR_EpochTime_r17_t));
    ntncfg->epochTime_r17->sfn_r17 = epoch_frame;
    ntncfg->epochTime_r17->subFrameNR_r17 = epoch_subframe;
  }
  if (is_targetcell) {
    // For Target cell,the SFN nearest to the frame needs to be considered
    // i.e. Epochframe can be in the past or future
    int diff1 = (frame - epoch_frame + 1024) % 1024;
    int diff2 = (epoch_frame - frame + 1024) % 1024;
    diff_frames = (diff1 < diff2) ? -diff1 : diff2;
  } else {
    // For serving cell, the field sfn indicates the current SFN or the next upcoming SFN
    // after the frame where the message indicating the epochTime is received
    // i.e. Epochframe can be present or future SFN
    diff_frames = (epoch_frame - frame + 1024) % 1024;    // According to 38.331 Epochtime is defined for serving cell like this
  }
  LOG_I(NR_RRC, "Epoch frame %d ahead by %d frames\n", epoch_frame, diff_frames);
  return diff_frames;
}

static int get_ntn_timervalues(NR_UE_RRC_SI_INFO *SI_info, NR_NTN_Config_r17_t *ntncfg, int diff_frames, int *val430_ms)
{
  int val430 = get_ulsyncvalidityduration_timer_value(ntncfg);
  int sib19_periodicity_ms = SI_info->sib19_periodicity * 10;
  *val430_ms = val430 * 1000 + diff_frames * 10; // in ms
  if (*val430_ms <= sib19_periodicity_ms)
    LOG_E(NR_RRC, "Too small T430 value. Might result in frequent ULSYNC failure\n");

  // by default SIB19 reception is started from the middle of the ulsyncvalidity duration.(i.e val430 in ms / 2)
  int sib19_timer_ms = val430 * 500 + diff_frames * 10;

  // if this is less than the SIB19 periodicity, use that instead.
  // set the timer to expire 1 frame (10 ms) before periodicity, to not miss the SIB19
  if (sib19_timer_ms <= sib19_periodicity_ms)
    sib19_timer_ms = sib19_periodicity_ms - 10;

  LOG_I(NR_RRC, "val430:%d s, T430:%d ms, sib19_timer:%d ms\n", val430, *val430_ms, sib19_timer_ms);
  return sib19_timer_ms;
}

static void nr_rrc_process_ntnconfig(nr_rrc_ue_t *rrc, NR_UE_RRC_SI_INFO *SI_info, NR_NTN_Config_r17_t *ntncfg, int frame, bool is_targetcell)
{
  SI_info->SInfo_r17.sib19_validity = true;
  // Check if Epochtime is sent or not
  int diff_frames = eval_epoch_time(SI_info, ntncfg, frame, is_targetcell);

  if (ntncfg->ntn_UlSyncValidityDuration_r17) { // ulsyncvalidity duration configured
    int val430_ms = 0, sib19_timer_ms = 0;
    sib19_timer_ms = get_ntn_timervalues(SI_info, ntncfg, diff_frames, &val430_ms);
    // T430 should be started only in connected mode.
    // Inorder to avoid starting T430 when entering connected mode, T430 is started as soon as
    // SIB19 is received, and if UE enters connected mode T430 will be in running.
    // T430 expiry in RRC idle or inactive states does nothing.
    // nr_timer_setup(&rrc->timers_and_constants.T430, val430_ms, 10);
    // nr_timer_start(&rrc->timers_and_constants.T430);
    // SIB19 should be received before T430 expires
    // SIB19 validity timer should expire before T430 expiry such that new SIB19 is read
    if (sib19_timer_ms > 0) {
      nr_timer_setup(&SI_info->SInfo_r17.sib19_timer, sib19_timer_ms, 10);
      nr_timer_start(&SI_info->SInfo_r17.sib19_timer);
    } else
      // This makes sure that SIB19 is read again in the next window
      SI_info->SInfo_r17.sib19_validity = false;
  } else
    nr_timer_start(&SI_info->SInfo_r17.sib19_timer);
}

static void nr_decode_SI(NR_UE_RRC_SI_INFO *SI_info, NR_SystemInformation_t *si, nr_rrc_ue_t *rrc, int hfn, int frame)
{
  // Dump contents
  if (si->criticalExtensions.present == NR_SystemInformation__criticalExtensions_PR_systemInformation
      || si->criticalExtensions.present == NR_SystemInformation__criticalExtensions_PR_criticalExtensionsFuture_r16) {
    LOG_D(NR_RRC,
          "[UE] si->criticalExtensions.choice.NR_SystemInformation_t->sib_TypeAndInfo.list.count %d\n",
          si->criticalExtensions.choice.systemInformation->sib_TypeAndInfo.list.count);
  } else {
    LOG_D(NR_RRC, "[UE] Unknown criticalExtension version (not Rel16)\n");
    return;
  }

  NR_SIB19_r17_t *sib19 = NULL;
  for (int i = 0; i < si->criticalExtensions.choice.systemInformation->sib_TypeAndInfo.list.count; i++) {
    SystemInformation_IEs__sib_TypeAndInfo__Member *typeandinfo;
    typeandinfo = si->criticalExtensions.choice.systemInformation->sib_TypeAndInfo.list.array[i];
    LOG_I(NR_RRC, "Found SIB%d\n", typeandinfo->present + 1);
    switch(typeandinfo->present) {
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib2:
        SI_info->sib2_validity = true;
        nr_timer_start(&SI_info->sib2_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib3:
        SI_info->sib3_validity = true;
        nr_timer_start(&SI_info->sib3_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib4:
        SI_info->sib4_validity = true;
        nr_timer_start(&SI_info->sib4_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib5:
        SI_info->sib5_validity = true;
        nr_timer_start(&SI_info->sib5_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib6:
        SI_info->sib6_validity = true;
        nr_timer_start(&SI_info->sib6_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib7:
        SI_info->sib7_validity = true;
        nr_timer_start(&SI_info->sib7_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib8:
        SI_info->sib8_validity = true;
        nr_timer_start(&SI_info->sib8_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib9:
        SI_info->sib9_validity = true;
        nr_timer_start(&SI_info->sib9_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib10_v1610:
        SI_info->sib10_validity = true;
        nr_timer_start(&SI_info->sib10_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib11_v1610:
        SI_info->sib11_validity = true;
        nr_timer_start(&SI_info->sib11_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib12_v1610:
        SI_info->sib12_validity = true;
        nr_timer_start(&SI_info->sib12_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib13_v1610:
        SI_info->sib13_validity = true;
        nr_timer_start(&SI_info->sib13_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib14_v1610:
        SI_info->sib14_validity = true;
        nr_timer_start(&SI_info->sib14_timer);
        break;
      case NR_SystemInformation_IEs__sib_TypeAndInfo__Member_PR_sib19_v1700:
        sib19 = typeandinfo->choice.sib19_v1700;
        if (print_asn1)
          xer_fprint(stdout, &asn_DEF_NR_SIB19_r17, (const void *)sib19);
        nr_rrc_process_ntnconfig(rrc, SI_info, sib19->ntn_Config_r17, frame, true);
        break;
      default:
        break;
    }
  }

  if (sib19) {
    // nr_mac_rrc_message_t rrc_msg = {0};
    // rrc_msg.payload_type = NR_MAC_RRC_CONFIG_OTHER_SIB;
    // nr_mac_rrc_config_other_sib_t *sib19_msg = &rrc_msg.payload.config_other_sib;
    // asn_copy(&asn_DEF_NR_SIB19_r17, (void **)&sib19_msg->sib19, sib19);
    // sib19_msg->hfn = hfn;
    // sib19_msg->frame = frame;
    // sib19_msg->can_start_ra = rrc->is_NTN_UE;
    // nr_rrc_send_msg_to_mac(rrc, &rrc_msg);
    nr_rrc_mac_config_req_sib19(rrc->stack_p, sib19, rrc->is_NTN_UE, hfn, frame);

  }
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

  if (print_asn1) {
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
        LOG_I(NR_RRC, "[UE %ld] Decoding SI\n", rrc->ue_id);
        NR_SystemInformation_t *si = bcch_message->message.choice.c1->choice.systemInformation;
        nr_decode_SI(SI_info, si, rrc, 0, 0);
        break;
      case NR_BCCH_DL_SCH_MessageType__c1_PR_NOTHING:
      default:
        break;
    }
  }
  SEQUENCE_free(&asn_DEF_NR_BCCH_DL_SCH_Message, bcch_message, ASFM_FREE_EVERYTHING);
}



static void nr_rrc_ue_process_masterCellGroup(nr_rrc_ue_t *rrc,
                                              OCTET_STRING_t *masterCellGroup,
                                              long *fullConfig,
                                              int gNB_index)
{
  AssertFatal(!fullConfig, "fullConfig not supported yet\n");
  NR_CellGroupConfig_t *cellGroupConfig = NULL;
  asn_dec_rval_t dec_rval = uper_decode(NULL,
                                        &asn_DEF_NR_CellGroupConfig, //might be added prefix later
                                        (void **)&cellGroupConfig,
                                        (uint8_t *)masterCellGroup->buf,
                                        masterCellGroup->size, 0, 0);
  if ((dec_rval.code != RC_OK) && (dec_rval.consumed == 0)) {
    LOG_E(NR_RRC, "CellGroupConfig decode error\n");
    return;
  }
  if (print_asn1) {
    xer_fprint(stdout, &asn_DEF_NR_CellGroupConfig, (const void *) cellGroupConfig);
  }

  // nr_rrc_cellgroup_configuration(rrc, cellGroupConfig, gNB_index, false);

  LOG_D(RRC, "Sending CellGroupConfig to MAC\n"); //  the pointer will be managed by mac
  nr_rrc_mac_config_req_cg(rrc->stack_p,
                           0,
                           cellGroupConfig,
                           NULL);
  ASN_STRUCT_FREE(asn_DEF_NR_CellGroupConfig, cellGroupConfig);
}

static void nr_rrc_process_rrcsetup(nr_rrc_ue_t *rrc, const NR_RRCSetup_t *rrcSetup)
{
  // if the RRCSetup is received in response to an RRCReestablishmentRequest
  // or RRCResumeRequest or RRCResumeRequest1
  // if (rrc->ra_trigger == RRC_CONNECTION_REESTABLISHMENT || rrc->ra_trigger == RRC_RESUME_REQUEST)
  //   nr_rrc_rrcsetup_fallback(rrc);

  // perform the cell group configuration procedure in accordance with the received masterCellGroup
  nr_rrc_ue_process_masterCellGroup(rrc, &rrcSetup->criticalExtensions.choice.rrcSetup->masterCellGroup, NULL, 0);
  // perform the radio bearer configuration procedure in accordance with the received radioBearerConfig
  // nr_rrc_ue_process_RadioBearerConfig(rrc, &rrcSetup->criticalExtensions.choice.rrcSetup->radioBearerConfig);

  // TODO (not handled) if stored, discard the cell reselection priority information provided by
  // the cellReselectionPriorities or inherited from another RAT

  // stop timer T300, T301, T319, T320 if running;
  // NR_UE_Timers_Constants_t *timers = &rrc->timers_and_constants;
  // nr_timer_stop(&timers->T300);
  // nr_timer_stop(&timers->T301);
  // nr_timer_stop(&timers->T319);
  // nr_timer_stop(&timers->T320);

  // if T390 (not implemented) and T302 are running
  // stop timer
  // perform the actions as specified in 5.3.14.4
  // nr_timer_stop(&timers->T302);
  // handle_302_expired_stopped(rrc);

  // if the RRCSetup is received in response to an RRCResumeRequest, RRCResumeRequest1 or RRCSetupRequest
  // enter RRC_CONNECTED
  // rrc->nrRrcState = RRC_STATE_CONNECTED_NR;

  // Indicate to NAS that the RRC connection has been established (5.3.1.3 of 3GPP TS 24.501)
  // MessageDef *msg_p = itti_alloc_new_message(TASK_RRC_NRUE, 0, NR_NAS_CONN_ESTABLISH_IND);
  // itti_send_msg_to_task(TASK_NAS_NRUE, rrc->ue_id, msg_p);

  // resetting the RA trigger state after receiving MSG4 with RRCSetup
  // rrc->ra_trigger = RA_NOT_RUNNING;

  // set the content of RRCSetupComplete message
  // TODO procedues described in 5.3.3.4 seems more complex than what we actualy do
  // rrc_ue_generate_RRCSetupComplete(rrc, rrcSetup->rrc_TransactionIdentifier);
}

static int8_t nr_rrc_ue_decode_ccch(nr_rrc_ue_t *rrc, uint8_t *const sdu, const uint8_t sdu_size)
{
  NR_DL_CCCH_Message_t *dl_ccch_msg = NULL;
  asn_dec_rval_t dec_rval;
  int rval=0;
  // VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME(VCD_SIGNAL_DUMPER_FUNCTIONS_UE_DECODE_CCCH, VCD_FUNCTION_IN);
  LOG_D(RRC, "[NR UE%ld] Decoding DL-CCCH message (%d bytes), State %d\n", rrc->ue_id, sdu_size, rrc->nrRrcState);

  dec_rval = uper_decode(NULL, &asn_DEF_NR_DL_CCCH_Message, (void **)&dl_ccch_msg, sdu, sdu_size, 0, 0);

  if (print_asn1)
    xer_fprint(stdout, &asn_DEF_NR_DL_CCCH_Message, (void *)dl_ccch_msg);

  if ((dec_rval.code != RC_OK) && (dec_rval.consumed == 0)) {
    LOG_E(RRC, "[UE %ld] Failed to decode DL-CCCH-Message (%zu bytes)\n", rrc->ue_id, dec_rval.consumed);
    // VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME(VCD_SIGNAL_DUMPER_FUNCTIONS_UE_DECODE_CCCH, VCD_FUNCTION_OUT);
    return -1;
   }

   if (dl_ccch_msg->message.present == NR_DL_CCCH_MessageType_PR_c1) {
     switch (dl_ccch_msg->message.choice.c1->present) {
       case NR_DL_CCCH_MessageType__c1_PR_NOTHING:
         LOG_I(NR_RRC, "[UE%ld] Received PR_NOTHING on DL-CCCH-Message\n", rrc->ue_id);
         rval = 0;
         break;

       case NR_DL_CCCH_MessageType__c1_PR_rrcReject:
         LOG_W(NR_RRC, "[UE%ld] Logical Channel DL-CCCH (SRB0), Received RRCReject \n", rrc->ue_id);
          //  nr_rrc_process_rrcreject(rrc, dl_ccch_msg->message.choice.c1->choice.rrcReject);
          abort();
         rval = 0;
         break;

       case NR_DL_CCCH_MessageType__c1_PR_rrcSetup:
         LOG_I(NR_RRC, "[UE%ld][RAPROC] Logical Channel DL-CCCH (SRB0), Received NR_RRCSetup\n", rrc->ue_id);
         nr_rrc_process_rrcsetup(rrc, dl_ccch_msg->message.choice.c1->choice.rrcSetup);
         rval = 0;
         break;

       default:
         LOG_E(NR_RRC, "[UE%ld] Unknown message\n", rrc->ue_id);
         rval = -1;
         break;
     }
   }

   ASN_STRUCT_FREE(asn_DEF_NR_DL_CCCH_Message, dl_ccch_msg);
  //  VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME(VCD_SIGNAL_DUMPER_FUNCTIONS_UE_DECODE_CCCH, VCD_FUNCTION_OUT);
   return rval;
}

// mac -> rrc
int8_t nr_mac_rrc_data_ind_ue(const void *stack_p,
                              const int channel,
                              const uint8_t *pduP,
                              const sdu_size_t pdu_len)
{

  nr_rrc_ue_t *rrc_ue = stack_p;
  switch (channel) {
    case NR_BCCH_BCH:
        nr_rrc_ue_decode_NR_BCCH_BCH_Message(rrc_ue, ((nr_mac_ue_t*)rrc_ue->stack_p)->physCellId, pduP, pdu_len);
      break;
    case NR_BCCH_DL_SCH:
        nr_rrc_ue_decode_NR_BCCH_DL_SCH_Message(rrc_ue, pduP, pdu_len);
      break;

    case NR_CCCH_DL:
      nr_rrc_ue_decode_ccch(rrc_ue, pduP, pdu_len);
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
  nr_mac_rrc_data_ind_ue(mac->rrc_ue, NR_BCCH_BCH, (uint8_t *)pduP, 3);
  return 0;
}


//  L2 Abstraction Layer
int handle_ccch_dl(nr_mac_ue_t *mac,
                   const uint8_t *pduP,
                   const sdu_size_t pdu_len)
{

  //  fixed 3 bytes MIB PDU
  nr_mac_rrc_data_ind_ue(mac->rrc_ue, NR_CCCH_DL, (uint8_t *)pduP, pdu_len);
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
    nr_mac_rrc_data_ind_ue(mac->rrc_ue, NR_BCCH_DL_SCH, pduP, pdu_len);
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

void mac_ue_rx_tick(nr_mac_ue_t *mac, NR_Sched_Rsp_t *sched_resp) {

  // LOG_D(MAC_UE, "mac rx tick\n");
  nfapi_nr_dl_tti_request_t *dl_req = &sched_resp->DL_req;

  // slot ind
  mac->frame = dl_req->SFN;
  mac->slot = dl_req->Slot;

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
        
        uint8_t *payload = &sched_resp->TX_req.pdu_list[0].TLVs[0].value.direct[0];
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


void mac_ue_tx_tick(nr_mac_ue_t *mac, ul_model_request_t *ul_model_req) {

  // LOG_D(MAC_UE, "mac tx tick\n");
  ul_model_req->header = NRMODEL_MAGIC; // magic
  ul_model_req->nPDUs = 0; // вместо memset пока что так
  ul_model_req->SFN = mac->frame; // rx == tx пока что (не на перед планируем)
  ul_model_req->Slot = mac->slot;

  if (mac->ra.RA_active) {
    LOG_D(MAC_UE, "[UE %d] RA is active\n", mac->id);

    bool is_prach_in_slot = nr_ue_prach_scheduler(mac, ul_model_req->SFN, ul_model_req->Slot);
    if (is_prach_in_slot) {
      fapi_nr_ul_config_request_t *ul_config_req = &mac->ul_config_request[ul_model_req->Slot];

      ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUType = NR_MODEL_MAC_PRACH_PDU;
      ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUSize = sizeof(nfapi_nr_prach_indication_pdu_t);
      nfapi_nr_prach_indication_pdu_t *prach_pdu = &ul_model_req->ul_req_body[ul_model_req->nPDUs].prach_pdu;
      ++ul_model_req->nPDUs;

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
          
          ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUType = NR_MODEL_MAC_UCI_IND_PDU;
          ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUSize = sizeof(nfapi_nr_uci_indication_t);
          nfapi_nr_uci_indication_t *uci_ind = &ul_model_req->ul_req_body[ul_model_req->nPDUs].uci_ind;
          ++ul_model_req->nPDUs;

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
          
          ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUType = NR_MODEL_MAC_RX_IND_PDU;
          ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUSize = sizeof(nfapi_nr_rx_data_pdu_t);
          nfapi_nr_rx_data_pdu_t *rx = &ul_model_req->ul_req_body[ul_model_req->nPDUs].rx_ind;
          ++ul_model_req->nPDUs;
  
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

#if 0
void mac_gnb_rx_tick(nr_mac_gnb_t *gNB, ul_model_request_t *ul_req) {
  // LOG_I(MAC_gNB, "mac rx tick\n");

  if (ul_req->header != NRMODEL_MAGIC) {
    LOG_W(MAC_gNB, "Something went wrong with ul request to gNB\n");
    return;
  }
  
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
#endif


void print_gnb_counters_table(nr_mac_gnb_t *gNB) {
    LOG_I(NR_MAC, "[gNB counters][frame %d slot %d]\n"
      "+--------------------------------+-----------------+\n"
      "| Counter Name                   | Value           |\n"
      "+--------------------------------+-----------------+\n"
      "| SSB Scheduled                  | %15llu |\n"
      "| PDCCH SIB1 Scheduled           | %15llu |\n"
      "| PDSCH SIB1 Scheduled           | %15llu |\n"
      "| PDCCH Other SIBs Scheduled     | %15llu |\n"
      "| PDSCH Other SIBs Scheduled     | %15llu |\n"
      "| PDCCH Others Scheduled         | %15llu |\n"
      "| PDSCH Others Scheduled         | %15llu |\n"
      "| PRACH Scheduled                | %15llu |\n"
      "| PRACH Received                 | %15llu |\n"
      "| PUSCH Scheduled                | %15llu |\n"
      "| PUSCH ACK Received             | %15llu |\n"
      "| PUSCH NACK Received            | %15llu |\n"
      "| PUCCH Received                 | %15llu |\n"
      "| HARQ Success                   | %15llu |\n"
      "| HARQ Failed                    | %15llu |\n"
      "| UEs Connected                  | %15llu |\n"
      "+--------------------------------+-----------------+\n",
      gNB->tx_frame, gNB->tx_slot,
      (unsigned long long)gNB->counters.nof_ssb_scheduled,
      (unsigned long long)gNB->counters.nof_pdcch_sib1_scheduled,
      (unsigned long long)gNB->counters.nof_pdsch_sib1_scheduled,
      (unsigned long long)gNB->counters.nof_pdcch_sib_oth_scheduled,
      (unsigned long long)gNB->counters.nof_pdsch_sib_oth_scheduled,
      (unsigned long long)gNB->counters.nof_pdcch_oth_scheduled,
      (unsigned long long)gNB->counters.nof_pdsch_oth_scheduled,
      (unsigned long long)gNB->counters.nof_prach_scheduled,
      (unsigned long long)gNB->counters.nof_prach_received,
      (unsigned long long)gNB->counters.nof_pusch_scheduled,
      (unsigned long long)gNB->counters.nof_pusch_ack_received,
      (unsigned long long)gNB->counters.nof_pusch_nack_received,
      (unsigned long long)gNB->counters.nof_pucch_received,
      (unsigned long long)gNB->counters.nof_harq_success,
      (unsigned long long)gNB->counters.nof_harq_failed,
      (unsigned long long)gNB->counters.nof_ues_connected
  );

  //       UE->mac_stats.ul.total_bytes

}

void mac_gnb_tx_tick(nr_mac_gnb_t *gNB, NR_Sched_Rsp_t *sched_info) {

  // LOG_I(MAC_gNB, "mac tx tick\n");
  sched_info->frame = gNB->tx_frame;
  sched_info->slot = gNB->tx_slot;
  // sched_info->DL_req.dl_tti_request_body.nPDUs = 0;
  // sched_info->TX_req.Number_of_PDUs = 0;

  // clear_sched info
  gNB_dl_scheduler(gNB, gNB->tx_frame, gNB->tx_slot, sched_info);
  gNB_ul_scheduler(gNB, gNB->rx_frame, gNB->rx_slot, sched_info);

  int pdu = 0;
  if (sched_info->TX_req.Number_of_PDUs > 0 && sched_info->TX_req.pdu_list[0].num_TLV > 0) {
    for (int i = 0; i < sched_info->DL_req.dl_tti_request_body.nPDUs; i++) {
      if (sched_info->DL_req.dl_tti_request_body.dl_tti_pdu_list[i].PDUType == NFAPI_NR_DL_TTI_PDCCH_PDU_TYPE) {
        nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu = &sched_info->DL_req.dl_tti_request_body.dl_tti_pdu_list[i].pdcch_pdu.pdcch_pdu_rel15;
        LOG_I(MAC_UE, "[%d.%d] Send PDCCH: rnti 0x%x, symb %d:%d, CCE/%d L/%d, len %d, payload 0x%lx\n", 
                        sched_info->DL_req.SFN, sched_info->DL_req.Slot, 
                        pdcch_pdu->dci_pdu->RNTI,
                        pdcch_pdu->StartSymbolIndex, pdcch_pdu->DurationSymbols - 1,
                        pdcch_pdu->dci_pdu->CceIndex, pdcch_pdu->dci_pdu->AggregationLevel,
                        pdcch_pdu->dci_pdu->PayloadSizeBits,
                        *(unsigned long long *)pdcch_pdu->dci_pdu->Payload);
      } else if (sched_info->DL_req.dl_tti_request_body.dl_tti_pdu_list[i].PDUType == NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE) {
        nfapi_nr_dl_tti_pdsch_pdu_rel15_t *pdsch_pdu = &sched_info->DL_req.dl_tti_request_body.dl_tti_pdu_list[i].pdsch_pdu.pdsch_pdu_rel15;
        LOG_I(MAC_UE, "[%d.%d] Send PDSCH: rnti 0x%x, rbs %d:%d, symb %d:%d mcs %d, TBS %d bytes\n", 
                        sched_info->DL_req.SFN, sched_info->DL_req.Slot, 
                        pdsch_pdu->rnti,
                        pdsch_pdu->rbStart, pdsch_pdu->rbSize,
                        pdsch_pdu->StartSymbolIndex, pdsch_pdu->NrOfSymbols - 1,
                        pdsch_pdu->mcsIndex[0], pdsch_pdu->TBSize[0] + pdsch_pdu->TBSize[1]);
#if 0
        printf("gnb tx tick, len %d\n", sched_info->TX_req.pdu_list[pdu].TLVs[0].length);
        for (int i = 0; i < sched_info->TX_req.pdu_list[pdu].TLVs[0].length; i++) {
          printf("0x%02x, ", ((uint8_t *)sched_info->TX_req.pdu_list[pdu].TLVs[0].value.direct)[i]);
        }
        printf("\n");
#endif
        pdu++;

      }
    }
  }

  if ((gNB->tx_frame % 10) == 0 && gNB->tx_slot == 0) {
    print_gnb_counters_table(gNB);
  }

  // sched resp via fapi to l1 phy
#ifdef DUMP_FAPI
  dump_dl(sched_info);
#endif
  if (gNB->fapi && gNB->fapi->NR_Schedule_response) {
    gNB->fapi->NR_Schedule_response(gNB->phy_p, sched_info);

    LOG_D(NR_PHY,
          "NR_Schedule_response: SFN SLOT:%d %d dl_pdus:%d\n",
          sched_info->frame,
          sched_info->slot,
          sched_info->DL_req.dl_tti_request_body.nPDUs);
  }

  // slot ind rx
  gNB->rx_slot = (gNB->rx_slot + 1) % gNB->frame_structure.numb_slots_frame;
  if (gNB->rx_slot == 0) {
      gNB->rx_frame = (gNB->rx_frame + 1) % 1024;
  } else {
      gNB->rx_frame = gNB->rx_frame;
  }
}