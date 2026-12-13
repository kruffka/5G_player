#include "nr_mac_api.h"
#include "log.h"
#include <math.h>
#include "stack/mac_nr/NR_MAC_UE/mac_proto.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_mac_gNB.h"
#include "src/gnb/gnb_api.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_radio_config.h"
#include "stack/mac_nr/NR_MAC_gNB/mac_proto.h"
#if ENABLE_GUI
#include "resource_grid_if.h"
#endif
#include "SCHED_NR/fapi_nr_l1.h"    
#include "NR_DL-CCCH-Message.h"
#include "ue/ue_api.h"
#include "stack/rrc_nr/rrc.h"
#include "stack/phy_nr/SCHED_NR_UE/defs.h"

nr_mac_ue_t *new_nr_ue_mac_entity(ue_mac_config_t *mac_cfg) {

  nr_mac_ue_t *mac = calloc(1, sizeof(nr_mac_ue_t));
  if (mac == NULL) {
    LOG_E(MAC, "Error calloc mac ue\n");
    return NULL;
  }

    mac->N_RB_DL = mac_cfg->N_RB_DL;
  mac->numerology = mac_cfg->numerology;
  mac->cc_index = mac_cfg->cc_index;

  mac->get_sib1 = true;

  // Предположим что ssb посередине полосы.. assume ssb in middle
  mac->ssb_start_subcarrier = 168;
  LOG_W(MAC, "Hardcoded ssb start subcarrier %d\n", mac->ssb_start_subcarrier);

  int ret = pthread_mutex_init(&mac->dl_if, NULL);
  AssertFatal(ret == 0, "Mutex init failed\n");
  ret = pthread_mutex_init(&mac->ul_if, NULL);
  AssertFatal(ret == 0, "Mutex init failed\n");


  mac->id = mac_cfg->id;
  /* UE RLF watchdog: таймаут «нет успешного DL» из конфига (слоты). 0 = дефолт
   * NR_UE_RLF_WATCHDOG_SLOTS (сохраняет прежнее поведение). */
  mac->rlf_watchdog_timeout_slots =
      mac_cfg->rlf_watchdog_slots > 0 ? mac_cfg->rlf_watchdog_slots
                                      : NR_UE_RLF_WATCHDOG_SLOTS;
  /* Non-standard: HARQ process count override from the JSON config
   * (num_dlharq/num_ulharq), must match the gNB. 0 = use RRC IEs.
   * Applied before any CellGroup is decoded, so the first DCI
   * (format 1_0/0_0 in RA) and later 1_1/0_1 use a consistent count. */
  nr_ue_init_mac(mac);
  ue_init_config_request(mac, get_slots_per_frame_from_scs(mac->numerology));
  // nr_ue_mac_default_configs(mac);
  mac->if_module = nr_ue_if_module_init(mac->id);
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
/* Преобразование «слоты окна RAR → enum ra-ResponseWindow-v1700 (Rel-17)».
 * Единая точка для стенда: используется и при сборке RRC-конфига
 * (alloc_and_set_scc ниже), и при FAPI-PRACH-конфиге (NR_MAC_gNB/config.c),
 * где окно задаётся по умолчанию (sl640). rw_slots <= 0 недопустимо —
 * вызывающий обязан проверить; недопустимое значение → AssertFatal. */
long nr_rach_v1700_enum_from_slots(int rw_slots)
{
  switch (rw_slots) {
    case 240:  return NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl240;
    case 320:  return NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl320;
    case 640:  return NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl640;
    case 960:  return NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl960;
    case 1280: return NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl1280;
    case 1920: return NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl1920;
    case 2560: return NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl2560;
    default:
      AssertFatal(false,
                  "ra_ResponseWindow_v1700_slots=%d: allowed {240, 320, 640, 960, "
                  "1280, 1920, 2560} (ra-ResponseWindow-v1700 values)\n",
                  rw_slots);
  }
  return NR_RACH_ConfigGeneric__ext2__ra_ResponseWindow_v1700_sl640;
}

void alloc_and_set_scc(NR_ServingCellConfigCommon_t *scc,
                       NRconfig_servingCellConfigCommon_t *config,
                       gnb_mac_config_t *mac_cfg)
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
  int bwp_size = NRRIV2BW(scc->downlinkConfigCommon->initialDownlinkBWP->genericParameters.locationAndBandwidth, MAX_BWP_SIZE);
  int bwp_start = NRRIV2PRBOFFSET(scc->downlinkConfigCommon->initialDownlinkBWP->genericParameters.locationAndBandwidth, MAX_BWP_SIZE);
  // frequency domain resources depending on BWP size
  int additional_offset = (bwp_start + 5) / 6 * 6 - bwp_start;
  int cset_shift = 0;
  int cset_offset = 0;
  if (cset_offset > additional_offset) {
    cset_shift = cset_offset / 6 + (cset_offset % 6 > 0);
    additional_offset += cset_shift * 6;
  }
  int eff_bwp_size = bwp_size - additional_offset;
  pdcchCCSetup->commonControlResourceSet->duration = (eff_bwp_size < 48) ? 2 : 1;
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
  *frequencyInfoUL->p_Max = 20;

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
  /* Расширенное окно RAR (Rel-17 `ra-ResponseWindow-v1700`): ключ scc `ra_ResponseWindow_v1700_slots` (слоты) заполняет поле
   * ext2, которое UE-сторона уже обрабатывает (nr_get_RA_window_4Step_v17).
   * Нужно для MEO/GEO: при 8000 км RTT ≈ 53 мс (≈427 слотов при μ=3), а
   * штатное окно sl80 + K_offset короче — RAR «не успевает». */
  if (config->ra_ResponseWindow_v1700_slots > 0) {
    rachCCSetup->rach_ConfigGeneric.ext2 =
        calloc_or_fail(1, sizeof(*rachCCSetup->rach_ConfigGeneric.ext2));
    rachCCSetup->rach_ConfigGeneric.ext2->ra_ResponseWindow_v1700 =
        calloc_or_fail(1, sizeof(long));
    *rachCCSetup->rach_ConfigGeneric.ext2->ra_ResponseWindow_v1700 =
        nr_rach_v1700_enum_from_slots(config->ra_ResponseWindow_v1700_slots);
  }

  rachCCSetup->rach_ConfigGeneric.prach_ConfigurationIndex = config->prach_ConfigurationIndex;
  rachCCSetup->rach_ConfigGeneric.msg1_FDM = config->prach_msg1_FDM;
  rachCCSetup->rach_ConfigGeneric.msg1_FrequencyStart = config->prach_msg1_FrequencyStart;
  rachCCSetup->rach_ConfigGeneric.powerRampingStep = config->powerRampingStep;
  rachCCSetup->rach_ConfigGeneric.preambleTransMax = config->preambleTransMax;
  /* ra-ContentionResolutionTimer (sf8…sf64, TS 38.331 RACH-ConfigCommon):
   * раньше поле не заполнялось из конфига и оставалось нулём (sf8 = 8 мс) на
   * ОБЕИХ сторонах, поскольку UE читает это же поле из RRC. Для LEO 8 мс
   * хватало, для MEO/GEO — нет: окно разрешения конкуренции должно покрывать
   * путь Msg3 → Msg4 целиком (см. nr_Msg3_transmitted и
   * start_ra_contention_resolution_timer). Значение задаётся ключом scc
   * `ra_ContentionResolutionTimer` (0 = sf8 … 7 = sf64). */
  rachCCSetup->ra_ContentionResolutionTimer = config->ra_ContentionResolutionTimer;
  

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

    // Эфемериды и TA берутся из конфига (configs/*.json -> mac_config.ntn_ephemeris)
    nr_ntn_ephemeris_config_t *eph = &mac_cfg->ntn_ephemeris;

    // ntn_UlSyncValidityDuration_r17
    ntn->ntn_UlSyncValidityDuration_r17 = calloc_or_fail(1, sizeof(long));
    *ntn->ntn_UlSyncValidityDuration_r17 = eph->ntn_UlSyncValidityDuration_r17;
    
    // cellSpecificKoffset_r17
    ntn->cellSpecificKoffset_r17 = calloc_or_fail(1, sizeof(*ntn->cellSpecificKoffset_r17));
    *ntn->cellSpecificKoffset_r17 = mac_cfg->cellSpecificKoffset_r17;
    
    // kmac_r17
    ntn->kmac_r17 = calloc_or_fail(1, sizeof(*ntn->kmac_r17));
    *ntn->kmac_r17 = eph->kmac_r17;
    
    // Эфемериды
    ntn->ephemerisInfo_r17 = calloc_or_fail(1, sizeof(*ntn->ephemerisInfo_r17));
    ntn->ephemerisInfo_r17->present = NR_EphemerisInfo_r17_PR_positionVelocity_r17;
    ntn->ephemerisInfo_r17->choice.positionVelocity_r17 =
        calloc_or_fail(1, sizeof(*ntn->ephemerisInfo_r17->choice.positionVelocity_r17));
    
    NR_PositionVelocity_r17_t *posVel = ntn->ephemerisInfo_r17->choice.positionVelocity_r17;
    posVel->positionX_r17 = eph->positionX_r17;
    posVel->positionY_r17 = eph->positionY_r17;
    posVel->positionZ_r17 = eph->positionZ_r17;
    posVel->velocityVX_r17 = eph->velocityVX_r17;
    posVel->velocityVY_r17 = eph->velocityVY_r17;
    posVel->velocityVZ_r17 = eph->velocityVZ_r17;
    
    // TA информация
    ntn->ta_Info_r17 = calloc_or_fail(1, sizeof(*ntn->ta_Info_r17));
    ntn->ta_Info_r17->ta_Common_r17 = eph->ta_Common_r17;
    ntn->ta_Info_r17->ta_CommonDrift_r17 = 
        calloc_or_fail(1, sizeof(*ntn->ta_Info_r17->ta_CommonDrift_r17));
    *ntn->ta_Info_r17->ta_CommonDrift_r17 = eph->ta_CommonDrift_r17;
    ntn->ta_Info_r17->ta_CommonDriftVariant_r17 = 
        calloc_or_fail(1, sizeof(*ntn->ta_Info_r17->ta_CommonDriftVariant_r17));
    *ntn->ta_Info_r17->ta_CommonDriftVariant_r17 = eph->ta_CommonDriftVariant_r17;
    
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
  // AssertFatal(prach_info.start_symbol + prach_info.N_t_slot * prach_info.N_dur < 14,
  //             "PRACH with configuration index %ld goes to the last symbol of the slot, for optimal performance pick another index. "
  //             "See Tables 6.3.3.2-2 to 6.3.3.2-4 in 38.211\n",
  //             config_index);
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


static NR_ServingCellConfigCommon_t *get_scc_config(gnb_mac_config_t *mac_cfg, NRconfig_servingCellConfigCommon_t *cc_cfg)
{
  NR_ServingCellConfigCommon_t *scc = calloc_or_fail(1, sizeof(*scc));
  alloc_and_set_scc(scc, cc_cfg, mac_cfg);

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

  NR_SearchSpace_t *ss1 = rrc_searchspace_config(true, 1, 0, css_num_agg_level_candidates, NULL);
  asn1cSeqAdd(&pcc->commonSearchSpaceList->list, ss1);
  NR_SearchSpace_t *ss2 = rrc_searchspace_config(true, 2, 0, css_num_agg_level_candidates, NULL);
  asn1cSeqAdd(&pcc->commonSearchSpaceList->list, ss2);
  NR_SearchSpace_t *ss3 = rrc_searchspace_config(true, 3, 0, css_num_agg_level_candidates, NULL);
  asn1cSeqAdd(&pcc->commonSearchSpaceList->list, ss3);

  asn1cCallocOne(pcc->searchSpaceSIB1,  0);
  asn1cCallocOne(pcc->searchSpaceOtherSystemInformation, 1);
  asn1cCallocOne(pcc->ra_SearchSpace, 2);
  asn1cCallocOne(pcc->pagingSearchSpace, 3);

  return scc;
}

/* Создать SIB19 в du_SIBs ОДНОГО CC (эфемериды/TA из конфига gNB). */
static void nr_mac_fill_du_sibs_with_sib19_cc(nr_mac_gnb_t *nrmac, int CC_id)
{
    NR_COMMON_channels_t *cc = &nrmac->common_channels[CC_id];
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

    // Эфемериды берутся из конфига (configs/*.json -> mac_config.ntn_ephemeris)
    nr_ntn_ephemeris_config_t *eph = &nrmac->mac_config->ntn_ephemeris;

    NR_PositionVelocity_r17_t *posVel = ntn->ephemerisInfo_r17->choice.positionVelocity_r17;
    posVel->positionX_r17 = eph->positionX_r17;
    posVel->positionY_r17 = eph->positionY_r17;
    posVel->positionZ_r17 = eph->positionZ_r17;
    posVel->velocityVX_r17 = eph->velocityVX_r17;
    posVel->velocityVY_r17 = eph->velocityVY_r17;
    posVel->velocityVZ_r17 = eph->velocityVZ_r17;
    
    // TA информация
    ntn->ta_Info_r17 = calloc(1, sizeof(*ntn->ta_Info_r17));
    AssertFatal(ntn->ta_Info_r17 != NULL, "Cannot allocate ta_Info\n");
    ntn->ta_Info_r17->ta_Common_r17 = eph->ta_Common_r17;
    ntn->ta_Info_r17->ta_CommonDrift_r17 = eph->ta_CommonDrift_r17;
    ntn->ta_Info_r17->ta_CommonDriftVariant_r17 = eph->ta_CommonDriftVariant_r17;
    
    // Поляризация
    ntn->ntn_PolarizationDL_r17 = calloc(1, sizeof(*ntn->ntn_PolarizationDL_r17));
    *ntn->ntn_PolarizationDL_r17 = NR_NTN_Config_r17__ntn_PolarizationDL_r17_rhcp;
    
    ntn->ntn_PolarizationUL_r17 = calloc(1, sizeof(*ntn->ntn_PolarizationUL_r17));
    *ntn->ntn_PolarizationUL_r17 = NR_NTN_Config_r17__ntn_PolarizationUL_r17_rhcp;
    
    if (ntn->kmac_r17 == NULL) {
        ntn->kmac_r17 = calloc(1, sizeof(*ntn->kmac_r17));
        AssertFatal(ntn->kmac_r17 != NULL, "Cannot allocate kmac_r17\n");
    }
    *ntn->kmac_r17 = eph->kmac_r17;
    
    if (ntn->cellSpecificKoffset_r17 == NULL) {
        ntn->cellSpecificKoffset_r17 = calloc(1, sizeof(*ntn->cellSpecificKoffset_r17));
        AssertFatal(ntn->cellSpecificKoffset_r17 != NULL, "Cannot allocate cellSpecificKoffset_r17\n");
    }
    *ntn->cellSpecificKoffset_r17 = nrmac->mac_config->cellSpecificKoffset_r17;
    // T-Service
    sib19->t_Service_r17 = 0;
    
    // Добавляем в массив du_SIBs
    nr_SIBs_t sib_entry = {0};
    sib_entry.SIB_type = 19;
    
    seq_arr_push_back(du_SIBs, &sib_entry, sizeof(nr_SIBs_t));
    
    LOG_I(NR_MAC, "SIB19 added to du_SIBs. Total DU SIBs: %d\n", du_SIBs->size);
}

/* SIB19 нужен в КАЖДОЙ соте: UE на CC>0 читает SIB19 своего CC. */
void nr_mac_fill_du_sibs_with_sib19(nr_mac_gnb_t *nrmac)
{
    for (int cc_id = 0; cc_id < nrmac->num_cc; cc_id++)
        nr_mac_fill_du_sibs_with_sib19_cc(nrmac, cc_id);
}

static void RCconfig_nr_macrlc(nr_mac_gnb_t *gNB, gnb_mac_config_t *mac_cfg)
{
  gNB->pre_processor_dl = nr_init_dlsch_preprocessor(0);
  gNB->pre_processor_ul = nr_init_ulsch_preprocessor(0);
  gNB->dl_tx_pdu_slots = NFAPI_NR_MAX_TX_REQUEST_PDUS;
  gNB->radio_config.minRXTXTIME = mac_cfg->minRXTXTIME;
  /* ul_harq_disabled() в gNB_scheduler_ulsch.c читает именно radio_config:
   * без копирования флага gNB считает HARQ включённым, хотя UE/конфиг его
   * выключили. Тогда каждый UL-фидбек идёт мимо feedback_ul_harq и thousands
   * "Unexpected ULSCH HARQ PID" приводят к потере данных. */
  gNB->radio_config.disable_harq = mac_cfg->disable_harq;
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
  mac->tx_slot_abs = 0;
  /* NTN: cellSpecificKoffset_r17 в МИЛЛИСЕКУНДАХ (TS 38.331, ntn-Config) ->
   * задержка канала в СЛОТАХ (`ntn_koffset`), одним и тем же значением
   * пользуются: таймеры процедуры доступа (start_ra_contention_resolution_timer),
   * окно RAR при отсутствии RO-полей, компенсация задержки UCI в
   * find_harq() (gNB_scheduler_uci.c) и выдача one_way_slots в UL-индикации.
   * Раньше это поле НИГДЕ не заполнялось и молча оставалось нулём: все
   * перечисленные места работали без K_offset, из-за чего при большой задержке
   * таймер разрешения конкуренции (=sf64 + 2*K2) истекал раньше прихода ACK
   * Msg4, UE снимался из access_ue_list, а сам ACK затем отбрасывался как
   * «неизвестный RNTI» — MEO (RTT ≈ 53 мс) и GEO (RTT ≈ 238 мс) не могли
   * подключиться вовсе. Значение совпадает с тем, что уходит в RRC через
   * get_NTN_Koffset() (cellSpecificKoffset_r17 << нумерология SSB). */
  mac->cellSpecificKoffset_slots =
      (int)mac_cfg->cellSpecificKoffset_r17 << mac_cfg->scc.ssbSubcarrierSpacing;
  mac->min_grant_prb = 6;
  /* Проактивный минимальный UL-грант: размер задаётся конфигом
   * (ul_min_grant_prb), но применяется только при включённом режиме
   * (ul_min_grant_mode > 0) — иначе сохраняется штатное значение 6 PRB.
   * См. gnb_mac_config_t и pf_ul() в gNB_scheduler_ulsch.c. */
  if (mac->mac_config->ul_min_grant_mode > 0 && mac->mac_config->ul_min_grant_prb > 0)
    mac->min_grant_prb = (uint16_t)mac->mac_config->ul_min_grant_prb;
  NR_bler_options_t *dl_bler_options = &mac->dl_bler;
  NR_bler_options_t *ul_bler_options = &mac->ul_bler;

  /* Количество раундов HARQ (попыток внутри одного процесса). Источник:
   * конфиг (dl_harq_rounds/ul_harq_rounds, дефолт 4). При disable_harq
   * (NTN: обратная связь HARQ на MAC выключена) ретрансмиссий нет ->
   * ровно 1 раунд. NB: harq_round_max ограничен 8 (массив rounds[8]). */
  dl_bler_options->harq_round_max = mac_cfg->disable_harq ? 1 : (uint8_t)mac_cfg->dl_harq_rounds;
  ul_bler_options->harq_round_max = mac_cfg->disable_harq ? 1 : (uint8_t)mac_cfg->ul_harq_rounds;
  /* Адаптивная MCS по BLER управляется отдельным флагом (конфиг),
   * не связана с harq_round_max / disable_harq. */
  dl_bler_options->adaptive_mcs = mac_cfg->adaptive_mcs_dl;
  ul_bler_options->adaptive_mcs = mac_cfg->adaptive_mcs_ul;

  /* Целевая полоса BLER первой попытки для адаптивной MCS.
   * disable_harq: ретраксов HARQ нет, поэтому первая-попытка BLER 15..35%
   * (legacy дефолт ниже) перекладывает все потери TB на RLC AM, и на трафике
   * RLC не успевает — head-of-line SDU набирает max_retx_threshold за ~секунду,
   * что выглядит как «ложный RLF» даже при хорошем SINR. Поэтому без HARQ
   * дефолт [0.02, 0.08]; с HARQ — legacy [0.15, 0.35]. Конфиг может перекрыть
   * каждое значение ключами dl_bler_lower/dl_bler_upper/ul_bler_lower/
   * ul_bler_upper в mac_config gNB. */
  const float dl_def_lower = mac_cfg->disable_harq ? 0.02f : 0.15f;
  const float dl_def_upper = mac_cfg->disable_harq ? 0.08f : 0.35f;
  const float ul_def_lower = mac_cfg->disable_harq ? 0.02f : 0.15f;
  const float ul_def_upper = mac_cfg->disable_harq ? 0.08f : 0.35f;

  /* Валидное значение конфига: строго в (0, 1]. 0 и значения за пределами
   * (включая «не инициализированные» zero-filled gnb_mac_config_t, созданные
   * без parse_gnb_mac_config — например dlsim.c) считаем «не задано»: цель
   * BLER = 0 недостижима (потери конкретного TB никогда не бывают 0), и она
   * вынуждала бы MCS-адаптацию бесконечно опускаться вниз. */
  dl_bler_options->lower = (mac_cfg->dl_bler_lower > 0.0f && mac_cfg->dl_bler_lower <= 1.0f)
                               ? mac_cfg->dl_bler_lower : dl_def_lower;
  dl_bler_options->upper = (mac_cfg->dl_bler_upper > 0.0f && mac_cfg->dl_bler_upper <= 1.0f)
                               ? mac_cfg->dl_bler_upper : dl_def_upper;
  if (dl_bler_options->upper < dl_bler_options->lower) {
    dl_bler_options->lower = dl_def_lower;
    dl_bler_options->upper = dl_def_upper;
  }
  dl_bler_options->min_mcs = 0;
  dl_bler_options->max_mcs = 28;
  ul_bler_options->lower = (mac_cfg->ul_bler_lower > 0.0f && mac_cfg->ul_bler_lower <= 1.0f)
                               ? mac_cfg->ul_bler_lower : ul_def_lower;
  ul_bler_options->upper = (mac_cfg->ul_bler_upper > 0.0f && mac_cfg->ul_bler_upper <= 1.0f)
                               ? mac_cfg->ul_bler_upper : ul_def_upper;
  if (ul_bler_options->upper < ul_bler_options->lower) {
    ul_bler_options->lower = ul_def_lower;
    ul_bler_options->upper = ul_def_upper;
  }
  ul_bler_options->min_mcs = 0;
  ul_bler_options->max_mcs = 28;
  LOG_I(GNB_APP,
        "MCS adaptation BLER target: DL [%.3f, %.3f], UL [%.3f, %.3f] "
        "(disable_harq=%d)\n",
        dl_bler_options->lower, dl_bler_options->upper,
        ul_bler_options->lower, ul_bler_options->upper,
        mac_cfg->disable_harq ? 1 : 0);

  /* Период «поллинга» UL для UE без данных: gNB выдаёт малый UL-грант не реже,
   * чем раз в ulsch_max_frame_inactivity кадров, чтобы UE мог прислать BSR.
   * В реальном NTN такой поллинг дорог (ресурс на каждом UE), поэтому период
   * задаётся конфигом (mac_config: ulsch_max_frame_inactivity). Значение 1
   * (штатное) означает «поллинг каждый кадр» — тогда цена рукопожатия
   * SR/BSR -> грант замаскирована и не видна в метрике задержки доступа UL. */
  mac->ulsch_max_frame_inactivity =
      (mac->mac_config->ulsch_max_frame_inactivity > 0)
          ? (uint32_t)mac->mac_config->ulsch_max_frame_inactivity : 1;
  RCconfig_nr_macrlc(mac, mac_cfg);

  mac->tag = calloc(1,sizeof(NR_TAG_t));
  mac->tag->tag_Id = 0;
  mac->tag->timeAlignmentTimer = NR_TimeAlignmentTimer_infinity;
  /* Мульти-CC: каждый CC — независимая сота (свой SCC/MIB/PCI/частотный план).
   * CC0 = mac_cfg->scc; дополнительные CC берутся из mac_cfg->scc_list. */
  mac->num_cc = mac_cfg->num_cc > 0 ? mac_cfg->num_cc : 1;
  if (mac->num_cc > MAX_NUM_CCs)
    mac->num_cc = MAX_NUM_CCs;
  for (int cc_id = 0; cc_id < mac->num_cc; cc_id++) {
    NRconfig_servingCellConfigCommon_t *cc_cfg =
        (cc_id == 0) ? &mac_cfg->scc : &mac_cfg->scc_list[cc_id];
    mac->common_channels[cc_id].ServingCellConfigCommon = get_scc_config(mac_cfg, cc_cfg);
    mac->common_channels[cc_id].mib =
        get_new_MIB_NR(mac->common_channels[cc_id].ServingCellConfigCommon);
    LOG_I(NR_MAC,
          "CC%d configured: PCI %d, DL pointA %d, BW %d RB\n",
          cc_id,
          (int)*mac->common_channels[cc_id].ServingCellConfigCommon->physCellId,
          (int)mac->common_channels[cc_id].ServingCellConfigCommon->downlinkConfigCommon
              ->frequencyInfoDL->absoluteFrequencyPointA,
          (int)mac->common_channels[cc_id].ServingCellConfigCommon->downlinkConfigCommon
              ->frequencyInfoDL->scs_SpecificCarrierList.list.array[0]->carrierBandwidth);
  }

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
  mac->fapi->NR_slot_indication = NULL; // run_scheduler_monolithic;
  // if (NFAPI_MODE == NFAPI_MONOLITHIC)
    // gnb_*x_tick() вместо slot ind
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

  // Enable analogue multi-beam scheduling (beam-indexed vrb_map / vrb_map_UL) if so configured.
  // The number of beams is capped by MAX_NUM_BEAM_PERIODS (4). beam_info must be initialized
  // BEFORE nr_mac_config_scc() so that the per-beam resource maps are allocated correctly.
  mac->beam_info.one_map_per_beam = 0;
  if (mac_cfg->beam_num > 1 && mac_cfg->beam_num <= MAX_NUM_BEAM_PERIODS) {
    mac->beam_info.beams_per_period = mac_cfg->beam_num;
    /* Параллельные лучи: карта vrb_map[i] закрепляется за физическим лучом i
     * навсегда (без временного мультиплексирования). Включается при num_cc > 1
     * (каждый луч на своей несущей) или явно ключом parallel_beams (FRF1 —
     * несколько лучей на одной несущей). */
    mac->beam_info.one_map_per_beam =
        (mac_cfg->num_cc > 1 || mac_cfg->parallel_beams) ? 1 : 0;
    const int slots_per_frame = get_slots_per_frame_from_scs(mac_cfg->numerology);
    int dur = mac_cfg->beam_duration;
    // beam_duration must divide the number of slots per frame (AssertFatal in initialize_beam_information)
    if (dur < 1 || slots_per_frame <= 0 || (slots_per_frame % dur) != 0) {
      dur = (slots_per_frame >= mac_cfg->beam_num && slots_per_frame % mac_cfg->beam_num == 0)
              ? slots_per_frame / mac_cfg->beam_num : 1;
    }
    mac->beam_info.beam_duration = dur < 1 ? 1 : dur;
    mac->beam_info.beam_allocation = calloc(mac_cfg->beam_num, sizeof(int*));
    mac->beam_info.hop_enabled = (mac_cfg->beam_hopping_mode != 0);
    mac->beam_info.hop_max_active = mac_cfg->beam_hopping_max_active > 0
                                        ? mac_cfg->beam_hopping_max_active : 1;
    mac->beam_info.hop_period_slots = mac_cfg->beam_hopping_period_slots > 0
                                          ? mac_cfg->beam_hopping_period_slots
                                          : slots_per_frame;
    mac->beam_info.hop_cache_period = -1;
    /* Сотовый обход: копируем расписание фаз из конфига. Активен при
     * beam_hopping_mode == 3 (0..2 оставлены прежней логике beam hopping). */
    LOG_I(NR_MAC, "Analogue multi-beam enabled: %d beams, duration %d slots, hopping %s, one_map_per_beam=%d\n",
          mac->beam_info.beams_per_period, mac->beam_info.beam_duration,
          mac->beam_info.hop_enabled ? "on" : "off",
          mac->beam_info.one_map_per_beam);
  }

  /* Сотовый обход (cell sweep): расписание фаз копируется независимо от
   * beam_num (работает и с одним лучом). Активен при beam_hopping_mode == 3. */
  mac->beam_info.cell_hop_enabled = (mac_cfg->beam_hopping_mode == 3);
  mac->beam_info.cell_hop_n_phases = mac_cfg->cell_hop_n_phases;
  mac->beam_info.cell_hop_period_slots = mac_cfg->cell_hop_period_slots;
  for (int p = 0; p < mac_cfg->cell_hop_n_phases && p < MAX_CELL_HOP_PHASES; p++) {
      mac->beam_info.cell_hop_phase_slots[p] = mac_cfg->cell_hop_phase_slots[p];
      mac->beam_info.cell_hop_phase_type[p] = mac_cfg->cell_hop_phase_type[p];
      for (int b = 0; b < MAX_NUM_BEAM_PERIODS; b++)
          mac->beam_info.cell_hop_cells[p][b] = mac_cfg->cell_hop_cells[p][b];
  }
  /* Полнодуплексный FDD: отдельный UL-таймлайн (PRACH) копируется отдельно. */
  mac->beam_info.cell_hop_ul_n_phases = mac_cfg->cell_hop_ul_n_phases;
  mac->beam_info.cell_hop_ul_period_slots = mac_cfg->cell_hop_ul_period_slots;
  for (int p = 0; p < mac_cfg->cell_hop_ul_n_phases && p < MAX_CELL_HOP_PHASES; p++) {
      mac->beam_info.cell_hop_ul_phase_slots[p] = mac_cfg->cell_hop_ul_phase_slots[p];
      mac->beam_info.cell_hop_ul_phase_type[p] = mac_cfg->cell_hop_ul_phase_type[p];
      for (int b = 0; b < MAX_NUM_BEAM_PERIODS; b++)
          mac->beam_info.cell_hop_ul_cells[p][b] = mac_cfg->cell_hop_ul_cells[p][b];
  }
  /* Runtime beam-time policy (task-10): до первого пересчёта кэш "не посчитан". */
  mac->beam_info.cell_hop_policy = mac_cfg->cell_hop_policy;
  mac->beam_info.cell_hop_rt_phase = -1;
  mac->beam_info.cell_hop_rt_updates = 0;
  for (int b = 0; b < MAX_NUM_BEAM_PERIODS; b++) {
      mac->beam_info.cell_hop_rt_cell[b] = -1;
      mac->beam_info.cell_hop_rt_metric_x100[b] = 0;
      for (int i = 0; i < NR_HOP_HIST_MAX; i++)
          mac->beam_info.cell_hop_dl_hist[b][i] = -1;
  }
  if (mac_cfg->cell_hop_policy != 0)
      LOG_I(NR_MAC, "[cell-hop] runtime policy=%d (0=schedule,1=rr,2=pf,3=maxci,4=drr,5=pfue=PF по абонентам), "
                    "alpha=%.3f: data-slice cell chosen by scheduler\n",
            mac_cfg->cell_hop_policy, mac_cfg->cell_hop_pf_alpha);

  /* Внутрисотовый планировщик UE (task A5): выбранная политика и
   * starvation-ключи печатаются РОВНО ОДИН РАЗ при инициализации gNB.
   * Строка [sched policy] — новая диагностика, её исключают из эталонного
   * сравнения «бит-в-бит» (см. ). */
  {
      static const char *const ue_pol_names[] = {"pf", "rr", "maxci", "drr"};
      const int pol = (mac_cfg->ue_sched_policy >= NR_UE_SCHED_PF &&
                       mac_cfg->ue_sched_policy <= NR_UE_SCHED_DRR)
                          ? mac_cfg->ue_sched_policy : NR_UE_SCHED_PF;
      LOG_I(NR_MAC, "[sched policy] ue_sched_policy=%s (%d), pf_starvation alpha=%.3f "
                    "max=%.3f - intra-cell UE selection (DL+UL)\n",
            ue_pol_names[pol], pol, mac_cfg->pf_starvation_alpha,
            mac_cfg->pf_starvation_max);
  }

  nr_mac_config_scc(mac, mac_cfg);
  nr_mac_configure_sib1(mac, &info.plmn, info.nr_cellid, *info.tac);
  nr_mac_fill_du_sibs_with_sib19(mac);
  nr_mac_configure_other_sib(mac, 0, NULL);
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


// mac -> rrc
int8_t nr_mac_rrc_data_ind_ue(const nr_ue_stack_t *stack_p,
                              const int channel,
                              const uint8_t *pduP,
                              const sdu_size_t pdu_len)
{

  switch (channel) {
    case NR_BCCH_BCH:
        nr_rrc_ue_decode_NR_BCCH_BCH_Message(stack_p, stack_p->mac->physCellId, pduP, pdu_len);
      break;
    case NR_BCCH_DL_SCH:
        nr_rrc_ue_decode_NR_BCCH_DL_SCH_Message(stack_p, pduP, pdu_len);
      break;

    case NR_CCCH_DL:
      nr_rrc_ue_decode_ccch(stack_p, NULL, pduP, pdu_len);
      break;
    default:
      LOG_W(NR_RRC, "Unknown channel %d\n", channel);

  }
  return 0;
}
//  L2 Abstraction Layer
int handle_ccch_dl(nr_ue_stack_t *stack_p,
                   const uint8_t *pduP,
                   const sdu_size_t pdu_len)
{
  //  fixed 3 bytes MIB PDU
  nr_mac_rrc_data_ind_ue(stack_p, NR_CCCH_DL, (uint8_t *)pduP, pdu_len);
  return 0;
}

void nr_ue_decode_BCCH_DL_SCH(nr_mac_ue_t *mac,
                              uint8_t *pduP,
                              uint32_t pdu_len)
{
    LOG_D(NR_MAC, "Decoding NR-BCCH-DL-SCH-Message (SIB1 or SI)\n");
    nr_mac_rrc_data_ind_ue(mac->stack_p, NR_BCCH_DL_SCH, pduP, pdu_len);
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

void mac_ue_dci_indication(nr_mac_ue_t *mac, nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu, bool is_dl) {
        fapi_nr_dci_indication_t dci_ind = {
          .number_of_dcis = 0,
          .SFN = mac->frame,
          .slot = mac->slot
        };
        for (int dci = 0; dci < pdcch_pdu->numDlDci; dci++) {
          if (get_rnti_type(mac, pdcch_pdu->dci_pdu[dci].RNTI) == TYPE_UNKNOWN_) {
            continue;
          }
          fapi_nr_dci_indication_pdu_t *dci_pdu = &dci_ind.dci_list[dci_ind.number_of_dcis];
          dci_ind.number_of_dcis++;
          LOG_D(MAC_UE, "[%d.%d] Got %s PDCCH (%d/%d): rnti 0x%x symb %d:%d payload 0x%lx (%d bits)\n", 
                      mac->frame, mac->slot, is_dl ? "DL" : "UL", dci + 1, pdcch_pdu->numDlDci,
                      pdcch_pdu->dci_pdu[dci].RNTI,
                      pdcch_pdu->StartSymbolIndex, pdcch_pdu->DurationSymbols - 1,
                      *((uint64_t *)pdcch_pdu->dci_pdu[dci].Payload), pdcch_pdu->dci_pdu[dci].PayloadSizeBits);

          dci_pdu->rnti = pdcch_pdu->dci_pdu[dci].RNTI;
          dci_pdu->coreset_type = pdcch_pdu->CoreSetType;

          int n_rb, rb_offset;
          get_coreset_rballoc(pdcch_pdu->FreqDomainResource, &n_rb, &rb_offset);
          dci_pdu->cset_start = pdcch_pdu->BWPStart + rb_offset;
          dci_pdu->N_CCE = pdcch_pdu->dci_pdu[dci].AggregationLevel;
          dci_pdu->n_CCE = pdcch_pdu->dci_pdu[dci].CceIndex;
          *((uint64_t *)dci_pdu->payloadBits) = *((uint64_t *)pdcch_pdu->dci_pdu[dci].Payload);
          dci_pdu->payloadSize = pdcch_pdu->dci_pdu[dci].PayloadSizeBits;
          if (dci_pdu->rnti == 0xffff || mac->ra.RA_active) {
            dci_pdu->ss_type = NR_SearchSpace__searchSpaceType_PR_common;
            dci_pdu->dci_format = NR_DL_DCI_FORMAT_1_0;
          } else {
            dci_pdu->ss_type = NR_SearchSpace__searchSpaceType_PR_ue_Specific;
            dci_pdu->dci_format = mac->dci_format_type == NR_SearchSpace__searchSpaceType__ue_Specific__dci_Formats_formats0_1_And_1_1 ? NR_DL_DCI_FORMAT_1_1 : NR_DL_DCI_FORMAT_1_0;
          }
          // fapi_nr_dl_config_request_t *dl_config = get_dl_config_request(mac, mac->slot);
          // printf(">>> %d\n", dl_config->dl_config_list[0].dci_config_pdu.dci_config_rel15.dci_format_options[0]);
          // dci_pdu->dci_format = dl_config->dl_config_list->dci_config_pdu.dci_config_rel15 > 16 ? NR_DL_DCI_FORMAT_1_1 : NR_DL_DCI_FORMAT_1_0; // is_dl?

      }
      if (dci_ind.number_of_dcis > 0) {
        nr_downlink_indication_t dl_indication = {.rx_ind = NULL, .dci_ind = &dci_ind, .frame = mac->frame, .slot = mac->slot};
        nr_ue_dl_indication(mac->stack_p, &dl_indication);
      }
}

void mac_ue_rx_tick(nr_mac_ue_t *mac, NR_Sched_Rsp_t *sched_resp) {

  // LOG_D(MAC_UE, "mac rx tick\n");

  nr_ue_slot_indication(mac, false);

  /* Мульти-CC: UE читает запросы СВОЕГО CC (cc_index выставляет модель из
   * gNB-решения UE_CC_id = beam % num_cc; см. nr_model_ue_bind_cc). */
  const int cc = (mac->cc_index >= 0 && mac->cc_index < NFAPI_CC_MAX) ? mac->cc_index : 0;
  nfapi_nr_dl_tti_request_t *dl_req = &sched_resp->DL_req[cc];
  nfapi_nr_tx_data_request_t *tx_req = &sched_resp->TX_req[cc];
  nfapi_nr_ul_dci_request_t *ul_dci_req = &sched_resp->UL_dci_req[cc];

  // slot ind
  mac->frame = dl_req->SFN;
  mac->slot = dl_req->Slot;

  // dl preprocessing
  nr_downlink_indication_t dl_preproc_dci = {.rx_ind = NULL, .dci_ind = NULL, .frame = dl_req->SFN, .slot = dl_req->Slot};
  nr_ue_dl_indication(mac->stack_p, &dl_preproc_dci);
  uint32_t ret_mask = 0x0;
  int dl_pdu = 0;
  for (int pdu = 0; pdu < dl_req->dl_tti_request_body.nPDUs; pdu++) {
    LOG_D(MAC_UE, "Process pdu %d out of %d\n", pdu + 1, dl_req->dl_tti_request_body.nPDUs);
    switch (dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].PDUType) {
      case NFAPI_NR_DL_TTI_PDCCH_PDU_TYPE: {
        nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu = &dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].pdcch_pdu.pdcch_pdu_rel15;

        mac_ue_dci_indication(mac, pdcch_pdu, 1);
      break;
      }
      case NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE: {
        nfapi_nr_dl_tti_pdsch_pdu_rel15_t *pdsch_pdu = &dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].pdsch_pdu.pdsch_pdu_rel15;
        int rnti_type = get_rnti_type(mac, pdsch_pdu->rnti);
        uint8_t *payload = &tx_req->pdu_list[dl_pdu].TLVs[0].value.direct[0];
        dl_pdu++;
        if (rnti_type == TYPE_UNKNOWN_) {
            break;
        }
        LOG_D(MAC_UE, "[%d.%d] Got PDSCH: rnti 0x%x, rbs %d:%d, symb %d:%d mcs %d, harq pid %d, TBS %d bytes\n", 
                      dl_req->SFN, dl_req->Slot, 
                      pdsch_pdu->rnti,
                      pdsch_pdu->rbStart, pdsch_pdu->rbSize,
                      pdsch_pdu->StartSymbolIndex, pdsch_pdu->NrOfSymbols - 1,
                      pdsch_pdu->mcsIndex[0], pdsch_pdu->harq_pid, pdsch_pdu->TBSize[0]);
        
        // for (int i = 0; i < pdsch_pdu->TBSize[0]; i++) {
        //   printf("0x%02x, ", payload[i]);
        // }
        // printf("\n");

        int ind_type = -1;
        switch (rnti_type) {
          case TYPE_RA_RNTI_:
            ind_type = FAPI_NR_RX_PDU_TYPE_RAR;
            break;

          case TYPE_SI_RNTI_:
            ind_type = FAPI_NR_RX_PDU_TYPE_SIB;
            break;

          case TYPE_C_RNTI_:
          case TYPE_TC_RNTI_:
            ind_type = FAPI_NR_RX_PDU_TYPE_DLSCH;
            break;

          default:
            AssertFatal(true, "Invalid DLSCH type %d\n", rnti_type);
            break;
        }

        /* mac2mac TB loss simulation (DL): PDU доставляется всегда, но при
         * "потере" TB (случайное число < текущий DL BLER) выставляем
         * ack_nack=0 - штатный NACK-путь (см. NR_UE_PHY_INTERFACE/NR_IF_Module.c
         * handle_dlsch/handle_bcch_dlsch/handle_rar, nr_ue_procedures.c
         * nr_ue_process_rar), который уже корректно обрабатывается: HARQ
         * не подтверждается, RRC/RLC не получает "сломанные" данные. */
        const bool tb_lost = tb_is_lost(&mac->dl_drop_rng, mac->dl_bler);
        nr_mac_ue_d2_dl_tb(mac, tb_lost ? 1 : 0);
        nr_mac_ue_d2_note_tb_lost(mac, pdsch_pdu->harq_pid, tb_lost ? 1 : 0);
        if (tb_lost) {
          LOG_D(MAC_UE, "[%d.%d] DL TB dropped (BLER=%.4f) rnti 0x%x harq %d\n",
                dl_req->SFN, dl_req->Slot, mac->dl_bler, pdsch_pdu->rnti, pdsch_pdu->harq_pid);
        }

        /* RLF-watchdog ресетится на широковещательном PDSCH (SIB1/other SI)
         * ТОЛЬКО до входа в UE_CONNECTED (attach: MIB/SIB1 - единственный
         * признак живой соты на этом этапе).  В UE_CONNECTED ресет на SI
         * запрещён: SIB1 вещательный и принимается даже после того, как gNB
         * снял контекст UE по RLF (max RLC retx) - с ресетом на SI такой UE
         * застревал в UE_CONNECTED навсегда и никогда не пере-регистрировался.
         * Перегрузка DL (нет грантов конкретному UE) не считается потерей
         * линка, поэтому в коннекте линк подтверждает только выделенный DL
         * (C-RNTI DLSCH, ресет в NR_IF_Module при ack_nack). Если соты нет -
         * SIB1 не декодируется и watchdog срабатывает как раньше. */
        if (!tb_lost && rnti_type == TYPE_SI_RNTI_ && mac->state != UE_CONNECTED)
          nr_ue_rlf_watchdog_reset(mac);

        fapi_nr_rx_indication_t rx_ind = {
          .number_pdus = 1,
          .sfn = dl_req->SFN,
          .slot = dl_req->Slot,
          .rx_indication_body[0].pdsch_pdu = {
            .ack_nack = tb_lost ? 0 : 1,
            .harq_pid = pdsch_pdu->harq_pid,
            .pdu_length = pdsch_pdu->TBSize[0],
            .pdu = payload,
          },
          .rx_indication_body[0].pdu_type = ind_type
        };
        nr_downlink_indication_t dl_indication = {.rx_ind = &rx_ind, .dci_ind = NULL, .frame = dl_req->SFN, .slot = dl_req->Slot};
        nr_ue_dl_indication(mac->stack_p, &dl_indication);
        break;
      }

      case NFAPI_NR_DL_TTI_SSB_PDU_TYPE: {
        nfapi_nr_dl_tti_ssb_pdu_rel15_t *ssb_pdu = &dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].ssb_pdu.ssb_pdu_rel15;

        LOG_D(MAC_UE, "[%d.%d] Got SSB: payload 0x%x, PhysCellId %d, SSB idx %d, RSRP %d\n", 
                      dl_req->SFN, dl_req->Slot, 
                      ssb_pdu->bchPayload, ssb_pdu->PhysCellId,
                      ssb_pdu->SsbBlockIndex, ssb_pdu->ssbRsrp);
        fapiPbch_t result;
        uint32_t out = ssb_pdu->bchPayload;
        result.xtra_byte = (out>>24)&0xff;
        for (int i=0; i<3; i++)
          result.decoded_output[i] = (uint8_t)((ssb_pdu->bchPayload>>(i << 3))&0xff);

        fapi_nr_rx_indication_t rx_ind = {
          .number_pdus = 1,
          .sfn = dl_req->SFN,
          .slot = dl_req->Slot,
          .rx_indication_body[0].ssb_pdu = {
            .cell_id = ssb_pdu->PhysCellId,
            .ssb_index = ssb_pdu->SsbBlockIndex,
            .radiolink_monitoring = RLM_in_sync,
            .additional_bits = result.xtra_byte,
            .decoded_pdu = true,
            .ssb_start_subcarrier = mac->ssb_start_subcarrier,
            .ssb_length = 64, // FR2
          },
          .rx_indication_body[0].pdu_type = FAPI_NR_RX_PDU_TYPE_SSB
        };
        memcpy(rx_ind.rx_indication_body[0].ssb_pdu.pdu, result.decoded_output, sizeof(result.decoded_output));
        nr_downlink_indication_t dl_indication = {.dci_ind = NULL, .rx_ind = &rx_ind, .frame = dl_req->SFN, .slot = dl_req->Slot};
        nr_ue_dl_indication(mac->stack_p, &dl_indication);
        if (mac->get_sib1) {
            // dl preprocessing
            nr_downlink_indication_t dl_preproc_dci = {.rx_ind = NULL, .dci_ind = NULL};
            nr_ue_dl_indication(mac->stack_p, &dl_preproc_dci);
        }

        break;
      }
      default:
        LOG_E(MAC_UE, "Got unknown PDUtype %d\n", dl_req->dl_tti_request_body.dl_tti_pdu_list[pdu].PDUType);
    }
  }

  // UL Grant DCI
  for (int i = 0; i < ul_dci_req->numPdus; i++) {
    nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu = &ul_dci_req->ul_dci_pdu_list[i].pdcch_pdu.pdcch_pdu_rel15;
    mac_ue_dci_indication(mac, pdcch_pdu, 0);
  }
}

fapi_nr_ul_config_request_pdu_t *lockGet_ul_iterator(nr_mac_ue_t *mac, frame_t frame_tx, int slot_tx);

/* --- Учёт занятости сетки по типам каналов (см. nr_grid_types.h) -------------
 * Точный учёт через БИТМАПУ PRB-символов: каждый PRB-символ (PRB × символ OFDM)
 * помечается один раз, поэтому перекрытия (например, PDSCH-диапазон символов,
 * накрывающий область CORESET/PDCCH) НЕ удваиваются. Сравнение с прежней
 * (суммарной) схемой: там PDCCH и PDSCH складывались, и на полной загрузке
 * выходило 101.7 %.
 *
 * МАСКИ РАЗДЕЛЕНЫ ПО НАПРАВЛЕНИЮ (DL/UL) и сбрасываются в счётчики при смене
 * ключа СВОЕГО направления. Это принципиально: вызывающие передают в качестве
 * ключа разные величины — DL-планировщик номер слота кадра (0..N-1),
 * UL-планировщик индекс UL-буфера (ul_buffer_index = абс. слот mod size). При
 * ОБЩЕЙ маске эти последовательности чередовались, и маска сбрасывалась
 * НЕСКОЛЬКО раз за один слот: PDSCH, PDCCH и SSB одного слота попадали в разные
 * «кадры» и складывались, т.е. U_grid снова мог превышать 100 % — ровно тот
 * дефект, который объединение масок должно было устранить. Разделение по
 * направлению убирает смешение ключей, не требуя правки всех мест вызова.
 *
 * Внутри направления: счётчик направления = popcount(данные ∪ накладные),
 * строки по каналам = маска канала минус данные абонентов (накладные между
 * собой могут частично совпадать — в отчёте это оговорено), U_data = данные.
 * Размер маски: 275 PRB × 14 символов = 3850 бит → 64 слова uint64_t. */
#define NR_MAC_OVH_BITS     4096
#define NR_MAC_OVH_WORDS    (NR_MAC_OVH_BITS / 64)
#define NR_MAC_OVH_NDIR     2   /* 0 = UL, 1 = DL */

#define NR_MAC_OVH_NTYPES   (CHANNEL_SRS + 1)

static uint64_t g_ovh_bm_data[NR_MAC_OVH_NDIR][NR_MAC_OVH_WORDS]; /* данные UE */
static uint64_t g_ovh_bm_type[NR_MAC_OVH_NDIR][NR_MAC_OVH_NTYPES][NR_MAC_OVH_WORDS];
static uint64_t g_ovh_bm_ovh_all[NR_MAC_OVH_NDIR][NR_MAC_OVH_WORDS]; /* накладные */
static uint64_t g_ovh_acc_data[NR_MAC_OVH_NDIR];   /* данные за окно */
static uint64_t g_ovh_acc_ovh[NR_MAC_OVH_NDIR];    /* накладные за окно */
static uint64_t g_ovh_acc_tot[NR_MAC_OVH_NDIR];    /* данные ∪ накладные (U_dir) */
static uint64_t g_ovh_acc_type[NR_MAC_OVH_NTYPES]; /* по каналам (минус данные) */
static int      g_ovh_cur_slot[NR_MAC_OVH_NDIR] = { -1, -1 };

static inline int nr_mac_ovh_dir(int is_dl)
{
  return is_dl ? 1 : 0;
}

static inline void nr_mac_ovh_flush_dir(int dir)
{
  for (int w = 0; w < NR_MAC_OVH_WORDS; w++) {
    const uint64_t d = g_ovh_bm_data[dir][w];
    const uint64_t o = g_ovh_bm_ovh_all[dir][w];
    g_ovh_acc_data[dir] += (uint64_t)__builtin_popcountll(d);
    /* Накладные — объединение минус данные; направление целиком — объединение
     * данных и накладных. Каждый PRB-символ попадает в счёт за окно ровно один
     * раз, поэтому U_dir = acc_tot[dir]/capacity не превышает 100 %. */
    g_ovh_acc_ovh[dir] += (uint64_t)__builtin_popcountll(o & ~d);
    g_ovh_acc_tot[dir] += (uint64_t)__builtin_popcountll(o | d);
    /* Строки по каналам: маска канала минус данные (накладные между собой могут
     * частично совпадать — в отчёте это оговорено, U_dir считается по точному
     * объединению выше). */
    for (int t = 0; t < NR_MAC_OVH_NTYPES; t++)
      g_ovh_acc_type[t] += (uint64_t)__builtin_popcountll(
          g_ovh_bm_type[dir][t][w] & ~d);
    g_ovh_bm_data[dir][w] = 0;
    g_ovh_bm_ovh_all[dir][w] = 0;
    for (int t = 0; t < NR_MAC_OVH_NTYPES; t++)
      g_ovh_bm_type[dir][t][w] = 0;
  }
}

void nr_mac_ovh_add(int type, int is_dl, uint16_t rnti, int start_rb, int num_rb,
                    int start_sym, int num_sym, int slot)
{
  const int dir = nr_mac_ovh_dir(is_dl);
  if (num_rb <= 0 || num_sym <= 0)
    return;
  /* Смена ключа СВОЕГО направления: сбросить маску в счётчики. Ключи разных
   * направлений несравнимы (DL — номер слота кадра, UL — индекс UL-буфера),
   * поэтому и маски разделены (см. комментарий выше). */
  if (slot != g_ovh_cur_slot[dir]) {
    if (g_ovh_cur_slot[dir] >= 0)
      nr_mac_ovh_flush_dir(dir);
    g_ovh_cur_slot[dir] = slot;
  }
  /* Данные абонента: PDSCH/PUSCH не с rnti 0xffff (0xffff = SIB/SI). */
  const bool is_data =
      ((type == CHANNEL_PDSCH || type == CHANNEL_PUSCH) && rnti != 0xffff);
  if (start_rb < 0)
    start_rb = 0;
  if (start_sym < 0)
    start_sym = 0;
  /* Точная битовая маска: индекс = (абсолютный PRB)·14 + (абсолютный символ),
   * т.е. позиции учитываются, поэтому разные PRB-диапазоны не «схлопываются»,
   * а любые перекрытия (PDCCH внутри символов PDSCH) помечаются один раз. */
  for (int s = 0; s < num_sym; s++) {
    const int sym = start_sym + s;
    if (sym >= 14)
      break;
    for (int r = 0; r < num_rb; r++) {
      const int idx = ((start_rb + r) * 14 + sym) % NR_MAC_OVH_BITS;
      const int w = idx >> 6;
      const uint64_t m = 1ull << (idx & 63);
      if (is_data) {
        g_ovh_bm_data[dir][w] |= m;
      } else {
        /* Накладные: помечаем и тип, и объединение. Данные и накладные могут
         * указывать на один PRB-символ (PDSCH-диапазон накрывает CORESET) —
         * в popcount это учтётся один раз (см. flush: o | d и o & ~d). */
        if (type >= 0 && type < NR_MAC_OVH_NTYPES)
          g_ovh_bm_type[dir][type][w] |= m;
        g_ovh_bm_ovh_all[dir][w] |= m;
      }
    }
  }
}

uint64_t nr_mac_ovh_get(int type)
{
  /* Накопленная занятость конкретного канала (без наложения на данные), в
   * PRB-символах за окно. Пример: nr_mac_ovh_get(CHANNEL_SSB) — сколько
   * PRB-символов занял SSB. Тип канала однозначно принадлежит направлению
   * (SSB/PDCCH/PDSCH/CSI-RS — DL, PRACH/PUCCH/PUSCH/SRS — UL), поэтому сумма
   * по направлениям корректна. */
  return (type >= 0 && type < NR_MAC_OVH_NTYPES) ? g_ovh_acc_type[type] : 0;
}

uint64_t nr_mac_ovh_get_data(void)
{
  return g_ovh_acc_data[0] + g_ovh_acc_data[1];
}

uint64_t nr_mac_ovh_get_overhead(void)
{
  return g_ovh_acc_ovh[0] + g_ovh_acc_ovh[1];
}

uint64_t nr_mac_ovh_get_dir_total(int is_dl)
{
  /* Занятость направления целиком (данные ∪ накладные) в PRB-символах за окно:
   * основа строк U_DL/U_UL в [Grid occupancy]. По построению не превышает
   * вместимости (slots × PRB × 14) — если превысила, значит DL- и UL-аллокации
   * перекрываются по PRB-символам (FDD-подобный шаблон), и это видно по
   * предупреждению в отчёте. */
  return g_ovh_acc_tot[nr_mac_ovh_dir(is_dl)];
}

/* ============================================================================
 * D2: диагностика цепочки TBS-mismatch / RLF (только при SIM_D2_DBG=1)
 * ----------------------------------------------------------------------------
 * Задача диагностики — не гадать, а разделить два механизма:
 *   (а) модель потеряла DL TB (tb_is_lost) — и тогда UE не подтверждает
 *       RLC-AM PDU, gNB ретранслирует, а NDI в DCI при следующем «новом»
 *       TB не совпадает с UE-состоянием (следствие потери DCI/TB);
 *   (б) TBS-mismatch сам по себе вызывает потерю/недоставку.
 * Для разделения считаем по UE: сколько DL PDSCH PDU дошло до UE-стека,
 * сколько модель сочла потерянными, сколько было mismatch-предупреждений,
 * и каков при этом dl_bler. Если mismatch ≈ lost (а не наоборот) — mismatch
 * является следствием потерь, а не причиной RLF.
 *
 * Включение: env SIM_D2_DBG=1. Без него ВСЕ функции выходят по первому if,
 * счётчики не ведутся, лишних строк в логе нет => поведение бит-в-бит.
 * ========================================================================== */
#define NR_D2_MAX_UE 64
typedef struct {
  nr_mac_ue_t *mac;          /* для dl_bler/crnti/state в дампе */
  uint64_t dl_tb;            /* DL PDSCH PDU, адресованных этому UE */
  uint64_t dl_lost;          /* из них потеряно моделью (tb_is_lost) */
  uint64_t mismatch;         /* предупреждений «NDI re-tx, TBS другой» */
  uint64_t mismatch_lost;    /* из них: предыдущий TB этого pid был потерян */
  uint64_t ul_tb;            /* UL TB (PUSCH), отданных стеком */
  double   dl_bler_last;     /* dl_bler на момент события */
  int      last_mismatch_hpid, last_mismatch_round, last_mismatch_ndi;
  int      last_mismatch_tbs_new, last_mismatch_tbs_old;
  uint64_t last_mismatch_slot;
  /* потерян ли последний TB по каждому HARQ-процессу (32 процесса) */
  uint8_t  tb_lost_by_pid[32];
  /* история последних DL DCI (кольцо) — чтобы в момент mismatch видеть, какие
   * ndi/TBS уже приходили и почему парность NDI совпала */
  struct { uint64_t slot; int pid, ndi, tbs, rnti; } dci_hist[16];
  int      dci_hist_n;
} nr_ue_d2_t;

static nr_ue_d2_t g_d2[NR_D2_MAX_UE];
static int g_d2_on = -1;

static void d2_print_dci_hist(nr_mac_ue_t *mac, int pid);

int nr_mac_ue_d2_enabled(void)
{
  if (g_d2_on < 0) {
    const char *e = getenv("SIM_D2_DBG");
    g_d2_on = (e && e[0] != '\0' && e[0] != '0') ? 1 : 0;
    if (!g_d2_on)
      return 0;
    LOG_I(NR_MAC, "[D2-DBG] TBS-mismatch/RLF diagnostics enabled (SIM_D2_DBG=1)\n");
  }
  return g_d2_on;
}

static inline nr_ue_d2_t *d2_of(nr_mac_ue_t *mac)
{
  if (!nr_mac_ue_d2_enabled())
    return NULL;
  if (mac->id < 0 || mac->id >= NR_D2_MAX_UE)
    return NULL;
  g_d2[mac->id].mac = mac;
  return &g_d2[mac->id];
}

void nr_mac_ue_d2_dl_tb(nr_mac_ue_t *mac, int lost)
{
  nr_ue_d2_t *d = d2_of(mac);
  if (d == NULL)
    return;
  d->dl_tb++;
  if (lost)
    d->dl_lost++;
  d->dl_bler_last = mac->dl_bler;
}

void nr_mac_ue_d2_ul_tb(nr_mac_ue_t *mac)
{
  nr_ue_d2_t *d = d2_of(mac);
  if (d == NULL)
    return;
  d->ul_tb++;
}

void nr_mac_ue_d2_mismatch(nr_mac_ue_t *mac, int harq_pid, int round, int ndi,
                           int tbs_computed, int tbs_stored)
{
  nr_ue_d2_t *d = d2_of(mac);
  if (d == NULL)
    return;
  d->mismatch++;
  int was_lost = 0;
  if (harq_pid >= 0 && harq_pid < 32) {
    was_lost = d->tb_lost_by_pid[harq_pid];
  }
  if (was_lost)
    d->mismatch_lost++;
  d->last_mismatch_hpid = harq_pid;
  d->last_mismatch_round = round;
  d->last_mismatch_ndi = ndi;
  d->last_mismatch_tbs_new = tbs_computed;
  d->last_mismatch_tbs_old = tbs_stored;
  LOG_I(NR_MAC,
        "[D2-DBG] mismatch ue=%d crnti=%04x hpid=%d round=%d ndi=%d "
        "tbs_new=%d tbs_old=%d dl_bler=%.3f prev_tb_lost=%d\n",
        mac->id, mac->crnti, harq_pid, round, ndi, tbs_computed, tbs_stored,
        mac->dl_bler, was_lost);
  d2_print_dci_hist(mac, harq_pid);
}

void nr_mac_ue_d2_dci(nr_mac_ue_t *mac, int harq_pid, int ndi, int tbs,
                      uint64_t slot, int dedicated)
{
  nr_ue_d2_t *d = d2_of(mac);
  if (d == NULL)
    return;
  /* только выделенный DL (C-RNTI): SI-RNTI/RA-RNTI идут по другому пути и в
   * состояние HARQ этого UE не попадают */
  if (!dedicated)
    return;
  d->dci_hist[d->dci_hist_n & 15].slot = slot;
  d->dci_hist[d->dci_hist_n & 15].pid = harq_pid;
  d->dci_hist[d->dci_hist_n & 15].ndi = ndi;
  d->dci_hist[d->dci_hist_n & 15].tbs = tbs;
  d->dci_hist[d->dci_hist_n & 15].rnti = (int)mac->crnti;
  d->dci_hist_n++;
}

/* Печать истории последних DCI (для разбора mismatch). */
static void d2_print_dci_hist(nr_mac_ue_t *mac, int pid)
{
  nr_ue_d2_t *d = d2_of(mac);
  if (d == NULL)
    return;
  const int n = (d->dci_hist_n < 16) ? d->dci_hist_n : 16;
  LOG_I(NR_MAC, "[D2-DBG] ue=%d DCI history (pid %d) last %d entries:\n",
        mac->id, pid, n);
  for (int i = n - 1; i >= 0; i--) {
    const int idx = (d->dci_hist_n - 1 - i) & 15;
    LOG_I(NR_MAC, "[D2-DBG]   slot=%llu pid=%d ndi=%d tbs=%d rnti=%04x\n",
          (unsigned long long)d->dci_hist[idx].slot, d->dci_hist[idx].pid,
          d->dci_hist[idx].ndi, d->dci_hist[idx].tbs,
          (unsigned)d->dci_hist[idx].rnti);
  }
}

/* Отметить факт потери TB по HARQ-процессу: следующий mismatch на этом pid
 * можно связать с потерей (NDI-десинхронизация), а не наоборот. */
void nr_mac_ue_d2_note_tb_lost(nr_mac_ue_t *mac, int harq_pid, int lost)
{
  if (harq_pid < 0 || harq_pid >= 32)
    return;
  nr_ue_d2_t *d = d2_of(mac);
  if (d == NULL)
    return;
  d->tb_lost_by_pid[harq_pid] = (uint8_t)(lost ? 1 : 0);
}

/* ---- D2: почему UE не получает UL-гранты (gNB-сторона) -------------------
 * UL под сотовым обходом требует, чтобы луч светил в соту UE и в текущем
 * слоте (DCI), и в целевом слоте PUSCH (slot+K2+Koffset). При редком обходе
 * (N сот / B лучей) эти два условия могут почти не пересекаться — тогда UE
 * шлёт SR, но гранта нет, UL стоит, RLC-STATUS не приходит, и DL RLC AM
 * упирается в max_retx (ложный RLF). Счётчики показывают, какая именно
 * причина отсекает UE — это и есть доказательство механизма. */
#define NR_D2_MAX_UID 64
typedef struct {
  uint64_t sr;          /* принято SR (PUCCH) */
  uint64_t skip_now;    /* отсечён: луч не на соте UE в текущем слоте */
  uint64_t skip_tgt;    /* отсечён: луч не на соте UE в целевом слоте PUSCH */
  uint64_t skip_noharq; /* отсечён: нет свободного UL HARQ */
  uint64_t skip_nodata; /* отсечён: B==0 && !do_sched */
  uint64_t grant;       /* выдан UL-грант (есть данные) */
  uint64_t skip_ulfail; /* отсечён: sched_ctrl->ul_failure */
  uint64_t skip_beambop;/* отсечён: nr_beam_hop_active (режимы 1/2) */
  uint64_t seen;        /* UE дошёл до начала цикла pf_ul */
} nr_d2ul_t;
static nr_d2ul_t g_d2ul[NR_D2_MAX_UID];

void nr_mac_d2_ul_event(int uid, int reason)
{
  if (!nr_mac_ue_d2_enabled())
    return;
  if (uid < 0 || uid >= NR_D2_MAX_UID)
    return;
  nr_d2ul_t *d = &g_d2ul[uid];
  switch (reason) {
    case 0: d->skip_now++; break;
    case 1: d->skip_tgt++; break;
    case 2: d->skip_noharq++; break;
    case 3: d->skip_nodata++; break;
    case 4: d->grant++; break;
    case 5: d->sr++; break;
    case 6: d->skip_ulfail++; break;
    case 7: d->skip_beambop++; break;
    case 8: d->seen++; break;
    default: break;
  }
}

void nr_mac_d2_ul_dump(void)
{
  if (!nr_mac_ue_d2_enabled())
    return;
  for (int u = 0; u < NR_D2_MAX_UID; u++) {
    nr_d2ul_t *d = &g_d2ul[u];
    if (d->sr == 0 && d->skip_now == 0 && d->skip_tgt == 0 &&
        d->skip_noharq == 0 && d->skip_nodata == 0 && d->grant == 0 &&
        d->skip_ulfail == 0 && d->skip_beambop == 0 && d->seen == 0)
      continue;
    LOG_I(NR_MAC,
          "[D2-DBG] UL uid=%d sr=%llu grant=%llu seen=%llu skip(cellhop_now=%llu "
          "cellhop_tgt=%llu no_harq=%llu no_data=%llu ul_failure=%llu beam_hop=%llu)\n",
          u, (unsigned long long)d->sr, (unsigned long long)d->grant,
          (unsigned long long)d->seen,
          (unsigned long long)d->skip_now, (unsigned long long)d->skip_tgt,
          (unsigned long long)d->skip_noharq, (unsigned long long)d->skip_nodata,
          (unsigned long long)d->skip_ulfail, (unsigned long long)d->skip_beambop);
  }
}

void nr_mac_ue_d2_dump(void)
{
  if (!nr_mac_ue_d2_enabled())
    return;
  for (int u = 0; u < NR_D2_MAX_UE; u++) {
    nr_ue_d2_t *d = &g_d2[u];
    if (d->mac == NULL || (d->dl_tb == 0 && d->mismatch == 0 && d->ul_tb == 0))
      continue;
    const double loss = (d->dl_tb > 0) ? (double)d->dl_lost / (double)d->dl_tb : 0.0;
    LOG_I(NR_MAC,
          "[D2-DBG] ue=%d crnti=%04x state=%d dl_tb=%llu dl_lost=%llu (%.3f) "
          "mismatch=%llu (prev_tb_lost=%llu) ul_tb=%llu dl_bler=%.3f last_mm"
          "(pid=%d round=%d ndi=%d %d->%d)\n",
          u, d->mac->crnti, (int)d->mac->state,
          (unsigned long long)d->dl_tb, (unsigned long long)d->dl_lost, loss,
          (unsigned long long)d->mismatch, (unsigned long long)d->mismatch_lost,
          (unsigned long long)d->ul_tb, d->dl_bler_last,
          d->last_mismatch_hpid, d->last_mismatch_round, d->last_mismatch_ndi,
          d->last_mismatch_tbs_new, d->last_mismatch_tbs_old);
  }
}

void nr_mac_ovh_win_reset(void)
{
  memset(g_ovh_bm_data, 0, sizeof(g_ovh_bm_data));
  memset(g_ovh_bm_type, 0, sizeof(g_ovh_bm_type));
  memset(g_ovh_bm_ovh_all, 0, sizeof(g_ovh_bm_ovh_all));
  memset(g_ovh_acc_type, 0, sizeof(g_ovh_acc_type));
  for (int dir = 0; dir < NR_MAC_OVH_NDIR; dir++) {
    g_ovh_acc_data[dir] = 0;
    g_ovh_acc_ovh[dir] = 0;
    g_ovh_acc_tot[dir] = 0;
    g_ovh_cur_slot[dir] = -1;
  }
}

void mac_ue_tx_tick(nr_mac_ue_t *mac, ul_model_request_t *ul_model_req) {

  nr_ue_slot_indication(mac, true);

  int nr_slot_tx = mac->slot;// (mac->slot + NR_UE_CAPABILITY_SLOT_RX_TO_TX) % mac->frame_structure.numb_slots_frame; 
  int frame_tx = mac->frame;// (mac->slot + NR_UE_CAPABILITY_SLOT_RX_TO_TX) > mac->frame_structure.numb_slots_frame ? (mac->frame + 1) : mac->frame;
  
  // LOG_D(MAC_UE, "mac tx tick\n");
  ul_model_req->header = NRMODEL_MAGIC; // magic
  ul_model_req->nPDUs = 0; // вместо memset пока что так
  ul_model_req->SFN = mac->frame; // rx == tx пока что (не на перед планируем)
  ul_model_req->Slot = mac->slot;
  /* C-RNTI на момент генерации запроса: в split gNB-процесс не имеет
   * UE-стеков и учит model->ue_rnti[g][u] из UL-запросов. 0 = C-RNTI ещё
   * не назначен (до завершения RA). В local/both поле не читается. */
  ul_model_req->ue_crnti = mac->crnti;

  if (!mac->ul_config_request) {
    return;
  }
  // preprocessing
  nr_uplink_indication_t ul_indication = {.module_id = mac->id,
                                                .gNB_index = 0,
                                                .cc_id = 0,
                                                .frame = frame_tx,
                                                .slot = nr_slot_tx,
                                                .phy_data = NULL};
  nr_ue_ul_indication(mac, &ul_indication);
  
  fapi_nr_ul_config_request_pdu_t *ulcfg_pdu = lockGet_ul_iterator(mac, ul_model_req->SFN, ul_model_req->Slot);
  if (!ulcfg_pdu) {
    return;
  }
  ul_model_req->nPDUs = 0;
  if (ulcfg_pdu->pdu_type == FAPI_NR_UL_CONFIG_TYPE_PRACH) {

    ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUType = NR_MODEL_MAC_PRACH_PDU;
    ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUSize = sizeof(nfapi_nr_prach_indication_pdu_t);
    nfapi_nr_prach_indication_pdu_t *prach_pdu = &ul_model_req->ul_req_body[ul_model_req->nPDUs].prach_pdu;
    ++ul_model_req->nPDUs;

    fapi_nr_ul_config_prach_pdu *ue_prach_pdu = &ulcfg_pdu->prach_config_pdu;

    prach_pdu->avg_rssi = 0; // todo in channel
    prach_pdu->avg_snr = 0; // todo in channel
    prach_pdu->freq_index = 0; //ue_prach_pdu->freq_msg1;
    prach_pdu->num_preamble = 1;
    prach_pdu->phy_cell_id = ue_prach_pdu->phys_cell_id;
    prach_pdu->slot_index = ue_prach_pdu->prach_slot;
    prach_pdu->ro_frame = ue_prach_pdu->prach_frame;
    prach_pdu->symbol_index = ue_prach_pdu->prach_start_symbol;
    prach_pdu->preamble_list[0].preamble_index = ue_prach_pdu->ra_PreambleIndex;
    prach_pdu->preamble_list[0].preamble_pwr = 0; // todo in channel
    prach_pdu->preamble_list[0].timing_advance = 0; // todo in channel

    LOG_I(MAC_UE, "[UE %d] Send prach with preamble %d in slot %d, PhysCellId %d, rnti 0x%x\n", mac->id, ue_prach_pdu->ra_PreambleIndex, ue_prach_pdu->prach_slot, ue_prach_pdu->phys_cell_id, mac->ra.ra_rnti);
    /* Б4: момент первой преамбулы для метрики обнаружения (см. [discovery]).
     * Пишем только при включённой метрике/гейте: иначе поле не нужно, и
     * поведение старых конфигов не меняется. */
    if ((mac->prach_gate.enabled || mac->prach_gate.report) &&
        mac->prach_gate.t_first_prach_ms < 0.0)
      mac->prach_gate.t_first_prach_ms = mac->prach_gate.now_ms;
    release_ul_config(ulcfg_pdu, true);
  }

  while (ulcfg_pdu && ulcfg_pdu->pdu_type != FAPI_NR_END) {
    if (ul_model_req->nPDUs >= NRMODEL_NR_MAX_UL_PDUS) {
        LOG_E(MAC_UE, "ul_model_req->nPDUs (%d) >= %d\n", ul_model_req->nPDUs, NRMODEL_NR_MAX_UL_PDUS);
        exit(1);
    }
    switch (ulcfg_pdu->pdu_type)
    {
    case FAPI_NR_UL_CONFIG_TYPE_PUCCH: 
    {
      fapi_nr_ul_config_pucch_pdu *pucch_pdu = &ulcfg_pdu->pucch_config_pdu;
      LOG_D(MAC_UE, "Send ULCCH with pdu %llu\n", pdu->payload);
      
      ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUType = NR_MODEL_MAC_UCI_IND_PDU;
      ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUSize = sizeof(nfapi_nr_uci_indication_t);
      nfapi_nr_uci_indication_t *uci_ind = &ul_model_req->ul_req_body[ul_model_req->nPDUs].uci_ind;
      /* ul_model_request переиспользуется из пула памяти: без обнуления в uci_ind
       * остаются устаревшие num_ucis/записи, и gNB получает мусорные UCI
       * (например, с pdu_type == NFAPI_NR_UCI_PUSCH_PDU_TYPE). */
      memset(uci_ind, 0, sizeof(*uci_ind));
      uci_ind->uci_list = &ul_model_req->uci_list_pdu[uci_ind->num_ucis];
      uci_ind->num_ucis++;

      nfapi_nr_uci_t *uci = uci_ind->uci_list;
      /* uci_list_pdu[0] — переиспользуемая память пула: без обнуления в ней
       * остаются bit_len/указатели от предыдущего UCI, и кодек split-режима
       * (nr_codec_pack_ul) отвергнет запрос как рассогласованный (bit_len без
       * указателя или наоборот). */
      memset(uci, 0, sizeof(*uci));
      ++ul_model_req->nPDUs;
      switch (pucch_pdu->format_type) {
          case 0:
          /* Формат 1 — тот же PDU-тип в nFAPI (NFAPI_NR_UCI_FORMAT_0_1_PDU_TYPE),
           * см. SCF 222 table 3-67/3-69. Раньше ветки для case 1 не было:
           * PUCCH format 1 (в т.ч. положительный SR) вообще не превращался в UCI
           * indication, и gNB его не получал — SR «терялся» на ровном месте. */
          case 1:
            uci->pdu_type = NFAPI_NR_UCI_FORMAT_0_1_PDU_TYPE;
            uci->pdu_size = sizeof(nfapi_nr_uci_pucch_pdu_format_0_1_t);
            nfapi_nr_uci_pucch_pdu_format_0_1_t *uci_pdu_format0 = &uci->pucch_pdu_format_0_1;
            uci_pdu_format0->pucch_format = pucch_pdu->format_type;
            uci_pdu_format0->rnti = pucch_pdu->rnti;
            uci_pdu_format0->ul_cqi = 0xff;
            uci_pdu_format0->timing_advance = 0xffff; // currently not valid
            uci_pdu_format0->rssi = 0xff; // 1280 - (10 * dB_fixed(32767 * 32767) - dB_fixed_times10(signal_energy_ant0));
            if (pucch_pdu->n_bit == 0) {
              uci_pdu_format0->sr.sr_confidence_level = 1;
            }

            uci_pdu_format0->harq.num_harq = pucch_pdu->n_harq;
            uci_pdu_format0->harq.harq_list[0].harq_value = 0; // 0 = ack //pdu->harq_pid;
            uci_pdu_format0->harq.harq_list[1].harq_value = 0; // 0 = ack //pdu->harq_pid;
            uci_pdu_format0->harq.harq_confidence_level = 0; // 0 == good
            uci_pdu_format0->pucch_format = pucch_pdu->format_type;
            // first bit of bitmap for sr presence and second bit for acknack presence
            uci_pdu_format0->pduBitmap = 2; // 0b10 -> harq, 0b01 -> SR
            if (pucch_pdu->sr_flag > 0) {
              uci_pdu_format0->pduBitmap |= 1;
              /* Положительный SR, переданный UE в PUCCH (см. nr_ue_procedures.c:
               * pucch_pdu->sr_flag = pucch->n_sr). Раньше поля sr_indication /
               * sr_confidence_level не заполнялись вообще: структура UCI
               * обнуляется memset'ом, поэтому gNB ВСЕГДА видел sr_indication=0
               * и SR никогда не подтверждался (handle_nr_uci_pucch_0_1 требует
               * sr_indication && sr_confidence_level == 0 && ul_cqi >= 148).
               * Из-за этого метрика SR->grant была тождественно нулевой, а
               * «рукопожатие» SR->BSR->грант в NTN не измерялось. */
              uci_pdu_format0->sr.sr_indication = 1;
              uci_pdu_format0->sr.sr_confidence_level = 0; // 0 == good

            }

          break;
          case 2:
            uci->pdu_type = NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE;
            uci->pdu_size = sizeof(nfapi_nr_uci_pucch_pdu_format_2_3_4_t);
            nfapi_nr_uci_pucch_pdu_format_2_3_4_t *uci_pdu_format2 = &uci->pucch_pdu_format_2_3_4;
            uci_pdu_format2->harq.harq_bit_len = pucch_pdu->n_harq;
            uci_pdu_format2->rnti = pucch_pdu->rnti;
            uci_pdu_format2->handle = 0;
            uci_pdu_format2->ul_cqi = 0xff;
            uci_pdu_format2->timing_advance = 0xffff; // currently not valid
            uci_pdu_format2->rssi = 0xff; // 1280 - (10 * dB_fixed(32767 * 32767) - dB_fixed_times10(signal_energy_nodc(&rxdataF[0][soffset + (l2 * frame_parms->ofdm_symbol_size) + re_offset[0]], 12 * pucch_pdu->prb_size)));
            uci_pdu_format2->pduBitmap = 0;
            uci_pdu_format2->pucch_format = 0;

            uint64_t decodedPayload = pucch_pdu->payload;
            if (pucch_pdu->n_harq > 0) {
              int harq_bytes = pucch_pdu->n_harq >> 3;
              if ((pucch_pdu->n_harq & 7) > 0)
                harq_bytes++;
              uci_pdu_format2->pduBitmap |= 2;
              uci_pdu_format2->harq.harq_payload = malloc(harq_bytes); // TODO free
              uci_pdu_format2->harq.harq_crc = 0; // ??
              int i = 0;
              for (; i < harq_bytes - 1; i++) {
                uci_pdu_format2->harq.harq_payload[i] = decodedPayload & 255;
                LOG_D(PHY, "[DLSCH/PDSCH/PUCCH2] %d.%d HARQ payload (%d) = %d\n", frame, slot, i, uci_pdu->harq.harq_payload[i]);
                decodedPayload >>= 8;
              }
              int bit_left = pucch_pdu->n_harq - ((harq_bytes - 1) << 3);
              uci_pdu_format2->harq.harq_payload[i] = decodedPayload & ((1 << bit_left) - 1);
              decodedPayload >>= pucch_pdu->n_harq;
            }
            if (pucch_pdu->sr_flag > 0) {
              uci_pdu_format2->pduBitmap |= 1;
              uci_pdu_format2->sr.sr_bit_len = 1;
              uci_pdu_format2->sr.sr_payload = malloc(1);
              uci_pdu_format2->sr.sr_payload[0] = decodedPayload&1;
              decodedPayload = decodedPayload >> 1;
            }
            if (pucch_pdu->bit_len_csi_part1>0) {
                uci_pdu_format2->pduBitmap|=4;
                uci_pdu_format2->csi_part1.csi_part1_bit_len=pucch_pdu->bit_len_csi_part1;
                int csi_part1_bytes=pucch_pdu->bit_len_csi_part1>>3;
                if ((pucch_pdu->bit_len_csi_part1&7) > 0) csi_part1_bytes++;
                uci_pdu_format2->csi_part1.csi_part1_payload = (uint8_t*)malloc(csi_part1_bytes);
                uci_pdu_format2->csi_part1.csi_part1_crc = 0; // ???
                int i=0;
                for (;i<csi_part1_bytes-1;i++) {
                  uci_pdu_format2->csi_part1.csi_part1_payload[i] = decodedPayload & 255;
                  decodedPayload>>=8;
                }
                int bit_left = pucch_pdu->bit_len_csi_part1-((csi_part1_bytes-1)<<3);
                uci_pdu_format2->csi_part1.csi_part1_payload[i] = decodedPayload & ((1 << bit_left) - 1);
                decodedPayload = pucch_pdu->bit_len_csi_part1 < 64 ? decodedPayload >> bit_left : 0;
              }
              
              if (pucch_pdu->bit_len_csi_part2>0) {
                uci_pdu_format2->pduBitmap|=8;
              }

          break;
          default:
            AssertFatal(1 == 0, "Only PUCCH formats 0 and 2 are currently supported\n");
      }

      uci_ind->sfn = mac->frame;
      uci_ind->slot = mac->slot;

      release_ul_config(ulcfg_pdu, true);
      break;
    }
    case FAPI_NR_UL_CONFIG_TYPE_PUSCH:
    {
      nfapi_nr_ue_pusch_pdu_t *pdu = &ulcfg_pdu->pusch_config_pdu;
      LOG_D(MAC_UE, "Send ULSCH with pdu len %d\n", pdu->tx_request_body.pdu_length);
      
      ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUType = NR_MODEL_MAC_RX_IND_PDU;
      ul_model_req->ul_req_body[ul_model_req->nPDUs].PDUSize = sizeof(nfapi_nr_rx_data_pdu_t);
      nfapi_nr_rx_data_pdu_t *rx = &ul_model_req->ul_req_body[ul_model_req->nPDUs].rx_ind;
      ++ul_model_req->nPDUs;
      nr_mac_ue_d2_ul_tb(mac);   /* D2: счётчик UL TB (env SIM_D2_DBG) */

      rx->handle = 0; // not used?
      rx->harq_id = pdu->pusch_data.harq_process_id;
      rx->rnti = pdu->rnti;
      rx->pdu_length = pdu->tx_request_body.pdu_length;
      /* Копируем payload в кучу: fapiTxPdu указывает на стековый буфер
       * nr_ue_ul_scheduler, который протухнет до момента доставки через
       * задержанный NTN-канал. Освободит mac_gnb_rx_tick после обработки. */
      if (rx->pdu_length > 0 && pdu->tx_request_body.fapiTxPdu) {
        if (rx->pdu_length > MAX_ULSCH_PAYLOAD_BYTES) {
          LOG_E(MAC_UE, "PUSCH payload %d > max %d\n", rx->pdu_length, MAX_ULSCH_PAYLOAD_BYTES);
          exit(1);
        }
        uint8_t *payload_copy = malloc(rx->pdu_length);
        if (!payload_copy) { LOG_E(MAC_UE, "payload malloc\n"); exit(1); }
        memcpy(payload_copy, pdu->tx_request_body.fapiTxPdu, rx->pdu_length);
        rx->pdu = payload_copy;
      } else {
        rx->pdu = NULL;
        rx->pdu_length = 0;
      }

      /* mac2mac TB loss simulation (UL): проброс текущего BLER/RNG UE в
       * запрос, чтобы решение "потерян ли TB" принял mac_gnb_rx_tick() в
       * момент фактического приёма (там же обновляются counters gNB). RNG
       * передаётся по указателю (персистентное состояние на UE), значение
       * BLER копируется на момент генерации PUSCH. */
      ul_model_req->ul_bler = mac->ul_bler;
      ul_model_req->ul_rng = &mac->ul_drop_rng;

      release_ul_config(ulcfg_pdu, true);
      break;
    }
    default:
      break;
    }

    ulcfg_pdu++;
  }

}

/* NR_UL_IND_t is ~516 KB (the UCI sub-struct dominates). It used to be
 * zero-initialised on the stack for every UL PDU of every slot (~3 × 516 KB
 * per tick, ≈17 % of the whole run). It is now a per-thread scratch that is
 * zeroed once; each indication resets only the "there is an indication"
 * counters, because the handlers dispatch on exactly those
 * (rach_ind.number_of_pdus / rx_ind.number_of_pdus / crc_ind.number_crcs /
 * uci_ind.num_ucis / srs_ind.number_of_pdus) and rx/crc are cleared by
 * handle_nr_ulsch() itself after use. */
static _Thread_local NR_UL_IND_t g_ul_ind_scratch;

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
    /* Reused scratch instead of a 516 KB stack object per PDU: reset only the
     * dispatch counters (see g_ul_ind_scratch above). */
    NR_UL_IND_t *UL_INFO = &g_ul_ind_scratch;
    UL_INFO->module_id = gNB->id;
    /* Мульти-CC: CC берём из UL-запроса (модель пометила его обслуживающим CC
     * UE: nr_model_ul_stamp_cc). Раньше было жёстко 0. */
    UL_INFO->CC_id = (ul_req->CC_id < gNB->num_cc) ? ul_req->CC_id : 0;
    UL_INFO->frame = gNB->rx_frame;
    UL_INFO->slot = gNB->rx_slot;
    UL_INFO->rach_ind.number_of_pdus = 0;
    UL_INFO->rx_ind.number_of_pdus = 0;
    UL_INFO->crc_ind.number_crcs = 0;
    UL_INFO->uci_ind.num_ucis = 0;
    UL_INFO->srs_ind.number_of_pdus = 0;

    switch (ul_req->ul_req_body[pdu].PDUType)
    {
    case NR_MODEL_MAC_PRACH_PDU:
      nfapi_nr_prach_indication_pdu_t *prach = &ul_req->ul_req_body[pdu].prach_pdu;
      if (prach->num_preamble > 0) {
        LOG_I(MAC_gNB, "Got prach with preamble idx %d\n", prach->preamble_list[0].preamble_index);
        UL_INFO->rach_ind.pdu_list = UL_INFO->prach_pdu_indication_list;
        nfapi_nr_rach_indication_t *rach_ind = &UL_INFO->rach_ind;
        rach_ind->sfn = gNB->rx_frame;
        rach_ind->slot = gNB->rx_slot;
        rach_ind->number_of_pdus = 0;

        nfapi_nr_prach_indication_pdu_t *ind = rach_ind->pdu_list + rach_ind->number_of_pdus;
        ind->phy_cell_id = prach->phy_cell_id;
        ind->symbol_index = prach->symbol_index;
        ind->slot_index = prach->slot_index;
        ind->ro_frame = prach->ro_frame;
        ind->freq_index = prach->freq_index;
        ind->avg_rssi = 0xff;
        ind->avg_snr = 0xff; // invalid for now

        ind->num_preamble = 1;
        ind->preamble_list[0].preamble_index = prach->preamble_list[0].preamble_index;
        ind->preamble_list[0].timing_advance = 0;
        ind->preamble_list[0].preamble_pwr = 0xffffffff;
        /* NTN: per-UE one-way задержка (слоты) — модель выставила её в
         * cellSpecificKoffset_slots перед доставкой этого UL. */
        ind->one_way_slots = gNB->cellSpecificKoffset_slots / 2;  /* one-way = RTT/2 */
        rach_ind->number_of_pdus++;
        // rach_ind->slot = prach_start_slot;
        NR_UL_indication(gNB, UL_INFO);
      }
      break;
    
    case NR_MODEL_MAC_RX_IND_PDU: {
      nfapi_nr_rx_data_pdu_t *rx_ind = &ul_req->ul_req_body[pdu].rx_ind;
      UL_INFO->rx_ind.number_of_pdus = 1;
      UL_INFO->rx_ind.pdu_list = UL_INFO->rx_pdu_list;
      /* The stack reads rx_ind.sfn/slot for nr_rx_sdu(); the old code passed
       * the values of a freshly zeroed struct, so keep them zero explicitly. */
      UL_INFO->rx_ind.sfn = 0;
      UL_INFO->rx_ind.slot = 0;
      UL_INFO->crc_ind.crc_list = UL_INFO->crc_pdu_list;
      UL_INFO->crc_ind.sfn = 0;
      UL_INFO->crc_ind.slot = 0;

      nfapi_nr_rx_data_pdu_t *rx = &UL_INFO->rx_ind.pdu_list[0];

      memcpy(rx, rx_ind, sizeof(*rx));
      /* Payload живёт в куче (см. mac_ue_tx_tick): указатель валиден после
       * доставки через задержанный NTN-канал. Освобождаем после обработки,
       * стек gNB не удерживает ссылку за пределами NR_UL_indication. */
      uint8_t *payload_to_free = rx->pdu;

      /* mac2mac TB loss simulation (UL): PDU доставляется всегда, но при
       * "потере" TB (случайное число < текущий UL BLER, переданный из
       * mac_ue_tx_tick) выставляем tb_crc_status=1 - штатный CRC-fail путь
       * (см. NR_PHY_INTERFACE/NR_IF_Module.c: при crc->tb_crc_status != 0
       * в rx_sdu передаётся NULL вместо rx->pdu), корректно триггерящий
       * NACK/ретрансмиссию HARQ на стороне gNB.
       * Local/both (ul_rng != NULL): решение по-прежнему здесь, бит-в-бит как
       * раньше. Split (DESIGN_zmq_split.md §4): RNG/BLER остались на UE,
       * gNB получает готовый флаг tb_lost в самом PDU. */
      const bool tb_lost = (ul_req->ul_rng != NULL)
                               ? tb_is_lost(ul_req->ul_rng, ul_req->ul_bler)
                               : (ul_req->ul_req_body[pdu].tb_lost != 0);

      NR_UE_info_t *UE = find_nr_UE(&gNB->UE_info, rx->rnti);
      if (UE) {
        gNB->counters.ue_stats[UE->uid].ul_nof_bler_total_blocks++;
        if (tb_lost)
          gNB->counters.ue_stats[UE->uid].ul_nof_bler_error_blocks++;
      }
      if (tb_lost) {
        LOG_D(MAC_gNB, "[%d.%d] UL TB dropped (CRC fail, BLER=%.4f) rnti 0x%x harq %d\n",
              gNB->rx_frame, gNB->rx_slot, ul_req->ul_bler, rx->rnti, rx->harq_id);
      }

      UL_INFO->crc_ind.number_crcs = 1;
      nfapi_nr_crc_t *crc = &UL_INFO->crc_ind.crc_list[0];
      crc->rnti = rx->rnti;
      crc->harq_id = rx->harq_id;
      crc->tb_crc_status = tb_lost ? 1 : 0; // 0 == ok, 1 == CRC error
      crc->timing_advance = 0;
      crc->ul_cqi = 0;
      crc->rssi = 0xff;
      NR_UL_indication(gNB, UL_INFO);
      free(payload_to_free);
      break;
    }
    case NR_MODEL_MAC_UCI_IND_PDU: {
      nfapi_nr_uci_indication_t *uci_ind = &ul_req->ul_req_body[pdu].uci_ind;
      memcpy(&UL_INFO->uci_ind, uci_ind, sizeof(UL_INFO->uci_ind));
      NR_UL_indication(gNB, UL_INFO);
      break;
    }
  
    default:
      LOG_W(MAC_gNB, "Got unknown pdu type %d\n", ul_req->ul_req_body[pdu].PDUType);
      break;
    }
  }
}


/* Статистика по гистограмме задержки доставки RLC SDU.
 *   n        — число замеров (включая вышедшие за диапазон гистограммы);
 *   avg_us   — среднее; при clip_pct > 0 это НИЖНЯЯ оценка (замеры за
 *              диапазоном посчитаны по верхней границе);
 *   p95_us   — 95-й процентиль в пределах диапазона (при clip_pct > 0 может
 *              быть верхней границей — тогда ориентироваться на clip_pct);
 *   clip_pct — доля замеров, чья задержка >= верхней границы гистограммы. */
typedef struct {
  uint64_t n;
  double   avg_us;
  double   p95_us;
  double   clip_pct;
} rlc_delay_stats_t;

/* Статистика по разности двух гистограмм (поэлементно cur - prev с клампом в 0).
 * prev == NULL — накопленная статистика «от нуля». cur_overflow/prev_overflow —
 * счётчики замеров за диапазоном (подмножество последнего бина), вычитаются
 * так же; поэтому n учитывает и их (они уже входят в последний бин). */
static void rlc_delay_stats_diff(const uint64_t *cur, const uint64_t *prev,
                                 uint64_t cur_overflow, uint64_t prev_overflow,
                                 rlc_delay_stats_t *out)
{
  uint64_t n = 0;
  double wsum = 0.0;
  for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++) {
    const uint64_t h = prev ? (cur[b] >= prev[b] ? cur[b] - prev[b] : 0) : cur[b];
    n += h;
    wsum += (double)h * ((double)b + 0.5) * NR_RLC_SDU_DELAY_HIST_BIN_US;
  }
  const uint64_t ov = (cur_overflow >= prev_overflow)
                          ? cur_overflow - prev_overflow : 0;

  out->n        = n;
  out->avg_us   = n ? wsum / (double)n : 0.0;
  out->clip_pct = n ? 100.0 * (double)ov / (double)n : 0.0;
  out->p95_us   = 0.0;
  if (n) {
    const uint64_t threshold = (95 * n + 99) / 100; /* ceil(0.95 * N) */
    uint64_t cum = 0;
    for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++) {
      const uint64_t h = prev ? (cur[b] >= prev[b] ? cur[b] - prev[b] : 0) : cur[b];
      cum += h;
      if (cum >= threshold) {
        out->p95_us = (double)b * NR_RLC_SDU_DELAY_HIST_BIN_US;
        break;
      }
    }
  }
}

/* Суммирует гистограммы задержки всех RLC-сущностей одного UE.
 * hist_out — вызывающий буфер на NR_RLC_SDU_DELAY_HIST_BINS элементов.
 * Возвращает суммарный счётчик замеров за диапазоном гистограммы. */
static uint64_t ue_rlc_delay_hist_fill(const nr_rlc_t *rlc, uint64_t *hist_out)
{
  memset(hist_out, 0, sizeof(uint64_t) * NR_RLC_SDU_DELAY_HIST_BINS);
  if (!rlc)
    return 0;
  uint64_t overflow = 0;
  nr_rlc_entity_t *entities[MAX_SRBS_PER_INST + MAX_DRBS_PER_INST];
  int n = 0;
  for (int i = 0; i < MAX_SRBS_PER_INST; i++)
    entities[n++] = rlc->srb[i];
  for (int i = 0; i < MAX_DRBS_PER_INST; i++)
    entities[n++] = rlc->drb[i];
  for (int i = 0; i < n; i++) {
    const nr_rlc_entity_t *e = entities[i];
    if (!e)
      continue;
    for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++)
      hist_out[b] += e->txsdu_delay_hist[b];
    overflow += e->txsdu_delay_overflow;
  }
  return overflow;
}

/* Суммы компонент задержки RLC AM по всем сущностям UE (мкс + счётчики):
 * [0/1] poll -> STATUS (цикл обратной связи), [2/3] ожидание запрета STATUS
 * (t-StatusProhibit), [4/5] время жизни дырки (t-Reassembly). Оконные средние
 * считаются как дельта к снимку предыдущей печати (см. print_gnb_counters_table).
 * Нужны для сверки (8)-(9) с симуляцией: tools/compare_traffic_modes.py. */
static void ue_rlc_delay_components(const nr_rlc_t *rlc, uint64_t out[6])
{
  memset(out, 0, sizeof(uint64_t) * 6);
  if (rlc == NULL)
    return;
  nr_rlc_entity_t *entities[MAX_SRBS_PER_INST + MAX_DRBS_PER_INST];
  int n = 0;
  for (int i = 0; i < MAX_SRBS_PER_INST; i++)
    entities[n++] = rlc->srb[i];
  for (int i = 0; i < MAX_DRBS_PER_INST; i++)
    entities[n++] = rlc->drb[i];
  for (int i = 0; i < n; i++) {
    const nr_rlc_entity_t *e = entities[i];
    if (e == NULL)
      continue;
    out[0] += e->acc_poll_status_us;
    out[1] += e->acc_poll_status_n;
    out[2] += e->acc_status_wait_us;
    out[3] += e->acc_status_wait_n;
    out[4] += e->acc_reasm_wait_us;
    out[5] += e->acc_reasm_wait_n;
  }
}

/* Дельта накопленного счётчика за окно отчёта. Возвращает 0, если счётчик
 * уменьшился (например, UE с накопленной статистикой ушёл из connected list
 * либо его counters перенесены в persistent-счётчики gNB), чтобы не получить
 * отрицательные дельты и выбросы в rate/share-метриках. */
static inline uint64_t nr_mac_win_delta(uint64_t cur, uint64_t prev)
{
  return cur >= prev ? cur - prev : 0;
}

/* Форматирование ячейки таймера для [AM timer adaptation]:
 * динамика включена -> "cur->tgt(legal) [min..max]", где tgt — цель по RTT до
 * квантования, legal — она же, квантованная к значениям TS 38.331 и
 * ограниченная диапазоном (то, что реально может быть поставлено);
 * '*' после legal = цель законна, но гистерезис не дал её применить;
 * диапазон "n/a" = таймер не адаптируется; tgt "-" = пересчёта ещё не было.
 * Динамика выключена -> "cur (static)". */
static void am_timer_cell(char *buf, size_t buflen, int cur_ms, double tgt_ms,
                          int legal_ms, bool blocked, int mn, int mx, bool dynamic)
{
  char cur[12], legal[12];
  if (cur_ms < 0)
    snprintf(cur, sizeof(cur), "inf");   /* t-StatusProhibit = infinity */
  else
    snprintf(cur, sizeof(cur), "%d", cur_ms);
  if (legal_ms < 0)
    snprintf(legal, sizeof(legal), "inf");
  else
    snprintf(legal, sizeof(legal), "%d", legal_ms);
  if (!dynamic) {
    snprintf(buf, buflen, "%s (static)", cur);
    return;
  }
  char range[20];
  if (mn >= 0 && mx >= 0)
    snprintf(range, sizeof(range), "%d..%d", mn, mx);
  else
    snprintf(range, sizeof(range), "n/a");
  if (tgt_ms >= 0.0)
    snprintf(buf, buflen, "%s->%.1f(%s)%s [%s]", cur, tgt_ms, legal,
             blocked ? "*" : "", range);
  else
    snprintf(buf, buflen, "%s->- [%s]", cur, range);
}

/* Печатает одну строку [AM timer adaptation] для AM-сущности; для не-AM
 * (например SRB0 = TM) не печатает ничего. */
static void am_timer_row(uint32_t rnti, const char *rb, int rb_index,
                         const nr_rlc_entity_t *entity)
{
  nr_rlc_am_timer_state_t st;
  if (!nr_rlc_am_get_timer_state(entity, &st))
    return;
  char reasm[40], poll[40], sp[40], rtt[16], rb_name[8], dyn[4];
  am_timer_cell(reasm, sizeof(reasm), st.cur_reasm_ms,
                st.have_rtt ? st.target_reasm_ms : -1.0, st.legal_reasm_ms,
                st.blocked_reasm, st.range_reasm_min, st.range_reasm_max, st.dynamic);
  am_timer_cell(poll, sizeof(poll), st.cur_poll_ms,
                st.have_rtt ? st.target_poll_ms : -1.0, st.legal_poll_ms,
                st.blocked_poll, st.range_poll_min, st.range_poll_max, st.dynamic);
  am_timer_cell(sp, sizeof(sp), st.cur_sp_ms,
                st.have_rtt ? st.target_sp_ms : -1.0, st.legal_sp_ms,
                st.blocked_sp, st.range_sp_min, st.range_sp_max, st.dynamic);
  if (st.have_rtt)
    snprintf(rtt, sizeof(rtt), "%.2f", st.rtt_ms);
  else
    snprintf(rtt, sizeof(rtt), "-");
  /* Источник RTT: off — адаптация выключена; eph — эфемериды (модель);
   * mea — измерение RLC-уровнем (poll -> STATUS). */
  if (!st.dynamic)
    snprintf(dyn, sizeof(dyn), "off");
  else if (st.rtt_source == RLC_RTT_SRC_MEASURED)
    snprintf(dyn, sizeof(dyn), "mea");
  else
    snprintf(dyn, sizeof(dyn), "eph");
  snprintf(rb_name, sizeof(rb_name), "%s%d", rb, rb_index);
  LOG_I(NR_MAC, "| %6u | %-4s | %-3s | %6s | %-20s | %-20s | %-20s | %6u |\n",
        rnti, rb_name, dyn, rtt, reasm, poll, sp,
        st.reconfigs);
}

/* Печатает текущие RLC AM таймеры и цели, посчитанные из RTT (динамическая
 * адаптация). Нужна, чтобы видеть, что именно адаптация пытается поставить и
 * почему таймер не меняется (гистерезис / диапазон не задан / квантование).
 * Цели пересчитываются с периодом Tupd = 1 с, поэтому могут отставать от
 * текущего RTT не более чем на секунду. */
static void print_gnb_am_timer_table(nr_mac_gnb_t *gNB)
{
  /* Сначала проверяем, есть ли AM-сущности, чтобы не печатать пустую таблицу,
   * и запоминаем коэффициенты адаптации (одинаковые для всех сущностей одного
   * конфига) для строки с уравнениями.
   * Имя переменной итератора отличается от второго прохода (макрос UE_iterator
   * объявляет переменную в текущей области видимости). */
  int am_count = 0;
  bool dyn_seen = false;
  nr_rlc_am_timer_state_t dyn_first = {0};
  UE_iterator(gNB->UE_info.connected_ue_list, CNT_UE) {
    const nr_rlc_t *rlc = CNT_UE->rlc_inst;
    if (!rlc)
      continue;
    for (int i = 0; i < MAX_SRBS_PER_INST; i++) {
      nr_rlc_am_timer_state_t st;
      if (!nr_rlc_am_get_timer_state(rlc->srb[i], &st))
        continue;
      am_count++;
      if (st.dynamic && !dyn_seen) {
        dyn_first = st;
        dyn_seen = true;
      }
    }
    for (int i = 0; i < MAX_DRBS_PER_INST; i++) {
      nr_rlc_am_timer_state_t st;
      if (!nr_rlc_am_get_timer_state(rlc->drb[i], &st))
        continue;
      am_count++;
      if (st.dynamic && !dyn_seen) {
        dyn_first = st;
        dyn_seen = true;
      }
    }
  }
  if (!am_count)
    return;

  LOG_I(NR_MAC,
      "\n[AM timer adaptation] cur->tgt(legal) [min..max] ms; dyn: off/eph/mea, \"*\" = held, \"n/a\" = not adapted\n"
      "+--------+------+-----+--------+----------------------+----------------------+----------------------+--------+\n"
      "| UE     | RB   | dyn | RTT ms | t-Reassembly         | t-PollRetx           | t-StatusProhib       | reconf |\n"
      "+--------+------+-----+--------+----------------------+----------------------+----------------------+--------+\n");

  /* Коэффициенты и сами формулы адаптации — чтобы tgt/legal из таблицы можно
   * было проверить вручную. Печатаем, только если адаптация где-то включена. */
  if (dyn_seen) {
    LOG_I(NR_MAC,
        "[AM timer adaptation] alpha=%.2f delta_PR=%.1f ms delta_RA=%.1f ms "
        "RTT_src=%s RTT_off=%.1f ms quantum=%.1f ms\n"
        "  t_StatusProhibit = clamp(alpha*RTT, min, max); "
        "t_PollRetransmit = clamp(RTT + t_StatusProhibit + delta_PR, min, max); "
        "t_Reassembly = clamp(RTT + delta_RA, min, max)\n",
        dyn_first.alpha, dyn_first.delta_pr_ms, dyn_first.delta_ra_ms,
        dyn_first.rtt_source == RLC_RTT_SRC_MEASURED ? "measured" : "ephemeris",
        dyn_first.rtt_offset_ms, dyn_first.quantum_ms);
  }

  UE_iterator(gNB->UE_info.connected_ue_list, AM_UE) {
    const nr_rlc_t *rlc = AM_UE->rlc_inst;
    if (!rlc)
      continue;
    for (int i = 0; i < MAX_SRBS_PER_INST; i++)
      am_timer_row(AM_UE->rnti, "SRB", i, rlc->srb[i]);
    for (int i = 0; i < MAX_DRBS_PER_INST; i++)
      am_timer_row(AM_UE->rnti, "DRB", i, rlc->drb[i]);
  }
  LOG_I(NR_MAC, "+--------+------+-----+--------+----------------------+----------------------+----------------------+--------+\n");
}

/* ============================================================================
 * NTN: требуемое число HARQ-процессов и эффективность их использования
 * ----------------------------------------------------------------------------
 *   N_HARQ,req(ε) = ceil( (RTT(ε) + T_proc) / T_slot ) + K1
 *   n_HARQ(ε)     = min{ 1, N_HARQ,max / N_HARQ,req(ε) }
 *
 *   RTT(ε) — round-trip задержка распространения для текущего угла места ε
 *            (= 2·d(ε)/c). Per-UE значение публикует модель в
 *            counters.ue_stats[uid].beam_rtt_ms (src/sim/model.c);
 *   T_slot — длительность слота текущей нумералогии (= 10/numb_slots_frame мс);
 *   T_proc — время обработки UE+gNB в MAC/HARQ-цикле (мс), макрос
 *            NR_MAC_HARQ_T_PROC_MS — независимая от RLC величина (у RLC-таймеров
 *            «процессинг» из формул убран, там только Δ_PR/Δ_RA, см.
 *            stack/rlc_nr/rlc_config.h);
 *   K1     — минимальное смещение HARQ-фидбека (PDSCH→PUCCH), слотов.
 *            По умолчанию 6 (= minRXTXTIME в сценариях: dl_DataToUL_ACK
 *            строится как {minRXTXTIME .. minRXTXTIME+7});
 *   N_HARQ,max — число HARQ-процессов UE (num_dlharq в сценариях = 32).
 *
 * Смысл: HARQ-процесс занят от передачи PDSCH до прихода фидбека, т.е.
 * ~RTT + K1 слотов. Если доступных процессов (N_HARQ,max) меньше требуемого
 * числа, планировщик часть времени не может выдать новую передачу и линк
 * «простаивает» → n_HARQ(ε) < 1 есть доля времени «безостановочной» передачи.
 * Печатается в таблице [UE radio quality + RLC delay] в
 * print_gnb_counters_table() вместе с углом места и BLER.
 * ========================================================================== */
#define NR_MAC_HARQ_N_MAX      32    /* N_HARQ,max (num_dlharq)        */
#define NR_MAC_HARQ_K1_SLOTS   6     /* K1: минимальное PDSCH→HARQ-feedback, слотов */
#define NR_MAC_HARQ_T_PROC_MS  1.0   /* T_proc: время обработки UE+gNB, мс */

void print_gnb_counters_table(nr_mac_gnb_t *gNB) {
    LOG_I(NR_MAC, "[gNB counters] frame %d slot %d\n"
      "+----------------------------------+-----------------+\n"
      "| Scheduling                       | Value           |\n"
      "+----------------------------------+-----------------+\n"
      "| SSB scheduled                    | %15llu |\n"
      "| PDCCH SIB1 scheduled             | %15llu |\n"
      "| PDSCH SIB1 scheduled             | %15llu |\n"
      "| PDCCH other SIBs scheduled       | %15llu |\n"
      "| PDSCH other SIBs scheduled       | %15llu |\n"
      "| PDCCH other scheduled            | %15llu |\n"
      "| PDSCH other scheduled            | %15llu |\n"
      "+----------------------------------+-----------------+\n"
      "| Uplink                           | Value           |\n"
      "+----------------------------------+-----------------+\n"
      "| PRACH scheduled                  | %15llu |\n"
      "| PRACH received                   | %15llu |\n"
      "| PUSCH scheduled                  | %15llu |\n"
      "| PUSCH ACK received               | %15llu |\n"
      "| PUSCH NACK received              | %15llu |\n"
      "| PUCCH received                   | %15llu |\n"
      "+----------------------------------+-----------------+\n"
      "| HARQ                             | Value           |\n"
      "+----------------------------------+-----------------+\n"
      "| Successful                       | %15llu |\n"
      "| Failed                           | %15llu |\n"
      "| Connected UEs                    | %15llu |\n"
      "+----------------------------------+-----------------+\n",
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

  /* Длина окна отчёта (окно = интервал между печатями, обычно 1 c сим. времени).
   * Нужна уже для заголовков таблиц, поэтому считаем её здесь; дельты
   * rate/share-метрик — в блоке «Окно 1 c» ниже.
   * elapsed_slots — монотонный счётчик слотов TX (SFN tx_frame периодически
   * сбрасывается в 0, из-за чего раньше были выбросы). */
  const uint64_t elapsed_slots = gNB->tx_slot_abs;
  const uint64_t win_slots = nr_mac_win_delta(elapsed_slots, gNB->counters.rlc_win_prev_slot);
  const double win_ms = gNB->frame_structure.numb_slots_frame > 0
                            ? 10.0 * (double)win_slots / gNB->frame_structure.numb_slots_frame
                            : 0.0;
  const double win_s = win_ms / 1000.0;

  /* mac2mac TB/slot loss simulation (SINR/BLER): per-UE DL/UL table.
   * E[D]/D95 — за окно отчёта (дельта per-UE гистограмм задержки), а не
   * накопленные: накопленное среднее зависит от длительности прогона и не
   * годится для сравнения UE/сценариев. clip % — доля SDU с задержкой за
   * верхней границей гистограммы (тогда E[D] — нижняя оценка).
   * Колонки NTN HARQ (RTT/N_HARQ,req/n_HARQ) — см. блок «NTN: требуемое число
   * HARQ-процессов» выше: N_HARQ,req(ε) считается по текущему RTT(ε) этого UE
   * (публикует модель: beam_rtt_ms = 2·d(ε)/c), n_HARQ(ε) — эффективность
   * использования HARQ-процессов (1.0 = процессов хватает, < 1 = линк
   * простаивает в ожидании фидбека).
   * Колонки BLER DL / chBLER DL / MCS DL — чтобы одну строку можно было
   * использовать для оценки BLER: BLER DL измеряется по HARQ-фидбеку (при
   * disable_harq его нет и он 0), chBLER DL даёт BLER канальной модели для MCS,
   * которым реально передаёт планировщик (адаптивным при adaptive_mcs_dl=true
   * либо фиксированным при adaptive_mcs_dl=false — например QPSK). */
  const double t_slot_ms = gNB->frame_structure.numb_slots_frame > 0
                               ? 10.0 / (double)gNB->frame_structure.numb_slots_frame
                               : 1.0;
  const double harq_t_proc_ms = NR_MAC_HARQ_T_PROC_MS;
  const int    k1_slots  = NR_MAC_HARQ_K1_SLOTS;
  const int    n_harq_max = NR_MAC_HARQ_N_MAX;

  LOG_I(NR_MAC,
      "\n[UE radio quality + RLC delay] (SDU delay over %u ms window; histogram 0..%u ms)\n"
      "  N_HARQ,req = ceil((RTT + T_proc)/T_slot) + K1; n_HARQ = min{1, N_HARQ,max/N_HARQ,req}\n"
      "  T_slot = %.4f ms  T_proc = %.2f ms  K1 = %d slots  N_HARQ,max = %d\n"
      "+--------+----------+---------+---------+----------+---------+--------+------------+--------+-----------+-------+------------+------------+--------+--------------+-----------------+----------------+\n"
      "| UE ID  | Elev deg | SINR DL | BLER DL | SINR UL  | BLER UL | RTT ms | N_HARQ,req | n_HARQ | chBLER DL | MCS DL| E[D] us    | D95 us     | clip %% | poll->STATUS |   wait STATUS   |    hole t-RA   |\n"
      "+--------+----------+---------+---------+----------+---------+--------+------------+--------+-----------+-------+------------+------------+--------+--------------+-----------------+----------------+\n",
      (unsigned)(win_ms > 0.0 ? (unsigned)(win_ms + 0.5) : 0u),
      (unsigned)(NR_RLC_SDU_DELAY_HIST_MAX_US / 1000),
      t_slot_ms, harq_t_proc_ms, k1_slots, n_harq_max);
  UE_iterator(gNB->UE_info.connected_ue_list, UE) {
    const uint32_t uid = UE->uid;
    if (uid >= MAX_MOBILES_PER_GNB)
      continue;
    const typeof(gNB->counters.ue_stats[0]) *s = &gNB->counters.ue_stats[uid];
    const double bler_dl = s->nof_bler_total_blocks
        ? (double)s->nof_bler_error_blocks / (double)s->nof_bler_total_blocks
        : 0.0;
    const double bler_ul = s->ul_nof_bler_total_blocks
        ? (double)s->ul_nof_bler_error_blocks / (double)s->ul_nof_bler_total_blocks
        : 0.0;
    /* N_HARQ,req(ε) = ceil((RTT(ε) + T_proc)/T_slot) + K1; n_HARQ(ε) =
     * min{1, N_HARQ,max/N_HARQ,req(ε)}. RTT(ε) — round-trip задержка
     * распространения этого UE (мс), T_slot — длительность слота (мс). */
    const double rtt_ms = s->beam_rtt_ms;
    const int n_harq_req = (int)ceil((rtt_ms + harq_t_proc_ms) / t_slot_ms) + k1_slots;
    const double n_harq = n_harq_req > 0
                              ? fmin(1.0, (double)n_harq_max / (double)n_harq_req)
                              : 1.0;
    /* per-UE агрегат гистограмм + окно (дельта к снимку предыдущей печати) */
    uint64_t ue_hist[NR_RLC_SDU_DELAY_HIST_BINS];
    const uint64_t ue_ov = ue_rlc_delay_hist_fill(UE->rlc_inst, ue_hist);
    rlc_delay_stats_t ue_delay;
    rlc_delay_stats_diff(ue_hist,
                         gNB->counters.ue_stats[uid].rlc_win_prev_delay_hist,
                         ue_ov,
                         gNB->counters.ue_stats[uid].rlc_win_prev_delay_overflow,
                         &ue_delay);
    memcpy(gNB->counters.ue_stats[uid].rlc_win_prev_delay_hist, ue_hist,
           sizeof(ue_hist));
    gNB->counters.ue_stats[uid].rlc_win_prev_delay_overflow = ue_ov;
    /* Оконные средние компонент задержки RLC AM (poll->STATUS, ожидание
     * запрета STATUS, время жизни дырки t-Reassembly), мс. -1 = замеров
     * в окне не было. Нужны для сверки аналитической модели (analit_model.txt)
     * с симуляцией: tools/compare_traffic_modes.py. */
    uint64_t comp[6];
    ue_rlc_delay_components(UE->rlc_inst, comp);
    typeof(gNB->counters.ue_stats[0]) *srw = &gNB->counters.ue_stats[uid];
    double comp_ms[3];
    for (int ci = 0; ci < 3; ci++) {
      const uint64_t dn = comp[2 * ci + 1] - srw->rlc_win_prev_comp_n[ci];
      const uint64_t ds = comp[2 * ci] - srw->rlc_win_prev_comp_us[ci];
      comp_ms[ci] = dn ? (double)ds / 1000.0 / (double)dn : -1.0;
      srw->rlc_win_prev_comp_us[ci] = comp[2 * ci];
      srw->rlc_win_prev_comp_n[ci]  = comp[2 * ci + 1];
    }
    LOG_I(NR_MAC, "| %6u | %8.2f | %7.2f | %7.3f | %7.2f | %7.3f | %6.2f | %10d | %6.3f | %9.3f | %5d | %10.2f | %10.2f | %6.2f | %12.2f | %15.2f | %14.2f |\n",
          UE->rnti, s->beam_elev_deg, s->last_sinr_db, bler_dl, s->ul_last_sinr_db, bler_ul,
          rtt_ms, n_harq_req, n_harq,
          UE->UE_sched_ctrl.channel_bler_dl, (int)UE->UE_sched_ctrl.last_mcs_dl,
          ue_delay.avg_us, ue_delay.p95_us, ue_delay.clip_pct,
          comp_ms[0], comp_ms[1], comp_ms[2]);
  }
  LOG_I(NR_MAC, "+--------+----------+---------+---------+----------+---------+--------+------------+--------+-----------+-------+------------+------------+--------+--------------+-----------------+----------------+\n");

  /* --- SDM: многолучевая геометрия и межлучевые помехи ---------------------
   * Печатается, только когда SDM включён в конфиге (beam_config.sdm.mode = 1
   * И >= 2 лучей). Значения — на текущий слот, публикует их модель
   * (src/sim/model.c, nr_model_sdm_slot_update). Колонки:
   *   C/N      — линк-бюджет без помех (относительно теплового шума);
   *   C/I      — отношение сигнал/межлучевая помеха (120 => помех нет);
   *   I/N      — суммарная межлучевая помеха, дБ при шуме 0 дБ (-120 => нет);
   *   UL C/I   — то же для UL (помехи по обратной диаграмме приёма);
   *   N_int    — сколько соседних лучей внесли вклад в I/N;
   *   N_UE     — активных UE на обслуживающем луче (делят его ресурс);
   *   A(θ)     — диаграмма своего луча к UE, дБ (<= 0);
   *   sw       — число смен луча по SSB-RSRP в модели SDM (гистерезис
   *              beam_hyst_db) за прогон. Выбор модели «советующий»: он идёт в
   *              метрики и в помехи, но в стек MAC (UE_beam_index) не пишется —
   *              иначе SSB-логика MAC и модель переключали бы UE каждый слот;
   *   столбец beam — обслуживающий луч по выбору модели (не обязательно
   *              равен UE_beam_index стека MAC).
   * Ниже — занятость лучей в слоте: act_dl — доля занятых PRB (источник
   * помех), act_ul — по выданным UL-грантам, ue — активных UE на луче. */
  if (gNB->mac_config && gNB->mac_config->sdm.mode == 1 &&
      gNB->mac_config->beam_num >= 2) {
    const int n_sdm_beams = gNB->mac_config->beam_num <= MAX_NUM_BEAM_PERIODS
                                ? gNB->mac_config->beam_num : MAX_NUM_BEAM_PERIODS;
    LOG_I(NR_MAC,
        "\n[SDM: multi-beam interference] beams=%d (per-slot; C/I=120 dB, I/N=-120 dB = no interference)\n"
        "+--------+------+---------+---------+---------+---------+-------+------+---------+------+\n"
        "| UE ID  | beam | C/N dB  | C/I dB  | I/N dB  | UL C/I  | N_int | N_UE | A(th)dB |  sw  |\n"
        "+--------+------+---------+---------+---------+---------+-------+------+---------+------+\n",
        n_sdm_beams);
    UE_iterator(gNB->UE_info.connected_ue_list, UE) {
      const uint32_t uid = UE->uid;
      if (uid >= MAX_MOBILES_PER_GNB)
        continue;
      const typeof(gNB->counters.ue_stats[0]) *ss = &gNB->counters.ue_stats[uid];
      LOG_I(NR_MAC,
          "| %6u | %4u | %7.2f | %7.2f | %7.2f | %7.2f | %5u | %4.0f | %7.2f | %4llu |\n",
          UE->rnti, (unsigned)ss->beam_idx, ss->beam_cn_db, ss->beam_ci_db,
          ss->beam_inter_db, ss->beam_ul_ci_db, (unsigned)ss->beam_n_interf,
          ss->beam_n_ue, ss->beam_rolloff_db,
          (unsigned long long)ss->beam_switches);
    }
    LOG_I(NR_MAC, "+--------+------+---------+---------+---------+---------+-------+------+---------+------+\n");
    for (int b = 0; b < n_sdm_beams; b++)
      LOG_I(NR_MAC, "  beam%d: act_dl=%.3f act_ul=%.3f ue=%u\n",
            b, gNB->beam_activity_dl[b], gNB->beam_activity_ul[b],
            (unsigned)gNB->beam_ue_count[b]);
  }

  uint64_t dl_rbs = 0;
  uint64_t ul_rbs = 0;
  uint64_t dl_retx_rbs = 0;
  uint64_t ul_retx_rbs = 0;
    uint64_t poll_expiries = 0;
  /* Число реально отправленных AM poll'ов (data PDU с P=1). Каждый такой poll
   * (пере)запускает t-PollRetransmit, поэтому это верхняя граница частоты
   * срабатываний таймера — без неё метрика «t-PollRetransmit rate» читается
   * как будто она обязана равняться 1/t_poll_retransmit. */
  uint64_t poll_pkts = 0;
  uint64_t window_stall_ms = 0;
  uint64_t window_near_stall_ms = 0;
  uint64_t window_util_sum = 0;
  uint64_t window_observed_ms = 0;
  uint64_t window_stall_events = 0;
  uint32_t window_max_dist = 0;
  uint32_t window_size_sn = 0;
  uint64_t status_ul_bytes = 0;
  /* Разложение TX-ресурса (DL) и индекс Джейна. */
  uint64_t tx_total_bytes = 0;
  uint64_t tx_retx_bytes_total = 0;
  uint64_t tx_status_bytes = 0;
  uint64_t useful_retx_bytes = 0;
  uint64_t false_retx_bytes = 0;
  uint64_t timer_reconfig_count = 0;
  /* t-Reassembly / незакрытые дыры (см. nr_rlc_statistics_t). */
  uint64_t t_reassembly_expiries = gNB->counters.rlc_t_reassembly_expiries;
  uint64_t t_reassembly_with_hole = gNB->counters.rlc_t_reassembly_expiry_with_hole;
  uint64_t t_reassembly_holes = gNB->counters.rlc_t_reassembly_holes;
  uint32_t t_reassembly_retry_max = gNB->counters.rlc_t_reassembly_hole_retry_max;
  uint64_t t_reassembly_hole_open_ms = gNB->counters.rlc_t_reassembly_hole_open_ms;
  double jain_sum_d = 0.0;
  double jain_sq_sum_d = 0.0;
  uint32_t jain_n = 0;
  /* Start with the gNB-level persistent counter that has accumulated
   * rlf_events from UEs already released due to RLF (their RLC entities
   * are gone from connected_ue_list, so they can't be summed per-UE). */
  uint64_t rlf_events = gNB->counters.rlf_events;
  /* Стартуем метрики окна SN с persistent-счётчиков gNB (UE, релизнутые по RLF,
   * уже не видны в connected_ue_list). */
  window_stall_ms      += gNB->counters.rlc_window_stall_ms;
  window_near_stall_ms += gNB->counters.rlc_window_near_stall_ms;
  window_util_sum      += gNB->counters.rlc_window_util_sum;
  window_observed_ms   += gNB->counters.rlc_window_observed_ms;
  window_stall_events  += gNB->counters.rlc_window_stall_events;
  poll_pkts            += gNB->counters.rlc_poll_pkts;
  if (gNB->counters.rlc_window_max_dist > window_max_dist)
    window_max_dist = gNB->counters.rlc_window_max_dist;
  /* Гистограмма задержки доставки RLC SDU, агрегированная по всем сущностям
   * всех подключённых UE. delay_hist — снимок «на сейчас»: из него считаем
   * накопленные E[D]/D95, а из дельты к rlc_win_prev_delay_hist — оконные
   * (за последний интервал отчёта). delay_overflow — замеры за диапазоном. */
  uint64_t delay_hist[NR_RLC_SDU_DELAY_HIST_BINS] = {0};
  uint64_t delay_overflow = 0;
  /* Гистограмма MAC Scheduling Delay, агрегированная по всем сущностям всех
   * подключённых UE: время от прихода SDU в RLC/MAC до выделения гранта. */
  uint64_t sched_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS] = {0};
  uint64_t sched_delay_overflow = 0;
  UE_iterator(gNB->UE_info.connected_ue_list, RLC_UE) {
    dl_rbs += RLC_UE->mac_stats.dl.total_rbs;
    ul_rbs += RLC_UE->mac_stats.ul.total_rbs;
    dl_retx_rbs += RLC_UE->mac_stats.dl.total_rbs_retx;
    ul_retx_rbs += RLC_UE->mac_stats.ul.total_rbs_retx;
    const double thr = (double)RLC_UE->mac_stats.dl.total_bytes;
    jain_sum_d += thr;
    jain_sq_sum_d += thr * thr;
    jain_n++;
    if (!RLC_UE->rlc_inst)
      continue;

    nr_rlc_entity_t *entities[MAX_SRBS_PER_INST + MAX_DRBS_PER_INST];
    int entity_count = 0;
    for (int i = 0; i < MAX_SRBS_PER_INST; i++)
      entities[entity_count++] = RLC_UE->rlc_inst->srb[i];
    for (int i = 0; i < MAX_DRBS_PER_INST; i++)
      entities[entity_count++] = RLC_UE->rlc_inst->drb[i];
    for (int i = 0; i < entity_count; i++) {
      const nr_rlc_entity_t *entity = entities[i];
      if (!entity)
        continue;
      const nr_rlc_statistics_t *s = &entity->stats;
      poll_expiries += s->t_poll_retransmit_expiries;
      poll_pkts += s->txpdu_poll_pkts;
      window_stall_ms += s->window_stall_ms;
      window_near_stall_ms += s->window_near_stall_ms;
      window_util_sum += s->window_util_sum;
      window_observed_ms += s->window_observed_ms;
      window_stall_events += s->window_stall_events;
      if (s->window_max_dist > window_max_dist)
        window_max_dist = s->window_max_dist;
      if (s->window_size > window_size_sn)
        window_size_sn = s->window_size;
      status_ul_bytes += s->rxpdu_status_bytes;
      rlf_events += s->rlf_events;
      tx_total_bytes += s->txpdu_bytes;
      tx_retx_bytes_total += s->txpdu_retx_bytes;
      tx_status_bytes += s->txpdu_status_bytes;
      useful_retx_bytes += s->txpdu_useful_retx_bytes;
      false_retx_bytes += s->txpdu_false_retx_bytes;
      timer_reconfig_count += s->timer_reconfig_count;
      t_reassembly_expiries += s->t_reassembly_expiries;
      t_reassembly_with_hole += s->t_reassembly_expiry_with_hole;
      t_reassembly_holes += s->t_reassembly_holes;
      t_reassembly_hole_open_ms += s->t_reassembly_hole_open_ms;
      if (s->t_reassembly_hole_retry_max > t_reassembly_retry_max)
        t_reassembly_retry_max = s->t_reassembly_hole_retry_max;
      for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++)
        delay_hist[b] += entity->txsdu_delay_hist[b];
      delay_overflow += entity->txsdu_delay_overflow;
      for (int b = 0; b < NR_RLC_SDU_DELAY_HIST_BINS; b++)
        sched_delay_hist[b] += entity->txsdu_sched_delay_hist[b];
      sched_delay_overflow += entity->txsdu_sched_delay_overflow;
      /* txsdu_first_delay_hist (задержка доступа UL) заполняется
       * только UE-сторонними сущностями (источник UL-трафика — UE-стек),
       * поэтому здесь он не агрегируется. См. model.c, строка [UL access]. */
    }
  }

  /* --- Окно 1 c для rate/share-метрик отчёта ---------------------------------
   * print_gnb_counters_table() вызывается раз в 100 кадров (= 1 c сим. времени),
   * поэтому дельты сумм к предыдущей печати дают среднее именно за последнюю
   * секунду. Абсолютные накопленные значения (bytes), максимумы и счётчики
   * событий остаются кумулятивными за прогон. Длину окна (elapsed_slots,
   * win_slots, win_ms, win_s) считаем в начале функции — она нужна заголовкам.
   * -------------------------------------------------------------------------- */
  const uint64_t win_dl_rbs      = nr_mac_win_delta(dl_rbs, gNB->counters.rlc_win_prev_dl_rbs);
  const uint64_t win_ul_rbs      = nr_mac_win_delta(ul_rbs, gNB->counters.rlc_win_prev_ul_rbs);
  const uint64_t win_dl_retx_rbs = nr_mac_win_delta(dl_retx_rbs, gNB->counters.rlc_win_prev_dl_retx_rbs);
  const uint64_t win_ul_retx_rbs = nr_mac_win_delta(ul_retx_rbs, gNB->counters.rlc_win_prev_ul_retx_rbs);
  const uint64_t win_tx_bytes    = nr_mac_win_delta(tx_total_bytes, gNB->counters.rlc_win_prev_tx_bytes);
  const uint64_t win_retx_bytes  = nr_mac_win_delta(tx_retx_bytes_total, gNB->counters.rlc_win_prev_retx_bytes);
  const uint64_t win_status_bytes = nr_mac_win_delta(tx_status_bytes, gNB->counters.rlc_win_prev_status_bytes);
  const uint64_t win_useful_retx = nr_mac_win_delta(useful_retx_bytes, gNB->counters.rlc_win_prev_useful_retx_bytes);
  const uint64_t win_false_retx  = nr_mac_win_delta(false_retx_bytes, gNB->counters.rlc_win_prev_false_retx_bytes);
  const uint64_t win_poll_exp    = nr_mac_win_delta(poll_expiries, gNB->counters.rlc_win_prev_poll_expiries);
  const uint64_t win_poll_pkts   = nr_mac_win_delta(poll_pkts, gNB->counters.rlc_win_prev_poll_pkts);
  const uint64_t win_stall_ms    = nr_mac_win_delta(window_stall_ms, gNB->counters.rlc_win_prev_window_stall_ms);
  const uint64_t win_near_stall_ms = nr_mac_win_delta(window_near_stall_ms, gNB->counters.rlc_win_prev_window_near_stall_ms);
  const uint64_t win_util_sum    = nr_mac_win_delta(window_util_sum, gNB->counters.rlc_win_prev_window_util_sum);
  const uint64_t win_observed_ms = nr_mac_win_delta(window_observed_ms, gNB->counters.rlc_win_prev_window_observed_ms);
  const uint64_t win_reasm_exp   = nr_mac_win_delta(t_reassembly_expiries, gNB->counters.rlc_win_prev_t_reassembly_expiries);
  const uint64_t win_reasm_hole  = nr_mac_win_delta(t_reassembly_with_hole, gNB->counters.rlc_win_prev_t_reassembly_expiry_with_hole);
  const uint64_t win_retx_status = win_retx_bytes + win_status_bytes;
  const uint64_t win_new_data    = win_tx_bytes >= win_retx_status ? win_tx_bytes - win_retx_status : 0;
  const uint64_t dl_prbs_per_slot = gNB->mac_config ? gNB->mac_config->scc.dl_carrierBandwidth : MAX_BWP_SIZE;
  const uint64_t ul_prbs_per_slot = gNB->mac_config ? gNB->mac_config->scc.ul_carrierBandwidth : MAX_BWP_SIZE;
  const double dl_util = win_slots && dl_prbs_per_slot
                           ? (double)win_dl_rbs / ((double)win_slots * dl_prbs_per_slot) : 0.0;
  const double ul_util = win_slots && ul_prbs_per_slot
                           ? (double)win_ul_rbs / ((double)win_slots * ul_prbs_per_slot) : 0.0;

  /* --- Мульти-CC: утилизация по КАЖДОЙ соте (окно = те же win_slots) -------
   * Нормируем на полосу PRB ИМЕННО этой соты, поэтому при N независимых
   * несущих сумма per-CC утилизаций = N × (нагрузка на несущую): это и есть
   * «независимая per-CC утилизация» (сравни с глобальным dl_util выше, который
   * делит суммарные RB всех CC на полосу CC0). */
  double cc_dl_util[NFAPI_CC_MAX] = {0};
  double cc_ul_util[NFAPI_CC_MAX] = {0};
  uint64_t cc_dl_win[NFAPI_CC_MAX] = {0};
  uint64_t cc_ul_win[NFAPI_CC_MAX] = {0};
  const int num_cc_cfg = (gNB->num_cc > 0 && gNB->num_cc <= NFAPI_CC_MAX) ? gNB->num_cc : 1;
  /* При B>C на один CC приходится несколько лучей, и cc_*_rbs суммирует их
   * PRB. Чтобы утилизация оставалась долей (≤1), нормируем на число
   * одновременных лучей этого CC. Для beam hopping лучи делят время, поэтому
   * множитель 1; для B<=C — тоже 1. */
  const int beam_num_cfg = gNB->mac_config ? gNB->mac_config->beam_num : 1;
  const bool parallel_beams = gNB->mac_config && gNB->beam_info.one_map_per_beam &&
                              !gNB->mac_config->beam_hopping_mode;
  for (int cc = 0; cc < num_cc_cfg; cc++) {
    int beams_for_cc = 1;
    if (parallel_beams) {
      beams_for_cc = 0;
      for (int b = 0; b < beam_num_cfg; b++)
        if (beam_to_cc(gNB, b) == cc)
          beams_for_cc++;
      if (beams_for_cc < 1)
        beams_for_cc = 1;
    }
    cc_dl_win[cc] = nr_mac_win_delta(gNB->counters.cc_dl_rbs[cc],
                                     gNB->counters.cc_win_prev_dl_rbs[cc]);
    cc_ul_win[cc] = nr_mac_win_delta(gNB->counters.cc_ul_rbs[cc],
                                     gNB->counters.cc_win_prev_ul_rbs[cc]);
    const NR_ServingCellConfigCommon_t *scc_cc =
        gNB->common_channels[cc].ServingCellConfigCommon;
    const uint64_t dl_bw = (scc_cc && scc_cc->downlinkConfigCommon &&
                            scc_cc->downlinkConfigCommon->frequencyInfoDL &&
                            scc_cc->downlinkConfigCommon->frequencyInfoDL->scs_SpecificCarrierList.list.count > 0)
                               ? scc_cc->downlinkConfigCommon->frequencyInfoDL
                                     ->scs_SpecificCarrierList.list.array[0]->carrierBandwidth
                               : dl_prbs_per_slot;
    const uint64_t ul_bw = (scc_cc && scc_cc->uplinkConfigCommon &&
                            scc_cc->uplinkConfigCommon->frequencyInfoUL &&
                            scc_cc->uplinkConfigCommon->frequencyInfoUL->scs_SpecificCarrierList.list.count > 0)
                               ? scc_cc->uplinkConfigCommon->frequencyInfoUL
                                     ->scs_SpecificCarrierList.list.array[0]->carrierBandwidth
                               : ul_prbs_per_slot;
    cc_dl_util[cc] = (win_slots && dl_bw)
                         ? (double)cc_dl_win[cc] /
                               ((double)win_slots * (double)dl_bw * (double)beams_for_cc)
                         : 0.0;
    cc_ul_util[cc] = (win_slots && ul_bw)
                         ? (double)cc_ul_win[cc] /
                               ((double)win_slots * (double)ul_bw * (double)beams_for_cc)
                         : 0.0;
  }
  gNB->counters.cc_win_prev_slot = gNB->tx_slot_abs;
  for (int cc = 0; cc < NFAPI_CC_MAX; cc++) {
    gNB->counters.cc_win_prev_dl_rbs[cc] = gNB->counters.cc_dl_rbs[cc];
    gNB->counters.cc_win_prev_ul_rbs[cc] = gNB->counters.cc_ul_rbs[cc];
  }
  if (num_cc_cfg > 1) {
    LOG_I(NR_MAC, "\n[Per-CC utilization] window %u ms; each CC has its own carrier (independent)\n"
                  "+------+---------+---------+------------+------------+\n"
                  "| CC   | PRB DL  | PRB UL  |  DL util   |  UL util   |\n"
                  "+------+---------+---------+------------+------------+\n",
          (unsigned)(win_ms > 0.0 ? (unsigned)(win_ms + 0.5) : 0u));
    for (int cc = 0; cc < num_cc_cfg; cc++)
      LOG_I(NR_MAC, "| CC%-2d | %7llu | %7llu | %10.4f | %10.4f |\n",
            cc, (unsigned long long)cc_dl_win[cc], (unsigned long long)cc_ul_win[cc],
            cc_dl_util[cc], cc_ul_util[cc]);
    LOG_I(NR_MAC, "+------+---------+---------+------------+------------+\n");
  }
  const uint64_t total_retx_rbs = win_dl_retx_rbs + win_ul_retx_rbs;
  const uint64_t total_rbs = win_dl_rbs + win_ul_rbs;
  const double retx_share = total_rbs ? (double)total_retx_rbs / total_rbs : 0.0;
  
  /* Метрики окна SN за окно 1 c. Нормируем на суммарное наблюдаемое время за
   * окно (Σ dt по всем сущностям), поэтому значения ограничены 100% и не зависят
   * от числа RB (раньше делили на gNB elapsed_ms, что давало >100%). */
  const double window_stall_pct = win_observed_ms
      ? 100.0 * (double)win_stall_ms / (double)win_observed_ms : 0.0;
  const double window_near_stall_pct = win_observed_ms
      ? 100.0 * (double)win_near_stall_ms / (double)win_observed_ms : 0.0;
  const double window_avg_occ = (win_observed_ms && window_size_sn)
      ? 100.0 * (double)win_util_sum /
            ((double)window_size_sn * (double)win_observed_ms) : 0.0;
  const double window_max_occ = window_size_sn
      ? 100.0 * (double)window_max_dist / (double)window_size_sn : 0.0;

  /* E[D] и 95-й процентиль задержки доставки RLC SDU: и за окно отчёта
   * (дельты гистограммы — именно эти значения годятся для сравнения
   * сценариев), и накопленные за прогон (для справки). clip % показывает,
   * какая доля замеров ушла за верхнюю границу гистограммы. */
  rlc_delay_stats_t delay_win, delay_cum;
  rlc_delay_stats_diff(delay_hist, NULL, delay_overflow, 0, &delay_cum);
  rlc_delay_stats_diff(delay_hist, gNB->counters.rlc_win_prev_delay_hist,
                       delay_overflow, gNB->counters.rlc_win_prev_delay_overflow,
                       &delay_win);

  /* MAC Scheduling Delay (приход SDU -> выделение гранта MAC-планировщиком):
   * оконная (за последний интервал отчёта) и накопленная статистика. */
  rlc_delay_stats_t sched_delay_win, sched_delay_cum;
  rlc_delay_stats_diff(sched_delay_hist, NULL, sched_delay_overflow, 0, &sched_delay_cum);
  rlc_delay_stats_diff(sched_delay_hist, gNB->counters.rlc_win_prev_sched_delay_hist,
                       sched_delay_overflow, gNB->counters.rlc_win_prev_sched_delay_overflow,
                       &sched_delay_win);

  /* Задержка доступа UL (первый пакет всплеска -> первый грант): кумулятивная
   * статистика. Это прямая измеряемая оценка «рукопожатия» «данные -> грант»
   * в NTN: при пустом буфере UE обязан сначала попросить ресурс (SR/BSR), что
   * стоит порядка RTT. Сравнение legacy vs. проактивного минимального гранта
   * в модели опирается именно на этот замер. */
  /* Задержка доступа UL (D_first) считается и печатается НА СТОРОНЕ UE —
   * в model.c (`[UL access]`): источник UL-трафика живёт в UE-стеке, а
   * gNB-сторонние RLC-сущности своих UL-гистограмм не заполняют. Здесь
   * агрегировать нечего, поэтому ни объявления first_delay_hist, ни суммы по
   * нему больше нет (раньше в отчёт попадали вечные нули, см. также
   * примечание в цикле агрегации выше). */
  /* Накопленное (за прогон) разложение TX-трафика (DL): печатается в байтах.
   * txpdu_bytes включает и повторы, и STATUS. */
  const uint64_t retx_status = tx_retx_bytes_total + tx_status_bytes;
  const uint64_t new_data_bytes = tx_total_bytes >= retx_status
      ? tx_total_bytes - retx_status : 0;

  /* То же разложение, но за окно 1 c — по скорости [Мбит/с] и в долях:
   * total = new data + retx + STATUS, поэтому new_data + STATUS + retx = 100%
   * (useful/false retx — вложенные доли внутри retx, в 100% отдельно не входят). */
  const double tx_total_mbps = win_ms > 0.0
      ? ((double)win_tx_bytes * 8.0) / (win_ms * 1000.0) : 0.0;
  const double status_share_total = win_tx_bytes
      ? 100.0 * (double)win_status_bytes / (double)win_tx_bytes : 0.0;
  const double retx_share_total = win_tx_bytes
      ? 100.0 * (double)win_retx_bytes / (double)win_tx_bytes : 0.0;
  const double useful_retx_share_total = win_tx_bytes
      ? 100.0 * (double)win_useful_retx / (double)win_tx_bytes : 0.0;
  const double false_retx_share_total = win_tx_bytes
      ? 100.0 * (double)win_false_retx / (double)win_tx_bytes : 0.0;
  /* Доли полезных (по NACK) и ложных (по t-PollRetransmit) повторов внутри
   * повторов за окно 1 c. */
  const double useful_retx_share = win_retx_bytes
      ? (double)win_useful_retx / (double)win_retx_bytes : 0.0;
  const double false_retx_share = win_retx_bytes
      ? (double)win_false_retx / (double)win_retx_bytes : 0.0;
  /* Разложение скорости за окно 1 c: total = new data + retx + STATUS. */
  const double new_data_mbps = win_ms > 0.0
      ? ((double)win_new_data * 8.0) / (win_ms * 1000.0) : 0.0;
  const double retx_mbps = win_ms > 0.0
      ? ((double)win_retx_bytes * 8.0) / (win_ms * 1000.0) : 0.0;
  const double status_mbps = win_ms > 0.0
      ? ((double)win_status_bytes * 8.0) / (win_ms * 1000.0) : 0.0;
  const double new_data_share_total = win_tx_bytes
      ? 100.0 * (double)win_new_data / (double)win_tx_bytes : 0.0;

  /* Индекс Джейна по накопленной DL-пропускной способности UE (за прогон). */
  const double jain = jain_n > 0 && jain_sum_d > 0.0
      ? (jain_sum_d * jain_sum_d) / ((double)jain_n * jain_sq_sum_d) : 0.0;

  // Интенсивность срабатываний t-PollRetransmit за окно 1 c [1/с]
  const double poll_rate = win_s > 0.0 ? ((double)win_poll_exp / win_s) : 0.0;
  /* Интенсивность отправки poll'ов за окно [1/с] — это и есть частота
   * (пере)запусков t-PollRetransmit, т.е. физический предел для poll_rate. */
  const double poll_sent_rate = win_s > 0.0 ? ((double)win_poll_pkts / win_s) : 0.0;
  /* Доля poll'ов окна, которые закончились истечением таймера (не были сняты
   * пришедшим STATUS). 100% => STATUS не приходит вовсе, 0% => таймер всегда
   * снимается/перезапускается раньше истечения. */
  const double poll_expiry_share = win_poll_pkts
      ? 100.0 * (double)win_poll_exp / (double)win_poll_pkts : 0.0;

  LOG_I(NR_MAC,
      "\n[RLC counters] all connected UEs"
      " (rate/share & window SN = last %u ms window; bytes/totals/maxima = cumulative)\n",
      (unsigned)(win_ms > 0.0 ? (unsigned)(win_ms + 0.5) : 0u));
  LOG_I(NR_MAC,
      "+----------------------------------+-----------------+\n"
      "| Metric                           | Value           |\n"
      "+----------------------------------+-----------------+\n"
      "| DL resource utilization          | %15.4f |\n"
      "| UL resource utilization          | %15.4f |\n"
      "| Retransmission resource rho      | %15.4f |\n"
      "| Useful retx share (of retx)      | %15.4f |\n"
      "| False retx share (of retx)       | %15.4f |\n"
      "| TX new data bytes (DL)           | %15llu |\n"
      "| TX useful retx bytes (DL)        | %15llu |\n"
      "| TX false retx bytes (DL)         | %15llu |\n"
      "| TX STATUS PDU bytes (DL)         | %15llu |\n"
      "| RLC TX throughput (DL) [Mbps]    | %15.4f |\n"
      "| New data rate (DL) [Mbps]        | %15.4f |\n"
      "| Retx rate (DL) [Mbps]            | %15.4f |\n"
      "| STATUS rate (DL) [Mbps]          | %15.4f |\n"
      "| New data share (of total TX) [%%] | %15.4f |\n"
      "| STATUS share (of total TX) [%%]   | %15.4f |\n"
      "| Retx share (of total TX) [%%]     | %15.4f |\n"
      "| Useful retx share (of total) [%%] | %15.4f |\n"
      "| False retx share (of total) [%%]  | %15.4f |\n"
      "| Jain fairness index (DL)         | %15.4f |\n"
      "| AM timer reconfigurations        | %15llu |\n"
      "| t-PollRetransmit expiries (total)| %15llu |\n"
      "| t-PollRetransmit rate [1/s]      | %15.4f |\n"
      "| AM RLC polls sent (total)        | %15llu |\n"
      "| AM RLC polls sent rate [1/s]     | %15.4f |\n"
      "| t-Poll expiries per poll [%%]     | %15.4f |\n"
      "| TX window stall share [%%]        | %15.4f |\n"
      "| TX window near-stall share [%%]   | %15.4f |\n"
      "| TX window avg occupancy [%%]      | %15.4f |\n"
      "| TX window max occupancy [%%]      | %15.4f |\n"
      "| TX window max dist (SN)          | %15u |\n"
      "| TX window size (SN)              | %15u |\n"
      "| TX window stall episodes         | %15llu |\n"
      "| STATUS PDU bytes received in UL  | %15llu |\n"
      "| RLF events (max RLC retx)        | %15llu |\n"
      "+----------------------------------+-----------------+\n",
        dl_util, ul_util, retx_share,
        useful_retx_share, false_retx_share,
        (unsigned long long)new_data_bytes,
        (unsigned long long)useful_retx_bytes,
        (unsigned long long)false_retx_bytes,
        (unsigned long long)tx_status_bytes,
        tx_total_mbps, new_data_mbps, retx_mbps, status_mbps,
        new_data_share_total, status_share_total, retx_share_total,
        useful_retx_share_total, false_retx_share_total,
        jain,
        (unsigned long long)timer_reconfig_count,
        (unsigned long long)poll_expiries, poll_rate,
        (unsigned long long)poll_pkts, poll_sent_rate, poll_expiry_share,
        window_stall_pct,
        window_near_stall_pct, window_avg_occ, window_max_occ,
        window_max_dist, window_size_sn,
        (unsigned long long)window_stall_events,
        (unsigned long long)status_ul_bytes, (unsigned long long)rlf_events);

  /* --- Метрики планировщика по каждому UE (отдельной таблицей) --------------
   * Scheduling Opportunity Gap — интервал между последовательными фактическими
   * DL-грантами UE (простой ресурса «для этого UE»); SR->grant — задержка от
   * приёма SR до выдачи UL-гранта; «потери DL-гранта» — доля выданного TBS, не
   * заполненная данными (паддинг/недозагрузка). */
  if (jain_n > 0) {
    LOG_I(NR_MAC,
          "\n[MAC scheduler KPI] per UE: opp_gap, SR->grant, DL grant waste, newDL\n"
          "newDL = dl_useful_bytes delta / window (new data, no retx)\n"
          "+------+---------+---------+---------+---------+---------+---------+"
          "---------+---------+\n"
          "| UE   | opp_gap | opp_gap | opp_gap | SR->gr  | SR->gr  | DL grant|"
          " DL grant|  newDL  |\n"
          "|      | mean us | max us  | samples | mean us | max us  | waste %% |"
          " samples |  Mbps   |\n"
          "+------+---------+---------+---------+---------+---------+---------+"
          "---------+---------+\n");
    UE_iterator(gNB->UE_info.connected_ue_list, KPI_UE) {
      __typeof__(gNB->counters.ue_stats[0]) *uc =
          &gNB->counters.ue_stats[KPI_UE->uid];
      const double opp_mean = uc->sched_opportunity_gap_count
                                  ? (double)uc->total_sched_opportunity_gap_us /
                                        (double)uc->sched_opportunity_gap_count
                                  : 0.0;
      /* SR->grant: знаменатель — nof_sr_served (число SR, закрытых грантом), а
       * не nof_sr_received: UE повторяет SR до гранта, поэтому деление на число
       * принятых реакций занижало бы среднее в число повторов. Тайминг ведётся
       * от первого необслуженного SR (gNB_scheduler_uci.c). */
      const double sr_mean = uc->nof_sr_served
                                 ? (double)uc->total_sr_to_grant_delay_us /
                                       (double)uc->nof_sr_served
                                 : 0.0;
      const double waste = uc->dl_granted_bytes
                               ? 100.0 * (1.0 - (double)uc->dl_useful_bytes /
                                                    (double)uc->dl_granted_bytes)
                               : 0.0;
      /* newDL: полезные новые данные за окно, Мбит/с (без повторов). */
      const uint64_t useful_now = uc->dl_useful_bytes;
      const uint64_t useful_d = (useful_now >= uc->kpi_dl_useful_prev)
                                    ? (useful_now - uc->kpi_dl_useful_prev) : 0;
      uc->kpi_dl_useful_prev = useful_now;
      const double newdl_mbps = (win_ms > 0.0)
                                    ? (double)useful_d * 8.0 / (win_ms * 1000.0) : 0.0;
      LOG_I(NR_MAC, "| %04x | %7.2f | %7u | %7llu | %7.2f | %7llu | %7.2f | %8llu | %7.2f |\n",
            KPI_UE->rnti, opp_mean,
            (unsigned)uc->sched_opportunity_gap_max_us,
            (unsigned long long)uc->sched_opportunity_gap_count,
            sr_mean,
            (unsigned long long)uc->sr_to_grant_delay_max_us,
            waste,
            (unsigned long long)uc->dl_grant_count,
            newdl_mbps);
    }
    LOG_I(NR_MAC, "+------+---------+---------+---------+---------+---------+---------+---------+---------+\n");
  }

  /* --- t-Reassembly и незакрытые «дыры» (отдельной таблицей) ----------------
   * Дыра = пропуск SN: приёмник не смог сдвинуть окно сборки, NACK/STATUS
   * повторяется, а выдача последующих SDU ждёт. Метрики нужны, чтобы отделить
   * «слишком малый t-Reassembly» (много повторных истечений на одну дыру —
   * NACK-шторм) от «слишком большого» (истечений мало, но растёт E[D]).
   * Вынесено из [RLC counters] из-за лимита LOG_MSG_MAX = 2048 байт на запись. */
  LOG_I(NR_MAC,
      "\n[RLC t-Reassembly holes] sum over all AM entities of connected UEs; "
      "1000 ms window; 'win' = per window, 'cum' = per run\n"
      "+----------------------------------+-----------------+\n"
      "| Metric                           | Value           |\n"
      "+----------------------------------+-----------------+\n"
      "| t-Reassembly expiries (cum)      | %15llu |\n"
      "| t-Reassembly expiries (win) 1/s  | %15llu |\n"
      "| expiries w/ unresolved hole (cum)| %15llu |\n"
      "| expiries w/ unresolved hole (win)| %15llu |\n"
      "| hole retry share (win) [%%]       | %15.2f |\n"
      "| holes needing retry (cum)        | %15llu |\n"
      "| max retries for one hole (cum)   | %15u |\n"
      "| mean hole lifetime (cum) [ms]    | %15.2f |\n"
      "+----------------------------------+-----------------+\n",
      (unsigned long long)t_reassembly_expiries,
      (unsigned long long)win_reasm_exp,
      (unsigned long long)t_reassembly_with_hole,
      (unsigned long long)win_reasm_hole,
      win_reasm_exp ? 100.0 * (double)win_reasm_hole / (double)win_reasm_exp : 0.0,
      (unsigned long long)t_reassembly_holes,
      t_reassembly_retry_max,
      t_reassembly_holes ? (double)t_reassembly_hole_open_ms / (double)t_reassembly_holes : 0.0);

  /* --- Задержка доставки RLC SDU — отдельной таблицей ------------------------
   * Вынесено из [RLC counters] намеренно: каждая таблица печатается одной
   * записью лога, а LOG_MSG_MAX = 2048 байт — расширенный вариант (>2400 байт)
   * обрезался посреди строки. Здесь печатаются и оконные (годные для сравнения
   * сценариев), и накопленные значения, и доля замеров за верхней границей
   * гистограммы (clip): при clip > 0 E[D] — нижняя оценка. ------------------ */
  LOG_I(NR_MAC,
      "\n[RLC SDU delay] window %u ms; histogram 0..%u ms step %u ms; "
      "clip = share of samples above histogram upper bound\n"
      "+----------------------------------+-----------------+\n"
      "| Metric                           | Value           |\n"
      "+----------------------------------+-----------------+\n"
      "| Avg RLC SDU delay (window) [us]  | %15.2f |\n"
      "| 95th pct RLC SDU delay (window)  | %15.2f |\n"
      "| SDU delivered (window)           | %15llu |\n"
      "| SDU delay clipped (window) [%%]   | %15.2f |\n"
      "| Avg RLC SDU delay (cumulative)   | %15.2f |\n"
      "| 95th pct RLC SDU delay (cumul)   | %15.2f |\n"
      "| SDU delay clipped (cumul) [%%]    | %15.2f |\n"
      "+----------------------------------+-----------------+\n",
      (unsigned)(win_ms > 0.0 ? (unsigned)(win_ms + 0.5) : 0u),
      (unsigned)(NR_RLC_SDU_DELAY_HIST_MAX_US / 1000),
      (unsigned)(NR_RLC_SDU_DELAY_HIST_BIN_US / 1000),
      delay_win.avg_us, delay_win.p95_us, (unsigned long long)delay_win.n,
      delay_win.clip_pct,
      delay_cum.avg_us, delay_cum.p95_us, delay_cum.clip_pct);

  /* --- MAC Scheduling Delay — отдельной таблицей -----------------------------
   * Время от прихода пакета в RLC/MAC до момента, когда MAC-планировщик
   * фактически выделил под него грант (Resource Grant): измеряется в
   * nr_rlc_entity_{am,um,tm}.c (generate_tx_pdu) в момент выдачи RLC data PDU
   * в MAC, т.е. когда грант уже выделен. Как и для задержки доставки SDU,
   * печатаются и оконные (годные для сравнения сценариев), и накопленные
   * значения, и доля замеров за верхней границей гистограммы (clip). --------- */
  LOG_I(NR_MAC,
      "\n[MAC scheduling delay] window %u ms; histogram 0..%u ms step %u ms; "
      "clip = share of samples above histogram upper bound\n"
      "+----------------------------------+-----------------+\n"
      "| Metric                           | Value           |\n"
      "+----------------------------------+-----------------+\n"
      "| MAC Scheduling Delay (win) [us]  | %15.2f |\n"
      "| MAC Sched Delay D95 (win) [us]   | %15.2f |\n"
      "| MAC Sched Delay samples (win)    | %15llu |\n"
      "| MAC Sched Delay clip (win) [%%]   | %15.2f |\n"
      "| MAC Scheduling Delay (cum) [us]  | %15.2f |\n"
      "| MAC Sched Delay D95 (cum) [us]   | %15.2f |\n"
      "| MAC Sched Delay clip (cum) [%%]   | %15.2f |\n"
      "+----------------------------------+-----------------+\n",
      (unsigned)(win_ms > 0.0 ? (unsigned)(win_ms + 0.5) : 0u),
      (unsigned)(NR_RLC_SDU_DELAY_HIST_MAX_US / 1000),
      (unsigned)(NR_RLC_SDU_DELAY_HIST_BIN_US / 1000),
      sched_delay_win.avg_us, sched_delay_win.p95_us,
      (unsigned long long)sched_delay_win.n, sched_delay_win.clip_pct,
      sched_delay_cum.avg_us, sched_delay_cum.p95_us, sched_delay_cum.clip_pct);

  /* Задержка доступа UL (D_first) печатается со стороны UE — см. model.c,
   * строка `[UL access]`: там доступны и UE-стек (источник UL-трафика), и gNB.
   * Здесь, в gNB-отчёте, её печатать нечем: gNB-сторонние RLC-сущности не
   * заполняют UL-гистограммы (был вечный ноль). */

  /* --- Проактивный минимальный UL-грант: счётчики и корректор ---------------
   * Печатается всегда (нули = режим выключен). pro_* считаются в pf_ul
    * (gNB_scheduler_ulsch.c): сколько минимальных грантов выдано, сколько из них
    * несли полезный SDU в целевом PUSCH-слоте и сколько пусты; theta — текущий
    * порог решения (логит), обновляемый по результатам грантов. */
  {
    LOG_I(NR_MAC,
        "\n[UL min-grant] proactive minimum UL grant (0 = off)\n"
        "issued/useful/waste%% (waste over judged grants)\n"
        "+------+---------+---------+---------+---------+---------+---------+---------+\n"
        "| UE   | issued  | useful  | waste %% | judged  | skip_low| theta   | act N01 |\n"
        "+------+---------+---------+---------+---------+---------+---------+---------+\n");
    UE_iterator(gNB->UE_info.connected_ue_list, MG_UE) {
      const NR_UE_sched_ctrl_t *sc = &MG_UE->UE_sched_ctrl;
      const uint64_t judged = sc->pro_grants_useful + sc->pro_grants_waste;
      LOG_I(NR_MAC, "| %04x | %7llu | %7llu | %7.2f | %7llu | %7llu | %7.3f | %7llu |\n",
            MG_UE->rnti,
            (unsigned long long)sc->pro_grants,
            (unsigned long long)sc->pro_grants_useful,
            judged ? 100.0 * (double)sc->pro_grants_waste / (double)judged : 0.0,
            (unsigned long long)judged,
            (unsigned long long)sc->pro_skip_low_p,
            sc->pro_th_theta,
            (unsigned long long)sc->act_N01);
    }
    LOG_I(NR_MAC, "+------+---------+---------+---------+---------+---------+---------+---------+\n");
  }

  /* --- Занятость сетки: данные абонентов против накладных ((33)) -----
   * Единица — PRB-символы; U_grid нормируется на вместимость (slots x PRB x 14)
   * по одному лучу. Смысл метрики: «PRB DL» в отчёте считает только PDSCH
   * абонентов, а накладные (SSB на каждый луч, SIB1/SIB19, PRACH с расширенным
   * окном, PUCCH, SRS) занимают сетку, но в полезную работу не входят. */
  {
    const uint64_t data_ps = nr_mac_ovh_get_data();
    const uint64_t ovh_ps  = nr_mac_ovh_get_overhead();
    /* Занятость по направлениям (данные ∪ накладные внутри направления). */
    const uint64_t tot_dl  = nr_mac_ovh_get_dir_total(1);
    const uint64_t tot_ul  = nr_mac_ovh_get_dir_total(0);
    /* Вместимость сетки ЗА ОКНО: слоты окна x PRB несущей x 14 символов (один
     * луч). счётчики занятости оконные (обнуляются ниже), поэтому и
     * знаменатель обязан быть оконным — с накопленным elapsed_slots проценты
     * «усыхали» бы к нулю с каждым отчётом. */
    const uint64_t cap_ps  = (uint64_t)win_slots * dl_prbs_per_slot * 14ull;
    const double u_grid = cap_ps ? 100.0 * (double)(data_ps + ovh_ps) / (double)cap_ps : 0.0;
    const double u_data = cap_ps ? 100.0 * (double)data_ps / (double)cap_ps : 0.0;
    LOG_I(NR_MAC,
        "\n[Grid occupancy] window %u ms; PRB-symbols; capacity = slots x %d PRB x 14\n"
        "+----------------------------------+-----------------+\n"
        "| Metric                           | Value           |\n"
        "+----------------------------------+-----------------+\n"
        "| U_grid (data+overhead) [%%]       | %15.2f |\n"
        "| U_DL (DL grid) [%%]              | %15.2f |\n"
        "| U_UL (UL grid) [%%]              | %15.2f |\n"
        "| U_data (PDSCH/PUSCH UE) [%%]      | %15.2f |\n"
        "| OVH share of occupied [%%]       | %15.2f |\n"
        "| SSB [%%]                          | %15.2f |\n"
        "| SIB1/SI [%%]                      | %15.2f |\n"
        "| PDCCH [%%]                        | %15.2f |\n"
        "| PUCCH [%%]                        | %15.2f |\n"
        "| PRACH [%%]                        | %15.2f |\n"
        "| SRS [%%]                          | %15.2f |\n"
        "+----------------------------------+-----------------+\n",
        (unsigned)(win_ms > 0.0 ? (unsigned)(win_ms + 0.5) : 0u),
        (int)dl_prbs_per_slot,
        u_grid,
        cap_ps ? 100.0 * (double)tot_dl / (double)cap_ps : 0.0,
        cap_ps ? 100.0 * (double)tot_ul / (double)cap_ps : 0.0,
        u_data,
        (data_ps + ovh_ps) ? 100.0 * (double)ovh_ps / (double)(data_ps + ovh_ps) : 0.0,
        cap_ps ? 100.0 * (double)nr_mac_ovh_get(CHANNEL_SSB) / (double)cap_ps : 0.0,
        cap_ps ? 100.0 * (double)nr_mac_ovh_get(CHANNEL_PDSCH) / (double)cap_ps : 0.0,
        cap_ps ? 100.0 * (double)nr_mac_ovh_get(CHANNEL_PDCCH) / (double)cap_ps : 0.0,
        cap_ps ? 100.0 * (double)nr_mac_ovh_get(CHANNEL_PUCCH) / (double)cap_ps : 0.0,
        cap_ps ? 100.0 * (double)nr_mac_ovh_get(CHANNEL_PRACH) / (double)cap_ps : 0.0,
        /* CSI-RS умышленно НЕ печатается строкой (в сетку стенда не пишется —
         * был бы структурный ноль как метрика, см. Ф5, §8.1), поэтому и
         * аргумента для него в printf нет. Значение всё равно учитывается
         * счётчиком nr_mac_ovh_get(CHANNEL_CSIRS) и входит в OVH-объединение. */
        cap_ps ? 100.0 * (double)nr_mac_ovh_get(CHANNEL_SRS) / (double)cap_ps : 0.0);
    /* Контроль инварианта. U_grid — сумма занятости двух НАПРАВЛЕНИЙ по одной
     * вместимости, поэтому он может превысить 100 % только если DL- и
     * UL-аллокации перекрываются по PRB-символам (FDD-подобный шаблон или
     * неверный TDD-шаблон). Внутри направления перекрытия не удваиваются
     * (см. nr_mac_ovh_add), так что «молча» невозможного числа в отчёте быть
     * не должно — печатаем явное предупреждение. */
    /* Для FDD DL и UL занимают разные полосы: суммарная занятость > 100 %
     * относительно вместимости одного направления — норма, а не признак
     * перекрытия PRB-символов. Предупреждение имеет смысл только для TDD. */
    if (gNB->frame_structure.frame_type == TDD && u_grid > 100.5)
      LOG_W(NR_MAC,
            "[Grid occupancy] U_grid = %.2f %% > 100 %%: DL and UL use the "
            "same PRB symbols (U_DL = %.2f %%, U_UL = %.2f %% with single-direction "
            "capacity) - check TDD pattern/mask reset keys.\n",
            u_grid,
            cap_ps ? 100.0 * (double)tot_dl / (double)cap_ps : 0.0,
            cap_ps ? 100.0 * (double)tot_ul / (double)cap_ps : 0.0);
    /* Начало нового окна: счётчики занятости обнуляем (они оконные). */
    nr_mac_ovh_win_reset();
  }
  print_gnb_am_timer_table(gNB);

  /* Обновляем снимок для окна 1 c (rlc_win_prev_* в gNB->counters): следующая
   * печать посчитает дельты к этим значениям. */
  gNB->counters.rlc_win_prev_slot               = elapsed_slots;
  gNB->counters.rlc_win_prev_dl_rbs             = dl_rbs;
  gNB->counters.rlc_win_prev_ul_rbs             = ul_rbs;
  gNB->counters.rlc_win_prev_dl_retx_rbs        = dl_retx_rbs;
  gNB->counters.rlc_win_prev_ul_retx_rbs        = ul_retx_rbs;
  gNB->counters.rlc_win_prev_tx_bytes           = tx_total_bytes;
  gNB->counters.rlc_win_prev_retx_bytes         = tx_retx_bytes_total;
  gNB->counters.rlc_win_prev_status_bytes       = tx_status_bytes;
  gNB->counters.rlc_win_prev_useful_retx_bytes  = useful_retx_bytes;
  gNB->counters.rlc_win_prev_false_retx_bytes   = false_retx_bytes;
  gNB->counters.rlc_win_prev_poll_expiries      = poll_expiries;
  gNB->counters.rlc_win_prev_poll_pkts          = poll_pkts;
  gNB->counters.rlc_win_prev_window_stall_ms    = window_stall_ms;
  gNB->counters.rlc_win_prev_window_near_stall_ms = window_near_stall_ms;
  gNB->counters.rlc_win_prev_window_util_sum    = window_util_sum;
  gNB->counters.rlc_win_prev_window_observed_ms = window_observed_ms;
  gNB->counters.rlc_win_prev_t_reassembly_expiries = t_reassembly_expiries;
  gNB->counters.rlc_win_prev_t_reassembly_expiry_with_hole = t_reassembly_with_hole;
  memcpy(gNB->counters.rlc_win_prev_delay_hist, delay_hist, sizeof(delay_hist));
  gNB->counters.rlc_win_prev_delay_overflow     = delay_overflow;
  memcpy(gNB->counters.rlc_win_prev_sched_delay_hist, sched_delay_hist,
         sizeof(sched_delay_hist));
  gNB->counters.rlc_win_prev_sched_delay_overflow = sched_delay_overflow;
}

void mac_gnb_tx_tick(nr_mac_gnb_t *gNB, NR_Sched_Rsp_t *sched_info) {

  // LOG_I(MAC_gNB, "mac tx tick\n");
  /* Монотонный счётчик слотов TX. Вызывается ровно один раз за слот, поэтому
   * не зависит от сброса SFN tx_frame (0..1023) и используется как база времени
   * для усреднённых метрик в print_gnb_counters_table(). */
  gNB->tx_slot_abs++;
  sched_info->frame = gNB->tx_frame;
  sched_info->slot = gNB->tx_slot;
  // sched_info->DL_req.dl_tti_request_body.nPDUs = 0;
  // sched_info->TX_req.Number_of_PDUs = 0;
  gNB->resourceGridData.allocation_count = 0;

  // Process RLF callbacks from RLC (max retx) and other MAC maintenance.
  // nr_mac_update_timers() acquires sched_lock internally; it is safe to call
  // here because gnb_rx_tick releases the lock before gnb_tx_tick().
  NR_SCHED_LOCK(&gNB->sched_lock);
  nr_mac_update_timers(gNB, gNB->tx_frame, gNB->tx_slot);
  NR_SCHED_UNLOCK(&gNB->sched_lock);

  // clear_sched info
  gNB_dl_scheduler(gNB, gNB->tx_frame, gNB->tx_slot, sched_info);
  gNB_ul_scheduler(gNB, gNB->rx_frame, gNB->rx_slot, sched_info);

#if ENABLE_GUI
  if (gNB->updateGrid) {
      gNB->updateGrid(gNB, gNB->tx_frame, gNB->tx_slot);
  }
#endif
  /* Отладочный дамп запланированного: по каждому CC (у каждого свой DL_req/TX_req). */
  for (int dbg_cc = 0; dbg_cc < gNB->num_cc; dbg_cc++) {
    nfapi_nr_dl_tti_request_t *DL_req_a = &sched_info->DL_req[dbg_cc];
    nfapi_nr_tx_data_request_t *TX_req_a = &sched_info->TX_req[dbg_cc];
    nfapi_nr_ul_dci_request_t *UL_dci_req_a = &sched_info->UL_dci_req[dbg_cc];
    if (!(TX_req_a->Number_of_PDUs > 0 && TX_req_a->pdu_list[0].num_TLV > 0))
      continue;
    int pdu = 0;
    for (int i = 0; i < DL_req_a->dl_tti_request_body.nPDUs; i++) {
      switch (DL_req_a->dl_tti_request_body.dl_tti_pdu_list[i].PDUType) {
        case NFAPI_NR_DL_TTI_SSB_PDU_TYPE: {
          nfapi_nr_dl_tti_ssb_pdu_rel15_t *ssb_pdu = &DL_req_a->dl_tti_request_body.dl_tti_pdu_list[i].ssb_pdu.ssb_pdu_rel15;
          LOG_D(MAC, "[%d.%d cc%d] Send SSB: PhysCellId=%u, BetaPss=%u, SsbBlockIndex=%u, SsbSubcarrierOffset=%u, "
                      "ssbOffsetPointA=%u, bchPayloadFlag=%u, bchPayload=0x%08X, ssbRsrp=%u\n",
                      DL_req_a->SFN, DL_req_a->Slot, dbg_cc,
                      ssb_pdu->PhysCellId,
                      ssb_pdu->BetaPss,
                      ssb_pdu->SsbBlockIndex,
                      ssb_pdu->SsbSubcarrierOffset,
                      ssb_pdu->ssbOffsetPointA,
                      ssb_pdu->bchPayloadFlag,
                      ssb_pdu->bchPayload,
                      ssb_pdu->ssbRsrp);
          break;
        }
        case NFAPI_NR_DL_TTI_PDCCH_PDU_TYPE: {
          nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu = &DL_req_a->dl_tti_request_body.dl_tti_pdu_list[i].pdcch_pdu.pdcch_pdu_rel15;
          LOG_D(MAC, "[%d.%d cc%d] Send PDCCH: rnti 0x%x, symb %d:%d, CCE/%d L/%d, len %d, payload 0x%lx\n", 
                          DL_req_a->SFN, DL_req_a->Slot, dbg_cc,
                          pdcch_pdu->dci_pdu->RNTI,
                          pdcch_pdu->StartSymbolIndex, pdcch_pdu->DurationSymbols - 1,
                          pdcch_pdu->dci_pdu->CceIndex, pdcch_pdu->dci_pdu->AggregationLevel,
                          pdcch_pdu->dci_pdu->PayloadSizeBits,
                          *(unsigned long long *)pdcch_pdu->dci_pdu->Payload);
          break;
        }
        case NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE: {
          nfapi_nr_dl_tti_pdsch_pdu_rel15_t *pdsch_pdu = &DL_req_a->dl_tti_request_body.dl_tti_pdu_list[i].pdsch_pdu.pdsch_pdu_rel15;
          LOG_D(MAC, "[%d.%d cc%d] Send PDSCH: rnti 0x%x, rbs %d:%d, symb %d:%d mcs %d, TBS %d bytes\n", 
                          DL_req_a->SFN, DL_req_a->Slot, dbg_cc,
                          pdsch_pdu->rnti,
                          pdsch_pdu->rbStart, pdsch_pdu->rbSize,
                          pdsch_pdu->StartSymbolIndex, pdsch_pdu->NrOfSymbols - 1,
                          pdsch_pdu->mcsIndex[0], pdsch_pdu->TBSize[0] + pdsch_pdu->TBSize[1]);
#if 0
          printf("gnb tx tick, len %d\n", TX_req_a->pdu_list[pdu].TLVs[0].length);
          for (int i = 0; i < TX_req_a->pdu_list[pdu].TLVs[0].length; i++) {
            printf("0x%02x, ", ((uint8_t *)TX_req_a->pdu_list[pdu].TLVs[0].value.direct)[i]);
          }
          printf("\n");
#endif
          pdu++;
          break;
        }
        case NFAPI_NR_DL_TTI_CSI_RS_PDU_TYPE: {
          nfapi_nr_dl_tti_csi_rs_pdu_rel15_t *csirs_pdu = &DL_req_a->dl_tti_request_body.dl_tti_pdu_list[i].csi_rs_pdu.csi_rs_pdu_rel15;
          LOG_D(MAC, "[%d.%d cc%d] Send CSI-RS: bwp_size=%u, bwp_start=%u, subcarrier_spacing=%u, cyclic_prefix=%u, "
                      "start_rb=%u, nr_of_rbs=%u, csi_type=%u, row=%u, freq_domain=0x%03X, "
                      "symb_l0=%u, symb_l1=%u, cdm_type=%u, freq_density=%u, scramb_id=%u, "
                      "power_control_offset=%u, power_control_offset_ss=%u\n",
                      DL_req_a->SFN, DL_req_a->Slot, dbg_cc,
                      csirs_pdu->bwp_size,
                      csirs_pdu->bwp_start,
                      csirs_pdu->subcarrier_spacing,
                      csirs_pdu->cyclic_prefix,
                      csirs_pdu->start_rb,
                      csirs_pdu->nr_of_rbs,
                      csirs_pdu->csi_type,
                      csirs_pdu->row,
                      csirs_pdu->freq_domain,
                      csirs_pdu->symb_l0,
                      csirs_pdu->symb_l1,
                      csirs_pdu->cdm_type,
                      csirs_pdu->freq_density,
                      csirs_pdu->scramb_id,
                      csirs_pdu->power_control_offset,
                      csirs_pdu->power_control_offset_ss);
          break;
        }
      }
    }

    for (int i = 0; i < UL_dci_req_a->numPdus; i++) {
      nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu = &UL_dci_req_a->ul_dci_pdu_list[i].pdcch_pdu.pdcch_pdu_rel15;
      LOG_D(MAC, "[%d.%d cc%d] Send PDCCH (UL grant): rnti 0x%x, symb %d:%d, CCE/%d L/%d, len %d, payload 0x%lx\n", 
                      UL_dci_req_a->SFN, UL_dci_req_a->Slot, dbg_cc,
                      pdcch_pdu->dci_pdu->RNTI,
                      pdcch_pdu->StartSymbolIndex, pdcch_pdu->DurationSymbols - 1,
                      pdcch_pdu->dci_pdu->CceIndex, pdcch_pdu->dci_pdu->AggregationLevel,
                      pdcch_pdu->dci_pdu->PayloadSizeBits,
                      *(unsigned long long *)pdcch_pdu->dci_pdu->Payload);
    }
  }

  if ((gNB->tx_frame % 100) == 0 && gNB->tx_slot == 0) {
    print_gnb_counters_table(gNB);
  }

  // sched resp via fapi to l1 phy
#ifdef DUMP_FAPI
  dump_dl(sched_info);
#endif
  if (gNB->fapi && gNB->fapi->NR_Schedule_response && gNB->phy_p) {
    gNB->fapi->NR_Schedule_response(gNB->phy_p, sched_info);

    LOG_D(NR_PHY,
          "NR_Schedule_response: SFN SLOT:%d %d dl_pdus:%d\n",
          sched_info->frame,
          sched_info->slot,
          sched_info->DL_req[0].dl_tti_request_body.nPDUs);
  }

}