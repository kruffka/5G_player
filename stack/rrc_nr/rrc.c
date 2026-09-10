#include <stdint.h>
// asn1 msg3/msg4
#include "NR_UL-CCCH-Message.h"
#include "NR_DL-CCCH-Message.h"
#include "oai_asn1.h"
#include "log/log.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_mac_gNB.h"
#include "stack/mac_nr/NR_MAC_gNB/f1ap_messages_types.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"
#include "gnb/gnb_api.h"
#include "ue/ue_api.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_radio_config.h"
#include "stack/mac_nr/NR_MAC_UE/mac_proto.h"

bool print_asn1 = false;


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
  if (rrc->stack_p->mac->get_sib1) {
    LOG_I(NR_RRC, "SIB1 decoded\n");
  }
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
  nr_rrc_mac_config_req_sib1(rrc->stack_p->mac, sib1, !rrc->is_NTN_UE /* can start ra? */);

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
  LOG_D(NR_RRC, "Epoch frame %d ahead by %d frames\n", epoch_frame, diff_frames);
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

  LOG_D(NR_RRC, "val430:%d s, T430:%d ms, sib19_timer:%d ms\n", val430, *val430_ms, sib19_timer_ms);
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
    LOG_D(NR_RRC, "Found SIB%d\n", typeandinfo->present + 1);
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
    nr_rrc_mac_config_req_sib19(rrc->stack_p->mac, sib19, rrc->is_NTN_UE, hfn, frame);

  }
}

void nr_rrc_ue_decode_NR_BCCH_DL_SCH_Message(nr_ue_stack_t *stack_p,
                                             uint8_t *const Sdu,
                                             const uint8_t Sdu_len)
{  
  nr_rrc_ue_t *rrc = stack_p->rrc;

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
        LOG_D(NR_RRC, "[UE %ld] Decoding SI\n", rrc->ue_id);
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

/*brief decode BCCH-BCH (MIB) message*/
void nr_rrc_ue_decode_NR_BCCH_BCH_Message(nr_ue_stack_t *stack_p,
                                          const uint32_t phycellid,
                                          uint8_t *const bufferP,
                                          const uint8_t buffer_len)
{
  nr_rrc_ue_t *rrc = stack_p->rrc;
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
      nr_rrc_mac_config_req_mib(rrc->stack_p->mac,
                                bcch_message->message.choice.mib,
                                sched_sib,
                                barred);

    if (get_sib) {
      SI_info->sib_pending = true;
      nr_rrc_mac_sched_sib(rrc->stack_p->mac, get_sib);
    }
  } else {
    LOG_E(NR_RRC, "RRC-received BCCH message is not a MIB\n");
    ASN_STRUCT_FREE(asn_DEF_NR_BCCH_BCH_Message, bcch_message);
  }
  return;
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
  nr_rrc_mac_config_req_cg(rrc->stack_p->mac,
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
  NR_LogicalChannelConfig_t mac_lc_config = {.ext1 = NULL, .ul_SpecificParameters = calloc(1, sizeof(*mac_lc_config.ul_SpecificParameters))};
  long *sr_id = calloc(1, sizeof(*sr_id));
  long *lcg = calloc(1, sizeof(*lcg));
  struct NR_LogicalChannelConfig__ul_SpecificParameters params = {
    .priority = 1,
    .prioritisedBitRate = NR_LogicalChannelConfig__ul_SpecificParameters__prioritisedBitRate_infinity,
    .bucketSizeDuration = NR_LogicalChannelConfig__ul_SpecificParameters__bucketSizeDuration_ms100,
    .logicalChannelSR_Mask = 0,
    .logicalChannelSR_DelayTimerApplied = 0,
    .schedulingRequestID = sr_id,
    .logicalChannelGroup = lcg,
  };
  
  *mac_lc_config.ul_SpecificParameters = params;
  *sr_id = 0;
  *lcg = 0;

  // perform the cell group configuration procedure in accordance with the received masterCellGroup
  nr_rrc_ue_process_masterCellGroup(rrc, &rrcSetup->criticalExtensions.choice.rrcSetup->masterCellGroup, NULL, 0);
  if (rrc->stack_p->rlc) {
    for (int s = 1; s < MAX_SRBS_PER_INST; s++) {
      if (rrc->stack_p->rlc->srb[s] != NULL) {
        rrc->stack_p->rlc->srb[s]->is_active = true;
        mac_lc_config.ul_SpecificParameters->bucketSizeDuration = NR_LogicalChannelConfig__ul_SpecificParameters__bucketSizeDuration_ms1000;
        nr_rrc_mac_configure_logicalChannelBearer(rrc->stack_p, &mac_lc_config, s, true);
        mac_lc_config.ul_SpecificParameters->priority++;
      }
    } 
    for (int d = 0; d < MAX_DRBS_PER_INST; d++) {
      if (rrc->stack_p->rlc->drb[d] != NULL) {
        rrc->stack_p->rlc->drb[d]->is_active = true;
        mac_lc_config.ul_SpecificParameters->bucketSizeDuration = NR_LogicalChannelConfig__ul_SpecificParameters__bucketSizeDuration_ms100;
        nr_rrc_mac_configure_logicalChannelBearer(rrc->stack_p, &mac_lc_config, d, false);
        mac_lc_config.ul_SpecificParameters->priority++;
      }
    }
    free(mac_lc_config.ul_SpecificParameters);
    free(sr_id);
    free(lcg);
  }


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

void nr_rrc_ue_decode_ccch(nr_ue_stack_t *stack_p, void *UE_p, uint8_t * sdu, const uint8_t sdu_size)
{
  nr_rrc_ue_t *rrc = stack_p->rrc;
  (void)UE_p;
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


//------------------------------------------------------------------------------
int do_RRCSetup(uint8_t *const buffer,
                size_t buffer_size,
                const uint8_t transaction_id,
                const uint8_t *masterCellGroup,
                int masterCellGroup_len,
                NR_SRB_ToAddModList_t *SRBs)
//------------------------------------------------------------------------------
{
  NR_DL_CCCH_Message_t dl_ccch_msg = {0};
  dl_ccch_msg.message.present = NR_DL_CCCH_MessageType_PR_c1;
  asn1cCalloc(dl_ccch_msg.message.choice.c1, dl_msg);
  dl_msg->present = NR_DL_CCCH_MessageType__c1_PR_rrcSetup;
  asn1cCalloc(dl_msg->choice.rrcSetup, rrcSetup);
  rrcSetup->criticalExtensions.present = NR_RRCSetup__criticalExtensions_PR_rrcSetup;
  rrcSetup->rrc_TransactionIdentifier = transaction_id;
  rrcSetup->criticalExtensions.choice.rrcSetup = calloc(1, sizeof(NR_RRCSetup_IEs_t));
  NR_RRCSetup_IEs_t *ie = rrcSetup->criticalExtensions.choice.rrcSetup;

  /****************************** radioBearerConfig ******************************/
  ie->radioBearerConfig.srb_ToAddModList = SRBs;
  ie->radioBearerConfig.srb3_ToRelease = NULL;
  ie->radioBearerConfig.drb_ToAddModList = NULL;
  ie->radioBearerConfig.drb_ToReleaseList = NULL;
  ie->radioBearerConfig.securityConfig = NULL;

  /****************************** masterCellGroup ******************************/
  DevAssert(masterCellGroup && masterCellGroup_len > 0);
  ie->masterCellGroup.buf = malloc(masterCellGroup_len);
  AssertFatal(ie->masterCellGroup.buf != NULL, "could not allocate memory for masterCellGroup\n");
  memcpy(ie->masterCellGroup.buf, masterCellGroup, masterCellGroup_len);
  ie->masterCellGroup.size = masterCellGroup_len;

  // if (LOG_DEBUGFLAG(DEBUG_ASN1))
  //   xer_fprint(stdout, &asn_DEF_NR_DL_CCCH_Message, (void *)&dl_ccch_msg);

  asn_enc_rval_t enc_rval = uper_encode_to_buffer(&asn_DEF_NR_DL_CCCH_Message, NULL, (void *)&dl_ccch_msg, buffer, buffer_size);

  AssertFatal(enc_rval.encoded > 0, "ASN1 message encoding failed (%s, %lu)!\n", enc_rval.failed_type->name, enc_rval.encoded);
  // free what we did not allocate ourselves
  ie->radioBearerConfig.srb_ToAddModList = NULL;
  ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_NR_DL_CCCH_Message, &dl_ccch_msg);

  LOG_D(NR_RRC, "RRCSetup Encoded %zd bits (%zd bytes)\n", enc_rval.encoded, (enc_rval.encoded + 7) / 8);
  return ((enc_rval.encoded + 7) / 8);
}
//-----------------------------------------------------------------------------
static uint32_t rrc_gNB_generate_RRCSetup(const uint32_t max_size,
                                      unsigned char buf[max_size],
                                      rnti_t rnti,
                                      const uint8_t *masterCellGroup,
                                      int masterCellGroup_len)
//-----------------------------------------------------------------------------
{
  // LOG_UE_DL_EVENT(&ue_context_pP->ue_context, "Send RRC Setup\n");

  // NR_SRB_ToAddModList_t *SRBs = createSRBlist(ue_p, false);

  int size = do_RRCSetup(buf, max_size, 0 /*xid*/, masterCellGroup, masterCellGroup_len, NULL);
  AssertFatal(size > 0, "do_RRCSetup failed\n");
  AssertFatal(size <= 1024, "memory corruption\n");

  // LOG_DUMPMSG(NR_RRC, DEBUG_RRC, (char *)buf, size, "[MSG] RRC Setup\n");
  // freeSRBlist(SRBs);
  // f1_ue_data_t ue_data = cu_get_f1_ue_data(ue_p->rrc_ue_id);
  // RETURN_IF_INVALID_ASSOC_ID(ue_data.du_assoc_id);
  // int srbid = 0;
  // f1ap_dl_rrc_message_t dl_rrc = {
  //   .gNB_CU_ue_id = ue_p->rrc_ue_id,
  //   .gNB_DU_ue_id = ue_data.secondary_ue,
  //   .rrc_container = buf,
  //   .rrc_container_length = size,
  //   .srb_id = srbid
  // };
  // rrc->mac_rrc.dl_rrc_message_transfer(ue_data.du_assoc_id, &dl_rrc);
  return size;
}
static void rrc_handle_RRCSetupRequest(const f1ap_initial_ul_rrc_message_t *msg, NR_UE_info_t *UE, const NR_RRCSetupRequest_IEs_t *rrcSetupRequest)
{
  int ue_id = UE->uid;
  if (NR_InitialUE_Identity_PR_randomValue == rrcSetupRequest->ue_Identity.present) {
    /* randomValue                         BIT STRING (SIZE (39)) */
    if (rrcSetupRequest->ue_Identity.choice.randomValue.size != 5) { // 39-bit random value
      LOG_E(NR_RRC,
            "wrong InitialUE-Identity randomValue size, expected 5, provided %lu",
            (long unsigned int)rrcSetupRequest->ue_Identity.choice.randomValue.size);
      return;
    }
    uint64_t random_value = 0;
    memcpy(((uint8_t *)&random_value) + 3,
           rrcSetupRequest->ue_Identity.choice.randomValue.buf,
           rrcSetupRequest->ue_Identity.choice.randomValue.size);

    // ue_context_p = rrc_gNB_create_ue_context(assoc_id, msg->crnti, rrc, random_value, msg->gNB_DU_ue_id);
  } else if (NR_InitialUE_Identity_PR_ng_5G_S_TMSI_Part1 == rrcSetupRequest->ue_Identity.present) {
    /* <5G-S-TMSI> = <AMF Set ID><AMF Pointer><5G-TMSI> 48-bit */
    /* ng-5G-S-TMSI-Part1                  BIT STRING (SIZE (39)) */
    if (rrcSetupRequest->ue_Identity.choice.ng_5G_S_TMSI_Part1.size != 5) {
      LOG_E(NR_RRC,
            "wrong ng_5G_S_TMSI_Part1 size, expected 5, provided %lu \n",
            (long unsigned int)rrcSetupRequest->ue_Identity.choice.ng_5G_S_TMSI_Part1.size);
      return;
    }

    uint64_t s_tmsi_part1 = BIT_STRING_to_uint64(&rrcSetupRequest->ue_Identity.choice.ng_5G_S_TMSI_Part1);
    LOG_I(NR_RRC, "Received UE 5G-S-TMSI-Part1 %ld\n", s_tmsi_part1);

    // ue_context_p = rrc_gNB_create_ue_context(assoc_id, msg->crnti, rrc, s_tmsi_part1, msg->gNB_DU_ue_id);
    // AssertFatal(ue_context_p != NULL, "out of memory\n");
    // gNB_RRC_UE_t *UE = &ue_context_p->ue_context;
    // UE->Initialue_identity_5g_s_TMSI.presence = true;
    // UE->ng_5G_S_TMSI_Part1 = s_tmsi_part1;
  } else {
    uint64_t random_value = 0;
    memcpy(((uint8_t *)&random_value) + 3,
           rrcSetupRequest->ue_Identity.choice.randomValue.buf,
           rrcSetupRequest->ue_Identity.choice.randomValue.size);

    // ue_context_p = rrc_gNB_create_ue_context(assoc_id, msg->crnti, rrc, random_value, msg->gNB_DU_ue_id);
    LOG_W(NR_RRC, "RRCSetupRequest without random UE identity or S-TMSI not supported, rejecting the UE %04x\n", ue_id);
    // rrc_gNB_generate_RRCReject(rrc, ue_context_p);
    return;
  }
  
  // If the DU to CU RRC Container IE is not included in the INITIAL UL RRC MESSAGE TRANSFER,
  // the gNB-CU should reject the UE under the assumption that the gNB-DU is not able to serve such UE
  if (msg->du2cu_rrc_container == NULL) {
    /* Ни в коем случае не abort(): при шторме re-attach (UE циклически
     * пере-регистрируется после RLF из-за маленьких RLC таймеров) сюда
     * может прийти дублированный/искажённый Msg3 - тогда контейнера нет.
     * Отклоняем запрос: contention resolution timer на gNB и повторный RA
     * на стороне UE корректно разрулят эту попытку (см. nr_schedule_RA). */
    LOG_W(NR_RRC, "RRCSetupRequest without du2cu RRC container (stale/dup Msg3?), rejecting the UE %04x\n", ue_id);
    // this will remove the UE context
    // rrc_gNB_generate_RRCReject(rrc, ue_context_p);
    return;
  }

  // activate_srb(UE, 1);
  UE->msg4_size = rrc_gNB_generate_RRCSetup(sizeof(UE->msg4_payload), UE->msg4_payload, ue_id, msg->du2cu_rrc_container, msg->du2cu_rrc_container_length);
}

int do_RRCSetupRequest(uint8_t *buffer, size_t buffer_size, uint8_t *rv, uint64_t fiveG_S_TMSI)
{
  NR_UL_CCCH_Message_t ul_ccch_msg = {0};
  ul_ccch_msg.message.present           = NR_UL_CCCH_MessageType_PR_c1;
  asn1cCalloc(ul_ccch_msg.message.choice.c1, c1);
  c1->present = NR_UL_CCCH_MessageType__c1_PR_rrcSetupRequest;
  asn1cCalloc(c1->choice.rrcSetupRequest, rrcSetupRequest);

  if (fiveG_S_TMSI == UINT64_MAX) {
    /* set the ue-Identity to a random value */
    rrcSetupRequest->rrcSetupRequest.ue_Identity.present = NR_InitialUE_Identity_PR_randomValue;
    BIT_STRING_t *str = &rrcSetupRequest->rrcSetupRequest.ue_Identity.choice.randomValue;
    str->size = 5;
    str->bits_unused = 1;
    str->buf = calloc_or_fail(str->size, sizeof(str->buf[0]));
    str->buf[0] = rv[0];
    str->buf[1] = rv[1];
    str->buf[2] = rv[2];
    str->buf[3] = rv[3];
    str->buf[4] = rv[4] & 0xfe;
  } else {
    uint64_t fiveG_S_TMSI_part1 = fiveG_S_TMSI & ((1ULL << 39) - 1);
    /** set the ue-Identity to ng-5G-S-TMSI-Part1
     * ng-5G-S-TMSI-Part1: the rightmost 39 bits of 5G-S-TMSI
     * BIT STRING (SIZE (39)) - 3GPP TS 38.331 */
    LOG_D(NR_RRC, "5G-S-TMSI: %lu, set the ue-Identity to ng-5G-S-TMSI-Part1 %lu\n", fiveG_S_TMSI, fiveG_S_TMSI_part1);
    rrcSetupRequest->rrcSetupRequest.ue_Identity.present = NR_InitialUE_Identity_PR_ng_5G_S_TMSI_Part1;
    BIT_STRING_t *str = &rrcSetupRequest->rrcSetupRequest.ue_Identity.choice.ng_5G_S_TMSI_Part1;
    str->size = 5;
    str->bits_unused = 1;
    str->buf = calloc_or_fail(str->size, sizeof(str->buf[0]));
    str->buf[0] = (fiveG_S_TMSI_part1 >> 31) & 0xff;
    str->buf[1] = (fiveG_S_TMSI_part1 >> 23) & 0xff;
    str->buf[2] = (fiveG_S_TMSI_part1 >> 15) & 0xff;
    str->buf[3] = (fiveG_S_TMSI_part1 >> 7) & 0xff;
    str->buf[4] = (fiveG_S_TMSI_part1 << 1) & 0xff;
  }

  rrcSetupRequest->rrcSetupRequest.establishmentCause = NR_EstablishmentCause_mo_Signalling; //EstablishmentCause_mo_Data;
  rrcSetupRequest->rrcSetupRequest.spare.buf = CALLOC(1, 1);
  rrcSetupRequest->rrcSetupRequest.spare.buf[0] = 0; // spare not used
  rrcSetupRequest->rrcSetupRequest.spare.size=1;
  rrcSetupRequest->rrcSetupRequest.spare.bits_unused = 7;

  if (print_asn1) {
    xer_fprint(stdout, &asn_DEF_NR_UL_CCCH_Message, (void *)&ul_ccch_msg);
  }

  asn_enc_rval_t enc_rval = uper_encode_to_buffer(&asn_DEF_NR_UL_CCCH_Message, NULL, (void *)&ul_ccch_msg, buffer, buffer_size);
  AssertFatal (enc_rval.encoded > 0, "ASN1 message encoding failed (%s, %lu)!\n", enc_rval.failed_type->name, enc_rval.encoded);
  LOG_D(NR_RRC,"[UE] RRCSetupRequest Encoded %zd bits (%zd bytes)\n", enc_rval.encoded, (enc_rval.encoded+7)/8);
  ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_NR_UL_CCCH_Message, &ul_ccch_msg);
  return((enc_rval.encoded+7)/8);
}

void nr_rrc_ue_prepare_RRCSetupRequest(const void *stack_p)
{
  nr_rrc_ue_t *rrc = ((nr_ue_stack_t *)stack_p)->rrc;
  LOG_D(NR_RRC, "Generation of RRCSetupRequest\n");
  uint8_t rv[6];
  // Get RRCConnectionRequest, fill random for now
  // Generate random byte stream for contention resolution
  for (int i = 0; i < 6; i++) {
    rv[i] = rand() % 0xff; // taus() & 0xff;
  }
  uint8_t buf[64];
  int len = do_RRCSetupRequest(buf, sizeof(buf), rv, rrc->fiveG_S_TMSI);

  nr_rlc_srb_recv_sdu(rrc->stack_p->rlc, 0, 0, buf, len); // srb0 TM
  return len;
}

// only rrcSetupRequest
void nr_rrc_gnb_proc_msg3_send_msg4(const void *stack_p,
                                    void *UE_p,
                                    char *buffer_pP,
                                    const unsigned int tb_sizeP)
{
  const nr_mac_gnb_t *nr_macP = ((nr_gNB_stack_t *)stack_p)->mac;
  NR_UE_info_t *UE = (NR_UE_info_t *)UE_p;
  NR_UL_CCCH_Message_t *ul_ccch_msg = NULL;
  asn_dec_rval_t dec_rval = uper_decode(NULL,
                                        &asn_DEF_NR_UL_CCCH_Message,
                                        (void **)&ul_ccch_msg,
                                        buffer_pP,
                                        tb_sizeP,
                                        0,
                                        0);
  if (dec_rval.code != RC_OK || dec_rval.consumed == 0) {
    LOG_E(NR_RRC, " FATAL Error in receiving CCCH\n");
    return;
  }

  if (ul_ccch_msg->message.present == NR_UL_CCCH_MessageType_PR_c1) {
    switch (ul_ccch_msg->message.choice.c1->present) {
      case NR_UL_CCCH_MessageType__c1_PR_NOTHING:
        LOG_W(NR_RRC, "Received PR_NOTHING on UL-CCCH-Message, ignoring message\n");
        break;

      case NR_UL_CCCH_MessageType__c1_PR_rrcSetupRequest:
        LOG_I(NR_RRC, "Received RRCSetupRequest on UL-CCCH-Message (UE rnti %04x)\n", UE->rnti);
        uint8_t du2cu[1024];
        int encoded_len = 0;
        if (UE->CellGroup)
          encoded_len = encode_cellGroupConfig(UE->CellGroup, du2cu, sizeof(du2cu));
        const f1ap_initial_ul_rrc_message_t ul_rrc_msg = {
          // .plmn = mac->f1_config.setup_req->cell[0].info.plmn,
          // .nr_cellid = mac->f1_config.setup_req->cell[0].info.nr_cellid,
          .gNB_DU_ue_id = UE->uid,
          .crnti = UE->rnti,
          .rrc_container = (uint8_t *)buffer_pP,
          .rrc_container_length = tb_sizeP,
          .du2cu_rrc_container = encoded_len ? (uint8_t *) du2cu : NULL,
          .du2cu_rrc_container_length = encoded_len
        };
        rrc_handle_RRCSetupRequest(&ul_rrc_msg, UE, &ul_ccch_msg->message.choice.c1->choice.rrcSetupRequest->rrcSetupRequest);

        if (UE->rlc_inst) {
          nr_rlc_srb_recv_sdu(UE->rlc_inst, UE->rnti, 0, UE->msg4_payload, UE->msg4_size); // srb0 TM
        }
        break;

      case NR_UL_CCCH_MessageType__c1_PR_rrcResumeRequest:
        LOG_E(NR_RRC, "Received rrcResumeRequest message, but handling is not implemented\n");
        break;

      case NR_UL_CCCH_MessageType__c1_PR_rrcReestablishmentRequest: {
        LOG_E(NR_RRC, "Received RRCReestablishmentRequest message, but handling is not implemented\n");

        // LOG_D(NR_RRC, "Received RRCReestablishmentRequest on UL-CCCH-Message (UE RNTI %04x)\n", ue_id);
        // rrc_handle_RRCReestablishmentRequest(
        //     rrc,
        //     assoc_id,
        //     &ul_ccch_msg->message.choice.c1->choice.rrcReestablishmentRequest->rrcReestablishmentRequest,
        //     ul_rrc);
      } break;

      case NR_UL_CCCH_MessageType__c1_PR_rrcSystemInfoRequest:
        LOG_I(NR_RRC, "UE %04x receive rrcSystemInfoRequest message \n", UE->rnti);
        /* TODO */
        break;

      default:
        LOG_E(NR_RRC, "UE %04x Unknown message\n", UE->rnti);
        break;
    }
  }
  ASN_STRUCT_FREE(asn_DEF_NR_UL_CCCH_Message, ul_ccch_msg);
}