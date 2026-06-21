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
    LOG_E(NR_RRC, "RRCSetupRequest without random UE identity or S-TMSI not supported, let's reject the UE %04x\n", ue_id);
    abort();
    // rrc_gNB_generate_RRCReject(rrc, ue_context_p);
    return;
  }
  
  // If the DU to CU RRC Container IE is not included in the INITIAL UL RRC MESSAGE TRANSFER,
  // the gNB-CU should reject the UE under the assumption that the gNB-DU is not able to serve such UE
  if (msg->du2cu_rrc_container == NULL) {
    abort();
    // this will remove the UE context
    // rrc_gNB_generate_RRCReject(rrc, ue_context_p);
    return;
  }

  // activate_srb(UE, 1);
  UE->msg4_size = rrc_gNB_generate_RRCSetup(sizeof(UE->msg4_payload), UE->msg4_payload, ue_id, msg->du2cu_rrc_container, msg->du2cu_rrc_container_length);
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

        if (stack_p && ((nr_gNB_stack_t *)stack_p)->rlc) {
          nr_rlc_srb_recv_sdu(((nr_gNB_stack_t *)stack_p)->rlc, UE->rnti, 0, UE->msg4_payload, UE->msg4_size); // srb0 TM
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