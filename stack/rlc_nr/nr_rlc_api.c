// /*
//  * Licensed to the OpenAirInterface (OAI) Software Alliance under one or more
//  * contributor license agreements.  See the NOTICE file distributed with
//  * this work for additional information regarding copyright ownership.
//  * The OpenAirInterface Software Alliance licenses this file to You under
//  * the OAI Public License, Version 1.1  (the "License"); you may not use this file
//  * except in compliance with the License.
//  * You may obtain a copy of the License at
//  *
//  *      http://www.openairinterface.org/?page_id=698
//  *
//  * Unless required by applicable law or agreed to in writing, software
//  * distributed under the License is distributed on an "AS IS" BASIS,
//  * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  * See the License for the specific language governing permissions and
//  * limitations under the License.
//  *-------------------------------------------------------------------------------
//  * For more information about the OpenAirInterface (OAI) Software Alliance:
//  *      contact@openairinterface.org
//  */

// /* from nr rlc module */
// #include "nr_rlc_asn1_utils.h"
#include <stdbool.h>
#include <stdlib.h>
/* Явные заголовки обязательны: в этом файле используются log()/pow()/exp()
 * (генератор трафика) и memset() (заполнение буферов SDU). Без <math.h> и
 * <string.h> функции объявлялись неявно (C89-расширение) — на GCC ≥ 14 это
 * ошибка сборки (-Werror=implicit-function-declaration), а возвращаемое
 * значение по умолчанию (int) портит, например, pow()/log() для double. */
#include <math.h>
#include <string.h>
#include "log.h"
#include "nr_rlc_api.h"
#include "platform_types.h"
#include "assertions.h"

// #include "NR_RLC-BearerConfig.h"
// #include "NR_DRB-ToAddMod.h"
// #include "NR_DRB-ToAddModList.h"
// #include "NR_SRB-ToAddModList.h"
// #include "NR_DRB-ToReleaseList.h"
// #include "NR_CellGroupConfig.h"
// #include "NR_RLC-Config.h"
// #include "common/ran_context.h"
// #include "NR_UL-CCCH-Message.h"

// #include "F1AP/f1ap_du_rrc_message_transfer.h"
// #include "F1AP/f1ap_ids.h"
// #include "openair3/ocp-gtpu/gtp_itf.h"
// #include <stdint.h>

// #include <executables/softmodem-common.h>

// static nr_rlc_ue_manager_t *nr_rlc_ue_manager;

// /* TODO: handle time a bit more properly */
// static pthread_mutex_t nr_rlc_current_time_mutex = PTHREAD_MUTEX_INITIALIZER;

static uint64_t get_nr_rlc_current_time(nr_rlc_t *rlc)
{
  uint64_t ret = rlc->nr_rlc_current_time;

  return ret;
}

// Приём только MSG3 на gNB от UE
static void deliver_sdu_srb0(void *deliver_sdu_data, struct nr_rlc_entity_t *entity, char *buf, int size) {

  nr_rlc_t *rlc = (nr_rlc_t *)deliver_sdu_data;
  LOG_D(RLC, "SRB0: Got packet from RLC with size %d\n", size);
  // LOG_BUF(RLC, buf, size);
  if (rlc->srb0_recv_func) {
    rlc->srb0_recv_func(rlc->stack_p, rlc->UE_info, buf, size);
  }

}

// static void release_rlc_entity_from_lcid(nr_rlc_t *ue, logical_chan_id_t channel_id)
// {
//   AssertFatal(channel_id != 0, "LCID = 0 shouldn't be handled here\n");
//   nr_lcid_rb_t *rb = &ue->lcid2rb[channel_id - 1];
//   if (rb->type == NR_LCID_NONE)
//     return;
//   if (rb->type == NR_LCID_SRB) {
//     int id = rb->choice.srb_id - 1;
//     AssertFatal(id >= 0, "logic bug: impossible to have srb0 here\n");
//     if (ue->srb[id]) {
//       ue->srb[id]->delete_entity(ue->srb[id]);
//       ue->srb[id] = NULL;
//     }
//     else
//       LOG_E(RLC, "Trying to release a non-established enity with LCID %d\n", channel_id);
//   }
//   else {
//     AssertFatal(rb->type == NR_LCID_DRB,
//                 "Invalid RB type\n");
//     int id = rb->choice.drb_id - 1;
//     if (ue->drb[id]) {
//       ue->drb[id]->delete_entity(ue->drb[id]);
//       ue->drb[id] = NULL;
//     }
//     else
//       LOG_E(RLC, "Trying to release a non-established enity with LCID %d\n", channel_id);
//   }
// }

// logical_chan_id_t nr_rlc_get_lcid_from_rb(int ue_id, bool is_srb, int rb_id)
// {
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
//   for (logical_chan_id_t id = 1; id <= 32; id++) {
//     nr_lcid_rb_t *rb = &ue->lcid2rb[id - 1];
//     if (is_srb) {
//       if (rb->type == NR_LCID_SRB && rb->choice.srb_id == rb_id) {
//         nr_rlc_manager_unlock(nr_rlc_ue_manager);
//         return id;
//       }
//     } else {
//       if (rb->type == NR_LCID_DRB && rb->choice.drb_id == rb_id) {
//         nr_rlc_manager_unlock(nr_rlc_ue_manager);
//         return id;
//       }
//     }
//   }
//   LOG_E(RLC, "Couldn't find LCID corresponding to %s %d\n", is_srb ? "SRB" : "DRB", rb_id);
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
//   return 0;
// }

static nr_rlc_entity_t *get_rlc_entity_from_lcid(nr_rlc_t *ue, logical_chan_id_t channel_id)
{
  if (ue == NULL) {
    /* MAC-only mode: UE has no RLC instance */
    return NULL;
  }
  if (channel_id < MAX_SRBS_PER_INST) {
    return ue->srb[channel_id];
  } else {
    return ue->drb[channel_id - MAX_SRBS_PER_INST];
  }
}

// void nr_rlc_release_entity(int ue_id, logical_chan_id_t channel_id)
// {
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
//   if (channel_id == 0) {
//     if (ue->srb0 != NULL) {
//       free(ue->srb0->deliver_sdu_data);
//       ue->srb0->delete_entity(ue->srb0);
//       ue->srb0 = NULL;
//     } else
//       LOG_E(RLC, "Trying to release a non-established enity with LCID %d\n", channel_id);
//   } else {
//     release_rlc_entity_from_lcid(ue, channel_id);
//   }
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

void nr_mac_rlc_data_ind(nr_rlc_t *rlc,
                         const logical_chan_id_t channel_idP,
                         char *buffer_pP,
                         const tb_size_t tb_sizeP)
{
  // mutex?
  if(rlc == NULL) {
    LOG_I(RLC, "RLC instance for the given UE was not found \n");
    return;
  }

  nr_rlc_entity_t *rb = get_rlc_entity_from_lcid(rlc, channel_idP);

  if (rb != NULL) {
    LOG_D(RLC, "RB found! (channel ID %d) \n", channel_idP);
    rb->set_time(rb, rlc->nr_rlc_current_time);
    rb->recv_pdu(rb, buffer_pP, tb_sizeP);
  } else {
    LOG_E(RLC, "Fatal: no RB found (channel ID %d)\n", channel_idP);
  }
  // mutex?
}

int nr_mac_rlc_data_req(nr_rlc_t *rlc,
                        const logical_chan_id_t channel_idP,
                        const int id,
                        const int tb_sizeP,
                        char *buffer_pP)
{
  int ret;
  int maxsize;

  // nr_rlc_manager_lock(nr_rlc_ue_manager);
  // nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
  nr_rlc_entity_t *rb = get_rlc_entity_from_lcid(rlc, channel_idP);

  if (rb != NULL) {
    LOG_D(RLC, "MAC PDU to get created for channel_idP:%d \n", channel_idP);
    rb->set_time(rb, rlc->nr_rlc_current_time);
    maxsize = tb_sizeP;
    ret = rb->generate_pdu(rb, buffer_pP, maxsize);
  } else {
    LOG_D(RLC, "MAC PDU failed to get created for channel_idP:%d \n", channel_idP);
    ret = 0;
  }

  // nr_rlc_manager_unlock(nr_rlc_ue_manager);

  return ret;
}

mac_rlc_status_resp_t nr_mac_rlc_status_ind(nr_rlc_t *rlc, const uint32_t frame, const unsigned int channel_idP)
{
  mac_rlc_status_resp_t ret = {};
  if (rlc == NULL) {
    return ret;
  }

  nr_rlc_entity_t *rb = get_rlc_entity_from_lcid(rlc, channel_idP);

  if (rb != NULL) {
    nr_rlc_entity_buffer_status_t buf_stat;
    rb->set_time(rb, get_nr_rlc_current_time(rlc));
    /* 38.321 deals with BSR values up to 81338368 bytes, after what it
     * reports '> 81338368' (table 6.1.3.1-2). Passing 100000000 is thus
     * more than enough.
     */
    // Fix me: temproary reduction meanwhile cpu cost of this computation is optimized
    buf_stat = rb->buffer_status(rb, 1000 * 1000);
    ret.bytes_in_buffer = buf_stat.status_size + buf_stat.retx_size + buf_stat.tx_size;
  } else {
    if (!(frame % 128) || channel_idP == 0) //to suppress this warning message
      LOG_W(RLC, "Radio Bearer (channel ID %d) is NULL for UE %d\n", channel_idP, 0);
    ret.bytes_in_buffer = 0;
  }

  /* TODO: creation time may be important (unit: frame, as it seems) */
  ret.head_sdu_creation_time = 0;
  ret.head_sdu_remaining_size_to_send = 0;
  ret.head_sdu_is_segmented = 0;
  return ret;
}


// int nr_rlc_get_available_tx_space(const int ue_id, const logical_chan_id_t channel_idP)
// {
//   int ret;

//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
//   nr_rlc_entity_t *rb = get_rlc_entity_from_lcid(ue, channel_idP);

//   if (rb != NULL) {
//     ret = rb->available_tx_space(rb);
//   } else {
//     LOG_E(RLC, "Radio Bearer (channel ID %d) is NULL for UE %d\n", channel_idP, ue_id);
//     ret = -1;
//   }

//   nr_rlc_manager_unlock(nr_rlc_ue_manager);

//   return ret;
// }

// int nr_rlc_module_init(nr_rlc_op_mode_t mode)
// {
//   static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
//   static int inited = 0;
//   static int inited_ue = 0;

//   if (pthread_mutex_lock(&lock)) abort();

//   bool gnb_flag = mode != NR_RLC_OP_MODE_UE;
//   if (gnb_flag == 1 && inited) {
//     LOG_E(RLC, "%s:%d:%s: fatal, inited already 1\n", __FILE__, __LINE__, __FUNCTION__);
//     exit(1);
//   }

//   if (gnb_flag == 0 && inited_ue) {
//     LOG_E(RLC, "%s:%d:%s: fatal, inited_ue already 1\n", __FILE__, __LINE__, __FUNCTION__);
//     exit(1);
//   }

//   if (gnb_flag == 1)
//     inited = 1;
//   if (gnb_flag == 0)
//     inited_ue = 1;

//   nr_rlc_ue_manager = new_nr_rlc_ue_manager(mode);

//   if (pthread_mutex_unlock(&lock)) abort();

//   return 0;
// }

// static void deliver_sdu(void *_ue, nr_rlc_entity_t *entity, char *buf, int size)
// {
//   nr_rlc_t *ue = _ue;
//   int is_srb;
//   int rb_id;
//   protocol_ctxt_t ctx;
//   uint8_t *memblock;
//   int i;

//   /* is it SRB? */
//   for (i = 0; i < sizeofArray(ue->srb); i++) {
//     if (entity == ue->srb[i]) {
//       is_srb = 1;
//       rb_id = i+1;
//       goto rb_found;
//     }
//   }

//   /* maybe DRB? */
//   for (i = 0; i < sizeofArray(ue->drb) ; i++) {
//     if (entity == ue->drb[i]) {
//       is_srb = 0;
//       rb_id = i+1;
//       goto rb_found;
//     }
//   }

//   LOG_E(RLC, "Fatal, no RB found for ue %d\n", ue->ue_id);
//   exit(1);

// rb_found:
//   LOG_D(RLC, "Delivering SDU (ue_id %d is_srb %d rb_id %d) size %d\n", ue->ue_id, is_srb, rb_id, size);

//   /* unused fields? */
//   ctx.instance = 0;
//   ctx.frame = 0;
//   ctx.subframe = 0;
//   ctx.eNB_index = 0;
//   ctx.brOption = 0;

//   int is_gnb = nr_rlc_manager_get_gnb_flag(nr_rlc_ue_manager);

//   /* used fields? */
//   ctx.module_id = 0;
//   /* CU (PDCP, RRC, SDAP) use a different ID than RNTI, so below set the CU UE
//    * ID if in gNB, else use RNTI normally */
//   ctx.rntiMaybeUEid = ue->ue_id;
//   if (is_gnb) {
//     f1_ue_data_t ue_data = du_get_f1_ue_data(ue->ue_id);
//     ctx.rntiMaybeUEid = ue_data.secondary_ue;
//   }

//   ctx.enb_flag = is_gnb;

//   if (is_gnb) {
//     T(T_ENB_RLC_UL,
//       T_INT(0 /*ctxt_pP->module_id*/),
//       T_INT(ue->ue_id), T_INT(rb_id), T_INT(size));

//     // if (NODE_IS_DU(type) && is_srb == 0) {
//     //   LOG_D(RLC, "call proto_agent_send_pdcp_data_outd() \n");
//     //   proto_agent_send_pdcp_data_outd(&ctx, is_srb, 0, rb_id, size, memblock);
//     //   return;
//     // }

//     bool rlc_split = nr_rlc_manager_rlc_is_split(nr_rlc_ue_manager);
//     if (rlc_split) {
//       if(is_srb) {
//         MessageDef *msg;
//         msg = itti_alloc_new_message(TASK_RLC_ENB, 0, F1AP_UL_RRC_MESSAGE);
//         uint8_t *message_buffer = itti_malloc (TASK_RLC_ENB, TASK_DU_F1, size);
//         memcpy (message_buffer, buf, size);
//         F1AP_UL_RRC_MESSAGE(msg).gNB_CU_ue_id = ctx.rntiMaybeUEid;
//         F1AP_UL_RRC_MESSAGE(msg).gNB_DU_ue_id = ue->ue_id;
//         F1AP_UL_RRC_MESSAGE(msg).srb_id = rb_id;
//         F1AP_UL_RRC_MESSAGE(msg).rrc_container = message_buffer;
//         F1AP_UL_RRC_MESSAGE(msg).rrc_container_length = size;
//         itti_send_msg_to_task(TASK_DU_F1, ENB_MODULE_ID_TO_INSTANCE(0 /*ctxt_pP->module_id*/), msg);
//         return;
//       } else {
//         LOG_D(RLC, "Received uplink user-plane traffic at RLC-DU to be sent to the CU, size %d \n", size);
//         extern instance_t DUuniqInstance;
//         gtpv1uSendDirect(DUuniqInstance, ue->ue_id, rb_id, (uint8_t*) buf, size, false, false);
//         return;
//       }
//     }
//   }

//   /* UE or monolithic gNB */
//   memblock = malloc16(size);
//   if (memblock == NULL) {
//     LOG_E(RLC, "%s:%d:%s: ERROR: malloc16 failed\n", __FILE__, __LINE__, __FUNCTION__);
//     exit(1);
//   }
//   memcpy(memblock, buf, size);
//   LOG_D(PDCP, "Calling PDCP layer from RLC in %s\n", __FUNCTION__);
//   if (!nr_pdcp_data_outd(&ctx, is_srb, rb_id, size, memblock)) {
//     LOG_E(RLC, "%s:%d:%s: ERROR: pdcp_data_outd failed\n", __FILE__, __LINE__, __FUNCTION__);
//     /* what to do in case of failure? for the moment: nothing */
//   }
// }

// static void successful_delivery(void *_ue, nr_rlc_entity_t *entity, int sdu_id)
// {
//   nr_rlc_t *ue = _ue;
//   int i;
//   int is_srb;
//   int rb_id;
// #if 0
//   MessageDef *msg;
// #endif

//   /* is it SRB? */
//   for (i = 0; i < 2; i++) {
//     if (entity == ue->srb[i]) {
//       is_srb = 1;
//       rb_id = i+1;
//       goto rb_found;
//     }
//   }

//   /* maybe DRB? */
//   for (i = 0; i < MAX_DRBS_PER_INST; i++) {
//     if (entity == ue->drb[i]) {
//       is_srb = 0;
//       rb_id = i+1;
//       goto rb_found;
//     }
//   }

//   LOG_E(RLC, "Fatal, no RB found for ue %d\n", ue->ue_id);
//   exit(1);

// rb_found:
//   LOG_D(RLC, "sdu %d was successfully delivered on %s %d\n",
//         sdu_id,
//         is_srb ? "SRB" : "DRB",
//         rb_id);

//   /* TODO: do something for DRBs? */
//   if (is_srb == 0)
//     return;

//   int is_gnb = nr_rlc_manager_get_gnb_flag(nr_rlc_ue_manager);
//   if (!is_gnb)
//     return;

// #if 0
//   msg = itti_alloc_new_message(TASK_RLC_ENB, RLC_SDU_INDICATION);
//   RLC_SDU_INDICATION(msg).rnti          = ue->rnti;
//   RLC_SDU_INDICATION(msg).is_successful = 1;
//   RLC_SDU_INDICATION(msg).srb_id        = rb_id;
//   RLC_SDU_INDICATION(msg).message_id    = sdu_id;
//   /* TODO: accept more than 1 instance? here we send to instance id 0 */
//   itti_send_msg_to_task(TASK_RRC_ENB, 0, msg);
// #endif
// }

// static void max_retx_reached(void *_ue, nr_rlc_entity_t *entity)
// {
//   nr_rlc_t *ue = _ue;
//   int i;
//   int is_srb;
//   int rb_id;

//   /* is it SRB? */
//   for (i = 0; i < 2; i++) {
//     if (entity == ue->srb[i]) {
//       is_srb = 1;
//       rb_id = i+1;
//       goto rb_found;
//     }
//   }

//   /* maybe DRB? */
//   for (i = 0; i < MAX_DRBS_PER_INST; i++) {
//     if (entity == ue->drb[i]) {
//       is_srb = 0;
//       rb_id = i+1;
//       goto rb_found;
//     }
//   }

//   LOG_E(RLC, "Fatal, no RB found for ue %d\n", ue->ue_id);
//   exit(1);

// rb_found:
//   LOG_E(RLC, "max RETX reached on %s %d\n",
//         is_srb ? "SRB" : "DRB",
//         rb_id);

//   if (ue->rlf_handler)
//     ue->rlf_handler(ue->ue_id);
//   else
//     LOG_W(RLC, "UE %04x: RLF detected, but no callable RLF handler registered\n", ue->ue_id);
// }

// void nr_rlc_set_rlf_handler(int ue_id, rlf_handler_t rlf_h)
// {
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
//   ue->rlf_handler = rlf_h;
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

// void nr_rlc_reestablish_entity(int ue_id, int lc_id)
// {
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);

//   if (ue == NULL) {
//     LOG_E(RLC, "RLC instance for the given UE was not found \n");
//     nr_rlc_manager_unlock(nr_rlc_ue_manager);
//     return;
//   }
//   nr_rlc_entity_t *rb = get_rlc_entity_from_lcid(ue, lc_id);

//   if (rb != NULL) {
//     LOG_D(RLC, "RB found! (channel ID %d), re-establish RLC\n", lc_id);
//     rb->reestablishment(rb);
//   } else {
//     LOG_E(RLC, "no RLC entity found (channel ID %d) for reestablishment\n", lc_id);
//   }
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

// void nr_rlc_reconfigure_entity(int ue_id, int lc_id, NR_RLC_Config_t *rlc_Config)
// {
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);

//   if (ue == NULL)
//     LOG_E(RLC, "RLC instance for the given UE was not found \n");

//   nr_rlc_entity_t *rb = get_rlc_entity_from_lcid(ue, lc_id);
//   if (rlc_Config) {
//     AssertFatal(rb->stats.mode != NR_RLC_TM, "Cannot reconfigure TM mode\n");
//     if (rb->stats.mode == NR_RLC_AM) {
//       AssertFatal(rlc_Config->present == NR_RLC_Config_PR_am, "Invalid RLC Config type\n");
//       struct NR_RLC_Config__am *am = rlc_Config->choice.am;
//       int t_reassembly = decode_t_reassembly(am->dl_AM_RLC.t_Reassembly);
//       int t_status_prohibit = decode_t_status_prohibit(am->dl_AM_RLC.t_StatusProhibit);
//       int t_poll_retransmit = decode_t_poll_retransmit(am->ul_AM_RLC.t_PollRetransmit);
//       int poll_pdu = decode_poll_pdu(am->ul_AM_RLC.pollPDU);
//       int poll_byte = decode_poll_byte(am->ul_AM_RLC.pollByte);
//       int max_retx_threshold = decode_max_retx_threshold(am->ul_AM_RLC.maxRetxThreshold);
//       int _sn_field_length;
//       int *sn_field_length = NULL;
//       if (am->dl_AM_RLC.sn_FieldLength) {
//         AssertFatal(am->ul_AM_RLC.sn_FieldLength != NULL, "Cannot handle different sn_FieldLength for DL and UL\n");
//         if (am->ul_AM_RLC.sn_FieldLength) {
//           AssertFatal(*am->dl_AM_RLC.sn_FieldLength == *am->ul_AM_RLC.sn_FieldLength,
//                       "Cannot handle different sn_FieldLength for DL and UL\n");
//           _sn_field_length = decode_sn_field_length_am(*am->dl_AM_RLC.sn_FieldLength);
//           sn_field_length = &_sn_field_length;
//         }
//       } else
//         AssertFatal(am->ul_AM_RLC.sn_FieldLength == NULL, "Cannot handle different sn_FieldLength for DL and UL\n");
//       nr_rlc_entity_am_reconfigure(rb,
//                                    t_poll_retransmit,
//                                    t_reassembly,
//                                    t_status_prohibit,
//                                    poll_pdu,
//                                    poll_byte,
//                                    max_retx_threshold,
//                                    sn_field_length);
//     } else { // UM
//       AssertFatal(rlc_Config->present == NR_RLC_Config_PR_um_Bi_Directional, "Invalid RLC Config type\n");
//       struct NR_RLC_Config__um_Bi_Directional *um = rlc_Config->choice.um_Bi_Directional;
//       int t_reassembly = decode_t_reassembly(um->dl_UM_RLC.t_Reassembly);
//       int _sn_field_length;
//       int *sn_field_length = NULL;
//       if (um->dl_UM_RLC.sn_FieldLength) {
//         AssertFatal(um->ul_UM_RLC.sn_FieldLength != NULL, "Cannot handle different sn_FieldLength for DL and UL\n");
//         if (um->ul_UM_RLC.sn_FieldLength) {
//           AssertFatal(*um->dl_UM_RLC.sn_FieldLength == *um->ul_UM_RLC.sn_FieldLength,
//                       "Cannot handle different sn_FieldLength for DL and UL\n");
//           _sn_field_length = decode_sn_field_length_um(*um->dl_UM_RLC.sn_FieldLength);
//           sn_field_length = &_sn_field_length;
//         }
//       } else
//         AssertFatal(um->ul_UM_RLC.sn_FieldLength == NULL, "Cannot handle different sn_FieldLength for DL and UL\n");
//       nr_rlc_entity_um_reconfigure(rb, t_reassembly, sn_field_length);
//     }
//   } else {
//     AssertFatal(rb->stats.mode == NR_RLC_AM, "Invalid RLC mode\n");
//     // default values as in 9.2.1 of 38.331
//     int sn_field_length = 12;
//     nr_rlc_entity_am_reconfigure(rb,
//                                  45, //t_poll_retransmit
//                                  35, //t_reassembly
//                                  0, //t_status_prohibit
//                                  -1, //poll_pdu
//                                  -1, //poll_byte
//                                  8, //max_retx_threshold
//                                  &sn_field_length);
//   }
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

// void nr_rlc_add_srb(int ue_id, int srb_id, const NR_RLC_BearerConfig_t *rlc_BearerConfig)
// {
//   struct NR_RLC_Config *r = rlc_BearerConfig->rlc_Config;
//   int t_status_prohibit;
//   int t_poll_retransmit;
//   int poll_pdu;
//   int poll_byte;
//   int max_retx_threshold;
//   int t_reassembly;
//   int sn_field_length;

//   LOG_D(RLC, "Trying to add SRB %d\n", srb_id);
//   AssertFatal(srb_id > 0 && srb_id < 4,
//               "Invalid srb id %d\n", srb_id);

//   if (r && r->present == NR_RLC_Config_PR_am) {
//     struct NR_RLC_Config__am *am;
//     am = r->choice.am;
//     t_reassembly = decode_t_reassembly(am->dl_AM_RLC.t_Reassembly);
//     t_status_prohibit = decode_t_status_prohibit(am->dl_AM_RLC.t_StatusProhibit);
//     t_poll_retransmit = decode_t_poll_retransmit(am->ul_AM_RLC.t_PollRetransmit);
//     poll_pdu = decode_poll_pdu(am->ul_AM_RLC.pollPDU);
//     poll_byte = decode_poll_byte(am->ul_AM_RLC.pollByte);
//     max_retx_threshold = decode_max_retx_threshold(am->ul_AM_RLC.maxRetxThreshold);
//     if (*am->dl_AM_RLC.sn_FieldLength != *am->ul_AM_RLC.sn_FieldLength) {
//       LOG_E(RLC, "%s:%d:%s: fatal\n", __FILE__, __LINE__, __FUNCTION__);
//       exit(1);
//     }
//     sn_field_length = decode_sn_field_length_am(*am->dl_AM_RLC.sn_FieldLength);
//   } else {
//     // default values as in 9.2.1 of 38.331
//     t_reassembly = 35;
//     t_status_prohibit = 0;
//     t_poll_retransmit = 45;
//     poll_pdu = -1;
//     poll_byte = -1;
//     max_retx_threshold = 8;
//     sn_field_length = 12;
//   }

//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
//   AssertFatal(rlc_BearerConfig->servedRadioBearer &&
//               (rlc_BearerConfig->servedRadioBearer->present ==
//               NR_RLC_BearerConfig__servedRadioBearer_PR_srb_Identity),
//               "servedRadioBearer for SRB mandatory present when setting up an SRB RLC entity\n");
//   int local_id = rlc_BearerConfig->logicalChannelIdentity - 1; // LCID 0 for SRB 0 not mapped
//   ue->lcid2rb[local_id].type = NR_LCID_SRB;
//   ue->lcid2rb[local_id].choice.srb_id = rlc_BearerConfig->servedRadioBearer->choice.srb_Identity;
//   if (ue->srb[srb_id-1] != NULL) {
//     LOG_E(RLC, "SRB %d already exists for UE %d, do nothing\n", srb_id, ue_id);
//   } else {
//     nr_rlc_entity_t *nr_rlc_am = new_nr_rlc_entity_am(RLC_RX_MAXSIZE,
//                                                       RLC_TX_MAXSIZE,
//                                                       deliver_sdu, ue,
//                                                       successful_delivery, ue,
//                                                       max_retx_reached, ue,
//                                                       t_poll_retransmit,
//                                                       t_reassembly, t_status_prohibit,
//                                                       poll_pdu, poll_byte, max_retx_threshold,
//                                                       sn_field_length);
//     nr_rlc_ue_add_srb_rlc_entity(ue, srb_id, nr_rlc_am);

//     LOG_I(RLC, "Added srb %d to UE %d\n", srb_id, ue_id);
//   }
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

// static void add_drb_am(int ue_id, int drb_id, const NR_RLC_BearerConfig_t *rlc_BearerConfig)
// {
//   struct NR_RLC_Config *r = rlc_BearerConfig->rlc_Config;

//   int t_status_prohibit;
//   int t_poll_retransmit;
//   int poll_pdu;
//   int poll_byte;
//   int max_retx_threshold;
//   int t_reassembly;
//   int sn_field_length;

//   AssertFatal(drb_id > 0 && drb_id <= MAX_DRBS_PER_INST,
//               "Invalid DRB ID %d\n", drb_id);

//   switch (r->present) {
//   case NR_RLC_Config_PR_am: {
//     struct NR_RLC_Config__am *am;
//     am = r->choice.am;
//     t_reassembly       = decode_t_reassembly(am->dl_AM_RLC.t_Reassembly);
//     t_status_prohibit  = decode_t_status_prohibit(am->dl_AM_RLC.t_StatusProhibit);
//     t_poll_retransmit  = decode_t_poll_retransmit(am->ul_AM_RLC.t_PollRetransmit);
//     poll_pdu           = decode_poll_pdu(am->ul_AM_RLC.pollPDU);
//     poll_byte          = decode_poll_byte(am->ul_AM_RLC.pollByte);
//     max_retx_threshold = decode_max_retx_threshold(am->ul_AM_RLC.maxRetxThreshold);
//     if (*am->dl_AM_RLC.sn_FieldLength != *am->ul_AM_RLC.sn_FieldLength) {
//       LOG_E(RLC, "%s:%d:%s: fatal\n", __FILE__, __LINE__, __FUNCTION__);
//       exit(1);
//     }
//     sn_field_length    = decode_sn_field_length_am(*am->dl_AM_RLC.sn_FieldLength);
//     break;
//   }
//   default:
//     LOG_E(RLC, "%s:%d:%s: fatal error\n", __FILE__, __LINE__, __FUNCTION__);
//     exit(1);
//   }

//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
//   AssertFatal(rlc_BearerConfig->servedRadioBearer &&
//               (rlc_BearerConfig->servedRadioBearer->present ==
//               NR_RLC_BearerConfig__servedRadioBearer_PR_drb_Identity),
//               "servedRadioBearer for DRB mandatory present when setting up an SRB RLC entity\n");
//   int local_id = rlc_BearerConfig->logicalChannelIdentity - 1; // LCID 0 for SRB 0 not mapped
//   ue->lcid2rb[local_id].type = NR_LCID_DRB;
//   ue->lcid2rb[local_id].choice.drb_id = rlc_BearerConfig->servedRadioBearer->choice.drb_Identity;
//   if (ue->drb[drb_id-1] != NULL) {
//     LOG_E(RLC, "DRB %d already exists for UE %d, do nothing\n", drb_id, ue_id);
//   } else {
//     nr_rlc_entity_t *nr_rlc_am = new_nr_rlc_entity_am(RLC_RX_MAXSIZE,
//                                                       RLC_TX_MAXSIZE,
//                                                       deliver_sdu, ue,
//                                                       successful_delivery, ue,
//                                                       max_retx_reached, ue,
//                                                       t_poll_retransmit,
//                                                       t_reassembly, t_status_prohibit,
//                                                       poll_pdu, poll_byte, max_retx_threshold,
//                                                       sn_field_length);
//     nr_rlc_ue_add_drb_rlc_entity(ue, drb_id, nr_rlc_am);

//     LOG_I(RLC, "Added drb %d to UE %d\n", drb_id, ue_id);
//   }
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

// static void add_drb_um(int ue_id, int drb_id, const NR_RLC_BearerConfig_t *rlc_BearerConfig)
// {
//   struct NR_RLC_Config *r = rlc_BearerConfig->rlc_Config;

//   int sn_field_length;
//   int t_reassembly;

//   AssertFatal(drb_id > 0 && drb_id <= MAX_DRBS_PER_INST,
//               "Invalid DRB ID %d\n", drb_id);

//   switch (r->present) {
//   case NR_RLC_Config_PR_um_Bi_Directional: {
//     struct NR_RLC_Config__um_Bi_Directional *um;
//     um = r->choice.um_Bi_Directional;
//     t_reassembly = decode_t_reassembly(um->dl_UM_RLC.t_Reassembly);
//     if (*um->dl_UM_RLC.sn_FieldLength != *um->ul_UM_RLC.sn_FieldLength) {
//       LOG_E(RLC, "%s:%d:%s: fatal\n", __FILE__, __LINE__, __FUNCTION__);
//       exit(1);
//     }
//     sn_field_length = decode_sn_field_length_um(*um->dl_UM_RLC.sn_FieldLength);
//     break;
//   }
//   default:
//     LOG_E(RLC, "%s:%d:%s: fatal error\n", __FILE__, __LINE__, __FUNCTION__);
//     exit(1);
//   }

//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
//   AssertFatal(rlc_BearerConfig->servedRadioBearer &&
//               (rlc_BearerConfig->servedRadioBearer->present ==
//               NR_RLC_BearerConfig__servedRadioBearer_PR_drb_Identity),
//               "servedRadioBearer for DRB mandatory present when setting up an SRB RLC entity\n");
//   int local_id = rlc_BearerConfig->logicalChannelIdentity - 1; // LCID 0 for SRB 0 not mapped
//   ue->lcid2rb[local_id].type = NR_LCID_DRB;
//   ue->lcid2rb[local_id].choice.drb_id = rlc_BearerConfig->servedRadioBearer->choice.drb_Identity;
//   if (ue->drb[drb_id-1] != NULL) {
//     LOG_E(RLC, "DEBUG add_drb_um: warning DRB %d already exist for ue %d, do nothing\n", drb_id, ue_id);
//   } else {
//     nr_rlc_entity_t *nr_rlc_um = new_nr_rlc_entity_um(RLC_RX_MAXSIZE,
//                                                       RLC_TX_MAXSIZE,
//                                                       deliver_sdu, ue,
//                                                       t_reassembly,
//                                                       sn_field_length);
//     nr_rlc_ue_add_drb_rlc_entity(ue, drb_id, nr_rlc_um);

//     LOG_D(RLC, "Added drb %d to UE %d\n", drb_id, ue_id);
//   }
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

// void nr_rlc_add_drb(int ue_id, int drb_id, const NR_RLC_BearerConfig_t *rlc_BearerConfig)
// {
//   switch (rlc_BearerConfig->rlc_Config->present) {
//   case NR_RLC_Config_PR_am:
//     add_drb_am(ue_id, drb_id, rlc_BearerConfig);
//     break;
//   case NR_RLC_Config_PR_um_Bi_Directional:
//     add_drb_um(ue_id, drb_id, rlc_BearerConfig);
//     break;
//   default:
//     LOG_E(RLC, "Fatal: unhandled DRB type\n");
//     exit(1);
//   }
//   LOG_I(RLC, "Added DRB to UE %d\n", ue_id);
// }

// struct srb0_data {
//   int ue_id;
//   void *data;
//   void (*send_initial_ul_rrc_message)(int ue_id, const uint8_t *sdu, sdu_size_t sdu_len, void *data);
// };

// void deliver_sdu_srb0(void *deliver_sdu_data, struct nr_rlc_entity_t *entity,
//                       char *buf, int size)
// {
//   struct srb0_data *s0 = (struct srb0_data *)deliver_sdu_data;
//   s0->send_initial_ul_rrc_message(s0->ue_id, (unsigned char *)buf, size, s0->data);
// }

bool nr_rlc_activate_srb0(nr_rlc_t *rlc,
                          int ue_id,
                          void (*send_initial_ul_rrc_message)(int ue_id, const uint8_t *sdu, int32_t sdu_len, void *data))
{
  rlc->id = ue_id;
  // nr_rlc_manager_lock(nr_rlc_ue_manager);
  // nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
  // if (ue->srb0 != NULL) {
  //   LOG_W(RLC, "SRB0 already exists for UE %x, do nothing\n", ue_id);
  //   nr_rlc_manager_unlock(nr_rlc_ue_manager);
  //   return false;
  // }
  // struct srb0_data *srb0_data = calloc(1, sizeof(struct srb0_data));
  // AssertFatal(srb0_data, "out of memory\n");

  // srb0_data->ue_id = ue_id;
  // srb0_data->data = data;
  // srb0_data->send_initial_ul_rrc_message = send_initial_ul_rrc_message;

  if (rlc->srb[0] == NULL) {
    nr_rlc_entity_t *nr_rlc_tm = new_nr_rlc_entity_tm(10000, deliver_sdu_srb0, (void *)rlc);
    // nr_rlc_ue_add_srb_rlc_entity(ue, 0, nr_rlc_tm);
    rlc->srb[0] = nr_rlc_tm;
  }

  rlc->srb[0]->is_active = true;

  LOG_I(RLC, "Activated srb0 for UE %d\n", rlc->id);
  // nr_rlc_manager_unlock(nr_rlc_ue_manager);
  return true;
}

// void nr_rlc_remove_ue(int ue_id)
// {
//   LOG_W(RLC, "Remove UE %d\n", ue_id);
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_manager_remove_ue(nr_rlc_ue_manager, ue_id);
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

// bool nr_rlc_update_id(int from_id, int to_id)
// {
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, from_id);
//   if (ue == NULL) {
//     nr_rlc_manager_unlock(nr_rlc_ue_manager);
//     LOG_E(RLC, "Cannot find RLC entity for UE %d\n", from_id);
//     return false;
//   }
//   ue->ue_id = to_id;
//   LOG_I(RLC, "Update old UE ID %d context to ID %d\n", from_id, to_id);
//   /* re-establish RLC for SRB1: according to 5.3.7.4 of TS 38.331 */
//   if (ue->srb[0]) {
//     LOG_I(RLC, "Re-establish RLC for SRB 1\n");
//     ue->srb[0]->reestablishment(ue->srb[0]);
//   }
//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
//   return true;
// }

// /**
//  * @brief This function is for testing purposes.
//  *        Re-establishment is triggered by resetting RLC counters of the bearer,
//  *        which leads to UE reaching maximum RLC retransmissions, RLF detection
//  *        and RRC triggering re-sync. It is assumed that there is ongoing traffic on the bearer.
//  *        - With COTS UEs, triggers re-establishment on SRB 1, where periodical measurement reports are sent.
//  *        - With OAI UE, triggers re-establishment on DRB 1, assuming there is ongoing data traffic.
//  */
// void nr_rlc_test_trigger_reestablishment(int ue_id)
// {
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);
//   if (ue == NULL) {
//     nr_rlc_manager_unlock(nr_rlc_ue_manager);
//     LOG_E(RLC, "Cannot find RLC entity for UE %04x\n", ue_id);
//     return;
//   }
//   /* we simply assume the SRB exists, because the scheduler creates it as soon
//    * as the UE context is created. */
//   nr_rlc_entity_t *ent = ue->srb[0];
//   ent->reestablishment(ent);
//   /* Trigger re-establishment on OAI UE */
//   nr_rlc_entity_t *drb = ue->drb[0];
//   if (drb) {
//     drb->reestablishment(drb);
//   } else {
//     LOG_W(RLC, "DRB[0] is NULL for UE %04x\n", ue_id);
//   }

//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

// void nr_rlc_ms_tick(void)
// {
//   lock_nr_rlc_current_time();
//   nr_rlc_current_time++;
//   unlock_nr_rlc_current_time();
// }

// void nr_rlc_activate_avg_time_to_tx(const int ue_id,
//                                     const logical_chan_id_t channel_id,
//                                     const bool is_on)
// {
//   nr_rlc_entity_t *rb;
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);

//   switch (channel_id) {
//   case 1 ... 3: rb = ue->srb[channel_id - 1]; break;
//   case 4 ... 8: rb = ue->drb[channel_id - 4]; break;
//   default:      rb = NULL;                    break;
//   }

//   if (rb != NULL) {
//     rb->avg_time_is_on = is_on;
//     time_average_reset(rb->txsdu_avg_time_to_tx);
//   } else {
//     LOG_E(RLC, "Radio Bearer (channel ID %d) is NULL for UE %d\n", channel_id, ue_id);
//   }

//   nr_rlc_manager_unlock(nr_rlc_ue_manager);
// }

// /* returns false in case of error, true if everything ok */
// bool nr_rlc_get_statistics(int ue_id, int srb_flag, int rb_id, nr_rlc_statistics_t *out)
// {
//   bool ret;
//   nr_rlc_manager_lock(nr_rlc_ue_manager);
//   nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);

//   nr_rlc_entity_t *rb = NULL;

//   if (srb_flag) {
//     if (rb_id >= 1 && rb_id <= 2)
//       rb = ue->srb[rb_id - 1];
//   } else {
//     if (rb_id >= 1 && rb_id <= 5)
//       rb = ue->drb[rb_id - 1];
//   }

//   if (rb != NULL) {
//     rb->get_stats(rb, out);
//     ret = true;

//     // Patch buffer status using OAI results (no need to change anything in the RB)
//     // rb->set_time(rb, get_nr_rlc_current_time());
//     nr_rlc_entity_buffer_status_t oai_stat = rb->buffer_status(rb, 1000*1000);
//     out->rxbuf_occ_bytes = oai_stat.status_size;
//     out->txbuf_occ_bytes = oai_stat.tx_size + oai_stat.retx_size;
//   } else {
//     ret = false;
//   }

//   nr_rlc_manager_unlock(nr_rlc_ue_manager);

//   return ret;
// }

void nr_rlc_srb_recv_sdu(nr_rlc_t *rlc, const int ue_id, const logical_chan_id_t channel_id, unsigned char *buf, int size)
{
  // T(T_ENB_RLC_DL, T_INT(0), T_INT(ue_id), T_INT(0), T_INT(size));

  // nr_rlc_manager_lock(nr_rlc_ue_manager);
  // nr_rlc_t *ue = nr_rlc_manager_get_ue(nr_rlc_ue_manager, ue_id);

  nr_rlc_entity_t *rb = rlc->srb[channel_id];

  AssertFatal(rb != NULL, "SDU sent to unknown RB UE-ID %d SRB %d\n", ue_id, channel_id);

  rb->set_time(rb, rlc->nr_rlc_current_time);
  rb->recv_sdu(rb, (char *)buf, size, -1);

  // nr_rlc_manager_unlock(nr_rlc_ue_manager);
}

static void deliver_sdu(void *deliver_sdu_data, struct nr_rlc_entity_t *entity, char *buf, int size) {
  (void)deliver_sdu_data;
  (void)entity;
  LOG_D(RLC, "Got packet from RLC with size %d\n", size);
  // LOG_BUF(RLC, buf, size);
}


// Приём только MSG4 на UE от gNB
static void deliver_sdu_srb1(void *deliver_sdu_data, struct nr_rlc_entity_t *entity, char *buf, int size) {

  LOG_D(RLC, "SRB1: Got packet from RLC with size %d\n", size);
  // LOG_BUF(RLC, buf, size);
}

static void (*deliver_sdu_srbs[MAX_SRBS_PER_INST])(void *deliver_sdu_data, struct nr_rlc_entity_t *entity, char *buf, int size) = 
{
  deliver_sdu_srb0,
  deliver_sdu_srb1,
  deliver_sdu,
  deliver_sdu
};

void sdu_successful_delivery(void *sdu_successful_delivery_data,
                             struct nr_rlc_entity_t *entity,
                             int sdu_id) {
  (void)sdu_successful_delivery_data;
  (void)entity;
  LOG_D(RLC, "Got successful delivery from sdu id %d\n", sdu_id);
}

void max_retx_reached(void *max_retx_reached_data,
                      struct nr_rlc_entity_t *entity) {
  (void)entity;
  /* RLF (max RLC retransmissions): notify the layer that owns this RLC
   * instance so it can react. On the gNB side the handler is registered per
   * UE at UE creation (see get_new_nr_ue_inst()); the second argument is the
   * reporting nr_rlc_t instance itself, which the gNB uses as an identity
   * token to make sure it only releases the UE context that actually still
   * owns this RLC (no use-after-free / release of an already-removed UE or
   * of a freshly re-attached UE that reused the RNTI).
   *
   * The UE-side instance (ue->stack.rlc) also registers a handler (see
   * nr_ue_app_init()), which is the UE's own mirror of the gNB-side RLF: when
   * the UE cannot get its UL RLC delivered (small RLC timers / lost link), the
   * UE declares RLF and re-attaches instead of silently waiting in
   * UE_CONNECTED.  There rnti is 0 (no gNB-side RNTI), so the gate here is
   * simply "a handler is wired", not "rnti is valid". */
  nr_rlc_t *rlc = (nr_rlc_t *)max_retx_reached_data;
  if (rlc != NULL && rlc->rlf_handler != NULL) {
    LOG_W(RLC, "UE %04x: RLF detected (max RLC retx), notifying MAC\n", rlc->rnti);
    rlc->rlf_handler(rlc->rnti, rlc);
  } else {
    LOG_W(RLC, "Got max retx reached (no RLF handler registered)\n");
  }
}

void print_nr_rlc_entity_stats(const char* title, const nr_rlc_statistics_t* stats) {

  printf("\n=== %s RLC Statistics ===\n", title);
    
    // Режим работы
    const char* mode_str = "Unknown";
    switch(stats->mode) {
        case RLC_MODE_TM: mode_str = "TM"; break;
        case RLC_MODE_UM: mode_str = "UM"; break;
        case RLC_MODE_AM: mode_str = "AM"; break;
    }
    printf("Mode: %s\n\n", mode_str);
    
    // TX PDU статистика
    printf("TX PDU Stats:\n");
    printf("  PDUs transmitted:       %10u packets\n", stats->txpdu_pkts);
    printf("  Bytes transmitted:      %10u bytes\n", stats->txpdu_bytes);
    printf("  Avg wait time:          %10u ms\n", stats->txpdu_wt_ms);
    printf("  PDUs dropped:           %10u packets\n", stats->txpdu_dd_pkts);
    printf("  Bytes dropped:          %10u bytes\n", stats->txpdu_dd_bytes);
    printf("  PDUs retransmitted:     %10u packets\n", stats->txpdu_retx_pkts);
    printf("  Bytes retransmitted:    %10u bytes\n", stats->txpdu_retx_bytes);
    printf("  PDUs segmented:         %10u\n", stats->txpdu_segmented);
    printf("  Status PDUs sent:       %10u packets\n", stats->txpdu_status_pkts);
    printf("  Status bytes sent:      %10u bytes\n", stats->txpdu_status_bytes);
    printf("  TX buffer occupancy:    %10u bytes\n", stats->txbuf_occ_bytes);
    printf("  TX buffer packets:      %10u packets\n\n", stats->txbuf_occ_pkts);
    
    // RX PDU статистика
    printf("RX PDU Stats:\n");
    printf("  PDUs received:          %10u packets\n", stats->rxpdu_pkts);
    printf("  Bytes received:         %10u bytes\n", stats->rxpdu_bytes);
    printf("  Duplicate PDUs:         %10u packets\n", stats->rxpdu_dup_pkts);
    printf("  Duplicate bytes:        %10u bytes\n", stats->rxpdu_dup_bytes);
    printf("  PDUs dropped:           %10u packets\n", stats->rxpdu_dd_pkts);
    printf("  Bytes dropped:          %10u bytes\n", stats->rxpdu_dd_bytes);
    printf("  Out-of-window PDUs:     %10u packets\n", stats->rxpdu_ow_pkts);
    printf("  Out-of-window bytes:    %10u bytes\n", stats->rxpdu_ow_bytes);
    printf("  Status PDUs received:   %10u packets\n", stats->rxpdu_status_pkts);
    printf("  Status bytes received:  %10u bytes\n", stats->rxpdu_status_bytes);
    printf("  RX buffer occupancy:    %10u bytes\n", stats->rxbuf_occ_bytes);
    printf("  RX buffer packets:      %10u packets\n\n", stats->rxbuf_occ_pkts);
    
    // TX SDU статистика
    printf("TX SDU Stats:\n");
    printf("  SDUs delivered:         %10u packets\n", stats->txsdu_pkts);
    printf("  SDU bytes delivered:    %10lu bytes\n", stats->txsdu_bytes);
    printf("  Avg time to TX:         %10.2f μs\n", stats->txsdu_avg_time_to_tx);
    printf("  Current HOL delay:      %10u μs\n\n", stats->txsdu_wt_us);
    
    // RX SDU статистика
    printf("RX SDU Stats:\n");
    printf("  SDUs received:          %10u packets\n", stats->rxsdu_pkts);
    printf("  SDU bytes received:     %10lu bytes\n", stats->rxsdu_bytes);
    printf("  SDUs dropped:           %10u packets\n", stats->rxsdu_dd_pkts);
    printf("  SDU bytes dropped:      %10u bytes\n", stats->rxsdu_dd_bytes);
}

/* Дефолты генератора трафика (используются, если поле в конфиге не задано). */
#define NR_RLC_TRAFFIC_DEFAULT_PKT_SIZE 1500   /* MTU, TR 38.913 */
#define NR_RLC_TRAFFIC_DEFAULT_PKT_MIN  100
#define NR_RLC_TRAFFIC_DEFAULT_RATE_PPS 1000.0
#define NR_RLC_TRAFFIC_DEFAULT_PARETO_A 1.5
#define NR_RLC_TRAFFIC_DEFAULT_ON_MS    200.0
#define NR_RLC_TRAFFIC_DEFAULT_OFF_MS   400.0
/* Минимальная средняя длительность ON/OFF-фазы (мс) для TRAFFIC_ONOFF.
 * Защита от вырожденного цикла в генераторе трафика: при mean ≈ 0 разыгранная
 * фаза тоже ≈ 0, и `while (phase_left <= 0)` за один слот делал миллионы
 * переключений ON/OFF — прогон фактически зависал (фаза «съедалась» быстрее,
 * чем разыгрывалась). 0.01 мс = 10 мкс при μ=3 (слот 125 мкс), т.е. минимум на
 * порядок короче слота; скважность traffic_on_ratio при клампе сохраняется. */
#define NR_RLC_TRAFFIC_MIN_PHASE_MS     0.01

/* forward declarations: определены в секции генератора трафика ниже. */
static void rlc_traffic_rng_seed(nr_rlc_entity_t *rb, uint32_t seed, uint32_t rb_id);
static inline uint32_t rlc_traffic_rand(nr_rlc_entity_t *rb);
static double rlc_traffic_expo_ms(nr_rlc_entity_t *rb, bool on_phase);

/* Скопировать параметры трафика из конфига RB в сущность (с дефолтами) и
 * засидировать её генератор трафика (seed инстанса + id RB). */
static void rlc_apply_traffic_cfg(nr_rlc_entity_t *rb, const rlc_entity_conf_t *cfg,
                                  uint32_t seed, uint32_t rb_id)
{
  if (rb == NULL || cfg == NULL)
    return;
  rlc_traffic_rng_seed(rb, seed, rb_id);
  rb->traffic_mode         = cfg->traffic_mode;
  rb->traffic_pkt_size     = cfg->traffic_pkt_size > 0
                                 ? cfg->traffic_pkt_size
                                 : NR_RLC_TRAFFIC_DEFAULT_PKT_SIZE;
  rb->traffic_pkt_size_min = cfg->traffic_pkt_size_min > 0
                                 ? cfg->traffic_pkt_size_min
                                 : NR_RLC_TRAFFIC_DEFAULT_PKT_MIN;
  rb->traffic_rate_pps     = cfg->traffic_rate_pps > 0.0
                                 ? cfg->traffic_rate_pps
                                 : NR_RLC_TRAFFIC_DEFAULT_RATE_PPS;
  rb->traffic_pareto_alpha = cfg->traffic_pareto_alpha > 0.0
                                 ? cfg->traffic_pareto_alpha
                                 : NR_RLC_TRAFFIC_DEFAULT_PARETO_A;
  rb->traffic_acc          = 0.0;

  /* ON/OFF: длительности фаз. Если ratio не задан, выводим из средних.
   * Значения ниже NR_RLC_TRAFFIC_MIN_PHASE_MS клампим снизу (не подменяем
   * дефолтом): иначе разыгранная фаза вырождается и цикл переключений
   * в TRAFFIC_ONOFF фактически не завершается. */
  double on_ms  = (cfg->traffic_on_mean_ms > 0.0)
                      ? cfg->traffic_on_mean_ms
                      : NR_RLC_TRAFFIC_DEFAULT_ON_MS;
  double off_ms = (cfg->traffic_off_mean_ms > 0.0)
                      ? cfg->traffic_off_mean_ms
                      : NR_RLC_TRAFFIC_DEFAULT_OFF_MS;
  if (on_ms < NR_RLC_TRAFFIC_MIN_PHASE_MS)
    on_ms = NR_RLC_TRAFFIC_MIN_PHASE_MS;
  if (off_ms < NR_RLC_TRAFFIC_MIN_PHASE_MS)
    off_ms = NR_RLC_TRAFFIC_MIN_PHASE_MS;
  rb->traffic_on_mean_ms  = on_ms;
  rb->traffic_off_mean_ms = off_ms;
  /* Парето-фазы (немарковский источник, работа разд. 7.4а): α > 1 = включено,
   * иначе экспоненциальные фазы (прежнее поведение). */
  rb->traffic_onoff_pareto_alpha = (cfg->traffic_onoff_pareto_alpha > 1.0)
                                       ? cfg->traffic_onoff_pareto_alpha : 0.0;
  double ratio = cfg->traffic_on_ratio;
  if (!(ratio > 0.0 && ratio < 1.0)) {
    ratio = rb->traffic_on_mean_ms / (rb->traffic_on_mean_ms + rb->traffic_off_mean_ms);
    if (!(ratio > 0.0 && ratio < 1.0))
      ratio = 0.33;
  }
  rb->traffic_on_ratio = ratio;
  /* Фаза при старте случайна, но с вероятностью ratio — «ON»: иначе все UE
   * начинают синхронно в OFF и первые секунды UL пуст. */
  rb->traffic_on = (rlc_traffic_rand(rb) / ((double)UINT32_MAX + 1.0)) < ratio;
  rb->traffic_phase_left_ms = rlc_traffic_expo_ms(rb, rb->traffic_on);
}

nr_rlc_t *new_nr_rlc_entity(rlc_config_t *rlc_cfg) {

  nr_rlc_t *rlc = calloc(1, sizeof(nr_rlc_t));
  if (rlc == NULL) {
    LOG_E(RLC, "Error calloc rlc ue\n");
    return NULL;
  }
  rlc->UE_info = NULL;

  rlc->nr_rlc_current_time = 0;
  rlc->nr_rlc_current_time_slots = 0;
  rlc->slots_in_ms = 8;
  /* Слот-точное время в us (раньше время тикало раз в 1 мс, из-за чего
   * таймеры AM/UM срабатывали с квантованием до целой мс). */
  rlc->slot_duration_us = 1000 / (rlc->slots_in_ms > 0 ? rlc->slots_in_ms : 1);

  // SRBS
  for (int i = 0; i < MAX_SRBS_PER_INST; i++) {
    if (rlc_cfg->srb[i] == NULL) {
      continue;
    }
    switch (rlc_cfg->srb[i]->mode) {
      case RLC_MODE_AM:
        rlc->srb[i] = new_nr_rlc_entity_am(rlc_cfg->srb[i]->rx_maxsize, rlc_cfg->srb[i]->tx_maxsize,
                                                deliver_sdu_srbs[i], (void *)rlc,
                                                sdu_successful_delivery, (void *)rlc,
                                                max_retx_reached, (void *)rlc,
                                                rlc_cfg->srb[i]->t_poll_retransmit, rlc_cfg->srb[i]->t_reassembly, rlc_cfg->srb[i]->t_status_prohibit,
                                                rlc_cfg->srb[i]->poll_pdu, rlc_cfg->srb[i]->poll_byte, rlc_cfg->srb[i]->max_retx_threshold,
                                                rlc_cfg->srb[i]->sn_field_length);
        nr_rlc_am_configure_dynamic_timers(rlc->srb[i],
                                           rlc_cfg->srb[i]->dynamic_timers,
                                           rlc_cfg->srb[i]->status_prohibit_alpha,
                                           rlc_cfg->srb[i]->status_prohibit_zero_band_ms,
                                           rlc_cfg->srb[i]->timer_quantum_ms,
                                           rlc_cfg->srb[i]->delta_pr_ms,
                                           rlc_cfg->srb[i]->delta_ra_ms,
                                           (int)rlc_cfg->srb[i]->rtt_source,
                                           rlc_cfg->srb[i]->rtt_offset_ms,
                                           rlc_cfg->srb[i]->rtt_ewma_beta,
                                           rlc_cfg->srb[i]->t_reassembly_min,
                                           rlc_cfg->srb[i]->t_reassembly_max,
                                           rlc_cfg->srb[i]->t_poll_retransmit_min,
                                           rlc_cfg->srb[i]->t_poll_retransmit_max,
                                           rlc_cfg->srb[i]->t_status_prohibit_min,
                                           rlc_cfg->srb[i]->t_status_prohibit_max);
        /* Потолок TX-очереди (0 = выключен, поведение прежнее): см.
         * rlc_config.h/rlc_entity_conf_t.tx_queue_cap_bytes. */
        nr_rlc_am_configure_tx_queue_cap(rlc->srb[i],
                                         rlc_cfg->srb[i]->tx_queue_cap_bytes);
      break;
      case RLC_MODE_UM:
         rlc->srb[i] = new_nr_rlc_entity_um(rlc_cfg->srb[i]->rx_maxsize, rlc_cfg->srb[i]->tx_maxsize,
                                                deliver_sdu_srbs[i], (void *)rlc,
                                                rlc_cfg->srb[i]->t_reassembly,
                                                rlc_cfg->srb[i]->sn_field_length);
      break;        
      case RLC_MODE_TM:
        rlc->srb[i] = new_nr_rlc_entity_tm(rlc_cfg->srb[i]->tx_maxsize,
                                                deliver_sdu_srbs[i], (void *)rlc);  
      break;
      default:
        rlc->srb[i] = NULL;
    }
    rlc_apply_traffic_cfg(rlc->srb[i], rlc_cfg->srb[i], rlc_cfg->seed, (uint32_t)i);
  }

  // DRBS
  for (int i = 0; i < MAX_DRBS_PER_INST; i++) {
    if (rlc_cfg->drb[i] == NULL) {
      continue;
    }
    switch (rlc_cfg->drb[i]->mode) {
      case RLC_MODE_AM:
        rlc->drb[i] = new_nr_rlc_entity_am(rlc_cfg->drb[i]->rx_maxsize, rlc_cfg->drb[i]->tx_maxsize,
                                                deliver_sdu, (void *)rlc,
                                                sdu_successful_delivery, (void *)rlc,
                                                max_retx_reached, (void *)rlc,
                                                rlc_cfg->drb[i]->t_poll_retransmit, rlc_cfg->drb[i]->t_reassembly, rlc_cfg->drb[i]->t_status_prohibit,
                                                rlc_cfg->drb[i]->poll_pdu, rlc_cfg->drb[i]->poll_byte, rlc_cfg->drb[i]->max_retx_threshold,
                                                rlc_cfg->drb[i]->sn_field_length);
        nr_rlc_am_configure_dynamic_timers(rlc->drb[i],
                                           rlc_cfg->drb[i]->dynamic_timers,
                                           rlc_cfg->drb[i]->status_prohibit_alpha,
                                           rlc_cfg->drb[i]->status_prohibit_zero_band_ms,
                                           rlc_cfg->drb[i]->timer_quantum_ms,
                                           rlc_cfg->drb[i]->delta_pr_ms,
                                           rlc_cfg->drb[i]->delta_ra_ms,
                                           (int)rlc_cfg->drb[i]->rtt_source,
                                           rlc_cfg->drb[i]->rtt_offset_ms,
                                           rlc_cfg->drb[i]->rtt_ewma_beta,
                                           rlc_cfg->drb[i]->t_reassembly_min,
                                           rlc_cfg->drb[i]->t_reassembly_max,
                                           rlc_cfg->drb[i]->t_poll_retransmit_min,
                                           rlc_cfg->drb[i]->t_poll_retransmit_max,
                                           rlc_cfg->drb[i]->t_status_prohibit_min,
                                           rlc_cfg->drb[i]->t_status_prohibit_max);
        /* Потолок TX-очереди (0 = выключен, поведение прежнее). */
        nr_rlc_am_configure_tx_queue_cap(rlc->drb[i],
                                         rlc_cfg->drb[i]->tx_queue_cap_bytes);
      break;
      case RLC_MODE_UM:
         rlc->drb[i] = new_nr_rlc_entity_um(rlc_cfg->drb[i]->rx_maxsize, rlc_cfg->drb[i]->tx_maxsize,
                                                deliver_sdu, (void *)rlc,
                                                rlc_cfg->drb[i]->t_reassembly,
                                                rlc_cfg->drb[i]->sn_field_length);
      break;        
      case RLC_MODE_TM:
        rlc->drb[i] = new_nr_rlc_entity_tm(rlc_cfg->drb[i]->tx_maxsize,
                                                deliver_sdu, (void *)rlc);  
      break;
      default:
        rlc->drb[i] = NULL;
    }
    rlc_apply_traffic_cfg(rlc->drb[i], rlc_cfg->drb[i], rlc_cfg->seed,
                          (uint32_t)(MAX_SRBS_PER_INST + i));
  }

  return rlc;
}

/* Пере-сидировать генератор трафика ВСЕХ сущностей (SRB+DRB) инстанса.
 * Нужно там, где один rlc_config_t используется для нескольких UE (gNB-side
 * per-UE RLC): после создания инстанса сюда передаётся уникальный per-UE seed,
 * иначе все UE получили бы одинаковый поток пакетов. */
void nr_rlc_set_traffic_seed(nr_rlc_t *rlc, uint32_t seed)
{
  if (!rlc)
    return;
  for (int i = 0; i < MAX_SRBS_PER_INST; i++)
    rlc_traffic_rng_seed(rlc->srb[i], seed, (uint32_t)i);
  for (int i = 0; i < MAX_DRBS_PER_INST; i++)
    rlc_traffic_rng_seed(rlc->drb[i], seed, (uint32_t)(MAX_SRBS_PER_INST + i));
}

/* Адаптировать таймеры ВСЕХ AM-сущностей (SRB+DRB) инстанса RLC к текущему
 * RTT (мс). Сущности с выключенной динамикой игнорируются -> статические
 * таймеры не трогаются. Вызывается моделью при изменении delay_slots. */
void nr_rlc_adapt_am_timers(nr_rlc_t *rlc, double rtt_ms)
{
  if (!rlc)
    return;
  for (int i = 0; i < MAX_SRBS_PER_INST; i++)
    if (rlc->srb[i] && rlc->srb[i]->stats.mode == NR_RLC_AM)
      nr_rlc_am_adapt_timers(rlc->srb[i], rtt_ms);
  for (int i = 0; i < MAX_DRBS_PER_INST; i++)
    if (rlc->drb[i] && rlc->drb[i]->stats.mode == NR_RLC_AM)
      nr_rlc_am_adapt_timers(rlc->drb[i], rtt_ms);
}

/* Сбросить защёлку rlf_reported у ВСЕХ AM-сущностей (SRB+DRB) инстанса RLC.
 * Вызывается UE-стороной при re-attach после RLF: инстанс RLC на UE
 * персистентный (в отличие от gNB, где он создаётся заново на каждый
 * attach), поэтому без сброса следующий эпизод max-retx не был бы доложен. */
void nr_rlc_reset_rlf_reported(nr_rlc_t *rlc)
{
  if (!rlc)
    return;
  for (int i = 0; i < MAX_SRBS_PER_INST; i++)
    if (rlc->srb[i] && rlc->srb[i]->stats.mode == NR_RLC_AM)
      nr_rlc_am_reset_rlf_reported(rlc->srb[i]);
  for (int i = 0; i < MAX_DRBS_PER_INST; i++)
    if (rlc->drb[i] && rlc->drb[i]->stats.mode == NR_RLC_AM)
      nr_rlc_am_reset_rlf_reported(rlc->drb[i]);
}

void nr_rlc_reset_rx_all(nr_rlc_t *rlc)
{
  if (!rlc)
    return;
  for (int i = 0; i < MAX_SRBS_PER_INST; i++)
    if (rlc->srb[i] && rlc->srb[i]->stats.mode == NR_RLC_AM)
      nr_rlc_am_reset_rx(rlc->srb[i]);
  for (int i = 0; i < MAX_DRBS_PER_INST; i++)
    if (rlc->drb[i] && rlc->drb[i]->stats.mode == NR_RLC_AM)
      nr_rlc_am_reset_rx(rlc->drb[i]);
}

static char message[] = "Message to the other RLC AM entity";

/* Re-establish ВСЕ AM-сущности инстанса: состояние TX/RX очищается, SN
 * начинается с 0 (NR RLC, re-establishment). Нужно UE-стороне после RLF:
 * инстанс RLC на UE персистентный, а gNB создаёт новый на каждый attach, поэтому
 * без сброса UE хранит старый rx_next и отбрасывает SN 0 нового инстанса gNB как
 * «старый» → не подтверждает его → gNB poll-retransmit'ит SN 0 до max_retx и
 * снова объявляет RLF (замкнутый цикл: DL деградирует до нуля). */
void nr_rlc_reestablish_all(nr_rlc_t *rlc)
{
  if (!rlc)
    return;
  for (int i = 0; i < MAX_SRBS_PER_INST; i++)
    if (rlc->srb[i] && rlc->srb[i]->stats.mode == NR_RLC_AM &&
        rlc->srb[i]->reestablishment)
      rlc->srb[i]->reestablishment(rlc->srb[i]);
  for (int i = 0; i < MAX_DRBS_PER_INST; i++)
    if (rlc->drb[i] && rlc->drb[i]->stats.mode == NR_RLC_AM &&
        rlc->drb[i]->reestablishment)
      rlc->drb[i]->reestablishment(rlc->drb[i]);
}

/* Отложенный re-establishment: взводим флаг, применяем — в начале RLC-тика
 * (см. rlc_sdu_arrival_tick). Так сброс SN никогда не выполняется внутри
 * RLC-колбэка (max_retx_reached приходит из обхода wait_list/retransmit_list) и
 * не рвёт указатели, которые UL-путь MAC мог получить между тиками. */
void nr_rlc_request_reestablish_all(nr_rlc_t *rlc)
{
  if (!rlc)
    return;
  rlc->reestablish_pending = 1;
}

/* Применить отложенный re-establishment, если он запрошен. Возвращает 1, если
 * сброс был выполнен (нужно диагностике/тестам). */
static int rlc_apply_pending_reestablish(nr_rlc_t *rlc)
{
  if (rlc == NULL || rlc->reestablish_pending == 0)
    return 0;
  rlc->reestablish_pending = 0;
  LOG_I(RLC, "RLC re-establishment (SN reset to 0) applied at slot boundary\n");
  nr_rlc_reestablish_all(rlc);
  return 1;
}

size_t rlc_tx_tick(void *arg, void *data_out, size_t size_out) {

  LOG_D(RLC, "rlc_tx_tick()\n");
  if (arg == NULL) {
    LOG_E(RLC, "data arg is NULL\n");
    return 0;
  }
  nr_rlc_t *rlc = (nr_rlc_t *)arg;

  int rb_id = 1;
  nr_rlc_entity_t *rb = NULL;
  int mui = 0;
  bool srb_flag = true;
  if (srb_flag) {
    if (rb_id >= 0 && rb_id < MAX_SRBS_PER_INST)
      rb = rlc->srb[rb_id];
  } else {
    if (rb_id >= 0 && rb_id < MAX_DRBS_PER_INST)
      rb = rlc->drb[rb_id];
  }

  if (rb == NULL) {
    LOG_E(RLC, "Unknown rb id %d\n", rb_id);
    return 0;
  }

  rb->recv_sdu(rb, (char *)message, sizeof(message), mui);

  nr_rlc_entity_buffer_status_t buffer_status = rb->buffer_status(rb, 1000 * 1000);
  LOG_D(RLC, "buffer_status: status_size %d tx_size %d retx_size %d\n",
              buffer_status.status_size,
              buffer_status.tx_size,
              buffer_status.retx_size);

  size_t size = rb->generate_pdu(rb, (char *)data_out, size_out);

  rb->set_time(rb, get_nr_rlc_current_time(rlc));

  return size;

}


void rlc_rx_tick(void *arg, void *data_in, size_t size_in) {

  LOG_D(RLC, "rlc_rx_tick()\n");
  if (arg == NULL) {
    LOG_E(RLC, "data arg is NULL\n");
    return;
  }

  nr_rlc_t *rlc = (nr_rlc_t *)arg;

  int rb_id = 1;
  nr_rlc_entity_t *rb = NULL;
  int mui = 0;
  bool srb_flag = true;
  if (srb_flag) {
    if (rb_id >= 0 && rb_id < MAX_SRBS_PER_INST)
      rb = rlc->srb[rb_id];
  } else {
    if (rb_id >= 0 && rb_id < MAX_DRBS_PER_INST)
      rb = rlc->drb[rb_id];
  }

  if (rb == NULL) {
    LOG_E(RLC, "Unknown rb id %d\n", rb_id);
    return;
  }

  rb->recv_pdu(rb, data_in, size_in);
  rb->set_time(rb, get_nr_rlc_current_time(rlc));

}

/* ===================================================================
 * rlc_tx_tick() — TTI-тикер RLC для модели NTN 5G
 * 3GPP TS 38.322 (RLC) / TR 38.879 (NTN)
 * Однопоточный детерминированный вызов — один раз за слот/субфрейм
 * =================================================================== */

static uint32_t global_mui = 1;   // сквозной идентификатор SDU

/* ----------------------------------------------------------------
 *  Генератор трафика (rand как базовый ГПСЧ)
 * ---------------------------------------------------------------- */
/* ----------------------------------------------------------------
 *  Генератор трафика
 * ---------------------------------------------------------------- */

/* ----------------------------------------------------------------
 *  Детерминированный ГПСЧ генератора трафика
 *
 *  Раньше использовался глобальный rand(): последовательность вызовов шла из
 *  нескольких потоков (gNB DL-тикер в тик-потоке, UE UL-тикер в worker-потоке),
 *  поэтому один и тот же конфиг давал разные счётчики от прогона к прогону.
 *  Теперь у каждой RLC-сущности (UE, RB) свой xorshift64*, сидируемый из
 *  rlc_config_t.seed: потоки независимы, результат воспроизводим.
 * ---------------------------------------------------------------- */
static inline uint32_t rlc_traffic_rand(nr_rlc_entity_t *rb)
{
    uint64_t x = rb->traffic_rng ? rb->traffic_rng : 0x9E3779B97F4A7C15ull;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    rb->traffic_rng = x;
    return (uint32_t)((x * 0x2545F4914F6CDD1Dull) >> 32);
}

/* Задать seed генератора трафика сущности: seed инстанса + id RB. */
static void rlc_traffic_rng_seed(nr_rlc_entity_t *rb, uint32_t seed, uint32_t rb_id)
{
    if (rb == NULL)
        return;
    uint64_t s = ((uint64_t)seed << 32)
               ^ ((uint64_t)(rb_id + 1) * 0x9E3779B97F4A7C15ull);
    if (s == 0)
        s = 0x9E3779B97F4A7C15ull;
    rb->traffic_rng = s;
}

/* Длительность ON/OFF-фазы (мс) для TRAFFIC_ONOFF.
 * По умолчанию — экспоненциальная (марковская цепь, работа (28)).
 * При traffic_onoff_pareto_alpha = α > 1 — Парето с ТЕМ ЖЕ средним:
 *   X = x_m·(1−u)^{−1/α},  x_m = mean·(α−1)/α  ⇒  E[X] = mean,
 * хвост P(X > x) ~ x^{−α}: редкие очень длинные фазы. Источник становится
 * немарковским (память о длине фазы), и корректор θ (30), выведенный из
 * цепи Маркова, работает вне своей модели — это и есть проверка
 * устойчивости (разд. 7.4а). Хвост обрезан на 100·mean, чтобы
 * фаза не «съела» весь прогон (при α = 1.5 сохраняется > 99 % массы).
 * Кламп снизу (см. NR_RLC_TRAFFIC_MIN_PHASE_MS) обязателен: вызов делается и
 * из rlc_apply_traffic_cfg (стартовая фаза), и из тика трафика. */
static double rlc_traffic_expo_ms(nr_rlc_entity_t *rb, bool on_phase)
{
    double mean = on_phase ? rb->traffic_on_mean_ms : rb->traffic_off_mean_ms;
    if (!(mean >= NR_RLC_TRAFFIC_MIN_PHASE_MS))
        mean = NR_RLC_TRAFFIC_MIN_PHASE_MS;
    double u = (double)rlc_traffic_rand(rb) / ((double)UINT32_MAX + 1.0);
    if (u <= 0.0)
        u = 1e-9;
    const double alpha = rb->traffic_onoff_pareto_alpha;
    double phase;
    if (alpha > 1.0) {
        const double x_m = mean * (alpha - 1.0) / alpha;
        phase = x_m / pow(1.0 - u, 1.0 / alpha);
        const double cap = 100.0 * mean;
        if (phase > cap)
            phase = cap;
    } else {
        phase = -mean * log(u);
    }
    return (phase >= NR_RLC_TRAFFIC_MIN_PHASE_MS) ? phase
                                                  : NR_RLC_TRAFFIC_MIN_PHASE_MS;
}

/* SRB: редкие управляющие сообщения (Measurement Report раз в ~200 TTI,
 * 3GPP TS 38.331). Размер SDU фиксирован ~120 Б. */
static size_t rlc_srb_traffic(nr_rlc_entity_t *rb, char *buf, size_t max_size,
                              rlc_stats_t *stats)
{
    if (rb == NULL || stats == NULL || buf == NULL)
        return 0;
    if ((rlc_traffic_rand(rb) % 200) != 0)
        return 0;
    size_t sz = (max_size < 120) ? max_size : 120;
    memset(buf, 0xA5, sz);
    stats->total_sdu++;
    stats->total_bytes += sz;
    return sz;
}

/* Размер одного пакета (байт) для текущего режима трафика.
 *   POISSON        — равномерно в [traffic_pkt_size_min, traffic_pkt_size];
 *   POISSON_PARETO — Pareto(alpha) с минимумом min, обрезанный к pkt_size;
 *   CBR / FULL     — фиксированный traffic_pkt_size. */
static size_t rlc_traffic_pkt_size(nr_rlc_entity_t *rb)
{
    const size_t cap = (size_t)rb->traffic_pkt_size;
    const size_t lo  = (rb->traffic_pkt_size_min > 0
                        && (size_t)rb->traffic_pkt_size_min <= cap)
                           ? (size_t)rb->traffic_pkt_size_min
                           : cap;

    switch (rb->traffic_mode) {
    case TRAFFIC_POISSON:
        return (cap > lo) ? lo + (size_t)(rlc_traffic_rand(rb) % (uint32_t)(cap - lo + 1)) : cap;

    case TRAFFIC_POISSON_PARETO: {
        const double alpha = rb->traffic_pareto_alpha;
        const double u = (double)rlc_traffic_rand(rb) / ((double)UINT32_MAX + 1.0);
        double pareto = (double)lo / pow(1.0 - u, 1.0 / alpha);
        if (pareto < 1.0) pareto = 1.0;
        if (pareto > (double)cap) pareto = (double)cap;
        return (size_t)pareto;
    }

    case TRAFFIC_CBR:
    default:
        return cap;
    }
}

/* Прибытие n пакетов за слот (POISSON / POISSON_PARETO / CBR). */
static void rlc_traffic_arrivals(nr_rlc_entity_t *rb, int n,
                                 char *buf, size_t buf_size,
                                 rlc_stats_t *stats)
{
    if (rb == NULL || buf == NULL || stats == NULL)
        return;
    for (int k = 0; k < n; k++) {
        size_t sz = rlc_traffic_pkt_size(rb);
        if (sz > buf_size)
            sz = buf_size;
        if (sz == 0)
            continue;
        memset(buf, 0x4B, sz);
        rb->recv_sdu(rb, buf, sz, global_mui++);
        stats->total_sdu++;
        stats->total_bytes += sz;
    }
}

/* ----------------------------------------------------------------
 *  Full buffer (TRAFFIC_FULL_LOAD)
 *
 *  Реалистичная «забивка» RLC: пока в TX-буфере есть место, доливаем
 *  MTU-пакеты. В отличие от одной посылки на TTI, за один слот добавляется
 *  сразу пачка SDU — как при параллельной закачке трафика в реальной сети.
 *
 *  Ограничения и стоимость:
 *    - ёмкость RLC (tx_maxsize) сама себя ограничивает: как только буфер
 *      заполнен, available_tx_space() < MTU и цикл сразу выходит (без
 *      «холостых» recv_sdu — лишние SDU не создаются и не отвергаются);
 *    - потолок NR_RLC_FULL_BUFFER_MAX_SDU_TTI за TTI на RB страхует от
 *      всплеска на старте (например, при первой забивке буфера).
 *  В установившемся режиме добавляется примерно столько SDU, сколько
 *  успевает уйти по радио, — CPU минимален.
 * ---------------------------------------------------------------- */
#define NR_RLC_FULL_BUFFER_MAX_SDU_TTI 128  /* верхний предел SDU за TTI на RB */

static void rlc_full_buffer_tick(nr_rlc_entity_t *rb,
                                 char *buf, size_t buf_size,
                                 rlc_stats_t *stats)
{
    if (rb == NULL || buf == NULL || stats == NULL)
        return;

    size_t sz = rlc_traffic_pkt_size(rb);
    if (sz > buf_size)
        sz = buf_size;
    if (sz == 0)
        return;

    /* содержимое у всех SDU одинаковое -> memset один раз */
    memset(buf, 0x3F, sz);

    int added = 0;
    while (added < NR_RLC_FULL_BUFFER_MAX_SDU_TTI
           && (size_t)rb->available_tx_space(rb) >= sz) {
        rb->recv_sdu(rb, buf, (int)sz, global_mui++);
        added++;
    }
    if (added > 0) {
        stats->total_sdu += (uint64_t)added;
        stats->total_bytes += (uint64_t)added * (uint64_t)sz;
    }
}

/* Потолок числа пакетов, генерируемых за один TTI на RB (защита CPU). */
#define NR_RLC_TRAFFIC_MAX_PKT_PER_TTI 256

/* Несмещённое случайное число приходов за слот для POISSON / POISSON_PARETO:
 * n ~ Poisson(lambda), E[n] = lambda. Алгоритм Кнута; lambda в наших конфигах
 * мала (доли — единицы пакетов на слот), поэтому цикл делает в среднем ~1+lambda
 * итераций. Верхняя граница k <= NR_RLC_TRAFFIC_MAX_PKT_PER_TTI — защита CPU.
 *
 * Историческая справка: раньше число приходов считалось как
 * floor(acc + lambda + U) с acc = дробный остаток — из-за добавки U ПОВЕРХ
 * аккумулятора E[n] получалось lambda + 0.5, т.е. нагрузка завышалась на
 * 0.5 * slots_per_s (~+4000 пакетов/с при numerology 3) независимо от
 * traffic_rate_pps. */
static int rlc_traffic_poisson_count(nr_rlc_entity_t *rb, double lambda)
{
    if (rb == NULL || lambda <= 0.0)
        return 0;
    const double L = exp(-lambda);
    int k = 0;
    double p = 1.0;
    do {
        k++;
        p *= (double)rlc_traffic_rand(rb) / ((double)UINT32_MAX + 1.0);
    } while (p > L && k <= NR_RLC_TRAFFIC_MAX_PKT_PER_TTI);
    return k - 1;
}


/* ===================================================================
 *  ГЛАВНЫЙ ТИКЕР — вызывать один раз за TTI
 *
 *  Параметры:
 *    rlc          — указатель на инстанс NR RLC
 *    mode         — режим нагрузки для DRB
 *    current_time — текущее время симуляции в мс
 *    stats        — структура для накопления статистики
 *
 *  ВАЖНО: generate_pdu здесь НЕ вызывается.
 *  Извлечением данных занимается MAC-планировщик (mac_rlc_data_req).
 *  Тикер только наполняет буферы и продвигает таймеры.
 * =================================================================== */
void rlc_sdu_arrival_tick(nr_rlc_t *rlc)
{
    if (rlc == NULL) return;

    /* Безопасная точка для отложенного re-establishment (см.
     * nr_rlc_request_reestablish_all): до наполнения очередей и до выдачи
     * данных в MAC, вне RLC-колбэков. Ничего не делает, если флаг не взведён,
     * поэтому на прогонах без реконнекта поведение не меняется. */
    rlc_apply_pending_reestablish(rlc);

    char sdu_buf[2000];   // достаточно для MTU = 1500

    /* --- SRB ----------------------------------------------------- */
    for (int i = 0; i < MAX_SRBS_PER_INST; i++) {
        nr_rlc_entity_t *rb = rlc->srb[i];
        if (rb == NULL) continue;
        if (!rb->is_active) continue;

        rb->set_time(rb, rlc->nr_rlc_current_time);

        size_t n = rlc_srb_traffic(rb, sdu_buf, sizeof(sdu_buf), &rlc->stats);
        if (n > 0) {
            rb->recv_sdu(rb, sdu_buf, n, global_mui++);
        }
    }

    /* --- DRB ----------------------------------------------------- */
    for (int i = 0; i < MAX_DRBS_PER_INST; i++) {
        nr_rlc_entity_t *rb = rlc->drb[i];
        if (rb == NULL) continue;
        if (!rb->is_active) continue;
        rb->set_time(rb, rlc->nr_rlc_current_time);

        switch (rb->traffic_mode) {
        case TRAFFIC_OFF:
            break;

        case TRAFFIC_FULL_LOAD:
            /* Full buffer: доливаем пачку пакетов, пока в RLC есть место. */
            rlc_full_buffer_tick(rb, sdu_buf, sizeof(sdu_buf), &rlc->stats);
            break;

        case TRAFFIC_ONOFF: {
            /* Пачки данных с простоями. Длительности фаз — экспоненциальные
             * (марковская цепь on/off, что и предполагает прогноз активности в
             * планировщике). За слот тратим slot_duration_us от фазы; на ON
             * доливаем трафик с пиковой интенсивностью rate/π, так что средняя
             * скорость остаётся traffic_rate_pps при любой скважности. */
            const double slot_ms = (rlc->slot_duration_us > 0)
                                       ? (double)rlc->slot_duration_us / 1000.0
                                       : 1.0;
            rb->traffic_phase_left_ms -= slot_ms;
            /* Защитный счётчик: даже при клампе фазы (NR_RLC_TRAFFIC_MIN_PHASE_MS)
             * цикл ограничен сверху, чтобы вырожденный конфиг не «съел» прогон. */
            int phase_guard = 0;
            while (rb->traffic_phase_left_ms <= 0.0 && phase_guard++ < 1000) {
                rb->traffic_on = !rb->traffic_on;
                rb->traffic_phase_left_ms += rlc_traffic_expo_ms(rb, rb->traffic_on);
                rb->traffic_acc = 0.0;   /* дробный аккумулятор сбрасываем на смене фазы */
                if (rb->traffic_on) {
                    /* Старт ON-фазы = появление данных в пустой очереди после
                     * простоя. Отмечаем начало всплеска для метрики задержки
                     * доступа UL (снимается первым SDU, отданным в MAC). */
                    rb->burst_pending = true;
                    rb->burst_start_us = rlc->nr_rlc_current_time;
                }
            }
            /* Если ограничение всё же сработало, оставляем положительный остаток
             * фазы: иначе следующий слот снова упрётся в тот же цикл. */
            if (rb->traffic_phase_left_ms < NR_RLC_TRAFFIC_MIN_PHASE_MS)
                rb->traffic_phase_left_ms = NR_RLC_TRAFFIC_MIN_PHASE_MS;
            if (!rb->traffic_on)
                break;

            const double slots_per_s = (rlc->slots_in_ms > 0)
                                           ? (double)rlc->slots_in_ms * 1000.0
                                           : 1000.0;
            const double ratio = (rb->traffic_on_ratio > 0.0) ? rb->traffic_on_ratio : 0.33;
            const double lambda_on = rb->traffic_rate_pps / ratio / slots_per_s;
            rb->traffic_acc += lambda_on;
            int n_on = (int)rb->traffic_acc;
            rb->traffic_acc -= (double)n_on;
            if (n_on > NR_RLC_TRAFFIC_MAX_PKT_PER_TTI)
                n_on = NR_RLC_TRAFFIC_MAX_PKT_PER_TTI;
            rlc_traffic_arrivals(rb, n_on, sdu_buf, sizeof(sdu_buf), &rlc->stats);
            break;
        }

        default: {
            /* POISSON / POISSON_PARETO / CBR: среднее число приходов за слот
             * lambda = traffic_rate_pps / slots_per_s.
             *   CBR            — строго по темпу: дробный аккумулятор без
             *                    джиттера (мат.ожидание приходов = lambda);
             *   POISSON/PARETO — число приходов за слот ~ Poisson(lambda),
             *                    т.е. несмещённо и с «пуассоновскими»
             *                    всплесками (см. rlc_traffic_poisson_count()). */
            const double slots_per_s = (rlc->slots_in_ms > 0)
                                           ? (double)rlc->slots_in_ms * 1000.0
                                           : 1000.0;
            const double lambda = rb->traffic_rate_pps / slots_per_s;
            int n;
            if (rb->traffic_mode == TRAFFIC_CBR) {
                rb->traffic_acc += lambda;
                n = (int)rb->traffic_acc;
                rb->traffic_acc -= (double)n;
            } else {
                n = rlc_traffic_poisson_count(rb, lambda);
            }
            if (n > NR_RLC_TRAFFIC_MAX_PKT_PER_TTI)
                n = NR_RLC_TRAFFIC_MAX_PKT_PER_TTI;
            rlc_traffic_arrivals(rb, n, sdu_buf, sizeof(sdu_buf), &rlc->stats);
            break;
        }
        }

        /* Замер длины очереди для графика в работе. Берём готовые tx_size/
         * retx_size напрямую: buffer_status() ради этого заново обходил всё RX-
         * окно (next_missing), а его status_size здесь не нужен. */
        nr_rlc_entity_buffer_status_t st = rb->bstatus;
        double qlen = (double)(st.tx_size + st.retx_size);
        rlc->stats.queue_len_samples++;
        rlc->stats.avg_queue_len += (qlen - rlc->stats.avg_queue_len)
                                / (double)rlc->stats.queue_len_samples;
    }
    rlc->nr_rlc_current_time_slots++;
    /* Время теперь тикает каждый слот (us): таймеры RLC (t-PollRetransmit,
     * t-Reassembly, t-StatusProhibit) получают слот-точное разрешение вместо
     * квантования по целым мс. */
    rlc->nr_rlc_current_time += rlc->slot_duration_us;
}