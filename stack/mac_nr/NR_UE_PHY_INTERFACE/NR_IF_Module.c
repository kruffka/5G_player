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

/* \file NR_IF_Module.c
 * \brief functions for NR UE FAPI-like interface
 * \author R. Knopp, K.H. HSU
 * \date 2018
 * \version 0.1
 * \company Eurecom / NTUST
 * \email: knopp@eurecom.fr, kai-hsiang.hsu@eurecom.fr
 * \note
 * \warning
 */

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "PHY/defs_nr_UE.h"
#include "NR_IF_Module.h"
#include "NR_MAC_UE/mac_proto.h"
#include "assertions.h"
#include "SCHED_NR_UE/fapi_nr_ue_l1.h"
#include <stdio.h>
#include "ue/ue_api.h"

#define MAX_IF_MODULES 100

// UL_IND_t *UL_INFO = NULL;

// static eth_params_t         stub_eth_params;
static nr_ue_if_module_t *nr_ue_if_module_inst[MAX_IF_MODULES];
static int ue_tx_sock_descriptor = -1;
static int ue_rx_sock_descriptor = -1;
static int g_harq_pid;
sem_t sfn_slot_semaphore;

queue_t nr_sfn_slot_queue;
queue_t nr_chan_param_queue;
queue_t nr_dl_tti_req_queue;
queue_t nr_tx_req_queue;
queue_t nr_ul_dci_req_queue;
queue_t nr_ul_tti_req_queue;
static void save_pdsch_pdu_for_crnti(nfapi_nr_dl_tti_request_t *dl_tti_request);

void nr_ue_decode_BCCH_DL_SCH(nr_mac_ue_t *mac,
                              uint8_t *pduP,
                              uint32_t pdu_len);
void print_ue_mac_stats(void *mac_p, const int frame_rx, const int slot_rx)
{
  nr_mac_ue_t *mac = mac_p;
  if (mac->state != UE_CONNECTED)
    return;
  int ret = pthread_mutex_lock(&mac->dl_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);
  ret = pthread_mutex_lock(&mac->ul_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);

  char txt[1024];
  char *end = txt + sizeof(txt);
  char *cur = txt;

  float nbul = 0;
  for (uint64_t *p = mac->stats.ul.rounds; p < mac->stats.ul.rounds + NR_MAX_HARQ_ROUNDS_FOR_STATS; p++)
    nbul += *p;
  if (nbul < 1)
    nbul = 1;

  float nbdl = 0;
  for (uint64_t *p = mac->stats.dl.rounds; p < mac->stats.dl.rounds + NR_MAX_HARQ_ROUNDS_FOR_STATS; p++)
    nbdl += *p;
  if (nbdl < 1)
    nbdl = 1;

  cur += snprintf(cur,
                  end - cur,
                  "UE %d RNTI %04x stats sfn: %d.%d, cumulated bad DCI %d\n",
                  mac->id,
                  mac->crnti,
                  frame_rx,
                  slot_rx,
                  mac->stats.bad_dci);

  cur += snprintf(cur, end - cur, "    DL harq: %lu", mac->stats.dl.rounds[0]);
  int nb;
  for (nb = NR_MAX_HARQ_ROUNDS_FOR_STATS - 1; nb > 1; nb--)
    if (mac->stats.ul.rounds[nb])
      break;
  for (int i = 1; i < nb + 1; i++)
    cur += snprintf(cur, end - cur, "/%lu", mac->stats.dl.rounds[i]);

  cur += snprintf(cur, end - cur, "\n    Ul harq: %lu", mac->stats.ul.rounds[0]);
  for (nb = NR_MAX_HARQ_ROUNDS_FOR_STATS - 1; nb > 1; nb--)
    if (mac->stats.ul.rounds[nb])
      break;
  for (int i = 1; i < nb + 1; i++)
    cur += snprintf(cur, end - cur, "/%lu", mac->stats.ul.rounds[i]);
  snprintf(cur,
           end - cur,
           " avg code rate %.01f, avg bit/symbol %.01f, avg per TB: "
           "(nb RBs %.01f, nb symbols %.01f)\n",
           (double)mac->stats.ul.target_code_rate / (mac->stats.ul.total_bits * 1024 * 10), // See const Table_51311 definition
           (double)mac->stats.ul.total_bits / mac->stats.ul.total_symbols,
           mac->stats.ul.rb_size / nbul,
           mac->stats.ul.nr_of_symbols / nbul);
  LOG_I(NR_MAC, "%s", txt);
  ret = pthread_mutex_unlock(&mac->ul_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);
  ret = pthread_mutex_unlock(&mac->dl_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);
  AssertFatal(!ret, "mutex failed %d\n", ret);
}

void nrue_init_standalone_socket(int tx_port, int rx_port)
{
  {
    struct sockaddr_in server_address;
    int addr_len = sizeof(server_address);
    memset(&server_address, 0, addr_len);
    server_address.sin_family = AF_INET;
    server_address.sin_port = htons(tx_port);

    int sd = socket(server_address.sin_family, SOCK_DGRAM, 0);
    if (sd < 0)
    {
      LOG_E(NR_MAC, "Socket creation error standalone PNF\n");
      return;
    }
abort();
    // if (inet_pton(server_address.sin_family, stub_eth_params.remote_addr, &server_address.sin_addr) <= 0)
    // {
    //   LOG_E(NR_MAC, "Invalid standalone PNF Address\n");
    //   close(sd);
    //   return;
    // }

    // Using connect to use send() instead of sendto()
    if (connect(sd, (struct sockaddr *)&server_address, addr_len) < 0)
    {
      LOG_E(NR_MAC, "Connection to standalone PNF failed: %s\n", strerror(errno));
      close(sd);
      return;
    }
    assert(ue_tx_sock_descriptor == -1);
    ue_tx_sock_descriptor = sd;
    LOG_D(NR_RRC, "Successfully set up tx_socket in %s.\n", __FUNCTION__);
  }

  {
    struct sockaddr_in server_address;
    int addr_len = sizeof(server_address);
    memset(&server_address, 0, addr_len);
    server_address.sin_family = AF_INET;
    server_address.sin_addr.s_addr = INADDR_ANY;
    server_address.sin_port = htons(rx_port);

    int sd = socket(server_address.sin_family, SOCK_DGRAM, 0);
    if (sd < 0)
    {
      LOG_E(MAC, "Socket creation error standalone PNF\n");
      return;
    }

    if (bind(sd, (struct sockaddr *)&server_address, addr_len) < 0)
    {
      LOG_E(NR_MAC, "Connection to standalone PNF failed: %s\n", strerror(errno));
      close(sd);
      return;
    }
    assert(ue_rx_sock_descriptor == -1);
    ue_rx_sock_descriptor = sd;
    LOG_D(NR_RRC, "Successfully set up rx_socket in %s.\n", __FUNCTION__);
  }
  // LOG_D(NR_RRC, "NRUE standalone socket info: tx_port %d  rx_port %d on %s.\n",
  //       tx_port, rx_port, stub_eth_params.remote_addr);
}


bool sfn_slot_matcher(void *sfn_slot_s, void *candidate)
{
  nfapi_p7_message_header_t *msg = candidate;
  const struct sfn_slot_s *sfn_sf = (const struct sfn_slot_s *)sfn_slot_s;

  switch (msg->message_id)
  {
    case NFAPI_NR_PHY_MSG_TYPE_RACH_INDICATION:
    {
      nfapi_nr_rach_indication_t *ind = candidate;
      return sfn_sf->sfn == ind->sfn && sfn_sf->slot == ind->slot;
    }

    case NFAPI_NR_PHY_MSG_TYPE_RX_DATA_INDICATION:
    {
      nfapi_nr_rx_data_indication_t *ind = candidate;
      return sfn_sf->sfn == ind->sfn && sfn_sf->slot == ind->slot;
    }

    case NFAPI_NR_PHY_MSG_TYPE_CRC_INDICATION:
    {
      nfapi_nr_crc_indication_t *ind = candidate;
      return sfn_sf->sfn == ind->sfn && sfn_sf->slot == ind->slot;
    }

    case NFAPI_NR_PHY_MSG_TYPE_UCI_INDICATION:
    {
      nfapi_nr_uci_indication_t *ind = candidate;
      return sfn_sf->sfn == ind->sfn && sfn_sf->slot == ind->slot;
    }

    case NFAPI_NR_PHY_MSG_TYPE_DL_TTI_REQUEST:
    {
      nfapi_nr_dl_tti_request_t *ind = candidate;
      return sfn_sf->sfn == ind->SFN && sfn_sf->slot == ind->Slot;
    }

    case NFAPI_NR_PHY_MSG_TYPE_TX_DATA_REQUEST:
    {
      nfapi_nr_tx_data_request_t *ind = candidate;
      return sfn_sf->sfn == ind->SFN && sfn_sf->slot == ind->Slot;
    }

    case NFAPI_NR_PHY_MSG_TYPE_UL_DCI_REQUEST:
    {
      nfapi_nr_ul_dci_request_t *ind = candidate;
      return sfn_sf->sfn == ind->SFN && sfn_sf->slot == ind->Slot;
    }

    case NFAPI_NR_PHY_MSG_TYPE_UL_TTI_REQUEST:
    {
      nfapi_nr_ul_tti_request_t *ind = candidate;
      return sfn_sf->sfn == ind->SFN && sfn_sf->slot == ind->Slot;
    }

    default:
      LOG_E(NR_MAC, "sfn_slot_match bad ID: %d\n", msg->message_id);

  }

  return false;
}

static void fill_dl_info_with_pdcch(fapi_nr_dci_indication_t *dci, nfapi_nr_dl_dci_pdu_t *rx_dci, int idx)
{
    int num_bytes = (rx_dci->PayloadSizeBits + 7) / 8;
    LOG_D(NR_PHY, "[%d, %d] PDCCH DCI (Payload) for rnti %x with PayloadSizeBits %d, num_bytes %d\n",
          dci->SFN, dci->slot, rx_dci->RNTI, rx_dci->PayloadSizeBits, num_bytes);
    for (int k = 0; k < num_bytes; k++)
    {
        LOG_D(NR_MAC, "PDCCH DCI PDU payload[%d] = %d\n", k, rx_dci->Payload[k]);
        dci->dci_list[idx].payloadBits[k] = rx_dci->Payload[k];
    }
    dci->dci_list[idx].payloadSize = rx_dci->PayloadSizeBits;
    dci->dci_list[idx].rnti = rx_dci->RNTI;
    dci->dci_list[idx].n_CCE = rx_dci->CceIndex;
    dci->dci_list[idx].N_CCE = rx_dci->AggregationLevel;
    dci->number_of_dcis = idx + 1;
}

static void fill_mib_in_rx_ind(nfapi_nr_dl_tti_request_pdu_t *pdu_list, fapi_nr_rx_indication_t *rx_ind, int pdu_idx, int pdu_type)
{
  AssertFatal(pdu_idx < sizeof(rx_ind->rx_indication_body) / sizeof(rx_ind->rx_indication_body[0]),
              "pdu_index (%d) is greater than rx_indication_body size!\n", pdu_idx);
  AssertFatal(pdu_idx == rx_ind->number_pdus,  "Invalid pdu_idx %d!\n", pdu_idx);

  LOG_D(NR_MAC, "Recevied an SSB and are filling rx_ind with the MIB!\n");

  nfapi_nr_dl_tti_ssb_pdu_rel15_t *ssb_pdu = &pdu_list->ssb_pdu.ssb_pdu_rel15;
  rx_ind->rx_indication_body[pdu_idx].ssb_pdu.cell_id = ssb_pdu->PhysCellId;
  rx_ind->rx_indication_body[pdu_idx].ssb_pdu.pdu[0] = (ssb_pdu->bchPayload) & 0xff;
  rx_ind->rx_indication_body[pdu_idx].ssb_pdu.pdu[1] = (ssb_pdu->bchPayload >> 8) & 0xff;
  rx_ind->rx_indication_body[pdu_idx].ssb_pdu.pdu[2] = (ssb_pdu->bchPayload >> 16) & 0xff;
  rx_ind->rx_indication_body[pdu_idx].ssb_pdu.rsrp_dBm = ssb_pdu->ssbRsrp;
  rx_ind->rx_indication_body[pdu_idx].ssb_pdu.ssb_index = ssb_pdu->SsbBlockIndex;
  rx_ind->rx_indication_body[pdu_idx].ssb_pdu.ssb_length = pdu_list->PDUSize;
  rx_ind->rx_indication_body[pdu_idx].ssb_pdu.ssb_start_subcarrier = ssb_pdu->SsbSubcarrierOffset;
  rx_ind->rx_indication_body[pdu_idx].ssb_pdu.decoded_pdu = true;
  rx_ind->rx_indication_body[pdu_idx].pdu_type = pdu_type;
  rx_ind->number_pdus = pdu_idx + 1;
}

static bool is_my_dci(nr_mac_ue_t *mac, nfapi_nr_dl_dci_pdu_t *received_pdu)
{
  /* For multiple UEs, we need to be able to filter the rx'd messages by
     the RNTI. The filtering is different between NSA mode and SA mode.
     NSA mode has a two step CFRA procedure and SA has a 4 step procedure.
     We only need to check if the rx'd RNTI doesnt match the CRNTI if the RAR
     has been processed already, in NSA mode.
     In SA, depending on the RA state, we can have a SIB (0xffff), RAR (0x10b),
     Msg3 (TC_RNTI) or an actual DCI message (CRNTI). When we get Msg3, the
     MAC instance of the UE still has a CRNTI = 0. We should only check if the
     CRNTI doesnt match the received RNTI in SA mode if Msg3 has been processed
     already. Only once the RA procedure succeeds is the CRNTI value updated
     to the TC_RNTI. */

    if (mac->state == UE_NOT_SYNC)
      return false;
    if (received_pdu->RNTI == 0xFFFF)
      return false;
    if (received_pdu->RNTI != mac->crnti && mac->ra.ra_state == nrRA_SUCCEEDED)
      return false;
    if (received_pdu->RNTI != mac->ra.t_crnti && mac->ra.ra_state == nrRA_WAIT_CONTENTION_RESOLUTION)
      return false;
    if (received_pdu->RNTI != 0x10b && mac->ra.ra_state == nrRA_WAIT_RAR)
      return false;
    if (received_pdu->RNTI != 0xFFFF && mac->ra.ra_state <= nrRA_GENERATE_PREAMBLE)
      return false;
  
  return true;
}
// static bool send_crc_ind_and_rx_ind(int sfn, int slot)
// {
//   bool sent_crc_rx = true;

//   struct sfn_slot_s sfn_slot = {.sfn = sfn, .slot = slot};
//   nfapi_nr_rx_data_indication_t *rx_ind = unqueue_matching(&nr_rx_ind_queue, MAX_QUEUE_SIZE, sfn_slot_matcher, &sfn_slot);
//   nfapi_nr_crc_indication_t *crc_ind = unqueue_matching(&nr_crc_ind_queue, MAX_QUEUE_SIZE, sfn_slot_matcher, &sfn_slot);

//   if (crc_ind && crc_ind->number_crcs > 0)
//   {
//     nr_mac_ue_t *mac = get_mac_inst(0);
//     for (int i = 0; i < crc_ind->number_crcs; i++) {
//         int harq_pid = crc_ind->crc_list[i].harq_id;
//         LOG_D(NR_MAC, "Resetting harq_pid %d active_ul_harq_sfn/slot\n", harq_pid);
//         mac->nr_ue_emul_l1.harq[harq_pid].active_ul_harq_sfn = -1;
//         mac->nr_ue_emul_l1.harq[harq_pid].active_ul_harq_slot = -1;
//     }
//     NR_UL_IND_t UL_INFO = {
//       .crc_ind = *crc_ind,
//     };
//     // send_nsa_standalone_msg(&UL_INFO, crc_ind->header.message_id);
//     free(crc_ind->crc_list);
//     free(crc_ind);
//   }
//   if (rx_ind && rx_ind->number_of_pdus > 0)
//   {
//     NR_UL_IND_t UL_INFO = {
//       .rx_ind = *rx_ind,
//     };
//     // send_nsa_standalone_msg(&UL_INFO, rx_ind->header.message_id);
//     free(rx_ind->pdu_list);
//     free(rx_ind);
//   }
//   else
//   {
//     sent_crc_rx = false;
//   }
//   return sent_crc_rx;
// }

static void copy_ul_tti_data_req_to_dl_info(nr_downlink_indication_t *dl_info, nfapi_nr_ul_tti_request_t *ul_tti_req)
{
    int num_pdus = ul_tti_req->n_pdus;
    AssertFatal(num_pdus >= 0, "Invalid ul_tti_request number of PDUS\n");
    AssertFatal(num_pdus <= sizeof(ul_tti_req->pdus_list) / sizeof(ul_tti_req->pdus_list[0]),
                "Too many pdus %d in ul_tti_req\n", num_pdus);

    // if (!send_crc_ind_and_rx_ind(ul_tti_req->SFN, ul_tti_req->Slot))
    // {
    //     LOG_D(NR_MAC, "CRC_RX ind not sent\n");
    //     if (!put_queue(&nr_ul_tti_req_queue, ul_tti_req))
    //     {
    //         LOG_E(NR_PHY, "put_queue failed for ul_tti_req.\n");
    //     }
    //     return;
    // }
}

static void fill_dci_from_dl_config(nr_downlink_indication_t*dl_ind, fapi_nr_dl_config_request_t *dl_config)
{

  if (!dl_ind->dci_ind)
    return;

  AssertFatal(dl_config->number_pdus < sizeof(dl_config->dl_config_list) / sizeof(dl_config->dl_config_list[0]),
              "Too many dl_config pdus %d", dl_config->number_pdus);
  for (int i = 0; i < dl_config->number_pdus; i++) {
    LOG_D(PHY, "Filling DCI with a total of %d total DL PDUs (dl_config %p) \n",
          dl_config->number_pdus, dl_config);
    fapi_nr_dl_config_dci_dl_pdu_rel15_t *rel15_dci = &dl_config->dl_config_list[i].dci_config_pdu.dci_config_rel15;
    int num_dci_options = rel15_dci->num_dci_options;
    if (num_dci_options <= 0)
      LOG_D(NR_MAC, "num_dci_opts = %d for pdu[%d] in dl_config_list\n", rel15_dci->num_dci_options, i);
    AssertFatal(num_dci_options <= sizeof(rel15_dci->dci_length_options) / sizeof(rel15_dci->dci_length_options[0]),
                "num_dci_options %d > dci_length_options array\n", num_dci_options);
    AssertFatal(num_dci_options <= sizeof(rel15_dci->dci_format_options) / sizeof(rel15_dci->dci_format_options[0]),
                "num_dci_options %d > dci_format_options array\n", num_dci_options);

    for (int j = 0; j < num_dci_options; j++) {
      int num_dcis = dl_ind->dci_ind->number_of_dcis;
      AssertFatal(num_dcis <= sizeof(dl_ind->dci_ind->dci_list) / sizeof(dl_ind->dci_ind->dci_list[0]),
                  "dl_config->number_pdus %d > dci_ind->dci_list array\n", num_dcis);
      for (int k = 0; k < num_dcis; k++) {
        LOG_D(NR_PHY, "Received len %d, length options[%d] %d, format assigned %d, format options[%d] %d\n",
              dl_ind->dci_ind->dci_list[k].payloadSize, j, rel15_dci->dci_length_options[j],
              dl_ind->dci_ind->dci_list[k].dci_format, j, rel15_dci->dci_format_options[j]);
        if (rel15_dci->dci_length_options[j] == dl_ind->dci_ind->dci_list[k].payloadSize) {
          dl_ind->dci_ind->dci_list[k].dci_format = rel15_dci->dci_format_options[j];
          dl_ind->dci_ind->dci_list[k].ss_type = rel15_dci->ss_type_options[j];
          dl_ind->dci_ind->dci_list[k].coreset_type = rel15_dci->coreset.CoreSetType;
          LOG_D(NR_PHY, "format assigned dl_ind->dci_ind->dci_list[k].dci_format %d\n",
                dl_ind->dci_ind->dci_list[k].dci_format);
        }
      }
    }
  }
}


void save_nr_measurement_info(nfapi_nr_dl_tti_request_t *dl_tti_request)
{
    int num_pdus = dl_tti_request->dl_tti_request_body.nPDUs;
    char buffer[MAX_MESSAGE_SIZE];
    if (num_pdus <= 0)
    {
        LOG_E(NR_PHY, "%s: dl_tti_request number of PDUS <= 0\n", __FUNCTION__);
        abort();
    }
    LOG_D(NR_PHY, "%s: dl_tti_request number of PDUS: %d\n", __FUNCTION__, num_pdus);
    for (int i = 0; i < num_pdus; i++)
    {
        nfapi_nr_dl_tti_request_pdu_t *pdu_list = &dl_tti_request->dl_tti_request_body.dl_tti_pdu_list[i];
        if (pdu_list->PDUType == NFAPI_NR_DL_TTI_SSB_PDU_TYPE)
        {
            LOG_D(NR_PHY, "Cell_id: %d, the ssb_block_idx %d, sc_offset: %d and payload %d\n",
                pdu_list->ssb_pdu.ssb_pdu_rel15.PhysCellId,
                pdu_list->ssb_pdu.ssb_pdu_rel15.SsbBlockIndex,
                pdu_list->ssb_pdu.ssb_pdu_rel15.SsbSubcarrierOffset,
                pdu_list->ssb_pdu.ssb_pdu_rel15.bchPayload);
            pdu_list->ssb_pdu.ssb_pdu_rel15.ssbRsrp = 60;
            LOG_D(NR_RRC, "Setting pdulist[%d].ssbRsrp to %d\n", i, pdu_list->ssb_pdu.ssb_pdu_rel15.ssbRsrp);
        }
    }

    // size_t pack_len = nfapi_nr_p7_message_pack((void *)dl_tti_request,
    //                                 buffer,
    //                                 sizeof(buffer),
    //                                 NULL);
    // if (pack_len < 0)
    // {
    //     LOG_E(NR_PHY, "%s: Error packing nr p7 message.\n", __FUNCTION__);
    // }
    // nsa_sendmsg_to_lte_ue(buffer, pack_len, NR_UE_RRC_MEASUREMENT);
    LOG_D(NR_RRC, "Populated NR_UE_RRC_MEASUREMENT information and sent to LTE UE\n");
}

// static void enqueue_nr_nfapi_msg(void *buffer, ssize_t len, nfapi_p7_message_header_t header)
// {
//     nr_mac_ue_t *mac = get_mac_inst(0);
//     switch (header.message_id)
//     {
//         case NFAPI_NR_PHY_MSG_TYPE_DL_TTI_REQUEST:
//         {
//             nfapi_nr_dl_tti_request_t *dl_tti_request = malloc16(sizeof(*dl_tti_request));
//           const bool result = nfapi_nr_p7_message_unpack(buffer, len, dl_tti_request, sizeof(*dl_tti_request), NULL);
//           if (!result) {
//             LOG_E(NR_PHY, "Message dl_tti_request failed to unpack\n");
//             break;
//           }
//             LOG_D(NR_PHY, "Received an NFAPI_NR_PHY_MSG_TYPE_DL_TTI_REQUEST message in sfn/slot %d %d. \n",
//                     dl_tti_request->SFN, dl_tti_request->Slot);

//             if (is_channel_modeling())
//                 save_pdsch_pdu_for_crnti(dl_tti_request);

//             if (!put_queue(&nr_dl_tti_req_queue, dl_tti_request))
//             {
//                 LOG_E(NR_PHY, "put_queue failed for dl_tti_request.\n");
//                 free(dl_tti_request);
//                 dl_tti_request = NULL;
//             }
//             break;
//         }

//         case NFAPI_NR_PHY_MSG_TYPE_TX_DATA_REQUEST:
//         {
//             nfapi_nr_tx_data_request_t *tx_data_request = malloc16(sizeof(*tx_data_request));
//           const bool result = nfapi_nr_p7_message_unpack(buffer, len, tx_data_request, sizeof(*tx_data_request), NULL);
//           if (!result) {
//             LOG_E(NR_PHY, "Message tx_data_request failed to unpack\n");
//             break;
//           }
//             LOG_D(NR_PHY, "Received an NFAPI_NR_PHY_MSG_TYPE_TX_DATA_REQUEST message in SFN/slot %d %d. \n",
//                     tx_data_request->SFN, tx_data_request->Slot);
//             if (!put_queue(&nr_tx_req_queue, tx_data_request))
//             {
//                 LOG_E(NR_PHY, "put_queue failed for tx_request.\n");
//                 free(tx_data_request);
//                 tx_data_request = NULL;
//             }
//             break;
//         }

//         case NFAPI_NR_PHY_MSG_TYPE_UL_DCI_REQUEST:
//         {
//             nfapi_nr_ul_dci_request_t *ul_dci_request = malloc16(sizeof(*ul_dci_request));
//           const bool result = nfapi_nr_p7_message_unpack(buffer, len, ul_dci_request, sizeof(*ul_dci_request), NULL);
//           if (!result) {
//             LOG_E(NR_PHY, "Message ul_dci_request failed to unpack\n");
//             break;
//           }
//             LOG_D(NR_PHY, "Received an NFAPI_NR_PHY_MSG_TYPE_UL_DCI_REQUEST message in SFN/slot %d %d. \n",
//                     ul_dci_request->SFN, ul_dci_request->Slot);
//             if (!put_queue(&nr_ul_dci_req_queue, ul_dci_request))
//             {
//                 LOG_E(NR_PHY, "put_queue failed for ul_dci_request.\n");
//                 free(ul_dci_request);
//                 ul_dci_request = NULL;
//             }
//             break;
//         }

//         case NFAPI_NR_PHY_MSG_TYPE_UL_TTI_REQUEST:
//         {
//             nfapi_nr_ul_tti_request_t *ul_tti_request = malloc16(sizeof(*ul_tti_request));
//           const bool result = nfapi_nr_p7_message_unpack(buffer, len, ul_tti_request, sizeof(*ul_tti_request), NULL);
//           if (!result) {
//             LOG_E(NR_PHY, "Message ul_tti_request failed to unpack\n");
//             break;
//           }
//             /* We are filtering UL_TTI_REQs below. We only care about UL_TTI_REQs that
//                will trigger sending a ul_harq (CRC/RX pair). This UL_TTI_REQ will have
//                NFAPI_NR_UL_CONFIG_PUSCH_PDU_TYPE. If we have not yet completed the CBRA/
//                CFRA procedure, we need to queue all UL_TTI_REQs. */
//             for (int i = 0; i < ul_tti_request->n_pdus; i++) {
//               if (ul_tti_request->pdus_list[i].pdu_type == NFAPI_NR_UL_CONFIG_PUSCH_PDU_TYPE
//                   && mac->ra.ra_state >= nrRA_SUCCEEDED) {
//                 if (!put_queue(&nr_ul_tti_req_queue, ul_tti_request)) {
//                   LOG_D(NR_PHY, "put_queue failed for ul_tti_request, calling put_queue_replace.\n");
//                   nfapi_nr_ul_tti_request_t *evicted_ul_tti_req = put_queue_replace(&nr_ul_tti_req_queue, ul_tti_request);
//                   free(evicted_ul_tti_req);
//                 }
//                 break;
//               } else if (mac->ra.ra_state < nrRA_SUCCEEDED) {
//                 if (!put_queue(&nr_ul_tti_req_queue, ul_tti_request)) {
//                   LOG_D(NR_PHY, "put_queue failed for ul_tti_request, calling put_queue_replace.\n");
//                   nfapi_nr_ul_tti_request_t *evicted_ul_tti_req = put_queue_replace(&nr_ul_tti_req_queue, ul_tti_request);
//                   free(evicted_ul_tti_req);
//                 }
//                 break;
//               }
//             }
//             break;
//         }

//         default:
//             LOG_E(NR_PHY, "Invalid nFAPI message. Header ID %d\n",
//                   header.message_id);
//             break;
//     }
//     return;
// }

static uint16_t get_message_id(const uint8_t *buffer, ssize_t len)
{
  if (len < 4)
    return 0;

  // Unpack 2 bytes message_id from buffer.
  uint16_t v;
  memcpy(&v, buffer + 2, sizeof(v));
  return ntohs(v);
}

void *nrue_standalone_pnf_task(void *context)
{
  struct sockaddr_in server_address;
  socklen_t addr_len = sizeof(server_address);
  int sd = ue_rx_sock_descriptor;
  assert(sd > 0);

  char buffer[NFAPI_MAX_PACKED_MESSAGE_SIZE];

  LOG_I(NR_RRC, "Successfully started %s.\n", __FUNCTION__);

  while (true)
  {
    ssize_t len = recvfrom(sd, buffer, sizeof(buffer), MSG_TRUNC, (struct sockaddr *)&server_address, &addr_len);
    if (len == -1)
    {
      LOG_E(NR_PHY, "reading from standalone pnf sctp socket failed \n");
      continue;
    }
    if (len > sizeof(buffer))
    {
      LOG_E(NR_PHY, "%s(%d). Message truncated. %zd\n", __FUNCTION__, __LINE__, len);
      continue;
    }
    if (len == sizeof(uint16_t))
    {
      uint16_t *sfn_slot = CALLOC(1, sizeof(*sfn_slot));
      memcpy(sfn_slot, buffer, sizeof(*sfn_slot));

      LOG_D(NR_PHY, "Received from proxy sfn_slot %x\n", *sfn_slot);

      // if (!put_queue(&nr_sfn_slot_queue, sfn_slot))
      // {
      //   LOG_E(NR_PHY, "put_queue failed for sfn slot.\n");
      // }

      if (sem_post(&sfn_slot_semaphore) != 0)
      {
        LOG_E(NR_PHY, "sem_post() error\n");
        abort();
      }
    }
    else if (get_message_id((const uint8_t *)buffer, len) == 0x0FFF) // 0x0FFF : channel info identifier.
    {
      nr_phy_channel_params_t *ch_info = CALLOC(1, sizeof(*ch_info));
      memcpy(ch_info, buffer, sizeof(*ch_info));

      if (ch_info->nb_of_csi > 1)
        LOG_W(NR_PHY, "Expecting only one CSI report.\n");

      // TODO: Update sinr field of slot_rnti_mcs to be array.
      for (int i = 0; i < ch_info->nb_of_csi; ++i)
      {
        int mu = 1; // NR-UE emul-L1 is hardcoded to 30kHZ, see check_and_process_dci()
        int frame = NFAPI_SFNSLOTDEC2SFN(mu, ch_info->sfn_slot);
        int slot = NFAPI_SFNSLOTDEC2SLOT(mu, ch_info->sfn_slot);
        slot_rnti_mcs[slot].sinr = ch_info->csi[i].sinr;
        slot_rnti_mcs[slot].area_code = ch_info->csi[i].area_code;

        LOG_D(NR_PHY, "Received_SINR[%d] = %f, sfn:slot %d:%d\n", i, ch_info->csi[i].sinr, frame, slot);
      }

      // if (!put_queue(&nr_chan_param_queue, ch_info))
      // {
      //   LOG_E(NR_PHY, "put_queue failed for sfn slot.\n");
      // }

      if (sem_post(&sfn_slot_semaphore) != 0)
      {
        LOG_E(NR_MAC, "sem_post() error\n");
        abort();
      }
    }
    else
    {
      // nfapi_p7_message_header_t header;
      // if (nfapi_p7_message_header_unpack(buffer, len, &header, sizeof(header), NULL) < 0)
      // {
      //   LOG_E(NR_PHY, "Header unpack failed for nrue_standalone pnf\n");
      //   continue;
      // }
      // enqueue_nr_nfapi_msg(buffer, len, header);
    }
  } //while(true)
}

//  L2 Abstraction Layer
static int handle_bcch_bch(nr_mac_ue_t *mac,
                           int cc_id,
                           unsigned int gNB_index,
                           void *phy_data,
                           uint8_t *pduP,
                           unsigned int additional_bits,
                           uint32_t ssb_index,
                           uint32_t ssb_length,
                           uint16_t ssb_start_subcarrier,
                           long ssb_arfcn,
                           uint16_t cell_id)
{
  mac->mib_ssb = ssb_index;
  mac->physCellId = cell_id;
  mac->mib_additional_bits = additional_bits;
  mac->ssb_start_subcarrier = ssb_start_subcarrier;
  if(ssb_length == 64)
    mac->frequency_range = FR2;
  else
    mac->frequency_range = FR1;
  //  fixed 3 bytes MIB PDU
  nr_mac_rrc_data_ind_ue(mac->stack_p, NR_BCCH_BCH, (uint8_t *)pduP, 3);
  return 0;
}

//  L2 Abstraction Layer (SIB and SI)
static int handle_bcch_dlsch(nr_mac_ue_t *mac,
                             uint8_t ack_nack,
                             uint8_t *pduP,
                             uint32_t pdu_len)
{
  if (!ack_nack) {
    LOG_D(NR_MAC, "Got NACK on NR-BCCH-DL-SCH-Message (%s)\n", mac->get_sib1 ? "SIB1" : "other SI");
    return 0;
  }
  
  nr_ue_decode_BCCH_DL_SCH(mac, pduP, pdu_len);
  return 0;
}

//  L2 Abstraction Layer
static nr_dci_format_t handle_dci(nr_mac_ue_t *mac,
                                  unsigned int gNB_index,
                                  frame_t frame,
                                  int slot,
                                  fapi_nr_dci_indication_pdu_t *dci)
{
  // if notification of a reception of a PDCCH transmission of the SpCell is received from lower layers
  // if the C-RNTI MAC CE was included in Msg3
  // consider this Contention Resolution successful
  if (mac->msg3_C_RNTI && mac->ra.ra_state == nrRA_WAIT_CONTENTION_RESOLUTION)
    nr_ra_succeeded(mac, frame, slot);

  // suspend RAR response window timer
  // (in RFsim running multiple slot in parallel it might expire while decoding MSG2)
  if (mac->ra.ra_state == nrRA_WAIT_RAR)
    nr_timer_suspension(&mac->ra.response_window_timer);

  return nr_ue_process_dci_indication_pdu(mac, frame, slot, dci);
}

static void handle_ssb_meas(nr_mac_ue_t *mac, uint8_t ssb_index, int16_t rsrp_dbm, float_t sinr_dB)
{
  mac->ssb_measurements.ssb_index = ssb_index;
  mac->ssb_measurements.ssb_rsrp_dBm = rsrp_dbm;
  mac->ssb_measurements.ssb_sinr_dB = sinr_dB;
}

// L2 Abstraction Layer
// Note: sdu should always be processed because data and timing advance updates are transmitted by the UE
static int8_t handle_dlsch(nr_mac_ue_t *mac, nr_downlink_indication_t *dl_info, int pdu_id)
{
  if (mac->ra.ra_state != nrRA_WAIT_RAR) // no HARQ for MSG2
    update_harq_status(mac,
                       dl_info->rx_ind->rx_indication_body[pdu_id].pdsch_pdu.harq_pid,
                       dl_info->rx_ind->rx_indication_body[pdu_id].pdsch_pdu.ack_nack);
  if(dl_info->rx_ind->rx_indication_body[pdu_id].pdsch_pdu.ack_nack) {
    /* successfully decoded DL: re-arm the RLF watchdog */
    nr_ue_rlf_watchdog_reset(mac);
    nr_ue_send_sdu(mac, dl_info, pdu_id);
  }

  return 0;
}

// L2 Abstraction Layer
// Note: sdu should always be processed because data and timing advance updates are transmitted by the UE
static int8_t handle_rar(nr_mac_ue_t *mac, nr_downlink_indication_t *dl_info, int pdu_id)
{

  if(dl_info->rx_ind->rx_indication_body[pdu_id].pdsch_pdu.ack_nack)
    nr_ue_send_sdu(mac, dl_info, pdu_id);

  return 0;
}

static void handle_rlm(rlm_t rlm_result, int frame, nr_mac_ue_t *mac)
{
  if (rlm_result == RLM_no_monitoring)
    return;
  bool is_sync = rlm_result == RLM_in_sync ? true : false;
  // nr_mac_rrc_sync_ind(mac->ue_id, frame, is_sync);
}

static int8_t handle_csirs_measurements(nr_mac_ue_t *mac,
                                        frame_t frame,
                                        int slot,
                                        fapi_nr_csirs_measurements_t *csirs_measurements)
{
  handle_rlm(csirs_measurements->radiolink_monitoring, frame, mac);
  return nr_ue_process_csirs_measurements(mac, frame, slot, csirs_measurements);
}


void prepare_msg4_msgb_feedback(nr_mac_ue_t *mac, int pid, int ack_nack)
{
  NR_UE_DL_HARQ_STATUS_t *current_harq = &mac->dl_harq_info[pid];
  int sched_slot = current_harq->ul_slot;
  int sched_frame = current_harq->ul_frame;
  PUCCH_sched_t pucch = {.n_CCE = current_harq->n_CCE,
                         .N_CCE = current_harq->N_CCE,
                         .ack_payload = ack_nack,
                         .n_harq = 1};
  current_harq->active = false;
  current_harq->ack_received = false;

  RA_config_t *ra = &mac->ra;
  if (ra->ra_pucch)
    LOG_D(NR_MAC, "[UE %d] Msg4/MsgB feedback prepared over a pending PUCCH\n", mac->id);
  ra->ra_pucch = calloc_or_fail(1, sizeof(*ra->ra_pucch));
  ra->ra_pucch->pucch_sched = pucch;
  ra->ra_pucch->sched_frame = sched_frame;
  ra->ra_pucch->sched_slot = sched_slot;
  /* NTN: ACK Msg4 готовится заранее (мгновенно при приёме PDSCH) и лежит до
   * слота передачи — переживает переключение BWP из RRCSetup, поэтому не
   * теряется даже при задержке канала в десятки мс. */
  LOG_D(NR_MAC, "[UE %d] prepared Msg4/MsgB HARQ-ACK PUCCH for %d.%d (ack %d)\n",
        mac->id, sched_frame, sched_slot, ack_nack);
}

void update_harq_status(nr_mac_ue_t *mac, uint8_t harq_pid, uint8_t ack_nack)
{
  NR_UE_DL_HARQ_STATUS_t *current_harq = &mac->dl_harq_info[harq_pid];

    if (current_harq->active) {
      LOG_D(PHY,"Updating harq_status for harq_id %d, ack/nak %d\n", harq_pid, current_harq->ack);
    // we can prepare feedback for MSG4 in advance
    if (mac->ra.ra_state == nrRA_WAIT_CONTENTION_RESOLUTION || mac->ra.ra_state == nrRA_WAIT_MSGB)
      prepare_msg4_msgb_feedback(mac, harq_pid, ack_nack);
    else {
      current_harq->ack = ack_nack;
      current_harq->ack_received = true;
    }
  }
  
  else if (!get_FeedbackDisabled(mac->sc_info.downlinkHARQ_FeedbackDisabled_r17, harq_pid)) {
    //shouldn't get here
    LOG_E(NR_MAC, "Trying to process acknack for an inactive harq process (%d)\n", harq_pid);
  }
}

int nr_ue_ul_indication(void *mac_p, nr_uplink_indication_t *ul_info)
{
  nr_mac_ue_t *mac = mac_p;
  int ret = pthread_mutex_lock(&mac->ul_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);
  LOG_D(PHY, "Locked in ul, slot %d\n", ul_info->slot);

  LOG_D(NR_MAC, "Not calling scheduler mac->ra.ra_state = %d\n", mac->ra.ra_state);

  if (is_ul_slot(ul_info->slot, &mac->frame_structure)) {
    nr_ue_ul_scheduler(mac, ul_info);
  }
  ret = pthread_mutex_unlock(&mac->ul_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);
  return 0;
}

static uint32_t nr_ue_dl_processing(nr_mac_ue_t *mac, nr_downlink_indication_t *dl_info)
{
  uint32_t ret_mask = 0x0;
  DevAssert(mac != NULL && dl_info != NULL);

  // DL indication after reception of DCI or DL PDU
  if (dl_info->dci_ind && dl_info->dci_ind->number_of_dcis) {
    LOG_D(MAC, "[L2][IF MODULE][DL INDICATION][DCI_IND]\n");
    for (int i = 0; i < dl_info->dci_ind->number_of_dcis; i++) {
      LOG_D(MAC, ">>>NR_IF_Module i=%d, dl_info->dci_ind->number_of_dcis=%d\n", i, dl_info->dci_ind->number_of_dcis);
      nr_dci_format_t dci_format = handle_dci(mac,
                                              dl_info->gNB_index,
                                              dl_info->frame,
                                              dl_info->slot,
                                              dl_info->dci_ind->dci_list + i);

      /* The check below filters out UL_DCIs which are being processed as DL_DCIs. */
      if (dci_format != NR_DL_DCI_FORMAT_1_0 && dci_format != NR_DL_DCI_FORMAT_1_1) {
        LOG_D(NR_MAC, "We are filtering a UL_DCI to prevent it from being treated like a DL_DCI\n");
        continue;
      }
      dci_pdu_rel15_t *def_dci_pdu_rel15 = &mac->def_dci_pdu_rel15[dl_info->slot][dci_format];
      g_harq_pid = def_dci_pdu_rel15->harq_pid.val;
      LOG_D(NR_MAC, "Setting harq_pid = %d and dci_index = %d (based on format)\n", g_harq_pid, dci_format);

      ret_mask |= (1 << FAPI_NR_DCI_IND);
      /* PDCCH decoded: the radio link is alive, re-arm the RLF watchdog */
      fapi_nr_dl_config_request_t *dl_config = get_dl_config_request(mac, dl_info->slot);
      nr_scheduled_response_t scheduled_response = {.dl_config = dl_config,
                                                    .mac = mac,
                                                    .module_id = dl_info->module_id,
                                                    .CC_id = dl_info->cc_id,
                                                    .phy_data = dl_info->phy_data};
      nr_ue_if_module_inst[dl_info->module_id]->scheduled_response(mac->stack_p->phy, &scheduled_response);
      // memset(def_dci_pdu_rel15, 0, sizeof(*def_dci_pdu_rel15));
    }
    dl_info->dci_ind = NULL;
  }

  if (dl_info->rx_ind != NULL) {

    for (int i = 0; i < dl_info->rx_ind->number_pdus; ++i) {

      fapi_nr_rx_indication_body_t rx_indication_body = dl_info->rx_ind->rx_indication_body[i];
      LOG_D(NR_MAC,
            "slot %d Sending DL indication to MAC. 1 PDU type %d of %d total number of PDUs \n",
            dl_info->slot,
            rx_indication_body.pdu_type,
            dl_info->rx_ind->number_pdus);

      switch(rx_indication_body.pdu_type){
        case FAPI_NR_RX_PDU_TYPE_SSB:
          handle_rlm(rx_indication_body.ssb_pdu.radiolink_monitoring,
                     dl_info->frame,
                     mac);
          if(rx_indication_body.ssb_pdu.decoded_pdu) {
            handle_ssb_meas(mac,
                            rx_indication_body.ssb_pdu.ssb_index,
                            rx_indication_body.ssb_pdu.rsrp_dBm,
                            rx_indication_body.ssb_pdu.sinr_dB);
            ret_mask |= (handle_bcch_bch(mac,
                                         dl_info->cc_id,
                                         dl_info->gNB_index,
                                         dl_info->phy_data,
                                         rx_indication_body.ssb_pdu.pdu,
                                         rx_indication_body.ssb_pdu.additional_bits,
                                         rx_indication_body.ssb_pdu.ssb_index,
                                         rx_indication_body.ssb_pdu.ssb_length,
                                         rx_indication_body.ssb_pdu.ssb_start_subcarrier,
                                         rx_indication_body.ssb_pdu.arfcn,
                                         rx_indication_body.ssb_pdu.cell_id)) << FAPI_NR_RX_PDU_TYPE_SSB;
          }
          break;
        case FAPI_NR_RX_PDU_TYPE_SIB:
          ret_mask |= (handle_bcch_dlsch(mac,
                                         rx_indication_body.pdsch_pdu.ack_nack,
                                         rx_indication_body.pdsch_pdu.pdu,
                                         rx_indication_body.pdsch_pdu.pdu_length)) << FAPI_NR_RX_PDU_TYPE_SIB;
          
          break;
        case FAPI_NR_RX_PDU_TYPE_DLSCH:
          ret_mask |= (handle_dlsch(mac, dl_info, i)) << FAPI_NR_RX_PDU_TYPE_DLSCH;
          break;
        case FAPI_NR_RX_PDU_TYPE_RAR:
          if (!dl_info->rx_ind->rx_indication_body[i].pdsch_pdu.ack_nack) {
            LOG_W(PHY, "Received a RAR-Msg2 but LDPC decode failed\n");
            // resume RAR response window timer if MSG2 decoding failed
            nr_timer_suspension(&mac->ra.response_window_timer);
          } else {
            LOG_D(PHY, "[UE %d] RAR-Msg2 decoded\n", mac->id);
          }
          ret_mask |= (handle_rar(mac, dl_info, i)) << FAPI_NR_RX_PDU_TYPE_RAR;
          break;
        case FAPI_NR_CSIRS_IND:
          ret_mask |= (handle_csirs_measurements(mac,
                                                 dl_info->frame,
                                                 dl_info->slot,
                                                 &rx_indication_body.csirs_measurements)) << FAPI_NR_CSIRS_IND;
          break;
        default:
          break;
      }
    }
    dl_info->rx_ind = NULL;
  }
  return ret_mask;
}

int nr_ue_dl_indication(void *stack_p, nr_downlink_indication_t *dl_info)
{
  uint32_t ret2 = 0;
  nr_mac_ue_t *mac = ((nr_ue_stack_t*)stack_p)->mac;
  int ret = pthread_mutex_lock(&mac->dl_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);
  if (!dl_info->dci_ind && !dl_info->rx_ind) {
    // DL indication to process DCI reception
    nr_ue_dl_scheduler(mac, dl_info);
  } else {
    // DL indication to process data channels
    ret2 = nr_ue_dl_processing(mac, dl_info);
  }
  ret = pthread_mutex_unlock(&mac->dl_if);
  AssertFatal(!ret, "mutex failed %d\n", ret);
  return ret2;
}

void nr_ue_slot_indication(void *argP, bool is_tx)
{
  nr_mac_ue_t *mac = (nr_mac_ue_t *)argP;
  if (is_tx) {
    int ret = pthread_mutex_lock(&mac->ul_if);
    AssertFatal(!ret, "mutex failed %d\n", ret);
    update_mac_ul_timers(mac);
    ret = pthread_mutex_unlock(&mac->ul_if);
    AssertFatal(!ret, "mutex failed %d\n", ret);
  } else {
    int ret = pthread_mutex_lock(&mac->dl_if);
    AssertFatal(!ret, "mutex failed %d\n", ret);
    update_mac_dl_timers(mac);
    ret = pthread_mutex_unlock(&mac->dl_if);
    AssertFatal(!ret, "mutex failed %d\n", ret);
  }
}

nr_ue_if_module_t *nr_ue_if_module_init(uint32_t module_id)
{
  if (nr_ue_if_module_inst[module_id] == NULL) {
    nr_ue_if_module_inst[module_id] = (nr_ue_if_module_t *)malloc(sizeof(nr_ue_if_module_t));
    memset((void*)nr_ue_if_module_inst[module_id],0,sizeof(nr_ue_if_module_t));

    nr_ue_if_module_inst[module_id]->cc_mask=0;
    nr_ue_if_module_inst[module_id]->current_frame = 0;
    nr_ue_if_module_inst[module_id]->current_slot = 0;
    nr_ue_if_module_inst[module_id]->phy_config_request = nr_ue_phy_config_request;
    nr_ue_if_module_inst[module_id]->synch_request = nr_ue_synch_request;
    nr_ue_if_module_inst[module_id]->scheduled_response = nr_ue_scheduled_response;
    nr_ue_if_module_inst[module_id]->dl_indication = nr_ue_dl_indication;
    nr_ue_if_module_inst[module_id]->ul_indication = nr_ue_ul_indication;
    nr_ue_if_module_inst[module_id]->slot_indication = nr_ue_slot_indication;
  }

  return nr_ue_if_module_inst[module_id];
}

// void RCconfig_nr_ue_macrlc(void) {
//   int j;
//   paramdef_t MACRLC_Params[] = MACRLCPARAMS_DESC;
//   paramlist_def_t MACRLC_ParamList = {CONFIG_STRING_MACRLC_LIST, NULL, 0};

//   config_getlist(config_get_if(), &MACRLC_ParamList, MACRLC_Params, sizeofArray(MACRLC_Params), NULL);
//   if (MACRLC_ParamList.numelt > 0) {
//     for (j = 0; j < MACRLC_ParamList.numelt; j++) {
//       if (strcmp(*(MACRLC_ParamList.paramarray[j][MACRLC_TRANSPORT_N_PREFERENCE_IDX].strptr), "nfapi") == 0) {
//         stub_eth_params.my_addr = strdup(
//             *(MACRLC_ParamList.paramarray[j][MACRLC_LOCAL_N_ADDRESS_IDX].strptr));
//         stub_eth_params.remote_addr = strdup(
//             *(MACRLC_ParamList.paramarray[j][MACRLC_REMOTE_N_ADDRESS_IDX].strptr));
//         stub_eth_params.my_portc =
//             *(MACRLC_ParamList.paramarray[j][MACRLC_LOCAL_N_PORTC_IDX].iptr);
//         stub_eth_params.remote_portc =
//             *(MACRLC_ParamList.paramarray[j][MACRLC_REMOTE_N_PORTC_IDX].iptr);
//         stub_eth_params.my_portd =
//             *(MACRLC_ParamList.paramarray[j][MACRLC_LOCAL_N_PORTD_IDX].iptr);
//         stub_eth_params.remote_portd =
//             *(MACRLC_ParamList.paramarray[j][MACRLC_REMOTE_N_PORTD_IDX].iptr);
//         stub_eth_params.transp_preference = ETH_UDP_MODE;
//       }
//     }
//   }
// }
