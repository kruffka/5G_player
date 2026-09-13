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

/* \file proto.h
 * \brief MAC functions prototypes for gNB and UE
 * \author R. Knopp, K.H. HSU
 * \date 2018
 * \version 0.1
 * \company Eurecom / NTUST
 * \email: knopp@eurecom.fr, kai-hsiang.hsu@eurecom.fr
 * \note
 * \warning
 */

#ifndef __LAYER2_MAC_UE_PROTO_H__
#define __LAYER2_MAC_UE_PROTO_H__

#include "mac_defs.h"
#include "stack/mac_nr/NR_MAC_COMMON/platform_types.h"
#include "stack/mac_nr/NR_UE_PHY_INTERFACE/NR_IF_Module.h"
#include "oai_asn1.h"
#include "stack/mac_nr/nr_mac_ue_entity.h"
#include "NR_SIB1.h"
#include "NR_SIB19-r17.h"

// #include "RRC/NR_UE/rrc_defs.h"
#include "nfapi/open-nFAPI/nfapi/public_inc/nfapi_nr_interface.h"

#define NR_DL_MAX_DAI                            (4)                      /* TS 38.213 table 9.1.3-1 Value of counter DAI for DCI format 1_0 and 1_1 */
#define NR_DL_MAX_NB_CW                          (2)                      /* number of downlink code word */

/**\brief initialize the field in nr_mac instance
   \param mac      MAC pointer */
void nr_ue_init_mac(nr_mac_ue_t *mac);

NR_UE_DL_BWP_t *get_dl_bwp_structure(nr_mac_ue_t *mac, int bwp_id, bool setup);
NR_UE_UL_BWP_t *get_ul_bwp_structure(nr_mac_ue_t *mac, int bwp_id, bool setup);

void send_srb0_rrc(int ue_id, const uint8_t *sdu, sdu_size_t sdu_len, void *data);
void update_mac_ul_timers(nr_mac_ue_t *mac);
void update_mac_dl_timers(nr_mac_ue_t *mac);
void nr_rrc_mac_configure_logicalChannelBearer(struct nr_ue_stack_s *stack_p,
                                               NR_LogicalChannelConfig_t *mac_lc_config,
                                               int rb_id,
                                               bool is_srb);
NR_LC_SCHEDULING_INFO *get_scheduling_info_from_lcid(nr_mac_ue_t *mac, NR_LogicalChannelIdentity_t lcid);

/**\brief apply default configuration values in nr_mac instance
   \param mac           mac instance */
void nr_ue_mac_default_configs(nr_mac_ue_t *mac);

void nr_ue_decode_mib(nr_mac_ue_t *mac, int cc_id);

void nr_rrc_mac_config_req_sib1(nr_mac_ue_t *mac, NR_SIB1_t *sib1, bool can_start_ra);
void nr_rrc_mac_config_req_sib19(nr_mac_ue_t *mac, NR_SIB19_r17_t *sib19, bool can_start_ra, int hfn, int frame);

void nr_rrc_mac_config_req_cg(nr_mac_ue_t *mac,
                              int cc_idP,
                              NR_CellGroupConfig_t *cell_group_config,
                              NR_UE_NR_Capability_t *ue_Capability);
void release_dl_BWP(nr_mac_ue_t *mac, int index);
void release_ul_BWP(nr_mac_ue_t *mac, int index);
void nr_release_mac_config_logicalChannelBearer(nr_mac_ue_t *mac, long channel_identity);

void nr_rrc_mac_config_req_mib(nr_mac_ue_t *mac, NR_MIB_t *mib, int sched_sib, bool barred);

struct position; /* forward declaration */
void nr_rrc_mac_resume_rb(module_id_t module_id, bool is_srb, int rb_id);
void nr_rrc_mac_config_req_reset(module_id_t module_id, NR_UE_MAC_reset_cause_t cause);

/**\brief initialization NR UE MAC instance(s)*/
nr_mac_ue_t * nr_l2_init_ue(int nb_inst);

/**\brief fetch MAC instance by module_id
   \param module_id index of MAC instance(s)*/
nr_mac_ue_t *get_mac_inst(module_id_t module_id);

void reset_mac_inst(nr_mac_ue_t *nr_mac);
void reset_ra(nr_mac_ue_t *nr_mac, bool free_prach);
void release_mac_configuration(nr_mac_ue_t *mac,
                               NR_UE_MAC_reset_cause_t cause);

/* RLF (radio link failure) handling:
 * - nr_ue_rlf_watchdog_reset(): re-arm the "no DL" watchdog (call on every
 *   successfully decoded DL PDSCH and on entering UE_CONNECTED);
 * - nr_ue_rlf_watchdog_tick(): per-slot tick while UE_CONNECTED; declares RLF
 *   (full MAC reset + re-attach from cell search) when the link is lost;
 * - nr_ue_declare_rlf(): declare RLF and restart initial attach. */
void nr_ue_rlf_watchdog_reset(nr_mac_ue_t *mac);
void nr_ue_rlf_watchdog_tick(nr_mac_ue_t *mac);
void nr_ue_declare_rlf(nr_mac_ue_t *mac);
/* UE-side RLC RLF handler (registered as rlf_handler on ue->stack.rlc in
 * nr_ue_app_init()): declares RLF on the owning UE MAC when its RLC exhausts
 * retransmissions (max RLC retx), so the UE re-attaches instead of idling in
 * UE_CONNECTED. */
void nr_ue_rlc_rlf(int rnti, void *rlc_p);

/**\brief called at each slot, slot length based on numerology. now use u=0, scs=15kHz, slot=1ms
          performs BSR/SR/PHR procedures, random access procedure handler and DLSCH/ULSCH procedures.
   \param dl_info     DL indication
   \param ul_info     UL indication*/
void nr_ue_ul_scheduler(nr_mac_ue_t *mac, nr_uplink_indication_t *ul_info);
void nr_ue_dl_scheduler(nr_mac_ue_t *mac, nr_downlink_indication_t *dl_info);

nfapi_nr_ue_csi_payload_t nr_ue_aperiodic_csi_reporting(nr_mac_ue_t *mac, dci_field_t csi_request, int tda, long *K2);

nr_dci_format_t nr_ue_process_dci_indication_pdu(nr_mac_ue_t *mac, frame_t frame, int slot, fapi_nr_dci_indication_pdu_t *dci);

int8_t nr_ue_process_csirs_measurements(nr_mac_ue_t *mac,
                                        frame_t frame,
                                        int slot,
                                        fapi_nr_csirs_measurements_t *csirs_measurements);
void nr_ue_aperiodic_srs_scheduling(nr_mac_ue_t *mac, long resource_trigger, int frame, int slot);

bool trigger_periodic_scheduling_request(nr_mac_ue_t *mac,
                                         PUCCH_sched_t *pucch,
                                         frame_t frame,
                                         int slot);

int nr_get_csi_measurements(nr_mac_ue_t *mac,
                            frame_t frame,
                            int slot,
                            nfapi_nr_ue_csi_payload_t *csi_payload,
                            NR_PUCCH_Resource_t **csi_pucch,
                            bool csi_on_pusch);

nfapi_nr_ue_csi_payload_t nr_get_csi_payload(nr_mac_ue_t *mac,
                                             int csi_report_id,
                                             CSI_mapping_t mapping_type,
                                             const NR_CSI_MeasConfig_t *csi_MeasConfig);

/* \brief Get payload (MAC PDU) from UE PHY
@param dl_info            pointer to dl indication
@param ul_time_alignment  pointer to timing advance parameters
@param pdu_id             index of DL PDU
@returns void
*/
void nr_ue_send_sdu(nr_mac_ue_t *mac, nr_downlink_indication_t *dl_info, int pdu_id);

typedef struct {
  union {
    NR_BSR_SHORT s;
    NR_BSR_LONG l;
    uint8_t lcg_bsr[8];
  } bsr;
  enum { b_none, b_long, b_short, b_short_trunc, b_long_trunc } type_bsr;
} type_bsr_t;

int nr_write_ce_ulsch_pdu(uint8_t *mac_ce,
                          nr_mac_ue_t *mac,
                          NR_SINGLE_ENTRY_PHR_MAC_CE *power_headroom,
                          const type_bsr_t *bsr,
                          uint8_t *mac_ce_end);

void ue_dci_configuration(nr_mac_ue_t *mac, fapi_nr_dl_config_request_t *dl_config, const frame_t frame, const int slot);
void set_precoding_information_parameters(nfapi_nr_ue_pusch_pdu_t *pusch_config_pdu,
                                          int n_antenna_port,
                                          long transformPrecoder,
                                          int precoding_information,
                                          NR_PUSCH_Config_t *pusch_Config);

bool get_downlink_ack(nr_mac_ue_t *mac, frame_t frame, int slot, PUCCH_sched_t *pucch);
initial_pucch_resource_t get_initial_pucch_resource(const int idx);
void multiplex_pucch_resource(nr_mac_ue_t *mac, PUCCH_sched_t *pucch, int num_res);
int16_t get_pucch_tx_power_ue(nr_mac_ue_t *mac,
                              int scs,
                              NR_PUCCH_Config_t *pucch_Config,
                              int delta_pucch,
                              uint8_t format_type,
                              uint16_t nb_of_prbs,
                              uint8_t freq_hop_flag,
                              uint8_t add_dmrs_flag,
                              uint8_t N_symb_PUCCH,
                              int subframe_number,
                              int O_uci,
                              uint16_t start_prb);
int get_pusch_tx_power_ue(
  nr_mac_ue_t *mac,
  int num_rb,
  int start_prb,
  uint16_t nb_symb_sch,
  uint16_t nb_dmrs_prb,
  uint16_t nb_ptrs_prb,
  uint16_t qm,
  uint16_t R,
  uint16_t beta_offset_csi1,
  uint32_t sum_bits_in_codeblocks,
  int delta_pusch,
  bool is_rar_tx_retx,
  bool transform_precoding);

int get_srs_tx_power_ue(nr_mac_ue_t *mac,
                        NR_SRS_Resource_t *srs_resource,
                        NR_SRS_ResourceSet_t *srs_resource_set,
                        int delta_srs,
                        bool is_configured_for_pusch_on_current_bwp);

int nr_ue_configure_pucch(nr_mac_ue_t *mac,
                           int slot,
                           frame_t frame,
                           uint16_t rnti,
                           PUCCH_sched_t *pucch,
                           fapi_nr_ul_config_pucch_pdu *pucch_pdu);

float nr_get_Pcmax(int p_Max,
                   uint16_t nr_band,
                   frame_type_t frame_type,
                   frequency_range_t frequency_range,
                   int channel_bandwidth_index,
                   int Qm,
                   bool powerBoostPi2BPSK,
                   int scs,
                   int N_RB_UL,
                   bool is_transform_precoding,
                   int n_prbs,
                   int start_prb);

float nr_get_Pcmin(int bandwidth_index);
void set_antenna_port_parameters(fapi_nr_dl_config_dlsch_pdu_rel15_t *dlsch_pdu, int n_cw, long *max_length, long *dmrs, int ant);
int get_sum_delta_pucch(nr_mac_ue_t *mac, int slot, frame_t frame);
void ul_ports_config(nr_mac_ue_t *mac,
                     int *n_front_load_symb,
                     nfapi_nr_ue_pusch_pdu_t *pusch_config_pdu,
                     dci_pdu_rel15_t *dci,
                     nr_dci_format_t dci_format);

bool init_RA(nr_mac_ue_t *mac);

/* Random Access */
/* \brief This function schedules the PRACH according to prach_ConfigurationIndex and TS 38.211 tables 6.3.3.2.x
and fills the PRACH PDU per each FD occasion.
@param mac pointer to MAC instance
@param frameP Frame index
@param slotP Slot index
@returns void
*/

void configure_csi_resource_mapping(fapi_nr_dl_config_csirs_pdu_rel15_t *csirs_config_pdu,
                                    const NR_CSI_RS_ResourceMapping_t *resourceMapping,
                                    uint32_t bwp_size,
                                    uint32_t bwp_start);

bool is_lcid_suspended(nr_mac_ue_t *mac, int lcid);
void nr_ra_contention_resolution_failed(nr_mac_ue_t *mac);
void nr_ra_succeeded(nr_mac_ue_t *mac, const frame_t frame, const int slot);
void nr_ra_backoff_setting(nr_mac_ue_t *mac);
void nr_get_RA_window(nr_mac_ue_t *mac);
void configure_initial_pucch(PUCCH_sched_t *pucch, int res_ind);
void release_PUCCH_SRS(nr_mac_ue_t *mac);
void nr_ue_reset_sync_state(nr_mac_ue_t *mac);
void nr_ue_send_synch_request(nr_mac_ue_t *mac, module_id_t module_id, int cc_id, const fapi_nr_synch_request_t *sync_req);
bool is_ss_monitor_occasion(const int frame, const int slot, const int slots_per_frame, const NR_SearchSpace_t *ss);

/**
 * @brief   Get UE sync state
 * @param   mod_id      UE ID
 * @return      UE sync state
 */
NR_UE_L2_STATE_t nr_ue_get_sync_state(module_id_t mod_id);
bool nr_ue_prach_scheduler(nr_mac_ue_t *mac, frame_t frameP, slot_t slotP);
int16_t get_prach_tx_power(nr_mac_ue_t *mac);
uint8_t nr_ue_get_sdu(nr_mac_ue_t *mac,
                             frame_t frame,
                             slot_t slot,
                             uint8_t *ulsch_buffer,
                             const uint32_t buflen,
                             int tx_power,
                             int P_MAX,
                             bool *BSRsent);
void nr_ue_schedule_msg3(nr_mac_ue_t *mac, int frame_tx, int slot_tx);
void schedule_RA_after_SR_failure(nr_mac_ue_t *mac);
void nr_rar_not_successful(nr_mac_ue_t *mac);
void ra_resource_selection(nr_mac_ue_t *mac);
void nr_Msg3_transmitted(nr_mac_ue_t *mac, frame_t frameP, slot_t slotP);
void trigger_MAC_UE_RA(nr_mac_ue_t *mac, dci_pdu_rel15_t *pdcch_order);
void nr_get_Msg3_MsgA_PUSCH_payload(nr_mac_ue_t *mac, uint8_t *buf, int TBS_max);
void handle_time_alignment_timer_expired(nr_mac_ue_t *mac);
void handle_ulsync_loss(nr_mac_ue_t *mac);
int8_t nr_ue_process_dci_freq_dom_resource_assignment(nfapi_nr_ue_pusch_pdu_t *pusch_config_pdu,
                                                      fapi_nr_dl_config_dlsch_pdu_rel15_t *dlsch_config_pdu,
                                                      NR_PDSCH_Config_t *pdsch_Config,
                                                      uint16_t n_RB_ULBWP,
                                                      uint16_t n_RB_DLBWP,
                                                      int start_DLBWP,
                                                      dci_field_t frequency_domain_assignment);

void ue_init_config_request(nr_mac_ue_t *mac, int scs);
void ue_init_ul_config_request_ntn(nr_mac_ue_t *mac, int slot_configs);

fapi_nr_dl_config_request_t *get_dl_config_request(nr_mac_ue_t *mac, int slot);

fapi_nr_ul_config_request_pdu_t *lockGet_ul_config(nr_mac_ue_t *mac, frame_t frame_tx, int slot_tx, uint8_t pdu_type);
void remove_ul_config_last_item(fapi_nr_ul_config_request_pdu_t *pdu);
fapi_nr_ul_config_request_pdu_t *fapiLockIterator(fapi_nr_ul_config_request_t *ul_config, frame_t frame_tx, int slot_tx);

void release_ul_config(fapi_nr_ul_config_request_pdu_t *pdu, bool clearIt);
int16_t compute_nr_SSB_PL(nr_mac_ue_t *mac, short ssb_rsrp_dBm);

// PUSCH scheduler:
// - Calculate the slot in which ULSCH should be scheduled. This is current slot + K2,
// - where K2 is the offset between the slot in which UL DCI is received and the slot
// - in which ULSCH should be scheduled. K2 is configured in RRC configuration.
// PUSCH Msg3 scheduler:
// - scheduled by RAR UL grant according to 8.3 of TS 38.213
int nr_ue_pusch_scheduler(const nr_mac_ue_t *mac,
                          const uint8_t is_Msg3,
                          const frame_t current_frame,
                          const int current_slot,
                          frame_t *frame_tx,
                          int *slot_tx,
                          const long k2);

/* \brief Function called by PHY to process the received RAR and check that the preamble matches what was sent by the gNB. It
provides the timing advance and t-CRNTI.
@param Mod_id Index of UE instance
@param CC_id Index to a component carrier
@param frame Frame index
@param ra_rnti RA_RNTI value
@param dlsch_buffer  Pointer to dlsch_buffer containing RAR PDU
@param t_crnti Pointer to PHY variable containing the T_CRNTI
@param preamble_index Preamble Index used by PHY to transmit the PRACH.  This should match the received RAR to trigger the rest of
random-access procedure
@param selected_rar_buffer the output buffer for storing the selected RAR header and RAR payload
@returns timing advance or 0xffff if preamble doesn't match
*/
void nr_ue_process_rar(nr_mac_ue_t *mac, nr_downlink_indication_t *dl_info, int pdu_id);
void nr_ue_process_mac_pdu(nr_mac_ue_t *mac, nr_downlink_indication_t *dl_info, int pdu_id);

int get_rnti_type(const nr_mac_ue_t *mac, const uint16_t rnti);

// Configuration of Msg3 PDU according to clauses:
// - 8.3 of 3GPP TS 38.213 version 16.3.0 Release 16
// - 6.1.2.2 of TS 38.214
// - 6.1.3 of TS 38.214
// - 6.2.2 of TS 38.214
// - 6.1.4.2 of TS 38.214
// - 6.4.1.1.1 of TS 38.211
// - 6.3.1.7 of 38.211
int nr_config_pusch_pdu(nr_mac_ue_t *mac,
                        NR_tda_info_t *tda_info,
                        nfapi_nr_ue_pusch_pdu_t *pusch_config_pdu,
                        dci_pdu_rel15_t *dci,
                        nfapi_nr_ue_csi_payload_t *csi_report,
                        RAR_grant_t *rar_grant,
                        rnti_t rnti,
                        int ss_type,
                        const nr_dci_format_t dci_format);


void nr_rrc_mac_transmit_slss_req(module_id_t module_id,
                                  uint8_t *sl_mib_payload,
                                  uint16_t tx_slss_id,
                                  NR_SL_SSB_TimeAllocation_r16_t *ssb_ta);
void nr_rrc_mac_config_req_sl_mib(module_id_t module_id,
                                  NR_SL_SSB_TimeAllocation_r16_t *ssb_ta,
                                  uint16_t rx_slss_id,
                                  uint8_t *sl_mib);

void sl_prepare_psbch_payload(NR_TDD_UL_DL_ConfigCommon_t *TDD_UL_DL_Config,
                              uint8_t *bits_0_to_7, uint8_t *bits_8_to_11,
                              uint8_t mu, uint8_t L, uint8_t Y);

uint8_t sl_decode_sl_TDD_Config(NR_TDD_UL_DL_ConfigCommon_t *TDD_UL_DL_Config,
                                uint8_t bits_0_to_7, uint8_t bits_8_to_11,
                                uint8_t mu, uint8_t L, uint8_t Y);

uint8_t sl_determine_sci_1a_len(uint16_t *num_subchannels,
                                NR_SL_ResourcePool_r16_t *rpool,
                                sidelink_sci_format_1a_fields_t *sci_1a);
/** \brief This function checks nr UE slot for Sidelink direction : Sidelink
 *  @param cfg      : Sidelink config request
 *  @param nr_frame : frame number
 *  @param nr_slot  : slot number
 *  @param frame duplex type  : Frame type
    @returns int : 0 or Sidelink slot type */
int sl_nr_ue_slot_select(const sl_nr_phy_config_request_t *cfg, int nr_slot, uint8_t frame_duplex_type);

void nr_ue_sidelink_scheduler(nr_sidelink_indication_t *sl_ind, nr_mac_ue_t *mac);

NR_SearchSpace_t *get_common_search_space(const nr_mac_ue_t *mac, const NR_SearchSpaceId_t ss_id);

#endif
