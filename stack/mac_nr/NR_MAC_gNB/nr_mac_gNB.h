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

/*! \file mac.h
* \brief MAC data structures, constant, and function prototype
* \author Navid Nikaein and Raymond Knopp, WIE-TAI CHEN
* \date 2011, 2018
* \version 0.5
* \company Eurecom, NTUST
* \email navid.nikaein@eurecom.fr, kroempa@gmail.com

*/
/** @defgroup _oai2  openair2 Reference Implementation
 * @ingroup _ref_implementation_
 * @{
 */

/*@}*/

#ifndef __LAYER2_NR_MAC_GNB_H__
#define __LAYER2_NR_MAC_GNB_H__

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include "seq_arr.h"
#include "stack/mac_nr/NR_MAC_COMMON/nr_common.h"
#include "byte_array.h"
#include "stack/mac_nr/mac_config.h"
#include "stack/rlc_nr/nr_rlc_api.h"

#define NR_SCHED_LOCK(lock)                                        \
  do {                                                             \
    int rc = pthread_mutex_lock(lock);                             \
    AssertFatal(rc == 0, "error while locking scheduler mutex, pthread_mutex_lock() returned %d\n", rc); \
  } while (0)

#define NR_SCHED_UNLOCK(lock)                                      \
  do {                                                             \
    int rc = pthread_mutex_unlock(lock);                           \
    AssertFatal(rc == 0, "error while locking scheduler mutex, pthread_mutex_unlock() returned %d\n", rc); \
  } while (0)

#define NR_SCHED_ENSURE_LOCKED(lock)\
  do {\
    int rc = pthread_mutex_trylock(lock); \
    AssertFatal(rc == EBUSY, "this function should be called with the scheduler mutex locked, pthread_mutex_trylock() returned %d\n", rc);\
  } while (0)

/* RRC */
#include "NR_BCCH-BCH-Message.h"
#include "NR_CellGroupConfig.h"
#include "NR_BCCH-DL-SCH-Message.h"

/* PHY */
#include "time_meas.h"

/* Interface */
#include "nfapi_nr_interface_scf.h"
#include "nfapi_nr_interface.h"
#include "stack/mac_nr/NR_PHY_INTERFACE/NR_IF_Module.h"

/* MAC */
#include "stack/mac_nr/NR_MAC_COMMON/nr_mac_common.h"
#include "stack/mac_nr/NR_MAC_gNB/mac_config.h"
#include "NR_TAG.h"

/* Defs */
#define MAX_NUM_BWP 5
#define MAX_NUM_CORESET 12
#define MAX_NUM_CCE 90
/*!\brief Maximum number of random access process */
#define NR_NB_RA_PROC_MAX 16
#define MAX_NUM_OF_SSB 64
#define MAX_NUM_NR_PRACH_PREAMBLES 64
#define CCCH_SDU_SIZE                           (1024)

uint8_t nr_get_rv(int rel_round);

/*! \brief NR_list_t is a "list" (of users, HARQ processes, slices, ...).
 * Especially useful in the scheduler and to keep "classes" of users. */
typedef struct {
  int head;
  int *next;
  int tail;
  int len;
} NR_list_t;

typedef enum {
  nrRA_gNB_IDLE,
  nrRA_Msg2,
  nrRA_WAIT_MsgA_PUSCH,
  nrRA_WAIT_Msg3,
  nrRA_Msg3_retransmission,
  nrRA_Msg4,
  nrRA_MsgB,
  nrRA_WAIT_Msg4_MsgB_ACK,
} RA_gNB_state_t;

static const char *const nrra_text[] =
    {"IDLE", "Msg2", "WAIT_MsgA_PUSCH", "WAIT_Msg3", "Msg3_retransmission", "Msg4", "MsgB", "WAIT_Msg4_MsgB_ACK"};

typedef struct {
  int idx;
  bool new_beam;
} NR_beam_alloc_t;

typedef struct NR_preamble_ue {
  uint8_t num_preambles;
  uint8_t preamble_list[MAX_NUM_NR_PRACH_PREAMBLES];
} NR_preamble_ue_t;

typedef struct NR_sched_pdcch {
  uint16_t BWPSize;
  uint16_t BWPStart;
  uint8_t CyclicPrefix;
  uint8_t SubcarrierSpacing;
  uint8_t StartSymbolIndex;
  uint8_t CceRegMappingType;
  uint8_t RegBundleSize;
  uint8_t InterleaverSize;
  uint16_t ShiftIndex;
  uint8_t DurationSymbols;
  uint16_t n_rb;
  uint16_t rb_start;
} NR_sched_pdcch_t;

/*! \brief gNB template for the Random access information */
typedef struct {
  /// Flag to indicate this process is active
  RA_gNB_state_t ra_state;
  /// CORESET0 configured flag
  int coreset0_configured;
  /// Frame where preamble was received
  int preamble_frame;
  /// Slot where preamble was received
  uint8_t preamble_slot;
  /// Received preamble_index
  uint8_t preamble_index;
  /// Timing offset indicated by PHY
  int16_t timing_offset;
  /// Subframe where Msg2 is to be sent
  uint8_t Msg2_slot;
  /// Frame where Msg2 is to be sent
  frame_t Msg2_frame;
  /// Subframe where Msg3 is to be sent
  slot_t Msg3_slot;
  /// Frame where Msg3 is to be sent
  frame_t Msg3_frame;
  /// Msg3 time domain allocation index
  int Msg3_tda_id;
  /// Msg3 beam matrix index
  NR_beam_alloc_t Msg3_beam;
  /// harq_pid used for Msg4 transmission
  uint8_t harq_pid;
  /// RA RNTI allocated from received PRACH
  uint16_t RA_rnti;
  /// MsgB RNTI allocated from received MsgA
  uint16_t MsgB_rnti;
  /// Received UE Contention Resolution Identifier
  uint8_t cont_res_id[6];
  /// Msg3 first RB
  int msg3_first_rb;
  /// Msg3 number of RB
  int msg3_nb_rb;
  /// Msg3 BWP start
  int msg3_bwp_start;
  /// Msg3 TPC command
  uint8_t msg3_TPC;
  /// Round of Msg3 HARQ
  uint8_t msg3_round;
  int msg3_startsymb;
  int msg3_nbSymb;
  /// MAC PDU length for Msg4
  int mac_pdu_length;
  /// Preambles for contention-free access
  NR_preamble_ue_t preambles;
  int contention_resolution_timer;
  nr_ra_type_t ra_type;
  /// CFRA flag
  bool cfra;
} NR_RA_t;

/*! \brief gNB common channels */
typedef struct {
  frame_type_t frame_type;
  NR_BCCH_BCH_Message_t *mib;
  NR_BCCH_DL_SCH_Message_t *sib1;
  seq_arr_t *du_SIBs;
  NR_ServingCellConfigCommon_t *ServingCellConfigCommon;
  /// pre-configured ServingCellConfig that is default for every UE
  NR_ServingCellConfig_t *pre_ServingCellConfig;
  /// Outgoing MIB PDU for PHY
  uint8_t MIB_pdu[3];
  /// Outgoing BCCH pdu for PHY
  #define NR_MAX_SIB_LENGTH 2976 // 3GPP TS 38.331 section 5.2.1
  uint8_t sib1_bcch_pdu[NR_MAX_SIB_LENGTH / 8];
  int sib1_bcch_length;
  /// used for otherSIB data
  uint8_t other_sib_bcch_pdu[2][NR_MAX_SIB_LENGTH / 8];
  int other_sib_bcch_length[2];
  /// VRB map for common channels
  uint16_t vrb_map[MAX_NUM_BEAM_PERIODS][275];
  /// VRB map for common channels and PUSCH, dynamically allocated because
  /// length depends on number of slots and RBs
  uint16_t *vrb_map_UL[MAX_NUM_BEAM_PERIODS];
  ///Number of active SSBs
  int num_active_ssb;
  //Total available prach occasions per configuration period
  int total_prach_occasions_per_config_period;
  //Total available prach occasions
  int total_prach_occasions;
  //Max Association period
  int max_association_period;
  //SSB index
  uint8_t ssb_index[MAX_NUM_OF_SSB];
  //CB preambles for each SSB
  int cb_preambles_per_ssb;
  /// Max prach length in slots
  int prach_len;
  nr_prach_info_t prach_info;
} NR_COMMON_channels_t;

// SP ZP CSI-RS Resource Set Activation/Deactivation MAC CE
typedef struct sp_zp_csirs {
  bool is_scheduled;     //ZP CSI-RS ACT/Deact MAC CE is scheduled
  bool act_deact;        //Activation/Deactivation indication
  uint8_t serv_cell_id;  //Identity of Serving cell for which MAC CE applies
  uint8_t bwpid;         //Downlink BWP id
  uint8_t rsc_id;        //SP ZP CSI-RS resource set
} sp_zp_csirs_t;

//SP CSI-RS / CSI-IM Resource Set Activation/Deactivation MAC CE
#define MAX_CSI_RESOURCE_SET 64
typedef struct csi_rs_im {
  bool is_scheduled;
  bool act_deact;
  uint8_t serv_cellid;
  uint8_t bwp_id;
  bool im;
  uint8_t csi_im_rsc_id;
  uint8_t nzp_csi_rsc_id;
  uint8_t nb_tci_resource_set_id;
  uint8_t tci_state_id [ MAX_CSI_RESOURCE_SET ];
} csi_rs_im_t;

typedef struct pdcchStateInd {
  bool is_scheduled;
  uint8_t servingCellId;
  uint8_t coresetId;
  uint8_t tciStateId;
  bool tci_present_inDCI;
} pdcchStateInd_t;

typedef struct pucchSpatialRelation {
  bool is_scheduled;
  uint8_t servingCellId;
  uint8_t bwpId;
  uint8_t pucchResourceId;
  bool s0tos7_actDeact[8];
} pucchSpatialRelation_t;

typedef struct SPCSIReportingpucch {
  bool is_scheduled;
  uint8_t servingCellId;
  uint8_t bwpId;
  bool s0tos3_actDeact[4];
} SPCSIReportingpucch_t;

#define MAX_APERIODIC_TRIGGER_STATES 128 //38.331                               
typedef struct aperiodicCSI_triggerStateSelection {
  bool is_scheduled;
  uint8_t servingCellId;
  uint8_t bwpId;
  uint8_t highestTriggerStateSelected;
  bool triggerStateSelection[MAX_APERIODIC_TRIGGER_STATES];
} aperiodicCSI_triggerStateSelection_t;

#define MAX_TCI_STATES 128 //38.331                                             
typedef struct pdschTciStatesActDeact {
  bool is_scheduled;
  uint8_t servingCellId;
  uint8_t bwpId;
  uint8_t highestTciStateActivated;
  bool tciStateActDeact[MAX_TCI_STATES];
  uint8_t codepoint[8];
} pdschTciStatesActDeact_t;

typedef struct UE_info {
  sp_zp_csirs_t sp_zp_csi_rs;
  csi_rs_im_t csi_im;
  pdcchStateInd_t pdcch_state_ind;
  pucchSpatialRelation_t pucch_spatial_relation;
  SPCSIReportingpucch_t SP_CSI_reporting_pucch;
  aperiodicCSI_triggerStateSelection_t aperi_CSI_trigger;
  pdschTciStatesActDeact_t pdsch_TCI_States_ActDeact;
} NR_UE_mac_ce_ctrl_t;

typedef struct NR_sched_pucch {
  bool active;
  int frame;
  int ul_slot;
  bool sr_flag;
  int csi_bits;
  bool simultaneous_harqcsi;
  uint8_t dai_c;
  uint8_t timing_indicator;
  uint8_t resource_indicator;
  int r_pucch;
  int prb_start;
  int second_hop_prb;
  int nr_of_symb;
  int start_symb;
} NR_sched_pucch_t;

typedef struct NR_pusch_dmrs {
  uint8_t N_PRB_DMRS;
  uint8_t num_dmrs_symb;
  uint16_t ul_dmrs_symb_pos;
  uint8_t num_dmrs_cdm_grps_no_data;
  nfapi_nr_dmrs_type_e dmrs_config_type;
  int dmrs_scrambling_id;
  int pusch_identity;
  int scid;
  int low_papr_sequence_number;
  NR_PTRS_UplinkConfig_t *ptrsConfig;
} NR_pusch_dmrs_t;

typedef struct NR_sched_pusch {
  int frame;
  int slot;
  int mu;

  /// RB allocation within active uBWP
  uint16_t rbSize;
  uint16_t rbStart;

  /// MCS
  uint8_t mcs;

  /// TBS-related info
  uint16_t R;
  uint8_t Qm;
  uint32_t tb_size;

  /// UL HARQ PID to use for this UE, or -1 for "any new"
  int8_t ul_harq_pid;
  uint8_t nrOfLayers;
  int tpmi;

  // time_domain_allocation is the index of a list of tda
  int time_domain_allocation;
  NR_tda_info_t tda_info;
  NR_pusch_dmrs_t dmrs_info;
  bwp_info_t bwp_info;
  int phr_txpower_calc;
} NR_sched_pusch_t;

typedef struct NR_sched_srs {
  int frame;
  int slot;
  bool srs_scheduled;
} NR_sched_srs_t;

typedef struct NR_pdsch_dmrs {
  uint8_t dmrs_ports_id;
  uint8_t N_PRB_DMRS;
  uint8_t N_DMRS_SLOT;
  uint16_t dl_dmrs_symb_pos;
  uint8_t numDmrsCdmGrpsNoData;
  uint32_t scrambling_id;
  int n_scid;
  nfapi_nr_dmrs_type_e dmrsConfigType;
  NR_PTRS_DownlinkConfig_t *phaseTrackingRS;
} NR_pdsch_dmrs_t;

typedef struct NR_sched_pdsch {
  /// RB allocation within active BWP
  uint16_t rbSize;
  uint16_t rbStart;

  /// MCS-related infos
  uint8_t mcs;

  /// TBS-related info
  uint16_t R;
  uint8_t Qm;
  uint32_t tb_size;

  /// DL HARQ PID to use for this UE, or -1 for "any new"
  int8_t dl_harq_pid;

  // pucch format allocation
  int16_t pucch_allocation;

  uint16_t pm_index;
  uint8_t nrOfLayers;
  bwp_info_t bwp_info;
  NR_pdsch_dmrs_t dmrs_parms;
  // time_domain_allocation is the index of a list of tda
  int time_domain_allocation;
  NR_tda_info_t tda_info;
  /// Индекс слота луча (beam.idx), в чьём vrb_map[beam_idx] лежит этот грант.
  /// Нужен пост-обработке (дозаполнение RB), чтобы не перепутать карту луча:
  /// beam.idx — это позиция в beam_allocation[], а не UE_beam_index.
  int beam_idx;
} NR_sched_pdsch_t;

typedef struct NR_UE_harq {
  bool is_waiting;
  uint8_t ndi;
  uint8_t round;
  uint16_t feedback_frame;
  uint16_t feedback_slot;

  /* Transport block to be sent using this HARQ process */
  byte_array_t transportBlock;
  uint32_t tb_size;  // size of currently stored TB

  /// sched_pdsch keeps information on MCS etc used for the initial transmission
  NR_sched_pdsch_t sched_pdsch;
} NR_UE_harq_t;

//! fixme : need to enhace for the multiple TB CQI report

typedef struct NR_bler_stats {
  frame_t last_frame;
  float bler;
  uint8_t mcs;
  uint64_t rounds[8];
  /* Снимок UE->mac_stats.<dir>.errors на момент последнего обновления AMC.
   * Нужен, когда HARQ-ретрансмиссии выключены (harq_round_max == 1 /
   * disable_harq): NACK сразу прерывает процесс и НЕ инкрементирует rounds[1],
   * поэтому BLER меряется по макро-ошибкам (errors), а не по retx-раундам. */
  uint64_t errors;
} NR_bler_stats_t;

//
/*! As per spec 38.214 section 5.2.1.4.2
 * - if the UE is configured with the higher layer parameter groupBasedBeamReporting set to 'disabled', the UE shall report in
  a single report nrofReportedRS (higher layer configured) different CRI or SSBRI for each report setting.
 * - if the UE is configured with the higher layer parameter groupBasedBeamReporting set to 'enabled', the UE shall report in a
  single reporting instance two different CRI or SSBRI for each report setting, where CSI-RS and/or SSB
  resources can be received simultaneously by the UE either with a single spatial domain receive filter, or with
  multiple simultaneous spatial domain receive filter
*/
#define MAX_NR_OF_REPORTED_RS 4

struct CRI_RI_LI_PMI_CQI {
  uint8_t cri;
  uint8_t ri;
  uint8_t li;
  uint8_t pmi_x1;
  uint8_t pmi_x2;
  uint8_t wb_cqi_1tb;
  uint8_t wb_cqi_2tb;
  uint8_t cqi_table;
  uint8_t csi_report_id;
  bool print_report;
};

typedef struct RSRP_report {
  uint8_t nr_reports;
  uint8_t resource_id[MAX_NR_OF_REPORTED_RS];
  int RSRP[MAX_NR_OF_REPORTED_RS];
  // SINR index according to tables 10.1.16.1-1, 10.1.16.1-2
  int SINR_index[MAX_NR_OF_REPORTED_RS];
} RSRP_report_t;

struct CSI_Report {
  struct CRI_RI_LI_PMI_CQI cri_ri_li_pmi_cqi_report;
  RSRP_report_t ssb_rsrp_report;
  RSRP_report_t csirs_rsrp_report;
};

#define MAX_SR_BITLEN 8

/*! As per the spec 38.212 and table:  6.3.1.1.2-12 in a single UCI sequence we can have multiple CSI_report 
  the number of CSI_report will depend on number of CSI resource sets that are configured in CSI-ResourceConfig RRC IE
  From spec 38.331 from the IE CSI-ResourceConfig for SSB RSRP reporting we can configure only one resource set 
  From spec 38.214 section 5.2.1.2 For periodic and semi-persistent CSI Resource Settings, the number of CSI-RS Resource Sets configured is limited to S=1
 */
#define MAX_CSI_RESOURCE_SET_IN_CSI_RESOURCE_CONFIG 16

typedef enum {
  INACTIVE = 0,
  ACTIVE_NOT_SCHED,
  ACTIVE_SCHED
} NR_UL_harq_states_t;

typedef struct NR_UE_ul_harq {
  bool is_waiting;
  uint8_t ndi;
  uint8_t round;
  uint16_t feedback_slot;

  /// sched_pusch keeps information on MCS etc used for the initial transmission
  NR_sched_pusch_t sched_pusch;
} NR_UE_ul_harq_t;

typedef struct NR_QoS_config_s {
  int fiveQI;
  int priority;
} NR_QoS_config_t;

typedef struct nr_lc_config {
  uint8_t lcid;
  /// flag if corresponding RB is suspended
  bool suspended;
  /// priority as specified in 38.321
  int priority;
  /// associated NSSAI for DRB
  // nssai_t nssai;
  /// QoS config for DRB
  NR_QoS_config_t qos_config[NR_MAX_NUM_QFI];
} nr_lc_config_t;
/*! \brief scheduling control information set through an API */
#define MAX_CSI_REPORTS 48
typedef struct {
  /// CCE index and aggregation, should be coherent with cce_list
  NR_SearchSpace_t *search_space;
  NR_ControlResourceSet_t *coreset;
  NR_sched_pdcch_t sched_pdcch;

  /// CCE index and Aggr. Level are shared for PUSCH/PDSCH allocation decisions
  /// corresponding to the sched_pusch/sched_pdsch structures below
  int cce_index;
  uint8_t aggregation_level;

  /// Array of PUCCH scheduling information
  /// Its size depends on TDD configuration and max feedback time
  /// There will be a structure for each UL slot in the active period determined by the size
  NR_sched_pucch_t *sched_pucch;
  int sched_pucch_size;

  /// Sched PUSCH: scheduling decisions, copied into HARQ and cleared every TTI
  NR_sched_pusch_t sched_pusch;

  /// Sched SRS: scheduling decisions
  NR_sched_srs_t sched_srs;

  /// uplink bytes that are currently scheduled
  int sched_ul_bytes;
  /// estimation of the UL buffer size
  int estimated_ul_buffer;

  /// PHR info: power headroom level (dB)
  int ph;
  /// PHR info: power headroom level (dB) for 1 PRB
  int ph0;

  /// PHR info: nominal UE transmit power levels (dBm)
  int pcmax;

  /// Sched PDSCH: scheduling decisions, copied into HARQ and cleared every TTI
  NR_sched_pdsch_t sched_pdsch;
  /// UE-estimated maximum MCS (from CSI-RS)
  uint8_t dl_max_mcs;
  uint8_t dl_min_mcs;
  /// UE-estimated minimum/maximum MCS for UL (per-UE cap, mirrors dl_max/dL_min_mcs)
  uint8_t ul_max_mcs;
  uint8_t ul_min_mcs;

  /// For UL synchronization: store last UL scheduling grant
  frame_t last_ul_frame;
  slot_t last_ul_slot;

  /// Starvation-aware PF: монотонный абсолютный слот модели
  /// последнего фактически выданного DL/UL-гранта. pf_dl/pf_ul используют его
  /// для «веса голода» в коэффициенте PF: UE, давно не обслуживавшийся,
  /// получает повышенный приоритет — bounded scheduling latency, ни один UE не
  /// монополизирует ресурсы. 0 = грант ещё не выдавался (ленивая инициализация).
  uint64_t last_dl_sched_slot;
  uint64_t last_ul_sched_slot;
  /// Last monotonic DL TBS counter sampled by the UE-level PF service EWMA.
  uint64_t last_dl_pf_bytes;
  /// Last monotonic UL useful-byte counter sampled by the UE-level PF EWMA.
  uint64_t last_ul_pf_bytes;
  /// --- Внутрисотовый планировщик UE: drr-счётчики (ue_sched_policy=drr) -----
  /// Дефицит в байтах: D += max(1, backlog/NR_DRR_QUANTUM_DIV) в каждом слоте,
  /// где UE допустим к выдаче; после выдачи гранта D = max(0, D − TBS).
  /// При pf/rr/maxci не читаются и не меняются (поведение прежнее).
  int drr_deficit_dl;
  int drr_deficit_ul;
  /// Слот приёма последнего Scheduling Request (0 = нет активного SR).
  /// Нужен для метрики SR→UL-грант: задержка = слот выдачи гранта − слот SR.
  uint64_t sr_rx_slot;

  /// total amount of data awaiting for this UE
  uint32_t num_total_bytes;
  uint16_t dl_pdus_total;
  /// per-LC status data
  mac_rlc_status_resp_t rlc_status[NR_MAX_NUM_LCID];

  /// Estimation of HARQ from BLER
  NR_bler_stats_t dl_bler_stats;
  NR_bler_stats_t ul_bler_stats;

  /// Последний MCS, реально назначенный планировщиком для этого UE
  /// (обновляется в момент назначения, персистентен между TTI; -1 = ещё не было)
  int8_t last_mcs_dl;
  int8_t last_mcs_ul;

  /// BLER канала (модель SINR->BLER), присылаемый моделью из src/sim/model.c.
  /// Используется планировщиком для MCS-адаптации при disable_harq, когда
  /// HARQ-статистика (rounds/errors) недоступна и всегда равна нулю.
  double channel_bler_dl;
  double channel_bler_ul;

  /// Свежий 4-битный wideband CQI (0..15), который модель обновляет для ВСЕХ
  /// подключённых UE из текущего SINR (периодически, независимо от грантов).
  /// Правила выбора соты берут r_c именно отсюда, а не из MCS последнего
  /// гранта, которая у давно не обслуживавшихся сот замирает. 0 = нет отчёта.
  int8_t dl_cqi;

  /// --- Прямое управление MCS внешним контроллером (пилотный режим) ------
  /// >= 0: планировщик обязан использовать ровно это значение MCS и НЕ
  /// вызывать внутреннюю петлю BLER (get_mcs_from_bler); -1: штатное поведение
  /// (значение по умолчанию; при выключенных ключах стенда ничего не меняется).
  int8_t mcs_override_dl;
  int8_t mcs_override_ul;

  /// Risk-aware PF ((23)): вес UE в PF умножается на ожидаемую полезную
  /// долю (1 − Ē)^α с BLER, который планировщик получил от правила/прогноза.
  /// Ключ mac_config: risk_aware_pf (0 = прежнее поведение) и α
  /// (risk_aware_pf_alpha, по умолчанию 1).
  bool risk_aware_pf;
  double risk_aware_pf_alpha;

  /// --- Честные счётчики объёма UL (для метрик выданного/полезного) ----------
  /// ul_granted_bytes: суммарный размер выданных UL-транспортных блоков;
  /// ul_useful_bytes: принятые полезные байты данных (DTCH/DCCH payload).
  /// Позволяют считать «потери гранта» = 1 - useful/granted без прокси.
  uint64_t ul_granted_bytes;
  uint64_t ul_useful_bytes;

  /// --- BSR age/rate для age-aware UL grant (новый режим, выкл. по умолчанию)
  /// last_bsr_slot — физический слот последнего принятого BSR; have_bsr — был ли
  /// BSR вообще; last_bsr_value — абсолютная оценка буфера из BSR; bsr_rate_ewma
  /// — EWMA темпа прихода в байтах/слот (по приращениям BSR).
  uint64_t last_bsr_slot;
  bool     have_bsr;
  uint32_t last_bsr_value;
  uint64_t last_bsr_useful_bytes;
  double   bsr_rate_ewma;
  /// Оценка темпа прихода UL по фактическим полезным байтам (обновляется
  /// каждый вызов pf_ul; не зависит от периода BSR).
  uint64_t last_ul_rate_slot;
  uint64_t last_ul_rate_bytes;
  bool     have_ul_rate;
  double   ul_rate_ewma;
  /// Диагностика для [CSI ul]: возраст BSR и оценка буфера на момент решения.
  double   bsr_age_slots;
  double   bsr_bhat_bytes;
  /// Диагностика DAAG: сколько уже обслужено с момента BSR, горизонт в слотах,
  /// оценка темпа (байт/слот) и итоговый B_eff.
  double   ul_pred_served_bytes;
  double   ul_pred_h_slots;
  double   ul_pred_lambda;
  double   ul_pred_bhat_bytes;
  /// Слот последней печати диагностики DAAG (не чаще раза в секунду).
  uint64_t ul_pred_log_slot;

  /// --- Общая fairness DL/UL (новый режим, выкл. по умолчанию) ---------
  /// При joint_fairness знаменатель PF в обоих направлениях включает суммарную
  /// скорость UE: dl_thr_ue + kappa * ul_thr_ue.
  bool     joint_fairness;
  double   joint_fairness_kappa;

  /// --- Проактивный минимальный UL-грант (см. gnb_mac_config_t) ---------------
  /// Оценка цепи on/off по наблюдаемой активности UE на приёмнике gNB:
  ///   act_on      — текущее наблюдённое состояние (есть полезные байты/BSR);
  ///   act_N0/N1   — сколько слотов наблюдалось в off/on;
  ///   act_N01/N10 — число переходов off->on и on->off;
  ///   act_last_change_slot — слот последнего перехода (для tau в прогнозе).
  /// Корректор порога: theta (логит) обновляется по факту «пустой/полезный»
  /// грант, чтобы доля пустых грантов сходилась к цели w* при любом трафике.
  bool     act_on;
  uint64_t act_N0, act_N1, act_N01, act_N10;
  uint64_t act_last_change_slot;
  uint64_t act_last_useful_slot;
  uint64_t min_grant_last_slot;      /* слот последнего минимального гранта */
  uint64_t min_grant_verdict_slot;   /* когда вынести вердикт по последнему (0 = нет) */
  uint64_t min_grant_target_slot;    /* физический слот PUSCH, назначенный минимальным грантом */
  bool     min_grant_useful;         /* был ли он полезен */
  bool     min_grant_is_status_only; /* выдан как STATUS-минимум (без прогноза) */
  bool     min_grant_pending;        /* решение «дать минимальный грант» в этом слоте */
  int      min_grant_bytes;          /* адаптивный объём soft-CG (0 = min_grant_prb) */
  uint64_t ul_useful_seen;           /* снимок ul_useful_bytes для детекции приёма */
  double   pro_th_theta;             /* порог решения в единицах логита */
  uint64_t pro_grants, pro_grants_useful, pro_grants_waste;
  uint64_t pro_skip_low_p;           /* решений «не давать» из-за низкого p_on */

  uint16_t ta_frame;
  int16_t ta_update;
  bool ta_apply;
  uint8_t tpc0;
  uint8_t tpc1;
  int raw_rssi;
  int pusch_snrx10;
  int pucch_snrx10;
  uint16_t ul_rssi;
  int pusch_consecutive_dtx_cnt;
  int pucch_consecutive_dtx_cnt;
  bool ul_failure;
  int ul_failure_timer;
  int release_timer;
  struct CSI_Report CSI_report;
  bool SR;
  /// information about every HARQ process
  NR_UE_harq_t harq_processes[NR_MAX_HARQ_PROCESSES];
  /// HARQ processes that are free
  NR_list_t available_dl_harq;
  /// HARQ processes that await feedback
  NR_list_t feedback_dl_harq;
  /// HARQ processes that await retransmission
  NR_list_t retrans_dl_harq;
  /// information about every UL HARQ process
  NR_UE_ul_harq_t ul_harq_processes[NR_MAX_HARQ_PROCESSES];
  /// UL HARQ processes that are free
  NR_list_t available_ul_harq;
  /// UL HARQ processes that await feedback
  NR_list_t feedback_ul_harq;
  /// UL HARQ processes that await retransmission
  NR_list_t retrans_ul_harq;
  NR_UE_mac_ce_ctrl_t UE_mac_ce_ctrl; // MAC CE related information

  /// Timer for RRC processing procedures and transmission activity
  NR_timer_t transm_interrupt;

  /// sri, ul_ri and tpmi based on SRS
  nr_srs_feedback_t srs_feedback;

  /// per-LC configuration
  seq_arr_t lc_config;

  // pdcch closed loop adjust for PDCCH aggregation level, range <0, 1>
  // 0 - good channel, 1 - bad channel
  float pdcch_cl_adjust;

  /// NTN: per-UE one-way задержка канала (в слотах), восстановленная при RA
  /// как (слот приёма PRACH) - (слот передачи RO) и обновляемая моделью.
  /// 0 = неизвестна, использовать cellSpecificKoffset_slots.
  int ntn_koffset_slots;
} NR_UE_sched_ctrl_t;

/* ---------------------------------------------------------------------------
 * Starvation-aware PF (proportional fair) weight.
 *
 * Классический PF (coeff = tbs / thr) при равных коэффициентах у нескольких
 * UE отдаёт предпочтение первому в списке connected_ue_list: компаратор
 * возвращает 0 при равенстве, а qsort для малого массива сохраняет исходный
 * порядок. В стационаре у одинаковых UE thr сходится, коэффициенты выравниваются
 * и один UE (первый) постоянно «забирает» ресурсы, остальные не получают грантов
 * и уходят в RLF.
 *
 * Вес голода умножает PF-коэффициент: UE, не получавший грант `gap` слотов,
 * получает множитель (1 + ALPHA*gap). Сама PF-метрика tbs/thr сохраняется —
 * меняется только приоритет «заждавшихся» UE, что гарантирует ограниченную
 * задержку планирования (bounded scheduling latency) без отказа от PF.
 * Вклад ограничен w_max, чтобы планировщик не выродился в чистый round-robin.
 *
 * Параметры вынесены в mac_config (pf_starvation_alpha / pf_starvation_max,
 * task A5): прежний хардкод α=0.5 и потолок веса 1+6=7.0 сохранён как дефолт,
 * поэтому при pf и дефолтных ключах результаты бит-в-бит совпадают с прежними.
 *
 * @param now_slot  текущий монотонный абсолютный слот модели
 * @param last_slot [in,out] слот последнего гранта; 0 = ещё не выдавался —
 *                  ленивая инициализация нейтральным весом.
 * @param alpha     pf_starvation_alpha (0.5 по умолчанию; 0 = вес выключен)
 * @param w_max     pf_starvation_max — потолок веса (7.0 по умолчанию)
 * ------------------------------------------------------------------------- */
#define NR_PF_STARVATION_ALPHA_DEFAULT 0.5f
#define NR_PF_STARVATION_MAX_DEFAULT   7.0f
static inline float nr_pf_starvation_weight(uint64_t now_slot,
                                            uint64_t *last_slot,
                                            float alpha,
                                            float w_max)
{
  if (*last_slot == 0 || now_slot < *last_slot) {
    /* первый грант UE либо переполнение счётчика кадров: сбрасываем окно */
    *last_slot = now_slot;
    return 1.0f;
  }
  const uint64_t gap = now_slot - *last_slot;
  const float w = 1.0f + alpha * (float)gap;
  return w > w_max ? w_max : w;
}

/* --- Внутрисотовый планировщик UE (mac_config.ue_sched_policy, task A5) -----
 * Один ключ на DL и UL (pf_dl / pf_ul): какой UE получает грант внутри
 * освещённой соты. Выбор СОТЫ на data-срез — отдельный ключ cell_hop_policy.
 *   0 = "pf"    (default) — прежняя формула tbs / max(thr,1) · w_starve;
 *   1 = "rr"    — круговой курсор среди допустимых UE (per mac, по направлению);
 *   2 = "maxci" — coef = tbs (максимальная мгновенная скорость, без истории);
 *   3 = "drr"   — дефицитные счётчики, квант ∝ backlog (см. NR_DRR_*).
 * См.  */
#define NR_UE_SCHED_PF    0
#define NR_UE_SCHED_RR    1
#define NR_UE_SCHED_MAXCI 2
#define NR_UE_SCHED_DRR   3
/* DRR: квант Q = max(1, backlog/100) байт за слот, D += Q; после гранта
 * D = max(0, D − TBS); потолок D — чтобы int не переполнился на длинном
 * прогоне при «вечно» непланируемом UE. */
#define NR_DRR_QUANTUM_DIV 100
#define NR_DRR_DEFICIT_MAX 262144


typedef struct NR_mac_dir_stats {
  uint64_t lc_bytes[64];
  uint64_t rounds[8];
  uint64_t errors;
  uint64_t total_bytes;
  uint32_t current_bytes;
  uint64_t total_sdu_bytes;
  uint32_t total_rbs;
  uint32_t total_rbs_retx;
  uint32_t num_mac_sdu;
  uint32_t current_rbs;
} NR_mac_dir_stats_t;

typedef struct NR_mac_stats {
  NR_mac_dir_stats_t dl;
  NR_mac_dir_stats_t ul;
  uint32_t ulsch_DTX;
  uint64_t ulsch_total_bytes_scheduled;
  uint32_t pucch0_DTX;
  int cumul_rsrp;
  uint8_t num_rsrp_meas;
  char srs_stats[50]; // Statistics may differ depending on SRS usage
  int pusch_snrx10;
  int deltaMCS;
  int NPRB;
} NR_mac_stats_t;

typedef struct NR_bler_options {
  double upper;
  double lower;
  uint8_t min_mcs;
  uint8_t max_mcs;
  uint8_t harq_round_max;
  bool adaptive_mcs;  /* true = адаптивная MCS по BLER включена, false = фикс MCS */
} NR_bler_options_t;

typedef struct nr_mac_rrc_ul_if_s {
  // f1_reset_du_initiated_func_t f1_reset;
  // f1_reset_acknowledge_cu_initiated_func_t f1_reset_acknowledge;
  // f1_setup_request_func_t f1_setup_request;
  // gnb_du_configuration_update_t gnb_du_configuration_update;
  // ue_context_setup_response_func_t ue_context_setup_response;
  // ue_context_modification_response_func_t ue_context_modification_response;
  // ue_context_modification_required_func_t ue_context_modification_required;
  // ue_context_release_request_func_t ue_context_release_request;
  // ue_context_release_complete_func_t ue_context_release_complete;
  // initial_ul_rrc_message_transfer_func_t initial_ul_rrc_message_transfer;
} nr_mac_rrc_ul_if_t;

typedef struct measgap_config {
  bool enable;
  int mgrp_ms;
  long mgrp;
  long gapOffset;
  long mgta;
  int n_slots_mgta;
  int n_slots_advance;
  float mgl_ms;
  long mgl;
  int mgl_slots;
} measgap_config_t;

typedef enum interrupt_followup_action { FOLLOW_INSYNC, FOLLOW_OUTOFSYNC } interrupt_followup_action_t;

/*! \brief UE list used by gNB to order UEs/CC for scheduling*/
typedef struct {
  rnti_t rnti;
  uid_t uid; // unique ID of this UE
  /// scheduling control info
  nr_csi_report_t csi_report_template[MAX_CSI_REPORTCONFIG];
  NR_UE_sched_ctrl_t UE_sched_ctrl;
  NR_UE_DL_BWP_t current_DL_BWP;
  NR_UE_UL_BWP_t current_UL_BWP;
  NR_UE_ServingCell_Info_t sc_info;
  NR_mac_stats_t mac_stats;
  /// currently active CellGroupConfig
  NR_CellGroupConfig_t *CellGroup;
  /// in case of reestablishment, old spCellConfig to apply after
  /// reconfiguration
  NR_SpCellConfig_t *reconfigSpCellConfig;
  interrupt_followup_action_t interrupt_action;
  NR_UE_NR_Capability_t *capability;
  measgap_config_t measgap_config;
  // UE selected beam index
  uint8_t UE_beam_index;
  /// Сотовый обход: сота, в которой находится UE (индекс в beam_cells[], -1 = не задана).
  int16_t UE_cell_index;
  /// RSRP (dBm) луча, выбранного MAC в последний раз. Нужен для гистерезиса:
  /// переключаемся только если новый RSRP выше текущего на beam_hyst_db.
  int last_beam_rsrp;
  /// Component carrier (cell) this UE is served on: 0..num_cc-1.
  /// Derived from the serving beam at RA: CC_id = beam % num_cc.
  uint8_t UE_CC_id;
  float ul_thr_ue;
  float dl_thr_ue;
  long pdsch_HARQ_ACK_Codebook;
  bool is_redcap;
  NR_RA_t *ra;
  uint8_t msg4_payload[1024];
  uint32_t msg4_size;
  nr_rlc_t *rlc_inst;
} NR_UE_info_t;

typedef unsigned int uid_t;
#define UID_LINEAR_ALLOCATOR_SIZE 1024
#define UID_LINEAR_ALLOCATOR_BITMAP_SIZE (((UID_LINEAR_ALLOCATOR_SIZE/8)/sizeof(unsigned int)) + 1)
typedef struct uid_linear_allocator_s {
  unsigned int bitmap[UID_LINEAR_ALLOCATOR_BITMAP_SIZE];
} uid_allocator_t;

static inline void uid_linear_allocator_init(uid_allocator_t *uia) {
  memset(uia, 0, sizeof(uid_allocator_t));
}

static inline uid_t uid_linear_allocator_new(uid_allocator_t *uia) {
  unsigned int bit_index = 1;
  uid_t        uid = 0;

  for (unsigned int i = 0; i < UID_LINEAR_ALLOCATOR_BITMAP_SIZE; i++) {
    if (uia->bitmap[i] != UINT_MAX) {
      bit_index = 1;
      uid       = 0;

      while ((uia->bitmap[i] & bit_index) == bit_index) {
        bit_index = bit_index << 1;
        uid       += 1;
      }

      uia->bitmap[i] |= bit_index;
      return uid + (i*sizeof(unsigned int)*8);
    }
  }

  return UINT_MAX;
}


static inline void uid_linear_allocator_free(uid_allocator_t *uia, uid_t uid) {
  const unsigned int i = uid/sizeof(unsigned int)/8;
  const unsigned int bit = uid % (sizeof(unsigned int) * 8);
  const unsigned int value = ~(1 << bit);

  if (i < UID_LINEAR_ALLOCATOR_BITMAP_SIZE) {
    uia->bitmap[i] &= value;
  }
}

typedef struct {
  /// scheduling control info
  // last element always NULL
  pthread_mutex_t mutex;
  NR_UE_info_t *connected_ue_list[MAX_MOBILES_PER_GNB + 1];
  NR_UE_info_t *access_ue_list[NR_NB_RA_PROC_MAX + 1];
  // bitmap of CSI-RS already scheduled in current slot
  int sched_csirs;
  uid_allocator_t uid_allocator;
} NR_UEs_t;

#define MAX_BEAM_SCHED_SLOTS 80

typedef struct {
  /// list of allocated beams per period
  int **beam_allocation;
  int beam_duration; // in slots
  int beams_per_period;
  int beam_allocation_size;
  /// 1 = каждая карта vrb_map[i] жёстко закреплена за физическим лучом i
  /// (multi-CC: луч i живёт на CC i). 0 = прежняя аналоговая схема с
  /// перепривязкой логических карт раз в beam_duration слотов.
  int one_map_per_beam;
  /// Beam hopping / time-multiplexing (0 = off, все лучи активны каждый слот).
  int hop_enabled;
  int hop_period_slots;   // длина периода hopping, слотов
  int hop_max_active;     // максимум одновременно активных лучей
  int hop_cache_period;   // абсолютный индекс периода, для которого построен паттерн
  int hop_active_slot[MAX_BEAM_SCHED_SLOTS]; // какой луч активен в слоте периода (-1 = none)
  /* --- Сотовый обход (cell sweep): расписание из файла ----------------------
   * beam_hopping_mode == 3: лучи одновременно обслуживают соты по явному
   * расписанию фаз. Фаза p длится cell_hop_phase_slots[p] слотов, и в ней
   * луч b обслуживает соту cell_hop_cells[p][b] (или -1 = никого). Период —
   * сумма длительностей фаз; расписание циклическое. */
  int  cell_hop_enabled;
  int  cell_hop_n_phases;
  int  cell_hop_period_slots;
  int  cell_hop_phase_slots[MAX_CELL_HOP_PHASES];
  int  cell_hop_phase_type[MAX_CELL_HOP_PHASES];   /* 0 = SSB/broadcast, 1 = данные */
  int  cell_hop_cells[MAX_CELL_HOP_PHASES][MAX_NUM_BEAM_PERIODS];
  /* Полнодуплексный FDD: отдельный UL-таймлайн (PRACH), тип 2 = prach. */
  int  cell_hop_ul_n_phases;
  int  cell_hop_ul_period_slots;
  int  cell_hop_ul_phase_slots[MAX_CELL_HOP_PHASES];
  int  cell_hop_ul_phase_type[MAX_CELL_HOP_PHASES];
  int  cell_hop_ul_cells[MAX_CELL_HOP_PHASES][MAX_NUM_BEAM_PERIODS];
  uint64_t cell_hop_abs_slot;
  bool cell_hop_clock_valid;
  /* --- Runtime DL beam-time policy (mac_config.cell_hop_policy) ------------
   * Для DL data-фаз (тип 1) при policy != schedule сота каждого луча выбирается
   * на ГРАНИЦЕ ФАЗЫ планировщиком (rr/pf/maxci/drr) и кэшируется здесь.
   * DL pointing и DL MAC gate читают общий кэш. UL data-гейт и UL pointing
   * берут ТОЛЬКО UL schedule (эта DL-политика их не подменяет), но UL-грант
   * по-прежнему требует DL-освещённости соты UE в слоте DCI — поэтому выбор
   * DL-соты влияет на UL косвенно, через долю допустимых пар DCI->PUSCH. */
  /* Кольцевая история фактически обслуживаемой DL-соты по слотам периода
   * (UL-луч в слоте s повторяет DL-выбор из слота s − K). -1 = соты нет. */
  int  cell_hop_dl_hist[MAX_NUM_BEAM_PERIODS][NR_HOP_HIST_MAX];
  int  cell_hop_policy;                              /* 0=schedule,1=rr,2=pf,3=maxci,4=weighted deficit,5=pfue */
  int  cell_hop_rt_phase;                            /* фаза, для которой посчитан кэш (-1) */
  int  cell_hop_rt_cell[MAX_NUM_BEAM_PERIODS];       /* выбранная сота луча b */
  int  cell_hop_rt_metric_x100[MAX_NUM_BEAM_PERIODS];/* метрика выбора (диагностика) */
  uint64_t cell_hop_rt_updates;                      /* сколько раз пересчитывали */
} NR_beam_info_t;

/* Возвращает true, если в данном слоте луч beam обслуживает соту cell по
 * расписанию cell sweep. При выключенном расписании — true (без ограничений). */
bool nr_cell_hop_active(nr_mac_gnb_t *mac, int beam, int cell, int frame, int slot, int slots_per_frame);

/* Runtime beam-time policy (task-10): посчитать выбор соты для лучей на
 * data-фазе, в которую попадает (frame, slot). Вызывается РОВНО ОДИН раз за
 * слот — из модели (src/sim/model.c, nr_model_tick_sched), ДО обновления
 * SDM/наведения лучей: иначе луч наведётся по кэшу прошлой фазы, а MAC
 * откроет гейт для новой соты. При cell_hop_policy == 0 — no-op (поведение
 * прежнее, бит-в-бит). */
void nr_cell_hop_update_selection(nr_mac_gnb_t *mac, frame_t frame, slot_t slot,
                                  uint64_t absolute_slot);

/* Возвращает true, если луч beam активен в данном слоте. При beam hopping
 * выключенном — все лучи активны (совместимость с прежним поведением). */
bool nr_beam_hop_active(nr_mac_gnb_t *mac, int beam, int frame, int slot, int slots_per_frame);
/* Диапазон PRB (WRT BWP start) для луча при частотном переиспользовании. */
void nr_beam_freq_range(const nr_mac_gnb_t *mac, int beam, int bwp_size, int *start, int *stop);

#define UE_iterator(BaSe, VaR) NR_UE_info_t ** VaR##pptr=BaSe, *VaR; while ((VaR=*(VaR##pptr++)))

typedef void (*nr_pp_impl_dl)(struct nr_mac_gnb_s*, frame_t frame, slot_t slot);
typedef bool (*nr_pp_impl_ul)(struct nr_mac_gnb_s*, frame_t frame, slot_t slot);

typedef struct f1_config_t {
  // f1ap_setup_req_t *setup_req;
  // f1ap_setup_resp_t *setup_resp;
  uint32_t gnb_id; // associated gNB's ID, not used in DU itself
} f1_config_t;

typedef struct {
  char *nvipc_shm_prefix;
  int8_t nvipc_poll_core;
} nvipc_params_t;

typedef struct {
  uint64_t total_prb_aggregate;
  uint64_t used_prb_aggregate;
} mac_stats_t;

/*! \brief top level eNB MAC structure */
typedef struct gNB_MAC_INST_s {
  /// Ethernet parameters for northbound midhaul interface
  // eth_params_t                    eth_params_n;
  /// address for F1U to bind, ports in eth_params_n
  char *f1u_addr;
  /// Ethernet parameters for fronthaul interface
  // eth_params_t                    eth_params_s;
  /// Nvipc parameters for FAPI interface with Aerial
  nvipc_params_t nvipc_params_s;
  /// Module
  module_id_t                     Mod_id;
  /// timing advance group
  NR_TAG_t                        *tag;
  /// Pointer to IF module instance for PHY
  NR_IF_Module_t                  *if_inst;
  pthread_t                       stats_thread;
  /// Pusch target SNR
  int                             pusch_target_snrx10;
  /// RSSI threshold for power control. Limits power control commands when RSSI reaches threshold.
  int                             pusch_rssi_threshold;
  /// Pucch target SNR
  int                             pucch_target_snrx10;
  /// RSSI threshold for PUCCH power control. Limits power control commands when RSSI reaches threshold.
  int                             pucch_rssi_threshold;
  /// SNR threshold needed to put or not a PRB in the black list
  int                             ul_prbblack_SNR_threshold;
  /// PUCCH Failure threshold (compared to consecutive PUCCH DTX)
  int                             pucch_failure_thres;
  /// PUSCH Failure threshold (compared to consecutive PUSCH DTX)
  int                             pusch_failure_thres;
  /// Subcarrier Offset
  int                             ssb_SubcarrierOffset;
  int                             ssb_OffsetPointA;
#define NFAPI_CC_MAX MAX_NUM_CCs
  /// Common cell resources
  NR_COMMON_channels_t common_channels[NFAPI_CC_MAX];
  // / current PDU index (BCH,DLSCH)
  uint16_t pdu_index[NFAPI_CC_MAX];
  /// UL PRBs blacklist
  uint32_t ulprbbl[MAX_BWP_SIZE];
  /// NFAPI Config Request Structure
  nfapi_nr_config_request_scf_t     config[NFAPI_CC_MAX];
  /// a PDCCH PDU groups DCIs per BWP and CORESET. The following structure
  /// keeps pointers to PDCCH PDUs within DL_req so that we can easily track
  // / PDCCH PDUs per CC/BWP/CORESET
  nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu_idx[NFAPI_CC_MAX][MAX_NUM_CORESET];
  /// NFAPI UL TTI Request Structure for future TTIs, dynamically allocated
  /// because length depends on number of slots
  nfapi_nr_ul_tti_request_t        *UL_tti_req_ahead[NFAPI_CC_MAX];
  int UL_tti_req_ahead_size;
  int vrb_map_UL_size;

  NR_UEs_t UE_info;

  // MAC function execution peformance profiler
  /// processing time of gNB scheduler
  time_stats_t gNB_scheduler;
  /// processing time of gNB scheduler for Random access
  time_stats_t schedule_ra;
  /// processing time of gNB DLSCH scheduler
  time_stats_t schedule_ulsch;  // include preprocessor
  /// processing time of gNB DLSCH scheduler
  time_stats_t schedule_dlsch;  // include rlc_data_req + MAC header + preprocessor
  /// processing time of rlc_data_req
  time_stats_t rlc_data_req;
  /// processing time of nr_srs_ri_computation
  time_stats_t nr_srs_ri_computation_timer;
  /// processing time of nr_srs_tpmi_estimation
  time_stats_t nr_srs_tpmi_computation_timer;
  /// processing time of gNB ULSCH reception
  time_stats_t rx_ulsch_sdu;  // include rlc_data_ind

  NR_beam_info_t beam_info;
  /// DL RB utilization per beam (0..1), updated by the DL scheduler each slot
  float beam_dl_load[MAX_NUM_BEAM_PERIODS];

  /// maximum number of slots before a UE will be scheduled ULSCH automatically
  uint32_t ulsch_max_frame_inactivity;
  /// instance of the frame structure configuration
  frame_structure_t frame_structure;

  /// DL preprocessor for differentiated scheduling
  nr_pp_impl_dl pre_processor_dl;
  /// UL preprocessor for differentiated scheduling
  nr_pp_impl_ul pre_processor_ul;

  gnb_mac_config_t radio_config;
  // nr_rlc_configuration_t rlc_config;

  NR_UE_sched_ctrl_t *sched_ctrlCommon;
  NR_sched_pdcch_t *sched_pdcch_otherSI;
  uint16_t cset0_bwp_start;
  uint16_t cset0_bwp_size;
  NR_Type0_PDCCH_CSS_config_t type0_PDCCH_CSS_config[64];

  bool first_MIB;
  NR_bler_options_t dl_bler;
  NR_bler_options_t ul_bler;
  uint16_t min_grant_prb;
  bool identity_pm;
  int precoding_matrix_size[NR_MAX_NB_LAYERS];
  int fapi_beam_index[MAX_NUM_OF_SSB];
  nr_mac_rrc_ul_if_t mac_rrc;
  f1_config_t f1_config;
  int16_t frame;

  pthread_mutex_t sched_lock;

  mac_stats_t mac_stats;
  uint64_t num_scheduled_prach_rx;
} gNB_MAC_INST;

// Generate a default RRCSetup message for test mode
static inline uint32_t nr_generate_default_rrc_setup(uint8_t *buf, uint32_t max_size, rnti_t rnti)
{
    // Minimal RRCSetup for test mode - no actual config needed
    if (max_size < 4) return 0;
    memset(buf, 0, max_size);
    return 64; // Return minimal valid size
}

#endif /*__LAYER2_NR_MAC_GNB_H__ */
/** @}*/
