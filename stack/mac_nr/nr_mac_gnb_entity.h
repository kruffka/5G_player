#ifndef _NR_MAC_GNB_ENTITY_H_
#define _NR_MAC_GNB_ENTITY_H_

#include "NR_MAC_gNB/nr_mac_gNB.h"
#include "threadPool/notified_fifo.h"

typedef struct nr_mac_gnb_s {
    int id;

    pthread_mutex_t sched_lock;

    NR_COMMON_channels_t common_channels[NFAPI_CC_MAX];
    NR_UE_sched_ctrl_t *sched_ctrlCommon;
    NR_sched_pdcch_t *sched_pdcch_otherSI;
    uint16_t cset0_bwp_start;
    uint16_t cset0_bwp_size;
    NR_Type0_PDCCH_CSS_config_t type0_PDCCH_CSS_config[64];    
    NR_beam_info_t beam_info;
    frame_structure_t frame_structure;
    /// maximum number of slots before a UE will be scheduled ULSCH automatically
    uint32_t ulsch_max_frame_inactivity;
    /// Subcarrier Offset
    int ssb_SubcarrierOffset;
    int ssb_OffsetPointA;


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

    nfapi_nr_config_request_scf_t config[NFAPI_CC_MAX];

    int rx_frame;
    int rx_slot;
    int tx_frame;
    int tx_slot;
    int sib1_tda;
    uint16_t pdu_index[NFAPI_CC_MAX];
    uint64_t ssb_bitmap;

    gnb_mac_config_t *mac_config;
    NR_UEs_t UE_info;
    nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu_idx[NFAPI_CC_MAX][MAX_NUM_CORESET];
    /// NFAPI UL TTI Request Structure for future TTIs, dynamically allocated
    /// because length depends on number of slots
    nfapi_nr_ul_tti_request_t        *UL_tti_req_ahead[NFAPI_CC_MAX];
    int UL_tti_req_ahead_size;
    int vrb_map_UL_size;

    /// UL PRBs blacklist
    uint16_t ulprbbl[MAX_BWP_SIZE];

    uint64_t num_scheduled_prach_rx;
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

    void *stack_p;
    void *phy_p;

    int minRXTXTIME;

    void (*updateGrid)(struct nr_mac_gnb_s *gNB, NR_Sched_Rsp_t *sched_info, int frame, int slot);

    struct {
        uint64_t nof_ssb_scheduled;
        uint64_t nof_pdcch_sib1_scheduled;
        uint64_t nof_pdsch_sib1_scheduled;
        uint64_t nof_pdcch_sib_oth_scheduled;
        uint64_t nof_pdsch_sib_oth_scheduled;
        uint64_t nof_pdcch_oth_scheduled;
        uint64_t nof_pdsch_oth_scheduled;

        uint64_t nof_prach_scheduled;
        uint64_t nof_prach_received;

        uint64_t nof_pucch_received;

        uint64_t nof_pusch_scheduled;
        uint64_t nof_pusch_ack_received;
        uint64_t nof_pusch_nack_received;

        uint64_t nof_harq_failed;
        uint64_t nof_harq_success;

        uint64_t nof_ues_connected;
    } counters;

    NR_IF_Module_t *fapi;
    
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
    mac_stats_t mac_stats;
    /// DL preprocessor for differentiated scheduling
    nr_pp_impl_dl pre_processor_dl;
    /// UL preprocessor for differentiated scheduling
    nr_pp_impl_ul pre_processor_ul;

    gnb_mac_config_t radio_config;

    int default_dl_tda_idx;
} nr_mac_gnb_t;




#endif // _NR_MAC_GNB_ENTITY_H_