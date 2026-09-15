#pragma once
// Shared snapshot types for the GUI "Statistics" tab.
// Produced by sim_stats_collect.cc (simulation thread), consumed by
// statistics.cc (GUI thread). No C / simulator dependencies here.

#include <cstdint>

namespace simstats {

// Max UEs and ring samples the collector/GUI allocate.
constexpr int kMaxUe = 256;
constexpr int kMaxSamples = 260;
constexpr int kMaxNtnHistory = 300; // one sample per second, approximately five minutes

// NTN tab: max UEs tracked per-slot and DL HARQ processes shown in the heatmap.
constexpr int kMaxNtnUe = 16;
constexpr int kMaxHarqProc = 16;
constexpr int kMaxHistoryUe = kMaxNtnUe;

// Accumulated per-UE performance, extracted from the MAC scheduler counters.
struct UePerf {
    std::uint32_t rnti = 0;
    double dl_bits = 0.0;   // cumulative scheduled DL TBS bits (incl. re-tx)
    double ul_bits = 0.0;   // cumulative scheduled UL TBS bits
    std::uint64_t dl_tx   = 0;  // total DL transmissions (HARQ rounds 0..N)
    std::uint64_t dl_retx = 0;  // DL retransmissions (HARQ rounds >= 1)
    std::uint64_t ul_tx   = 0;  // total UL transmissions
    std::uint64_t ul_retx = 0;  // UL retransmissions
};

// Per-UE deep dump of the MAC scheduler counters plus the aggregated RLC entity
// counters and gNB-side measurements. Gathered each tick by sim_stats_collect.cc
// and consumed by the "Export to CSV" button on the Statistics tab.
struct MacRlcDetail {
    std::uint32_t rnti = 0;

    // ---- MAC DL (PDSCH) ----
    std::uint64_t dl_total_bits   = 0;   // scheduled TBS bits (incl. re-tx)
    std::uint64_t dl_sdu_bytes    = 0;   // MAC SDU bytes handed over from RLC
    std::uint64_t dl_rounds[8]    = {0}; // HARQ transmissions by round
    std::uint64_t dl_errors       = 0;   // DL HARQ abort / error count
    std::uint64_t dl_total_rbs    = 0;   // cumulative scheduled PRBs
    std::uint64_t dl_retx_rbs     = 0;   // cumulative PRBs on re-transmissions
    std::uint32_t dl_mac_sdu      = 0;   // number of MAC SDUs (DL)
    std::uint32_t dl_mcs          = 0;   // last scheduled DL MCS
    std::uint32_t dl_rb_alloc     = 0;   // last scheduled DL RB size

    // ---- MAC UL (PUSCH) ----
    std::uint64_t ul_total_bits   = 0;   // scheduled UL TBS bits
    std::uint64_t ul_sdu_bytes    = 0;   // MAC SDU bytes received from UE
    std::uint64_t ul_rounds[8]    = {0};
    std::uint64_t ul_errors       = 0;
    std::uint64_t ul_total_rbs    = 0;
    std::uint64_t ul_retx_rbs     = 0;
    std::uint32_t ul_mac_sdu      = 0;
    std::uint32_t ul_mcs          = 0;   // last scheduled UL MCS
    std::uint32_t ulsch_dtx       = 0;   // UL DTX (missed grant)
    std::uint32_t pucch0_dtx      = 0;   // UL PUCCH0 DTX (missed ACK/NACK)

    // ---- MAC / PHY measurements (gNB side) ----
    int  cumul_rsrp   = 0;               // raw SSB/CSI RSRP accumulator
    int  num_rsrp_meas = 0;              // number of RSRP reports
    int  pusch_snrx10 = 0;               // UL PUSCH SINR x10 (dB)
    int  delta_mcs    = 0;
    int  nprb         = 0;
    float dl_thr_ue   = 0.0f;            // EWMA DL throughput (bytes / slot)
    float ul_thr_ue   = 0.0f;            // EWMA UL throughput (bytes / slot)
    float dl_bler     = 0.0f;            // LIVE DL BLER (scheduler dl_bler_stats.bler EWMA)
    float ul_bler     = 0.0f;            // LIVE UL BLER (scheduler ul_bler_stats.bler EWMA)
    double dl_bps_live = 0.0;            // LIVE DL throughput (bits/s), own EWMA over slots
    double ul_bps_live = 0.0;            // LIVE UL throughput (bits/s), same EWMA
    char srs_stats[50] = {0};            // SRS usage / reporting string

    // ---- RLC (aggregated over all active SRB + DRB entities) ----
    std::uint32_t rlc_entities = 0;      // number of active RLC entities summed
    // TX
    std::uint64_t rlc_txpdu_pkts  = 0, rlc_txpdu_bytes  = 0;
    std::uint64_t rlc_txpdu_wt_ms = 0, rlc_window_stall_ms = 0;
    std::uint64_t rlc_t_poll_retx_expiries = 0, rlc_rlf_events = 0;
    std::uint64_t rlc_txpdu_dd_pkts = 0, rlc_txpdu_dd_bytes = 0;
    std::uint64_t rlc_txpdu_retx_pkts = 0, rlc_txpdu_retx_bytes = 0;
    std::uint64_t rlc_txpdu_segmented = 0;
    std::uint64_t rlc_txpdu_status_pkts = 0, rlc_txpdu_status_bytes = 0;
    std::uint64_t rlc_txbuf_occ_bytes = 0, rlc_txbuf_occ_pkts = 0;
    // RX
    std::uint64_t rlc_rxpdu_pkts  = 0, rlc_rxpdu_bytes  = 0;
    std::uint64_t rlc_rxpdu_dup_pkts  = 0, rlc_rxpdu_dup_bytes  = 0;
    std::uint64_t rlc_rxpdu_dd_pkts   = 0, rlc_rxpdu_dd_bytes   = 0;
    std::uint64_t rlc_rxpdu_ow_pkts   = 0, rlc_rxpdu_ow_bytes   = 0;
    std::uint64_t rlc_rxpdu_status_pkts = 0, rlc_rxpdu_status_bytes = 0;
    std::uint64_t rlc_rxbuf_occ_bytes = 0, rlc_rxbuf_occ_pkts = 0;
    // SDU
    std::uint64_t rlc_txsdu_pkts = 0, rlc_txsdu_bytes = 0;
    double rlc_txsdu_avg_time_to_tx_us = 0.0;
    std::uint64_t rlc_txsdu_wt_us = 0;
    std::uint64_t rlc_rxsdu_pkts = 0, rlc_rxsdu_bytes = 0;
    std::uint64_t rlc_rxsdu_dd_pkts = 0, rlc_rxsdu_dd_bytes = 0;
};

struct UeHistorySample {
    std::uint32_t rnti = 0;
    float rtt_ms = 0.0f, bler_dl = 0.0f, bler_ul = 0.0f;
    float az_deg = 0.0f, el_deg = 0.0f, sat_alt_km = 0.0f;
    float dl_mbps = 0.0f, ul_mbps = 0.0f;
    float sr_grant_delay_ms = 0.0f, sched_gap_ms = 0.0f;
    float delivery_delay_us = 0.0f, hol_delay_us = 0.0f;
    float window_idle_fraction = 0.0f;
    float rlc_tx_rate_pkts_s = 0.0f, rlc_retx_rate_pkts_s = 0.0f;
    float rlc_discard_rate_pkts_s = 0.0f, rlc_ow_rate_pkts_s = 0.0f;
    std::uint64_t rlc_retx_pkts = 0, rlc_discard_pkts = 0, rlc_ow_pkts = 0;
    std::uint64_t rlc_txpdu_pkts = 0, rlc_txpdu_bytes = 0;
    std::uint64_t rlc_txpdu_dd_pkts = 0, rlc_txpdu_dd_bytes = 0;
    std::uint64_t rlc_txpdu_retx_bytes = 0, rlc_txpdu_segmented = 0;
    std::uint64_t rlc_txpdu_status_pkts = 0, rlc_txpdu_status_bytes = 0;
    std::uint64_t rlc_txbuf_occ_bytes = 0, rlc_rxbuf_occ_bytes = 0;
    std::uint64_t rlc_rxpdu_pkts = 0, rlc_rxpdu_bytes = 0;
    std::uint64_t rlc_rxpdu_dup_pkts = 0, rlc_rxpdu_dup_bytes = 0;
    std::uint64_t rlc_rxpdu_dd_pkts = 0, rlc_rxpdu_dd_bytes = 0;
    std::uint64_t rlc_rxpdu_ow_bytes = 0, rlc_rxpdu_status_pkts = 0, rlc_rxpdu_status_bytes = 0;
    std::uint64_t rlc_txsdu_pkts = 0, rlc_txsdu_bytes = 0;
    std::uint64_t rlc_rxsdu_pkts = 0, rlc_rxsdu_bytes = 0;
    std::uint64_t rlc_rxsdu_dd_pkts = 0, rlc_rxsdu_dd_bytes = 0;
};

struct CellHistorySample {
    double time_s = 0.0;
    float dl_mbps = 0.0f, ul_mbps = 0.0f;
    float bler_dl = 0.0f, bler_ul = 0.0f;
    float prb_dl_fraction = 0.0f, prb_ul_fraction = 0.0f;
    float se_dl_bps_hz = 0.0f, se_ul_bps_hz = 0.0f, jain_dl = 1.0f;
    float rtt_ms = 0.0f, min_rtt_ms = 0.0f, max_rtt_ms = 0.0f;
    float az_deg = 0.0f, el_deg = 0.0f, sat_alt_km = 0.0f;
    float delivery_delay_us = 0.0f, hol_delay_us = 0.0f;
    float window_idle_fraction = 0.0f;
    float rlc_retx_rate_pkts_s = 0.0f, rlc_discard_rate_pkts_s = 0.0f;
    float rlc_ow_rate_pkts_s = 0.0f, rlc_tx_rate_pkts_s = 0.0f;
    std::uint64_t rlc_retx_pkts = 0, rlc_discard_pkts = 0, rlc_ow_pkts = 0;
};

struct Snapshot {
    std::uint64_t ticks = 0;      // number of collected time slots
    double slot_seconds = 0.0;    // seconds per slot
    double bw_hz = 0.0;           // DL carrier bandwidth in Hz
    int dl_prb_total = 0;         // carrier PRB count (DL)
    int ul_prb_total = 0;         // carrier PRB count (UL)

    // --- UEs ---
    UePerf ue[kMaxUe];
    int n_ue = 0;

    // --- per-UE deep MAC + RLC dump (used by the CSV export button) ---
    MacRlcDetail detail[kMaxUe];
    int n_detail = 0;

    // --- cell aggregates ---
    double dl_bits = 0.0;         // scheduled TBS bits DL (cell, cumulative)
    double ul_bits = 0.0;
    std::uint64_t dl_prb_used = 0;   // cumulative used PRBs DL
    std::uint64_t ul_prb_used = 0;   // cumulative used PRBs UL
        std::uint64_t cell_dl_tx = 0, cell_dl_retx = 0;
    std::uint64_t cell_ul_tx = 0, cell_ul_retx = 0;
    std::uint64_t cell_rlf_events = 0;  // RLF (max RLC retx) events, gNB-level persistent

    double peak_dl_mbps = 0.0;
    double peak_ul_mbps = 0.0;

    // --- realtime rings (over the last kMaxSamples slots) ---
    int n = 0;
    int head = 0;                     // ring write cursor; oldest sample = head
    float dl_mbps[kMaxSamples];
    float ul_mbps[kMaxSamples];
    float prb_dl[kMaxSamples];
    float prb_ul[kMaxSamples];

    // =========================================================================
    // NTN metrics tab (collected from sched_ctrl / ntn channel / RLC entities)
    // =========================================================================

    // --- per-UE instantaneous context (slot granularity) ---
    struct NtnUe {
        std::uint32_t rnti = 0;
        bool          active = false;

        // PHY
        float    sinr_db = 0.0f;        // UL PUSCH SINR (from sched_ctrl pusch_snrx10)
        float    doppler_hz = 0.0f;     // DL doppler (measured or range-rate estimate)
        float    doppler_dl_hz = 0.0f;  // DL (gNB->UE) doppler [Hz]
        float    doppler_ul_hz = 0.0f;  // UL (UE->gNB) doppler [Hz]
        float    rsrp_dbm = 0.0f;       // SSB/CSI RSRP [dBm] на RE: RSSI - 10log10(12*N_RB)
        float    rssi_db = 0.0f;        // wideband принятая мощность [dBm] (SINR + N0 + NF + I)
        float    ssb_sinr_db = 0.0f;    // DL SSB SINR if reported
        float    bler_dl = 0.0f;        // live BLER (MCS-adaptation EWMA, scheduler)
        float    bler_ul = 0.0f;
        // BLER as shown in the periodic console table (same semantics):
        float    ch_bler_dl = 0.0f;     // channel-model BLER used by the drop sim (DL)
        float    ch_bler_ul = 0.0f;     // channel-model BLER used by the drop sim (UL)
        float    meas_bler_dl = 0.0f;   // cumulative measured BLER = retx / tx (DL)
        float    meas_bler_ul = 0.0f;   // cumulative measured BLER = retx / tx (UL)
        std::uint16_t cqi = 0;          // reported wideband CQI, or estimated from SINR

        // Timing advance
        std::int16_t ta_value = 0;      // raw TA command (TA units, 0 until gNB sends one)
        float    ta_delay_us = 0.0f;    // propagation delay (TA-equivalent) [µs]
        float    ta_drift_us_s = 0.0f;  // d(delay)/dt converted to µs/s

        // HARQ
        std::uint8_t  harq_round[kMaxHarqProc];  // 0=free, 1..8 = round index + 1
        std::uint8_t  harq_waiting = 0;          // processes awaiting feedback
        std::uint8_t  harq_max_round = 0;        // highest active round this slot
        float         harq_rtt_ms = 0.0f;        // 2 * one-way delay (channel model)

        // Scheduler / adaptation
        std::uint32_t k_offset = 0;          // effective cellSpecificKoffset [slots]
        float         sr_grant_delay_ms = 0.0f; // last measured SR -> grant delay
        float         sched_gap_ms = 0.0f;      // gap between consecutive UL grants
        float         backlog_kb = 0.0f;        // DL data awaiting (sched_ctrl)
        float         rtt_ms = 0.0f;            // 2 * distance / c
        int           delay_slots = 0;          // one-way channel delay [slots]
        float         az_deg = 0.0f;            // satellite azimuth from the UE [deg, 0=N]
        float         el_deg = -90.0f;          // satellite elevation from the UE [deg]
        std::uint8_t  mcs = 0;                  // last scheduled DL MCS
        std::uint8_t  mcs_ul = 0;               // last scheduled UL MCS
        std::uint16_t rb_alloc = 0;             // last scheduled DL RBs

        // RLC (aggregated over DRBs, cumulative counters)
        std::uint64_t rlc_retx_pkts = 0;    // AM retransmissions
        std::uint64_t rlc_discard_pkts = 0; // dropped / discarded (discard timer)
        std::uint64_t rlc_ow_pkts = 0;      // rx out-of-window (stalling indicator)
        std::uint64_t rlc_window_stall_ms = 0;
        float rlc_delivery_delay_us = 0.0f; // average SDU-to-MAC delay
        float rlc_hol_delay_us = 0.0f;      // current head-of-line delay
        std::uint32_t rlc_txbuf_bytes = 0;  // current tx buffer occupancy
        float rlc_tx_rate = 0.0f;           // RLC PDU tx rate [pkts/s] (delta-based)
        float rlc_stall_rate = 0.0f;        // out-of-window + discard rate [pkts/s]
        float rlc_retx_rate = 0.0f;
        float rlc_discard_rate = 0.0f;
        float rlc_ow_rate = 0.0f;
        float rlc_window_idle_fraction = 0.0f;

        // Instantaneous throughput
        float dl_thr_mbps = 0.0f;
        float ul_thr_mbps = 0.0f;
    };
    NtnUe ntn_ue[kMaxNtnUe];
    int   ntn_n_ue = 0;

    // --- cell-level NTN aggregates ---
    struct NtnCell {
        float prb_data_frac = 0.0f;      // PRBs carrying data / total
        float prb_free_frac = 0.0f;      // unallocated PRBs / total
        float se_dl = 0.0f;              // instantaneous spectral efficiency [bps/Hz]
        float se_ul = 0.0f;
        float jain = 1.0f;               // Jain fairness over per-UE DL rate (this slot)
        float diff_delay_ms = 0.0f;      // max RTT - min RTT across UEs in the beam
        float min_rtt_ms = 0.0f;
        float max_rtt_ms = 0.0f;
        float doppler_max_hz = 0.0f;
        std::uint32_t k_offset = 0;
        float rlc_retx_rate = 0.0f;      // RLC retx pkts / s (cell)
        float rlc_discard_rate = 0.0f;   // RLC discard pkts / s (cell)

        // --- satellite ephemeris (first gNB, ECEF at the current tick) ---
        double sat_x_km = 0.0, sat_y_km = 0.0, sat_z_km = 0.0;        // ECEF position [km]
        double sat_vx_kms = 0.0, sat_vy_kms = 0.0, sat_vz_kms = 0.0;  // ECEF velocity [km/s]
        double sat_radius_km = 0.0;     // orbital radius |r| [km]
        double sat_speed_ms = 0.0;      // |v| [m/s]
        double sat_lat_deg = 0.0, sat_lon_deg = 0.0, sat_alt_km = 0.0; // sub-satellite LLA
        double orb_a_km = 0.0;          // semi-major axis [km]
        double orb_ecc = 0.0;           // eccentricity
        double orb_inc_deg = 0.0;       // inclination [deg]
        double orb_raan_deg = 0.0;      // RAAN [deg]
        double orb_argp_deg = 0.0;      // argument of perigee [deg]
        double orb_epoch_s = 0.0;       // epoch [s]
        double orb_mean_motion = 0.0;   // mean motion [rad/s]
        double sim_time_s = 0.0;        // current simulation time
        int    dynamic_delay = 0;       // MAC delay mode: 0 static, 1 dynamic
    };
    NtnCell ntn;

    // --- realtime rings for the NTN tab ---
    float ntn_sr_avg_ms[kMaxSamples];
    float ntn_sr_max_ms[kMaxSamples];
    float ntn_sinr[kMaxSamples];
    float ntn_mcs[kMaxSamples];
    float ntn_ta_val[kMaxSamples];
    float ntn_ta_drift[kMaxSamples];
    float ntn_backlog_kb[kMaxSamples];
    float ntn_prb_data[kMaxSamples];
    float ntn_prb_free[kMaxSamples];
    float ntn_jain[kMaxSamples];
    float ntn_se[kMaxSamples];
    float ntn_stall[kMaxSamples];       // RLC out-of-window + discard rate [pkts/s]
    float ntn_diff_delay[kMaxSamples];
    float ntn_rtt_ms[kMaxSamples];      // mean user-plane RTT from the channel model
    float ntn_rsrp_dbm[kMaxSamples];    // mean DL RSRP [dBm]
    float ntn_rssi_db[kMaxSamples];     // mean UL RSSI [dB]
    float ntn_doppler_dl[kMaxSamples];  // DL doppler [Hz]
    float ntn_doppler_ul[kMaxSamples];  // UL doppler [Hz]
    float ntn_alt_km[kMaxSamples];      // satellite altitude [km]
    float ntn_az_avg[kMaxSamples];      // mean UE azimuth [deg]
    float ntn_el_avg[kMaxSamples];      // mean UE elevation [deg]

    // Az/El history for the polar sky plot (per-UE ring, same slot cursor `head`).
    float ntn_az[kMaxNtnUe][kMaxSamples];   // azimuth [deg]
    float ntn_el[kMaxNtnUe][kMaxSamples];   // elevation [deg]

    // Low-rate NTN history for readable long-window charts.
    int   ntn_history_n = 0;
    int   ntn_history_head = 0;
    float ntn_history_time_s[kMaxNtnHistory];
    float ntn_history_prop_ms[kMaxNtnHistory];
    float ntn_history_doppler_dl[kMaxNtnHistory];
    float ntn_history_doppler_ul[kMaxNtnHistory];

    // One row per simulation second for long-running CSV analysis.
    int history_n = 0;
    int history_head = 0;
    CellHistorySample cell_history[kMaxNtnHistory];
    UeHistorySample ue_history[kMaxNtnHistory][kMaxHistoryUe];
    std::uint8_t ue_history_n[kMaxNtnHistory] = {0};
};

// Public API (implemented in src/sim/sim_stats_collect.cc).
// `model` is the native `struct model_app_s*`. Declared as void* so it stays
// free of simulator type includes.
void collect(void *model);

// Thread-safe copy of the latest snapshot for the GUI thread.
Snapshot getSnapshot();

// Same, but copies into a caller-provided buffer. Lets a per-frame GUI caller
// keep one `Snapshot` around instead of default-constructing a fresh 1.6 MB
// value every frame (the constructor initialises all history samples).
void getSnapshotInto(Snapshot &out);

}  // namespace simstats