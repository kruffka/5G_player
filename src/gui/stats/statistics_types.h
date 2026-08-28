#pragma once
// Shared snapshot types for the GUI "Statistics" tab.
// Produced by sim_stats_collect.cc (simulation thread), consumed by
// statistics.cc (GUI thread). No C / simulator dependencies here.

#include <cstdint>

namespace simstats {

// Max UEs and ring samples the collector/GUI allocate.
constexpr int kMaxUe = 256;
constexpr int kMaxSamples = 260;

// NTN tab: max UEs tracked per-slot and DL HARQ processes shown in the heatmap.
constexpr int kMaxNtnUe = 16;
constexpr int kMaxHarqProc = 16;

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

struct Snapshot {
    std::uint64_t ticks = 0;      // number of collected time slots
    double slot_seconds = 0.0;    // seconds per slot
    double bw_hz = 0.0;           // DL carrier bandwidth in Hz
    int dl_prb_total = 0;         // carrier PRB count (DL)
    int ul_prb_total = 0;         // carrier PRB count (UL)

    // --- UEs ---
    UePerf ue[kMaxUe];
    int n_ue = 0;

    // --- cell aggregates ---
    double dl_bits = 0.0;         // scheduled TBS bits DL (cell, cumulative)
    double ul_bits = 0.0;
    std::uint64_t dl_prb_used = 0;   // cumulative used PRBs DL
    std::uint64_t ul_prb_used = 0;   // cumulative used PRBs UL
    std::uint64_t cell_dl_tx = 0, cell_dl_retx = 0;
    std::uint64_t cell_ul_tx = 0, cell_ul_retx = 0;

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
        float    doppler_hz = 0.0f;     // measured (PHY) or estimated from distance derivative
        float    bler_dl = 0.0f;        // pre-HARQ BLER (MAC bler stats)
        float    bler_ul = 0.0f;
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
        std::uint8_t  mcs = 0;                  // last scheduled DL MCS
        std::uint16_t rb_alloc = 0;             // last scheduled DL RBs

        // RLC (aggregated over DRBs, cumulative counters)
        std::uint64_t rlc_retx_pkts = 0;    // AM retransmissions
        std::uint64_t rlc_discard_pkts = 0; // dropped / discarded (discard timer)
        std::uint64_t rlc_ow_pkts = 0;      // rx out-of-window (stalling indicator)
        std::uint32_t rlc_txbuf_bytes = 0;  // current tx buffer occupancy
        float rlc_tx_rate = 0.0f;           // RLC PDU tx rate [pkts/s] (delta-based)
        float rlc_stall_rate = 0.0f;        // out-of-window + discard rate [pkts/s]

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
};

// Public API (implemented in src/sim/sim_stats_collect.cc).
// `model` is the native `struct model_app_s*`. Declared as void* so it stays
// free of simulator type includes.
void collect(void *model);

// Thread-safe copy of the latest snapshot for the GUI thread.
Snapshot getSnapshot();

}  // namespace simstats