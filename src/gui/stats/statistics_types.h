#pragma once
// Shared snapshot types for the GUI "Statistics" tab.
// Produced by sim_stats_collect.cc (simulation thread), consumed by
// statistics.cc (GUI thread). No C / simulator dependencies here.

#include <cstdint>

namespace simstats {

// Max UEs and ring samples the collector/GUI allocate.
constexpr int kMaxUe = 256;
constexpr int kMaxSamples = 260;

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
};

// Public API (implemented in src/sim/sim_stats_collect.cc).
// `model` is the native `struct model_app_s*`. Declared as void* so it stays
// free of simulator type includes.
void collect(void *model);

// Thread-safe copy of the latest snapshot for the GUI thread.
Snapshot getSnapshot();

}  // namespace simstats