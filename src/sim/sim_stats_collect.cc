// sim_stats_collect.cc
// Extracts cell / per-UE statistics from the gNB MAC scheduler right after each
// slot and stores a thread-safe snapshot for the GUI "Statistics" tab.
// Throughput is derived from the scheduled TBS bytes and the *slot* time
// (simulation time), not wall-clock.

#include <cstdio>
#include <cstring>
#include <mutex>

#include "model.h"
#include "stack/mac_nr/mac_config.h"
#include "gui/stats/statistics_types.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"

namespace simstats {

namespace {

struct Storage {
    std::mutex m;
    Snapshot s;
    int idx = 0;
};

Storage& store() {
    static Storage st;
    return st;
}

inline std::uint64_t sumRounds(const std::uint64_t r[8], int from, int to) {
    std::uint64_t sum = 0;
    for (int i = from; i <= to; i++) sum += r[i];
    return sum;
}

void collect_impl(nr_model_t *model) {
    const int num_gNBs = (model && model->cfg) ? model->cfg->num_gNBs : 0;
    if (num_gNBs <= 0) return;

    Storage &st = store();
    Snapshot &g = st.s;
    const double slot_s = model->time_of_tick_s;
    const int scs_hz = (slot_s > 0.0) ? (int)(15000.0 * (0.001 / slot_s)) : 15000;

    std::lock_guard<std::mutex> lk(st.m);

    // --- reset per-tick accumulators ---
    double dl_inst = 0.0, ul_inst = 0.0;   // bits this slot
    std::uint64_t dl_pr = 0, ul_pr = 0;    // PRBs used this slot

    g.ticks = model->tick;
    g.slot_seconds = slot_s;

    int n_ue = 0;
    double cell_dl_bits = 0.0, cell_ul_bits = 0.0;
    std::uint64_t cell_dl_prb = 0, cell_ul_prb = 0;
    std::uint64_t cell_dl_tx = 0, cell_dl_retx = 0, cell_ul_tx = 0, cell_ul_retx = 0;

    int dl_prb_total = 0, ul_prb_total = 0;

    for (int gn = 0; gn < num_gNBs; gn++) {
        nr_mac_gnb_t *mac = model->gNBs[gn] ? model->gNBs[gn]->stack.mac : NULL;
        if (!mac) continue;

        // Carrier PRB totals come from the MAC config SCS/CC fields.
        if (mac->mac_config) {
            const uint16_t dlb = (mac->mac_config->scc.dl_carrierBandwidth > 0)
                                     ? mac->mac_config->scc.dl_carrierBandwidth
                                     : (uint16_t)MAX_BWP_SIZE;
            const uint16_t ulb = (mac->mac_config->scc.ul_carrierBandwidth > 0)
                                     ? mac->mac_config->scc.ul_carrierBandwidth
                                     : (uint16_t)MAX_BWP_SIZE;
            if ((int)dlb > dl_prb_total) dl_prb_total = dlb;
            if ((int)ulb > ul_prb_total) ul_prb_total = ulb;
        } else {
            if (dl_prb_total == 0) dl_prb_total = MAX_BWP_SIZE;
            if (ul_prb_total == 0) ul_prb_total = MAX_BWP_SIZE;
        }

        NR_UEs_t &ueinfo = mac->UE_info;
        for (NR_UE_info_t **it = ueinfo.connected_ue_list; it && *it; ++it) {
            NR_UE_info_t *UE = *it;
            const NR_mac_stats_t &stats = UE->mac_stats;

            // instantaneous (this slot)
            dl_inst += (double)stats.dl.current_bytes * 8.0;
            ul_inst += (double)stats.ul.current_bytes * 8.0;
            dl_pr   += stats.dl.current_rbs;
            ul_pr   += stats.ul.current_rbs;

            // cumulative per UE (running totals maintained by the schedulers)
            UePerf &u = g.ue[n_ue < kMaxUe ? n_ue : kMaxUe - 1];
            if (n_ue < kMaxUe) {
                u.rnti = UE->rnti;
                u.dl_bits = (double)stats.dl.total_bytes * 8.0;
                u.ul_bits = (double)stats.ulsch_total_bytes_scheduled * 8.0;
                u.dl_tx   = sumRounds(stats.dl.rounds, 0, 7);
                u.dl_retx = sumRounds(stats.dl.rounds, 1, 7);
                u.ul_tx   = sumRounds(stats.ul.rounds, 0, 7);
                u.ul_retx = sumRounds(stats.ul.rounds, 1, 7);
            }

            cell_dl_bits += u.dl_bits;
            cell_ul_bits += u.ul_bits;
            cell_dl_tx   += u.dl_tx;
            cell_dl_retx += u.dl_retx;
            cell_ul_tx   += u.ul_tx;
            cell_ul_retx += u.ul_retx;
            n_ue++;
        }
    }

    g.n_ue = (n_ue < kMaxUe) ? n_ue : kMaxUe;
    g.dl_bits = cell_dl_bits;
    g.ul_bits = cell_ul_bits;
    g.dl_prb_used += dl_pr;
    g.ul_prb_used += ul_pr;
    g.dl_prb_total = dl_prb_total;
    g.ul_prb_total = ul_prb_total;
    g.cell_dl_tx = cell_dl_tx;
    g.cell_dl_retx = cell_dl_retx;
    g.cell_ul_tx = cell_ul_tx;
    g.cell_ul_retx = cell_ul_retx;
    g.bw_hz = (double)((dl_prb_total > 0 ? dl_prb_total : 1) * 12) * scs_hz;

    // ---- realtime ring (per-slot samples) ----
    const double denom = slot_s > 0.0 ? slot_s : 1.0;
    const double dlM = dl_inst / denom / 1e6;   // Mbps
    const double ulM = ul_inst / denom / 1e6;
    const float  pd  = dl_prb_total > 0 ? (float)((double)dl_pr / dl_prb_total) : 0.0f;
    const float  pu  = ul_prb_total > 0 ? (float)((double)ul_pr / ul_prb_total) : 0.0f;

    int i = st.idx;
    g.dl_mbps[i] = (float)dlM;
    g.ul_mbps[i] = (float)ulM;
    g.prb_dl[i]  = pd;
    g.prb_ul[i]  = pu;
    st.idx = (st.idx + 1) % kMaxSamples;
    g.head = st.idx;                       // expose ring read cursor to the GUI
    if (g.n < kMaxSamples) g.n++;

    if (dlM > g.peak_dl_mbps) g.peak_dl_mbps = dlM;
    if (ulM > g.peak_ul_mbps) g.peak_ul_mbps = ulM;

    // ---------- periodic console dump (matches the requested format) ----------
    // Slot-based period (sim runs are short in wall-clock, so seconds-based
    // dumping may never fire). Prints roughly every `SLOTS_PER_PRINT` slots.
    static const std::uint64_t SLOTS_PER_PRINT = 2000;
    static long last_print_bucket_ = 0;  // skips the near-empty pre-connection dump

    const long bucket = (long)(g.ticks / SLOTS_PER_PRINT);
    if (bucket > last_print_bucket_) {
        last_print_bucket_ = bucket;

        const double elapsed_s = (double)g.ticks * slot_s;

        const double bw = g.bw_hz > 0.0 ? g.bw_hz : 1.0;
        const double dl_bl = g.cell_dl_tx ? (double)g.cell_dl_retx / g.cell_dl_tx : 0.0;
        const double ul_bl = g.cell_ul_tx ? (double)g.cell_ul_retx / g.cell_ul_tx : 0.0;
        const double cell_dl_bps = (g.dl_bits * (1.0 - dl_bl)) / elapsed_s;
        const double cell_ul_bps = (g.ul_bits * (1.0 - ul_bl)) / elapsed_s;

        std::printf(
            "\n[Stats] t=%u slots (%.3f s sim)\n"
            "-- Peak UL throughput: %.2f Mbps\n"
            "   Achieved cell UL throughput: %.2f Mbps\n   Achieved UL throughput per UE:",
            (unsigned)g.ticks, elapsed_s, g.peak_ul_mbps, cell_ul_bps / 1e6);
        for (int i = 0; i < g.n_ue; i++) {
            const double ub = g.ue[i].ul_bits, utx = g.ue[i].ul_tx ? g.ue[i].ul_tx : 1;
            std::printf(" %.2f", (ub * (1.0 - (double)g.ue[i].ul_retx / utx)) / elapsed_s / 1e6);
        }
        std::printf("\n Peak UL SE: %.2f bps/Hz  |  Cell UL SE: %.2f bps/Hz\n",
                    g.peak_ul_mbps * 1e6 / bw, cell_ul_bps / bw);
        std::printf(" UL BLER per UE: [");
        for (int i = 0; i < g.n_ue; i++) {
            const UePerf &u = g.ue[i];
            double bl = u.ul_tx ? (double)u.ul_retx / u.ul_tx : 0.0;
            std::printf(" %.3f", bl);
        }
        std::printf(" ]\n");

        std::printf(
            " Peak DL throughput: %.2f Mbps\n"
            " Achieved cell DL throughput: %.2f Mbps\n"
            " Achieved DL throughput per UE: [",
            g.peak_dl_mbps, cell_dl_bps / 1e6);
        for (int i = 0; i < g.n_ue; i++) {
            const UePerf &u = g.ue[i];
            double bl = u.dl_tx ? (double)u.dl_retx / u.dl_tx : 0.0;
            std::printf(" %.2f", (u.dl_bits * (1.0 - bl)) / elapsed_s / 1e6);
        }
        std::printf("]\n");
        std::printf(" Peak DL efficiency: %.2f bps/Hz  |  Cell DL SE: %.2f bps/Hz\n",
                    g.peak_dl_mbps * 1e6 / bw, cell_dl_bps / bw);
        std::printf(" DL BLER per UE: [");
        for (int i = 0; i < g.n_ue; i++) {
            const UePerf &u = g.ue[i];
            double bl = u.dl_tx ? (double)u.dl_retx / u.dl_tx : 0.0;
            std::printf(" %.3f", bl);
        }
        std::printf(" ]\n\n");
    }
}

}  // namespace (anonymous)

// Public entry from the simulation thread. void* to keep the GUI-facing
// statistics_types.h free of simulator type dependencies.
void collect(void *pmodel) {
    nr_model_t *model = (nr_model_t *)pmodel;
    collect_impl(model);
}

Snapshot getSnapshot() {
    Storage &st = store();
    Snapshot out;
    std::lock_guard<std::mutex> lk(st.m);
    out = st.s;
    return out;
}

}  // namespace simstats