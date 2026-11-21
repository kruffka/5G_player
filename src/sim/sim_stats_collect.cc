// sim_stats_collect.cc
// Extracts cell / per-UE statistics from the gNB MAC scheduler right after each
// slot and stores a thread-safe snapshot for the GUI "Statistics" tab.
// Throughput is derived from the scheduled TBS bytes and the *slot* time
// (simulation time), not wall-clock.

#include <cstdio>
#include <cstring>
#include <mutex>
#include <cmath>
#include <pthread.h>

#include "model.h"
#include "stack/mac_nr/mac_config.h"
#include "gui/stats/statistics_types.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"
#include "stack/rlc_nr/rlc_config.h"

namespace simstats {

namespace {

struct Storage {
    std::mutex m;
    Snapshot s;
    int idx = 0;
    int ntn_history_idx = 0;
    double ntn_history_last_s = -1.0;

    // --- persistent per-UE tracking state for NTN derived metrics ---
    struct NtnTrack {
        bool     sr_pending = false;    // SR observed, grant not yet seen
        double   sr_start_ms = 0.0;     // when the SR was first observed
        double   last_grant_ms = -1.0;  // last UL grant time (for grant gap)
        double   prev_t_ms = -1.0;      // previous collection time (TA drift)
        int16_t  prev_ta = 0;           // previous TA value
        std::uint64_t prev_rlc_retx = 0, prev_rlc_dd = 0, prev_rlc_ow = 0;
        std::uint64_t prev_rlc_window_stall_ms = 0;
        double   prev_rlc_t_ms = -1.0;
        std::uint64_t prev_dl_total = 0, prev_ul_total = 0; // cumulative scheduled bytes
        double   prev_thr_t_ms = -1.0;      // previous throughput-sample time
        double   prev_dist_m = -1.0;        // previous channel distance (doppler/TA drift)
        double   prev_dist_t_ms = -1.0;
        std::uint32_t prev_txpdu = 0, prev_ow = 0; // RLC cumulative counters (per-UE)
        double   prev_rlc2_t_ms = -1.0;
    };
    NtnTrack tr[simstats::kMaxNtnUe];
};

Storage& store() {
    static Storage st;
    return st;
}

// Per-UE row of the periodic console table. Filled while iterating connected
// UEs in collect_impl() and printed once per (sim-)second instead of the old
// one-off "[Stats]" blob / per-link log lines.
struct UeConsoleRow {
    bool          used = false;
    std::uint32_t rnti = 0;
    float         el_deg = -90.0f;   // satellite elevation as seen from UE [deg]
    float         dist_km = 0.0f;    // slant range [km]
    float         oneway_ms = 0.0f;  // one-way propagation delay [ms]
    float         rtt_ms = 0.0f;     // round-trip time [ms]
    float         sinr_db = 0.0f;    // DL SINR (NTN link budget / configured)
    float         ch_bler_dl = 0.0f; // channel-model DL BLER used by drop sim
    float         ch_bler_ul = 0.0f; // channel-model UL BLER
    int           mcs_dl = 0;        // last scheduler DL MCS
    int           mcs_ul = 0;        // last scheduler UL MCS
    float         thr_dl_mbps = 0.0f;// instantaneous DL throughput (delta-based)
    float         thr_ul_mbps = 0.0f;// instantaneous UL throughput (delta-based)
    /* Доставленные на UE SDU (RLC RX, сумма по DRB) — для per-UE goodput
     * и метрики худшего UE. PHY-биты выше для этого не годятся: они не равны
     * доставленным SDU (заголовки, повторы, сегментация). */
    std::uint64_t sdu_dl_bytes = 0;
    std::uint32_t sdu_dl_pkts = 0;
};

inline std::uint64_t sumRounds(const std::uint64_t r[8], int from, int to) {
    std::uint64_t sum = 0;
    for (int i = from; i <= to; i++) sum += r[i];
    return sum;
}

// Topocentric azimuth/elevation of the satellite as seen from the UE.
// Sat position in ECEF [km], UE in geodetic lat/lon [deg] / alt [km].
void computeAzEl(double sx_km, double sy_km, double sz_km,
                 double ue_lat_deg, double ue_lon_deg, double ue_alt_km,
                 double *az_deg, double *el_deg) {
    const double lat = ue_lat_deg * M_PI / 180.0;
    const double lon = ue_lon_deg * M_PI / 180.0;
    // WGS-84 geodetic -> ECEF for the UE position
    const double re = 6378.137;
    const double f  = 1.0 / 298.257223563;
    const double e2 = f * (2.0 - f);
    const double N  = re / std::sqrt(1.0 - e2 * std::sin(lat) * std::sin(lat));
    const double ux = (N + ue_alt_km) * std::cos(lat) * std::cos(lon);
    const double uy = (N + ue_alt_km) * std::cos(lat) * std::sin(lon);
    const double uz = (N * (1.0 - e2) + ue_alt_km) * std::sin(lat);
    const double dx = sx_km - ux, dy = sy_km - uy, dz = sz_km - uz;
    // Rotate the range vector into the local ENU frame
    const double en = -std::sin(lon) * dx + std::cos(lon) * dy;
    const double nn = -std::sin(lat) * std::cos(lon) * dx - std::sin(lat) * std::sin(lon) * dy
                      + std::cos(lat) * dz;
    const double up =  std::cos(lat) * std::cos(lon) * dx + std::cos(lat) * std::sin(lon) * dy
                      + std::sin(lat) * dz;
    *az_deg = std::atan2(en, nn) * 180.0 / M_PI;
    if (*az_deg < 0.0) *az_deg += 360.0;
    const double rng = std::sqrt(en * en + nn * nn + up * up);
    *el_deg = (rng > 0.0) ? std::asin(up / rng) * 180.0 / M_PI : -90.0;
}

double computeRangeRateMs(double sx_km, double sy_km, double sz_km,
                          double svx_kms, double svy_kms, double svz_kms,
                          double ue_lat_deg, double ue_lon_deg, double ue_alt_km) {
    const double lat = ue_lat_deg * M_PI / 180.0;
    const double lon = ue_lon_deg * M_PI / 180.0;
    const double re = 6378.137;
    const double f = 1.0 / 298.257223563;
    const double e2 = f * (2.0 - f);
    const double sin_lat = std::sin(lat);
    const double cos_lat = std::cos(lat);
    const double N = re / std::sqrt(1.0 - e2 * sin_lat * sin_lat);
    const double ux = (N + ue_alt_km) * cos_lat * std::cos(lon);
    const double uy = (N + ue_alt_km) * cos_lat * std::sin(lon);
    const double uz = (N * (1.0 - e2) + ue_alt_km) * sin_lat;
    const double dx = sx_km - ux;
    const double dy = sy_km - uy;
    const double dz = sz_km - uz;
    const double range_km = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (range_km <= 0.0) return 0.0;
    return (svx_kms * dx + svy_kms * dy + svz_kms * dz) / range_km * 1000.0;
}

int modelUeIndexForRnti(nr_model_t *model, std::uint32_t rnti, int cell_id) {
    if (!model || !model->cfg) return -1;
    if (model->UEs) {
        for (int u = 0; u < model->cfg->num_UEs; u++) {
            const nr_ue_t *ue = model->UEs[u];
            if (ue && ue->stack.mac && ue->stack.mac->crnti == rnti
                && model->cfg->UEs[u].cell_id == cell_id) return u;
        }
    }
    /* split gNB: UE-объектов нет, C-RNTI выучен из UL-запросов (ue_rnti). */
    if (model->ue_rnti && model->cfg->num_gNBs > 0) {
        const int U = model->cfg->num_UEs;
        for (int g = 0; g < model->cfg->num_gNBs; g++)
            for (int u = 0; u < U; u++)
                if (model->cfg->UEs[u].cell_id == cell_id &&
                    model->ue_rnti[(std::size_t)g * (std::size_t)U + (std::size_t)u] == rnti)
                    return u;
    }
    return -1;
}

/* split gNB: канальный BLER хранится в model->ue_dl_bler/ue_ul_bler (UE-объекта
 * нет). Как и local, берём последнюю запись по gNB. */
static bool split_ch_bler(const nr_model_t *model, int u, float *dl, float *ul) {
    if (!model || !model->cfg || !model->ue_dl_bler || !model->ue_ul_bler ||
        u < 0 || u >= model->cfg->num_UEs || model->cfg->num_gNBs <= 0)
        return false;
    const std::size_t idx = ((std::size_t)model->cfg->num_gNBs - 1) *
                                (std::size_t)model->cfg->num_UEs + (std::size_t)u;
    *dl = (float)model->ue_dl_bler[idx];
    *ul = (float)model->ue_ul_bler[idx];
    return true;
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
    std::uint64_t cell_rlf_events = 0;

    int dl_prb_total = 0, ul_prb_total = 0;

    // --- NTN per-UE collection buffers ---
    Snapshot::NtnUe ntn_ue[simstats::kMaxNtnUe];
    int ntn_n = 0;
    UeConsoleRow rows[simstats::kMaxNtnUe] = {};   // periodic console table rows
    const double now_ms = (double)model->tick * slot_s * 1000.0;
    const double c_light = 299792458.0;
    const int num_ue_ch = (model->cfg) ? model->cfg->num_UEs : 0;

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
            const NR_UE_sched_ctrl_t &sc = UE->UE_sched_ctrl;

            // instantaneous (this slot).
            //
            // current_bytes / current_rbs are *per-slot* values written by
            // nr_schedule_ue_spec (DL) and nr_schedule_ulsch (UL) and are
            // *not* reset by the schedulers between slots. If a UE was
            // scheduled in a previous slot, its current_bytes would still
            // be non-zero in slots where the schedulers don't run (e.g. UL
            // slots for DL scheduling, or DL slots that don't schedule this
            // UE), and the stats collector would sum the same value over
            // many slots, grossly overcounting throughput. Reset them
            // *after* reading so each value is counted exactly once.
            const uint32_t dl_cur_bytes = stats.dl.current_bytes;
            const uint32_t ul_cur_bytes = stats.ul.current_bytes;
            const uint32_t dl_cur_rbs   = stats.dl.current_rbs;
            const uint32_t ul_cur_rbs   = stats.ul.current_rbs;
            dl_inst += (double)dl_cur_bytes * 8.0;
            ul_inst += (double)ul_cur_bytes * 8.0;
            dl_pr   += dl_cur_rbs;
            ul_pr   += ul_cur_rbs;
            UE->mac_stats.dl.current_bytes = 0;
            UE->mac_stats.ul.current_bytes = 0;
            UE->mac_stats.dl.current_rbs   = 0;
            UE->mac_stats.ul.current_rbs   = 0;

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

                // ---- deep MAC + RLC dump for the CSV export ---- //
                simstats::MacRlcDetail &d = g.detail[n_ue];
                const double prev_dl_bps_live = d.dl_bps_live;
                const double prev_ul_bps_live = d.ul_bps_live;
                d = simstats::MacRlcDetail{};
                d.dl_bps_live = prev_dl_bps_live;
                d.ul_bps_live = prev_ul_bps_live;
                d.rnti = UE->rnti;

                // MAC counters (from scheduler-maintained cumulative stats)
                d.dl_total_bits  = stats.dl.total_bytes * 8;
                d.dl_sdu_bytes   = stats.dl.total_sdu_bytes;
                for (int r = 0; r < 8; r++) d.dl_rounds[r] = stats.dl.rounds[r];
                d.dl_errors      = stats.dl.errors;
                d.dl_total_rbs   = stats.dl.total_rbs;
                d.dl_retx_rbs    = stats.dl.total_rbs_retx;
                d.dl_mac_sdu     = stats.dl.num_mac_sdu;
                d.dl_mcs         = sc.dl_bler_stats.mcs;
                d.dl_rb_alloc    = sc.sched_pdsch.rbSize;

                d.ul_total_bits  = stats.ulsch_total_bytes_scheduled * 8;
                d.ul_sdu_bytes   = stats.ul.total_sdu_bytes;
                for (int r = 0; r < 8; r++) d.ul_rounds[r] = stats.ul.rounds[r];
                d.ul_errors      = stats.ul.errors;
                d.ul_total_rbs   = stats.ul.total_rbs;
                d.ul_retx_rbs    = stats.ul.total_rbs_retx;
                d.ul_mac_sdu     = stats.ul.num_mac_sdu;
                d.ul_mcs         = sc.ul_bler_stats.mcs;
                d.ulsch_dtx      = stats.ulsch_DTX;
                d.pucch0_dtx     = stats.pucch0_DTX;

                // gNB-side measurements
                d.cumul_rsrp    = stats.cumul_rsrp;
                d.num_rsrp_meas = stats.num_rsrp_meas;
                d.pusch_snrx10  = stats.pusch_snrx10;
                d.delta_mcs     = stats.deltaMCS;
                d.nprb          = stats.NPRB;
                d.dl_thr_ue     = UE->dl_thr_ue;
                d.ul_thr_ue     = UE->ul_thr_ue;
                d.dl_bler       = sc.dl_bler_stats.bler;   // live BLER (MCS-adaptation EWMA)
                d.ul_bler       = sc.ul_bler_stats.bler;
                // Live throughput: own EWMA over the instantaneous per-slot bits.
                // Same update cadence for DL and UL (unlike the scheduler's
                // dl_thr_ue / ul_thr_ue, which update on different slots and
                // therefore skew UL above DL). Persists in the snapshot slot.
                if (slot_s > 0.0) {
                    const float a          = 0.10f;
                    const double instDlBps = (double)dl_cur_bytes * 8.0 / slot_s;
                    const double instUlBps = (double)ul_cur_bytes * 8.0 / slot_s;
                    d.dl_bps_live = (1.0 - a) * d.dl_bps_live + a * instDlBps;
                    d.ul_bps_live = (1.0 - a) * d.ul_bps_live + a * instUlBps;
                }
                std::memcpy(d.srs_stats, stats.srs_stats,
                            sizeof(d.srs_stats) < sizeof(stats.srs_stats)
                                ? sizeof(d.srs_stats) : sizeof(stats.srs_stats));

                // ---- RLC: aggregate every counter over all active entities ----
                if (UE->rlc_inst) {
                    auto add = [](simstats::MacRlcDetail &dd, const nr_rlc_entity_t *e) {
                        if (!e) return;
                        const nr_rlc_statistics_t &s_ = e->stats;
                        dd.rlc_entities++;
                        dd.rlc_txpdu_pkts      += s_.txpdu_pkts;
                        dd.rlc_txpdu_bytes     += s_.txpdu_bytes;
                        dd.rlc_txpdu_wt_ms     += s_.txpdu_wt_ms;
                        dd.rlc_window_stall_ms += s_.window_stall_ms;
                        dd.rlc_t_poll_retx_expiries += s_.t_poll_retransmit_expiries;
                        dd.rlc_rlf_events      += s_.rlf_events;
                        dd.rlc_txpdu_dd_pkts   += s_.txpdu_dd_pkts;
                        dd.rlc_txpdu_dd_bytes  += s_.txpdu_dd_bytes;
                        dd.rlc_txpdu_retx_pkts += s_.txpdu_retx_pkts;
                        dd.rlc_txpdu_retx_bytes+= s_.txpdu_retx_bytes;
                        dd.rlc_txpdu_segmented += s_.txpdu_segmented;
                        dd.rlc_txpdu_status_pkts += s_.txpdu_status_pkts;
                        dd.rlc_txpdu_status_bytes+= s_.txpdu_status_bytes;
                        dd.rlc_txbuf_occ_bytes += s_.txbuf_occ_bytes;
                        dd.rlc_txbuf_occ_pkts  += s_.txbuf_occ_pkts;
                        dd.rlc_rxpdu_pkts      += s_.rxpdu_pkts;
                        dd.rlc_rxpdu_bytes     += s_.rxpdu_bytes;
                        dd.rlc_rxpdu_dup_pkts  += s_.rxpdu_dup_pkts;
                        dd.rlc_rxpdu_dup_bytes += s_.rxpdu_dup_bytes;
                        dd.rlc_rxpdu_dd_pkts   += s_.rxpdu_dd_pkts;
                        dd.rlc_rxpdu_dd_bytes  += s_.rxpdu_dd_bytes;
                        dd.rlc_rxpdu_ow_pkts   += s_.rxpdu_ow_pkts;
                        dd.rlc_rxpdu_ow_bytes  += s_.rxpdu_ow_bytes;
                        dd.rlc_rxpdu_status_pkts+= s_.rxpdu_status_pkts;
                        dd.rlc_rxpdu_status_bytes+= s_.rxpdu_status_bytes;
                        dd.rlc_rxbuf_occ_bytes += s_.rxbuf_occ_bytes;
                        dd.rlc_rxbuf_occ_pkts  += s_.rxbuf_occ_pkts;
                        dd.rlc_txsdu_pkts      += s_.txsdu_pkts;
                        dd.rlc_txsdu_bytes     += s_.txsdu_bytes;
                        dd.rlc_txsdu_avg_time_to_tx_us += s_.txsdu_avg_time_to_tx;
                        dd.rlc_txsdu_wt_us = std::max<std::uint64_t>(dd.rlc_txsdu_wt_us, s_.txsdu_wt_us);
                        dd.rlc_rxsdu_pkts      += s_.rxsdu_pkts;
                        dd.rlc_rxsdu_bytes     += s_.rxsdu_bytes;
                        dd.rlc_rxsdu_dd_pkts   += s_.rxsdu_dd_pkts;
                        dd.rlc_rxsdu_dd_bytes  += s_.rxsdu_dd_bytes;
                    };
                    for (int s_ = 0; s_ < MAX_SRBS_PER_INST; s_++)
                        add(d, UE->rlc_inst->srb[s_]);
                    for (int j = 0; j < MAX_DRBS_PER_INST; j++)
                        add(d, UE->rlc_inst->drb[j]);
                    if (d.rlc_entities > 0)
                        d.rlc_txsdu_avg_time_to_tx_us /= d.rlc_entities;
                }
            }

            // ---------------------------------------------------------------
            // NTN per-UE context (PHY / TA / HARQ / scheduler / RLC)
            // ---------------------------------------------------------------
            if (ntn_n < simstats::kMaxNtnUe) {
                Snapshot::NtnUe &n = ntn_ue[ntn_n];
                const int t = (UE->uid >= 0 && UE->uid < simstats::kMaxNtnUe) ? (int)UE->uid : -1;

                // The per-UE channel / UE-config are indexed by the *model* UE
                // index. 
                int ch_ue = modelUeIndexForRnti(model, UE->rnti,
                                                model->gNBs[gn]->cell_id);
                if (ch_ue < 0 && (int)UE->uid >= 0 && (int)UE->uid < num_ue_ch)
                    ch_ue = (int)UE->uid;   // pre-attach / test-mode fallback

                n.rnti = UE->rnti;
                n.active = true;

                // ---- PHY: SINR / BLER (live) ----
                // The PUSCH counter is not the NTN link SINR and can be stale
                // in MAC mode. Use the same link-budget calculation as model.c.
                n.sinr_db  = sc.pusch_snrx10 / 10.0f;
                n.bler_dl  = sc.dl_bler_stats.bler;
                n.bler_ul  = sc.ul_bler_stats.bler;
                // Cumulative measured BLER (same definition as the console table
                // "measBLER" column): retransmissions / all transmissions.
                {
                    const std::uint64_t dl_tx   = sumRounds(stats.dl.rounds, 0, 7);
                    const std::uint64_t dl_retx = sumRounds(stats.dl.rounds, 1, 7);
                    const std::uint64_t ul_tx   = sumRounds(stats.ul.rounds, 0, 7);
                    const std::uint64_t ul_retx = sumRounds(stats.ul.rounds, 1, 7);
                    n.meas_bler_dl = dl_tx ? (float)((double)dl_retx / (double)dl_tx) : 0.0f;
                    n.meas_bler_ul = ul_tx ? (float)((double)ul_retx / (double)ul_tx) : 0.0f;
                }

                // ---- RSRP / RSSI (gNB-side measurements) ----
                n.rsrp_dbm = stats.num_rsrp_meas
                                 ? (float)((double)stats.cumul_rsrp / stats.num_rsrp_meas)
                                 : (float)stats.cumul_rsrp;
                n.rssi_db  = (float)sc.ul_rssi;

                // CQI: reported value when present, otherwise estimate from UL
                // SINR (~2.05 dB per CQI step, CQI1 ~ -6.7 dB).
                if (sc.CSI_report.cri_ri_li_pmi_cqi_report.wb_cqi_1tb > 0) {
                    n.cqi = sc.CSI_report.cri_ri_li_pmi_cqi_report.wb_cqi_1tb;
                } else {
                    const float cqif = 1.0f + (n.sinr_db + 6.7f) / 2.05f;
                    n.cqi = (std::uint16_t)std::min(std::max(cqif, 0.0f), 15.0f);
                }

                // ---- NTN channel model: distance / RTT / doppler / TA drift ----
                nr_channel_t *ch = (gn < num_gNBs && model->channel && model->channel[gn] &&
                                    ch_ue >= 0 && ch_ue < num_ue_ch)
                                       ? &model->channel[gn][ch_ue] : NULL;
                if (ch) {
                    const double dist = ch->mac_link.active ? ch->mac_link.distance_m
                                                            : ch->dl.cur_distance_m;
                    if (dist > 0.0 && model->gNBs[gn]) {
                        const double sat_ecef_km[3] = {
                            model->gNBs[gn]->x_ecef, model->gNBs[gn]->y_ecef,
                            model->gNBs[gn]->z_ecef};
                        const double link_sinr = nr_channel_calc_sinr_fast(
                            &ch->sinr_cache, dist, sat_ecef_km);
                        n.sinr_db = (float)link_sinr;
                        n.ssb_sinr_db = (float)link_sinr;
                        /* Принятая мощность. SINR посчитан относительно шума во
                         * всей полосе (N0 = -174 + 10log10(bw)), поэтому
                         * SINR + N0 + NF + I — это широкополосная принятая
                         * мощность, т.е. RSSI [dBm]. RSRP нормируется на один RE
                         * (поднесущую): RSRP = RSSI - 10*log10(12*N_RB).
                         * Раньше обе величины были одной и той же wideband
                         * мощностью, из-за чего RSRP выглядел завышенным. */
                        const double rssi_dbm = link_sinr + ch->sinr_cache.n0_dbm
                                                + NR_CHANNEL_NF_DB + NR_CHANNEL_I_DB;
                        double n_sc = 0.0;
                        if (model->cfg && model->cfg->UEs && ch_ue >= 0 &&
                            ch_ue < model->cfg->num_UEs && model->cfg->UEs[ch_ue].mac)
                            n_sc = 12.0 * (double)model->cfg->UEs[ch_ue].mac->N_RB_DL;
                        else if (ch->sinr_cache.bw_hz > 0.0)
                            n_sc = ch->sinr_cache.bw_hz / 15000.0;   // грубый fallback
                        if (n_sc < 1.0) n_sc = 1.0;
                        n.rssi_db  = (float)rssi_dbm;
                        n.rsrp_dbm = (float)(rssi_dbm - 10.0 * log10(n_sc));
                    }
                    n.rtt_ms      = (float)(2.0 * dist / c_light * 1000.0);
                    n.ta_delay_us = (float)(dist / c_light * 1e6);   // one-way delay
                    n.delay_slots = ch->mac_link.active ? ch->mac_link.delay_slots : 0;
                    n.doppler_ul_hz = (float)ch->ul.doppler_hz;

                    // ---- satellite az/el as seen from this UE ----
                    if (gn < num_gNBs && model->gNBs[gn]) {
                        const nr_gnb_t &g0 = *model->gNBs[gn];
                        double ue_lat = 0.0, ue_lon = 0.0, ue_alt = 0.0;
                        if (ch->mac_link.active) {
                            ue_lat = ch->mac_link.ue_lat_deg;
                            ue_lon = ch->mac_link.ue_lon_deg;
                            ue_alt = ch->mac_link.ue_alt_km;
                        } else if (ch_ue >= 0 && ch_ue < num_ue_ch && model->cfg->UEs) {
                            ue_lat = model->cfg->UEs[ch_ue].latitude;
                            ue_lon = model->cfg->UEs[ch_ue].longitude;
                        }
                        double az_v = 0.0, el_v = -90.0;
                        computeAzEl(g0.x_ecef, g0.y_ecef, g0.z_ecef,
                                    ue_lat, ue_lon, ue_alt, &az_v, &el_v);
                        n.az_deg = (float)az_v;
                        n.el_deg = (float)el_v;
                    }
                    double range_rate = 0.0;
                    bool have_range_rate = false;
                    if (gn < num_gNBs && model->gNBs[gn]) {
                        const nr_gnb_t &g0 = *model->gNBs[gn];
                        double ue_lat = 0.0, ue_lon = 0.0, ue_alt = 0.0;
                        if (ch->mac_link.active) {
                            ue_lat = ch->mac_link.ue_lat_deg;
                            ue_lon = ch->mac_link.ue_lon_deg;
                            ue_alt = ch->mac_link.ue_alt_km;
                        } else if (ch_ue >= 0 && ch_ue < num_ue_ch && model->cfg->UEs) {
                            ue_lat = model->cfg->UEs[ch_ue].latitude;
                            ue_lon = model->cfg->UEs[ch_ue].longitude;
                        }
                        range_rate = computeRangeRateMs(
                            g0.x_ecef, g0.y_ecef, g0.z_ecef,
                            g0.vx_ecef, g0.vy_ecef, g0.vz_ecef,
                            ue_lat, ue_lon, ue_alt);
                        have_range_rate = true;
                    }
                    if (t >= 0 && st.tr[t].prev_dist_t_ms >= 0.0 &&
                        dist > 0.0 && st.tr[t].prev_dist_m > 0.0) {
                        const double dts = (now_ms - st.tr[t].prev_dist_t_ms) / 1000.0;
                        if (dts > 0.0) {
                            // Prefer the ECEF velocity above; use distance
                            // delta only when no satellite state is available.
                            if (!have_range_rate) {
                                range_rate = (dist - st.tr[t].prev_dist_m) / dts;
                                have_range_rate = true;
                            }
                        }
                    }
                    /* Несущие для доплера [Гц]. ch->dl.p.carrier_freq_hz берётся
                     * из frame_parms и там может быть 0/дефолт другого диапазона
                     * (в fallback подставлялись 2 ГГц и доплер выходил ~40 кГц
                     * вместо ~600 кГц на Ka 27.5 ГГц). Основной источник — частота
                     * из конфига UE (тот же, что и для SINR-кеша), затем f_hz кеша,
                     * и только в самом конце frame_parms. */
                    double fc_cfg_dl = 0.0;
                    if (model->cfg && model->cfg->UEs && ch_ue >= 0 &&
                        ch_ue < model->cfg->num_UEs && model->cfg->UEs[ch_ue].mac)
                        fc_cfg_dl = (double)model->cfg->UEs[ch_ue].mac->dl_CarrierFreq;
                    const double fc_dl = fc_cfg_dl > 1.0e6    ? fc_cfg_dl
                                       : ch->sinr_cache.f_hz  > 1.0e6 ? ch->sinr_cache.f_hz
                                       : ch->dl.p.carrier_freq_hz > 1.0e6
                                             ? ch->dl.p.carrier_freq_hz : 2.0e9;
                    /* UL-несущая отличается в FDD; если из frame_parms пришёл
                     * дефолт другого диапазона — используем DL. */
                    const double fc_ul_raw = ch->ul.p.carrier_freq_hz;
                    const double fc_ul = (fc_ul_raw > 0.25 * fc_dl && fc_ul_raw < 4.0 * fc_dl)
                                             ? fc_ul_raw : fc_dl;
                    if (ch->dl.doppler_hz != 0.0) {
                        n.doppler_hz = (float)ch->dl.doppler_hz;     // PHY-mode measurement
                    } else if (have_range_rate) {
                        // MAC-mode: estimate TX Doppler from the range rate.
                        n.doppler_hz = (float)(-range_rate * fc_dl / c_light);
                    }
                    n.doppler_dl_hz = n.doppler_hz;
                    if (ch->ul.doppler_hz != 0.0) {
                        n.doppler_ul_hz = (float)ch->ul.doppler_hz;
                    } else if (have_range_rate) {
                        // RX Doppler uses the UL carrier when it differs from DL.
                        n.doppler_ul_hz = (float)(-range_rate * fc_ul / c_light);
                    } else {
                        n.doppler_ul_hz = n.doppler_dl_hz;
                    }
                    if (t >= 0) {
                        if (st.tr[t].prev_dist_t_ms >= 0.0 && dist > 0.0 && st.tr[t].prev_dist_m > 0.0) {
                            const double dtms = now_ms - st.tr[t].prev_dist_t_ms;
                            if (dtms > 0.0)
                                n.ta_drift_us_s = (float)((dist - st.tr[t].prev_dist_m) / c_light * 1e6
                                                          * (1000.0 / dtms));
                        }
                        st.tr[t].prev_dist_m    = dist;
                        st.tr[t].prev_dist_t_ms = now_ms;
                    }
                }

                // ---- HARQ state (DL) heatmap + last scheduled MCS/RB ----
                int waiting = 0, max_round = 0, last_mcs = -1, last_rb = -1;
                for (int p = 0; p < kMaxHarqProc && p < NR_MAX_HARQ_PROCESSES; p++) {
                    const NR_UE_harq_t &h = sc.harq_processes[p];
                    n.harq_round[p] = h.is_waiting ? (std::uint8_t)std::min(h.round + 1, 15) : 0;
                    if (h.is_waiting) {
                        waiting++;
                        if (h.round > max_round) max_round = h.round;
                        if (h.sched_pdsch.mcs > 0 || last_mcs < 0) last_mcs = h.sched_pdsch.mcs;
                        if (h.sched_pdsch.rbSize > 0) last_rb = h.sched_pdsch.rbSize;
                    }
                }
                n.harq_waiting   = (std::uint8_t)waiting;
                n.harq_max_round = (std::uint8_t)max_round;
                n.harq_rtt_ms    = n.rtt_ms;
                n.mcs            = (std::uint8_t)std::max(last_mcs, (int)sc.dl_bler_stats.mcs);
                n.rb_alloc       = (std::uint16_t)std::max(last_rb, 0);
                /* UL MCS — тот же источник, что и в консольной таблице. */
                n.mcs_ul         = (std::uint8_t)(sc.ul_bler_stats.mcs > 0
                                                      ? sc.ul_bler_stats.mcs
                                                      : (sc.last_mcs_ul > 0 ? sc.last_mcs_ul : 0));

                n.ta_value = sc.ta_update;

                // ---- k_offset (NTN adaptation indicator) ----
                n.k_offset = (std::uint32_t)mac->cellSpecificKoffset_slots;

                // ---- SR -> grant delay + scheduling opportunity gap ----
                if (t >= 0) {
                    Storage::NtnTrack &trk = st.tr[t];
                    const bool sr = sc.SR;
                    if (sr && !trk.sr_pending) {
                        trk.sr_pending  = true;
                        trk.sr_start_ms = now_ms;
                    } else if (!sr && trk.sr_pending) {
                        // SR cleared => the UE was granted
                        n.sr_grant_delay_ms = (float)std::min(now_ms - trk.sr_start_ms, 10000.0);
                        if (trk.last_grant_ms >= 0.0)
                            n.sched_gap_ms = (float)std::min(now_ms - trk.last_grant_ms, 10000.0);
                        trk.last_grant_ms = now_ms;
                        trk.sr_pending = false;
                    }
                }

                // ---- DL backlog ----
                n.backlog_kb = (float)((double)sc.num_total_bytes / 1024.0);

                // ---- RLC (aggregate over active DRB entities) + event rates ----
                std::uint64_t retx = 0, ddp = 0, ow = 0, txpdu = 0, window_stall_ms = 0;
                double delivery_delay_us = 0.0;
                std::uint32_t hol_delay_us = 0, rlc_entities = 0;
                std::uint32_t txb = 0;
                if (UE->rlc_inst) {
                    for (int j = 0; j < MAX_DRBS_PER_INST; j++) {
                        const nr_rlc_entity_t *e = UE->rlc_inst->drb[j];
                        if (!e) continue;
                        retx  += e->stats.txpdu_retx_pkts;
                        ddp   += e->stats.txpdu_dd_pkts;
                        ow    += e->stats.rxpdu_ow_pkts;
                        txpdu += e->stats.txpdu_pkts;
                        txb   += e->stats.txbuf_occ_bytes;
                        window_stall_ms += e->stats.window_stall_ms;
                        delivery_delay_us += e->stats.txsdu_avg_time_to_tx;
                        hol_delay_us = std::max(hol_delay_us, e->stats.txsdu_wt_us);
                        rlc_entities++;
                    }
                }
                n.rlc_retx_pkts    = retx;
                n.rlc_discard_pkts = ddp;
                n.rlc_ow_pkts      = ow;
                n.rlc_window_stall_ms = window_stall_ms;
                n.rlc_delivery_delay_us = rlc_entities > 0
                                             ? (float)(delivery_delay_us / rlc_entities) : 0.0f;
                n.rlc_hol_delay_us = (float)hol_delay_us;
                n.rlc_txbuf_bytes  = txb;
                if (t >= 0) {
                    Storage::NtnTrack &trk = st.tr[t];
                    if (trk.prev_rlc2_t_ms >= 0.0 && txpdu >= trk.prev_txpdu) {
                        const double dts = (now_ms - trk.prev_rlc2_t_ms) / 1000.0;
                        if (dts > 0.0) {
                            n.rlc_tx_rate    = (float)((double)(txpdu - trk.prev_txpdu) / dts);
                            const std::uint64_t dow = (ow >= trk.prev_ow) ? ow - trk.prev_ow : 0;
                            const std::uint64_t ddd = (ddp >= trk.prev_rlc_dd) ? ddp - trk.prev_rlc_dd : 0;
                            const std::uint64_t drx = (retx >= trk.prev_rlc_retx) ? retx - trk.prev_rlc_retx : 0;
                            const std::uint64_t dstall = (window_stall_ms >= trk.prev_rlc_window_stall_ms)
                                                           ? window_stall_ms - trk.prev_rlc_window_stall_ms : 0;
                            n.rlc_stall_rate = (float)((double)(dow + ddd) / dts);
                            n.rlc_retx_rate = (float)((double)drx / dts);
                            n.rlc_discard_rate = (float)((double)ddd / dts);
                            n.rlc_ow_rate = (float)((double)dow / dts);
                            n.rlc_window_idle_fraction = (float)std::min(1.0, (double)dstall / (dts * 1000.0));
                        }
                    }
                    trk.prev_rlc_retx = retx;
                    trk.prev_rlc_window_stall_ms = window_stall_ms;
                    trk.prev_txpdu     = (std::uint32_t)std::min<std::uint64_t>(txpdu, UINT32_MAX);
                    trk.prev_ow        = (std::uint32_t)std::min<std::uint64_t>(ow, UINT32_MAX);
                    trk.prev_rlc_dd    = ddp;
                    trk.prev_rlc2_t_ms = now_ms;
                }

                // ---- instantaneous per-UE throughput from cumulative deltas ----
                {
                    const std::uint64_t dl_total = (std::uint64_t)UE->mac_stats.dl.total_bytes;
                    const std::uint64_t ul_total = (std::uint64_t)UE->mac_stats.ulsch_total_bytes_scheduled;
                    if (t >= 0) {
                        Storage::NtnTrack &trk = st.tr[t];
                        if (trk.prev_thr_t_ms >= 0.0 && dl_total >= trk.prev_dl_total) {
                            const double dts = (now_ms - trk.prev_thr_t_ms) / 1000.0;
                            if (dts > 0.0) {
                                n.dl_thr_mbps = (float)((double)(dl_total - trk.prev_dl_total) * 8.0 / dts / 1e6);
                                n.ul_thr_mbps = (float)((double)(ul_total - trk.prev_ul_total) * 8.0 / dts / 1e6);
                            }
                        }
                        trk.prev_dl_total = dl_total;
                        trk.prev_ul_total = ul_total;
                        trk.prev_thr_t_ms = now_ms;
                    }
                }

                // ---- row for the periodic console table ----
                {
                    UeConsoleRow &row = rows[ntn_n];
                    row.used = true;
                    row.rnti = UE->rnti;

                    // Channel-model geometry. Fall back to the config UE
                    // position / gNB ECEF when the per-link channel is not
                    // active (e.g. "static" configs without NTN link delay).
                    double ue_lat = 0.0, ue_lon = 0.0, dist_m = 0.0;
                    if (ch && ch->mac_link.active) {
                        ue_lat = ch->mac_link.ue_lat_deg;
                        ue_lon = ch->mac_link.ue_lon_deg;
                        dist_m = ch->mac_link.distance_m;
                    } else if (ch) {
                        dist_m = ch->dl.cur_distance_m;
                    }
                    if (dist_m <= 0.0 && ch_ue >= 0 && ch_ue < num_ue_ch
                        && model->cfg->UEs) {
                        ue_lat = model->cfg->UEs[ch_ue].latitude;
                        ue_lon = model->cfg->UEs[ch_ue].longitude;
                        // Recompute the slant range from the satellite ECEF.
                        if (gn < num_gNBs && model->gNBs[gn]) {
                            const nr_gnb_t &g0 = *model->gNBs[gn];
                            const double re = 6378.137, f = 1.0 / 298.257223563;
                            const double e2 = f * (2.0 - f);
                            const double la = ue_lat * M_PI / 180.0;
                            const double lo = ue_lon * M_PI / 180.0;
                            const double N = re / std::sqrt(1.0 - e2 * std::sin(la) * std::sin(la));
                            const double ux = N * std::cos(la) * std::cos(lo);
                            const double uy = N * std::cos(la) * std::sin(lo);
                            const double uz = N * (1.0 - e2) * std::sin(la);
                            const double dx = g0.x_ecef - ux, dy = g0.y_ecef - uy, dz = g0.z_ecef - uz;
                            dist_m = std::sqrt(dx * dx + dy * dy + dz * dz) * 1000.0;
                        }
                    }
                    if (dist_m > 0.0) {
                        row.dist_km = (float)(dist_m / 1000.0);
                        row.oneway_ms = (float)(dist_m / c_light * 1000.0);
                        row.rtt_ms = 2.0f * row.oneway_ms;
                        // Elevation (only if the collector did not fill it).
                        if (n.el_deg < -89.0f) {
                            const double sat_ecef_km[3] = {
                                model->gNBs[gn]->x_ecef, model->gNBs[gn]->y_ecef,
                                model->gNBs[gn]->z_ecef};
                            double az_v = 0.0, el_v = -90.0;
                            computeAzEl(sat_ecef_km[0], sat_ecef_km[1], sat_ecef_km[2],
                                        ue_lat, ue_lon, 0.0, &az_v, &el_v);
                            row.el_deg = (float)el_v;
                        }
                    }
                    if (row.el_deg < -89.0f)
                        row.el_deg = n.el_deg;
                    // SINR: в "static"-конфиге модель использует заданный в
                    // конфиге SINR/BLER, а не link-budget, поэтому и в таблице
                    // показываем конфиг, а не пересчитанную геометрию.
                    const auto *cmPtr = (ch_ue >= 0 && ch_ue < num_ue_ch
                                         && model->cfg->UEs)
                                            ? &model->cfg->UEs[ch_ue].channel_model : nullptr;
                    if (cmPtr && cmPtr->is_static)
                        row.sinr_db = (float)cmPtr->sinr_dl_db;
                    else
                        row.sinr_db = n.sinr_db;
                    if (row.sinr_db == 0.0f && cmPtr)
                        row.sinr_db = (float)cmPtr->sinr_dl_db;
                    // Channel-model BLER actually used by the mac2mac drop sim
                    // lives on the model (UE-side) MAC instance.
                    if (ch_ue >= 0 && ch_ue < num_ue_ch && model->UEs && model->UEs[ch_ue]
                        && model->UEs[ch_ue]->stack.mac) {
                        row.ch_bler_dl = (float)model->UEs[ch_ue]->stack.mac->dl_bler;
                        row.ch_bler_ul = (float)model->UEs[ch_ue]->stack.mac->ul_bler;
                        // Mirror the console "chBLER" columns into the GUI snapshot.
                        n.ch_bler_dl = row.ch_bler_dl;
                        n.ch_bler_ul = row.ch_bler_ul;
                    } else if (ch_ue >= 0 && ch_ue < num_ue_ch &&
                               split_ch_bler(model, ch_ue, &row.ch_bler_dl,
                                             &row.ch_bler_ul)) {
                        n.ch_bler_dl = row.ch_bler_dl;
                        n.ch_bler_ul = row.ch_bler_ul;
                    }
                    row.mcs_dl = sc.dl_bler_stats.mcs > 0 ? sc.dl_bler_stats.mcs
                                                         : (sc.last_mcs_dl > 0 ? sc.last_mcs_dl : 0);
                    row.mcs_ul = sc.ul_bler_stats.mcs > 0 ? sc.ul_bler_stats.mcs
                                                         : (sc.last_mcs_ul > 0 ? sc.last_mcs_ul : 0);
                    row.thr_dl_mbps = n.dl_thr_mbps;
                    row.thr_ul_mbps = n.ul_thr_mbps;
                    /* SDU, реально доставленные на UE (RLC RX). */
                    if (ch_ue >= 0 && ch_ue < num_ue_ch && model->UEs &&
                        model->UEs[ch_ue] && model->UEs[ch_ue]->stack.rlc) {
                        nr_rlc_t *rlc = model->UEs[ch_ue]->stack.rlc;
                        for (int rb = 0; rb < MAX_DRBS_PER_INST; rb++) {
                            nr_rlc_entity_t *e = rlc->drb[rb];
                            if (!e)
                                continue;
                            row.sdu_dl_bytes += e->stats.rxsdu_bytes;
                            row.sdu_dl_pkts  += e->stats.rxsdu_pkts;
                        }
                    }
                }

                ntn_n++;
            }

            cell_dl_bits += u.dl_bits;
            cell_ul_bits += u.ul_bits;
            cell_dl_tx   += u.dl_tx;
            cell_dl_retx += u.dl_retx;
            cell_ul_tx   += u.ul_tx;
            cell_ul_retx += u.ul_retx;
            n_ue++;
        }

        // gNB-level persistent RLF events (accumulated from UEs released
        // due to RLF / max-RLC-retx — they no longer appear in
        // connected_ue_list, so they can't be summed per-UE above).
        cell_rlf_events += mac->counters.rlf_events;
    }

    g.n_ue = (n_ue < kMaxUe) ? n_ue : kMaxUe;
    g.n_detail = g.n_ue;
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
    g.cell_rlf_events = cell_rlf_events;
    g.bw_hz = (double)((dl_prb_total > 0 ? dl_prb_total : 1) * 12) * scs_hz;

    // -----------------------------------------------------------------------
    // NTN cell-level aggregates
    // -----------------------------------------------------------------------
    float ntn_sr_avg = 0.0f, ntn_sr_max_v = 0.0f;
    float ntn_sinr_avg = 0.0f, ntn_mcs_avg = 0.0f;
    float ntn_rsrp_v = 0.0f, ntn_rssi_v = 0.0f, ntn_dopdl_v = 0.0f, ntn_dopul_v = 0.0f;
    float ntn_ta_val = 0.0f, ntn_ta_dr = 0.0f;
    float ntn_backlog = 0.0f, ntn_stall_v = 0.0f, ntn_rtt_v = 0.0f, ntn_rlc_tx_v = 0.0f;
    {
        auto &ntn = g.ntn;
        float rtt_min = 1e9f, rtt_max = 0.0f;
        float dop_max = 0.0f;
        float sr_sum = 0.0f, sr_max = 0.0f;
        int   sr_cnt = 0;
        float sinr_sum = 0.0f, ta_val_sum = 0.0f, ta_dr_sum = 0.0f;
        float backlog_sum = 0.0f, mcs_sum = 0.0f;
        int   cnt = 0;
        double j_sum = 0.0, j_sumsq = 0.0;
        std::uint64_t rlc_retx = 0, rlc_dd = 0, rlc_ow = 0;
        double rlc_dt_ms = -1.0;
        double thr_dl_sum = 0.0, thr_ul_sum = 0.0;
        float  rtt_sum = 0.0f, stall_sum = 0.0f, rlc_tx_sum = 0.0f;

        for (int i = 0; i < ntn_n; i++) {
            const Snapshot::NtnUe &n = ntn_ue[i];
            rtt_min = std::min(rtt_min, n.rtt_ms);
            rtt_max = std::max(rtt_max, n.rtt_ms);
            rtt_sum += n.rtt_ms;
            dop_max = std::max(dop_max, std::abs(n.doppler_hz));
            if (n.sr_grant_delay_ms > 0.0f) { sr_sum += n.sr_grant_delay_ms; sr_max = std::max(sr_max, n.sr_grant_delay_ms); sr_cnt++; }
            sinr_sum     += n.sinr_db;
            ta_val_sum   += n.ta_delay_us;
            ta_dr_sum    += n.ta_drift_us_s;
            backlog_sum  += n.backlog_kb;
            mcs_sum      += (float)n.mcs;
            thr_dl_sum   += n.dl_thr_mbps;
            thr_ul_sum   += n.ul_thr_mbps;
            stall_sum    += n.rlc_stall_rate;
            rlc_tx_sum   += n.rlc_tx_rate;
            j_sum   += n.dl_thr_mbps;
            j_sumsq += (double)n.dl_thr_mbps * (double)n.dl_thr_mbps;
            rlc_retx += n.rlc_retx_pkts;
            rlc_dd   += n.rlc_discard_pkts;
            rlc_ow   += n.rlc_ow_pkts;
            cnt++;
        }

        // RLC event rates need the previous cumulative snapshot
        Snapshot::NtnUe *prev_ue = st.s.ntn_ue;
        double prev_dt = -1.0;
        std::uint64_t p_retx = 0, p_dd = 0, p_ow = 0;
        for (int i = 0; i < st.s.ntn_n_ue; i++) {
            p_retx += prev_ue[i].rlc_retx_pkts;
            p_dd   += prev_ue[i].rlc_discard_pkts;
            p_ow   += prev_ue[i].rlc_ow_pkts;
        }
        if (st.s.ntn_n_ue > 0 && ntn_n > 0 && st.tr[0].prev_rlc_t_ms >= 0.0)
            prev_dt = now_ms - st.tr[0].prev_rlc_t_ms;
        if (prev_dt > 0.0) {
            ntn.rlc_retx_rate    = (float)((double)(rlc_retx - p_retx) / prev_dt * 1000.0);
            ntn.rlc_discard_rate = (float)((double)(rlc_dd   - p_dd)   / prev_dt * 1000.0);
            (void)rlc_ow; (void)p_ow;
        }
        if (ntn_n > 0) st.tr[0].prev_rlc_t_ms = now_ms;

        const double bw = g.bw_hz;
        // DL PRB utilization: prefer the per-beam load maintained by the DL
        // scheduler (always current); fall back to the per-slot PRB delta.
        float beam_load = 0.0f;
        for (int gnb = 0; gnb < num_gNBs; gnb++) {
            nr_mac_gnb_t *macb = model->gNBs[gnb] ? model->gNBs[gnb]->stack.mac : NULL;
            if (!macb) continue;
            const int nb = macb->beam_info.beams_per_period > 0
                               ? macb->beam_info.beams_per_period : 1;
            for (int b = 0; b < nb && b < MAX_NUM_BEAM_PERIODS; b++)
                beam_load = std::max(beam_load, macb->beam_dl_load[b]);
        }
        const float prb_from_delta = (float)((double)dl_pr / (dl_prb_total > 0 ? dl_prb_total : 1));
        ntn.prb_data_frac = std::max(beam_load, prb_from_delta);
        ntn.prb_free_frac = std::max(0.0f, 1.0f - ntn.prb_data_frac);
        ntn.se_dl = (float)(thr_dl_sum * 1e6 / (bw > 0.0 ? bw : 1.0));
        ntn.se_ul = (float)(thr_ul_sum * 1e6 / (bw > 0.0 ? bw : 1.0));
        ntn.jain  = (j_sumsq > 0.0 && ntn_n > 0)
                        ? (float)((j_sum * j_sum) / ((double)ntn_n * j_sumsq)) : 1.0f;
        ntn.diff_delay_ms  = (cnt > 0 && rtt_min <= rtt_max) ? (rtt_max - rtt_min) : 0.0f;
        ntn.min_rtt_ms     = (cnt > 0) ? rtt_min : 0.0f;
        ntn.max_rtt_ms     = rtt_max;
        ntn.doppler_max_hz = dop_max;
        ntn.k_offset       = (cnt > 0) ? ntn_ue[0].k_offset : 0;

        // ---- mean radio measurements over the connected UEs ----
        float rsrp_sum = 0.0f, rssi_sum = 0.0f, dop_dl_sum = 0.0f, dop_ul_sum = 0.0f;
        for (int i = 0; i < ntn_n; i++) {
            rsrp_sum   += ntn_ue[i].rsrp_dbm;
            rssi_sum   += ntn_ue[i].rssi_db;
            dop_dl_sum += ntn_ue[i].doppler_dl_hz;
            dop_ul_sum += ntn_ue[i].doppler_ul_hz;
        }
        ntn_rsrp_v  = (cnt > 0) ? rsrp_sum / cnt : 0.0f;
        ntn_rssi_v  = (cnt > 0) ? rssi_sum / cnt : 0.0f;
        ntn_dopdl_v = (cnt > 0) ? dop_dl_sum / cnt : 0.0f;
        ntn_dopul_v = (cnt > 0) ? dop_ul_sum / cnt : 0.0f;

        // ---- satellite ephemeris (first gNB) ----
        if (model->gNBs && model->gNBs[0]) {
            const nr_gnb_t &g0 = *model->gNBs[0];
            g.ntn.sat_x_km  = g0.x_ecef;
            g.ntn.sat_y_km  = g0.y_ecef;
            g.ntn.sat_z_km  = g0.z_ecef;
            g.ntn.sat_vx_kms = g0.vx_ecef;
            g.ntn.sat_vy_kms = g0.vy_ecef;
            g.ntn.sat_vz_kms = g0.vz_ecef;
            g.ntn.sat_radius_km = std::sqrt(g0.x_ecef * g0.x_ecef + g0.y_ecef * g0.y_ecef
                                            + g0.z_ecef * g0.z_ecef);
            g.ntn.sat_speed_ms = 1000.0 * std::sqrt(g0.vx_ecef * g0.vx_ecef + g0.vy_ecef * g0.vy_ecef
                                                    + g0.vz_ecef * g0.vz_ecef);
            g.ntn.sat_lat_deg = g0.latitude;
            g.ntn.sat_lon_deg = g0.longitude;
            g.ntn.sat_alt_km  = g0.altitude_km;
            g.ntn.orb_a_km    = g0.orbit.semi_major_axis;
            g.ntn.orb_ecc     = g0.orbit.eccentricity;
            g.ntn.orb_inc_deg = g0.orbit.inclination * 180.0 / M_PI;
            g.ntn.orb_raan_deg = g0.orbit.raan * 180.0 / M_PI;
            g.ntn.orb_argp_deg = g0.orbit.arg_perigee * 180.0 / M_PI;
            g.ntn.orb_epoch_s  = g0.orbit.epoch;
            g.ntn.orb_mean_motion = g0.orbit.mean_motion;
            g.ntn.sim_time_s  = model->elapsed_time_s;
            g.ntn.dynamic_delay = 0;
            for (int uu = 0; uu < num_ue_ch && !g.ntn.dynamic_delay; uu++) {
                if (model->channel && model->channel[0] && model->channel[0][uu].mac_link.dynamic)
                    g.ntn.dynamic_delay = 1;
            }
        }

        // per-slot averages used by the rings
        ntn_sr_avg = (sr_cnt > 0) ? sr_sum / sr_cnt : 0.0f;
        ntn_sr_max_v = sr_max;
        ntn_sinr_avg = (cnt > 0) ? sinr_sum / cnt : 0.0f;
        ntn_mcs_avg  = (cnt > 0) ? mcs_sum / cnt : 0.0f;
        ntn_ta_val   = (cnt > 0) ? ta_val_sum / cnt : 0.0f;
        ntn_ta_dr    = (cnt > 0) ? ta_dr_sum / cnt : 0.0f;
        ntn_backlog  = backlog_sum;
        ntn_rtt_v    = (cnt > 0) ? rtt_sum / cnt : 0.0f;
        ntn_stall_v  = stall_sum;
        ntn_rlc_tx_v = rlc_tx_sum;

        // copy per-UE NTN context into the snapshot
        g.ntn_n_ue = ntn_n;
        for (int i = 0; i < ntn_n; i++) g.ntn_ue[i] = ntn_ue[i];
    }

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

    // NTN rings (same slot sample index)
    g.ntn_sr_avg_ms[i]  = ntn_sr_avg;
    g.ntn_sr_max_ms[i]  = ntn_sr_max_v;
    g.ntn_sinr[i]       = ntn_sinr_avg;
    g.ntn_rsrp_dbm[i]   = ntn_rsrp_v;
    g.ntn_rssi_db[i]    = ntn_rssi_v;
    g.ntn_doppler_dl[i] = ntn_dopdl_v;
    g.ntn_doppler_ul[i] = ntn_dopul_v;
    g.ntn_alt_km[i]     = (float)g.ntn.sat_alt_km;

    float az_sum = 0.0f, el_sum = 0.0f;
    int angle_count = 0;
    for (int u = 0; u < g.ntn_n_ue && u < simstats::kMaxNtnUe; u++) {
        g.ntn_az[u][i] = g.ntn_ue[u].az_deg;
        g.ntn_el[u][i] = g.ntn_ue[u].el_deg;
        az_sum += g.ntn_ue[u].az_deg;
        el_sum += g.ntn_ue[u].el_deg;
        angle_count++;
    }
    g.ntn_az_avg[i] = angle_count > 0 ? az_sum / angle_count : 0.0f;
    g.ntn_el_avg[i] = angle_count > 0 ? el_sum / angle_count : 0.0f;
    g.ntn_mcs[i]        = ntn_mcs_avg;
    g.ntn_ta_val[i]     = ntn_ta_val;
    g.ntn_ta_drift[i]   = ntn_ta_dr;
    g.ntn_backlog_kb[i] = ntn_backlog;
    g.ntn_prb_data[i]   = g.ntn.prb_data_frac;
    g.ntn_prb_free[i]   = g.ntn.prb_free_frac;
    g.ntn_jain[i]       = g.ntn.jain;
    g.ntn_se[i]         = g.ntn.se_dl;
    g.ntn_stall[i]      = ntn_stall_v;
    g.ntn_diff_delay[i] = g.ntn.diff_delay_ms;
    g.ntn_rtt_ms[i]     = ntn_rtt_v;

    // Keep a readable one-sample-per-second history for the long NTN charts.
    const double sim_time_s = (double)model->tick * slot_s;
    if (st.ntn_history_last_s < 0.0 ||
        sim_time_s - st.ntn_history_last_s >= 1.0) {
        const int hi = st.ntn_history_idx;
        g.ntn_history_time_s[hi] = (float)sim_time_s;
        g.ntn_history_prop_ms[hi] = ntn_rtt_v * 0.5f;
        g.ntn_history_doppler_dl[hi] = ntn_dopdl_v;
        g.ntn_history_doppler_ul[hi] = ntn_dopul_v;
        CellHistorySample &ch = g.cell_history[hi];
        ch.time_s = sim_time_s;
        ch.dl_mbps = (float)dlM;
        ch.ul_mbps = (float)ulM;
        ch.bler_dl = g.cell_dl_tx ? (float)((double)g.cell_dl_retx / g.cell_dl_tx) : 0.0f;
        ch.bler_ul = g.cell_ul_tx ? (float)((double)g.cell_ul_retx / g.cell_ul_tx) : 0.0f;
        ch.prb_dl_fraction = pd;
        ch.prb_ul_fraction = pu;
        ch.se_dl_bps_hz = g.ntn.se_dl;
        ch.se_ul_bps_hz = g.ntn.se_ul;
        ch.jain_dl = g.ntn.jain;
        ch.rtt_ms = ntn_rtt_v;
        ch.min_rtt_ms = g.ntn.min_rtt_ms;
        ch.max_rtt_ms = g.ntn.max_rtt_ms;
        ch.sat_alt_km = (float)g.ntn.sat_alt_km;
        ch.rlc_retx_rate_pkts_s = g.ntn.rlc_retx_rate;
        ch.rlc_discard_rate_pkts_s = g.ntn.rlc_discard_rate;
        float az_hist = 0.0f, el_hist = 0.0f, delivery_hist = 0.0f, hol_hist = 0.0f;
        float tx_rate_hist = 0.0f, retx_rate_hist = 0.0f, discard_rate_hist = 0.0f, ow_rate_hist = 0.0f;
        float idle_hist = 0.0f;
        int hist_count = 0;
        for (int u = 0; u < ntn_n && u < kMaxHistoryUe; u++) {
            const Snapshot::NtnUe &n = ntn_ue[u];
            UeHistorySample &h = g.ue_history[hi][u];
            h.rnti = n.rnti;
            h.rtt_ms = n.rtt_ms;
            h.bler_dl = n.bler_dl;
            h.bler_ul = n.bler_ul;
            h.az_deg = n.az_deg;
            h.el_deg = n.el_deg;
            h.sat_alt_km = (float)g.ntn.sat_alt_km;
            h.dl_mbps = n.dl_thr_mbps;
            h.ul_mbps = n.ul_thr_mbps;
            h.sr_grant_delay_ms = n.sr_grant_delay_ms;
            h.sched_gap_ms = n.sched_gap_ms;
            h.delivery_delay_us = n.rlc_delivery_delay_us;
            h.hol_delay_us = n.rlc_hol_delay_us;
            h.window_idle_fraction = n.rlc_window_idle_fraction;
            h.rlc_tx_rate_pkts_s = n.rlc_tx_rate;
            h.rlc_retx_rate_pkts_s = n.rlc_retx_rate;
            h.rlc_discard_rate_pkts_s = n.rlc_discard_rate;
            h.rlc_ow_rate_pkts_s = n.rlc_ow_rate;
            h.rlc_retx_pkts = n.rlc_retx_pkts;
            h.rlc_discard_pkts = n.rlc_discard_pkts;
            h.rlc_ow_pkts = n.rlc_ow_pkts;
            h.rlc_txbuf_occ_bytes = n.rlc_txbuf_bytes;
            for (int d = 0; d < g.n_detail && d < kMaxUe; d++) {
                if (g.detail[d].rnti != n.rnti) continue;
                const MacRlcDetail &md = g.detail[d];
                h.rlc_txpdu_pkts = md.rlc_txpdu_pkts;
                h.rlc_txpdu_bytes = md.rlc_txpdu_bytes;
                h.rlc_txpdu_dd_pkts = md.rlc_txpdu_dd_pkts;
                h.rlc_txpdu_dd_bytes = md.rlc_txpdu_dd_bytes;
                h.rlc_txpdu_retx_bytes = md.rlc_txpdu_retx_bytes;
                h.rlc_txpdu_segmented = md.rlc_txpdu_segmented;
                h.rlc_txpdu_status_pkts = md.rlc_txpdu_status_pkts;
                h.rlc_txpdu_status_bytes = md.rlc_txpdu_status_bytes;
                h.rlc_txbuf_occ_bytes = md.rlc_txbuf_occ_bytes;
                h.rlc_rxbuf_occ_bytes = md.rlc_rxbuf_occ_bytes;
                h.rlc_rxpdu_pkts = md.rlc_rxpdu_pkts;
                h.rlc_rxpdu_bytes = md.rlc_rxpdu_bytes;
                h.rlc_rxpdu_dup_pkts = md.rlc_rxpdu_dup_pkts;
                h.rlc_rxpdu_dup_bytes = md.rlc_rxpdu_dup_bytes;
                h.rlc_rxpdu_dd_pkts = md.rlc_rxpdu_dd_pkts;
                h.rlc_rxpdu_dd_bytes = md.rlc_rxpdu_dd_bytes;
                h.rlc_rxpdu_ow_bytes = md.rlc_rxpdu_ow_bytes;
                h.rlc_rxpdu_status_pkts = md.rlc_rxpdu_status_pkts;
                h.rlc_rxpdu_status_bytes = md.rlc_rxpdu_status_bytes;
                h.rlc_txsdu_pkts = md.rlc_txsdu_pkts;
                h.rlc_txsdu_bytes = md.rlc_txsdu_bytes;
                h.rlc_rxsdu_pkts = md.rlc_rxsdu_pkts;
                h.rlc_rxsdu_bytes = md.rlc_rxsdu_bytes;
                h.rlc_rxsdu_dd_pkts = md.rlc_rxsdu_dd_pkts;
                h.rlc_rxsdu_dd_bytes = md.rlc_rxsdu_dd_bytes;
                break;
            }
            delivery_hist += h.delivery_delay_us;
            hol_hist += h.hol_delay_us;
            tx_rate_hist += h.rlc_tx_rate_pkts_s;
            retx_rate_hist += h.rlc_retx_rate_pkts_s;
            discard_rate_hist += h.rlc_discard_rate_pkts_s;
            ow_rate_hist += h.rlc_ow_rate_pkts_s;
            idle_hist += h.window_idle_fraction;
            az_hist += h.az_deg;
            el_hist += h.el_deg;
            hist_count++;
        }
        g.ue_history_n[hi] = (std::uint8_t)hist_count;
        if (hist_count > 0) {
            ch.az_deg = az_hist / hist_count;
            ch.el_deg = el_hist / hist_count;
            ch.delivery_delay_us = delivery_hist / hist_count;
            ch.hol_delay_us = hol_hist / hist_count;
            ch.rlc_tx_rate_pkts_s = tx_rate_hist;
            ch.rlc_retx_rate_pkts_s = retx_rate_hist;
            ch.rlc_discard_rate_pkts_s = discard_rate_hist;
            ch.rlc_ow_rate_pkts_s = ow_rate_hist;
            ch.window_idle_fraction = idle_hist / hist_count;
        }
        st.ntn_history_idx = (st.ntn_history_idx + 1) % kMaxNtnHistory;
        g.ntn_history_head = st.ntn_history_idx;
        if (g.ntn_history_n < kMaxNtnHistory) g.ntn_history_n++;
        g.history_head = st.ntn_history_idx;
        g.history_n = g.ntn_history_n;
        st.ntn_history_last_s = sim_time_s;
    }

    st.idx = (st.idx + 1) % kMaxSamples;
    g.head = st.idx;                       // expose ring read cursor to the GUI
    if (g.n < kMaxSamples) g.n++;



    if (dlM > g.peak_dl_mbps) g.peak_dl_mbps = dlM;
    if (ulM > g.peak_ul_mbps) g.peak_ul_mbps = ulM;

    // ---------- periodic console dump (matches the requested format) ----------
    // Use simulation time so the interval stays stable across numerologies.
    static const double STATS_PRINT_PERIOD_S = 1.0;
    static long last_print_bucket_ = 0;  // skips the near-empty pre-connection dump

    const long bucket = (long)((double)g.ticks * slot_s / STATS_PRINT_PERIOD_S);
    if (bucket > last_print_bucket_) {
        last_print_bucket_ = bucket;

        const double elapsed_s = (double)g.ticks * slot_s;

        const double bw = g.bw_hz > 0.0 ? g.bw_hz : 1.0;
        const double dl_bl = g.cell_dl_tx ? (double)g.cell_dl_retx / g.cell_dl_tx : 0.0;
        const double ul_bl = g.cell_ul_tx ? (double)g.cell_ul_retx / g.cell_ul_tx : 0.0;
        const double cell_dl_bps = (g.dl_bits * (1.0 - dl_bl)) / elapsed_s;
        const double cell_ul_bps = (g.ul_bits * (1.0 - ul_bl)) / elapsed_s;

        const int nrows = (int)std::min<int>(g.n_ue, simstats::kMaxNtnUe);

        std::printf("\n===== [Per-UE: link, channel, MCS & throughput]  t=%u slots (%.3f s sim) =====\n",
                    (unsigned)g.ticks, elapsed_s);
        std::printf("+------+------+--------+---------+---------+--------+-----------+-----------+-------+-------+---------+---------+-----------+-----------+\n");
        std::printf("| UE   | elev | dist   | one-way | RTT     | SINR   | chBLER DL | chBLER UL | MCS D | MCS U |  TP DL  |  TP UL  | measBLER D| measBLER U|\n");
        std::printf("|      | deg  | km     | ms      | ms      | dB     |           |           |       |       |  Mbps   |  Mbps   |           |           |\n");
        std::printf("+------+------+--------+---------+---------+--------+-----------+-----------+-------+-------+---------+---------+-----------+-----------+\n");
        for (int i = 0; i < nrows; i++) {
            const UeConsoleRow &row = rows[i];
            const UePerf &u = g.ue[i];
            const double dl_meas_bl = u.dl_tx ? (double)u.dl_retx / u.dl_tx : 0.0;
            const double ul_meas_bl = u.ul_tx ? (double)u.ul_retx / u.ul_tx : 0.0;
            if (!row.used)
                continue;
            std::printf("| %04x | %4.1f | %6.0f | %7.2f | %7.2f | %6.1f | %9.3f | %9.3f | %5d | %5d | %7.2f | %7.2f | %9.3f | %9.3f |\n",
                        row.rnti, row.el_deg, row.dist_km, row.oneway_ms, row.rtt_ms,
                        row.sinr_db, row.ch_bler_dl, row.ch_bler_ul,
                        row.mcs_dl, row.mcs_ul,
                        row.thr_dl_mbps, row.thr_ul_mbps, dl_meas_bl, ul_meas_bl);
        }
        std::printf("+------+------+--------+---------+---------+--------+-----------+-----------+-------+-------+---------+---------+-----------+-----------+\n");

        // Cell-level aggregates that were previously printed as the "[Stats]" blob.
        std::printf("  Peak DL: %.2f Mbps | Peak UL: %.2f Mbps\n",
                    g.peak_dl_mbps, g.peak_ul_mbps);
        std::printf("  Achieved cell DL: %.2f Mbps (SE %.2f bps/Hz) | Achieved cell UL: %.2f Mbps (SE %.2f bps/Hz)\n",
                    cell_dl_bps / 1e6, cell_dl_bps / bw, cell_ul_bps / 1e6, cell_ul_bps / bw);
        std::printf("  Avg DL Mbps per UE:");
        for (int i = 0; i < nrows; i++) {
            const UePerf &u = g.ue[i];
            double bl = u.dl_tx ? (double)u.dl_retx / u.dl_tx : 0.0;
            std::printf(" %6.2f", (u.dl_bits * (1.0 - bl)) / elapsed_s / 1e6);
        }
        std::printf("\n  Avg UL Mbps per UE:");
        for (int i = 0; i < nrows; i++) {
            const UePerf &u = g.ue[i];
            double bl = u.ul_tx ? (double)u.ul_retx / u.ul_tx : 0.0;
            std::printf(" %6.2f", (u.ul_bits * (1.0 - bl)) / elapsed_s / 1e6);
        }
        std::printf("\n  SDU DL per UE:");
        for (int i = 0; i < nrows; i++)
            std::printf(" %6u", rows[i].sdu_dl_pkts);
        std::printf("\n  Goodput DL per UE (Mbps):");
        for (int i = 0; i < nrows; i++)
            std::printf(" %6.2f", rows[i].sdu_dl_bytes * 8.0 / elapsed_s / 1e6);
        std::printf("\n  DL BLER per UE:");
        for (int i = 0; i < nrows; i++) {
            const UePerf &u = g.ue[i];
            std::printf(" %6.3f", u.dl_tx ? (double)u.dl_retx / u.dl_tx : 0.0);
        }
        std::printf("   UL BLER per UE:");
        for (int i = 0; i < nrows; i++) {
            const UePerf &u = g.ue[i];
            std::printf(" %6.3f", u.ul_tx ? (double)u.ul_retx / u.ul_tx : 0.0);
        }
        std::printf("\n\n");
    }
}

}  // namespace (anonymous)

// Public entry. void* to keep the GUI-facing statistics_types.h free of
// simulator type dependencies.
//
// Called from the dedicated stats thread (SimulationController::statsThread),
// NOT from the tick thread any more. Consistency model:
//  - all structural gNB-MAC changes (UE add/remove, delete_nr_ue_data(), RLF
//    release, RA transitions) happen under the gNB `sched_lock`, so we take
//    every gNB's sched_lock for the duration of the traversal and never see a
//    half-destroyed UE context;
//  - per-UE/per-RB *counter* reads outside the gNB tick are plain integer
//    loads and may tear cosmetically, but nothing they point to is freed
//    during the run (UE-side MAC/RLC live until nr_model_deinit()), so no
//    lock is needed on the tick hot path.
void collect(void *pmodel) {
    nr_model_t *model = (nr_model_t *)pmodel;
    if (!model)
        return;

    // Freeze gNB MAC structure: block the (rare) RLF/attach structural
    // mutation while we walk UE lists. Counter-only mutations still proceed
    // inside the tick thread where the lock is already held.
    int locked = 0;
    for (int g = 0; g < model->cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        if (gNB && gNB->stack.mac) {
            pthread_mutex_lock(&((nr_mac_gnb_t *)gNB->stack.mac)->sched_lock);
            locked++;
        }
    }

    collect_impl(model);

    for (int g = 0; g < model->cfg->num_gNBs; g++) {
        nr_gnb_t *gNB = model->gNBs[g];
        if (gNB && gNB->stack.mac)
            pthread_mutex_unlock(&((nr_mac_gnb_t *)gNB->stack.mac)->sched_lock);
    }
    (void)locked;
}

void getSnapshotInto(Snapshot &out) {
    Storage &st = store();
    std::lock_guard<std::mutex> lk(st.m);
    out = st.s;
}

Snapshot getSnapshot() {
    Snapshot out;
    getSnapshotInto(out);
    return out;
}


}  // namespace simstats