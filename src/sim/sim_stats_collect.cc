// sim_stats_collect.cc
// Extracts cell / per-UE statistics from the gNB MAC scheduler right after each
// slot and stores a thread-safe snapshot for the GUI "Statistics" tab.
// Throughput is derived from the scheduled TBS bytes and the *slot* time
// (simulation time), not wall-clock.

#include <cstdio>
#include <cstring>
#include <mutex>
#include <cmath>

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

    // --- NTN per-UE collection buffers ---
    Snapshot::NtnUe ntn_ue[simstats::kMaxNtnUe];
    int ntn_n = 0;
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

                // ---- deep MAC + RLC dump for the CSV export ---- //
                simstats::MacRlcDetail &d = g.detail[n_ue];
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
                    const double instDlBps = (double)stats.dl.current_bytes * 8.0 / slot_s;
                    const double instUlBps = (double)stats.ul.current_bytes * 8.0 / slot_s;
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
                        dd.rlc_rxsdu_pkts      += s_.rxsdu_pkts;
                        dd.rlc_rxsdu_bytes     += s_.rxsdu_bytes;
                        dd.rlc_rxsdu_dd_pkts   += s_.rxsdu_dd_pkts;
                        dd.rlc_rxsdu_dd_bytes  += s_.rxsdu_dd_bytes;
                    };
                    for (int s_ = 0; s_ < MAX_SRBS_PER_INST; s_++)
                        add(d, UE->rlc_inst->srb[s_]);
                    for (int j = 0; j < MAX_DRBS_PER_INST; j++)
                        add(d, UE->rlc_inst->drb[j]);
                }
            }

            // ---------------------------------------------------------------
            // NTN per-UE context (PHY / TA / HARQ / scheduler / RLC)
            // ---------------------------------------------------------------
            if (ntn_n < simstats::kMaxNtnUe) {
                Snapshot::NtnUe &n = ntn_ue[ntn_n];
                const int t = (UE->uid >= 0 && UE->uid < simstats::kMaxNtnUe) ? (int)UE->uid : -1;

                n.rnti = UE->rnti;
                n.active = true;

                // ---- PHY: SINR / BLER (live) ----
                // The PUSCH counter is not the NTN link SINR and can be stale
                // in MAC mode. Use the same link-budget calculation as model.c.
                n.sinr_db  = sc.pusch_snrx10 / 10.0f;
                n.bler_dl  = sc.dl_bler_stats.bler;
                n.bler_ul  = sc.ul_bler_stats.bler;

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
                                    UE->uid >= 0 && UE->uid < num_ue_ch)
                                       ? &model->channel[gn][UE->uid] : NULL;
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
                        // Convert the link-budget result to a stable signal
                        // power estimate; cumul_rsrp is a raw PHY accumulator.
                        n.rsrp_dbm = (float)(link_sinr + ch->sinr_cache.n0_dbm
                                             + NR_CHANNEL_NF_DB + NR_CHANNEL_I_DB);
                        n.rssi_db = n.rsrp_dbm;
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
                        } else if (UE->uid >= 0 && UE->uid < num_ue_ch && model->cfg->UEs) {
                            ue_lat = model->cfg->UEs[UE->uid].latitude;
                            ue_lon = model->cfg->UEs[UE->uid].longitude;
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
                        } else if (UE->uid >= 0 && UE->uid < num_ue_ch && model->cfg->UEs) {
                            ue_lat = model->cfg->UEs[UE->uid].latitude;
                            ue_lon = model->cfg->UEs[UE->uid].longitude;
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
                    const double fc_dl = ch->dl.p.carrier_freq_hz > 0.0
                                             ? ch->dl.p.carrier_freq_hz : 2.0e9;
                    const double fc_ul = ch->ul.p.carrier_freq_hz > 0.0
                                             ? ch->ul.p.carrier_freq_hz : fc_dl;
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
                std::uint64_t retx = 0, ddp = 0, ow = 0, txpdu = 0;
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
                    }
                }
                n.rlc_retx_pkts    = retx;
                n.rlc_discard_pkts = ddp;
                n.rlc_ow_pkts      = ow;
                n.rlc_txbuf_bytes  = txb;
                if (t >= 0) {
                    Storage::NtnTrack &trk = st.tr[t];
                    if (trk.prev_rlc2_t_ms >= 0.0 && txpdu >= trk.prev_txpdu) {
                        const double dts = (now_ms - trk.prev_rlc2_t_ms) / 1000.0;
                        if (dts > 0.0) {
                            n.rlc_tx_rate    = (float)((double)(txpdu - trk.prev_txpdu) / dts);
                            const std::uint64_t dow = (ow >= trk.prev_ow) ? ow - trk.prev_ow : 0;
                            const std::uint64_t ddd = (ddp >= trk.prev_rlc_dd) ? ddp - trk.prev_rlc_dd : 0;
                            n.rlc_stall_rate = (float)((double)(dow + ddd) / dts);
                        }
                    }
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
        st.ntn_history_idx = (st.ntn_history_idx + 1) % kMaxNtnHistory;
        g.ntn_history_head = st.ntn_history_idx;
        if (g.ntn_history_n < kMaxNtnHistory) g.ntn_history_n++;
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