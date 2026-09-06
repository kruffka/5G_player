#include "imgui.h"
#include <vector>
#include <string>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <fstream>
#include <ctime>
#include "statistics.h"
#include "statistics_types.h"

// ---------------------------------------------------------------------------
// Statistics tab: draws cell / per-UE metrics computed from the MAC scheduler
// counters. Snapshot is produced each simulation tick by sim_stats_collect.cc.
//
// Charts are custom-drawn with ImDrawList (no PlotLines) so every series has
// its own colour + a legend, and the hover shows a modern *delayed* in-plot
// tooltip instead of the PlotLines text that used to flash full-screen while
// the mouse moved over the tab.
// ---------------------------------------------------------------------------

namespace {

using simstats::kMaxSamples;
using simstats::kMaxUe;
using simstats::Snapshot;
using simstats::UePerf;
using simstats::MacRlcDetail;

// ---- palette ---------------------------------------------------------------
static ImVec4 col(float r, float g, float b, float a = 1.0f) { return ImVec4(r, g, b, a); }
static ImU32  cn(const ImVec4& c) { return ImGui::ColorConvertFloat4ToU32(c); }

static const ImVec4 kDl   = col(0.33f, 0.61f, 0.97f);   // Downlink - blue
static const ImVec4 kUl   = col(0.34f, 0.92f, 0.56f);   // Uplink   - green
static const ImVec4 kPrbD = col(1.00f, 0.71f, 0.28f);   // PRB DL   - amber
static const ImVec4 kPrbU = col(0.74f, 0.54f, 0.96f);   // PRB UL   - violet
static const ImVec4 kGrey = col(0.55f, 0.58f, 0.63f);

static const ImVec4 kPlotBg   = col(0.09f, 0.10f, 0.13f, 0.65f);
static const ImVec4 kPlotEdge = col(0.48f, 0.52f, 0.58f, 0.45f);
static const ImVec4 kGrid     = col(0.32f, 0.35f, 0.42f, 0.30f);
static const ImVec4 kRed      = col(1.00f, 0.40f, 0.42f);
static const ImVec4 kAmber    = col(1.00f, 0.82f, 0.35f);
static const ImVec4 kWhite    = col(1.00f, 1.00f, 1.00f, 0.6f);

// ---- helpers ---------------------------------------------------------------
static double jainIndex(const std::vector<double>& x) {
    const int n = (int)x.size();
    if (n <= 1) return 1.0;
    double sum = 0.0, sumsq = 0.0;
    for (int i = 0; i < n; i++) { sum += x[i]; sumsq += x[i] * x[i]; }
    if (sumsq <= 0.0) return 0.0;
    return (sum * sum) / ((double)n * sumsq);
}

static ImVec4 blerToColor(double bl) {
    if (bl >= 0.08) return kRed;
    if (bl >= 0.02) return kAmber;
    return kUl;
}

static ImVec4 utilToColor(double u) {
    if (u >= 0.90) return col(0.95f, 0.30f, 0.32f);
    if (u >= 0.60) return kAmber;
    return kUl;
}

static inline void fmtValue(char* buf, size_t n, double v, bool percent) {
    if (percent) snprintf(buf, n, "%.1f%%", v * 100.0);
    else         snprintf(buf, n, "%.2f", v);
}

// ---------------------------------------------------------------------------
// Multi-series rolling-ring chart drawn with ImDrawList.
// ---------------------------------------------------------------------------
struct SeriesDef {
    const char* label;
    ImVec4      color;
    const float* data;   // ring array of length kMaxSamples
};

struct HoverState {          // per-chart, persisted across frames
    const void* owner = nullptr;
    int   idx   = -1;
    float hold  = 0.0f;
    bool  shown = false;
};

static void drawRollingChart(const void* ownerId,
                             const char* title,
                             const std::vector<SeriesDef>& series,
                             int count, int head,     // ring read cursor
                             bool percent, float ymax,
                             float plotHeight,
                             HoverState& hs)
{
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImGuiIO& io    = ImGui::GetIO();

    const float avail = ImGui::GetContentRegionAvail().x;

    // ---- title + hint (own line) ----
    ImGui::TextUnformatted(title);
    ImGui::SameLine();
    ImGui::TextColored(kGrey, "   hover for values");
    ImGui::Spacing();                       // plot goes on its own line below

    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 size(avail, plotHeight);
    const float padL = 8.0f, padR = 8.0f, padT = 22.0f, padB = 16.0f;
    const float innerW = size.x - padL - padR;
    const float innerH = size.y - padT - padB;

    const int n = count < 1 ? 0 : (count > kMaxSamples ? kMaxSamples : count);
    const int last = n > 0 ? n - 1 : 0;
    const float ymin = 0.0f;
    float ytop = ymax; if (ytop <= ymin) ytop = ymin + 1.0f;

    const float x0 = origin.x, y0 = origin.y;
    const float x1 = origin.x + size.x, y1 = origin.y + size.y;

    auto y2px = [&](float v){ return y0 + padT + innerH * (1.0f - (v - ymin) / (ytop - ymin)); };
    auto x2px = [&](int k){ return x0 + padL + (n > 1 ? (innerW * (float)k / (float)(n - 1)) : 0.0f); };

    // ---- background ----
    dl->AddRectFilled(origin, ImVec2(x1, y1), cn(kPlotBg), 8.0f);
    dl->AddRect(origin, ImVec2(x1, y1), cn(kPlotEdge), 8.0f, 0, 1.0f);

    // ---- grid + axis labels ----
    const int rows = 4;
    for (int r = 0; r <= rows; r++) {
        const float fy = (float)r / (float)rows;
        const float dy = y0 + padT + innerH * fy;       // fy=0 -> top (ymax)
        const float val = ytop - fy * (ytop - ymin);
        dl->AddLine(ImVec2(x0 + 4.0f, dy), ImVec2(x1 - 4.0f, dy), cn(kGrid), 1.0f);
        char lb[24]; fmtValue(lb, sizeof(lb), val, percent);
        dl->AddText(ImVec2(x0 + padL, dy - ImGui::GetFontSize() - 1.0f), cn(kGrey), lb);
    }

    // ---- series: area fill for first, then coloured lines ----
    if (n > 0) {
        const SeriesDef& f = series[0];
        {
            std::vector<ImVec2> pts; pts.reserve(n + 2);
            pts.emplace_back(x2px(0), y2px(ymin));
            for (int k = 0; k < n; k++)
                pts.emplace_back(x2px(k), y2px(f.data[(head + k) % kMaxSamples]));
            pts.emplace_back(x2px(last), y2px(ymin));
            ImU32 fcol = (cn(f.color) & 0x00FFFFFFu) | 0x1F000000u;   // ~12% alpha
            dl->AddConvexPolyFilled(pts.data(), (int)pts.size(), fcol);
        }
        for (size_t si = 0; si < series.size(); si++) {
            const SeriesDef& s = series[si];
            std::vector<ImVec2> pts; pts.reserve(n);
            for (int k = 0; k < n; k++)
                pts.emplace_back(x2px(k), y2px(s.data[(head + k) % kMaxSamples]));
            dl->AddPolyline(pts.data(), (int)pts.size(), cn(s.color), 0, 1.8f);
        }
    }

    // ---- legend (coloured swatches + labels, top-right inside the plot) ----
    {
        const float sw = 11.0f, gap = 7.0f;
        float lx = x1 - padR;
        // measure total then right-align
        float total = 0.0f;
        for (const auto& s : series)
            total += ImGui::CalcTextSize(s.label).x + sw + gap;
        lx = x1 - padR - (total - gap);
        const float ly = y0 + 5.0f;
        for (const auto& s : series) {
            dl->AddRectFilled(ImVec2(lx, ly + 2.0f), ImVec2(lx + sw, ly + 2.0f + sw), cn(s.color), 3.0f);
            lx += sw + gap;
            dl->AddText(ImVec2(lx, ly), cn(s.color), s.label);
            lx += ImGui::CalcTextSize(s.label).x + 8.0f;
        }
    }

    // ---- hover: crosshair + delayed in-plot tooltip ----
    const ImVec2 mp = ImGui::GetMousePos();
    const bool inside = n > 0 &&
        mp.x >= x0 && mp.x < x1 &&
        mp.y >= y0 && mp.y <= y1;

    int idx = -1;
    if (inside && n > 1) {
        idx = (int)floorf((mp.x - (x0 + padL)) / (innerW / (float)(n - 1)));
        idx = idx < 0 ? 0 : (idx > last ? last : idx);
    }

    if (hs.owner != ownerId) { hs.owner = ownerId; hs.idx = -1; hs.hold = 0.0f; hs.shown = false; }

    if (idx >= 0) {
        if (hs.idx != idx) { hs.idx = idx; hs.hold = 0.0f; hs.shown = false; }
        hs.hold += io.DeltaTime;
        const float hx = x2px(idx);

        // crosshair line
        dl->AddLine(ImVec2(hx, y0 + 6.0f), ImVec2(hx, y1 - 6.0f), cn(kWhite), 1.0f);

        // dots on every series
        for (const auto& s : series) {
            const float v = s.data[(head + idx) % kMaxSamples];
            const ImVec2 ctr(hx, y2px(v));
            dl->AddCircleFilled(ctr, 3.0f, cn(s.color), 12);
            dl->AddCircle(ctr, 5.0f, cn(col(1.0f, 1.0f, 1.0f, 0.85f)), 12, 1.0f);
        }

        // tooltip only after the mouse rests -> no flicker
        if (hs.hold > 0.30f) {
            std::vector<std::string> lines; lines.reserve(series.size());
            float maxW = 0.0f;
            for (const auto& s : series) {
                const float v = s.data[(head + idx) % kMaxSamples];
                char vb[64]; fmtValue(vb, sizeof(vb), v, percent);
                std::string ln = std::string(s.label) + "  " + vb;
                maxW = std::max(maxW, ImGui::CalcTextSize(ln.c_str()).x);
                lines.push_back(ln);
            }
            const float lineH = ImGui::GetFontSize() + 2.0f;
            const float sw = 9.0f, textGap = 11.0f, pad = 6.0f;
            const float tpW = maxW + sw + textGap + pad * 2.0f + 4.0f;
            const float tpH = lineH * (float)lines.size() + pad * 2.0f;
            const bool left = idx >= n / 2;
            const float hxr = x2px(idx);
            float tpx = left ? (hxr - tpW - 8.0f) : (hxr + 8.0f);
            tpx = std::min(std::max(tpx, x0 + 2.0f), x1 - tpW - 2.0f);
            const float tpy = y0 + padT + 2.0f;

            dl->AddRectFilled(ImVec2(tpx, tpy), ImVec2(tpx + tpW, tpy + tpH),
                              cn(col(0.06f, 0.07f, 0.09f, 0.96f)), 5.0f);
            dl->AddRect(ImVec2(tpx, tpy), ImVec2(tpx + tpW, tpy + tpH),
                        cn(col(0.60f, 0.66f, 0.76f, 0.5f)), 5.0f, 0, 1.0f);
            float ty = tpy + pad;
            for (size_t li = 0; li < lines.size(); li++) {
                float sx = tpx + pad;
                dl->AddRectFilled(ImVec2(sx, ty + lineH - ImGui::GetFontSize() + 2.0f),
                                  ImVec2(sx + sw, ty + 3.0f + lineH - 2.0f), cn(series[li].color), 2.0f);
                sx += sw + textGap;
                dl->AddText(ImVec2(sx, ty), cn(col(0.95f, 0.96f, 1.0f)), lines[li].c_str());
                ty += lineH;
            }
        }
    } else {
        hs.hold = 0.0f; hs.idx = -1; hs.shown = false;
    }

    ImGui::SetCursorPosY(ImGui::GetCursorPosY() + size.y + 6.0f);
}

// One direction summary block (colour-coded header values).
static void drawDirectionSummary(const char* dirLabel, const ImVec4& c,
                                 double peak, double cellBps, double bw) {
    const double se = cellBps / bw;
    ImGui::TextColored(c, "%s", dirLabel);
    ImGui::SameLine();
    ImGui::Text("  peak %.2f Mbps   |   cell %.2f Mbps   |   SE %.2f bps/Hz",
                peak, cellBps / 1e6, se);
}

// ---------------------------------------------------------------------------
// CSV export: dumps the whole cell summary + every per-UE MAC / RLC counter
// into two comma separated files (Excel friendly):
//   <dir>/stats_export_<ts>_summary.csv   - cell-wide KPIs
//   <dir>/stats_export_<ts>_per_ue.csv    - one row per UE (all MAC + RLC)
// Returns true on success; on success `*outPathA` / `*outPathB` receive the
// full paths that were written (so the GUI can tell the user where they went).
// ---------------------------------------------------------------------------
static double blerFromRounds(const std::uint64_t r[8]);
static double jainFromDetail(const Snapshot& s);
static void liveCellMetrics(const Snapshot& s,
                            double* dlBpsOut, double* ulBpsOut,
                            double* dlBlerOut, double* ulBlerOut);
static void writeSummaryCsv(const Snapshot& s, const std::string& path) {
    std::ofstream f(path);
    if (!f.is_open()) return;

    const double elapsed = (s.ticks > 0) ? (double)s.ticks * s.slot_seconds : 0.0;
    const double bw = s.bw_hz > 0.0 ? s.bw_hz : 1.0;
    const double dlBler = s.cell_dl_tx ? (double)s.cell_dl_retx / s.cell_dl_tx : 0.0;
    const double ulBler = s.cell_ul_tx ? (double)s.cell_ul_retx / s.cell_ul_tx : 0.0;
    const double dlBps  = (s.dl_bits * (1.0 - dlBler)) / (elapsed > 0.0 ? elapsed : 1.0);
    const double ulBps  = (s.ul_bits * (1.0 - ulBler)) / (elapsed > 0.0 ? elapsed : 1.0);
    const double dlUtil = (s.dl_prb_total > 0) ? (double)s.dl_prb_used / ((double)s.ticks * s.dl_prb_total) : 0.0;
    const double ulUtil = (s.ul_prb_total > 0) ? (double)s.ul_prb_used / ((double)s.ticks * s.ul_prb_total) : 0.0;

    auto kv = [&f](const char* k, double v) {
        char b[64]; std::snprintf(b, sizeof(b), "%.6f", v);
        f << k << ',' << b << '\n';
    };

    f << "metric,value\n";
    kv("slots", (double)s.ticks);
    kv("sim_time_s", elapsed);
    kv("slot_s", s.slot_seconds);
    kv("bw_hz", s.bw_hz);
    kv("dl_prb_total", (double)s.dl_prb_total);
    kv("ul_prb_total", (double)s.ul_prb_total);
    f << "n_ue," << s.n_ue << '\n';
    kv("dl_bits_total", s.dl_bits);
    kv("ul_bits_total", s.ul_bits);
    f << "dl_prb_used," << s.dl_prb_used << '\n';
    f << "ul_prb_used," << s.ul_prb_used << '\n';
    f << "cell_dl_tx," << s.cell_dl_tx << '\n';
    f << "cell_dl_retx," << s.cell_dl_retx << '\n';
    f << "cell_ul_tx," << s.cell_ul_tx << '\n';
        f << "cell_ul_retx," << s.cell_ul_retx << '\n';
    f << "cell_rlf_events," << s.cell_rlf_events << '\n';
    kv("cell_dl_bler", dlBler);
    kv("cell_ul_bler", ulBler);
    kv("cell_dl_mbps", dlBps / 1e6);
    kv("cell_ul_mbps", ulBps / 1e6);
    kv("peak_dl_mbps", s.peak_dl_mbps);
    kv("peak_ul_mbps", s.peak_ul_mbps);
    kv("cell_dl_se_bps_hz", bw > 0.0 ? dlBps / bw : 0.0);
    kv("cell_ul_se_bps_hz", bw > 0.0 ? ulBps / bw : 0.0);
    kv("dl_prb_util", dlUtil);
    kv("ul_prb_util", ulUtil);
    kv("jain_fairness_dl", jainFromDetail(s));

    // "Current" (live) values straight from the scheduler EWMA state
    double lDlBps = 0.0, lUlBps = 0.0, lDlBler = 0.0, lUlBler = 0.0;
    liveCellMetrics(s, &lDlBps, &lUlBps, &lDlBler, &lUlBler);
    kv("cell_dl_mbps_current", lDlBps / 1e6);
    kv("cell_ul_mbps_current", lUlBps / 1e6);
    kv("cell_dl_bler_current", lDlBler);
    kv("cell_ul_bler_current", lUlBler);
}

// Jain fairness index over the per-UE effective DL throughput (zero-load UEs are
// skipped so the metric matches the on-screen tab).
static double jainFromDetail(const Snapshot& s) {
    double sum = 0.0, sumsq = 0.0; int jn = 0;
    const double elapsed = (s.ticks > 0) ? (double)s.ticks * s.slot_seconds : 0.0;
    for (int i = 0; i < s.n_detail && i < kMaxUe; i++) {
        const MacRlcDetail &d = s.detail[i];
        if (d.dl_total_bits <= 0) continue;                 // idle UE
        const double bler = blerFromRounds(d.dl_rounds);
        const double eff  = (d.dl_total_bits * (1.0 - bler)) / (elapsed > 0.0 ? elapsed : 1.0);
        sum += eff; sumsq += eff * eff; jn++;
    }
    return (jn > 1 && sumsq > 0.0) ? (sum * sum) / ((double)jn * sumsq) : 1.0;
}

static double blerFromRounds(const std::uint64_t r[8]) {
    std::uint64_t tot = 0, retx = 0;
    for (int i = 0; i < 8; i++) tot += r[i];
    for (int i = 1; i < 8; i++) retx += r[i];
    return (tot > 0) ? (double)retx / (double)tot : 0.0;
}

// "Current" cell metrics from the scheduler EWMA state (bytes/slot -> bps) and
// the live per-UE BLER estimates. Returns cell totals for throughput and the
// mean per-UE BLER over UEs that report a non-zero estimate.
static void liveCellMetrics(const Snapshot& s,
                            double* dlBpsOut, double* ulBpsOut,
                            double* dlBlerOut, double* ulBlerOut) {
    const int nd = (s.n_detail < kMaxUe) ? s.n_detail : kMaxUe;
    double dlBps = 0.0, ulBps = 0.0, dlBl = 0.0, ulBl = 0.0;
    int nDl = 0, nUl = 0;
    for (int i = 0; i < nd; i++) {
        const MacRlcDetail &d = s.detail[i];
        dlBps += d.dl_bps_live;
        ulBps += d.ul_bps_live;
        if (d.dl_bler > 0.0f) { dlBl += d.dl_bler; nDl++; }
        if (d.ul_bler > 0.0f) { ulBl += d.ul_bler; nUl++; }
    }
    *dlBpsOut = dlBps; *ulBpsOut = ulBps;
    *dlBlerOut = (nDl > 0) ? dlBl / nDl : 0.0;
    *ulBlerOut = (nUl > 0) ? ulBl / nUl : 0.0;
}
// One CSV row per UE with every MAC + RLC counter we can gather.
static void writePerUeCsv(const Snapshot& s, const std::string& path) {
    std::ofstream f(path);
    if (!f.is_open()) return;

    f << "RNTI,Dl_total_bits,Dl_sdu_bytes,"
         "Dl_hq0,Dl_hq1,Dl_hq2,Dl_hq3,Dl_hq4,Dl_hq5,Dl_hq6,Dl_hq7,"
         "Dl_errors,Dl_total_rbs,Dl_retx_rbs,Dl_mac_sdu,Dl_last_mcs,Dl_last_rb,Dl_bler,"
         "Ul_total_bits,Ul_sdu_bytes,"
         "Ul_hq0,Ul_hq1,Ul_hq2,Ul_hq3,Ul_hq4,Ul_hq5,Ul_hq6,Ul_hq7,"
         "Ul_errors,Ul_total_rbs,Ul_retx_rbs,Ul_mac_sdu,Ul_last_mcs,Ul_bler,"
         "ulsch_dtx,pucch0_dtx,cumul_rsrp,num_rsrp_meas,pusch_sinr_db,delta_mcs,nprb,"
         "dl_thr_mbps,ul_thr_mbps,srs_stats,"
         "rlc_entities,"
         "txpdu_wt_ms,window_stall_ms,t_poll_retransmit_expiries,rlf_events,txsdu_avg_time_to_tx_us,txsdu_wt_us,"
         "txpdu_pkts,txpdu_bytes,txpdu_dd_pkts,txpdu_dd_bytes,txpdu_retx_pkts,txpdu_retx_bytes,"
         "txpdu_segmented,txpdu_status_pkts,txpdu_status_bytes,txbuf_occ_bytes,txbuf_occ_pkts,"
         "rxpdu_pkts,rxpdu_bytes,rxpdu_dup_pkts,rxpdu_dup_bytes,rxpdu_dd_pkts,rxpdu_dd_bytes,"
         "rxpdu_ow_pkts,rxpdu_ow_bytes,rxpdu_status_pkts,rxpdu_status_bytes,rxbuf_occ_bytes,rxbuf_occ_pkts,"
         "txsdu_pkts,txsdu_bytes,rxsdu_pkts,rxsdu_bytes,rxsdu_dd_pkts,rxsdu_dd_bytes\n";

    for (int i = 0; i < s.n_detail && i < kMaxUe; i++) {
        const MacRlcDetail &d = s.detail[i];
        char rnti[16];
        std::snprintf(rnti, sizeof(rnti), "0x%04X", d.rnti);

        // escape srs_stats (may contain text) into a quoted CSV cell
        std::string srs(d.srs_stats, strnlen(d.srs_stats, sizeof(d.srs_stats)));
        for (char &c : srs) if (c == '"' || c == ',') c = '_';

        f << rnti << ','
          << d.dl_total_bits << ',' << d.dl_sdu_bytes << ','
          << d.dl_rounds[0] << ',' << d.dl_rounds[1] << ',' << d.dl_rounds[2] << ','
          << d.dl_rounds[3] << ',' << d.dl_rounds[4] << ',' << d.dl_rounds[5] << ','
          << d.dl_rounds[6] << ',' << d.dl_rounds[7] << ','
          << d.dl_errors << ',' << d.dl_total_rbs << ',' << d.dl_retx_rbs << ','
          << d.dl_mac_sdu << ',' << d.dl_mcs << ',' << d.dl_rb_alloc << ','
          << blerFromRounds(d.dl_rounds) << ','
          << d.ul_total_bits << ',' << d.ul_sdu_bytes << ','
          << d.ul_rounds[0] << ',' << d.ul_rounds[1] << ',' << d.ul_rounds[2] << ','
          << d.ul_rounds[3] << ',' << d.ul_rounds[4] << ',' << d.ul_rounds[5] << ','
          << d.ul_rounds[6] << ',' << d.ul_rounds[7] << ','
          << d.ul_errors << ',' << d.ul_total_rbs << ',' << d.ul_retx_rbs << ','
          << d.ul_mac_sdu << ',' << d.ul_mcs << ',' << blerFromRounds(d.ul_rounds) << ','
          << d.ulsch_dtx << ',' << d.pucch0_dtx << ',' << d.cumul_rsrp << ','
          << d.num_rsrp_meas << ',' << (double)d.pusch_snrx10 / 10.0 << ','
          << d.delta_mcs << ',' << d.nprb << ','
          << d.dl_bps_live / 1e6 << ',' << d.ul_bps_live / 1e6 << ','
          << '"' << srs << "\","
          << d.rlc_entities << ',' << d.rlc_txpdu_wt_ms << ',' << d.rlc_window_stall_ms << ','
          << d.rlc_t_poll_retx_expiries << ',' << d.rlc_rlf_events << ','
          << d.rlc_txsdu_avg_time_to_tx_us << ',' << d.rlc_txsdu_wt_us << ','
          << d.rlc_txpdu_pkts << ',' << d.rlc_txpdu_bytes << ','
          << d.rlc_txpdu_dd_pkts << ',' << d.rlc_txpdu_dd_bytes << ','
          << d.rlc_txpdu_retx_pkts << ',' << d.rlc_txpdu_retx_bytes << ','
          << d.rlc_txpdu_segmented << ',' << d.rlc_txpdu_status_pkts << ',' << d.rlc_txpdu_status_bytes << ','
          << d.rlc_txbuf_occ_bytes << ',' << d.rlc_txbuf_occ_pkts << ','
          << d.rlc_rxpdu_pkts << ',' << d.rlc_rxpdu_bytes << ','
          << d.rlc_rxpdu_dup_pkts << ',' << d.rlc_rxpdu_dup_bytes << ','
          << d.rlc_rxpdu_dd_pkts << ',' << d.rlc_rxpdu_dd_bytes << ','
          << d.rlc_rxpdu_ow_pkts << ',' << d.rlc_rxpdu_ow_bytes << ','
          << d.rlc_rxpdu_status_pkts << ',' << d.rlc_rxpdu_status_bytes << ','
          << d.rlc_rxbuf_occ_bytes << ',' << d.rlc_rxbuf_occ_pkts << ','
          << d.rlc_txsdu_pkts << ',' << d.rlc_txsdu_bytes << ','
          << d.rlc_rxsdu_pkts << ',' << d.rlc_rxsdu_bytes << ','
          << d.rlc_rxsdu_dd_pkts << ',' << d.rlc_rxsdu_dd_bytes << '\n';
    }
}

static int historyIndex(const Snapshot& s, int row) {
    return (s.history_n < simstats::kMaxNtnHistory)
               ? row : (s.history_head + row) % simstats::kMaxNtnHistory;
}

static bool writeCellHistoryCsv(const Snapshot& s, const std::string& path) {
    std::ofstream f(path);
    if (!f.is_open()) return false;
    f << "time_s,dl_mbps,ul_mbps,bler_dl,bler_ul,prb_dl_fraction,prb_ul_fraction,"
         "se_dl_bps_hz,se_ul_bps_hz,jain_dl,rtt_ms,min_rtt_ms,max_rtt_ms,az_deg,el_deg,sat_alt_km,"
         "delivery_delay_us,hol_delay_us,window_idle_fraction,rlc_tx_rate_pkts_s,"
         "rlc_retx_rate_pkts_s,rlc_discard_rate_pkts_s,rlc_ow_rate_pkts_s,"
         "rlc_retx_pkts,rlc_discard_pkts,rlc_ow_pkts\n";
    for (int row = 0; row < s.history_n; row++) {
        const simstats::CellHistorySample& h = s.cell_history[historyIndex(s, row)];
        f << h.time_s << ',' << h.dl_mbps << ',' << h.ul_mbps << ','
          << h.bler_dl << ',' << h.bler_ul << ',' << h.prb_dl_fraction << ',' << h.prb_ul_fraction << ','
          << h.se_dl_bps_hz << ',' << h.se_ul_bps_hz << ',' << h.jain_dl << ','
          << h.rtt_ms << ',' << h.min_rtt_ms << ',' << h.max_rtt_ms << ','
          << h.az_deg << ',' << h.el_deg << ',' << h.sat_alt_km << ','
          << h.delivery_delay_us << ',' << h.hol_delay_us << ',' << h.window_idle_fraction << ','
          << h.rlc_tx_rate_pkts_s << ',' << h.rlc_retx_rate_pkts_s << ','
          << h.rlc_discard_rate_pkts_s << ',' << h.rlc_ow_rate_pkts_s << ','
          << h.rlc_retx_pkts << ',' << h.rlc_discard_pkts << ',' << h.rlc_ow_pkts << '\n';
    }
    return true;
}

static bool writeUeHistoryCsv(const Snapshot& s, const std::string& path) {
    std::ofstream f(path);
    if (!f.is_open()) return false;
    f << "time_s,rnti,rtt_ms,bler_dl,bler_ul,az_deg,el_deg,sat_alt_km,dl_mbps,ul_mbps,"
         "sr_grant_delay_ms,sched_gap_ms,delivery_delay_us,hol_delay_us,window_idle_fraction,"
         "rlc_tx_rate_pkts_s,rlc_retx_rate_pkts_s,rlc_discard_rate_pkts_s,rlc_ow_rate_pkts_s,"
         "rlc_retx_pkts,rlc_discard_pkts,rlc_ow_pkts,rlc_txpdu_pkts,rlc_txpdu_bytes,"
         "rlc_txpdu_dd_pkts,rlc_txpdu_dd_bytes,rlc_txpdu_retx_bytes,rlc_txpdu_segmented,"
         "rlc_txpdu_status_pkts,rlc_txpdu_status_bytes,rlc_txbuf_occ_bytes,rlc_rxbuf_occ_bytes,"
         "rlc_rxpdu_pkts,rlc_rxpdu_bytes,rlc_rxpdu_dup_pkts,rlc_rxpdu_dup_bytes,"
         "rlc_rxpdu_dd_pkts,rlc_rxpdu_dd_bytes,rlc_rxpdu_ow_bytes,rlc_rxpdu_status_pkts,"
         "rlc_rxpdu_status_bytes,rlc_txsdu_pkts,rlc_txsdu_bytes,rlc_rxsdu_pkts,rlc_rxsdu_bytes,"
         "rlc_rxsdu_dd_pkts,rlc_rxsdu_dd_bytes\n";
    for (int row = 0; row < s.history_n; row++) {
        const int hi = historyIndex(s, row);
        const float time_s = s.cell_history[hi].time_s;
        for (int u = 0; u < s.ue_history_n[hi] && u < simstats::kMaxHistoryUe; u++) {
            const simstats::UeHistorySample& h = s.ue_history[hi][u];
            f << time_s << ",0x" << std::hex << h.rnti << std::dec << ','
              << h.rtt_ms << ',' << h.bler_dl << ',' << h.bler_ul << ','
              << h.az_deg << ',' << h.el_deg << ',' << h.sat_alt_km << ','
              << h.dl_mbps << ',' << h.ul_mbps << ',' << h.sr_grant_delay_ms << ','
              << h.sched_gap_ms << ',' << h.delivery_delay_us << ',' << h.hol_delay_us << ','
              << h.window_idle_fraction << ',' << h.rlc_tx_rate_pkts_s << ','
              << h.rlc_retx_rate_pkts_s << ',' << h.rlc_discard_rate_pkts_s << ','
              << h.rlc_ow_rate_pkts_s << ',' << h.rlc_retx_pkts << ','
              << h.rlc_discard_pkts << ',' << h.rlc_ow_pkts << ','
              << h.rlc_txpdu_pkts << ',' << h.rlc_txpdu_bytes << ','
              << h.rlc_txpdu_dd_pkts << ',' << h.rlc_txpdu_dd_bytes << ','
              << h.rlc_txpdu_retx_bytes << ',' << h.rlc_txpdu_segmented << ','
              << h.rlc_txpdu_status_pkts << ',' << h.rlc_txpdu_status_bytes << ','
              << h.rlc_txbuf_occ_bytes << ',' << h.rlc_rxbuf_occ_bytes << ','
              << h.rlc_rxpdu_pkts << ',' << h.rlc_rxpdu_bytes << ','
              << h.rlc_rxpdu_dup_pkts << ',' << h.rlc_rxpdu_dup_bytes << ','
              << h.rlc_rxpdu_dd_pkts << ',' << h.rlc_rxpdu_dd_bytes << ','
              << h.rlc_rxpdu_ow_bytes << ',' << h.rlc_rxpdu_status_pkts << ','
              << h.rlc_rxpdu_status_bytes << ',' << h.rlc_txsdu_pkts << ','
              << h.rlc_txsdu_bytes << ',' << h.rlc_rxsdu_pkts << ','
              << h.rlc_rxsdu_bytes << ',' << h.rlc_rxsdu_dd_pkts << ','
              << h.rlc_rxsdu_dd_bytes << '\n';
        }
    }
    return true;
}

// <dir>/stats_export_<ts>_summary.csv + _per_ue.csv. Returns false if a file
// could not be opened. The two output paths are filled in on success.
static bool exportStatsCsv(std::string& outSummaryPath, std::string& outPerUePath,
                           std::string& outCellHistoryPath, std::string& outUeHistoryPath) {
    const Snapshot s = simstats::getSnapshot();

    char ts[32];
    const std::time_t now = std::time(nullptr);
    std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", std::localtime(&now));
    const std::string base = std::string("stats_export_") + ts;
    outSummaryPath = base + "_summary.csv";
    outPerUePath   = base + "_per_ue.csv";
    outCellHistoryPath = base + "_cell_history_1s.csv";
    outUeHistoryPath = base + "_ue_history_1s.csv";

    writeSummaryCsv(s, outSummaryPath);
    writePerUeCsv(s, outPerUePath);
    return writeCellHistoryCsv(s, outCellHistoryPath) &&
           writeUeHistoryCsv(s, outUeHistoryPath);
}

// ---------------------------------------------------------------------------
// Tab body
// ---------------------------------------------------------------------------
static void RenderNTN_MAC_TabImpl() {
    const Snapshot s = simstats::getSnapshot();
    const double bw = s.bw_hz > 0.0 ? s.bw_hz : 1.0;
    const double elapsed = (s.ticks > 0) ? (double)s.ticks * s.slot_seconds : 0.0;

    // ---- top toolbar: export the whole MAC + RLC statistics to CSV ----
    static std::string g_exportMsg;
    static bool       g_exportErr = false;
    if (ImGui::Button("Export all stats to CSV (MAC + RLC)")) {
        std::string a, b, c, d;
        if (exportStatsCsv(a, b, c, d)) {
            g_exportMsg = "Saved: " + a + ", " + b + ", " + c + ", " + d;
            g_exportErr = false;
        } else {
            g_exportMsg = "Export failed — could not open the output files.";
            g_exportErr = true;
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear message")) g_exportMsg.clear();
    if (!g_exportMsg.empty())
        ImGui::TextColored(g_exportErr ? kRed : kUl, "%s", g_exportMsg.c_str());
    ImGui::Separator();

    ImGui::TextColored(col(0.80f, 0.87f, 1.00f), "MAC Scheduler Statistics");
    ImGui::SameLine();
    ImGui::TextColored(kGrey, "  (throughput & BLER: live scheduler EWMA; time from slots)");
    ImGui::Text("Slots: %llu    Sim time: %.3f s    Slot: %.4g s",
                (unsigned long long)s.ticks, elapsed, s.slot_seconds);
    ImGui::Separator();

    if (s.ticks == 0) {
        ImGui::TextColored(col(0.70f, 0.70f, 0.70f), "Waiting for simulation data...");
        return;
    }

    // ---- cell aggregates ----
    // Live (current) metrics taken from the scheduler EWMA state, not cumulative
    // running averages — the cumulative bits/sim-time grows slowly and the
    // cumulative retx/tx BLER barely moves, which is why the tab looked frozen.
    double cellDlBps = 0.0, cellUlBps = 0.0;
    double dlBlerCell = 0.0, ulBlerCell = 0.0;
    liveCellMetrics(s, &cellDlBps, &cellUlBps, &dlBlerCell, &ulBlerCell);

    // ---- per-UE vectors (live EWMA from the collector) ----
    const int nd = (s.n_detail < kMaxUe) ? s.n_detail : kMaxUe;
    std::vector<double> ueDlBits(s.n_ue), ueUlBits(s.n_ue);
    std::vector<double> ueDlBler(s.n_ue), ueUlBler(s.n_ue);
    std::vector<double> ueDlRate(s.n_ue), ueUlRate(s.n_ue);
    for (int i = 0; i < s.n_ue; i++) {
        const UePerf& u = s.ue[i];
        ueDlBits[i] = u.dl_bits;          // cumulative, kept for reference
        ueUlBits[i] = u.ul_bits;
        // detail[] is populated 1:1 with ue[] (same loop in the collector)
        const MacRlcDetail &d = (i < nd) ? s.detail[i] : s.detail[0];
        ueDlBler[i] = d.dl_bler;
        ueUlBler[i] = d.ul_bler;
        ueDlRate[i] = d.dl_bps_live;
        ueUlRate[i] = d.ul_bps_live;
    }

    // ---- per-direction summary ----
    ImGui::Spacing();
    drawDirectionSummary("Downlink", kDl, s.peak_dl_mbps, cellDlBps, bw);
    ImGui::SameLine(0.0f, 40.0f);
    ImGui::TextColored(kGrey, "BLER %.3f", dlBlerCell);
    drawDirectionSummary("Uplink", kUl, s.peak_ul_mbps, cellUlBps, bw);
    ImGui::SameLine(0.0f, 40.0f);
    ImGui::TextColored(kGrey, "BLER %.3f", ulBlerCell);
    ImGui::Separator();

    // ---- PRB utilisation (colour-coded progress bars) ----
    const double dlUtil = (s.dl_prb_total > 0) ? (double)s.dl_prb_used / ((double)s.ticks * s.dl_prb_total) : 0.0;
    const double ulUtil = (s.ul_prb_total > 0) ? (double)s.ul_prb_used / ((double)s.ticks * s.ul_prb_total) : 0.0;

    ImGui::TextColored(kPrbD, "PRB utilization DL: %.1f %%", dlUtil * 100.0);
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, cn(utilToColor(dlUtil)));
    ImGui::ProgressBar((float)std::min(dlUtil, 1.0), ImVec2(-1.0f, 16.0f));
    ImGui::PopStyleColor();

    ImGui::TextColored(kPrbU, "PRB utilization UL: %.1f %%", ulUtil * 100.0);
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, cn(utilToColor(ulUtil)));
    ImGui::ProgressBar((float)std::min(ulUtil, 1.0), ImVec2(-1.0f, 16.0f));
    ImGui::PopStyleColor();
    ImGui::Separator();

    // ---- fairness ----
    ImGui::Text("Jain fairness  DL: %.3f      UL: %.3f", jainIndex(ueDlRate), jainIndex(ueUlRate));
    ImGui::Separator();

    // ---- realtime charts (DL + UL overlaid, coloured) ----
    static HoverState hsThr, hsPrb;
    {
        std::vector<SeriesDef> thr = {
            { "Downlink", kDl, s.dl_mbps },
            { "Uplink",   kUl, s.ul_mbps },
        };
        float tmax = 0.0f;
        for (int i = 0; i < s.n; i++) tmax = std::max(tmax, std::max(s.dl_mbps[i], s.ul_mbps[i]));
        drawRollingChart((const void*)1, "Throughput [Mbps]", thr, s.n, s.head, false,
                         tmax * 1.08f + 0.5f, 96.0f, hsThr);
    }
    {
        std::vector<SeriesDef> prb = {
            { "D", kPrbD, s.prb_dl },
            { "U", kPrbU, s.prb_ul },
        };
        drawRollingChart((const void*)2, "PRB Utilization", prb, s.n, s.head, true,
                         1.0f, 76.0f, hsPrb);
    }
    ImGui::Separator();

    // ---- per-UE table (colour-coded BLER / rates) ----
    if (s.n_ue > 0 && ImGui::CollapsingHeader("Per-UE breakdown", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (ImGui::BeginTable("ue_table", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
            ImGui::TableSetupColumn("RNTI");
            ImGui::TableSetupColumn("DL Mbps");
            ImGui::TableSetupColumn("UL Mbps");
            ImGui::TableSetupColumn("DL BLER");
            ImGui::TableSetupColumn("UL BLER");
            ImGui::TableHeadersRow();
            for (int i = 0; i < s.n_ue; i++) {
                const UePerf& u = s.ue[i];
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::Text("0x%04X", u.rnti);
                ImGui::TableNextColumn(); ImGui::TextColored(kDl, "%.2f", ueDlRate[i] / 1e6);
                ImGui::TableNextColumn(); ImGui::TextColored(kUl, "%.2f", ueUlRate[i] / 1e6);
                ImGui::TableNextColumn(); ImGui::TextColored(blerToColor(ueDlBler[i]), "%.3f", ueDlBler[i]);
                ImGui::TableNextColumn(); ImGui::TextColored(blerToColor(ueUlBler[i]), "%.3f", ueUlBler[i]);
            }
            ImGui::EndTable();
        }
    }
}

}  // namespace (anonymous)

void RenderNTN_MAC_Tab() {
    RenderNTN_MAC_TabImpl();
}
