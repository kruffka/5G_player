#include "imgui.h"
#include <vector>
#include <string>
#include <cstdio>
#include <cmath>
#include <algorithm>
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
using simstats::Snapshot;
using simstats::UePerf;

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
// Tab body
// ---------------------------------------------------------------------------
static void RenderNTN_MAC_TabImpl() {
    const Snapshot s = simstats::getSnapshot();
    const double bw = s.bw_hz > 0.0 ? s.bw_hz : 1.0;
    const double elapsed = (s.ticks > 0) ? (double)s.ticks * s.slot_seconds : 0.0;

    ImGui::TextColored(col(0.80f, 0.87f, 1.00f), "MAC Scheduler Statistics");
    ImGui::SameLine();
    ImGui::TextColored(kGrey, "  (throughput from scheduled TBS, time from slots)");
    ImGui::Text("Slots: %llu    Sim time: %.3f s    Slot: %.4g s",
                (unsigned long long)s.ticks, elapsed, s.slot_seconds);
    ImGui::Separator();

    if (s.ticks == 0) {
        ImGui::TextColored(col(0.70f, 0.70f, 0.70f), "Waiting for simulation data...");
        return;
    }

    // ---- cell aggregates ----
    const double dlBlerCell = s.cell_dl_tx ? (double)s.cell_dl_retx / s.cell_dl_tx : 0.0;
    const double ulBlerCell = s.cell_ul_tx ? (double)s.cell_ul_retx / s.cell_ul_tx : 0.0;
    const double cellDlBps  = (s.dl_bits * (1.0 - dlBlerCell)) / elapsed;
    const double cellUlBps  = (s.ul_bits * (1.0 - ulBlerCell)) / elapsed;

    // ---- per-UE vectors ----
    std::vector<double> ueDlBits(s.n_ue), ueUlBits(s.n_ue);
    std::vector<double> ueDlBler(s.n_ue), ueUlBler(s.n_ue);
    std::vector<double> ueDlRate(s.n_ue), ueUlRate(s.n_ue);
    for (int i = 0; i < s.n_ue; i++) {
        const UePerf& u = s.ue[i];
        ueDlBits[i] = u.dl_bits;
        ueUlBits[i] = u.ul_bits;
        ueDlBler[i] = u.dl_tx ? (double)u.dl_retx / u.dl_tx : 0.0;
        ueUlBler[i] = u.ul_tx ? (double)u.ul_retx / u.ul_tx : 0.0;
        ueDlRate[i] = (u.dl_bits * (1.0 - ueDlBler[i])) / elapsed;
        ueUlRate[i] = (u.ul_bits * (1.0 - ueUlBler[i])) / elapsed;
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
