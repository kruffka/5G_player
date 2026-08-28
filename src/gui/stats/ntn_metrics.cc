#include "imgui.h"
#include <vector>
#include <string>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include "statistics_types.h"
#include "ntn_metrics.h"

// ---------------------------------------------------------------------------
// NTN Metrics tab: satellite-specific real-time metrics.
//
// Every chart / heatmap / scatter is drawn inside its own bordered, clipped
// ImGui child window (fixed size, no inner scrollbar). This keeps grid lines,
// legends and hover crosshairs strictly confined to their own panel (no
// visual bleed between neighbouring charts) and lets ImGui compute the
// correct content height by itself, so the tab does not grow an unwanted
// scrollbar. Panels are arranged in a compact two-column grid to minimise
// the total vertical footprint.
//
//  1. Latency: SR-to-Grant delay + user-plane RTT
//  2. Link adaptation: SINR (UL) + MCS
//  3. Timing Advance: propagation delay + drift rate
//  4. DL buffer backlog (discard-timer risk)
//  5. HARQ process heatmap (rounds / waits per process)
//  6. PRB Utilization (stacked data/free)
//  7. Jain fairness vs Spectral Efficiency (trajectory)
//  8. RLC activity (stall) vs beam differential delay
// ---------------------------------------------------------------------------

namespace {

using simstats::kMaxSamples;
using simstats::kMaxNtnUe;
using simstats::kMaxHarqProc;
using simstats::Snapshot;

// ---- palette ---------------------------------------------------------------
static ImVec4 col(float r, float g, float b, float a = 1.0f) { return ImVec4(r, g, b, a); }
static ImU32  cn(const ImVec4& c) { return ImGui::ColorConvertFloat4ToU32(c); }

static const ImVec4 kBlue  = col(0.33f, 0.61f, 0.97f);
static const ImVec4 kGreen = col(0.34f, 0.92f, 0.56f);
static const ImVec4 kAmber = col(1.00f, 0.82f, 0.35f);
static const ImVec4 kRed   = col(1.00f, 0.40f, 0.42f);
static const ImVec4 kViolet= col(0.74f, 0.54f, 0.96f);
static const ImVec4 kCyan  = col(0.30f, 0.85f, 0.90f);
static const ImVec4 kGrey  = col(0.55f, 0.58f, 0.63f);

static const ImVec4 kPlotBg   = col(0.09f, 0.10f, 0.13f, 0.65f);
static const ImVec4 kPlotEdge = col(0.48f, 0.52f, 0.58f, 0.45f);
static const ImVec4 kGrid     = col(0.32f, 0.35f, 0.42f, 0.30f);

// ---- KPI card ---------------------------------------------------------------
static void metricCard(const char* id, const char* label, const char* value,
                       const char* sub, const ImVec4& c, float width) {
    ImGui::BeginChild(id, ImVec2(width, 62.0f), true, ImGuiWindowFlags_NoScrollbar);
    ImGui::TextColored(c, "%s", label);
    ImGui::TextColored(col(0.92f, 0.95f, 1.0f), "%s", value);
    ImGui::TextColored(kGrey, "%s", sub);
    ImGui::EndChild();
}

// Lay out `count` KPI cards evenly across the available width, wrapping to a
// new row automatically (no cards ever overflow -> no horizontal scrollbar).
struct KpiSpec { const char* id; const char* label; const char* value; const char* sub; ImVec4 color; };
static void drawKpiRow(const KpiSpec* items, int count) {
    const float avail = ImGui::GetContentRegionAvail().x;
    const float spacing = 8.0f;
    const int perRow = std::max(1, (int)((avail + spacing) / (140.0f + spacing)));
    const float width = (avail - spacing * (perRow - 1)) / (float)perRow;
    for (int i = 0; i < count; i++) {
        metricCard(items[i].id, items[i].label, items[i].value, items[i].sub, items[i].color, width);
        if ((i + 1) % perRow != 0 && i + 1 < count) ImGui::SameLine(0.0f, spacing);
    }
}

// ---- generic multi-scale rolling chart --------------------------------------
struct NSeries {
    const char*  label;
    ImVec4       color;
    const float* data;      // ring of kMaxSamples
    float        ymin;
    float        ymax;
    bool         right;     // label its scale on the right axis
    const char*  unit;      // used in axis labels / tooltip
};

struct HoverState {
    const void* owner = nullptr;
    int   idx   = -1;
    float hold  = 0.0f;
    bool  shown = false;
};

// Draws one rolling chart fully self-contained inside a fixed-size, bordered,
// clipped child window so its grid/legend/tooltip can never bleed into the
// panels around it. `width` <= 0 means "fill available width".
static void drawNtnChart(const char* childId,
                         const char* title,
                         const std::vector<NSeries>& series,
                         int count, int head,
                         float width, float plotHeight,
                         HoverState& hs)
{
    const float totalH = plotHeight + 34.0f;
    ImGui::BeginChild(childId, ImVec2(width, totalH), true, ImGuiWindowFlags_NoScrollbar);

    ImGui::TextUnformatted(title);
    ImGui::Spacing();

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float avail = ImGui::GetContentRegionAvail().x;
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 size(avail, plotHeight);
    const float padL = 8.0f, padR = 50.0f, padT = 12.0f, padB = 14.0f;
    const float innerW = size.x - padL - padR;
    const float innerH = size.y - padT - padB;

    const int n = count < 1 ? 0 : (count > kMaxSamples ? kMaxSamples : count);
    const float x0 = origin.x, y0 = origin.y;
    const float x1 = origin.x + size.x, y1 = origin.y + size.y;

    auto x2px = [&](int k){ return x0 + padL + (n > 1 ? (innerW * (float)k / (float)(n - 1)) : 0.0f); };
    auto scaleOf = [&](const NSeries& s, float v){
        const float span = (s.ymax > s.ymin) ? (s.ymax - s.ymin) : 1.0f;
        return y0 + padT + innerH * (1.0f - (v - s.ymin) / span);
    };

    // ---- background ----
    dl->AddRectFilled(origin, ImVec2(x1, y1), cn(kPlotBg), 8.0f);
    dl->AddRect(origin, ImVec2(x1, y1), cn(kPlotEdge), 8.0f, 0, 1.0f);

    const NSeries& ref = series[0];
    const int rows = 4;
    for (int r = 0; r <= rows; r++) {
        const float fy = (float)r / (float)rows;
        const float dy = y0 + padT + innerH * fy;
        const float val = ref.ymax - fy * (ref.ymax - ref.ymin);
        dl->AddLine(ImVec2(x0 + 4.0f, dy), ImVec2(x1 - 4.0f, dy), cn(kGrid), 1.0f);
        char lb[24];
        snprintf(lb, sizeof(lb), "%.4g%s", val, ref.unit ? ref.unit : "");
        dl->AddText(ImVec2(x0 + padL, dy - ImGui::GetFontSize() - 1.0f), cn(kGrey), lb);
    }

    // ---- series lines (first right-flagged series labels the right axis) ----
    if (n > 0) {
        bool rightLabeled = false;
        for (const NSeries& s : series) {
            std::vector<ImVec2> pts; pts.reserve(n);
            for (int k = 0; k < n; k++)
                pts.emplace_back(x2px(k), scaleOf(s, s.data[(head + k) % kMaxSamples]));
            dl->AddPolyline(pts.data(), (int)pts.size(), cn(s.color), 0, 1.8f);
            if (s.right && !rightLabeled) {
                rightLabeled = true;
                for (int r = 0; r <= rows; r++) {
                    const float fy = (float)r / (float)rows;
                    const float dy = y0 + padT + innerH * fy;
                    const float val = s.ymax - fy * (s.ymax - s.ymin);
                    char lb[24];
                    snprintf(lb, sizeof(lb), "%.4g%s", val, s.unit ? s.unit : "");
                    dl->AddText(ImVec2(x1 - padR + 4.0f, dy - ImGui::GetFontSize() - 1.0f), cn(s.color), lb);
                }
            }
        }
    }

    // ---- legend (top-right, inside the plot) ----
    {
        float total = 0.0f;
        for (const auto& s : series)
            total += ImGui::CalcTextSize(s.label).x + 22.0f;
        float lx = x1 - padR - total;
        const float ly = y0 + 2.0f;
        for (const auto& s : series) {
            dl->AddRectFilled(ImVec2(lx, ly + 3.0f), ImVec2(lx + 11.0f, ly + ImGui::GetFontSize() - 2.0f),
                              cn(s.color), 2.0f);
            dl->AddText(ImVec2(lx + 16.0f, ly), cn(col(0.90f, 0.92f, 0.96f)), s.label);
            lx += ImGui::CalcTextSize(s.label).x + 22.0f;
        }
    }

    // ---- delayed hover tooltip (clamped inside this chart's own rect) ----
    if (n > 0 && ImGui::IsWindowHovered() &&
        ImGui::IsMouseHoveringRect(origin, ImVec2(x1, y1))) {
        const float mx = ImGui::GetIO().MousePos.x;
        int idx = (int)((mx - x0 - padL) / (innerW > 0 ? innerW : 1) * (n - 1));
        idx = std::min(std::max(idx, 0), n - 1);

        if (hs.owner != (const void*)childId || hs.idx != idx) {
            hs.hold = 0.0f; hs.owner = (const void*)childId; hs.idx = idx;
        }
        hs.hold += ImGui::GetIO().DeltaTime;
        if (hs.hold > 0.12f) hs.shown = true;

        if (hs.shown) {
            const int ring = (head + idx) % kMaxSamples;
            dl->AddLine(ImVec2(x2px(idx), y0 + padT), ImVec2(x2px(idx), y1 - padB), cn(kGrid), 1.0f);

            std::vector<std::string> lines;
            lines.reserve(series.size());
            float tpW = 0.0f;
            for (const auto& s : series) {
                char lb[64];
                snprintf(lb, sizeof(lb), "%s  %.4g%s", s.label, s.data[ring], s.unit ? s.unit : "");
                lines.push_back(lb);
                tpW = std::max(tpW, ImGui::CalcTextSize(lb).x);
            }
            const float pad = 7.0f, lineH = ImGui::GetFontSize() + 3.0f, sw = 11.0f, textGap = 5.0f;
            tpW += pad * 2.0f + sw + textGap;
            const float tpH = lines.size() * lineH + pad;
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
    } else if (hs.owner == (const void*)childId) {
        hs.hold = 0.0f; hs.idx = -1; hs.shown = false;
    }

    ImGui::Dummy(size);
    ImGui::EndChild();
}

// ---------------------------------------------------------------------------
// HARQ process heatmap: one row per UE, one cell per DL HARQ process.
// Colour encodes the HARQ round of the currently stored TB:
//   free (dark) -> waiting r0 (blue) -> r1 (amber) -> r>=2 (red)
// ---------------------------------------------------------------------------
static void drawHarqHeatmap(const Snapshot& s, float width, float height) {
    ImGui::BeginChild("##harq", ImVec2(width, height), true, ImGuiWindowFlags_NoScrollbar);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImGui::TextUnformatted("HARQ Process Heatmap (DL)");
    ImGui::TextColored(kGrey, "free | wait | r1 | r2+  (hover a cell for details)");
    ImGui::Spacing();

    const float cellW = 20.0f, cellH = 15.0f, gap = 2.0f, labelW = 58.0f;
    const int cols = kMaxHarqProc;
    const int rows = std::max(1, s.ntn_n_ue);

    const ImVec2 org = ImGui::GetCursorScreenPos();
    for (int u = 0; u < rows; u++) {
        if (u < s.ntn_n_ue) {
            char lb[16];
            snprintf(lb, sizeof(lb), "0x%04X", s.ntn_ue[u].rnti);
            dl->AddText(ImVec2(org.x, org.y + u * (cellH + gap) + 1.0f), cn(kGrey), lb);
        }
        for (int p = 0; p < cols; p++) {
            const float cx = org.x + labelW + p * (cellW + gap);
            const float cy = org.y + u * (cellH + gap);
            ImVec4 c = col(0.13f, 0.14f, 0.18f, 0.9f);          // free
            if (u < s.ntn_n_ue) {
                const int r = s.ntn_ue[u].harq_round[p];
                if (r == 1)      c = kBlue;                     // waiting feedback (r0)
                else if (r == 2) c = kAmber;                    // first retransmission
                else if (r >= 3) c = kRed;
            }
            dl->AddRectFilled(ImVec2(cx, cy), ImVec2(cx + cellW, cy + cellH), cn(c), 3.0f);
        }
    }
    // hover
    if (s.ntn_n_ue > 0 && ImGui::IsWindowHovered() &&
        ImGui::IsMouseHoveringRect(ImVec2(org.x + labelW, org.y),
                                   ImVec2(org.x + labelW + cols * (cellW + gap),
                                          org.y + rows * (cellH + gap)))) {
        const ImVec2 m = ImGui::GetIO().MousePos;
        const int pu = (int)((m.y - org.y) / (cellH + gap));
        const int pp = (int)((m.x - org.x - labelW) / (cellW + gap));
        if (pu >= 0 && pu < s.ntn_n_ue && pp >= 0 && pp < kMaxHarqProc) {
            ImGui::SetTooltip("RNTI 0x%04X  process %d  round %d%s",
                              s.ntn_ue[pu].rnti, pp,
                              s.ntn_ue[pu].harq_round[pp] ? s.ntn_ue[pu].harq_round[pp] - 1 : 0,
                              s.ntn_ue[pu].harq_round[pp] ? "" : "  (free)");
        }
    }
    ImGui::Dummy(ImVec2((float)(labelW + cols * (cellW + gap)), (float)(rows * (cellH + gap))));
    ImGui::EndChild();
}

// ---------------------------------------------------------------------------
// Stacked PRB Utilization: free (green) at the bottom, data (blue) on top.
// ---------------------------------------------------------------------------
static void drawPrbStack(const Snapshot& s, float width, float plotHeight) {
    const float totalH = plotHeight + 34.0f;
    ImGui::BeginChild("##prbstack", ImVec2(width, totalH), true, ImGuiWindowFlags_NoScrollbar);
    ImGui::TextUnformatted("PRB Utilization (stacked: data / free)");
    ImGui::Spacing();

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float avail = ImGui::GetContentRegionAvail().x;
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 size(avail, plotHeight);
    const float padL = 8.0f, padR = 50.0f, padT = 12.0f, padB = 14.0f;
    const float innerW = size.x - padL - padR;
    const float innerH = size.y - padT - padB;
    const int n = std::min(s.n, kMaxSamples);
    const float x0 = origin.x, y0 = origin.y;
    const float x1 = origin.x + size.x, y1 = origin.y + size.y;

    dl->AddRectFilled(origin, ImVec2(x1, y1), cn(kPlotBg), 8.0f);
    dl->AddRect(origin, ImVec2(x1, y1), cn(kPlotEdge), 8.0f, 0, 1.0f);
    for (int r = 0; r <= 4; r++) {
        const float fy = (float)r / 4.0f;
        const float dy = y0 + padT + innerH * fy;
        dl->AddLine(ImVec2(x0 + 4.0f, dy), ImVec2(x1 - 4.0f, dy), cn(kGrid), 1.0f);
        char lb[16];
        snprintf(lb, sizeof(lb), "%d%%", 100 - r * 25);
        dl->AddText(ImVec2(x0 + padL, dy - ImGui::GetFontSize() - 1.0f), cn(kGrey), lb);
    }
    if (n > 1) {
        auto px = [&](int k){ return x0 + padL + innerW * (float)k / (float)(n - 1); };
        auto py = [&](float v){ return y0 + padT + innerH * (1.0f - std::min(std::max(v, 0.0f), 1.0f)); };
        const ImU32 cf = (cn(kGreen) & 0x00FFFFFFu) | 0x50000000u;   // free
        const ImU32 cd = (cn(kBlue)  & 0x00FFFFFFu) | 0x90000000u;   // data
        for (int pass = 0; pass < 2; pass++) {
            std::vector<ImVec2> pts; pts.reserve(n + 2);
            const float* ring = (pass == 0) ? s.ntn_prb_free : s.ntn_prb_data;
            pts.emplace_back(px(0), y1 - padB);
            for (int k = 0; k < n; k++) {
                const int ridx = (s.head + k) % kMaxSamples;
                const float base = (pass == 0) ? 0.0f : s.ntn_prb_free[ridx];
                pts.emplace_back(px(k), py(base + ring[ridx]));
            }
            pts.emplace_back(px(n - 1), y1 - padB);
            dl->AddConvexPolyFilled(pts.data(), (int)pts.size(), pass == 0 ? cf : cd);
        }
    }

    // legend
    {
        const float lx0 = x1 - padR - 130.0f, ly = y0 + 2.0f;
        dl->AddRectFilled(ImVec2(lx0, ly + 3.0f), ImVec2(lx0 + 11.0f, ly + ImGui::GetFontSize() - 2.0f), cn(kBlue), 2.0f);
        dl->AddText(ImVec2(lx0 + 16.0f, ly), cn(col(0.9f, 0.92f, 0.96f)), "data");
        const float lx1 = lx0 + 60.0f;
        dl->AddRectFilled(ImVec2(lx1, ly + 3.0f), ImVec2(lx1 + 11.0f, ly + ImGui::GetFontSize() - 2.0f), cn(kGreen), 2.0f);
        dl->AddText(ImVec2(lx1 + 16.0f, ly), cn(col(0.9f, 0.92f, 0.96f)), "free");
    }

    ImGui::Dummy(size);
    ImGui::EndChild();
}

// ---------------------------------------------------------------------------
// Scatter trajectory: Jain fairness (x) vs spectral efficiency (y).
// Older samples fade out — shows the scheduler's operating point drifting.
// ---------------------------------------------------------------------------
static void drawJainSeScatter(const Snapshot& s, float width, float plotHeight) {
    const float totalH = plotHeight + 34.0f;
    ImGui::BeginChild("##jainse", ImVec2(width, totalH), true, ImGuiWindowFlags_NoScrollbar);
    ImGui::TextUnformatted("Scheduler balance: Jain fairness vs Spectral Efficiency");
    ImGui::Spacing();

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float avail = ImGui::GetContentRegionAvail().x;
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 size(avail, plotHeight);
    const float padL = 34.0f, padR = 14.0f, padT = 10.0f, padB = 22.0f;
    const float innerW = size.x - padL - padR;
    const float innerH = size.y - padT - padB;
    const float x0 = origin.x, y0 = origin.y;
    const float x1 = origin.x + size.x, y1 = origin.y + size.y;

    const int n = std::min(s.n, kMaxSamples);
    const float seMax = (s.peak_dl_mbps > 0.0f && s.bw_hz > 0.0f)
                            ? (float)(s.peak_dl_mbps * 1e6 / s.bw_hz) * 1.1f : 5.0f;
    auto px = [&](float jain){ return x0 + padL + innerW * std::min(std::max(jain, 0.0f), 1.0f); };
    auto py = [&](float se){
        return y0 + padT + innerH * (1.0f - std::min(std::max(se, 0.0f), seMax) / seMax);
    };

    dl->AddRectFilled(origin, ImVec2(x1, y1), cn(kPlotBg), 8.0f);
    dl->AddRect(origin, ImVec2(x1, y1), cn(kPlotEdge), 8.0f, 0, 1.0f);
    dl->AddText(ImVec2(x0 + 4.0f, y0 + padT), cn(kGrey), "SE");
    dl->AddText(ImVec2(x1 - 34.0f, y1 - padB + 4.0f), cn(kGrey), "Jain");
    dl->AddLine(ImVec2(px(1.0f), y0 + padT), ImVec2(px(1.0f), y1 - padB), cn(kGrid), 1.0f);

    for (int k = 0; k < n; k++) {
        const int ring = (s.head + k) % kMaxSamples;
        const float age = (float)(n - 1 - k) / (float)std::max(1, n - 1);   // 1 = oldest
        const ImU32 alpha = (ImU32)(0x20000000u + 0xA0000000u * (1.0f - age));
        dl->AddCircleFilled(ImVec2(px(s.ntn_jain[ring]), py(s.ntn_se[ring])), 2.6f,
                            (cn(kCyan) & 0x00FFFFFFu) | alpha);
    }
    if (n > 0) {
        const int ring = (s.head + n - 1) % kMaxSamples;
        dl->AddCircleFilled(ImVec2(px(s.ntn_jain[ring]), py(s.ntn_se[ring])), 4.5f, cn(kCyan));
    }

    ImGui::Dummy(size);
    ImGui::EndChild();
}

// ---------------------------------------------------------------------------
// Tab body
// ---------------------------------------------------------------------------
static void RenderNTN_Metrics_TabImpl() {
    const Snapshot s = simstats::getSnapshot();

    ImGui::TextColored(col(0.80f, 0.87f, 1.00f), "NTN Satellite Metrics");
    ImGui::SameLine();
    ImGui::TextColored(kGrey, "  (PHY / MAC / scheduler / RLC, slot granularity)");
    ImGui::Separator();

    // Never bail out with an early return -- always render the full layout,
    // with zero/"no data" placeholders when the simulation has not produced
    // samples yet (e.g. the player is paused).
    const bool haveData = (s.ticks > 0 && s.ntn_n_ue > 0);
    if (!haveData)
        ImGui::TextColored(col(0.70f, 0.70f, 0.70f),
                           "Waiting for simulation data... (press Play)");

    // ---- aggregate the per-UE context for the KPI cards ----
    const Snapshot::NtnUe* ue = s.ntn_ue;
    const int nUe = s.ntn_n_ue;
    float sinrAvg = 0.0f, dopMax = 0.0f, blerDl = 0.0f, taDrAvg = 0.0f, taDelAvg = 0.0f;
    int   cqiAvg = 0;
    for (int i = 0; i < nUe; i++) {
        sinrAvg  += ue[i].sinr_db;
        dopMax    = std::max(dopMax, std::abs(ue[i].doppler_hz));
        blerDl    = std::max(blerDl, ue[i].bler_dl);
        taDrAvg  += ue[i].ta_drift_us_s;
        taDelAvg += ue[i].ta_delay_us;
        cqiAvg   += ue[i].cqi;
    }
    if (nUe > 0) { sinrAvg /= nUe; taDrAvg /= nUe; cqiAvg /= nUe; taDelAvg /= nUe; }
    else { sinrAvg = taDrAvg = taDelAvg = 0.0f; cqiAvg = 0; }

    const Snapshot::NtnCell& c = s.ntn;

    char v1[32], v2[32], v3[32], v4[32], v5[32], v6[32], v7[32], v8[32];
    snprintf(v1, sizeof(v1), "%.1f dB", sinrAvg);
    snprintf(v2, sizeof(v2), "%.0f Hz", dopMax);
    snprintf(v3, sizeof(v3), "%.2f %%", blerDl * 100.0f);
    snprintf(v4, sizeof(v4), "%d", cqiAvg);
    snprintf(v5, sizeof(v5), "%.1f us", taDelAvg);
    snprintf(v6, sizeof(v6), "%u slots", c.k_offset);
    snprintf(v7, sizeof(v7), "%.1f ms", c.diff_delay_ms);
    snprintf(v8, sizeof(v8), "%.3f", c.jain);

    const KpiSpec kpis[] = {
        { "##ntn1", "SINR (UL avg)",  v1, "link quality / adaptation", kBlue },
        { "##ntn2", "Doppler (max)",  v2, "satellite motion",          kCyan },
        { "##ntn3", "BLER DL (max)",  v3, "pre-HARQ error rate",
          blerDl >= 0.08f ? kRed : (blerDl >= 0.02f ? kAmber : kGreen) },
        { "##ntn4", "CQI (est.)",     v4, "reported or SINR-derived",  kGreen },
        { "##ntn5", "TA delay (avg)", v5, "propagation / tracking",    kAmber },
        { "##ntn6", "K offset",       v6, "NTN timing adaptation",     kViolet },
        { "##ntn7", "Diff. delay",    v7, "beam RTT spread",           kAmber },
        { "##ntn8", "Jain fairness",  v8, "DL scheduling fairness",
          c.jain >= 0.85f ? kGreen : kAmber },
    };
    drawKpiRow(kpis, 8);
    ImGui::Spacing();
    ImGui::Separator();

    // ---- realtime charts, laid out as a compact two-column grid ----
    static HoverState hs1, hs2, hs3, hs4, hs6;
    const float colGap = 10.0f;
    const float colW = (ImGui::GetContentRegionAvail().x - colGap) * 0.5f;
    const float chartH = 92.0f;

    // Row 1: Latency (SR->grant + RTT)  |  Link adaptation (SINR + MCS)
    drawNtnChart("##c1", "Latency: SR-to-Grant Delay + user-plane RTT [ms]",
                 { { "SR->grant avg", kBlue,  s.ntn_sr_avg_ms, 0.0f, 60.0f, false, " ms" },
                   { "SR->grant max", kRed,   s.ntn_sr_max_ms, 0.0f, 60.0f, false, " ms" },
                   { "RTT (channel)", kGreen, s.ntn_rtt_ms,    0.0f, 60.0f, false, " ms" } },
                 s.n, s.head, colW, chartH, hs1);
    ImGui::SameLine(0.0f, colGap);
    drawNtnChart("##c2", "Link adaptation: SINR (UL) + MCS",
                 { { "SINR", kBlue,  s.ntn_sinr, -10.0f, 30.0f, false, " dB" },
                   { "MCS",  kAmber, s.ntn_mcs,   0.0f, 28.0f, true,  "" } },
                 s.n, s.head, colW, chartH, hs2);

    // Row 2: Timing Advance (delay + drift)  |  DL buffer backlog
    drawNtnChart("##c3", "Timing Advance: propagation delay + drift rate",
                 { { "TA delay", kGreen, s.ntn_ta_val,    0.0f,  3000.0f, false, " us" },
                   { "drift",    kRed,   s.ntn_ta_drift, -50.0f, 50.0f,  true,  " us/s" } },
                 s.n, s.head, colW, chartH, hs3);
    ImGui::SameLine(0.0f, colGap);
    drawNtnChart("##c4", "DL buffer backlog (discard-timer risk)",
                 { { "backlog", kAmber, s.ntn_backlog_kb, 0.0f, 1024.0f, false, " KB" } },
                 s.n, s.head, colW, chartH, hs4);

    // Row 3: HARQ heatmap  |  PRB utilization stack
    drawHarqHeatmap(s, colW, 150.0f);
    ImGui::SameLine(0.0f, colGap);
    drawPrbStack(s, colW, 92.0f);

    // Row 4: Jain vs SE trajectory  |  RLC stall vs differential delay
    drawJainSeScatter(s, colW, 150.0f);
    ImGui::SameLine(0.0f, colGap);
    drawNtnChart("##c6", "RLC activity (out-of-window + discard) vs beam differential delay",
                 { { "RLC stall",  kRed,    s.ntn_stall,      0.0f, 50.0f, false, " pkt/s" },
                   { "diff delay", kViolet, s.ntn_diff_delay, 0.0f, 50.0f, true,  " ms" } },
                 s.n, s.head, colW, 150.0f - 34.0f, hs6);

    ImGui::Separator();

    // ---- per-UE NTN table (collapsed by default to keep the tab compact) ----
    if (ImGui::CollapsingHeader("Per-UE NTN breakdown")) {
        if (ImGui::BeginTable("ntn_ue_table", 10,
                              ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_ScrollY, ImVec2(0.0f, 200.0f))) {
            ImGui::TableSetupColumn("RNTI");
            ImGui::TableSetupColumn("SINR dB");
            ImGui::TableSetupColumn("CQI");
            ImGui::TableSetupColumn("BLER DL");
            ImGui::TableSetupColumn("TA delay");
            ImGui::TableSetupColumn("TA drift");
            ImGui::TableSetupColumn("K off");
            ImGui::TableSetupColumn("RTT ms");
            ImGui::TableSetupColumn("SR->grant ms");
            ImGui::TableSetupColumn("RLC txbuf KB");
            ImGui::TableHeadersRow();
            for (int i = 0; i < nUe; i++) {
                const Snapshot::NtnUe& u = ue[i];
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::Text("0x%04X", u.rnti);
                ImGui::TableNextColumn(); ImGui::TextColored(u.sinr_db < 0.0f ? kRed : kGreen, "%.1f", u.sinr_db);
                ImGui::TableNextColumn(); ImGui::Text("%u", u.cqi);
                ImGui::TableNextColumn();
                ImGui::TextColored(u.bler_dl >= 0.08f ? kRed : (u.bler_dl >= 0.02f ? kAmber : kGreen),
                                   "%.2f", u.bler_dl);
                ImGui::TableNextColumn(); ImGui::Text("%.1f us", u.ta_delay_us);
                ImGui::TableNextColumn(); ImGui::Text("%.2f", u.ta_drift_us_s);
                ImGui::TableNextColumn(); ImGui::Text("%u", u.k_offset);
                ImGui::TableNextColumn(); ImGui::Text("%.1f", u.rtt_ms);
                ImGui::TableNextColumn();
                if (u.sr_grant_delay_ms > 0.0f) ImGui::Text("%.1f", u.sr_grant_delay_ms);
                else ImGui::TextUnformatted("-");
                ImGui::TableNextColumn(); ImGui::Text("%.1f", u.rlc_txbuf_bytes / 1024.0f);
            }
            ImGui::EndTable();
        }
    }
}

}  // namespace (anonymous)

void RenderNTN_Metrics_Tab() {
    RenderNTN_Metrics_TabImpl();
}
