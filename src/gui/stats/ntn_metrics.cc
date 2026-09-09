// NTN Metrics tab: satellite-specific real-time view.
//   * KPI row: RTT / one-way propagation / MAC delay slots / k_offset
//   * Ephemeris panel: satellite ECEF position & velocity, orbital radius,
//     sub-satellite point, orbital elements (from the gNB orbit propagator)
//   * Chart 1: Doppler history (last 5 min) [Hz]
//   * Chart 2: Propagation delay (one-way & RTT) [ms]
//   * Chart 3: SINR [dB] / RSRP [dBm] / RSSI [dB]
//   * Chart 4: polar sky plot (azimuth / elevation history per UE)
//   * Per-UE table: az/el, RSRP, RSSI, SINR, doppler, RTT, delay slots
// Data is produced by sim_stats_collect.cc every simulation slot.
//
// Расширенная версия: добавлены CQI, MCS (DL), BLER (chBLER и measBLER) DL/UL,
// RB, Doppler RX/TX, история положения UE на skyplot.
//
// Изменения: удалены дублирующие графики текущих Doppler и RTT,
// в график one-way propagation добавлена кривая RTT (2×one-way).

#include "imgui.h"
#include <cmath>
#include <cstdio>
#include <algorithm>

#include "statistics_types.h"
#include "ntn_metrics.h"

namespace {

using simstats::kMaxSamples;
using simstats::kMaxNtnUe;
using simstats::Snapshot;

static const ImVec4 kBlue   = ImVec4(0.33f, 0.61f, 0.97f, 1.0f);
static const ImVec4 kGreen  = ImVec4(0.34f, 0.92f, 0.56f, 1.0f);
static const ImVec4 kAmber  = ImVec4(1.00f, 0.82f, 0.35f, 1.0f);
static const ImVec4 kRed    = ImVec4(1.00f, 0.40f, 0.42f, 1.0f);
static const ImVec4 kViolet = ImVec4(0.74f, 0.54f, 0.96f, 1.0f);
static const ImVec4 kCyan   = ImVec4(0.30f, 0.85f, 0.90f, 1.0f);
static const ImVec4 kOrange = ImVec4(0.98f, 0.60f, 0.25f, 1.0f);
static const ImVec4 kGrey   = ImVec4(0.55f, 0.58f, 0.63f, 1.0f);
static const ImU32  kPlotBg   = IM_COL32(18, 22, 30, 200);
static const ImU32  kGridCol  = IM_COL32(90, 100, 120, 70);
static const ImU32  kAxisCol  = IM_COL32(140, 150, 170, 130);

static int g_skyUe = -1; // -1 = all UEs

// ---------- Буферы для полной истории az/el (пролёт) ----------
static const int kMaxSkyHistory = 20000;
static float g_sky_az_history[kMaxNtnUe][kMaxSkyHistory];
static float g_sky_el_history[kMaxNtnUe][kMaxSkyHistory];
static int   g_sky_history_len[kMaxNtnUe] = {0};
static int   g_prev_n = 0;

// ring read: k = 0 is the oldest sample in the buffer
static inline float ringAt(const float *ring, const Snapshot &s, int k) {
    if (s.n <= 0) return 0.0f;
    const int idx = (s.n < kMaxSamples) ? k : (s.head + k) % kMaxSamples;
    return ring[idx];
}

static inline float ntnHistoryAt(const float *ring, const Snapshot &s, int k) {
    if (s.ntn_history_n <= 0) return 0.0f;
    const int idx = (s.ntn_history_n < simstats::kMaxNtnHistory)
                        ? k
                        : (s.ntn_history_head + k) % simstats::kMaxNtnHistory;
    return ring[idx];
}

// last non-zero sample of a ring (0 when empty)
static float ringLast(const float *ring, const Snapshot &s) {
    for (int k = s.n - 1; k >= 0; k--) {
        const float v = ringAt(ring, s, k);
        if (v != 0.0f) return v;
    }
    return 0.0f;
}

// ---------------------------------------------------------------------------
// Rolling multi-series chart. All series share one auto-scaled y axis.
// Drawn with a single ImDrawList: no per-frame child widgets / allocations.
// ---------------------------------------------------------------------------
struct Series {
    const float *ring;
    const char  *label;
    ImU32        color;
    float        scale;          // масштабный коэффициент для значения
};

static void drawRollingChart(const char *id, const Snapshot &s,
                             const Series *series, int n_series,
                             const char *y_hint, float height,
                             bool long_history = false) {
    ImGui::BeginChild(id, ImVec2(0.0f, height), true,
                      ImGuiWindowFlags_NoScrollbar);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetWindowPos();
    const ImVec2 sz = ImGui::GetWindowSize();
    if (sz.x <= 1.0f || sz.y <= 1.0f) { ImGui::EndChild(); return; }

    dl->AddRectFilled(p0, ImVec2(p0.x + sz.x, p0.y + sz.y), kPlotBg, 4.0f);

    const float padL = 52.0f, padR = 8.0f, padT = 20.0f, padB = 16.0f;
    const float x0 = p0.x + padL, x1 = p0.x + sz.x - padR;
    const float y0 = p0.y + padT, y1 = p0.y + sz.y - padB;
    if (x1 - x0 < 20.0f || y1 - y0 < 10.0f) { ImGui::EndChild(); return; }

    const int sample_count = long_history ? s.ntn_history_n : s.n;
    const auto sampleAt = [&](const float *ring, int k) {
        return long_history ? ntnHistoryAt(ring, s, k) : ringAt(ring, s, k);
    };

    float vmin = 0.0f, vmax = 1.0f;
    bool have = false;
    for (int si = 0; si < n_series; si++) {
        for (int k = 0; k < sample_count; k++) {
            const float v = sampleAt(series[si].ring, k) * series[si].scale;
            if (!have) { vmin = vmax = v; have = true; }
            vmin = std::min(vmin, v);
            vmax = std::max(vmax, v);
        }
    }
    if (!have) { vmin = 0.0f; vmax = 1.0f; }
    if (vmax - vmin < 1e-6f) vmax = vmin + 1.0f;
    const float margin = 0.08f * (vmax - vmin);
    vmin -= margin; vmax += margin;

    char buf[32];
    for (int gi = 0; gi <= 4; gi++) {
        const float gy = y0 + (y1 - y0) * gi / 4.0f;
        dl->AddLine(ImVec2(x0, gy), ImVec2(x1, gy), kGridCol);
        std::snprintf(buf, sizeof(buf), "%.4g",
                      (double)(vmax - (vmax - vmin) * gi / 4.0f));
        dl->AddText(ImVec2(p0.x + 4.0f, gy - 8.0f), kAxisCol, buf);
    }
    for (int gi = 0; gi <= 4; gi++) {
        const float gx = x0 + (x1 - x0) * gi / 4.0f;
        dl->AddLine(ImVec2(gx, y0), ImVec2(gx, y1), kGridCol);
    }

    if (sample_count >= 2) {
        const int pts = std::max(sample_count, 2);
        for (int si = 0; si < n_series; si++) {
            ImVec2 prev(0, 0);
            for (int k = 0; k < sample_count; k++) {
                const float v = sampleAt(series[si].ring, k) * series[si].scale;
                const float fx = x0 + (x1 - x0) * ((float)k / (float)(pts - 1));
                const float fy = y1 - (y1 - y0) * ((v - vmin) / (vmax - vmin));
                const ImVec2 cur(fx, fy);
                if (k > 0) dl->AddLine(prev, cur, series[si].color, 1.5f);
                prev = cur;
            }
        }
    } else {
        dl->AddText(ImVec2(x0 + 4.0f, y0 + 4.0f), IM_COL32_WHITE, "No data yet");
    }

    // Tooltip при наведении
    if (sample_count >= 2 && ImGui::IsMouseHoveringRect(ImVec2(x0, y0), ImVec2(x1, y1), false)) {
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const float frac = (mouse.x - x0) / (x1 - x0);
        int idx = (int)std::round(frac * (sample_count - 1));
        if (idx < 0) idx = 0;
        if (idx >= sample_count) idx = sample_count - 1;

        const float sampleX = x0 + (x1 - x0) * ((float)idx / (float)(sample_count - 1));
        dl->AddLine(ImVec2(sampleX, y0), ImVec2(sampleX, y1), IM_COL32(255, 255, 255, 70));

        for (int si = 0; si < n_series; si++) {
            const float v = sampleAt(series[si].ring, idx) * series[si].scale;
            const float y = y1 - (y1 - y0) * ((v - vmin) / (vmax - vmin));
            dl->AddCircleFilled(ImVec2(sampleX, y), 3.5f, series[si].color);
        }

        char tip[512];
        int offset = std::snprintf(tip, sizeof(tip), "%s %d / %d\n",
                                    long_history ? "Second" : "Sample",
                                    idx, sample_count - 1);
        for (int si = 0; si < n_series && offset < (int)sizeof(tip); si++) {
            const float v = sampleAt(series[si].ring, idx) * series[si].scale;
            offset += std::snprintf(tip + offset, sizeof(tip) - offset,
                                    "%s: %.4g\n", series[si].label, v);
        }
        ImGui::SetTooltip("%s", tip);
    }

    float lx = x0 + 4.0f;
    for (int si = 0; si < n_series; si++) {
        dl->AddRectFilled(ImVec2(lx, p0.y + 4.0f), ImVec2(lx + 9.0f, p0.y + 13.0f),
                          series[si].color, 2.0f);
        dl->AddText(ImVec2(lx + 13.0f, p0.y + 3.0f), IM_COL32_WHITE, series[si].label);
        lx += 13.0f + ImGui::CalcTextSize(series[si].label).x + 14.0f;
    }
    if (y_hint)
        dl->AddText(ImVec2(x1 - ImGui::CalcTextSize(y_hint).x - 4.0f, y1 + 2.0f),
                    kAxisCol, y_hint);
    ImGui::EndChild();
}

// ---------------------------------------------------------------------------
// Dual‑axis chart: left axis for first group, right for second.
// (not used in current tab, kept for possible future use)
// ---------------------------------------------------------------------------
static void drawDualAxisChart(const char *id,
                              const Snapshot &s,
                              const Series *left_series, int n_left,
                              const Series *right_series, int n_right,
                              const char *left_hint, const char *right_hint,
                              float height)
{
    ImGui::BeginChild(id, ImVec2(0.0f, height), true,
                      ImGuiWindowFlags_NoScrollbar);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetWindowPos();
    const ImVec2 sz = ImGui::GetWindowSize();
    if (sz.x <= 1.0f || sz.y <= 1.0f) { ImGui::EndChild(); return; }

    dl->AddRectFilled(p0, ImVec2(p0.x + sz.x, p0.y + sz.y), kPlotBg, 4.0f);

    const float padL = 52.0f, padR = 52.0f, padT = 20.0f, padB = 16.0f;
    const float x0 = p0.x + padL, x1 = p0.x + sz.x - padR;
    const float y0 = p0.y + padT, y1 = p0.y + sz.y - padB;
    if (x1 - x0 < 20.0f || y1 - y0 < 10.0f) { ImGui::EndChild(); return; }

    float lmin = 0.0f, lmax = 1.0f;
    float rmin = 0.0f, rmax = 1.0f;
    bool lhave = false, rhave = false;
    for (int si = 0; si < n_left; si++) {
        for (int k = 0; k < s.n; k++) {
            const float v = ringAt(left_series[si].ring, s, k) * left_series[si].scale;
            if (!lhave) { lmin = lmax = v; lhave = true; }
            lmin = std::min(lmin, v);
            lmax = std::max(lmax, v);
        }
    }
    for (int si = 0; si < n_right; si++) {
        for (int k = 0; k < s.n; k++) {
            const float v = ringAt(right_series[si].ring, s, k) * right_series[si].scale;
            if (!rhave) { rmin = rmax = v; rhave = true; }
            rmin = std::min(rmin, v);
            rmax = std::max(rmax, v);
        }
    }
    if (!lhave) { lmin = 0.0f; lmax = 1.0f; }
    if (!rhave) { rmin = 0.0f; rmax = 1.0f; }
    if (lmax - lmin < 1e-6f) lmax = lmin + 1.0f;
    if (rmax - rmin < 1e-6f) rmax = rmin + 1.0f;
    const float lmargin = 0.08f * (lmax - lmin);
    const float rmargin = 0.08f * (rmax - rmin);
    lmin -= lmargin; lmax += lmargin;
    rmin -= rmargin; rmax += rmargin;

    char buf[64];
    for (int gi = 0; gi <= 4; gi++) {
        const float gy = y0 + (y1 - y0) * gi / 4.0f;
        dl->AddLine(ImVec2(x0, gy), ImVec2(x1, gy), kGridCol);
        std::snprintf(buf, sizeof(buf), "%.4g",
                      (double)(lmax - (lmax - lmin) * gi / 4.0f));
        dl->AddText(ImVec2(p0.x + 4.0f, gy - 8.0f), kAxisCol, buf);
        std::snprintf(buf, sizeof(buf), "%.4g",
                      (double)(rmax - (rmax - rmin) * gi / 4.0f));
        dl->AddText(ImVec2(x1 + 4.0f, gy - 8.0f), kAxisCol, buf);
    }
    for (int gi = 0; gi <= 4; gi++) {
        const float gx = x0 + (x1 - x0) * gi / 4.0f;
        dl->AddLine(ImVec2(gx, y0), ImVec2(gx, y1), kGridCol);
    }

    if (s.n >= 2) {
        const int pts = std::max(s.n, 2);
        for (int si = 0; si < n_left; si++) {
            ImVec2 prev(0, 0);
            for (int k = 0; k < s.n; k++) {
                const float v = ringAt(left_series[si].ring, s, k) * left_series[si].scale;
                const float fx = x0 + (x1 - x0) * ((float)k / (float)(pts - 1));
                const float fy = y1 - (y1 - y0) * ((v - lmin) / (lmax - lmin));
                const ImVec2 cur(fx, fy);
                if (k > 0) dl->AddLine(prev, cur, left_series[si].color, 1.5f);
                prev = cur;
            }
        }
        for (int si = 0; si < n_right; si++) {
            ImVec2 prev(0, 0);
            for (int k = 0; k < s.n; k++) {
                const float v = ringAt(right_series[si].ring, s, k) * right_series[si].scale;
                const float fx = x0 + (x1 - x0) * ((float)k / (float)(pts - 1));
                const float fy = y1 - (y1 - y0) * ((v - rmin) / (rmax - rmin));
                const ImVec2 cur(fx, fy);
                if (k > 0) dl->AddLine(prev, cur, right_series[si].color, 1.5f);
                prev = cur;
            }
        }
    } else {
        dl->AddText(ImVec2(x0 + 4.0f, y0 + 4.0f), IM_COL32_WHITE, "No data yet");
    }

    if (s.n >= 2 && ImGui::IsMouseHoveringRect(ImVec2(x0, y0), ImVec2(x1, y1), false)) {
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const float frac = (mouse.x - x0) / (x1 - x0);
        int idx = (int)std::round(frac * (s.n - 1));
        if (idx < 0) idx = 0;
        if (idx >= s.n) idx = s.n - 1;

        const float sampleX = x0 + (x1 - x0) * ((float)idx / (float)(s.n - 1));
        dl->AddLine(ImVec2(sampleX, y0), ImVec2(sampleX, y1), IM_COL32(255, 255, 255, 70));

        for (int si = 0; si < n_left; si++) {
            const float v = ringAt(left_series[si].ring, s, idx) * left_series[si].scale;
            const float y = y1 - (y1 - y0) * ((v - lmin) / (lmax - lmin));
            dl->AddCircleFilled(ImVec2(sampleX, y), 3.5f, left_series[si].color);
        }
        for (int si = 0; si < n_right; si++) {
            const float v = ringAt(right_series[si].ring, s, idx) * right_series[si].scale;
            const float y = y1 - (y1 - y0) * ((v - rmin) / (rmax - rmin));
            dl->AddCircleFilled(ImVec2(sampleX, y), 3.5f, right_series[si].color);
        }

        char tip[512];
        int offset = std::snprintf(tip, sizeof(tip), "Sample %d / %d\n", idx, s.n - 1);
        for (int si = 0; si < n_left && offset < (int)sizeof(tip); si++) {
            const float v = ringAt(left_series[si].ring, s, idx) * left_series[si].scale;
            offset += std::snprintf(tip + offset, sizeof(tip) - offset,
                                    "%s: %.4g\n", left_series[si].label, v);
        }
        for (int si = 0; si < n_right && offset < (int)sizeof(tip); si++) {
            const float v = ringAt(right_series[si].ring, s, idx) * right_series[si].scale;
            offset += std::snprintf(tip + offset, sizeof(tip) - offset,
                                    "%s: %.4g\n", right_series[si].label, v);
        }
        ImGui::SetTooltip("%s", tip);
    }

    float lx = x0 + 4.0f;
    for (int si = 0; si < n_left; si++) {
        dl->AddRectFilled(ImVec2(lx, p0.y + 4.0f), ImVec2(lx + 9.0f, p0.y + 13.0f),
                          left_series[si].color, 2.0f);
        dl->AddText(ImVec2(lx + 13.0f, p0.y + 3.0f), IM_COL32_WHITE, left_series[si].label);
        lx += 13.0f + ImGui::CalcTextSize(left_series[si].label).x + 14.0f;
    }
    for (int si = 0; si < n_right; si++) {
        dl->AddRectFilled(ImVec2(lx, p0.y + 4.0f), ImVec2(lx + 9.0f, p0.y + 13.0f),
                          right_series[si].color, 2.0f);
        dl->AddText(ImVec2(lx + 13.0f, p0.y + 3.0f), IM_COL32_WHITE, right_series[si].label);
        lx += 13.0f + ImGui::CalcTextSize(right_series[si].label).x + 14.0f;
    }
    if (left_hint)
        dl->AddText(ImVec2(x0 + 4.0f, y1 + 2.0f), kAxisCol, left_hint);
    if (right_hint)
        dl->AddText(ImVec2(x1 - ImGui::CalcTextSize(right_hint).x - 4.0f, y1 + 2.0f),
                    kAxisCol, right_hint);
    ImGui::EndChild();
}

// ---------------------------------------------------------------------------
// Polar sky plot: azimuth around the circle, elevation as radius
// (90 deg = zenith = centre, 0 deg = horizon = rim). One coloured trail per UE.
// ---------------------------------------------------------------------------
static void drawPolarSky(const Snapshot &s, float size, int selected_ue) {
    ImGui::BeginChild("polar_sky", ImVec2(size, size), true,
                      ImGuiWindowFlags_NoScrollbar);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetWindowPos();
    const ImVec2 sz = ImGui::GetWindowSize();
    if (sz.x <= 1.0f || sz.y <= 1.0f) { ImGui::EndChild(); return; }

    dl->AddRectFilled(p0, ImVec2(p0.x + sz.x, p0.y + sz.y), kPlotBg, 4.0f);

    const ImVec2 c(p0.x + sz.x * 0.5f, p0.y + sz.y * 0.5f);
    const float R = std::min(sz.x, sz.y) * 0.5f - 18.0f;

    const float el_rings[3] = {0.0f, 30.0f, 60.0f};
    for (int ri = 0; ri < 3; ri++) {
        const float r = R * (90.0f - el_rings[ri]) / 90.0f;
        dl->AddCircle(c, r, kGridCol, 64, 1.0f);
        char lb[8];
        std::snprintf(lb, sizeof(lb), "%.0f", el_rings[ri]);
        dl->AddText(ImVec2(c.x + 2.0f, c.y - r - 11.0f), kAxisCol, lb);
    }
    for (int a = 0; a < 360; a += 30) {
        const float rad = a * float(M_PI) / 180.0f;
        const ImVec2 d(std::sin(rad), -std::cos(rad));
        dl->AddLine(c, ImVec2(c.x + d.x * R, c.y + d.y * R), kGridCol);
        const ImVec2 dlbl(c.x + d.x * (R + 3.0f) - 6.0f,
                          c.y + d.y * (R + 3.0f) - 8.0f);
        char lb[8];
        std::snprintf(lb, sizeof(lb), "%d", a);
        dl->AddText(dlbl, kAxisCol, lb);
    }
    dl->AddCircleFilled(c, 2.0f, kAxisCol);
    dl->AddText(ImVec2(c.x - 4.0f, p0.y + 2.0f), kAxisCol, "N");

    if (s.ntn_n_ue == 0) {
        dl->AddText(ImVec2(c.x - 40.0f, c.y - 8.0f), IM_COL32_WHITE, "No NTN UEs");
        ImGui::EndChild();
        return;
    }

    static const ImU32 ue_colors[kMaxNtnUe] = {
        IM_COL32( 90, 170, 255,255), IM_COL32( 90, 230, 140,255),
        IM_COL32(255, 200,  80,255), IM_COL32(255, 100, 110,255),
        IM_COL32(190, 140, 245,255), IM_COL32( 80, 220, 230,255),
        IM_COL32(250, 150,  60,255), IM_COL32(150, 255, 200,255),
        IM_COL32(255, 130, 220,255), IM_COL32(200, 255,  90,255),
        IM_COL32(120, 120, 255,255), IM_COL32(255, 235, 130,255),
        IM_COL32( 70, 255, 170,255), IM_COL32(255,  90, 180,255),
        IM_COL32(160, 220, 255,255), IM_COL32(230, 180, 255,255)};

    float closest_dist2 = 1.0e30f;
    int closest_ue = -1;
    int closest_sample = -1;
    float closest_az = 0.0f;
    float closest_el = 0.0f;
    ImVec2 closest_point(0.0f, 0.0f);

    for (int u = 0; u < s.ntn_n_ue && u < kMaxNtnUe; u++) {
        if (selected_ue >= 0 && u != selected_ue) continue;
        const int len = g_sky_history_len[u];
        if (len == 0) continue;

        const ImU32 col = ue_colors[u];
        ImVec2 prev(0, 0);
        bool have_prev = false;
        ImVec2 first(0, 0);
        ImVec2 last(0, 0);
        int first_sample = -1;
        int last_sample = -1;

        for (int k = 0; k < len; k++) {
            const float az = g_sky_az_history[u][k];
            const float el = g_sky_el_history[u][k];
            if (el < 0.0f) { have_prev = false; continue; }
            const float rr  = R * (90.0f - el) / 90.0f;
            const float rad = az * float(M_PI) / 180.0f;
            const ImVec2 cur(c.x + std::sin(rad) * rr, c.y - std::cos(rad) * rr);
            if (have_prev) dl->AddLine(prev, cur, col, 1.6f);
            const int age = len - 1 - k;
            const int alpha = 35 + (220 * (len - age)) / std::max(len, 1);
            dl->AddCircleFilled(cur, 1.8f, IM_COL32(255, 255, 255, alpha));
            if (first_sample < 0) { first = cur; first_sample = k; }
            prev = cur;
            last = cur;
            last_sample = k;
            have_prev = true;

            const ImVec2 mouse = ImGui::GetIO().MousePos;
            const float dx = mouse.x - cur.x;
            const float dy = mouse.y - cur.y;
            const float dist2 = dx * dx + dy * dy;
            if (dist2 < closest_dist2) {
                closest_dist2 = dist2;
                closest_ue = u;
                closest_sample = k;
                closest_az = az;
                closest_el = el;
                closest_point = cur;
            }
        }

        if (first_sample >= 0) {
            dl->AddCircleFilled(first, 3.0f, IM_COL32(255, 255, 255, 190));
            dl->AddCircle(last, 5.0f, col, 16, 2.0f);
            dl->AddCircleFilled(last, 3.5f, col);
            if (last_sample > first_sample && last_sample >= 1) {
                const float prev_el = g_sky_el_history[u][last_sample - 1];
                const float prev_az = g_sky_az_history[u][last_sample - 1];
                if (prev_el >= 0.0f) {
                    const float prev_rr = R * (90.0f - prev_el) / 90.0f;
                    const float prev_rad = prev_az * float(M_PI) / 180.0f;
                    const ImVec2 prev_point(c.x + std::sin(prev_rad) * prev_rr,
                                            c.y - std::cos(prev_rad) * prev_rr);
                    const ImVec2 direction(last.x - prev_point.x, last.y - prev_point.y);
                    const float length = std::sqrt(direction.x * direction.x +
                                                   direction.y * direction.y);
                    if (length > 1.0f) {
                        const ImVec2 unit(direction.x / length, direction.y / length);
                        const ImVec2 side(-unit.y, unit.x);
                        const ImVec2 tip(last.x, last.y);
                        dl->AddTriangleFilled(tip,
                                              ImVec2(tip.x - unit.x * 8.0f + side.x * 4.0f,
                                                     tip.y - unit.y * 8.0f + side.y * 4.0f),
                                              ImVec2(tip.x - unit.x * 8.0f - side.x * 4.0f,
                                                     tip.y - unit.y * 8.0f - side.y * 4.0f), col);
                    }
                }
            }
        }
    }

    if (closest_ue >= 0 && closest_dist2 <= 12.0f * 12.0f &&
        ImGui::IsMouseHoveringRect(p0, ImVec2(p0.x + sz.x, p0.y + sz.y), false)) {
        const int age = g_sky_history_len[closest_ue] - 1 - closest_sample;
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const float card_w = 190.0f;
        const float card_h = 82.0f;
        const float gap = 14.0f;
        float card_x = mouse.x + gap;
        float card_y = mouse.y + gap;
        if (card_x + card_w > p0.x + sz.x) card_x = mouse.x - card_w - gap;
        if (card_y + card_h > p0.y + sz.y) card_y = mouse.y - card_h - gap;
        card_x = std::max(card_x, p0.x + 6.0f);
        card_y = std::max(card_y, p0.y + 6.0f);

        const ImVec2 card_min(card_x, card_y);
        const ImVec2 card_max(card_x + card_w, card_y + card_h);
        dl->AddCircle(closest_point, 9.0f, IM_COL32(255, 255, 255, 220), 20, 2.0f);
        dl->AddLine(ImVec2(closest_point.x - 13.0f, closest_point.y),
                    ImVec2(closest_point.x + 13.0f, closest_point.y),
                    IM_COL32(255, 255, 255, 110), 1.0f);
        dl->AddLine(ImVec2(closest_point.x, closest_point.y - 13.0f),
                    ImVec2(closest_point.x, closest_point.y + 13.0f),
                    IM_COL32(255, 255, 255, 110), 1.0f);
        dl->AddRectFilled(card_min, card_max, IM_COL32(14, 18, 27, 245), 7.0f);
        dl->AddRect(card_min, card_max, IM_COL32(110, 190, 255, 220), 7.0f, 0, 1.0f);
        dl->AddRectFilled(card_min, ImVec2(card_min.x + 4.0f, card_max.y),
                          ue_colors[closest_ue], 3.0f);

        char title[64];
        std::snprintf(title, sizeof(title), "UE %d  |  %s", closest_ue,
                      age == 0 ? "CURRENT" : "HISTORY");
        dl->AddText(ImVec2(card_min.x + 14.0f, card_min.y + 8.0f),
                    IM_COL32(235, 245, 255, 255), title);
        char values[128];
        std::snprintf(values, sizeof(values), "AZ  %6.1f deg   EL  %6.1f deg",
                      closest_az, closest_el);
        dl->AddText(ImVec2(card_min.x + 14.0f, card_min.y + 30.0f),
                    IM_COL32(180, 205, 225, 255), values);
        std::snprintf(values, sizeof(values), "sample %d / %d   age %d",
                      closest_sample, g_sky_history_len[closest_ue] - 1, age);
        dl->AddText(ImVec2(card_min.x + 14.0f, card_min.y + 52.0f),
                    IM_COL32(135, 155, 180, 255), values);
    }
    ImGui::EndChild();
}

static void ephemerisRow(const char *k, const char *v) {
    ImGui::TextColored(kGrey, "%s", k);
    ImGui::SameLine(150.0f);
    ImGui::TextUnformatted(v);
}

}  // namespace

void RenderNTN_Metrics_Tab() {
    const Snapshot s = simstats::getSnapshot();

    // ------ Обновление буферов истории для skyplot (пролёт) ------
    if (s.n < g_prev_n) {
        for (int u = 0; u < kMaxNtnUe; ++u)
            g_sky_history_len[u] = 0;
    }
    g_prev_n = s.n;

    if (s.n > 0) {
        for (int u = 0; u < s.ntn_n_ue && u < kMaxNtnUe; ++u) {
            float az = ringAt(s.ntn_az[u], s, s.n - 1);
            float el = ringAt(s.ntn_el[u], s, s.n - 1);
            if (g_sky_history_len[u] == 0 ||
                az != g_sky_az_history[u][g_sky_history_len[u] - 1] ||
                el != g_sky_el_history[u][g_sky_history_len[u] - 1]) {
                if (g_sky_history_len[u] < kMaxSkyHistory) {
                    g_sky_az_history[u][g_sky_history_len[u]] = az;
                    g_sky_el_history[u][g_sky_history_len[u]] = el;
                    g_sky_history_len[u]++;
                }
            }
        }
    }

    ImGui::BeginChild("NTN_Metrics_ScrollArea", ImVec2(0, 0), false,
                      ImGuiWindowFlags_AlwaysVerticalScrollbar);

    // ---------------- KPI row ----------------
    const float rtt    = ringLast(s.ntn_rtt_ms, s);
    const float dop_dl = ringLast(s.ntn_doppler_dl, s);
    const float sinr   = ringLast(s.ntn_sinr, s);
    const float rsrp   = ringLast(s.ntn_rsrp_dbm, s);

    float avg_cqi = 0.0f;
    float avg_mcs = 0.0f;
    float avg_ch_dl = 0.0f, avg_ch_ul = 0.0f;
    float avg_meas_dl = 0.0f, avg_meas_ul = 0.0f;
    int ue_count = (s.ntn_n_ue < kMaxNtnUe) ? s.ntn_n_ue : kMaxNtnUe;
    if (ue_count > 0) {
        for (int u = 0; u < ue_count; u++) {
            const auto &n = s.ntn_ue[u];
            avg_cqi     += n.cqi;
            avg_mcs     += n.mcs;
            avg_ch_dl   += n.ch_bler_dl;
            avg_ch_ul   += n.ch_bler_ul;
            avg_meas_dl += n.meas_bler_dl;
            avg_meas_ul += n.meas_bler_ul;
        }
        avg_cqi     /= ue_count;
        avg_mcs     /= ue_count;
        avg_ch_dl   /= ue_count;
        avg_ch_ul   /= ue_count;
        avg_meas_dl /= ue_count;
        avg_meas_ul /= ue_count;
    }

    ImGui::TextColored(kCyan,   "RTT (2-way prop):      %.3f ms", rtt);
    ImGui::TextColored(kBlue,   "One-way propagation:   %.3f ms", rtt * 0.5f);
    ImGui::TextColored(kAmber,  "k_offset (MAC delay):  %u slots", s.ntn.k_offset);
    const float dop_ul = ringLast(s.ntn_doppler_ul, s);
    ImGui::TextColored(kGreen,  "Doppler TX / DL:       %+.1f Hz", dop_dl);
    ImGui::TextColored(kOrange, "Doppler RX / UL:       %+.1f Hz", dop_ul);
    ImGui::TextColored(kViolet, "SINR / RSRP:           %.1f dB / %.1f dBm", sinr, rsrp);
    ImGui::TextColored(kGrey,   "Active NTN UEs:        %d", s.ntn_n_ue);
    if (ue_count > 0) {
        ImGui::TextColored(kAmber,  "Avg CQI:               %.1f", avg_cqi);
        ImGui::TextColored(kGreen,  "Avg MCS (DL):          %.1f", avg_mcs);
        ImGui::TextColored(kRed,    "Avg chBLER DL/UL:      %.3f / %.3f", avg_ch_dl, avg_ch_ul);
        ImGui::TextColored(kOrange, "Avg measBLER DL/UL:    %.3f / %.3f", avg_meas_dl, avg_meas_ul);
    } else {
        ImGui::TextColored(kGrey, "Avg CQI:               —");
        ImGui::TextColored(kGrey, "Avg MCS (DL):          —");
        ImGui::TextColored(kGrey, "Avg chBLER DL/UL:      —");
        ImGui::TextColored(kGrey, "Avg measBLER DL/UL:    —");
    }

    ImGui::Separator();

    // ---------------- Ephemeris ----------------
    ImGui::TextColored(kBlue, "Satellite ephemeris (gNB orbit propagator)");
    ImGui::Separator();

    const simstats::Snapshot::NtnCell &n = s.ntn;
    char b[8][128];

    if (s.n > 0) {
        std::snprintf(b[0], sizeof(b[0]), "{%.1f, %.1f, %.1f} km",
                      n.sat_x_km, n.sat_y_km, n.sat_z_km);
        std::snprintf(b[1], sizeof(b[1]), "{%.3f, %.3f, %.3f} km/s",
                      n.sat_vx_kms, n.sat_vy_kms, n.sat_vz_kms);
        std::snprintf(b[2], sizeof(b[2]), "%.3f km (v = %.1f m/s)",
                      n.sat_radius_km, n.sat_speed_ms);
        std::snprintf(b[3], sizeof(b[3]), "lat %.4f, lon %.4f, alt %.2f km",
                      n.sat_lat_deg, n.sat_lon_deg, n.sat_alt_km);
        std::snprintf(b[4], sizeof(b[4]), "a = %.2f km, e = %.6f, i = %.2f deg",
                      n.orb_a_km, n.orb_ecc, n.orb_inc_deg);
        std::snprintf(b[5], sizeof(b[5]), "RAAN = %.2f deg, arg.perigee = %.2f deg",
                      n.orb_raan_deg, n.orb_argp_deg);
        std::snprintf(b[6], sizeof(b[6]), "epoch = %.3f s, n = %.3e rad/s",
                      n.orb_epoch_s, n.orb_mean_motion);
        std::snprintf(b[7], sizeof(b[7]), "t = %.3f s, MAC delay: %s, k_offset = %u slots",
                      n.sim_time_s, n.dynamic_delay ? "dynamic" : "static", n.k_offset);
    } else {
        for (int i = 0; i < 8; ++i)
            std::snprintf(b[i], sizeof(b[i]), "—");
    }

    if (ImGui::BeginTable("eph", 2, ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableNextColumn();
        ephemerisRow("Position (ECEF):", b[0]);
        ephemerisRow("Velocity (ECEF):", b[1]);
        ephemerisRow("Orbital radius:", b[2]);
        ephemerisRow("Sub-satellite:", b[3]);
        ImGui::TableNextColumn();
        ephemerisRow("Elements:", b[4]);
        ephemerisRow("Orientation:", b[5]);
        ephemerisRow("Epoch:", b[6]);
        ephemerisRow("Sim:", b[7]);
        ImGui::EndTable();
    }

    ImGui::Separator();

    // ---------------- Charts ----------------
    // Doppler history (last 5 min)
    ImGui::TextColored(kBlue, "Doppler history (last 5 min) [Hz]");
    const Series sr_history_doppler[] = {
        {s.ntn_history_doppler_dl, "TX / DL", ImGui::ColorConvertFloat4ToU32(kGreen), 1.0f},
        {s.ntn_history_doppler_ul, "RX / UL", ImGui::ColorConvertFloat4ToU32(kOrange), 1.0f}};
    drawRollingChart("chart_doppler_history", s, sr_history_doppler, 2,
                     "Hz", 170.0f, true);

    // Propagation history with one-way and RTT
    ImGui::TextColored(kBlue, "Propagation delay (one-way & RTT) [ms]");
    const Series sr_prop_rtt[] = {
        {s.ntn_history_prop_ms, "One-way", ImGui::ColorConvertFloat4ToU32(kCyan), 1.0f},
        {s.ntn_history_prop_ms, "RTT",     ImGui::ColorConvertFloat4ToU32(kAmber), 2.0f}};
    drawRollingChart("chart_propagation_history", s, sr_prop_rtt, 2,
                     "ms", 150.0f, true);

    // SINR / RSRP / RSSI
    ImGui::TextColored(kBlue, "SINR / RSRP / RSSI");
    const Series sr_radio[] = {
        {s.ntn_sinr,     "SINR dB",  ImGui::ColorConvertFloat4ToU32(kBlue),   1.0f},
        {s.ntn_rsrp_dbm, "RSRP dBm", ImGui::ColorConvertFloat4ToU32(kViolet), 1.0f},
        {s.ntn_rssi_db,  "RSSI dB",  ImGui::ColorConvertFloat4ToU32(kAmber),  1.0f}};
    drawRollingChart("chart_radio", s, sr_radio, 3, "dB / dBm", 150.0f);

    ImGui::Separator();

    // ---------------- Polar sky plot ----------------
    ImGui::TextColored(kBlue, "Satellite visibility (az / el) — full pass trajectory");
    if (s.ntn_n_ue > 0) {
        const char *sky_label = g_skyUe < 0 ? "All UEs" : "Selected UE";
        if (ImGui::BeginCombo("Skyplot UE", sky_label)) {
            if (ImGui::Selectable("All UEs", g_skyUe == -1)) g_skyUe = -1;
            for (int u = 0; u < s.ntn_n_ue && u < kMaxNtnUe; u++) {
                char label[32];
                std::snprintf(label, sizeof(label), "UE %d (0x%04x)", u,
                              s.ntn_ue[u].rnti);
                if (ImGui::Selectable(label, g_skyUe == u)) g_skyUe = u;
            }
            ImGui::EndCombo();
        }
        if (g_skyUe >= s.ntn_n_ue) g_skyUe = -1;
    }
    const float size = std::min(ImGui::GetContentRegionAvail().x, 380.0f);
    drawPolarSky(s, size, g_skyUe);

    ImGui::Separator();

    // ---------------- Per-UE table ----------------
    ImGui::TextColored(kBlue, "Per-UE NTN metrics");
    if (ImGui::BeginTable("ntn_ue", 17,
                          ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders |
                          ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY,
                          ImVec2(0.0f, 240.0f))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("RNTI");
        ImGui::TableSetupColumn("Az [deg]");
        ImGui::TableSetupColumn("El [deg]");
        ImGui::TableSetupColumn("RSRP [dBm]");
        ImGui::TableSetupColumn("RSSI [dB]");
        ImGui::TableSetupColumn("SINR [dB]");
        ImGui::TableSetupColumn("CQI");
        ImGui::TableSetupColumn("MCS DL");
        ImGui::TableSetupColumn("RB");
        ImGui::TableSetupColumn("chBLER DL");
        ImGui::TableSetupColumn("chBLER UL");
        ImGui::TableSetupColumn("measBLER D");
        ImGui::TableSetupColumn("measBLER U");
        ImGui::TableSetupColumn("Dop DL [Hz]");
        ImGui::TableSetupColumn("Dop UL [Hz]");
        ImGui::TableSetupColumn("RTT [ms]");
        ImGui::TableSetupColumn("Delay [slots]");
        ImGui::TableHeadersRow();

        if (s.ntn_n_ue == 0) {
            ImGui::TableNextRow();
            for (int col = 0; col < 17; ++col) {
                ImGui::TableNextColumn();
                ImGui::TextColored(kGrey, "—");
            }
        } else {
            for (int u = 0; u < s.ntn_n_ue && u < kMaxNtnUe; u++) {
                const simstats::Snapshot::NtnUe &n = s.ntn_ue[u];
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::Text("0x%04x", n.rnti);
                ImGui::TableNextColumn(); ImGui::Text("%.1f", n.az_deg);
                ImGui::TableNextColumn();
                ImGui::TextColored(n.el_deg > 10.0f ? kGreen
                                   : (n.el_deg > 0.0f ? kAmber : kRed),
                                   "%.1f", n.el_deg);
                ImGui::TableNextColumn(); ImGui::Text("%.1f", n.rsrp_dbm);
                ImGui::TableNextColumn(); ImGui::Text("%.1f", n.rssi_db);
                ImGui::TableNextColumn(); ImGui::Text("%.1f", n.sinr_db);
                ImGui::TableNextColumn(); ImGui::Text("%u", n.cqi);
                ImGui::TableNextColumn(); ImGui::Text("%u", n.mcs);
                ImGui::TableNextColumn(); ImGui::Text("%u", n.rb_alloc);
                ImGui::TableNextColumn(); ImGui::Text("%.3f", n.ch_bler_dl);
                ImGui::TableNextColumn(); ImGui::Text("%.3f", n.ch_bler_ul);
                ImGui::TableNextColumn(); ImGui::Text("%.3f", n.meas_bler_dl);
                ImGui::TableNextColumn(); ImGui::Text("%.3f", n.meas_bler_ul);
                ImGui::TableNextColumn(); ImGui::Text("%+.1f", n.doppler_dl_hz);
                ImGui::TableNextColumn(); ImGui::Text("%+.1f", n.doppler_ul_hz);
                ImGui::TableNextColumn(); ImGui::Text("%.3f", n.rtt_ms);
                ImGui::TableNextColumn(); ImGui::Text("%d", n.delay_slots);
            }
        }
        ImGui::EndTable();
    }

    ImGui::EndChild(); // конец прокручиваемой области
}