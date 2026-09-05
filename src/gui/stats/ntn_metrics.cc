// NTN Metrics tab: satellite-specific real-time view.
//   * KPI row: RTT / one-way propagation / MAC delay slots / k_offset
//   * Ephemeris panel: satellite ECEF position & velocity, orbital radius,
//     sub-satellite point, orbital elements (from the gNB orbit propagator)
//   * Chart 1: Doppler DL / UL [Hz]
//   * Chart 2: SINR [dB] / RSRP [dBm] / RSSI [dB]
//   * Chart 3: polar sky plot (azimuth / elevation trails per UE)
//   * Per-UE table: az/el, RSRP, RSSI, SINR, doppler, RTT, delay slots
// Data is produced by sim_stats_collect.cc every simulation slot.
//
// Расширенная версия: добавлены CQI, MCS (DL), BLER DL/UL, RB, Dop UL,
// локальные графики высоты орбиты, азимута и элевации.

#include "imgui.h"
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <vector>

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

// Локальная история для графиков высоты, азимута и элевации
static const int kLocalHistorySize = 300;
static std::vector<float> g_altHistory;
static std::vector<float> g_azHistory;
static std::vector<float> g_elHistory;

// ring read: k = 0 is the oldest sample in the buffer
static inline float ringAt(const float *ring, const Snapshot &s, int k) {
    if (s.n <= 0) return 0.0f;
    const int idx = (s.n < kMaxSamples) ? k : (s.head + k) % kMaxSamples;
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
};

static void drawRollingChart(const char *id, const Snapshot &s,
                             const Series *series, int n_series,
                             const char *y_hint, float height) {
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

    float vmin = 0.0f, vmax = 1.0f;
    bool have = false;
    for (int si = 0; si < n_series; si++) {
        for (int k = 0; k < s.n; k++) {
            const float v = ringAt(series[si].ring, s, k);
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

    if (s.n >= 2) {
        const int pts = std::max(s.n, 2);
        for (int si = 0; si < n_series; si++) {
            ImVec2 prev(0, 0);
            for (int k = 0; k < s.n; k++) {
                const float v = ringAt(series[si].ring, s, k);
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
    if (s.n >= 2 && ImGui::IsMouseHoveringRect(ImVec2(x0, y0), ImVec2(x1, y1), false)) {
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const float frac = (mouse.x - x0) / (x1 - x0);
        int idx = (int)std::round(frac * (s.n - 1));
        if (idx < 0) idx = 0;
        if (idx >= s.n) idx = s.n - 1;

        const float sampleX = x0 + (x1 - x0) * ((float)idx / (float)(s.n - 1));
        dl->AddLine(ImVec2(sampleX, y0), ImVec2(sampleX, y1), IM_COL32(255, 255, 255, 70));

        for (int si = 0; si < n_series; si++) {
            const float v = ringAt(series[si].ring, s, idx);
            const float y = y1 - (y1 - y0) * ((v - vmin) / (vmax - vmin));
            dl->AddCircleFilled(ImVec2(sampleX, y), 3.5f, series[si].color);
        }

        char tip[512];
        int offset = std::snprintf(tip, sizeof(tip), "Sample %d / %d\n", idx, s.n - 1);
        for (int si = 0; si < n_series && offset < (int)sizeof(tip); si++) {
            const float v = ringAt(series[si].ring, s, idx);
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
// Dual‑axis chart: левая ось для первой группы серий, правая для второй.
// Подписи осей, сетка, tooltip и легенда поддерживаются.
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

    // Определение диапазонов для левой и правой осей
    float lmin = 0.0f, lmax = 1.0f;
    float rmin = 0.0f, rmax = 1.0f;
    bool lhave = false, rhave = false;
    for (int si = 0; si < n_left; si++) {
        for (int k = 0; k < s.n; k++) {
            const float v = ringAt(left_series[si].ring, s, k);
            if (!lhave) { lmin = lmax = v; lhave = true; }
            lmin = std::min(lmin, v);
            lmax = std::max(lmax, v);
        }
    }
    for (int si = 0; si < n_right; si++) {
        for (int k = 0; k < s.n; k++) {
            const float v = ringAt(right_series[si].ring, s, k);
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

    // Отрисовка сетки и подписей осей
    char buf[64];
    for (int gi = 0; gi <= 4; gi++) {
        const float gy = y0 + (y1 - y0) * gi / 4.0f;
        dl->AddLine(ImVec2(x0, gy), ImVec2(x1, gy), kGridCol);
        // Левая подпись
        std::snprintf(buf, sizeof(buf), "%.4g",
                      (double)(lmax - (lmax - lmin) * gi / 4.0f));
        dl->AddText(ImVec2(p0.x + 4.0f, gy - 8.0f), kAxisCol, buf);
        // Правая подпись
        std::snprintf(buf, sizeof(buf), "%.4g",
                      (double)(rmax - (rmax - rmin) * gi / 4.0f));
        dl->AddText(ImVec2(x1 + 4.0f, gy - 8.0f), kAxisCol, buf);
    }
    for (int gi = 0; gi <= 4; gi++) {
        const float gx = x0 + (x1 - x0) * gi / 4.0f;
        dl->AddLine(ImVec2(gx, y0), ImVec2(gx, y1), kGridCol);
    }

    // Отрисовка кривых: левые по левой оси, правые по правой
    if (s.n >= 2) {
        const int pts = std::max(s.n, 2);
        for (int si = 0; si < n_left; si++) {
            ImVec2 prev(0, 0);
            for (int k = 0; k < s.n; k++) {
                const float v = ringAt(left_series[si].ring, s, k);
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
                const float v = ringAt(right_series[si].ring, s, k);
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

    // Tooltip при наведении
    if (s.n >= 2 && ImGui::IsMouseHoveringRect(ImVec2(x0, y0), ImVec2(x1, y1), false)) {
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const float frac = (mouse.x - x0) / (x1 - x0);
        int idx = (int)std::round(frac * (s.n - 1));
        if (idx < 0) idx = 0;
        if (idx >= s.n) idx = s.n - 1;

        const float sampleX = x0 + (x1 - x0) * ((float)idx / (float)(s.n - 1));
        dl->AddLine(ImVec2(sampleX, y0), ImVec2(sampleX, y1), IM_COL32(255, 255, 255, 70));

        for (int si = 0; si < n_left; si++) {
            const float v = ringAt(left_series[si].ring, s, idx);
            const float y = y1 - (y1 - y0) * ((v - lmin) / (lmax - lmin));
            dl->AddCircleFilled(ImVec2(sampleX, y), 3.5f, left_series[si].color);
        }
        for (int si = 0; si < n_right; si++) {
            const float v = ringAt(right_series[si].ring, s, idx);
            const float y = y1 - (y1 - y0) * ((v - rmin) / (rmax - rmin));
            dl->AddCircleFilled(ImVec2(sampleX, y), 3.5f, right_series[si].color);
        }

        char tip[512];
        int offset = std::snprintf(tip, sizeof(tip), "Sample %d / %d\n", idx, s.n - 1);
        for (int si = 0; si < n_left && offset < (int)sizeof(tip); si++) {
            const float v = ringAt(left_series[si].ring, s, idx);
            offset += std::snprintf(tip + offset, sizeof(tip) - offset,
                                    "%s: %.4g\n", left_series[si].label, v);
        }
        for (int si = 0; si < n_right && offset < (int)sizeof(tip); si++) {
            const float v = ringAt(right_series[si].ring, s, idx);
            offset += std::snprintf(tip + offset, sizeof(tip) - offset,
                                    "%s: %.4g\n", right_series[si].label, v);
        }
        ImGui::SetTooltip("%s", tip);
    }

    // Легенда (все серии)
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
static void drawPolarSky(const Snapshot &s, float size) {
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

    for (int u = 0; u < s.ntn_n_ue && u < kMaxNtnUe; u++) {
        const ImU32 col = ue_colors[u];
        ImVec2 prev(0, 0);
        bool have_prev = false;
        for (int k = 0; k < s.n; k++) {
            const float az = ringAt(s.ntn_az[u], s, k);
            const float el = ringAt(s.ntn_el[u], s, k);
            if (el < 0.0f) { have_prev = false; continue; }
            const float rr  = R * (90.0f - el) / 90.0f;
            const float rad = az * float(M_PI) / 180.0f;
            const ImVec2 cur(c.x + std::sin(rad) * rr, c.y - std::cos(rad) * rr);
            if (have_prev) dl->AddLine(prev, cur, col, 1.6f);
            prev = cur;
            have_prev = true;
        }
        for (int k = s.n - 1; k >= 0; k--) {
            const float el = ringAt(s.ntn_el[u], s, k);
            if (el < 0.0f) continue;
            const float az  = ringAt(s.ntn_az[u], s, k);
            const float rr  = R * (90.0f - el) / 90.0f;
            const float rad = az * float(M_PI) / 180.0f;
            dl->AddCircleFilled(ImVec2(c.x + std::sin(rad) * rr,
                                       c.y - std::cos(rad) * rr), 4.0f, col);
            break;
        }
    }
    ImGui::EndChild();
}

static void ephemerisRow(const char *k, const char *v) {
    ImGui::TextColored(kGrey, "%s", k);
    ImGui::SameLine(150.0f);
    ImGui::TextUnformatted(v);
}

// ---------------------------------------------------------------------------
// Обновление локальной истории для графиков высоты, азимута и элевации
// ---------------------------------------------------------------------------
static void updateLocalHistory(const Snapshot &s) {
    if (s.n == 0) return;

    // Высота орбиты
    float alt = s.ntn.sat_alt_km;
    g_altHistory.push_back(alt);
    if (g_altHistory.size() > kLocalHistorySize)
        g_altHistory.erase(g_altHistory.begin());

    // Азимут и элевация: используем средние по всем UE или первый UE
    if (s.ntn_n_ue > 0) {
        float az_avg = 0.0f, el_avg = 0.0f;
        int cnt = 0;
        for (int u = 0; u < s.ntn_n_ue && u < kMaxNtnUe; u++) {
            az_avg += s.ntn_ue[u].az_deg;
            el_avg += s.ntn_ue[u].el_deg;
            cnt++;
        }
        if (cnt > 0) {
            az_avg /= cnt;
            el_avg /= cnt;
        }
        g_azHistory.push_back(az_avg);
        g_elHistory.push_back(el_avg);
    } else {
        g_azHistory.push_back(0.0f);
        g_elHistory.push_back(0.0f);
    }
    if (g_azHistory.size() > kLocalHistorySize)
        g_azHistory.erase(g_azHistory.begin());
    if (g_elHistory.size() > kLocalHistorySize)
        g_elHistory.erase(g_elHistory.begin());
}

}  // namespace

void RenderNTN_Metrics_Tab() {
    const Snapshot s = simstats::getSnapshot();

    // Обновляем локальную историю (только если есть данные)
    updateLocalHistory(s);

    // Оборачиваем всё в прокручиваемую область
    ImGui::BeginChild("NTN_Metrics_ScrollArea", ImVec2(0, 0), false,
                      ImGuiWindowFlags_AlwaysVerticalScrollbar);

    // ---------------- KPI row ----------------
    const float rtt    = ringLast(s.ntn_rtt_ms, s);
    const float dop_dl = ringLast(s.ntn_doppler_dl, s);
    const float sinr   = ringLast(s.ntn_sinr, s);
    const float rsrp   = ringLast(s.ntn_rsrp_dbm, s);

    // Средние CQI, MCS, BLER по UE
    float avg_cqi = 0.0f;
    float avg_mcs = 0.0f;
    float avg_bler_dl = 0.0f, avg_bler_ul = 0.0f;
    int ue_count = (s.ntn_n_ue < kMaxNtnUe) ? s.ntn_n_ue : kMaxNtnUe;
    if (ue_count > 0) {
        for (int u = 0; u < ue_count; u++) {
            const auto &n = s.ntn_ue[u];
            avg_cqi     += n.cqi;
            avg_mcs     += n.mcs;
            avg_bler_dl += n.bler_dl;
            avg_bler_ul += n.bler_ul;
        }
        avg_cqi     /= ue_count;
        avg_mcs     /= ue_count;
        avg_bler_dl /= ue_count;
        avg_bler_ul /= ue_count;
    }

    ImGui::TextColored(kCyan,   "RTT (2-way prop):      %.3f ms", rtt);
    ImGui::TextColored(kBlue,   "One-way propagation:   %.3f ms", rtt * 0.5f);
    ImGui::TextColored(kAmber,  "k_offset (MAC delay):  %u slots", s.ntn.k_offset);
    ImGui::TextColored(kGreen,  "Doppler DL:            %+.1f Hz", dop_dl);
    ImGui::TextColored(kViolet, "SINR / RSRP:           %.1f dB / %.1f dBm", sinr, rsrp);
    ImGui::TextColored(kGrey,   "Active NTN UEs:        %d", s.ntn_n_ue);
    if (ue_count > 0) {
        ImGui::TextColored(kAmber,  "Avg CQI:               %.1f", avg_cqi);
        ImGui::TextColored(kGreen,  "Avg MCS (DL):          %.1f", avg_mcs);
        ImGui::TextColored(kRed,    "Avg BLER DL/UL:        %.3f / %.3f", avg_bler_dl, avg_bler_ul);
    } else {
        ImGui::TextColored(kGrey, "Avg CQI:               —");
        ImGui::TextColored(kGrey, "Avg MCS (DL):          —");
        ImGui::TextColored(kGrey, "Avg BLER DL/UL:        —");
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

    // ---------------- Charts (существующие) ----------------
    ImGui::TextColored(kBlue, "Doppler DL / UL [Hz]");
    const Series sr_doppler[] = {
        {s.ntn_doppler_dl, "Doppler DL", ImGui::ColorConvertFloat4ToU32(kGreen)},
        {s.ntn_doppler_ul, "Doppler UL", ImGui::ColorConvertFloat4ToU32(kOrange)}};
    drawRollingChart("chart_doppler", s, sr_doppler, 2, "Hz", 150.0f);

    ImGui::TextColored(kBlue, "SINR / RSRP / RSSI");
    const Series sr_radio[] = {
        {s.ntn_sinr,     "SINR dB",  ImGui::ColorConvertFloat4ToU32(kBlue)},
        {s.ntn_rsrp_dbm, "RSRP dBm", ImGui::ColorConvertFloat4ToU32(kViolet)},
        {s.ntn_rssi_db,  "RSSI dB",  ImGui::ColorConvertFloat4ToU32(kAmber)}};
    drawRollingChart("chart_radio", s, sr_radio, 3, "dB / dBm", 150.0f);

    ImGui::TextColored(kBlue, "RTT / propagation delay [ms]");
    const Series sr_rtt[] = {
        {s.ntn_rtt_ms, "RTT ms", ImGui::ColorConvertFloat4ToU32(kCyan)}};
    drawRollingChart("chart_rtt", s, sr_rtt, 1, "ms", 120.0f);

    ImGui::Separator();

    // ---------------- Объединённый график: высота, азимут, элевация ----------------
    ImGui::TextColored(kBlue, "Orbit altitude & average angles (dual axis)");
    if (g_altHistory.size() >= 2) {
        Snapshot tmp;
        tmp.n = (int)g_altHistory.size();
        tmp.head = 0;
        Series left_series[] = {
            {g_altHistory.data(), "Altitude km", ImGui::ColorConvertFloat4ToU32(kOrange)}
        };
        Series right_series[] = {
            {g_azHistory.data(), "Azimuth deg", ImGui::ColorConvertFloat4ToU32(kGreen)},
            {g_elHistory.data(), "Elevation deg", ImGui::ColorConvertFloat4ToU32(kViolet)}
        };
        drawDualAxisChart("chart_alt_az_el", tmp,
                          left_series, 1,
                          right_series, 2,
                          "km", "deg", 200.0f);
    } else {
        ImGui::TextColored(kGrey, "No local history data yet");
    }

    ImGui::Separator();

    // ---------------- Polar sky plot ----------------
    ImGui::TextColored(kBlue, "Satellite visibility (az / el)");
    const float size = std::min(ImGui::GetContentRegionAvail().x, 380.0f);
    drawPolarSky(s, size);

    ImGui::Separator();

    // ---------------- Per-UE table ----------------
    ImGui::TextColored(kBlue, "Per-UE NTN metrics");
    if (ImGui::BeginTable("ntn_ue", 15,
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
        ImGui::TableSetupColumn("BLER DL");
        ImGui::TableSetupColumn("BLER UL");
        ImGui::TableSetupColumn("Dop DL [Hz]");
        ImGui::TableSetupColumn("Dop UL [Hz]");
        ImGui::TableSetupColumn("RTT [ms]");
        ImGui::TableSetupColumn("Delay [slots]");
        ImGui::TableHeadersRow();

        if (s.ntn_n_ue == 0) {
            ImGui::TableNextRow();
            for (int col = 0; col < 15; ++col) {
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
                ImGui::TableNextColumn(); ImGui::Text("%.3f", n.bler_dl);
                ImGui::TableNextColumn(); ImGui::Text("%.3f", n.bler_ul);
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