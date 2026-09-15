// NTN Metrics tab: satellite-specific real-time view.
//
// Layout (fits the 1280x720 main window without scrolling anywhere):
//   * Column A: KPI grid (2 x 6 compact cells: RTT / one-way propagation /
//     k_offset / doppler / SINR / RSRP / CQI / MCS / BLER) followed by the
//     satellite ephemeris table (position, velocity, orbital elements).
//   * Column B: three rolling charts, each with its title + legend drawn inside
//     the plot area (saves one text line per chart):
//       - Doppler history (last 5 min) [Hz]
//       - Propagation delay (one-way & RTT) [ms]
//       - SINR [dB] / RSRP [dBm] / RSSI [dB]
//   * Column C: polar sky plot (azimuth / elevation) with the full pass
//     trajectory per UE + the UE selector.
//   * Bottom: per-UE table (az/el, RSRP, RSSI, SINR, CQI, MCS, RB, ch/meas BLER,
//     doppler DL/UL, RTT, delay slots). Sized to show every row of a normal
//     session; only a too small window makes it scroll internally.
//
// Sky-plot history: the pass trajectory is rebuilt from the per-second history
// rings of the snapshot (Snapshot::ue_history[].az_deg/el_deg), which the
// statistics thread (src/sim/sim_stats_collect.cc) keeps filling around the
// clock. The pass is therefore recorded even while this tab was never opened
// (previously the trail was accumulated inside the render function, so it only
// started at the moment the tab first became visible). Samples are matched
// per-UE by RNTI, so a reordered / released UE list cannot mix two trails.
//
// Data is produced by sim_stats_collect.cc every simulation slot.

#include "imgui.h"
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <algorithm>

#include "statistics_types.h"
#include "ntn_metrics.h"

namespace {

using simstats::kMaxSamples;
using simstats::kMaxNtnUe;
using simstats::kMaxNtnHistory;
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

// ---------------------------------------------------------------------------
// Snapshot ring helpers. For every ring k = 0 is the oldest sample still held,
// k = n - 1 the newest one.
// ---------------------------------------------------------------------------
static inline float ringAt(const float *ring, const Snapshot &s, int k) {
    if (s.n <= 0) return 0.0f;
    const int idx = (s.n < kMaxSamples) ? k : (s.head + k) % kMaxSamples;
    return ring[idx];
}

static inline float ntnHistoryAt(const float *ring, const Snapshot &s, int k) {
    if (s.ntn_history_n <= 0) return 0.0f;
    const int idx = (s.ntn_history_n < kMaxNtnHistory)
                        ? k
                        : (s.ntn_history_head + k) % kMaxNtnHistory;
    return ring[idx];
}

// Sample index inside the per-second history rings (same cursor convention as
// the other snapshot rings: oldest sample = history_head once the ring is full).
static inline int perSecondIdx(const Snapshot &s, int k) {
    return (s.history_n < kMaxNtnHistory) ? k : (s.history_head + k) % kMaxNtnHistory;
}

// last non-zero sample of a ring (0 when empty)
static float ringLast(const float *ring, const Snapshot &s) {
    for (int k = s.n - 1; k >= 0; k--) {
        const float v = ringAt(ring, s, k);
        if (v != 0.0f) return v;
    }
    return 0.0f;
}

// IM_COL32 keeps the alpha in the high byte: reuse a series colour with another
// opacity. Polylines are single-colour, so a per-point fade would need one
// AddLine per sample (which is what the sky plot used to do).
static inline ImU32 withAlpha(ImU32 c, int a) {
    return (c & 0x00FFFFFFu) | ((ImU32)(a & 0xFF) << 24);
}

// ---------------------------------------------------------------------------
// Rolling multi-series chart. All series share one auto-scaled y axis.
// Drawn with a single ImDrawList: no per-frame child widgets / allocations.
// ---------------------------------------------------------------------------
struct Series {
    const float *ring;
    const char  *label;
    ImU32        color;
    float        scale;          // масштабный коэффициент
};

static void drawRollingChart(const char *id, const char *title, const Snapshot &s,
                             const Series *series, int n_series,
                             const char *y_hint, float height,
                             bool long_history = false) {
    ImGui::BeginChild(id, ImVec2(0.0f, height), ImGuiChildFlags_Borders,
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

    float vmin = 0.0f, vmax = 1.0f;
    bool have = false;
    for (int si = 0; si < n_series; si++) {
        for (int k = 0; k < sample_count; k++) {
            const float v = (long_history ? ntnHistoryAt(series[si].ring, s, k)
                                          : ringAt(series[si].ring, s, k)) * series[si].scale;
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
                const float v = (long_history ? ntnHistoryAt(series[si].ring, s, k)
                                              : ringAt(series[si].ring, s, k)) * series[si].scale;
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
            const float v = (long_history ? ntnHistoryAt(series[si].ring, s, idx)
                                          : ringAt(series[si].ring, s, idx)) * series[si].scale;
            const float y = y1 - (y1 - y0) * ((v - vmin) / (vmax - vmin));
            dl->AddCircleFilled(ImVec2(sampleX, y), 3.5f, series[si].color);
        }

        char tip[512];
        int offset = std::snprintf(tip, sizeof(tip), "%s %d / %d\n",
                                    long_history ? "Second" : "Sample",
                                    idx, sample_count - 1);
        for (int si = 0; si < n_series && offset < (int)sizeof(tip); si++) {
            const float v = (long_history ? ntnHistoryAt(series[si].ring, s, idx)
                                          : ringAt(series[si].ring, s, idx)) * series[si].scale;
            offset += std::snprintf(tip + offset, sizeof(tip) - offset,
                                    "%s: %.4g\n", series[si].label, v);
        }
        ImGui::SetTooltip("%s", tip);
    }

    // Title + legend inside the plot area (replaces the old standalone text row).
    float lx = x0 + 4.0f;
    dl->AddText(ImVec2(lx, p0.y + 3.0f), IM_COL32(216, 228, 242, 255), title);
    lx += ImGui::CalcTextSize(title).x + 16.0f;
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
// Polar sky plot: azimuth around the circle, elevation as radius (90 deg =
// zenith = centre, 0 deg = horizon = rim). One coloured trail per UE, rebuilt
// from the per-second snapshot history, so a full pass is on screen right after
// the tab is opened - and stays visible while another tab is active.
// ---------------------------------------------------------------------------
static const ImU32 kUeColors[kMaxNtnUe] = {
    IM_COL32( 90, 170, 255,255), IM_COL32( 90, 230, 140,255),
    IM_COL32(255, 200,  80,255), IM_COL32(255, 100, 110,255),
    IM_COL32(190, 140, 245,255), IM_COL32( 80, 220, 230,255),
    IM_COL32(250, 150,  60,255), IM_COL32(150, 255, 200,255),
    IM_COL32(255, 130, 220,255), IM_COL32(200, 255,  90,255),
    IM_COL32(120, 120, 255,255), IM_COL32(255, 235, 130,255),
    IM_COL32( 70, 255, 170,255), IM_COL32(255,  90, 180,255),
    IM_COL32(160, 220, 255,255), IM_COL32(230, 180, 255,255)};

static inline ImVec2 skyProject(const ImVec2 &c, float R, float az_deg, float el_deg) {
    const float rr  = R * (90.0f - el_deg) / 90.0f;
    const float rad = az_deg * float(M_PI) / 180.0f;
    return ImVec2(c.x + std::sin(rad) * rr, c.y - std::cos(rad) * rr);
}

// Points submitted per UE. The history holds one sample per simulated second
// (kMaxNtnHistory = 5 min), so this cap only matters for tiny windows or if the
// history window grows later.
static const int kMaxSkyPoints = 512;

static void drawPolarSky(const Snapshot &s, float size, int selected_ue) {
    ImGui::BeginChild("polar_sky", ImVec2(size, size), ImGuiChildFlags_Borders,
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
        char lb[8];
        std::snprintf(lb, sizeof(lb), "%d", a);
        dl->AddText(ImVec2(c.x + d.x * (R + 3.0f) - 6.0f,
                           c.y + d.y * (R + 3.0f) - 8.0f), kAxisCol, lb);
    }
    dl->AddCircleFilled(c, 2.0f, kAxisCol);
    dl->AddText(ImVec2(c.x - 4.0f, p0.y + 2.0f), kAxisCol, "N");

    if (s.ntn_n_ue == 0) {
        dl->AddText(ImVec2(c.x - 40.0f, c.y - 8.0f), IM_COL32_WHITE, "No NTN UEs");
        ImGui::EndChild();
        return;
    }

    const int hist_n = s.history_n;
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const bool hovered = ImGui::IsMouseHoveringRect(p0, ImVec2(p0.x + sz.x, p0.y + sz.y), false);

    // Trail fading: one polyline per age band (a polyline has a single colour,
    // while per-point alpha would need one AddLine per sample - too expensive).
    static const int kBandAlpha[4] = {60, 120, 185, 240};
    static ImVec2 pts[kMaxSkyPoints];

    float  best_d2  = 12.0f * 12.0f;
    int    best_ue  = -1;
    int    best_age = -1;          // seconds back in the history, -1 = live point
    float  best_az  = 0.0f, best_el = 0.0f;
    ImVec2 best_pos(0.0f, 0.0f);

    for (int u = 0; u < s.ntn_n_ue && u < kMaxNtnUe; u++) {
        if (selected_ue >= 0 && u != selected_ue) continue;
        const std::uint32_t rnti = s.ntn_ue[u].rnti;
        const ImU32 col = kUeColors[u];

        // pass 1: span + number of history samples that belong to this UE
        int first_k = -1, last_k = -1, valid = 0;
        for (int k = 0; k < hist_n; k++) {
            const int hi = perSecondIdx(s, k);
            if (u >= s.ue_history_n[hi]) continue;
            const simstats::UeHistorySample &h = s.ue_history[hi][u];
            if (h.rnti != rnti || h.el_deg < 0.0f) continue;
            if (first_k < 0) first_k = k;
            last_k = k;
            valid++;
        }
        if (first_k < 0) continue;   // no recorded pass for this UE yet

        const int span   = std::max(1, last_k - first_k);
        const int stride = (valid > kMaxSkyPoints) ? (valid / kMaxSkyPoints) + 1 : 1;

        int  n = 0;                  // points currently buffered in pts[]
        int  band = -1;
        bool have_first = false, have_last = false;
        ImVec2 first_pt(0.0f, 0.0f), last_pt(0.0f, 0.0f);

        for (int k = first_k; k <= last_k; k++) {
            const int hi = perSecondIdx(s, k);
            const bool ok = (u < s.ue_history_n[hi]) &&
                            (s.ue_history[hi][u].rnti == rnti) &&
                            (s.ue_history[hi][u].el_deg >= 0.0f);
            if (!ok) {               // below the horizon / UE not in this second
                if (n >= 2) dl->AddPolyline(pts, n, withAlpha(col, kBandAlpha[band]), 0, 1.6f);
                n = 0;
                band = -1;
                continue;
            }
            if (((k - first_k) % stride) != 0) continue;

            const int b = std::min(3, ((k - first_k) * 4) / span);
            if (b != band) {
                if (n >= 2) dl->AddPolyline(pts, n, withAlpha(col, kBandAlpha[band]), 0, 1.6f);
                n = 0;
                band = b;
            }

            const float az = s.ue_history[hi][u].az_deg;
            const float el = s.ue_history[hi][u].el_deg;
            const ImVec2 pt = skyProject(c, R, az, el);
            if (n < kMaxSkyPoints) pts[n++] = pt;
            if (!have_first) { first_pt = pt; have_first = true; }
            last_pt = pt;
            have_last = true;

            if (hovered) {
                const float dx = mouse.x - pt.x, dy = mouse.y - pt.y;
                const float d2 = dx * dx + dy * dy;
                if (d2 < best_d2) {
                    best_d2 = d2; best_ue = u; best_age = last_k - k;
                    best_az = az; best_el = el; best_pos = pt;
                }
            }
        }
        if (n >= 2) dl->AddPolyline(pts, n, withAlpha(col, kBandAlpha[band]), 0, 1.6f);
        if (have_first) dl->AddCircleFilled(first_pt, 3.0f, IM_COL32(255, 255, 255, 190));

        // current position (live value) + direction arrow of the last segment
        const float live_az = s.ntn_ue[u].az_deg;
        const float live_el = s.ntn_ue[u].el_deg;
        if (live_el >= 0.0f) {
            const ImVec2 head = skyProject(c, R, live_az, live_el);
            if (have_last) {
                const ImVec2 dir(head.x - last_pt.x, head.y - last_pt.y);
                const float len = std::sqrt(dir.x * dir.x + dir.y * dir.y);
                if (len > 1.0f) {
                    const ImVec2 unit(dir.x / len, dir.y / len);
                    const ImVec2 side(-unit.y, unit.x);
                    dl->AddTriangleFilled(head,
                                          ImVec2(head.x - unit.x * 8.0f + side.x * 4.0f,
                                                 head.y - unit.y * 8.0f + side.y * 4.0f),
                                          ImVec2(head.x - unit.x * 8.0f - side.x * 4.0f,
                                                 head.y - unit.y * 8.0f - side.y * 4.0f), col);
                }
            }
            dl->AddCircle(head, 5.0f, col, 16, 2.0f);
            dl->AddCircleFilled(head, 3.5f, col);
            if (hovered) {
                const float dx = mouse.x - head.x, dy = mouse.y - head.y;
                const float d2 = dx * dx + dy * dy;
                if (d2 < best_d2) {
                    best_d2 = d2; best_ue = u; best_age = -1;
                    best_az = live_az; best_el = live_el; best_pos = head;
                }
            }
        }
    }

    // ---- hover card: current sample or a historical point of the trail ----
    if (best_ue >= 0 && hovered) {
        const float card_w = 200.0f;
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
        dl->AddCircle(best_pos, 9.0f, IM_COL32(255, 255, 255, 220), 20, 2.0f);
        dl->AddLine(ImVec2(best_pos.x - 13.0f, best_pos.y),
                    ImVec2(best_pos.x + 13.0f, best_pos.y),
                    IM_COL32(255, 255, 255, 110), 1.0f);
        dl->AddLine(ImVec2(best_pos.x, best_pos.y - 13.0f),
                    ImVec2(best_pos.x, best_pos.y + 13.0f),
                    IM_COL32(255, 255, 255, 110), 1.0f);
        dl->AddRectFilled(card_min, card_max, IM_COL32(14, 18, 27, 245), 7.0f);
        dl->AddRect(card_min, card_max, IM_COL32(110, 190, 255, 220), 7.0f, 0, 1.0f);
        dl->AddRectFilled(card_min, ImVec2(card_min.x + 4.0f, card_max.y),
                          kUeColors[best_ue], 3.0f);

        char title[64];
        std::snprintf(title, sizeof(title), "UE %d  |  %s", best_ue,
                      best_age < 0 ? "CURRENT" : "HISTORY");
        dl->AddText(ImVec2(card_min.x + 14.0f, card_min.y + 8.0f),
                    IM_COL32(235, 245, 255, 255), title);
        char values[128];
        std::snprintf(values, sizeof(values), "AZ  %6.1f deg   EL  %6.1f deg",
                      best_az, best_el);
        dl->AddText(ImVec2(card_min.x + 14.0f, card_min.y + 30.0f),
                    IM_COL32(180, 205, 225, 255), values);
        if (best_age < 0)
            std::snprintf(values, sizeof(values), "live   (trail %d s)", hist_n);
        else
            std::snprintf(values, sizeof(values), "%d s ago   (trail %d s)",
                          best_age, hist_n);
        dl->AddText(ImVec2(card_min.x + 14.0f, card_min.y + 52.0f),
                    IM_COL32(135, 155, 180, 255), values);
    }
    ImGui::EndChild();
}

// ---------------------------------------------------------------------------
// Small text helpers for the KPI grid / ephemeris block.
// ---------------------------------------------------------------------------
static void ephemerisRow(const char *k, const char *v) {
    ImGui::TextColored(kGrey, "%s", k);
    ImGui::SameLine(130.0f);
    ImGui::TextUnformatted(v);
}

// One KPI cell pair: grey label + coloured value; emits both columns of a row.
static void kpiCells(const char *l1, const char *v1, const ImVec4 &c1,
                     const char *l2, const char *v2, const ImVec4 &c2) {
    ImGui::TableNextColumn();
    ImGui::TextColored(kGrey, "%s", l1);
    ImGui::SameLine();
    ImGui::TextColored(c1, "%s", v1);
    ImGui::TableNextColumn();
    if (l2) {
        ImGui::TextColored(kGrey, "%s", l2);
        ImGui::SameLine();
        ImGui::TextColored(c2, "%s", v2);
    }
}

}  // namespace

void RenderNTN_Metrics_Tab() {
    // Reused buffer: the snapshot is ~1.6 MB, so keeping it around avoids
    // default-constructing (and re-initialising every history sample) each frame.
    static Snapshot s;
    simstats::getSnapshotInto(s);

    const ImVec2 avail   = ImGui::GetContentRegionAvail();
    const float  spacing = ImGui::GetStyle().ItemSpacing.y;
    const float  line_h  = ImGui::GetTextLineHeightWithSpacing();
    const float  row_h   = ImGui::GetTextLineHeight() + 3.0f;   // compact table row
    const int    n_ue    = std::min(s.ntn_n_ue, kMaxNtnUe);

    // ---- vertical budget: the per-UE table gets the room it needs (<= 50 %),
    //      everything else goes to the KPI / charts / sky-plot row ----
    const float want_table  = ImGui::GetFrameHeight() + 4.0f +
                              row_h * (float)std::max(n_ue, 1);
    const float table_block = std::min(want_table + line_h + spacing,
                                       std::max(avail.y * 0.5f, 80.0f));
    const float table_h     = std::max(table_block - line_h - spacing, 60.0f);
    const float top_h       = std::max(avail.y - table_block - spacing * 2.0f, 180.0f);
    const float col_a       = std::min(380.0f, avail.x * 0.32f);
    const float sky_w       = std::min(top_h, std::min(avail.x * 0.40f, 520.0f));
    const float col_b       = std::max(avail.x - col_a - sky_w - spacing * 2.0f, 240.0f);

    // Non-bordered child: with the normal window sizes the content below adds up
    // to the available height exactly; the scrollbar only shows up if the window
    // is too small to fit the layout.
    ImGui::BeginChild("NTN_Metrics_ScrollArea", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None);

    // ---------------- KPI values ----------------
    const float rtt    = ringLast(s.ntn_rtt_ms, s);
    const float dop_dl = ringLast(s.ntn_doppler_dl, s);
    const float dop_ul = ringLast(s.ntn_doppler_ul, s);
    const float sinr   = ringLast(s.ntn_sinr, s);
    const float rsrp   = ringLast(s.ntn_rsrp_dbm, s);
    const float rssi   = ringLast(s.ntn_rssi_db, s);

    float avg_cqi = 0.0f, avg_mcs = 0.0f, avg_mcs_ul = 0.0f;
    float avg_ch_dl = 0.0f, avg_ch_ul = 0.0f;
    if (n_ue > 0) {
        for (int u = 0; u < n_ue; u++) {
            const auto &d = s.ntn_ue[u];
            avg_cqi     += d.cqi;
            avg_mcs     += d.mcs;
            avg_mcs_ul  += d.mcs_ul;
            avg_ch_dl   += d.ch_bler_dl;
            avg_ch_ul   += d.ch_bler_ul;
        }
        avg_cqi     /= (float)n_ue;
        avg_mcs     /= (float)n_ue;
        avg_mcs_ul  /= (float)n_ue;
        avg_ch_dl   /= (float)n_ue;
        avg_ch_ul   /= (float)n_ue;
    }

    char kpi[12][64];
    std::snprintf(kpi[0],  sizeof(kpi[0]),  "%.3f ms", rtt);
    std::snprintf(kpi[1],  sizeof(kpi[1]),  "%.3f ms", rtt * 0.5f);
    std::snprintf(kpi[2],  sizeof(kpi[2]),  "%u slots", s.ntn.k_offset);
    std::snprintf(kpi[3],  sizeof(kpi[3]),  "%d", s.ntn_n_ue);
    std::snprintf(kpi[4],  sizeof(kpi[4]),  "%+.0f Hz", dop_dl);
    std::snprintf(kpi[5],  sizeof(kpi[5]),  "%+.0f Hz", dop_ul);
    std::snprintf(kpi[6],  sizeof(kpi[6]),  "%.1f dB", sinr);
    std::snprintf(kpi[7],  sizeof(kpi[7]),  "%.1f dBm", rsrp);
    if (n_ue > 0) {
        std::snprintf(kpi[8],  sizeof(kpi[8]),  "%.1f dBm", rssi);
        std::snprintf(kpi[9],  sizeof(kpi[9]),  "%.1f", avg_cqi);
        std::snprintf(kpi[10], sizeof(kpi[10]), "%.1f / %.1f", avg_mcs, avg_mcs_ul);
        std::snprintf(kpi[11], sizeof(kpi[11]), "%.3f / %.3f", avg_ch_dl, avg_ch_ul);
    } else {
        for (int i = 8; i < 12; i++) std::snprintf(kpi[i], sizeof(kpi[i]), "-");
    }

    // ---------------- Column A: KPI grid + ephemeris ----------------
    ImGui::BeginChild("ntn_col_a", ImVec2(col_a, top_h), ImGuiChildFlags_Borders);
    if (ImGui::BeginTable("ntn_kpi", 2, ImGuiTableFlags_SizingStretchSame |
                                       ImGuiTableFlags_NoSavedSettings)) {
        ImGui::TableNextRow();
        kpiCells("RTT", kpi[0], kCyan, "1-way", kpi[1], kBlue);
        ImGui::TableNextRow();
        kpiCells("k_offset", kpi[2], kAmber, "NTN UEs", kpi[3], kGrey);
        ImGui::TableNextRow();
        kpiCells("Dop TX/DL", kpi[4], kGreen, "Dop RX/UL", kpi[5], kOrange);
        ImGui::TableNextRow();
        kpiCells("SINR", kpi[6], kViolet, "RSRP", kpi[7], kViolet);
        ImGui::TableNextRow();
        kpiCells("RSSI", kpi[8], kViolet, "Avg CQI", kpi[9], kAmber);
        ImGui::TableNextRow();
        kpiCells("Avg MCS DL/UL", kpi[10], kGreen, "chBLER DL/UL", kpi[11], kRed);
        ImGui::EndTable();
    }

    ImGui::Separator();
    ImGui::TextColored(kBlue, "Satellite ephemeris (gNB orbit propagator)");

    const simstats::Snapshot::NtnCell &cell = s.ntn;
    char b[8][128];
    if (s.n > 0) {
        std::snprintf(b[0], sizeof(b[0]), "{%.0f, %.0f, %.0f} km",
                      cell.sat_x_km, cell.sat_y_km, cell.sat_z_km);
        std::snprintf(b[1], sizeof(b[1]), "{%.2f, %.2f, %.2f} km/s",
                      cell.sat_vx_kms, cell.sat_vy_kms, cell.sat_vz_kms);
        std::snprintf(b[2], sizeof(b[2]), "%.1f km (v = %.0f m/s)",
                      cell.sat_radius_km, cell.sat_speed_ms);
        std::snprintf(b[3], sizeof(b[3]), "lat %.3f, lon %.3f, alt %.0f km",
                      cell.sat_lat_deg, cell.sat_lon_deg, cell.sat_alt_km);
        std::snprintf(b[4], sizeof(b[4]), "a %.1f km, e %.4f, i %.1f deg",
                      cell.orb_a_km, cell.orb_ecc, cell.orb_inc_deg);
        std::snprintf(b[5], sizeof(b[5]), "RAAN %.1f deg, arg.p %.1f deg",
                      cell.orb_raan_deg, cell.orb_argp_deg);
        std::snprintf(b[6], sizeof(b[6]), "epoch %.1f s, n %.3e rad/s",
                      cell.orb_epoch_s, cell.orb_mean_motion);
        std::snprintf(b[7], sizeof(b[7]), "t %.1f s, delay %s, k %u",
                      cell.sim_time_s, cell.dynamic_delay ? "dynamic" : "static",
                      cell.k_offset);
    } else {
        for (int i = 0; i < 8; i++) std::snprintf(b[i], sizeof(b[i]), "-");
    }
    ephemerisRow("Position ECEF", b[0]);
    ephemerisRow("Velocity ECEF", b[1]);
    ephemerisRow("Orbital radius", b[2]);
    ephemerisRow("Sub-satellite", b[3]);
    ephemerisRow("Elements", b[4]);
    ephemerisRow("Orientation", b[5]);
    ephemerisRow("Epoch", b[6]);
    ephemerisRow("Sim", b[7]);
    ImGui::EndChild();

    // ---------------- Column B: the three charts ----------------
    ImGui::SameLine();
    ImGui::BeginChild("ntn_col_b", ImVec2(col_b, top_h), ImGuiChildFlags_Borders);
    {
        const float chart_h = std::max(60.0f,
            (ImGui::GetContentRegionAvail().y - spacing * 2.0f) / 3.0f);

        const Series sr_doppler[] = {
            {s.ntn_history_doppler_dl, "TX / DL", ImGui::ColorConvertFloat4ToU32(kGreen), 1.0f},
            {s.ntn_history_doppler_ul, "RX / UL", ImGui::ColorConvertFloat4ToU32(kOrange), 1.0f}};
        drawRollingChart("chart_doppler_history", "Doppler, last 5 min", s,
                         sr_doppler, 2, "Hz", chart_h, true);

        const Series sr_prop[] = {
            {s.ntn_history_prop_ms, "One-way", ImGui::ColorConvertFloat4ToU32(kCyan), 1.0f},
            {s.ntn_history_prop_ms, "RTT",     ImGui::ColorConvertFloat4ToU32(kAmber), 2.0f}};
        drawRollingChart("chart_propagation_history", "Propagation (one-way & RTT)", s,
                         sr_prop, 2, "ms", chart_h, true);

        const Series sr_radio[] = {
            {s.ntn_sinr,     "SINR dB",  ImGui::ColorConvertFloat4ToU32(kBlue),   1.0f},
            {s.ntn_rsrp_dbm, "RSRP dBm", ImGui::ColorConvertFloat4ToU32(kViolet), 1.0f},
            {s.ntn_rssi_db,  "RSSI dB",  ImGui::ColorConvertFloat4ToU32(kAmber),  1.0f}};
        drawRollingChart("chart_radio", "SINR / RSRP / RSSI", s, sr_radio, 3,
                         "dB / dBm", chart_h);
    }
    ImGui::EndChild();

    // ---------------- Column C: sky plot + UE legend ----------------
    ImGui::SameLine();
    ImGui::BeginChild("ntn_col_c", ImVec2(0.0f, top_h), ImGuiChildFlags_Borders);
    {
        const char *sky_label = g_skyUe < 0 ? "All UEs" : "Selected UE";
        ImGui::SetNextItemWidth(-1.0f);
        if (ImGui::BeginCombo("##skyplot_ue", sky_label)) {
            if (ImGui::Selectable("All UEs", g_skyUe == -1)) g_skyUe = -1;
            for (int u = 0; u < n_ue; u++) {
                char label[40];
                std::snprintf(label, sizeof(label), "UE %d (0x%04x)", u, s.ntn_ue[u].rnti);
                if (ImGui::Selectable(label, g_skyUe == u)) g_skyUe = u;
            }
            ImGui::EndCombo();
        }
        if (g_skyUe >= n_ue) g_skyUe = -1;

        const ImVec2 c_avail = ImGui::GetContentRegionAvail();
        const float side = std::max(120.0f, std::min(c_avail.x, c_avail.y));
        drawPolarSky(s, side, g_skyUe);

        // Whatever vertical room is left (wide/large windows) shows the per-UE
        // legend, so the colours on the plot are self-explanatory.
        const float rest = c_avail.y - side - spacing;
        if (rest >= 46.0f) {
            if (ImGui::BeginTable("sky_legend", 4,
                                  ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchSame |
                                  ImGuiTableFlags_NoSavedSettings)) {
                const int rows = std::min(n_ue, std::max(1, (int)((rest - 26.0f) / (row_h + 2.0f))));
                for (int u = 0; u < rows; u++) {
                    const auto &d = s.ntn_ue[u];
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    const ImVec4 c = ImGui::ColorConvertU32ToFloat4(kUeColors[u]);
                    char cid[16];
                    std::snprintf(cid, sizeof(cid), "##c%d", u);
                    ImGui::ColorButton(cid, ImVec4(c.x, c.y, c.z, 1.0f),
                                       ImGuiColorEditFlags_NoTooltip |
                                       ImGuiColorEditFlags_NoDragDrop, ImVec2(12, 12));
                    ImGui::TableNextColumn(); ImGui::Text("0x%04x", d.rnti);
                    ImGui::TableNextColumn(); ImGui::Text("%.0f/%.0f", d.az_deg, d.el_deg);
                    ImGui::TableNextColumn(); ImGui::Text("%.0f/%.0f", d.sinr_db, d.rsrp_dbm);
                }
                ImGui::EndTable();
            }
        }
    }
    ImGui::EndChild();

    // ---------------- Per-UE table (full width, sized to fit its rows) -------
    ImGui::TextColored(kBlue, "Per-UE NTN metrics");
    ImGui::SameLine();
    ImGui::TextColored(kGrey,
        "Az/El deg | RSRP/RSSI dBm | SINR dB | BLER 0..1 | Dop Hz | RTT ms | Delay slots");

    ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(4.0f, 1.0f));
    if (ImGui::BeginTable("ntn_ue", 15,
                          ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders |
                          ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY |
                          ImGuiTableFlags_SizingStretchSame,
                          ImVec2(0.0f, table_h))) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("RNTI");
        ImGui::TableSetupColumn("Az");
        ImGui::TableSetupColumn("El");
        ImGui::TableSetupColumn("RSRP");
        ImGui::TableSetupColumn("RSSI");
        ImGui::TableSetupColumn("SINR");
        ImGui::TableSetupColumn("CQI");
        ImGui::TableSetupColumn("MCS D");
        ImGui::TableSetupColumn("MCS U");
        ImGui::TableSetupColumn("chBL D");
        ImGui::TableSetupColumn("chBL U");
        ImGui::TableSetupColumn("Dop D");
        ImGui::TableSetupColumn("Dop U");
        ImGui::TableSetupColumn("RTT");
        ImGui::TableSetupColumn("Delay");
        ImGui::TableHeadersRow();

        if (s.ntn_n_ue == 0) {
            ImGui::TableNextRow();
            for (int col = 0; col < 15; ++col) {
                ImGui::TableNextColumn();
                ImGui::TextColored(kGrey, "-");
            }
        } else {
            for (int u = 0; u < n_ue; u++) {
                const simstats::Snapshot::NtnUe &d = s.ntn_ue[u];
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::Text("0x%04x", d.rnti);
                ImGui::TableNextColumn(); ImGui::Text("%.1f", d.az_deg);
                ImGui::TableNextColumn();
                ImGui::TextColored(d.el_deg > 10.0f ? kGreen
                                   : (d.el_deg > 0.0f ? kAmber : kRed),
                                   "%.1f", d.el_deg);
                ImGui::TableNextColumn(); ImGui::Text("%.1f", d.rsrp_dbm);
                ImGui::TableNextColumn(); ImGui::Text("%.1f", d.rssi_db);
                ImGui::TableNextColumn(); ImGui::Text("%.1f", d.sinr_db);
                ImGui::TableNextColumn(); ImGui::Text("%u", d.cqi);
                ImGui::TableNextColumn(); ImGui::Text("%u", d.mcs);
                ImGui::TableNextColumn(); ImGui::Text("%u", d.mcs_ul);
                ImGui::TableNextColumn(); ImGui::Text("%.3f", d.ch_bler_dl);
                ImGui::TableNextColumn(); ImGui::Text("%.3f", d.ch_bler_ul);
                ImGui::TableNextColumn(); ImGui::Text("%+.0f", d.doppler_dl_hz);
                ImGui::TableNextColumn(); ImGui::Text("%+.0f", d.doppler_ul_hz);
                ImGui::TableNextColumn(); ImGui::Text("%.3f", d.rtt_ms);
                ImGui::TableNextColumn(); ImGui::Text("%d", d.delay_slots);
            }
        }
        ImGui::EndTable();
    }
    ImGui::PopStyleVar();

    ImGui::EndChild(); // NTN_Metrics_ScrollArea
}
