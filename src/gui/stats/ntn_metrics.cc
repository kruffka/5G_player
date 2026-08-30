// NTN Metrics tab: satellite-specific real-time view.
//   * KPI row: RTT / one-way propagation / MAC delay slots / k_offset
//   * Ephemeris panel: satellite ECEF position & velocity, orbital radius,
//     sub-satellite point, orbital elements (from the gNB orbit propagator)
//   * Chart 1: Doppler DL / UL [Hz]
//   * Chart 2: SINR [dB] / RSRP [dBm] / RSSI [dB]
//   * Chart 3: polar sky plot (azimuth / elevation trails per UE)
//   * Per-UE table: az/el, RSRP, RSSI, SINR, doppler, RTT, delay slots
// Data is produced by sim_stats_collect.cc every simulation slot.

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
    if (sz.x <= 1.0f || sz.y <= 1.0f) { ImGui::EndChild(); return; }  // защита от нулевого размера

    dl->AddRectFilled(p0, ImVec2(p0.x + sz.x, p0.y + sz.y), kPlotBg, 4.0f);

    const float padL = 52.0f, padR = 8.0f, padT = 20.0f, padB = 16.0f;
    const float x0 = p0.x + padL, x1 = p0.x + sz.x - padR;
    const float y0 = p0.y + padT, y1 = p0.y + sz.y - padB;
    if (x1 - x0 < 20.0f || y1 - y0 < 10.0f) { ImGui::EndChild(); return; }

    // auto-scale over all series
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
        dl->AddText(ImVec2(x0 + 4.0f, y0 + 4.0f), IM_COL32_WHITE, "Waiting for data...");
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
            if (el < 0.0f) { have_prev = false; continue; }  // below horizon
            const float rr  = R * (90.0f - el) / 90.0f;
            const float rad = az * float(M_PI) / 180.0f;
            const ImVec2 cur(c.x + std::sin(rad) * rr, c.y - std::cos(rad) * rr);
            if (have_prev) dl->AddLine(prev, cur, col, 1.6f);
            prev = cur;
            have_prev = true;
        }
        // current position marker (freshest sample above the horizon)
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

}  // namespace

void RenderNTN_Metrics_Tab() {
    const Snapshot s = simstats::getSnapshot();

    // --- Проверка: данные ещё не собирались ---
    if (s.n == 0) {
        ImGui::TextColored(kRed, "No simulation data collected yet.");
        ImGui::TextWrapped("The NTN metrics tab will populate once the simulator starts producing statistics.");
        return;
    }

    // ---------------- KPI row ----------------
    const float rtt    = ringLast(s.ntn_rtt_ms, s);
    const float dop_dl = ringLast(s.ntn_doppler_dl, s);
    const float sinr   = ringLast(s.ntn_sinr, s);
    const float rsrp   = ringLast(s.ntn_rsrp_dbm, s);

    char v0[40], v1[40], v2[40], v3[40], v4[48];
    std::snprintf(v0, sizeof(v0), "%.3f ms", rtt);
    std::snprintf(v1, sizeof(v1), "%.3f ms", rtt * 0.5f);
    std::snprintf(v2, sizeof(v2), "%u slots", s.ntn.k_offset);
    std::snprintf(v3, sizeof(v3), "%+.1f Hz", dop_dl);
    std::snprintf(v4, sizeof(v4), "%.1f dB / %.1f dBm", sinr, rsrp);

    struct Kpi { const char *label; const char *value; ImVec4 col; };
    const Kpi kpis[5] = {
        {"RTT (2-way prop)",      v0, kCyan},
        {"One-way propagation",  v1, kBlue},
        {"k_offset (MAC delay)", v2, kAmber},
        {"Doppler DL",           v3, kGreen},
        {"SINR / RSRP",          v4, kViolet}};

    const float avail = ImGui::GetContentRegionAvail().x;
    const float cw = (avail - 4.0f * 8.0f) / 5.0f;
    for (int i = 0; i < 5; i++) {
        ImGui::BeginChild(kpis[i].label, ImVec2(cw, 52.0f), true,
                          ImGuiWindowFlags_NoScrollbar);
        ImGui::TextColored(kGrey, "%s", kpis[i].label);
        ImGui::TextColored(kpis[i].col, "%s", kpis[i].value);
        ImGui::EndChild();
        if (i < 4) ImGui::SameLine(0.0f, 8.0f);
    }

    // ---------------- Ephemeris ----------------
    if (ImGui::CollapsingHeader("Satellite ephemeris (gNB orbit propagator)",
                                ImGuiTreeNodeFlags_DefaultOpen)) {
        const simstats::Snapshot::NtnCell &n = s.ntn;
        char b[8][128];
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
    }

    // ---------------- charts ----------------
    if (ImGui::CollapsingHeader("Doppler DL / UL [Hz]", ImGuiTreeNodeFlags_DefaultOpen)) {
        const Series sr[] = {
            {s.ntn_doppler_dl, "Doppler DL", ImGui::ColorConvertFloat4ToU32(kGreen)},
            {s.ntn_doppler_ul, "Doppler UL", ImGui::ColorConvertFloat4ToU32(kOrange)}};
        drawRollingChart("chart_doppler", s, sr, 2, "Hz", 150.0f);
    }
    if (ImGui::CollapsingHeader("SINR / RSRP / RSSI", ImGuiTreeNodeFlags_DefaultOpen)) {
        const Series sr[] = {
            {s.ntn_sinr,     "SINR dB",  ImGui::ColorConvertFloat4ToU32(kBlue)},
            {s.ntn_rsrp_dbm, "RSRP dBm", ImGui::ColorConvertFloat4ToU32(kViolet)},
            {s.ntn_rssi_db,  "RSSI dB",  ImGui::ColorConvertFloat4ToU32(kAmber)}};
        drawRollingChart("chart_radio", s, sr, 3, "dB / dBm", 150.0f);
    }
    if (ImGui::CollapsingHeader("RTT / propagation delay [ms]",
                                ImGuiTreeNodeFlags_DefaultOpen)) {
        const Series sr[] = {
            {s.ntn_rtt_ms, "RTT ms", ImGui::ColorConvertFloat4ToU32(kCyan)}};
        drawRollingChart("chart_rtt", s, sr, 1, "ms", 120.0f);
    }

    // ---------------- polar sky plot ----------------
    if (ImGui::CollapsingHeader("Satellite visibility (az / el)",
                                ImGuiTreeNodeFlags_DefaultOpen)) {
        if (s.ntn_n_ue == 0) {
            ImGui::TextColored(kRed, "No NTN UEs connected.");
        } else {
            const float size = std::min(ImGui::GetContentRegionAvail().x, 380.0f);
            drawPolarSky(s, size);
        }
    }

    // ---------------- per-UE table ----------------
    if (s.ntn_n_ue > 0 &&
        ImGui::BeginTable("ntn_ue", 9,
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
        ImGui::TableSetupColumn("Dop DL [Hz]");
        ImGui::TableSetupColumn("RTT [ms]");
        ImGui::TableSetupColumn("Delay [slots]");
        ImGui::TableHeadersRow();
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
            ImGui::TableNextColumn(); ImGui::Text("%+.1f", n.doppler_dl_hz);
            ImGui::TableNextColumn(); ImGui::Text("%.3f", n.rtt_ms);
            ImGui::TableNextColumn(); ImGui::Text("%d", n.delay_slots);
        }
        ImGui::EndTable();
    }
}