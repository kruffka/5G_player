// Web dashboard + socket telemetry for 5g_player.
//
// usage: web_run <config.json> [port=8080]
//
// Runs the simulation headless and serves a small HTTP/JSON API plus a static
// dashboard (web/index.html). Endpoints:
//   GET  /                 -> dashboard
//   GET  /api/stats        -> cell + per-UE telemetry (simstats::Snapshot)
//   GET  /api/state        -> paused / ticks / sim_time / speed / target
//   ANY  /api/control?cmd=pause|resume|step|toggle|speed&v=..|target&v=..
//
// The sim runs in its own thread (SimulationController); this server thread only
// reads snapshots and pushes control commands — no behaviour change to the model.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "build_info.h"
#include "cJSON.h"
#include "gui/stats/statistics_types.h"
#include "log.h"
#include "sim/simulation_controller.h"

/* Grid-occupancy counters + allocation snapshot types (C linkage). */
extern "C" {
#include "gui/grid/nr_grid_types.h"
}
#ifdef ENABLE_GUI
extern "C" {
void nr_grid_capture(int on);
int  nr_grid_snapshot_get(NRResourceGridData *out);
}
#endif

static SimulationController *g_sim = nullptr;
/* UE positions (lat, lon) parsed from the config once at startup — /api/map. */
static std::vector<std::pair<double, double>> g_ues;
/* Raw config text (served at /api/config for the Configuration tab). */
static std::string g_config_text;

static void json_add_state(cJSON *o)
{
    SimulationController &s = *g_sim;
    cJSON_AddBoolToObject(o, "paused", s.isPaused());
    cJSON_AddNumberToObject(o, "ticks", (double)s.getTicksCompleted());
    cJSON_AddNumberToObject(o, "sim_time", s.getSimulationTime());
    cJSON_AddNumberToObject(o, "speed", s.getSpeed());
    cJSON_AddNumberToObject(o, "target_tick", (double)s.getTargetTick());
}

static cJSON *build_stats(void)
{
    cJSON *o = cJSON_CreateObject();
    cJSON *st = cJSON_AddObjectToObject(o, "state");
    json_add_state(st);

    simstats::Snapshot snap = simstats::getSnapshot();
    cJSON *cell = cJSON_AddObjectToObject(o, "cell");
    const int idx = (snap.n > 0)
                        ? ((snap.head - 1 + simstats::kMaxSamples) % simstats::kMaxSamples)
                        : -1;
    cJSON_AddNumberToObject(cell, "dl_mbps", idx >= 0 ? snap.dl_mbps[idx] : 0.0);
    cJSON_AddNumberToObject(cell, "ul_mbps", idx >= 0 ? snap.ul_mbps[idx] : 0.0);
    cJSON_AddNumberToObject(cell, "peak_dl_mbps", snap.peak_dl_mbps);
    cJSON_AddNumberToObject(cell, "peak_ul_mbps", snap.peak_ul_mbps);
    cJSON_AddNumberToObject(cell, "dl_bits", snap.dl_bits);
    cJSON_AddNumberToObject(cell, "ul_bits", snap.ul_bits);
    cJSON_AddNumberToObject(cell, "n_ue", snap.n_ue);
    cJSON_AddNumberToObject(cell, "rlf", (double)snap.cell_rlf_events);
    cJSON_AddNumberToObject(cell, "bw_hz", snap.bw_hz);
    cJSON_AddNumberToObject(cell, "slot_seconds", snap.slot_seconds);

    // realtime ring (oldest..newest) for the line charts
    cJSON *hist = cJSON_AddArrayToObject(cell, "history");
    int n = snap.n;
    if (n > simstats::kMaxSamples)
        n = simstats::kMaxSamples;
    for (int i = 0; i < n; i++) {
        const int k = (snap.head + i) % simstats::kMaxSamples;
        cJSON *e = cJSON_CreateObject();
        cJSON_AddNumberToObject(e, "dl", snap.dl_mbps[k]);
        cJSON_AddNumberToObject(e, "ul", snap.ul_mbps[k]);
        cJSON_AddItemToArray(hist, e);
    }

    cJSON *ue = cJSON_AddArrayToObject(o, "ue");
    int nu = snap.n_ue;
    if (nu > simstats::kMaxUe)
        nu = simstats::kMaxUe;
    for (int i = 0; i < nu; i++) {
        cJSON *e = cJSON_CreateObject();
        cJSON_AddNumberToObject(e, "rnti", snap.ue[i].rnti);
        cJSON_AddNumberToObject(e, "dl_bits", snap.ue[i].dl_bits);
        cJSON_AddNumberToObject(e, "ul_bits", snap.ue[i].ul_bits);
        cJSON_AddItemToArray(ue, e);
    }

    /* --- NTN Metrics tab (mirrors the ImGui "NTN Metrics" tab) --- */
    cJSON *ntn = cJSON_AddObjectToObject(o, "ntn");
    cJSON_AddNumberToObject(ntn, "se_dl", snap.ntn.se_dl);
    cJSON_AddNumberToObject(ntn, "se_ul", snap.ntn.se_ul);
    cJSON_AddNumberToObject(ntn, "jain", snap.ntn.jain);
    cJSON_AddNumberToObject(ntn, "prb_data_frac", snap.ntn.prb_data_frac);
    cJSON_AddNumberToObject(ntn, "prb_free_frac", snap.ntn.prb_free_frac);
    cJSON_AddNumberToObject(ntn, "diff_delay_ms", snap.ntn.diff_delay_ms);
    cJSON_AddNumberToObject(ntn, "min_rtt_ms", snap.ntn.min_rtt_ms);
    cJSON_AddNumberToObject(ntn, "max_rtt_ms", snap.ntn.max_rtt_ms);
    cJSON_AddNumberToObject(ntn, "doppler_max_hz", snap.ntn.doppler_max_hz);
    cJSON_AddNumberToObject(ntn, "k_offset", snap.ntn.k_offset);
    cJSON_AddNumberToObject(ntn, "sat_lat_deg", snap.ntn.sat_lat_deg);
    cJSON_AddNumberToObject(ntn, "sat_lon_deg", snap.ntn.sat_lon_deg);
    cJSON_AddNumberToObject(ntn, "sat_alt_km", snap.ntn.sat_alt_km);
    cJSON_AddNumberToObject(ntn, "sim_time_s", snap.ntn.sim_time_s);

    cJSON *nue = cJSON_AddArrayToObject(o, "ntn_ue");
    int nn = snap.ntn_n_ue;
    if (nn > simstats::kMaxNtnUe)
        nn = simstats::kMaxNtnUe;
    for (int i = 0; i < nn; i++) {
        const simstats::Snapshot::NtnUe &u = snap.ntn_ue[i];
        if (!u.active)
            continue;
        cJSON *e = cJSON_CreateObject();
        cJSON_AddNumberToObject(e, "rnti", u.rnti);
        cJSON_AddNumberToObject(e, "sinr_db", u.sinr_db);
        cJSON_AddNumberToObject(e, "doppler_hz", u.doppler_hz);
        cJSON_AddNumberToObject(e, "rsrp_dbm", u.rsrp_dbm);
        cJSON_AddNumberToObject(e, "ch_bler_dl", u.ch_bler_dl);
        cJSON_AddNumberToObject(e, "mcs", u.mcs);
        cJSON_AddNumberToObject(e, "rtt_ms", u.rtt_ms);
        cJSON_AddNumberToObject(e, "az_deg", u.az_deg);
        cJSON_AddNumberToObject(e, "el_deg", u.el_deg);
        cJSON_AddNumberToObject(e, "ta_delay_us", u.ta_delay_us);
        cJSON_AddItemToArray(nue, e);
    }

    cJSON *nh = cJSON_AddArrayToObject(o, "ntn_history");
    for (int i = 0; i < n; i++) {
        const int k = (snap.head + i) % simstats::kMaxSamples;
        cJSON *e = cJSON_CreateObject();
        cJSON_AddNumberToObject(e, "sinr", snap.ntn_sinr[k]);
        cJSON_AddNumberToObject(e, "rtt", snap.ntn_rtt_ms[k]);
        cJSON_AddItemToArray(nh, e);
    }

    /* --- Grid occupancy (Resource Grid metric; PRB-symbols) --- */
    cJSON *grid = cJSON_AddObjectToObject(o, "grid");
    cJSON_AddNumberToObject(grid, "data_ps", (double)nr_mac_ovh_get_data());
    cJSON_AddNumberToObject(grid, "ovh_ps", (double)nr_mac_ovh_get_overhead());
    cJSON_AddNumberToObject(grid, "dl_total", (double)nr_mac_ovh_get_dir_total(1));
    cJSON_AddNumberToObject(grid, "ul_total", (double)nr_mac_ovh_get_dir_total(0));

    return o;
}

static std::string get_param(const std::string &q, const char *key)
{
    const std::string k = std::string(key) + "=";
    size_t p = q.find(k);
    if (p == std::string::npos)
        return "";
    p += k.size();
    size_t e = q.find('&', p);
    return q.substr(p, e == std::string::npos ? std::string::npos : e - p);
}

static bool do_control(const std::string &q)
{
    const std::string cmd = get_param(q, "cmd");
    if (cmd == "pause")
        g_sim->pause();
    else if (cmd == "resume")
        g_sim->resume();
    else if (cmd == "step")
        g_sim->step();
    else if (cmd == "toggle")
        g_sim->togglePause();
    else if (cmd == "speed")
        g_sim->setSpeed(atof(get_param(q, "v").c_str()));
    else if (cmd == "target")
        g_sim->setTargetTick(strtoull(get_param(q, "v").c_str(), nullptr, 10));
    else
        return false;
    return true;
}

static std::string read_file(const std::string &path)
{
    std::ifstream f(path, std::ios::binary);
    if (!f)
        return "";
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

/* Каталог с web/index.html: ищем относительно exe (/proc/self/exe), затем CWD.
 * exe лежит в build/examples/, поэтому repo-root = exe_dir/../.. — страница
 * находится независимо от того, откуда запущен web_run. */
static std::string find_web_root(void)
{
    char exe[4096];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
    std::string dir;
    if (n > 0) {
        exe[n] = 0;
        dir = exe;
        size_t pos = dir.rfind('/');
        if (pos != std::string::npos)
            dir = dir.substr(0, pos);
    }
    const char *cands[] = {"web", "../web", "../../web", "../../../web"};
    for (const char *c : cands) {
        std::string root = dir + "/" + c;
        std::ifstream f(root + "/index.html");
        if (f.good())
            return root;
    }
    return "web";
}

static void send_response(int fd, int code, const char *ctype, const std::string &body)
{
    char hdr[256];
    snprintf(hdr, sizeof(hdr),
             "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
             "Access-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n",
             code, code == 200 ? "OK" : "Error", ctype, body.size());
    send(fd, hdr, strlen(hdr), 0);
    if (!body.empty())
        send(fd, body.data(), body.size(), 0);
}

int main(int argc, char *argv[])
{
    if (argc < 2) {
        printf("usage: %s <config.json> [port=8080]\n", argv[0]);
        return 1;
    }
    const int port = argc > 2 ? atoi(argv[2]) : 8080;

    signal(SIGPIPE, SIG_IGN);

    sim_print_build_info(argv[1], 0.0);
    auto &sim = SimulationController::getInstance();
    if (!sim.initialize(argv[1])) {
        fprintf(stderr, "Failed to initialize simulation for %s\n", argv[1]);
        return 1;
    }
    sim.setSpeed(1.0);
    sim.start();
    sim.resume();
    g_sim = &sim;

#ifdef ENABLE_GUI
    /* Разрешаем снапшот аллокаций сетки для /api/grid (headless по умолчанию
     * выключен, чтобы не платить за UpdateGrid). */
    nr_grid_capture(1);
#endif

    /* UE positions for the map (config is static for the run). */
    {
        const std::string txt = read_file(argv[1]);
        g_config_text = txt;
        cJSON *root = cJSON_Parse(txt.c_str());
        if (root) {
            cJSON *ues = cJSON_GetObjectItem(root, "UEs");
            if (ues) {
                cJSON *it = nullptr;
                cJSON_ArrayForEach(it, ues) {
                    cJSON *la = cJSON_GetObjectItem(it, "latitude");
                    cJSON *lo = cJSON_GetObjectItem(it, "longitude");
                    g_ues.push_back({la ? la->valuedouble : 0.0,
                                     lo ? lo->valuedouble : 0.0});
                }
            }
            cJSON_Delete(root);
        }
    }

    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) {
        perror("socket");
        return 1;
    }
    int one = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons((uint16_t)port);
    if (bind(srv, (sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind");
        return 1;
    }
    listen(srv, 16);
    printf("web dashboard: http://127.0.0.1:%d/\n", port);
    fflush(stdout);

    for (;;) {
        int fd = accept(srv, nullptr, nullptr);
        if (fd < 0)
            continue;
        char buf[8192];
        ssize_t nr = read(fd, buf, sizeof(buf) - 1);
        if (nr <= 0) {
            close(fd);
            continue;
        }
        buf[nr] = 0;
        std::string req(buf);
        std::string method, path;
        size_t sp1 = req.find(' ');
        size_t sp2 = (sp1 == std::string::npos) ? std::string::npos : req.find(' ', sp1 + 1);
        if (sp1 != std::string::npos && sp2 != std::string::npos) {
            method = req.substr(0, sp1);
            path = req.substr(sp1 + 1, sp2 - sp1 - 1);
        }
        std::string q;
        size_t qp = path.find('?');
        if (qp != std::string::npos) {
            q = path.substr(qp + 1);
            path = path.substr(0, qp);
        }

        if (path == "/api/stats") {
            cJSON *o = build_stats();
            char *s = cJSON_PrintUnformatted(o);
            send_response(fd, 200, "application/json", s ? s : "{}");
            free(s);
            cJSON_Delete(o);
        } else if (path == "/api/state") {
            cJSON *o = cJSON_CreateObject();
            json_add_state(o);
            char *s = cJSON_PrintUnformatted(o);
            send_response(fd, 200, "application/json", s ? s : "{}");
            free(s);
            cJSON_Delete(o);
        } else if (path == "/api/control") {
            const bool ok = do_control(q);
            send_response(fd, 200, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false}");
        } else if (path == "/api/map") {
            cJSON *o = cJSON_CreateObject();
            simstats::Snapshot snap = simstats::getSnapshot();
            cJSON *sat = cJSON_AddObjectToObject(o, "sat");
            cJSON_AddNumberToObject(sat, "lat", snap.ntn.sat_lat_deg);
            cJSON_AddNumberToObject(sat, "lon", snap.ntn.sat_lon_deg);
            cJSON_AddNumberToObject(sat, "alt_km", snap.ntn.sat_alt_km);
            cJSON *ues = cJSON_AddArrayToObject(o, "ues");
            for (size_t i = 0; i < g_ues.size(); i++) {
                cJSON *e = cJSON_CreateObject();
                cJSON_AddNumberToObject(e, "id", (double)i);
                cJSON_AddNumberToObject(e, "lat", g_ues[i].first);
                cJSON_AddNumberToObject(e, "lon", g_ues[i].second);
                cJSON_AddItemToArray(ues, e);
            }
            char *s = cJSON_PrintUnformatted(o);
            send_response(fd, 200, "application/json", s ? s : "{}");
            free(s);
            cJSON_Delete(o);
        } else if (path == "/api/config") {
            send_response(fd, 200, "application/json",
                          g_config_text.empty() ? "{}" : g_config_text);
#ifdef ENABLE_GUI
        } else if (path == "/api/grid") {
            NRResourceGridData d;
            if (!nr_grid_snapshot_get(&d)) {
                send_response(fd, 200, "application/json", "{}");
            } else {
                cJSON *o = cJSON_CreateObject();
                cJSON_AddNumberToObject(o, "frame", d.frame);
                cJSON_AddNumberToObject(o, "slot", d.slot);
                cJSON_AddNumberToObject(o, "count", d.allocation_count);
                cJSON *arr = cJSON_AddArrayToObject(o, "alloc");
                for (int i = 0; i < d.allocation_count && i < MAX_ALLOCATIONS_PER_SLOT; i++) {
                    const NRAllocation &a = d.allocations[i];
                    cJSON *e = cJSON_CreateObject();
                    cJSON_AddNumberToObject(e, "d", a.direction);
                    cJSON_AddNumberToObject(e, "t", a.type);
                    cJSON_AddNumberToObject(e, "r", a.rnti);
                    cJSON_AddNumberToObject(e, "rb", a.start_rb);
                    cJSON_AddNumberToObject(e, "nrb", a.num_rb);
                    cJSON_AddNumberToObject(e, "sym", a.start_sym);
                    cJSON_AddNumberToObject(e, "nsym", a.num_sym);
                    cJSON_AddNumberToObject(e, "b", a.beam);
                    cJSON_AddItemToArray(arr, e);
                }
                char *s = cJSON_PrintUnformatted(o);
                send_response(fd, 200, "application/json", s ? s : "{}");
                free(s);
                cJSON_Delete(o);
            }
#endif
        } else {
            static std::string web_root = find_web_root();
            std::string file = (path == "/") ? (web_root + "/index.html") : (web_root + path);
            std::string body = read_file(file);
            if (body.empty())
                send_response(fd, 404, "text/plain", "not found");
            else
                send_response(fd, 200,
                              file.find(".js") != std::string::npos ? "application/javascript"
                              : file.find(".css") != std::string::npos ? "text/css"
                                                                       : "text/html",
                              body);
        }
        close(fd);
    }
    return 0;
}
