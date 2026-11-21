// Headless simulator runner: run a scenario to a target SIMULATION time
// (seconds of simulated time, not wall time), then stop and dump the final
// counters. Speed is set to max (1.0 => no sleeping in simulationThread()).
//
// usage: run_sim <config.json> [sim_seconds=150] [wall_timeout_sec=900]
//                [--role gnb|ue|both] [--transport local|zmq]
//                [--gnb-ip <ip>] [--dl-port <p>] [--ul-port <p>]
//                [--timeout-ms <n>]
//
// Роль/транспорт split-режима ( §1) передаются в модель
// через окружение SIM_* ДО SimulationController::initialize(). Дефолты
// (both/local/127.0.0.1/5555/5556/60000) совпадают с монолитным поведением:
// без новых флагов прогон остаётся прежним. Если задан --role gnb|ue и транспорт
// не задан явно, выставляется zmq (both+zmq контрактом запрещён).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cerrno>
#include <climits>
#include <cmath>
#include <string>
#include <vector>
#include <unistd.h>
#include <ctime>
#include "sim/simulation_controller.h"
#include "build_info.h"
#include "log.h"

int sync_var=-1;
int config_sync_var=-1;
int sf_ahead=4;

namespace {

/* Значение окружения или дефолт (пустая строка трактуется как «не задано»). */
std::string env_or(const char *name, const char *def)
{
    const char *v = getenv(name);
    return (v && v[0] != '\0') ? std::string(v) : std::string(def);
}

/* Строгое целое: вся строка должна быть числом в [lo, hi]. */
bool parse_int(const char *s, long lo, long hi, long *out)
{
    if (s == nullptr || s[0] == '\0')
        return false;
    char *end = nullptr;
    errno = 0;
    long v = strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < lo || v > hi)
        return false;
    *out = v;
    return true;
}

void print_usage(const char *prog)
{
    printf("usage: %s <config.json> [sim_seconds=150] [wall_timeout_sec=900]\n"
           "       [--role gnb|ue|both] [--transport local|zmq]\n"
           "       [--gnb-ip <ip>] [--dl-port <p>] [--ul-port <p>]\n"
           "       [--timeout-ms <n>]\n"
           "\n"
           "  --role        model process role (SIM_ROLE), default both\n"
           "  --transport   gNB<->UE transport (SIM_TRANSPORT), default local;\n"
           "                for --role gnb|ue defaults to zmq (contract clause 1)\n"
           "  --gnb-ip      gNB address for the UE process (SIM_ZMQ_GNB_IP), default 127.0.0.1\n"
           "  --dl-port     gNB->UE port (SIM_ZMQ_DL_PORT), default 5555\n"
           "  --ul-port     UE->gNB port (SIM_ZMQ_UL_PORT), default 5556\n"
           "  --timeout-ms  blocking receive timeout (SIM_ZMQ_TIMEOUT_MS), default 60000\n",
           prog);
}

}  // namespace

int main(int argc, char *argv[])
{
    /* ---- 1. Разбор CLI: флаги --name <value> / --name=value + позиционные ---- */
    std::vector<std::string> positional;
    std::string role       = env_or("SIM_ROLE", "both");
    std::string transport  = env_or("SIM_TRANSPORT", "local");
    /* Задан ли транспорт явно (флагом или env). Если нет, для роли gnb/ue
     * выбираем zmq: контракт §1 требует gnb/ue только через zmq (both — только
     * local), поэтому `run_sim <cfg> <s> --role gnb` должен запускаться без
     * дублирования --transport. */
    bool transport_explicit = !env_or("SIM_TRANSPORT", "").empty();
    std::string gnb_ip     = env_or("SIM_ZMQ_GNB_IP", "127.0.0.1");
    std::string dl_port    = env_or("SIM_ZMQ_DL_PORT", "5555");
    std::string ul_port    = env_or("SIM_ZMQ_UL_PORT", "5556");
    std::string timeout_ms = env_or("SIM_ZMQ_TIMEOUT_MS", "60000");

    bool positional_only = false;
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];

        if (positional_only) {
            positional.push_back(arg);
            continue;
        }
        if (arg == "--") {
            positional_only = true;
            continue;
        }
        if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            return 0;
        }

        /* --name value  либо  --name=value */
        auto take_value = [&](const char *name, std::string &dst) -> bool {
            if (arg == name) {
                if (i + 1 >= argc) {
                    fprintf(stderr, "run_sim: missing value for %s\n", name);
                    print_usage(argv[0]);
                    return false;
                }
                dst = argv[++i];
                return true;
            }
            const std::string prefix = std::string(name) + "=";
            if (arg.compare(0, prefix.size(), prefix) == 0) {
                dst = arg.substr(prefix.size());
                return true;
            }
            return false;
        };

        if (take_value("--role", role) ||
            take_value("--gnb-ip", gnb_ip) ||
            take_value("--dl-port", dl_port) ||
            take_value("--ul-port", ul_port) ||
            take_value("--timeout-ms", timeout_ms)) {
            continue;
        }
        if (take_value("--transport", transport)) {
            transport_explicit = true;
            continue;
        }

        if (arg.size() > 1 && arg[0] == '-') {
            fprintf(stderr, "run_sim: unknown option: %s\n", arg.c_str());
            print_usage(argv[0]);
            return 1;
        }
        positional.push_back(arg);
    }

    if (positional.empty()) {
        print_usage(argv[0]);
        return 1;
    }
    if (positional.size() > 3) {
        fprintf(stderr, "run_sim: too many positional arguments (expected "
                        "<config> [sim_seconds] [wall_timeout_sec])\n");
        print_usage(argv[0]);
        return 1;
    }

    const std::string config_path = positional[0];
    const double sim_seconds    = (positional.size() > 1) ? atof(positional[1].c_str()) : 150.0;
    const int    wall_timeout_s = (positional.size() > 2) ? atoi(positional[2].c_str()) : 900;

    /* ---- 2. Согласование role/transport и валидация split-параметров ---- */
    /* role=gnb|ue без явного --transport: zmq (both+zmq запрещён контрактом). */
    if (!transport_explicit && (role == "gnb" || role == "ue")) {
        transport = "zmq";
    }
    if (role != "both" && role != "gnb" && role != "ue") {
        fprintf(stderr, "run_sim: --role must be gnb|ue|both (got '%s')\n", role.c_str());
        return 1;
    }
    if (transport != "local" && transport != "zmq") {
        fprintf(stderr, "run_sim: --transport must be local|zmq (got '%s')\n",
                transport.c_str());
        return 1;
    }

    long v;
    if (!parse_int(dl_port.c_str(), 1, 65535, &v)) {
        fprintf(stderr, "run_sim: --dl-port must be 1..65535 (got '%s')\n", dl_port.c_str());
        return 1;
    }
    if (!parse_int(ul_port.c_str(), 1, 65535, &v)) {
        fprintf(stderr, "run_sim: --ul-port must be 1..65535 (got '%s')\n", ul_port.c_str());
        return 1;
    }
    if (!parse_int(timeout_ms.c_str(), 0, INT_MAX, &v)) {
        fprintf(stderr, "run_sim: --timeout-ms must be >= 0 (got '%s')\n",
                timeout_ms.c_str());
        return 1;
    }
    if (gnb_ip.empty()) {
        fprintf(stderr, "run_sim: --gnb-ip must not be empty\n");
        return 1;
    }

    /* ---- 3. Окружение SIM_* до initialize() (контракт §1) ---- */
    if (setenv("SIM_ROLE", role.c_str(), 1) != 0 ||
        setenv("SIM_TRANSPORT", transport.c_str(), 1) != 0 ||
        setenv("SIM_ZMQ_GNB_IP", gnb_ip.c_str(), 1) != 0 ||
        setenv("SIM_ZMQ_DL_PORT", dl_port.c_str(), 1) != 0 ||
        setenv("SIM_ZMQ_UL_PORT", ul_port.c_str(), 1) != 0 ||
        setenv("SIM_ZMQ_TIMEOUT_MS", timeout_ms.c_str(), 1) != 0) {
        perror("run_sim: setenv");
        return 1;
    }

    /* Идентификатор прогона (хэши бинарника и конфига, дата сборки, ревизия,
     * параметры окружения) — печатается в лог до инициализации, чтобы по
     * одному логу можно было восстановить, чем именно он снят. См.
     * src/core/build_info.c. */
    sim_print_build_info(config_path.c_str(), sim_seconds);

    /* Баннер выбранного режима: tools/ab_compare.py умеет игнорировать такие
     * строки (--ignore-prefix '[split]'), а человек — проверить, что процесс
     * действительно запущен в нужной роли/транспорте. В дефолтном режиме
     * (both/local) не печатается, чтобы лог обычных прогонов не менялся. */
    if (role != "both" || transport != "local") {
        printf("[split] role=%s transport=%s", role.c_str(), transport.c_str());
        if (transport == "zmq") {
            printf(" gnb_ip=%s dl_port=%s ul_port=%s timeout_ms=%s",
                   gnb_ip.c_str(), dl_port.c_str(), ul_port.c_str(),
                   timeout_ms.c_str());
        }
        printf("\n");
    }

    auto &simulator = SimulationController::getInstance();
    if (!simulator.initialize(config_path)) {
        fprintf(stderr, "Failed to initialize simulation for %s\n",
                config_path.c_str());
        return 1;
    }

    simulator.setSpeed(1.0);   // max: no pacing
    simulator.start();
    simulator.resume();

    /* Stop at an exact tick instead of polling the (wall-clock paced) loop:
     * target = sim_seconds / slot_duration. This makes batch runs
     * reproducible — the same config always ends at the same tick, so logs
     * and counters can be diffed across code versions. */
    const double tick_s = simulator.getTickDuration();
    if (tick_s > 0.0) {
        const uint64_t target =
            (uint64_t)llround(sim_seconds / tick_s);
        simulator.setTargetTick(target);
    }

    time_t t0 = time(NULL);
    while (simulator.getSimulationTime() < sim_seconds &&
           !simulator.isPaused()) {
        usleep(10000);
        if ((int)(time(NULL) - t0) > wall_timeout_s) {
            printf("\n===== RUN WALL TIMEOUT sim=%.3f s =====\n",
                   simulator.getSimulationTime());
            break;
        }
    }

    /* Stop the sim + periodic stats threads first: the final snapshot below is
     * then taken on a quiet model and always corresponds to the same tick (the
     * periodic stats thread samples at wall-clock instants, so its delta
     * windows differ slightly between runs). */
    simulator.stop();
    simulator.collectStatsNow();

    /* Б4: [discovery] — задержка обнаружения нового абонента (t_on -> первый
     * успешный доступ). Печатается на остановленной модели, т.е. всегда по
     * последнему тику; молчит, если discovery_report не включён ни у одной UE
     * (лог старых конфигов не меняется). */
    nr_model_discovery_report(simulator.getModel());

    printf("\n===== RUN DONE sim=%.3f s ticks=%llu =====\n",
           simulator.getSimulationTime(),
           (unsigned long long)simulator.getTicksCompleted());
    printf("===== FINAL COUNTERS ABOVE THESE LINES =====\n");
    simulator.shutdown();
    return 0;
}
