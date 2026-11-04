// Headless simulator runner: run a scenario to a target SIMULATION time
// (seconds of simulated time, not wall time), then stop and dump the final
// counters. Speed is set to max (1.0 => no sleeping in simulationThread()).
//
// usage: run_sim <config.json> [sim_seconds=150] [wall_timeout_sec=900]
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <unistd.h>
#include <ctime>
#include "sim/simulation_controller.h"
#include "build_info.h"
#include "log.h"

int sync_var=-1;
int config_sync_var=-1;
int sf_ahead=4;

int main(int argc, char* argv[]) {
    if (argc < 2) {
        printf("usage: %s <config.json> [sim_seconds=150] [wall_timeout_sec=900]\n",
               argv[0]);
        return 1;
    }
    std::string config_path = argv[1];
    double sim_seconds    = (argc > 2) ? atof(argv[2]) : 150.0;
    int    wall_timeout_s = (argc > 3) ? atoi(argv[3]) : 900;

    /* Идентификатор прогона (хэши бинарника и конфига, дата сборки, ревизия,
     * параметры окружения) — печатается в лог до инициализации, чтобы по
     * одному логу можно было восстановить, чем именно он снят. См.
     * src/core/build_info.c. */
    sim_print_build_info(config_path.c_str(), sim_seconds);

    auto& simulator = SimulationController::getInstance();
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