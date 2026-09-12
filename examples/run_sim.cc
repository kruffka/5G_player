// Headless simulator runner: run a scenario to a target SIMULATION time
// (seconds of simulated time, not wall time), then stop and dump the final
// counters. Speed is set to max (1.0 => no sleeping in simulationThread()).
//
// usage: run_sim <config.json> [sim_seconds=150] [wall_timeout_sec=900]
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include <ctime>
#include "sim/simulation_controller.h"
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

    auto& simulator = SimulationController::getInstance();
    if (!simulator.initialize(config_path)) {
        fprintf(stderr, "Failed to initialize simulation for %s\n",
                config_path.c_str());
        return 1;
    }

    simulator.setSpeed(1.0);   // max: no pacing
    simulator.start();
    simulator.resume();

    time_t t0 = time(NULL);
    while (simulator.getSimulationTime() < sim_seconds) {
        usleep(10000);
        if ((int)(time(NULL) - t0) > wall_timeout_s) {
            printf("\n===== RUN WALL TIMEOUT sim=%.3f s =====\n",
                   simulator.getSimulationTime());
            break;
        }
    }

    printf("\n===== RUN DONE sim=%.3f s ticks=%llu =====\n",
           simulator.getSimulationTime(),
           (unsigned long long)simulator.getTicksCompleted());
    printf("===== FINAL COUNTERS ABOVE THESE LINES =====\n");
    simulator.stop();
    simulator.shutdown();
    return 0;
}