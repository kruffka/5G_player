#include <cstdio>
#include <string>
#include <unistd.h>
#include <ctime>
#include "sim/simulation_controller.h"
#include "log.h"

int sync_var=-1;
int config_sync_var=-1;
int sf_ahead=4;

int main(int argc, char* argv[]) {
    std::string config_path = "/home/kruffka/5g_player/configs/test_mac_rlc_1_1.json";
    if (argc > 1) config_path = argv[1];

    // Target SIMULATION time in seconds (not wall time). Default 300 s sim
    // = 2 400 000 ticks at 8000 ticks/s (start -> zenith pass + ~10 s).
    double target_sim_s = 300.0;
    if (argc > 2) target_sim_s = atof(argv[2]);

    // Wall-clock safety timeout so a hung run cannot go on forever.
    int wall_timeout_s = 1800;
    if (argc > 3) wall_timeout_s = atoi(argv[3]);

    auto& simulator = SimulationController::getInstance();
    if (!simulator.initialize(config_path)) return -1;
    simulator.start();
    simulator.setSpeed(1000000);   // max speed: no sleeping in the sim thread
    simulator.resume();

    time_t t0 = time(NULL);
    while (simulator.getSimulationTime() < target_sim_s) {
        usleep(10000);
        if ((int)(time(NULL) - t0) > wall_timeout_s) {
            printf("\n===== RUN WALL TIMEOUT sim=%.3f s ticks=%llu =====\n",
                   simulator.getSimulationTime(),
                   (unsigned long long)simulator.getTicksCompleted());
            break;
        }
    }

    printf("\n===== RUN DONE sim=%.3f s ticks=%llu =====\n",
           simulator.getSimulationTime(),
           (unsigned long long)simulator.getTicksCompleted());
    simulator.stop();
    simulator.shutdown();
    return 0;
}
