#include <cstdio>
#include <string>
#include "sim/simulation_controller.h"
#include "log.h"

int sync_var=-1;
int config_sync_var=-1;
int sf_ahead=4;

int main(int argc, char* argv[]) {
    std::string config_path = "/home/kruffka/5g_player/configs/test_mac_rlc_1_1.json";
    if (argc > 1) config_path = argv[1];
    auto& simulator = SimulationController::getInstance();
    if (!simulator.initialize(config_path)) return -1;
    simulator.start();
    simulator.setSpeed(1000000);
    simulator.resume();
    // run ~5 seconds of wall time at high speed
    int wall_s = 5;
    if (argc > 2) wall_s = atoi(argv[2]);
    sleep(wall_s);
    printf("Ticks completed: %lu\\n", (unsigned long)simulator.getTicksCompleted());
    simulator.stop();
    return 0;
}
