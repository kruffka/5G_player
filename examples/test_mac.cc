#include <iostream>
#include <string>
#include "sim/simulation_controller.h"
#include "log.h"

#ifdef ENABLE_GUI
#include "gui/gui.h"
#endif

/* UE-parallelisation lives on the C-model side (src/sim/model.c):
 *  - the thread pool is created once in nr_model_init()  (SIM_UE_THREADS env),
 *  - every TTI the per-UE MAC RX/TX is submitted as one task per UE and the
 *    calling thread blocks on a task_ans_t barrier (join_task_ans), so the
 *    next TTI never starts before ALL UEs of the current one finished.
 * This file only drives the SimulationController and, for reference, reports
 * the pool shape; teardown (abortTpool -> join worker threads) is done by
 * SimulationController::shutdown()/~SimulationController().
 */
int sync_var=-1; //!< protected by mutex \ref sync_mutex.
int config_sync_var=-1;
int sf_ahead=4;

int main(int argc, char *argv[]) {
    LOG_I(TEST_MAC, "5G Player starting...\n");
    // std::string config_path = "/home/kruffka/5g_player/configs/leo_mac_rlc_1_1_4.json";
    // std::string config_path = "/home/kruffka/5g_player/configs/geo_mac_rlc_1_1_1.json";
    // std::string config_path = "/home/kruffka/5g_player/configs/test_mac_rlc_1_1.json";
    // std::string config_path = "/home/kruffka/5g_player/configs/test_mac_rlc_1_10.json";
    std::string config_path = "/home/kruffka/5g_player/configs/leo_mac_rlc_1_1_4_4cc_4beam.json";
    if (argc > 1) config_path = argv[1];
    // std::string config_path = "/home/kruffka/5g_player/configs/test_geo_1gnb_10ue.json";

#ifdef ENABLE_GUI
    // Запуск GUI (неблокирующий)
    LOG_I(TEST_MAC, "Starting GUI...\n");
    main_gui(config_path.data());
#else

    // Инициализация симуляции
    auto& simulator = SimulationController::getInstance();
    if (!simulator.initialize(config_path)) {
        LOG_E(TEST_MAC, "Failed to initialize simulation\n");
        return -1;
    }

    LOG_I(TEST_MAC, "UE thread pool: %d worker(s) configured\n",
          simulator.getUEThreadCount());

    // Режим без GUI - консольное управление
    LOG_I(TEST_MAC, "Starting in console mode...\n");

    simulator.start();
    simulator.resume();

    // Простой консольный интерфейс
    std::cout << "5G Simulation running. Commands: p=pause, r=resume, s=step, q=quit\n";

    std::string command;
    while (true) {
        std::cout << "> ";
        std::getline(std::cin, command);

        if (command == "q" || command == "quit") break;
        else if (command == "p" || command == "pause") simulator.pause();
        else if (command == "r" || command == "resume") simulator.resume();
        else if (command == "s" || command == "step") simulator.step();
        else if (command == "t" || command == "toggle") simulator.togglePause();
        else if (command == "1") simulator.setSpeed(1);
        else if (command == "0.5") simulator.setSpeed(0.5);
        else if (command == "0.25") simulator.setSpeed(0.25);
        else std::cout << "Unknown command\n";

        std::cout << "Ticks: " << simulator.getTicksCompleted()
                  << ", Paused: " << (simulator.isPaused() ? "Yes" : "No")
                  << ", Speed: " << simulator.getSpeed() << "x"
                  << ", Stop at tick: " << simulator.getTargetTick() << "\n";
    }

    simulator.shutdown(); // stops the sim thread + aborts the UE thread pool
#endif

    LOG_I(TEST_MAC, "5G Player shutting down...\n");
    return 0;
}