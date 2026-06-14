#include "simulation_controller.h"
#include "gui/NRResourceGrid.h"
#include "log.h"
#include <thread>

bool SimulationController::initialize(const std::string& config_path) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (model_) {
        LOG_E(TEST_MAC, "Simulation already initialized\n");
        return false;
    }
    
    model_ = nr_model_init(config_path.c_str());
    if (model_ == nullptr) {
        LOG_E(TEST_MAC, "Error initializing NR model\n");
        return false;
    }
    // nr_model_prepare(model_);

    NRResourceGrid* resource_grid = &NRResourceGrid::getInstance();
    if (resource_grid && model_->cfg && model_->cfg->gNBs) {
        for (int i = 0; i < model_->cfg->num_gNBs; i++) {
            nr_gNB_config_t *gnb_cfg = &model_->cfg->gNBs[i];
            const int num_slots_per_sf = 10;
            const int num_symbols_per_slot = 14;
            const int num_ntn_slots = gnb_cfg->mac->cellSpecificKoffset_r17 << gnb_cfg->mac->numerology;
            resource_grid->InitializeGrid(gnb_cfg->mac->scc.dl_carrierBandwidth, num_symbols_per_slot, num_slots_per_sf * (1 << gnb_cfg->mac->numerology), num_ntn_slots);

        }
    }

    
    LOG_I(TEST_MAC, "Simulation initialized successfully\n");
    return true;
}

SimulationController::~SimulationController() {
    stop();
    
    std::lock_guard<std::mutex> lock(mutex_);
    if (model_) {
        nr_model_deinit(model_);
        model_ = nullptr;
    }
    
}

void SimulationController::start() {
    if (running_) return;
    
    running_ = true;
    simulation_thread_ = std::thread(&SimulationController::simulationThread, this);
    LOG_I(TEST_MAC, "Simulation started\n");
}

void SimulationController::stop() {
    if (!running_) return;
    
    running_ = false;
    if (simulation_thread_.joinable()) {
        simulation_thread_.join();
    }
    LOG_I(TEST_MAC, "Simulation stopped\n");
}

void SimulationController::pause() {
    paused_ = true;
    step_mode_ = false;
    LOG_I(TEST_MAC, "Simulation paused\n");
}

void SimulationController::resume() {
    paused_ = false;
    step_mode_ = false;
    LOG_I(TEST_MAC, "Simulation resumed\n");
}

void SimulationController::togglePause() {
    if (paused_) {
        resume();
    } else {
        pause();
    }
}

void SimulationController::step() {
    if (paused_) {
        step_mode_ = true;
        paused_ = false;
        LOG_I(TEST_MAC, "Simulation step executed\n");
    }
}

void SimulationController::setSpeed(int multiplier) {
    speed_multiplier_ = std::max(1, multiplier);
}

void SimulationController::setTargetTick(uint64_t target) {
    target_tick_ = target;
}

void SimulationController::simulationThread() {
    LOG_I(TEST_MAC, "Simulation thread started\n");
    
    while (running_) {
        if (!paused_ || step_mode_) {
            std::lock_guard<std::mutex> lock(mutex_);
            
            if (model_) {
                nr_model_tick(model_);
                ticks_completed_++;
                
                // В пошаговом режиме возвращаемся в паузу после одного тика
                if (step_mode_ || target_tick_ == ticks_completed_) {
                    step_mode_ = false;
                    paused_ = true;
                }
            }
            
            // Контроль скорости симуляции
            if (speed_multiplier_ != 1) {
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(speed_multiplier_ * 10)
                );
            }
        } else {
            // Короткая пауза когда симуляция на паузе
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    
    LOG_I(TEST_MAC, "Simulation thread finished\n");
}