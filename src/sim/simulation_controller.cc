#include "simulation_controller.h"
#include "grid/resource_grid.h"
#include "ntn_map/ntn_map_visualizer.h"
#include "log.h"
#include <thread>
#include "src/sim/constants.h"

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
    
    NTN_MapVisualizer* ntn_map = &NTN_MapVisualizer::getInstance();
    if (ntn_map) {
        std::vector<Satellite_gNB> gnbs;
        std::vector<UserEquipment> ues;
        if (model_->cfg && model_->cfg->gNBs) {
            for (int i = 0; i < model_->cfg->num_gNBs; i++) {
                nr_gNB_config_t *gnb_cfg = &model_->cfg->gNBs[i];
                Satellite_gNB sat;
                sat.id = gnb_cfg->gNB_id;
                // TODO из конфига
                sat.altitude_km = 600.0;
                sat.latitude = 40.5302;       
                sat.longitude = 40.9204;   
                sat.inclination = DEG2RAD(53.0);
                sat.raan = DEG2RAD(45.0);
                sat.mean_anomaly_0 = 0.0;
                sat.arg_periapsis = 0.0;
                double sma = EARTH_RADIUS_KM + sat.altitude_km;
                sat.mean_motion = std::sqrt(GRAVITATIONAL_CONSTANT / (sma * sma * sma));
                sat.h3_cells = {
                    0x832b48fffffffff,  // Центральная сота: Новосибирск, Бердск, Искитим, Обь, Колывань
                    0x832b41fffffffff,  // Северная сота: Мошково, Болотное, граница с Томской областью
                    0x832b4cfffffffff,  // Северо-западная сота: Чулым, Каргат, Коченево
                    0x832b4efffffffff,  // Юго-западная сота: Ордынское, Обское море (вдхр), Краснозерское direction
                    0x832b5bfffffffff,  // Южная сота: Черепаново, Сузун, граница с Алтайским краем
                    0x832b5afffffffff,  // Юго-восточная сота: Тогучин, Маслянино, Салаирский кряж
                    0x832b49fffffffff   // Северо-восточная сота: Горный, Болотнинский р-н восточнее
                };
                gnbs.push_back(sat);
            }
        }
        ntn_map->setH3GridEnabled(true);
        ntn_map->setGroundTrackEnabled(false);
        ntn_map->setH3Resolution(3);
        if (model_->cfg && model_->cfg->UEs) {
            for (int i = 0; i < model_->cfg->num_UEs; i++) {
                nr_ue_config_t *ue_cfg = &model_->cfg->UEs[i];
                UserEquipment ue = {};
                ue.id = ue_cfg->ue_id;
                ue.is_connected = false;
                ue.latitude = 56.5402;
                ue.longitude = 82.9304;
                ues.push_back(ue);
            }
        }
        ntn_map->initialize(gnbs, ues);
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