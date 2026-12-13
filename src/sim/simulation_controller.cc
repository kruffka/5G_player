#include "simulation_controller.h"
#ifdef ENABLE_GUI
#include "grid/resource_grid.h"
#include "ntn_map/ntn_map_visualizer.h"
#endif
#include "gui/stats/statistics_types.h"
#include "log.h"
#include <thread>
#include <cstdlib>

namespace {

/* В split-режиме ( §1) массив model->gNBs существует
 * в обоих процессах (calloc), но в role=ue все его элементы NULL. Всё, что
 * требует живого gNB (инициализация resource grid/NTN-карты, simstats::collect),
 * должно это учитывать; для role=both/gnb поведение не меняется. */
bool model_has_gnb(const nr_model_t *model)
{
    if (!model || !model->cfg || !model->gNBs)
        return false;
    for (int i = 0; i < model->cfg->num_gNBs; i++) {
        if (model->gNBs[i])
            return true;
    }
    return false;
}

}  // namespace

bool SimulationController::initialize(const std::string& config_path) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (model_) {
        LOG_E(SIM, "Simulation already initialized\n");
        return false;
    }
    
    model_ = nr_model_init(config_path.c_str());
    if (model_ == nullptr) {
        LOG_E(SIM, "Error initializing NR model\n");
        return false;
    }
    // nr_model_prepare(model_);

    time_of_tick_s_ = model_->time_of_tick_s;

#ifdef ENABLE_GUI
    NRResourceGrid* resource_grid = &NRResourceGrid::getInstance();
    if (resource_grid && model_->cfg && model_->cfg->gNBs) {
        for (int i = 0; i < model_->cfg->num_gNBs; i++) {
            nr_gNB_config_t *gnb_cfg = &model_->cfg->gNBs[i];
            /* role=ue: в этом процессе gNB нет — сетку по нему не строим. */
            if (!model_->gNBs || !model_->gNBs[i] || !gnb_cfg->mac)
                continue;
            const int num_slots_per_sf = 10;
            const int num_symbols_per_slot = 14;
            const int num_ntn_slots = gnb_cfg->mac->cellSpecificKoffset_r17 << gnb_cfg->mac->numerology;
            resource_grid->InitializeGrid(gnb_cfg->mac->scc.dl_carrierBandwidth, num_symbols_per_slot, num_slots_per_sf * (1 << gnb_cfg->mac->numerology), num_ntn_slots, gnb_cfg->mac ? gnb_cfg->mac->beam_num : 1, gnb_cfg->mac ? gnb_cfg->mac->num_cc : 1);
        }
    }
    
    NTN_MapVisualizer* ntn_map = &NTN_MapVisualizer::getInstance();
    if (ntn_map) {
        std::vector<Satellite_gNB> gnbs;
        std::vector<UserEquipment> ues;
        
        if (model_->cfg && model_->cfg->gNBs) {
            for (int i = 0; i < model_->cfg->num_gNBs; i++) {
                nr_gNB_config_t *gnb_cfg = &model_->cfg->gNBs[i];
                /* role=ue: gNB в этом процессе нет — карту по нему не строим. */
                if (!model_->gNBs || !model_->gNBs[i])
                    continue;
                nr_gnb_t* gnb = model_->gNBs[i];
                orbital_elements_t* orb = &gnb->orbit;

                gnb->altitude_km = gnb_cfg->altitude_km;
                gnb->latitude = gnb_cfg->initial_latitude;
                gnb->longitude = gnb_cfg->initial_longitude;

                Satellite_gNB sat;
                sat.id = gnb_cfg->gNB_id;
                sat.altitude_km = gnb->altitude_km ;
                sat.latitude = gnb->latitude;
                sat.longitude = gnb->longitude; 
                sat.inclination = orb->inclination;
                sat.raan = orb->raan;
                sat.mean_anomaly_0 = orb->mean_anomaly;
                sat.arg_periapsis = orb->arg_perigee;
                sat.mean_motion = orb->mean_motion;
                // Количество активных лучей gNB (связывается с H3-сотами на карте)
                sat.num_beams = (gnb_cfg->mac && gnb_cfg->mac->beam_num > 0) ? gnb_cfg->mac->beam_num : 1;
                // Обслуживаемые соты из конфига: {lat, lon, beam, time_s}
                if (gnb_cfg->mac) {
                    for (int bc = 0; bc < gnb_cfg->mac->num_beam_cells; bc++) {
                        Satellite_gNB::BeamCellCfg c;
                        c.lat = gnb_cfg->mac->beam_cells[bc].lat;
                        c.lon = gnb_cfg->mac->beam_cells[bc].lon;
                        c.beam = gnb_cfg->mac->beam_cells[bc].beam;
                        c.time_s = gnb_cfg->mac->beam_cells[bc].time_s;
                        sat.beam_cells.push_back(c);
                    }
                    sat.beam_duration_slots = gnb_cfg->mac->beam_duration;
                    if (sat.beam_duration_slots <= 0 && sat.num_beams > 1)
                        sat.beam_duration_slots = 20; // fallback как в MAC

                    // FDD: раздельные расписания обхода DL (cell_schedule_file)
                    // и UL (cell_schedule_file_ul). Индексы сот в фазах — это
                    // позиции в beam_cells.
                    sat.dl_period_slots = gnb_cfg->mac->cell_hop_period_slots;
                    for (int p = 0; p < gnb_cfg->mac->cell_hop_n_phases; p++) {
                        Satellite_gNB::BeamPhase ph;
                        ph.slots = gnb_cfg->mac->cell_hop_phase_slots[p];
                        for (int b = 0; b < sat.num_beams && b < 8; b++)
                            ph.cells[b] = gnb_cfg->mac->cell_hop_cells[p][b];
                        sat.dl_schedule.push_back(ph);
                    }
                    sat.ul_period_slots = gnb_cfg->mac->cell_hop_ul_period_slots;
                    for (int p = 0; p < gnb_cfg->mac->cell_hop_ul_n_phases; p++) {
                        Satellite_gNB::BeamPhase ph;
                        ph.slots = gnb_cfg->mac->cell_hop_ul_phase_slots[p];
                        for (int b = 0; b < sat.num_beams && b < 8; b++)
                            ph.cells[b] = gnb_cfg->mac->cell_hop_ul_cells[p][b];
                        sat.ul_schedule.push_back(ph);
                    }
                }
                sat.slot_duration_s = time_of_tick_s_;
                // Полная копия орбиты для отрисовки трека (ECI->ECEF->LLA)
                sat.orbit = *orb;
                // sat.h3_cells = {
                //     0x832b48fffffffff,  // Центральная сота: Новосибирск, Бердск, Искитим, Обь, Колывань
                //     0x832b41fffffffff,  // Северная сота: Мошково, Болотное, граница с Томской областью
                //     0x832b4cfffffffff,  // Северо-западная сота: Чулым, Каргат, Коченево
                //     0x832b4efffffffff,  // Юго-западная сота: Ордынское, Обское море (вдхр), Краснозерское direction
                //     0x832b5bfffffffff,  // Южная сота: Черепаново, Сузун, граница с Алтайским краем
                //     0x832b5afffffffff,  // Юго-восточная сота: Тогучин, Маслянино, Салаирский кряж
                //     0x832b49fffffffff   // Северо-восточная сота: Горный, Болотнинский р-н восточнее
                // };
                gnbs.push_back(sat);
            }
        }
        
        if (model_->cfg && model_->cfg->UEs) {
            for (int i = 0; i < model_->cfg->num_UEs; i++) {
                nr_ue_config_t *ue_cfg = &model_->cfg->UEs[i];
                UserEquipment ue = {};
                ue.id = ue_cfg->ue_id;
                ue.is_connected = false;
                ue.latitude = ue_cfg->latitude;
                ue.longitude = ue_cfg->longitude;
                ues.push_back(ue);
            }
        }
        ntn_map->initialize(gnbs, ues);
        ntn_map->setH3GridEnabled(true);
        ntn_map->setGroundTrackEnabled(true);
        // Покрытие луча по размеру ≈ H3 res 4 (res 3 заметно крупнее луча).
        ntn_map->setH3Resolution(4);
    }
#endif

    // SIB19: эфемериды из орбитальных элементов конфига (не из ntn_ephemeris.position*)
    if (model_->cfg && model_->cfg->gNBs && model_->gNBs) {
        for (int i = 0; i < model_->cfg->num_gNBs; i++) {
            nr_gnb_t *gnb = model_->gNBs[i];
            if (gnb) {
                nr_gnb_update_sib19_ephemeris(gnb, 0.0);
            }
        }
    }

    LOG_I(SIM, "Simulation initialized successfully\n");
    return true;
}

SimulationController::~SimulationController() {
    shutdown();
}

/* Idempotent teardown: stop the simulation thread, then deinitialize the model.
 * nr_model_deinit() aborts the UE thread pool (joins all workers) before it
 * frees the shared memory pools, so every worker is guaranteed to have left
 * the pool memory before release. */
void SimulationController::shutdown() {
    /* Если shutdown() вызван из тик-потока (exit() из nr_model_tick, например
     * nr_model_split_fatal), мьютекс уже удерживает этот же поток: повторный
     * lock() даст EDEADLK. Такой вызов возможен только при завершении
     * процесса, поэтому мьютекс в этом случае не берём. */
    const bool from_tick_thread =
        simulation_thread_.joinable() &&
        simulation_thread_.get_id() == std::this_thread::get_id();

    stop();

    std::unique_lock<std::mutex> lock(mutex_, std::defer_lock);
    if (!from_tick_thread)
        lock.lock();
    if (model_) {
        nr_model_deinit(model_);
        model_ = nullptr;
    }
}

void SimulationController::start() {
    if (running_) return;
    
    running_ = true;
    simulation_thread_ = std::thread(&SimulationController::simulationThread, this);

    // Async statistics thread: samples the model snapshot independently of the
    // tick loop (see statsThread()). SIM_STATS_THREAD=0 disables it.
    const char *stats_env = getenv("SIM_STATS_THREAD");
    if (!(stats_env && stats_env[0] == '0') && !stats_thread_running_) {
        const char *period_env = getenv("SIM_STATS_PERIOD_MS");
        if (period_env && period_env[0] != '\0') {
            int p = atoi(period_env);
            stats_period_ms_ = (p > 0) ? p : 5;
        }
        stats_thread_running_ = true;
        stats_thread_ = std::thread(&SimulationController::statsThread, this);
    }

    LOG_I(SIM, "Simulation started\n");
}

void SimulationController::stop() {
    if (!running_) return;
    
    running_ = false;
    if (simulation_thread_.joinable()) {
        if (simulation_thread_.get_id() == std::this_thread::get_id()) {
            /* stop() из самого тик-потока: join() себя бросает
             * std::system_error(EDEADLK) и abort'ит процесс до того, как
             * напечатается настоящая причина (exit() из nr_model_tick
             * запускает статические деструкторы в этом же потоке). Процесс
             * всё равно завершается — отцепляем поток вместо join. */
            LOG_E(SIM, "stop() called from the simulation thread: detaching\n");
            simulation_thread_.detach();
        } else {
            simulation_thread_.join();
        }
    }
    // Join the stats thread BEFORE the model may be destroyed in shutdown().
    if (stats_thread_running_) {
        stats_thread_running_ = false;
        if (stats_thread_.joinable()) {
            if (stats_thread_.get_id() == std::this_thread::get_id())
                stats_thread_.detach();
            else
                stats_thread_.join();
        }
    }
    LOG_I(SIM, "Simulation stopped\n");
}

void SimulationController::statsThread() {
    LOG_I(SIM, "Statistics thread started (period %d ms)\n", stats_period_ms_);
    while (stats_thread_running_) {
        uint64_t ticks = ticks_completed_.load();
        if (model_ && ticks != stats_last_tick_.load()) {
            /* role=ue: gNB в этом процессе нет — снимок simstats::collect()
             * (он обходит gNB-MAC и sched_lock'и) пропускаем. */
            if (model_has_gnb(model_)) {
                simstats::collect(model_);
            }
            stats_last_tick_ = ticks;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(
            stats_period_ms_ > 0 ? stats_period_ms_ : 5));
    }
    LOG_I(SIM, "Statistics thread finished\n");
}

void SimulationController::pause() {
    paused_ = true;
    step_mode_ = false;
    LOG_I(SIM, "Simulation paused\n");
}

void SimulationController::resume() {
    paused_ = false;
    step_mode_ = false;
    LOG_I(SIM, "Simulation resumed\n");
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
        LOG_I(SIM, "Simulation step executed\n");
    }
}

void SimulationController::reset() {
    paused_ = true;
    LOG_I(SIM, "Reset TODO\n");
} 

void SimulationController::setSpeed(double multiplier) {
    speed_multiplier_ = std::min(1.0, multiplier);
}

void SimulationController::setTargetTick(uint64_t target) {
    target_tick_ = target;
}

void SimulationController::collectStatsNow() {
    std::lock_guard<std::mutex> lock(mutex_);
    /* role=ue: gNB нет — финальный снимок gNB-счётчиков не снимаем. */
    if (model_ && model_has_gnb(model_)) {
        simstats::collect(model_);
    }
}

void SimulationController::simulationThread() {
    LOG_I(SIM, "Simulation thread started\n");
#ifdef ENABLE_GUI
    NTN_MapVisualizer* ntn_map = &NTN_MapVisualizer::getInstance();
#endif
    
    const double SLOT_DURATION = time_of_tick_s_;
    
    while (running_) {
        if (!paused_ || step_mode_) {
            std::lock_guard<std::mutex> lock(mutex_);
            
            if (model_) {
                nr_model_tick(model_);
                ticks_completed_++;
                sim_time_.store(sim_time_.load() + time_of_tick_s_);

                // Statistics collection is NOT done here any more: it runs in
                // a dedicated thread (statsThread) so the tick path stays
                // free of the per-UE/per-RB snapshot walk.

#ifdef ENABLE_GUI
                if (ntn_map) {
                    ntn_map->setSimulationTime(sim_time_);

                    /* gNB: орбита/позиция/нагрузка лучей. В role=ue массив
                     * model_->gNBs существует (calloc), но все элементы NULL —
                     * такой цикл их пропускает, а не разыменовывает. */
                    if (model_->cfg && model_->cfg->gNBs && model_->gNBs) {
                        for (int i = 0; i < model_->cfg->num_gNBs; i++) {
                            nr_gnb_t* gnb = model_->gNBs[i];
                            if (gnb) {
                                LOG_D(SIM, "[gNB %d] lla: %.2lf, %2.lf, %2.lf\n", gnb->gNB_id, gnb->latitude, gnb->longitude, gnb->altitude_km);
                                ntn_map->updateSatellitePosition(
                                    gnb->gNB_id,
                                    gnb->latitude,
                                    gnb->longitude,
                                    gnb->altitude_km
                                );
                                // Живая DL RB utilization по лучам для карты H3
                                if (gnb->stack.mac && ntn_map) {
                                    ntn_map->updateBeamLoads(
                                        gnb->gNB_id,
                                        gnb->stack.mac->beam_dl_load,
                                        gnb->stack.mac->beam_info.beams_per_period);
                                }
                            }
                        }
                    }

                    // Обновляем позиции UE и статус подключения на карте.
                    // Координаты UE берём из конфига (UE в симуляции статичны),
                    // а статус — из MAC-стейта (UE_CONNECTED после завершения RA).
                    // В role=gnb массив model_->UEs существует (calloc), но все
                    // элементы NULL — цикл их пропускает.
                    if (model_->cfg && model_->cfg->UEs && model_->UEs) {
                        for (int i = 0; i < model_->cfg->num_UEs; i++) {
                            nr_ue_t* ue = model_->UEs[i];
                            if (ue) {
                                ntn_map->updateUEPosition(
                                    ue->ue_id,
                                    model_->cfg->UEs[i].latitude,
                                    model_->cfg->UEs[i].longitude
                                );
                                const bool connected =
                                    ue->stack.mac &&
                                    ue->stack.mac->state == UE_CONNECTED;
                                ntn_map->updateUEConnection(ue->ue_id, connected);
                            }
                        }
                    }
                }
#endif

                // Пошаговый режим
                if (step_mode_ || target_tick_ == ticks_completed_) {
                    step_mode_ = false;
                    paused_ = true;
                }
            }
        }
        
        // Управление скоростью (вне мьютекса)
        if (!paused_ || step_mode_) {
            if (speed_multiplier_ < 1) {
                int sleep_us = (int)(SLOT_DURATION * 1000000.0 / speed_multiplier_);
                sleep_us = std::max(1, sleep_us); // Минимум 1 мкс
                std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
            }
        } else {
            // На паузе - спим 10 мс
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    
    LOG_I(SIM, "Simulation thread finished\n");
}