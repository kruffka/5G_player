#pragma once

#include <atomic>
#include <thread>
#include <mutex>
#include <chrono>
#include <cstdint>
extern "C" {
#include "model.h"
};
class SimulationController {
public:
    static SimulationController& getInstance() {
        static SimulationController instance;
        return instance;
    }

    // Удаляем копирование и присваивание
    SimulationController(const SimulationController&) = delete;
    SimulationController& operator=(const SimulationController&) = delete;

    // Управление симуляцией
    bool initialize(const std::string& config_path);
    void start();
    void stop();
    void pause();
    void resume();
    void togglePause();
    void step();
    void setSpeed(int multiplier);
    void setTargetTick(uint64_t target);
    
    // Состояние симуляции
    bool isRunning() const { return running_; }
    bool isPaused() const { return paused_; }
    uint64_t getTicksCompleted() const { return ticks_completed_; }
    int getSpeed() const { return speed_multiplier_; }
    int getTargetTick() const { return target_tick_; }

private:
    SimulationController() = default;
    ~SimulationController();

    void simulationThread();
    
private:
    nr_model_t* model_ = nullptr;
    
    std::atomic_bool running_{false};
    std::atomic_bool paused_{true};
    std::atomic_bool step_mode_{false};
    std::atomic_int speed_multiplier_{0};
    std::atomic_uint64_t ticks_completed_{0};
    std::atomic_uint64_t target_tick_{0};

    std::thread simulation_thread_;
    mutable std::mutex mutex_;
};