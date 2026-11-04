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
    void shutdown();
    void pause();
    void resume();
    void togglePause();
    void step();
    void reset();
    void setSpeed(double multiplier);
    void setTargetTick(uint64_t target);

    // Снять снимок статистики немедленно (детерминированно, вне stats-потока).
    // Используется после остановки симуляции для финального дампа счётчиков:
    // в отличие от периодического сбора, снимок привязан к конкретному тику.
    void collectStatsNow();
    
    // Состояние симуляции
    bool isRunning() const { return running_; }
    bool isPaused() const { return paused_; }
    uint64_t getTicksCompleted() const { return ticks_completed_; }
    double getSpeed() const { return speed_multiplier_; }
    int getTargetTick() const { return target_tick_; }
    // Длительность одного тика (симуляционного слота) в секундах
    double getTickDuration() const { return time_of_tick_s_; }

    // Число рабочих потоков, созданных в пуле обработки UE (см. model.c)
    int getUEThreadCount() const { return model_ ? model_->num_threads : 0; }

    // Модель (для финальных дампов после stop(); владелец — контроллер).
    // Используется run_sim для печати [discovery] уже на остановленной модели,
    // чтобы строка всегда соответствовала последнему тику.
    nr_model_t* getModel() const { return model_; }

    // Получить время симуляции [секунды]
    // atomic: читается из run_sim/GUI потока при работающем тик-потоке
    // (иначе гонка «рваного» double делала длину прогона недетерминированной).
    double getSimulationTime() const {
        return sim_time_.load();
    }
    
    // Получить реальное время работы [секунды]
    double getRealTime() const {
        auto now = std::chrono::steady_clock::now();
        return std::chrono::duration<double>(now - start_time_).count();
    }
    
    // Обновить время симуляции (вызывать после каждого тика)
    void updateSimulationTime() {
        sim_time_.store(sim_time_.load() + time_of_tick_s_);
    }
    
    // Сбросить время симуляции
    void resetSimulationTime() {
        sim_time_.store(0.0);
        start_time_ = std::chrono::steady_clock::now();
    }
    
    // Получить время симуляции в формате
    void getSimulationTimeFormatted(int& hours, int& minutes, int& seconds) const {
        double t = sim_time_.load();
        hours = (int)(t / 3600);
        minutes = (int)((t - hours * 3600) / 60);
        seconds = (int)(t - hours * 3600 - minutes * 60);
    }
    
    // Получить реальное время в формате
    void getRealTimeFormatted(int& hours, int& minutes, int& seconds) const {
        double t = getRealTime();
        hours = (int)(t / 3600);
        minutes = (int)((t - hours * 3600) / 60);
        seconds = (int)(t - hours * 3600 - minutes * 60);
    }

private:
    SimulationController() = default;
    ~SimulationController();

    void simulationThread();
    void statsThread();
    
private:
    nr_model_t* model_ = nullptr;
    
    std::atomic_bool running_{false};
    std::atomic_bool paused_{true};
    std::atomic_bool step_mode_{false};
    double speed_multiplier_{1};
    std::atomic_uint64_t ticks_completed_{0};
    std::atomic_uint64_t target_tick_{0};
    double time_of_tick_s_ = 1;
    std::atomic<double> sim_time_{0.0};
    std::chrono::steady_clock::time_point start_time_ = std::chrono::steady_clock::now();

    std::thread simulation_thread_;
    // Async statistics collector: walks the (live) model outside the tick
    // thread. SIM_STATS_PERIOD_MS = min. interval between collections
    // (default 5 ms); SIM_STATS_THREAD=0 disables it entirely.
    std::thread stats_thread_;
    std::atomic_bool stats_thread_running_{false};
    std::atomic_uint64_t stats_last_tick_{0};
    int stats_period_ms_ = 5;

    mutable std::mutex mutex_;
};