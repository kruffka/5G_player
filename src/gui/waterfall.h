#ifndef NRWATERFALLVISUALIZER_H
#define NRWATERFALLVISUALIZER_H

#include "imgui.h"
#include <cstdint>

#include "stack/phy_nr/PHY/TOOLS/tools_defs.h"

// Класс для визуализации водопада 5G слотов
class NRWaterfallVisualizer {
private:
    // Данные
    c16_t ***rxdataF;
    c16_t ****trxdataF; // 80 - для 3 нумерологии  
    
    // Параметры системы
    int nb_antennas_rx;
    int nb_antennas_tx;
    int ofdm_symbol_size;
    int symbols_per_tti;
    int samples_per_frame;
    int slots_per_frame;
    int cur_prod;

    // Состояние визуализации
    int current_antenna_rx;
    int current_antenna_tx;
    int current_beam;
    int ant_port;
    float zoom_level;
    ImVec2 scroll_pos;
    int show_rx_data;
    int show_tx_data;
    int show_magnitude;
    int show_phase;
    bool show_db_scale;
    
    // Цветовые карты
    std::vector<ImU32> magnitude_colormap;
    std::vector<ImU32> phase_colormap;
    std::vector<ImU32> db_colormap;
    
    // Статистика
    float min_value;
    float max_value;
    float avg_value;
    float render_time_ms = 0.0f;
    float reference_level = 50.0f;     // Уровень отсчета (dBFS)
    float dynamic_range = 100.0f;     // Динамический диапазон (dB)

    // Приватные методы
    void InitializeColormaps();
    ImVec4 HsvToRgb(ImVec4 hsv);
    void DrawMenuBar();
    void DrawControlPanel();
    void DrawWaterfallDisplay();
    void DrawStatistics();
    void DrawAxes(ImDrawList* draw_list, ImVec2 canvas_pos, int width, int height, 
                  float cell_width, float cell_height);
    float GetDataValue(int x, int y);
    void CalculateStatistics(int start_x, int end_x, int start_y, int end_y);
    ImU32 GetColorForValue(float value);
    void HandleCellHover(ImDrawList* draw_list, ImVec2 rect_min, ImVec2 rect_max, 
                        int x, int y, float value);
public:

    static NRWaterfallVisualizer& getInstance() {
        static NRWaterfallVisualizer instance;
        return instance;
    }
    NRWaterfallVisualizer():
        rxdataF(nullptr),
        trxdataF(nullptr),
        nb_antennas_rx(1),
        nb_antennas_tx(1),
        ofdm_symbol_size(1024),
        symbols_per_tti(14),
        samples_per_frame(0),
        slots_per_frame(0),
        cur_prod(0),
        current_antenna_rx(0),
        current_antenna_tx(0),
        current_beam(0),
        zoom_level(1.0f),
        scroll_pos(ImVec2(0.0f, 0.0f)),
        show_rx_data(true),
        show_tx_data(true),
        show_magnitude(false),
        show_phase(false),
        show_db_scale(true),
        min_value(FLT_MAX),
        max_value(FLT_MIN),
        avg_value(0.0f)
    {
        // Инициализируем цветовые карты сразу
        InitializeColormaps();
    }

    // Инициализация параметрами (вызывается из основного кода)
    void setup(int sym_size = 1024, int antennas_tx = 1, int symbols_per_tti = 14, int sps_per_frame = 1024*14*80, int slots_frame = 80) {
        ofdm_symbol_size = sym_size;
        nb_antennas_tx = antennas_tx;
        symbols_per_tti = symbols_per_tti;
        samples_per_frame = sps_per_frame;
        slots_per_frame = slots_frame;

        // Выделяем новую память
        AllocateTxData();
    }

    ~NRWaterfallVisualizer() {
        // Освобождаем память при уничтожении
        Cleanup();
    }   

    void AllocateTxData() { 
        // Структура: trxdataF[beam][antenna][sample]
        
        // 1 луч, nb_antennas_tx антенн, samples_per_frame сэмплов
        int num_beams = 1;
        int num_producers = 2; // 1 gNB + 1 UE
        // Выделяем память для лучей
        trxdataF = new c16_t***[num_producers]();

        for (int prod = 0; prod < num_producers; prod++) {
            trxdataF[prod] = new c16_t**[num_beams]();
            
            for (int beam = 0; beam < num_beams; beam++) {
                // Выделяем память для антенн
                trxdataF[prod][beam] = new c16_t*[nb_antennas_tx]();
                
                for (int ant = 0; ant < nb_antennas_tx; ant++) {
                    // Выделяем память для сэмплов
                    trxdataF[prod][beam][ant] = new c16_t[samples_per_frame]();
                }
            }
        }
        
    }
    void Cleanup() {
        // Освобождаем память RX данных
        // if (rxdataF) {
        //     for (int ant = 0; ant < nb_antennas_rx; ++ant) {
        //         if (rxdataF[ant]) {
        //             if (rxdataF[ant][0]) {
        //                 delete[] rxdataF[ant][0];
        //             }
        //             delete[] rxdataF[ant];
        //         }
        //     }
        //     delete[] rxdataF;
        //     rxdataF = nullptr;
        // }
        
        // // Освобождаем память TX данных
        // if (trxdataF) {
        //     for (int ant = 0; ant < nb_antennas_tx; ++ant) {
        //         if (trxdataF[0][ant]) {
        //             delete[] trxdataF[0][ant];
        //         }
        //     }
        //     if (trxdataF[0]) {
        //         delete[] trxdataF[0];
        //     }
        //     delete[] trxdataF;
        //     trxdataF = nullptr;
        // }
        
        // Сбрасываем параметры
        nb_antennas_rx = 0;
        nb_antennas_tx = 0;
        ofdm_symbol_size = 0;
        symbols_per_tti = 0;
        samples_per_frame = 0;
    }

    // Установка указателей на данные
    void SetRxData(c16_t*** data, int antennas_rx, int sym_size, int syms_per_tti);
    void SetTRxData(c16_t* data, int samples, int prod, int beam, int ant, int offset);

    // Основной метод отрисовки
    void DrawWaterfall();
    
    // Генерация тестовых данных для демонстрации
    void GenerateTestData();
    
    // Геттеры
    float GetZoomLevel() const { return zoom_level; }
    ImVec2 GetScrollPos() const { return scroll_pos; }
    int GetCurrentRxAntenna() const { return current_antenna_rx; }
    int GetCurrentTxAntenna() const { return current_antenna_tx; }
    int GetCurrentBeam() const { return current_beam; }
    bool IsShowingRxData() const { return show_rx_data; }
    bool IsShowingTxData() const { return show_tx_data; }
    bool IsShowingMagnitude() const { return show_magnitude; }
    bool IsShowingPhase() const { return show_phase; }
    bool IsShowingDbScale() const { return show_db_scale; }
    float GetMinValue() const { return min_value; }
    float GetMaxValue() const { return max_value; }
    float GetAvgValue() const { return avg_value; }
    
    // Сеттеры
    void SetZoomLevel(float zoom) { zoom_level = std::max(0.1f, std::min(5.0f, zoom)); }
    void SetCurrentRxAntenna(int ant) { if (ant >= 0 && ant < nb_antennas_rx) current_antenna_rx = ant; }
    void SetCurrentTxAntenna(int ant) { if (ant >= 0 && ant < nb_antennas_tx) current_antenna_tx = ant; }
    void SetCurrentBeam(int beam) { if (beam >= 0 && beam < 2) current_beam = beam; } // Предполагаем до 2 лучей
    void ShowRxData(bool show) { show_rx_data = show; if (show) show_tx_data = false; }
    void ShowTxData(bool show) { show_tx_data = show; if (show) show_rx_data = false; }
    void ShowMagnitude(bool show) { show_magnitude = show; if (show) show_phase = false; }
    void ShowPhase(bool show) { show_phase = show; if (show) show_magnitude = false; }
    void ShowDbScale(bool show) { show_db_scale = show; }
    
    // Утилиты
    void ZoomIn() { zoom_level = std::min(zoom_level * 1.2f, 5.0f); }
    void ZoomOut() { zoom_level = std::max(zoom_level * 0.8f, 0.1f); }
    void ResetZoom() { zoom_level = 1.0f; }
    void NextRxAntenna() { if (current_antenna_rx < nb_antennas_rx - 1) current_antenna_rx++; }
    void PrevRxAntenna() { if (current_antenna_rx > 0) current_antenna_rx--; }
    void NextTxAntenna() { if (current_antenna_tx < nb_antennas_tx - 1) current_antenna_tx++; }
    void PrevTxAntenna() { if (current_antenna_tx > 0) current_antenna_tx--; }
    
    // Получение информации о данных
    int GetRxAntennasCount() const { return nb_antennas_rx; }
    int GetTxAntennasCount() const { return nb_antennas_tx; }
    int GetOfdmSymbolSize() const { return ofdm_symbol_size; }
    int GetSymbolsPerTti() const { return symbols_per_tti; }
    int GetSamplesPerFrame() const { return samples_per_frame; }
    
    // Очистка данных
    void ClearData();
};

#endif // NRWATERFALLVISUALIZER_H