// Заголовочный файл constellation_manager.h
#ifndef _IQ_CONFG_H_
#define _IQ_CONFG_H_

#include "stack/phy_nr/PHY/TOOLS/tools_defs.h"
#include <vector>
#ifdef __cplusplus
extern "C" {
#endif

class NRConstellationDisplay {
private:
    
    // Данные для отображения
    c16_t* rxdataF_ = nullptr;
    int current_symbol_index_ = 0;
    int selected_antenna_rx_ = 0;
    int selected_symbol_ = 0;
    int ofdm_symbol_size_ = 0;
    int symbols_per_tti_ = 0;
    int nb_antennas_rx_ = 0;
    
    // Состояние отображения
    float scale_ = 1.0f;
    float point_size_ = 3.0f;
    ImVec4 point_color_ = ImVec4(1.0f, 0.5f, 0.2f, 1.0f);
    ImVec4 grid_color_ = ImVec4(0.3f, 0.3f, 0.3f, 1.0f);
    ImVec4 axis_color_ = ImVec4(0.5f, 0.5f, 0.5f, 1.0f);
    
    // Размер графика
    ImVec2 plot_size_ = ImVec2(300.0f, 300.0f);
    
    bool show_grid_ = true;
    bool show_axes_ = true;
    bool show_labels_ = true;
    bool auto_scale_ = true;
    
public:
    // Singleton pattern
    static NRConstellationDisplay& getInstance() {
        static NRConstellationDisplay instance;
        return instance;
    }
    
    // Основной метод отрисовки
    void Draw();
    
    // Обновление данных
    void UpdateData(c16_t* data, int samples, int beam, int ant, int offset);
    
private:
    NRConstellationDisplay() = default;
    ~NRConstellationDisplay() = default;
    
    // Запрет копирования
    NRConstellationDisplay(const NRConstellationDisplay&) = delete;
    NRConstellationDisplay& operator=(const NRConstellationDisplay&) = delete;
    
    // Вспомогательные методы
    void drawBackground(ImDrawList* draw_list, const ImVec2& position) const;
    void drawPoints(ImDrawList* draw_list, const ImVec2& center, 
                    const std::vector<float>& i_data, 
                    const std::vector<float>& q_data) const;
    void drawStatistics(ImDrawList* draw_list, const ImVec2& position,
                       const std::vector<float>& i_data,
                       const std::vector<float>& q_data) const;
    
    // Рассчет статистики
    float calculateEVM(const std::vector<float>& i_data, 
                      const std::vector<float>& q_data) const;
    float calculatePower(const std::vector<float>& i_data, 
                        const std::vector<float>& q_data) const;
    void calculateStatistics(const std::vector<float>& i_data,
                            const std::vector<float>& q_data,
                            float& mean_i, float& mean_q,
                            float& std_i, float& std_q) const;
};

#ifdef __cplusplus
}
#endif

#endif // _IQ_CONFG_H_