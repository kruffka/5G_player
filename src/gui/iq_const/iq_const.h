#ifndef IQ_CONST_H
#define IQ_CONST_H

#include <vector>
#include <string>
#include "imgui.h"
#include "stack/phy_nr/PHY/TOOLS/tools_defs.h"

enum SignalSource {
    SOURCE_TX = 0,
    SOURCE_RX = 1,
    SOURCE_UNKNOWN = -1
};

class NRConstellationDisplay {
public:
    enum DisplayMode {
        DISPLAY_ALL_SYMBOLS = 0,
        DISPLAY_SINGLE_SYMBOL = 1
    };
    
    static NRConstellationDisplay& getInstance();
    
    void UpdateData(c16_t* data, int samples, int prod, int beam, int ant, int offset);
    void Draw();
    
    void setDisplayMode(DisplayMode mode) { display_mode_ = mode; }
    DisplayMode getDisplayMode() const { return display_mode_; }
    
    void setSignalSource(SignalSource source);
    SignalSource getSignalSource() const { return active_source_; }
    
    int getCurrentBeam() const { return current_beam_; }
    int getCurrentAntenna() const { return current_antenna_; }
    
private:
    NRConstellationDisplay();
    ~NRConstellationDisplay();
    
    NRConstellationDisplay(const NRConstellationDisplay&) = delete;
    NRConstellationDisplay& operator=(const NRConstellationDisplay&) = delete;
    
    void drawControls();
    void drawAllSymbols(ImDrawList* draw_list, const ImVec2& position);
    void drawMiniPlot(ImDrawList* draw_list, const ImVec2& position, 
                     float width, float height,
                     const std::vector<float>& i_data,
                     const std::vector<float>& q_data,
                     int symbol_index);
    void drawSingleSymbol(ImDrawList* draw_list, const ImVec2& position);
    void drawBackground(ImDrawList* draw_list, const ImVec2& position) const;
    void drawPoints(ImDrawList* draw_list, const ImVec2& center,
                   const std::vector<float>& i_data,
                   const std::vector<float>& q_data) const;
    void drawStatistics(ImDrawList* draw_list, const ImVec2& position,
                       const std::vector<float>& i_data,
                       const std::vector<float>& q_data) const;
    void drawFooter();
    void drawSourceSelector();
    
    bool extractSymbolData(int symbol_index, std::vector<float>& i_data,
                          std::vector<float>& q_data) const;
    void updateSourceLabel();
    ImU32 getPointColor() const;
    const char* getSourceString() const;
    
    float calculateEVM(const std::vector<float>& i_data,
                      const std::vector<float>& q_data) const;
    float calculatePower(const std::vector<float>& i_data,
                        const std::vector<float>& q_data) const;
    void calculateStatistics(const std::vector<float>& i_data,
                            const std::vector<float>& q_data,
                            float& mean_i, float& mean_q,
                            float& std_i, float& std_q) const;
    
    // Структура данных для сигнала
    struct SignalData {
        std::vector<c16_t> data;
        int samples;
        int beam;
        int antenna;
        int offset;
        int ofdm_symbol_size;
        int symbols_per_tti;
        bool valid;
        
        SignalData() : samples(0), beam(0), antenna(0), offset(0), 
                       ofdm_symbol_size(2048), symbols_per_tti(14), 
                       valid(false) {}
        
        void clear() {
            data.clear();
            data.shrink_to_fit();
            samples = 0;
            beam = 0;
            antenna = 0;
            offset = 0;
            ofdm_symbol_size = 2048;
            symbols_per_tti = 14;
            valid = false;
        }
    };
    
    // Два буфера
    SignalData tx_data_;
    SignalData rx_data_;
    
    // Текущие данные для отображения
    const SignalData* current_data_;
    
    // Параметры отображения
    int current_ofdm_symbol_size_;
    int current_symbols_per_tti_;
    int current_beam_;
    int current_antenna_;
    int current_offset_;
    
    SignalSource active_source_;
    std::string source_label_;
    
    // Настройки отображения
    DisplayMode display_mode_;
    bool highlight_selected_symbol_;
    bool show_source_info_;
    int selected_symbol_;
    
    // Настройки визуализации
    bool auto_scale_;
    bool show_grid_;
    bool show_axes_;
    bool show_labels_;
    float scale_;
    float point_size_;
    ImVec4 point_color_;
    ImVec4 grid_color_;
    ImVec4 axis_color_;
    ImVec2 plot_size_;
    int ofdm_symbol_size_;
    int ofdm_nof_symbols_;
    
    static const ImVec4 TX_COLOR;
    static const ImVec4 RX_COLOR;
};

#endif // IQ_CONST_H