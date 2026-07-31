// Файл реализации iq_const.cc
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <string>
#include <vector>
#include <cstring>
#include <cstdio>
#include "iq_const.h"

// Константы
static constexpr int MAX_SYMBOLS_TO_DISPLAY = 14;
static constexpr float MIN_POINT_SIZE = 0.5f;
static constexpr float MAX_POINT_SIZE = 15.0f;
static constexpr float MIN_SCALE = 0.01f;
static constexpr float MAX_SCALE = 10.0f;

// Цвета для TX и RX
const ImVec4 NRConstellationDisplay::TX_COLOR = ImVec4(0.0f, 0.8f, 1.0f, 1.0f);
const ImVec4 NRConstellationDisplay::RX_COLOR = ImVec4(0.0f, 1.0f, 0.3f, 1.0f);

NRConstellationDisplay::NRConstellationDisplay() 
    : tx_data_()
    , rx_data_()
    , current_data_(nullptr)
    , current_ofdm_symbol_size_(2048)
    , current_symbols_per_tti_(14)
    , current_beam_(0)
    , current_antenna_(0)
    , current_offset_(0)
    , active_source_(SOURCE_TX)
    , source_label_("No Signal")
    , display_mode_(DISPLAY_ALL_SYMBOLS)
    , highlight_selected_symbol_(true)
    , show_source_info_(true)
    , selected_symbol_(0)
    , auto_scale_(true)
    , show_grid_(true)
    , show_axes_(true)
    , show_labels_(true)
    , scale_(1.0f)
    , point_size_(3.0f)
    , point_color_(TX_COLOR)
    , grid_color_(0.3f, 0.3f, 0.3f, 0.5f)
    , axis_color_(1.0f, 1.0f, 1.0f, 0.7f)
    , plot_size_(1200.0f, 400.0f)
    , ofdm_symbol_size_(1024)
    , ofdm_nof_symbols_(14)
{
}

NRConstellationDisplay::~NRConstellationDisplay() {
}

NRConstellationDisplay& NRConstellationDisplay::getInstance() {
    static NRConstellationDisplay instance;
    return instance;
}

void NRConstellationDisplay::setSignalSource(SignalSource source) {
    if (source != active_source_) {
        active_source_ = source;
        updateSourceLabel();
        point_color_ = (active_source_ == SOURCE_TX) ? TX_COLOR : RX_COLOR;
        
        // Выбираем данные для отображения
        if (active_source_ == SOURCE_TX && tx_data_.valid && !tx_data_.data.empty()) {
            current_data_ = &tx_data_;
            current_beam_ = tx_data_.beam;
            current_antenna_ = tx_data_.antenna;
            current_offset_ = tx_data_.offset;
            current_ofdm_symbol_size_ = tx_data_.ofdm_symbol_size;
            current_symbols_per_tti_ = tx_data_.symbols_per_tti;
        } else if (active_source_ == SOURCE_RX && rx_data_.valid && !rx_data_.data.empty()) {
            current_data_ = &rx_data_;
            current_beam_ = rx_data_.beam;
            current_antenna_ = rx_data_.antenna;
            current_offset_ = rx_data_.offset;
            current_ofdm_symbol_size_ = rx_data_.ofdm_symbol_size;
            current_symbols_per_tti_ = rx_data_.symbols_per_tti;
        } else {
            current_data_ = nullptr;
        }
        
        // Ограничиваем выбранный символ
        if (current_data_ && current_symbols_per_tti_ > 0) {
            if (selected_symbol_ >= current_symbols_per_tti_) {
                selected_symbol_ = current_symbols_per_tti_ - 1;
            }
            if (selected_symbol_ < 0) {
                selected_symbol_ = 0;
            }
        }
    }
}
void NRConstellationDisplay::UpdateData(c16_t* data, int samples, int prod, int beam, int ant, int offset) {
    if (!data || samples <= 0) {
        return;
    }
    
    // Защита от слишком больших данных
    if (samples > 10000000) {
        return;
    }
    
    // Сохраняем данные в соответствующий буфер
    if (prod == 0) {  // TX
        tx_data_.data.resize(samples);
        memcpy(tx_data_.data.data(), data, samples * sizeof(c16_t));
        tx_data_.samples = samples;
        tx_data_.beam = beam;
        tx_data_.antenna = ant;
        tx_data_.offset = offset;
        tx_data_.ofdm_symbol_size = ofdm_symbol_size_;
        tx_data_.symbols_per_tti = ofdm_nof_symbols_;
        tx_data_.valid = true;
        
        if (active_source_ == SOURCE_TX) {
            current_data_ = &tx_data_;
            current_beam_ = beam;
            current_antenna_ = ant;
            current_offset_ = offset;
            current_ofdm_symbol_size_ = ofdm_symbol_size_;
            current_symbols_per_tti_ = ofdm_nof_symbols_;
        }
    } else if (prod == 1) {  // RX
        rx_data_.data.resize(samples);
        memcpy(rx_data_.data.data(), data, samples * sizeof(c16_t));
        rx_data_.samples = samples;
        rx_data_.beam = beam;
        rx_data_.antenna = ant;
        rx_data_.offset = offset;
        rx_data_.ofdm_symbol_size = ofdm_symbol_size_;
        rx_data_.symbols_per_tti = ofdm_nof_symbols_;
        rx_data_.valid = true;
        
        if (active_source_ == SOURCE_RX) {
            current_data_ = &rx_data_;
            current_beam_ = beam;
            current_antenna_ = ant;
            current_offset_ = offset;
            current_ofdm_symbol_size_ = ofdm_symbol_size_;
            current_symbols_per_tti_ = ofdm_nof_symbols_;
        }
    }
    
    // Ограничиваем выбранный символ
    if (current_symbols_per_tti_ > 0) {
        if (selected_symbol_ >= current_symbols_per_tti_) {
            selected_symbol_ = current_symbols_per_tti_ - 1;
        }
        if (selected_symbol_ < 0) {
            selected_symbol_ = 0;
        }
    }
}

void NRConstellationDisplay::Draw() {
    ImGui::BeginChild("ConstellationDisplay", ImVec2(0, 0), true);
    
    // Проверяем наличие данных
    if (!current_data_ || current_data_->data.empty() || !current_data_->valid) {
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.0f, 1.0f), 
                          "No data for %s", getSourceString());
        ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), 
                          "Waiting for signal...");
        ImGui::EndChild();
        return;
    }
    
    // Информация об источнике
    if (show_source_info_) {
        ImVec4 color = (active_source_ == SOURCE_TX) ? 
                       ImVec4(TX_COLOR.x, TX_COLOR.y, TX_COLOR.z, 1.0f) : 
                       ImVec4(RX_COLOR.x, RX_COLOR.y, RX_COLOR.z, 1.0f);
        
        ImGui::TextColored(color, "%s", source_label_.c_str());
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), 
                          " | Beam: %d, Antenna: %d, Offset: %d, OFDM: %d, Symbols: %d", 
                          current_beam_, current_antenna_, current_offset_,
                          current_ofdm_symbol_size_,
                          current_symbols_per_tti_);
    }
    
    ImGui::Separator();
    
    // Селектор источника
    drawSourceSelector();
    
    ImGui::Separator();
    
    // Панель управления
    drawControls();
    
    ImGui::Separator();
    
    // Основная область отрисовки
    ImVec2 cursor_pos = ImGui::GetCursorScreenPos();
    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    
    if (display_mode_ == DISPLAY_ALL_SYMBOLS) {
        drawAllSymbols(draw_list, cursor_pos);
    } else {
        drawSingleSymbol(draw_list, cursor_pos);
    }
    
    // Сдвигаем курсор
    float plot_height = (display_mode_ == DISPLAY_ALL_SYMBOLS) ? 
                        plot_size_.y * 2.5f : plot_size_.y;
    ImGui::Dummy(ImVec2(plot_size_.x, plot_height));
    
    // Футер
    drawFooter();
    
    ImGui::EndChild();
}

void NRConstellationDisplay::drawSourceSelector() {
    ImGui::Text("Signal Source:");
    
    bool tx_selected = (active_source_ == SOURCE_TX);
    bool rx_selected = (active_source_ == SOURCE_RX);
    
    // TX кнопка
    ImVec4 tx_color = tx_selected ? ImVec4(TX_COLOR.x, TX_COLOR.y, TX_COLOR.z, 1.0f) : 
                                    ImVec4(0.5f, 0.5f, 0.5f, 0.5f);
    ImGui::PushStyleColor(ImGuiCol_Button, tx_color);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tx_color);
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, tx_color);
    
    if (ImGui::Button("TX (gNB)", ImVec2(80, 30))) {
        setSignalSource(SOURCE_TX);
    }
    ImGui::PopStyleColor(3);
    
    ImGui::SameLine();
    
    // RX кнопка
    ImVec4 rx_color = rx_selected ? ImVec4(RX_COLOR.x, RX_COLOR.y, RX_COLOR.z, 1.0f) : 
                                    ImVec4(0.5f, 0.5f, 0.5f, 0.5f);
    ImGui::PushStyleColor(ImGuiCol_Button, rx_color);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, rx_color);
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, rx_color);
    
    if (ImGui::Button("RX (UE)", ImVec2(80, 30))) {
        setSignalSource(SOURCE_RX);
    }
    ImGui::PopStyleColor(3);
    
    // Индикаторы наличия данных
    ImGui::SameLine();
    if (tx_data_.valid && !tx_data_.data.empty()) {
        ImGui::TextColored(ImVec4(TX_COLOR.x, TX_COLOR.y, TX_COLOR.z, 1.0f), "●");
    } else {
        ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 0.5f), "○");
    }
    ImGui::SameLine();
    if (rx_data_.valid && !rx_data_.data.empty()) {
        ImGui::TextColored(ImVec4(RX_COLOR.x, RX_COLOR.y, RX_COLOR.z, 1.0f), "●");
    } else {
        ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 0.5f), "○");
    }
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "TX RX");
    
    ImGui::SameLine();
    ImGui::Checkbox("Show Info", &show_source_info_);
}

void NRConstellationDisplay::drawControls() {
    if (ImGui::CollapsingHeader("Settings", ImGuiTreeNodeFlags_DefaultOpen)) {
        // Режим отображения
        ImGui::Text("Display Mode:");
        if (ImGui::RadioButton("All Symbols", display_mode_ == DISPLAY_ALL_SYMBOLS)) {
            display_mode_ = DISPLAY_ALL_SYMBOLS;
        }
        ImGui::SameLine();
        if (ImGui::RadioButton("Single Symbol", display_mode_ == DISPLAY_SINGLE_SYMBOL)) {
            display_mode_ = DISPLAY_SINGLE_SYMBOL;
        }
        
        ImGui::Separator();
        
        // Выбор символа - показываем реальное количество
        int total_symbols = current_symbols_per_tti_;
        int display_max = std::min(total_symbols, MAX_SYMBOLS_TO_DISPLAY);
        if (display_max <= 0) display_max = 1;
        
        if (selected_symbol_ >= display_max) {
            selected_symbol_ = display_max - 1;
        }
        if (selected_symbol_ < 0) {
            selected_symbol_ = 0;
        }
        
        ImGui::SliderInt("Symbol Index", &selected_symbol_, 0, display_max - 1);
        
        // Показываем информацию о количестве символов
        if (total_symbols > MAX_SYMBOLS_TO_DISPLAY) {
            ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.0f, 1.0f), 
                              "Showing %d of %d symbols (limited by display)", 
                              display_max, total_symbols);
        } else {
            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), 
                              "Total symbols: %d", total_symbols);
        }
        
        ImGui::Checkbox("Highlight Selected", &highlight_selected_symbol_);
        
        ImGui::Separator();
        ImGui::Text("Display Settings:");
        
        ImGui::Checkbox("Auto Scale", &auto_scale_);
        ImGui::SameLine();
        ImGui::Checkbox("Grid", &show_grid_);
        ImGui::SameLine();
        ImGui::Checkbox("Axes", &show_axes_);
        ImGui::SameLine();
        ImGui::Checkbox("Labels", &show_labels_);
        
        if (!auto_scale_) {
            ImGui::SliderFloat("Scale", &scale_, MIN_SCALE, MAX_SCALE, "%.2f");
        }
        
        ImGui::SliderFloat("Point Size", &point_size_, 
                          MIN_POINT_SIZE, MAX_POINT_SIZE, "%.1f");
        
        ImGui::ColorEdit3("Point Color", (float*)&point_color_);
        ImGui::ColorEdit3("Grid Color", (float*)&grid_color_);
        ImGui::ColorEdit3("Axis Color", (float*)&axis_color_);
        
        ImGui::Separator();
        ImGui::Text("Plot Size:");
        ImGui::SliderFloat("Width", &plot_size_.x, 200.0f, ImGui::GetContentRegionAvail().x, "%.0f");
        ImGui::SliderFloat("Height", &plot_size_.y, 100.0f, ImGui::GetContentRegionAvail().y, "%.0f");
    }
}


void NRConstellationDisplay::drawAllSymbols(ImDrawList* draw_list, const ImVec2& position) {
    if (!current_data_ || current_data_->data.empty()) return;
    
    const auto& data = current_data_->data;
    int total_symbols = current_symbols_per_tti_;
    int ofdm_size = current_ofdm_symbol_size_;
    
    if (total_symbols <= 0 || ofdm_size <= 0) return;
    if ((int)data.size() < total_symbols * ofdm_size) return;
    
    // Ограничиваем количество отображаемых символов
    int display_symbols = std::min(total_symbols, MAX_SYMBOLS_TO_DISPLAY);
    
    // Вычисляем количество символов в ряду
    int symbols_per_row;
    if (display_symbols <= 7) {
        symbols_per_row = display_symbols;
    } else if (display_symbols <= 14) {
        symbols_per_row = 7;
    } else {
        symbols_per_row = 7;
    }
    
    int rows = (display_symbols + symbols_per_row - 1) / symbols_per_row;
    
    float plot_spacing = 10.0f;
    float mini_plot_width = (plot_size_.x - (symbols_per_row - 1) * plot_spacing) / symbols_per_row;
    float mini_plot_height = (plot_size_.y - (rows - 1) * plot_spacing) / rows;
    
    mini_plot_width = std::max(mini_plot_width, 50.0f);
    mini_plot_height = std::max(mini_plot_height, 50.0f);
    
    for (int sym = 0; sym < display_symbols; sym++) {
        int row = sym / symbols_per_row;
        int col = sym % symbols_per_row;
        
        ImVec2 plot_pos = ImVec2(
            position.x + col * (mini_plot_width + plot_spacing),
            position.y + row * (mini_plot_height + plot_spacing)
        );
        
        std::vector<float> i_data, q_data;
        if (extractSymbolData(sym, i_data, q_data)) {
            drawMiniPlot(draw_list, plot_pos, mini_plot_width, mini_plot_height, 
                        i_data, q_data, sym);
        }
    }
    
    // Если символов больше чем отображается, показываем индикатор
    if (total_symbols > MAX_SYMBOLS_TO_DISPLAY) {
        char msg[64];
        snprintf(msg, sizeof(msg), "... and %d more symbols", total_symbols - MAX_SYMBOLS_TO_DISPLAY);
        ImVec2 text_pos = ImVec2(position.x + plot_size_.x / 2 - 80, 
                                position.y + plot_size_.y * rows + 10);
        draw_list->AddText(text_pos, IM_COL32(150, 150, 150, 200), msg);
    }
}


void NRConstellationDisplay::drawMiniPlot(ImDrawList* draw_list, const ImVec2& position,
                                         float width, float height,
                                         const std::vector<float>& i_data,
                                         const std::vector<float>& q_data,
                                         int symbol_index) {
    if (i_data.empty() || q_data.empty()) return;
    
    // Фон
    ImVec2 end_pos = ImVec2(position.x + width, position.y + height);
    draw_list->AddRectFilled(position, end_pos, IM_COL32(15, 15, 25, 255));
    draw_list->AddRect(position, end_pos, IM_COL32(50, 50, 70, 255), 2.0f);
    
    // Сетка
    if (show_grid_) {
        for (int i = 1; i < 4; i++) {
            float step_x = width / 4.0f;
            float step_y = height / 4.0f;
            draw_list->AddLine(
                ImVec2(position.x + i * step_x, position.y),
                ImVec2(position.x + i * step_x, position.y + height),
                IM_COL32(grid_color_.x * 127, grid_color_.y * 127, 
                        grid_color_.z * 127, 50)
            );
            draw_list->AddLine(
                ImVec2(position.x, position.y + i * step_y),
                ImVec2(position.x + width, position.y + i * step_y),
                IM_COL32(grid_color_.x * 127, grid_color_.y * 127,
                        grid_color_.z * 127, 50)
            );
        }
    }
    
    // Оси
    if (show_axes_) {
        draw_list->AddLine(
            ImVec2(position.x, position.y + height / 2.0f),
            ImVec2(position.x + width, position.y + height / 2.0f),
            IM_COL32(axis_color_.x * 128, axis_color_.y * 128,
                    axis_color_.z * 128, 100)
        );
        draw_list->AddLine(
            ImVec2(position.x + width / 2.0f, position.y),
            ImVec2(position.x + width / 2.0f, position.y + height),
            IM_COL32(axis_color_.x * 128, axis_color_.y * 128,
                    axis_color_.z * 128, 100)
        );
    }
    
    // Точки
    ImVec2 center = ImVec2(position.x + width / 2.0f, position.y + height / 2.0f);
    
    float scale;
    if (auto_scale_) {
        float max_amp = 0.01f;
        for (size_t i = 0; i < i_data.size(); i++) {
            max_amp = std::max(max_amp, std::abs(i_data[i]));
            max_amp = std::max(max_amp, std::abs(q_data[i]));
        }
        if (max_amp < 0.001f) max_amp = 1.0f;
        scale = (std::min(width, height) / 2.0f) / max_amp;
    } else {
        scale = (std::min(width, height) / 2.0f) * this->scale_;
    }
    scale *= 0.9f;
    
    bool is_selected = (symbol_index == selected_symbol_);
    ImU32 point_color = getPointColor();
    if (is_selected && highlight_selected_symbol_) {
        point_color = IM_COL32(255, 255, 0, 255);
    }
    
    float point_size = is_selected ? point_size_ * 1.5f : point_size_;
    
    // Ограничиваем количество рисуемых точек
    size_t step = std::max(1ul, i_data.size() / 2000);
    
    for (size_t i = 0; i < i_data.size(); i += step) {
        float screen_x = center.x + i_data[i] * scale;
        float screen_y = center.y - q_data[i] * scale;
        
        if (screen_x >= position.x && screen_x <= position.x + width &&
            screen_y >= position.y && screen_y <= position.y + height) {
            draw_list->AddCircleFilled(
                ImVec2(screen_x, screen_y),
                point_size,
                point_color
            );
        }
    }
    
    // Номер символа
    char label[16];
    snprintf(label, sizeof(label), "#%d", symbol_index);
    draw_list->AddText(
        ImVec2(position.x + 3.0f, position.y + 3.0f),
        is_selected ? IM_COL32(255, 255, 0, 255) : IM_COL32(200, 200, 200, 200),
        label
    );
    
    if (is_selected && highlight_selected_symbol_) {
        draw_list->AddRect(position, end_pos, IM_COL32(255, 255, 0, 200), 2.0f, 0, 2.0f);
    }
}

void NRConstellationDisplay::drawSingleSymbol(ImDrawList* draw_list, const ImVec2& position) {
    if (!current_data_ || current_data_->data.empty()) {
        ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), 
                          "No data available");
        return;
    }
    
    std::vector<float> i_data, q_data;
    if (!extractSymbolData(selected_symbol_, i_data, q_data)) {
        ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), 
                          "Error: Cannot extract data for symbol %d", selected_symbol_);
        return;
    }
    
    drawBackground(draw_list, position);
    
    ImVec2 center = ImVec2(position.x + plot_size_.x / 2.0f,
                          position.y + plot_size_.y / 2.0f);
    
    drawPoints(draw_list, center, i_data, q_data);
    drawStatistics(draw_list, position, i_data, q_data);
    
    if (show_labels_) {
        char title[256];
        snprintf(title, sizeof(title), "%s | Antenna %d, Symbol %d (%zu points)", 
                 getSourceString(), current_antenna_, selected_symbol_, i_data.size());
        draw_list->AddText(ImVec2(position.x + 10.0f, position.y + 10.0f),
                          IM_COL32_WHITE, title);
    }
}

bool NRConstellationDisplay::extractSymbolData(int symbol_index, 
                                               std::vector<float>& i_data,
                                               std::vector<float>& q_data) const {
    if (!current_data_ || current_data_->data.empty()) return false;
    
    const auto& data = current_data_->data;
    int ofdm_size = current_ofdm_symbol_size_;
    int symbols = current_symbols_per_tti_;
    
    if (ofdm_size <= 0 || symbols <= 0) return false;
    if (symbol_index < 0 || symbol_index >= symbols) return false;
    
    int symbol_offset = symbol_index * ofdm_size;
    int total_samples = symbols * ofdm_size;
    
    if (symbol_offset + ofdm_size > total_samples || 
        total_samples > (int)data.size()) {
        return false;
    }
    
    i_data.clear();
    q_data.clear();
    i_data.reserve(ofdm_size);
    q_data.reserve(ofdm_size);
    
    for (int i = 0; i < ofdm_size; i++) {
        int data_idx = symbol_offset + i;
        if (data_idx < (int)data.size()) {
            i_data.push_back(data[data_idx].r);
            q_data.push_back(data[data_idx].i);
        }
    }
    
    return !i_data.empty();
}

void NRConstellationDisplay::drawBackground(ImDrawList* draw_list, const ImVec2& position) const {
    draw_list->AddRectFilled(position,
                            ImVec2(position.x + plot_size_.x,
                                  position.y + plot_size_.y),
                            IM_COL32(20, 20, 30, 255));
    draw_list->AddRect(position,
                      ImVec2(position.x + plot_size_.x,
                            position.y + plot_size_.y),
                      IM_COL32(50, 50, 80, 255), 2.0f);
    
    if (show_grid_) {
        float step_x = plot_size_.x / 10.0f;
        float step_y = plot_size_.y / 10.0f;
        
        for (int i = 1; i < 10; i++) {
            draw_list->AddLine(
                ImVec2(position.x + i * step_x, position.y),
                ImVec2(position.x + i * step_x, position.y + plot_size_.y),
                IM_COL32(grid_color_.x * 255, grid_color_.y * 255, 
                        grid_color_.z * 255, 80)
            );
            draw_list->AddLine(
                ImVec2(position.x, position.y + i * step_y),
                ImVec2(position.x + plot_size_.x, position.y + i * step_y),
                IM_COL32(grid_color_.x * 255, grid_color_.y * 255,
                        grid_color_.z * 255, 80)
            );
        }
    }
    
    if (show_axes_) {
        draw_list->AddLine(
            ImVec2(position.x, position.y + plot_size_.y / 2.0f),
            ImVec2(position.x + plot_size_.x, position.y + plot_size_.y / 2.0f),
            IM_COL32(axis_color_.x * 255, axis_color_.y * 255,
                    axis_color_.z * 255, 180)
        );
        draw_list->AddLine(
            ImVec2(position.x + plot_size_.x / 2.0f, position.y),
            ImVec2(position.x + plot_size_.x / 2.0f, position.y + plot_size_.y),
            IM_COL32(axis_color_.x * 255, axis_color_.y * 255,
                    axis_color_.z * 255, 180)
        );
        
        if (show_labels_) {
            draw_list->AddText(ImVec2(position.x + plot_size_.x - 30.0f, 
                                     position.y + plot_size_.y / 2.0f + 5.0f),
                              IM_COL32_WHITE, "I");
            draw_list->AddText(ImVec2(position.x + plot_size_.x / 2.0f + 5.0f, 
                                     position.y + 5.0f),
                              IM_COL32_WHITE, "Q");
        }
    }
}

void NRConstellationDisplay::drawPoints(ImDrawList* draw_list, const ImVec2& center,
                                       const std::vector<float>& i_data,
                                       const std::vector<float>& q_data) const {
    if (i_data.empty() || i_data.size() != q_data.size()) {
        return;
    }
    
    float max_amplitude = 0.01f;
    if (auto_scale_) {
        for (size_t i = 0; i < i_data.size(); i++) {
            max_amplitude = std::max(max_amplitude, std::abs(i_data[i]));
            max_amplitude = std::max(max_amplitude, std::abs(q_data[i]));
        }
        if (max_amplitude < 0.001f) max_amplitude = 1.0f;
    } else {
        max_amplitude = 32768.0f;
    }
    
    float scale = (plot_size_.x / 2.0f) / max_amplitude * scale_ * 0.9f;
    
    ImU32 point_color = getPointColor();
    
    size_t step = std::max(1ul, i_data.size() / 5000);
    
    for (size_t i = 0; i < i_data.size(); i += step) {
        float screen_x = center.x + i_data[i] * scale;
        float screen_y = center.y - q_data[i] * scale;
        
        if (screen_x >= center.x - plot_size_.x / 2.0f &&
            screen_x <= center.x + plot_size_.x / 2.0f &&
            screen_y >= center.y - plot_size_.y / 2.0f &&
            screen_y <= center.y + plot_size_.y / 2.0f) {
            
            draw_list->AddCircleFilled(
                ImVec2(screen_x, screen_y),
                point_size_,
                point_color
            );
        }
    }
}

void NRConstellationDisplay::drawStatistics(ImDrawList* draw_list, const ImVec2& position,
                                          const std::vector<float>& i_data,
                                          const std::vector<float>& q_data) const {
    if (i_data.empty() || q_data.empty()) {
        return;
    }
    
    float mean_i, mean_q, std_i, std_q;
    calculateStatistics(i_data, q_data, mean_i, mean_q, std_i, std_q);
    
    float evm = calculateEVM(i_data, q_data);
    float power = calculatePower(i_data, q_data);
    
    int zero_count = 0;
    for (size_t i = 0; i < i_data.size(); i++) {
        if (std::abs(i_data[i]) < 0.001f && std::abs(q_data[i]) < 0.001f) {
            zero_count++;
        }
    }
    float zero_percent = (float)zero_count / i_data.size() * 100.0f;
    
    char stats_text[1024];
    snprintf(stats_text, sizeof(stats_text),
             "EVM: %.2f%%\n"
             "Power: %.2f dB\n"
             "Mean I/Q: %.2f / %.2f\n"
             "Std I/Q: %.2f / %.2f\n"
             "Active: %zu / %zu (%.1f%%)",
             evm, power, mean_i, mean_q, std_i, std_q, 
             i_data.size() - zero_count, i_data.size(), zero_percent);
    
    ImVec2 text_pos = ImVec2(position.x + 10.0f, 
                            position.y + plot_size_.y - 130.0f);
    draw_list->AddRectFilled(
        ImVec2(text_pos.x - 5.0f, text_pos.y - 5.0f),
        ImVec2(text_pos.x + 280.0f, text_pos.y + 115.0f),
        IM_COL32(0, 0, 0, 180)
    );
    draw_list->AddText(text_pos, IM_COL32(200, 200, 255, 255), stats_text);
}

void NRConstellationDisplay::drawFooter() {
    ImGui::Separator();
    
    int total_symbols = current_symbols_per_tti_;
    int display_symbols = std::min(total_symbols, MAX_SYMBOLS_TO_DISPLAY);
    
    ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1.0f), 
                      "Source: %s | Symbols: %d/%d | OFDM: %d | Samples: %zu | Offset: %d",
                      getSourceString(), display_symbols, total_symbols,
                      current_ofdm_symbol_size_,
                      current_data_ ? current_data_->data.size() : 0,
                      current_offset_);
    
    if (ImGui::Button("Reset View")) {
        scale_ = 1.0f;
        point_size_ = 3.0f;
        auto_scale_ = true;
        selected_symbol_ = 0;
    }
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), 
                      "FPS: %.1f", ImGui::GetIO().Framerate);
}

void NRConstellationDisplay::updateSourceLabel() {
    switch(active_source_) {
        case SOURCE_TX:
            source_label_ = "TX (gNB)";
            break;
        case SOURCE_RX:
            source_label_ = "RX (UE)";
            break;
        case SOURCE_UNKNOWN:
        default:
            source_label_ = "Unknown";
            break;
    }
}

const char* NRConstellationDisplay::getSourceString() const {
    switch(active_source_) {
        case SOURCE_TX: return "TX (gNB)";
        case SOURCE_RX: return "RX (UE)";
        default: return "Unknown";
    }
}

ImU32 NRConstellationDisplay::getPointColor() const {
    switch(active_source_) {
        case SOURCE_TX:
            return IM_COL32(TX_COLOR.x * 255, TX_COLOR.y * 255, 
                          TX_COLOR.z * 255, 220);
        case SOURCE_RX:
            return IM_COL32(RX_COLOR.x * 255, RX_COLOR.y * 255, 
                          RX_COLOR.z * 255, 220);
        default:
            return IM_COL32(200, 200, 200, 200);
    }
}

float NRConstellationDisplay::calculatePower(const std::vector<float>& i_data,
                                           const std::vector<float>& q_data) const {
    if (i_data.empty()) return 0.0f;
    
    float sum_power = 0.0f;
    for (size_t i = 0; i < i_data.size(); i++) {
        sum_power += i_data[i] * i_data[i] + q_data[i] * q_data[i];
    }
    
    float avg_power = sum_power / i_data.size();
    return 10.0f * log10(avg_power + 1e-6f);
}

float NRConstellationDisplay::calculateEVM(const std::vector<float>& i_data,
                                         const std::vector<float>& q_data) const {
    if (i_data.empty() || q_data.empty()) return 0.0f;
    
    float sum_error = 0.0f;
    float sum_power = 0.0f;
    
    for (size_t i = 0; i < i_data.size(); i++) {
        sum_power += i_data[i] * i_data[i] + q_data[i] * q_data[i];
    }
    
    if (sum_power < 1e-6f) return 0.0f;
    
    float avg_power = sum_power / i_data.size();
    
    for (size_t i = 0; i < i_data.size(); i++) {
        float ideal_i = 0.0f;
        float ideal_q = 0.0f;
        
        float dist = sqrt(i_data[i]*i_data[i] + q_data[i]*q_data[i]);
        if (dist > 0.1f) {
            float norm = 1.0f / sqrt(2.0f);
            float angle = atan2(q_data[i], i_data[i]);
            float quant_angle = round(angle / (M_PI/4.0f)) * (M_PI/4.0f);
            ideal_i = norm * cos(quant_angle);
            ideal_q = norm * sin(quant_angle);
        }
        
        float error_i = i_data[i] - ideal_i;
        float error_q = q_data[i] - ideal_q;
        sum_error += error_i * error_i + error_q * error_q;
    }
    
    float avg_error = sum_error / i_data.size();
    return sqrt(avg_error / avg_power) * 100.0f;
}

void NRConstellationDisplay::calculateStatistics(const std::vector<float>& i_data,
                                               const std::vector<float>& q_data,
                                               float& mean_i, float& mean_q,
                                               float& std_i, float& std_q) const {
    if (i_data.empty() || q_data.empty()) {
        mean_i = mean_q = std_i = std_q = 0.0f;
        return;
    }
    
    mean_i = std::accumulate(i_data.begin(), i_data.end(), 0.0f) / i_data.size();
    mean_q = std::accumulate(q_data.begin(), q_data.end(), 0.0f) / q_data.size();
    
    float sum_sq_i = 0.0f;
    float sum_sq_q = 0.0f;
    
    for (size_t i = 0; i < i_data.size(); i++) {
        float diff_i = i_data[i] - mean_i;
        float diff_q = q_data[i] - mean_q;
        sum_sq_i += diff_i * diff_i;
        sum_sq_q += diff_q * diff_q;
    }
    
    std_i = sqrt(sum_sq_i / i_data.size());
    std_q = sqrt(sum_sq_q / q_data.size());
}