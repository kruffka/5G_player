// Файл реализации iq_const.cc
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <string>
#include "iq_const.h"

void NRConstellationDisplay::Draw() {
    ImGui::BeginChild("ConstellationDisplay", ImVec2(0, 0), true);
    
    ImGui::Text("5G Constellation Display");
    ImGui::Separator();
    
    // Панель управления
    if (ImGui::CollapsingHeader("Settings", ImGuiTreeNodeFlags_DefaultOpen)) {
        // Выбор антенны
        ImGui::SliderInt("RX Antenna", &selected_antenna_rx_, 0, std::max(0, nb_antennas_rx_ - 1));
        
        // Выбор символа
        ImGui::SliderInt("Symbol Index", &selected_symbol_, 0, std::max(0, symbols_per_tti_ - 1));
        
        // Настройки отображения
        ImGui::Separator();
        ImGui::Text("Display Settings:");
        ImGui::Checkbox("Auto Scale", &auto_scale_);
        ImGui::SameLine();
        ImGui::Checkbox("Show Grid", &show_grid_);
        ImGui::Checkbox("Show Axes", &show_axes_);
        ImGui::SameLine();
        ImGui::Checkbox("Show Labels", &show_labels_);
        
        ImGui::SliderFloat("Scale", &scale_, 0.1f, 5.0f, "%.2f");
        ImGui::SliderFloat("Point Size", &point_size_, 1.0f, 10.0f, "%.1f");
        
        ImGui::ColorEdit3("Point Color", (float*)&point_color_);
        ImGui::ColorEdit3("Grid Color", (float*)&grid_color_);
        ImGui::ColorEdit3("Axis Color", (float*)&axis_color_);
        
        ImGui::Separator();
        ImGui::Text("Plot Size:");
        ImGui::SliderFloat("Width", &plot_size_.x, 200.0f, 800.0f, "%.0f");
        ImGui::SliderFloat("Height", &plot_size_.y, 200.0f, 800.0f, "%.0f");
    }
    
    ImGui::Separator();
    
    // Основная область отрисовки
    if (!rxdataF_ || selected_antenna_rx_ >= nb_antennas_rx_) {
        ImGui::Text("No data available");
        ImGui::EndChild();
        return;
    }
    
    // Получаем данные для выбранной антенны и символа
    c16_t* symbol_data = rxdataF_;
    if (!symbol_data) {
        ImGui::Text("No data for selected antenna");
        ImGui::EndChild();
        return;
    }
    
    // Вычисляем смещение для выбранного символа
    int symbol_offset = selected_symbol_ * ofdm_symbol_size_;
    if (symbol_offset + ofdm_symbol_size_ > ofdm_symbol_size_ * symbols_per_tti_) {
        ImGui::Text("Invalid symbol index");
        ImGui::EndChild();
        return;
    }
    
    // Подготавливаем данные I и Q
    std::vector<float> i_data;
    std::vector<float> q_data;
    i_data.reserve(ofdm_symbol_size_);
    q_data.reserve(ofdm_symbol_size_);
    
    for (int i = 0; i < ofdm_symbol_size_; i++) {
        int data_idx = symbol_offset + i;
        i_data.push_back(symbol_data[data_idx].r);
        q_data.push_back(symbol_data[data_idx].i);
    }
    
    // Получаем позицию для отрисовки
    ImVec2 cursor_pos = ImGui::GetCursorScreenPos();
    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    
    // Отрисовываем фон и сетку
    drawBackground(draw_list, cursor_pos);
    
    // Центр графика
    ImVec2 center = ImVec2(cursor_pos.x + plot_size_.x / 2.0f,
                          cursor_pos.y + plot_size_.y / 2.0f);
    
    // Отрисовываем точки
    drawPoints(draw_list, center, i_data, q_data);
    
    // Отрисовываем статистику
    drawStatistics(draw_list, cursor_pos, i_data, q_data);
    
    // Заголовок
    if (show_labels_) {
        char title[256];
        snprintf(title, sizeof(title), "Antenna %d, Symbol %d", 
                 selected_antenna_rx_, selected_symbol_);
        draw_list->AddText(ImVec2(cursor_pos.x + 10.0f, cursor_pos.y + 10.0f),
                          IM_COL32_WHITE, title);
    }
    
    // Сдвигаем курсор ImGui
    ImGui::Dummy(ImVec2(plot_size_.x, plot_size_.y));
    
    ImGui::EndChild();
}

void NRConstellationDisplay::UpdateData(c16_t* data, int samples, int beam, int ant, int offset) {
    rxdataF_ = data;
    nb_antennas_rx_ = 1;
    ofdm_symbol_size_ = 2048;
    symbols_per_tti_ = 14;
    current_symbol_index_ = 0;
}

void NRConstellationDisplay::drawBackground(ImDrawList* draw_list, const ImVec2& position) const {
    // Фон
    draw_list->AddRectFilled(position,
                            ImVec2(position.x + plot_size_.x,
                                  position.y + plot_size_.y),
                            IM_COL32(20, 20, 30, 255));
    
    // Сетка
    if (show_grid_) {
        float step_x = plot_size_.x / 10.0f;
        float step_y = plot_size_.y / 10.0f;
        
        for (int i = 1; i < 10; i++) {
            // Вертикальные линии
            draw_list->AddLine(
                ImVec2(position.x + i * step_x, position.y),
                ImVec2(position.x + i * step_x, position.y + plot_size_.y),
                IM_COL32(grid_color_.x * 255, grid_color_.y * 255, 
                        grid_color_.z * 255, grid_color_.w * 255)
            );
            // Горизонтальные линии
            draw_list->AddLine(
                ImVec2(position.x, position.y + i * step_y),
                ImVec2(position.x + plot_size_.x, position.y + i * step_y),
                IM_COL32(grid_color_.x * 255, grid_color_.y * 255,
                        grid_color_.z * 255, grid_color_.w * 255)
            );
        }
    }
    
    // Оси
    if (show_axes_) {
        // Ось I (горизонтальная)
        draw_list->AddLine(
            ImVec2(position.x, position.y + plot_size_.y / 2.0f),
            ImVec2(position.x + plot_size_.x, position.y + plot_size_.y / 2.0f),
            IM_COL32(axis_color_.x * 255, axis_color_.y * 255,
                    axis_color_.z * 255, axis_color_.w * 255)
        );
        // Ось Q (вертикальная)
        draw_list->AddLine(
            ImVec2(position.x + plot_size_.x / 2.0f, position.y),
            ImVec2(position.x + plot_size_.x / 2.0f, position.y + plot_size_.y),
            IM_COL32(axis_color_.x * 255, axis_color_.y * 255,
                    axis_color_.z * 255, axis_color_.w * 255)
        );
    }
}

void NRConstellationDisplay::drawPoints(ImDrawList* draw_list, const ImVec2& center,
                                       const std::vector<float>& i_data,
                                       const std::vector<float>& q_data) const {
    if (i_data.empty() || i_data.size() != q_data.size()) {
        return;
    }
    
    // Автомасштабирование
    float max_amplitude = 0.01f;
    if (auto_scale_) {
        for (size_t i = 0; i < i_data.size(); i++) {
            max_amplitude = std::max(max_amplitude, std::abs(i_data[i]));
            max_amplitude = std::max(max_amplitude, std::abs(q_data[i]));
        }
    } else {
        max_amplitude = 32768.0f; // Максимальное значение для int16_t
    }
    
    // Масштабирующий коэффициент
    float scale = (plot_size_.x / 2.0f) / max_amplitude * scale_;
    
    // Рисуем точки
    ImU32 point_color = IM_COL32(point_color_.x * 255, point_color_.y * 255,
                                point_color_.z * 255, point_color_.w * 255);
    
    for (size_t i = 0; i < i_data.size(); i++) {
        float screen_x = center.x + i_data[i] * scale;
        float screen_y = center.y - q_data[i] * scale;
        
        // Проверка границ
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

void NRConstellationDisplay::drawStatistics(ImDrawList* draw_list, const ImVec2& position,
                                          const std::vector<float>& i_data,
                                          const std::vector<float>& q_data) const {
    if (i_data.empty() || q_data.empty()) {
        return;
    }
    
    char stats_text[512];
    float evm = calculateEVM(i_data, q_data);
    float power = calculatePower(i_data, q_data);
    float mean_i, mean_q, std_i, std_q;
    
    calculateStatistics(i_data, q_data, mean_i, mean_q, std_i, std_q);
    
    snprintf(stats_text, sizeof(stats_text),
             "Statistics:\n"
             "EVM: %.2f%%\n"
             "Power: %.2f dB\n"
             "Mean I/Q: %.1f / %.1f\n"
             "Std I/Q: %.1f / %.1f\n"
             "Points: %zu",
             evm, power, mean_i, mean_q, std_i, std_q, i_data.size());
    
    ImVec2 text_pos = ImVec2(position.x + 10.0f, position.y + plot_size_.y - 150.0f);
    draw_list->AddText(text_pos, IM_COL32(200, 200, 255, 255), stats_text);
}

float NRConstellationDisplay::calculateEVM(const std::vector<float>& i_data,
                                         const std::vector<float>& q_data) const {
    if (i_data.empty() || q_data.empty()) return 0.0f;
    
    // Простая реализация EVM - можно заменить на более точную
    float sum_error = 0.0f;
    float sum_power = 0.0f;
    
    for (size_t i = 0; i < i_data.size(); i++) {
        // Здесь должна быть ссылка на идеальное созвездие
        // Для примера считаем, что идеальные точки - (0,0)
        float error_i = i_data[i];
        float error_q = q_data[i];
        sum_error += error_i * error_i + error_q * error_q;
        sum_power += i_data[i] * i_data[i] + q_data[i] * q_data[i];
    }
    
    if (sum_power < 1e-6f) return 0.0f;
    return sqrt(sum_error / sum_power) * 100.0f;
}


void NRConstellationDisplay::calculateStatistics(const std::vector<float>& i_data,
                                               const std::vector<float>& q_data,
                                               float& mean_i, float& mean_q,
                                               float& std_i, float& std_q) const {
    if (i_data.empty() || q_data.empty()) {
        mean_i = mean_q = std_i = std_q = 0.0f;
        return;
    }
    
    // Среднее значение
    mean_i = std::accumulate(i_data.begin(), i_data.end(), 0.0f) / i_data.size();
    mean_q = std::accumulate(q_data.begin(), q_data.end(), 0.0f) / q_data.size();
    
    // Стандартное отклонение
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