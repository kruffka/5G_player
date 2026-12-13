#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>
#include <vector>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <memory>
#include <chrono>
#include "waterfall.h"

// Вспомогательные функции для работы с c16_t
inline float c16_magnitude(c16_t c) {
    return sqrtf(c.r * c.r + c.i * c.i);
}

inline float c16_phase(c16_t c) {
    return atan2f(c.i, c.r);
}

inline float c16_db(c16_t c) {
    float mag = c16_magnitude(c);
    return 20.0f * log10f(mag + 1e-6f);
}    
    void NRWaterfallVisualizer::SetRxData(c16_t*** data, int antennas_rx, int sym_size, int syms_per_tti) {
        // rxdataF = data;
        // nb_antennas_rx = antennas_rx;
        // ofdm_symbol_size = sym_size;
        // symbols_per_tti = syms_per_tti;
        abort();
    }
    
    void NRWaterfallVisualizer::SetTRxData(c16_t* data, int samples, int prod, int beam, int ant, int offset) {
        /* GUI может быть не инициализирован (headless / PHY-tick до аллокации
         * trxdataF). Не пишем в неподготовленные/неверные буферы — иначе segfault. */
        if (!data || !trxdataF || ofdm_symbol_size <= 0 || symbols_per_tti <= 0)
            return;
        if (prod < 0 || prod >= 2) /* AllocateTxData: num_producers = 2 */
            return;
        if (beam != 0) /* AllocateTxData: num_beams = 1 */
            return;
        if (ant < 0 || ant >= nb_antennas_tx)
            return;
        {
            const long long end = (long long)offset +
                                  (long long)symbols_per_tti * ofdm_symbol_size;
            if (offset < 0 || end > (long long)samples_per_frame)
                return;
        }

#if 0 // просто копирование
        memcpy(&trxdataF[prod][beam][ant][offset], data, samples * sizeof(c16_t));
#else
        // fftshift
        int half = (ofdm_symbol_size / 2);
        for (int i = 0; i < symbols_per_tti; i++) {
            memcpy(&trxdataF[prod][beam][ant][offset + half + i * ofdm_symbol_size], &data[0 + i * ofdm_symbol_size], half * sizeof(c16_t));
            memcpy(&trxdataF[prod][beam][ant][offset + i * ofdm_symbol_size], &data[half + i * ofdm_symbol_size], half * sizeof(c16_t));
        }
#endif

    }
    
    void NRWaterfallVisualizer::InitializeColormaps() {
    // Очищаем существующие карты
    magnitude_colormap.clear();
    phase_colormap.clear();
    db_colormap.clear();
    
    // Цветовая карта для амплитуды (от черного к белому)
    magnitude_colormap.reserve(256);
    for (int i = 0; i < 256; ++i) {
        float t = i / 255.0f;
        int r = static_cast<int>(t * 255);
        int g = static_cast<int>(t * 255);
        int b = static_cast<int>(t * 255);
        magnitude_colormap.push_back(IM_COL32(r, g, b, 255));
    }
    
    // Цветовая карта для фазы (HSV цветовое колесо)
    phase_colormap.reserve(360);
    for (int i = 0; i < 360; ++i) {
        float h = i / 360.0f;
        ImVec4 hsv = ImVec4(h, 1.0f, 1.0f, 1.0f);
        ImVec4 rgb = HsvToRgb(hsv);
        phase_colormap.push_back(IM_COL32(
            static_cast<int>(rgb.x * 255),
            static_cast<int>(rgb.y * 255),
            static_cast<int>(rgb.z * 255),
            255
        ));
    }
    
    db_colormap.reserve(256);
    for (int i = 0; i < 256; ++i) {
        float t = i / 255.0f;
        int r, g, b;
        
        if (t < 0.33f) {
            // Темно-синий -> голубой
            t = t / 0.33f;
            r = 0;
            g = static_cast<int>(200 * t);          // 0-200
            b = static_cast<int>(128 + 127 * t);    // 128-255 (темно-синий -> ярко-синий)
        } else if (t < 0.66f) {
            // Голубой -> зеленый
            t = (t - 0.33f) / 0.33f;
            r = static_cast<int>(100 * t);          // 0-100
            g = 255;
            b = static_cast<int>(255 * (1.0f - t)); // 255-0
        } else {
            // Зеленый -> желтый -> красный
            t = (t - 0.66f) / 0.34f;
            r = static_cast<int>(100 + 155 * t);    // 100-255
            g = static_cast<int>(255 * (1.0f - 0.7f * t)); // 255->76
            b = 0;
        }
        db_colormap.push_back(IM_COL32(r, g, b, 255));
    }
}
    
    ImVec4 NRWaterfallVisualizer::HsvToRgb(ImVec4 hsv) {
        float h = hsv.x * 360.0f;
        float s = hsv.y;
        float v = hsv.z;
        
        float c = v * s;
        float x = c * (1.0f - fabs(fmod(h / 60.0f, 2.0f) - 1.0f));
        float m = v - c;
        
        float r, g, b;
        if (h < 60) { r = c; g = x; b = 0; }
        else if (h < 120) { r = x; g = c; b = 0; }
        else if (h < 180) { r = 0; g = c; b = x; }
        else if (h < 240) { r = 0; g = x; b = c; }
        else if (h < 300) { r = x; g = 0; b = c; }
        else { r = c; g = 0; b = x; }
        
        return ImVec4(r + m, g + m, b + m, hsv.w);
    }
    
    void NRWaterfallVisualizer::DrawWaterfall() {
        /* Оффлайн-снимки: зум и режим отображения из env (как SIM_SHOT_*). */
        static bool wf_env_init = false;
        if (!wf_env_init) {
            wf_env_init = true;
            if (const char *z = getenv("SIM_WATERFALL_ZOOM")) {
                float v = atof(z);
                if (v > 0.0f) zoom_level = v;
            }
            if (const char *m = getenv("SIM_WATERFALL_MODE"))
                show_phase = (strcmp(m, "phase") == 0);
        }
        ImGui::BeginChild("SplitTabContent", ImVec2(0, 0), true);
    
        static float splitter_height = 0.1f; // Относительная высота (0.0-1.0)
        float available_height = ImGui::GetContentRegionAvail().y;
        
        ImGui::BeginChild("BottomPane", ImVec2(0, 0), true);

        DrawMenuBar();
        ImGui::Separator();
        DrawControlPanel();
        ImGui::Separator();
        DrawWaterfallDisplay();
        ImGui::Separator();
        DrawStatistics();
        
        ImGui::EndChild();
        ImGui::EndChild();
    }
    
    void NRWaterfallVisualizer::DrawMenuBar() {
        if (ImGui::BeginMenuBar()) {
            if (ImGui::BeginMenu("View")) {
                ImGui::MenuItem("Show RX Data", nullptr, &show_rx_data);
                ImGui::MenuItem("Show TX Data", nullptr, &show_tx_data);
                ImGui::Separator();
                ImGui::MenuItem("Magnitude View", nullptr, &show_magnitude);
                ImGui::MenuItem("Phase View", nullptr, &show_phase);
                ImGui::MenuItem("dB Scale", nullptr, &show_db_scale);
                ImGui::EndMenu();
            }
            
            if (ImGui::BeginMenu("Zoom")) {
                if (ImGui::MenuItem("Zoom In")) zoom_level *= 1.2f;
                if (ImGui::MenuItem("Zoom Out")) zoom_level *= 0.8f;
                if (ImGui::MenuItem("Reset Zoom")) zoom_level = 1.0f;
                ImGui::EndMenu();
            }
            
            ImGui::EndMenuBar();
        }
    }
    
    void NRWaterfallVisualizer::DrawControlPanel() {
        ImGui::Columns(3, "control_columns", false);
        
        // Выбор данных для отображения
        ImGui::Text("Data Source:");
        ImGui::RadioButton("gNB TX DataF", &cur_prod, 0);
        ImGui::RadioButton("UE RX DataF", &cur_prod, 1);
        
        if (show_rx_data && rxdataF) {
            ImGui::Text("RX Antenna: %d/%d", current_antenna_rx + 1, nb_antennas_rx);
            if (ImGui::Button("<<")) current_antenna_rx = std::max(0, current_antenna_rx - 1);
            ImGui::SameLine();
            if (ImGui::Button(">>")) current_antenna_rx = std::min(nb_antennas_rx - 1, current_antenna_rx + 1);
            ImGui::SameLine();
            ImGui::SliderInt("##RXAnt", &current_antenna_rx, 0, nb_antennas_rx - 1);
        }
        
        if (show_tx_data && trxdataF) {
            ImGui::Text("TX Antenna: %d/%d", current_antenna_tx + 1, nb_antennas_tx);
            ImGui::SliderInt("##TXAnt", &current_antenna_tx, 0, nb_antennas_tx - 1);
            
            ImGui::Text("Beam: %d", current_beam);
            ImGui::SliderInt("##Beam", &current_beam, 0, 1); // Предполагаем 2 луча
        }
        
        ImGui::NextColumn();
        
        // Выбор типа отображения
        ImGui::Text("Display Mode:");
        ImGui::RadioButton("Magnitude", &show_magnitude, true);
        ImGui::SameLine();
        ImGui::RadioButton("Phase", &show_phase, false);
        
        ImGui::Checkbox("dB Scale", &show_db_scale);
        ImGui::Checkbox("Auto Scale", &show_db_scale);
        
        ImGui::NextColumn();
        
        // Управление зумом
        ImGui::Text("Zoom: %.2fx", zoom_level);
        if (ImGui::Button("+")) zoom_level = std::min(zoom_level * 1.2f, 5.0f);
        ImGui::SameLine();
        if (ImGui::Button("-")) zoom_level = std::max(zoom_level * 0.8f, 0.1f);
        ImGui::SameLine();
        if (ImGui::Button("Reset")) zoom_level = 1.0f;
        
        ImGui::SliderFloat("##Zoom", &zoom_level, 0.1f, 5.0f, "%.2fx");
        
        ImGui::Columns(1);
    }

    void NRWaterfallVisualizer::DrawWaterfallDisplay() {
        auto start = std::chrono::high_resolution_clock::now();
        
        ImVec2 available_size = ImGui::GetContentRegionAvail();
        available_size.y -= 100.0f;
        
        ImGui::BeginChild("##WaterfallScroll", available_size, true, 
            ImGuiWindowFlags_HorizontalScrollbar | ImGuiWindowFlags_AlwaysVerticalScrollbar);
        
        ImVec2 canvas_pos = ImGui::GetCursorScreenPos();
        ImVec2 canvas_size = ImGui::GetContentRegionAvail();
        ImDrawList* draw_list = ImGui::GetWindowDrawList();
        // В интерфейсе:
        ImGui::SliderFloat("Ref Level", &reference_level, -20.0f, 20.0f, "%.1f dBFS");
        ImGui::SliderFloat("Range", &dynamic_range, 40.0f, 150.0f, "%.0f dB");
        // Определяем размеры водопада
        int width = 0;
        int height = 0;
        
        if (show_tx_data && trxdataF) {
            width = ofdm_symbol_size;         // Частота: поднесущие
            height = symbols_per_tti * slots_per_frame;  // Время: символы OFDM
        }
        
        if (width == 0 || height == 0) {
            ImGui::Text("No data available or invalid dimensions");
            ImGui::EndChild();
            return;
        }
        

    float cell_width = 8.0f * zoom_level;   // Ширина ячейки
    float cell_height = 8.0f * zoom_level;  // Высота ячейки
    
    float total_width = width * cell_width;
    float total_height = height * cell_height;
        
        ImGui::SetCursorPos(ImVec2(0, 0));
        ImGui::Dummy(ImVec2(total_width, total_height));
        
        scroll_pos = ImVec2(ImGui::GetScrollX(), ImGui::GetScrollY());
               
        // Интерактивность: обрабатываем hover на уменьшенной сетке
        int start_x = std::max(0, (int)(scroll_pos.x / cell_width) - 1);
        int end_x = std::min(width, (int)((scroll_pos.x + canvas_size.x) / cell_width) + 1);
        int start_y = std::max(0, (int)(scroll_pos.y / cell_height) - 1);
        int end_y = std::min(height, (int)((scroll_pos.y + canvas_size.y) / cell_height) + 1);
        // Собираем статистику и рисуем видимые ячейки
        CalculateStatistics(start_x, end_x, start_y, end_y);
        for (int y = start_y; y < end_y; ++y) {
            for (int x = start_x; x < end_x; ++x) {
                float value = GetDataValue(x, y);
                ImU32 color = GetColorForValue(value);
                    
                ImVec2 rect_min = ImVec2(
                    canvas_pos.x + x * cell_width,
                    canvas_pos.y + y * cell_height
                );
                ImVec2 rect_max = ImVec2(
                    rect_min.x + cell_width,
                    rect_min.y + cell_height
                );
                           
            draw_list->AddRectFilled(rect_min, rect_max, color);
            
            // Добавляем тонкую границу при большом зуме
            if (zoom_level > 2.0f) {
                draw_list->AddRect(rect_min, rect_max, IM_COL32(50, 50, 50, 100), 0, 0, 0.5f);
            }

            // Tooltip при наведении
                if (ImGui::IsMouseHoveringRect(rect_min, rect_max)) {
                    // Восстанавливаем оригинальные координаты
                    HandleCellHover(draw_list, rect_min, rect_max, x, y, value);
                }
            }
        }
        
        // Рисуем оси и подписи
        // DrawAxes(draw_list, canvas_pos, width, height, cell_width, cell_height);
        ImGui::EndChild();

        auto end = std::chrono::high_resolution_clock::now();
        render_time_ms = std::chrono::duration<float, std::milli>(end - start).count();
    }
    
    float NRWaterfallVisualizer::GetDataValue(int x, int y) {
    if (show_tx_data && trxdataF && trxdataF[cur_prod][current_beam]) {
        if (current_beam < 1 && current_antenna_tx < nb_antennas_tx) {
            int symbol_idx = y % 14;      // Номер символа
            int sc_idx = x;          // Номер поднесущей
            int data_idx = y * ofdm_symbol_size + sc_idx;

            c16_t sample = {0};
            // Проверяем границы
            if (data_idx < samples_per_frame) {
                sample = trxdataF[cur_prod][current_beam][current_antenna_tx][data_idx];
            }

            if (show_phase) {
                return c16_phase(sample);
            } else if (show_db_scale) {
                return c16_db(sample);
            } else {
                return c16_magnitude(sample);
            }
        }
    }
    
    return 0.0f;
}
    
    void NRWaterfallVisualizer::CalculateStatistics(int start_x, int end_x, int start_y, int end_y) {
        min_value = FLT_MAX;
        max_value = FLT_MIN;
        avg_value = 0.0f;
        int count = 0;
        
        for (int y = start_y; y < end_y; ++y) {
            for (int x = start_x; x < end_x; ++x) {
                float value = GetDataValue(x, y);
                min_value = std::min(min_value, value);
                max_value = std::max(max_value, value);
                avg_value += value;
                count++;
            }
        }
        
        if (count > 0) {
            avg_value /= count;
        }
    }

    ImU32 NRWaterfallVisualizer::GetColorForValue(float value) {
        
    // Защита от неинициализированных цветовых карт
    if (db_colormap.empty() || magnitude_colormap.empty() || phase_colormap.empty()) {
        return IM_COL32(255, 255, 255, 255); // для отладки
    }
    
    if (show_phase) {
        // Фаза: от -π до π
        float normalized_phase = (value + M_PI) / (2 * M_PI);
        normalized_phase = std::clamp(normalized_phase, 0.0f, 1.0f);
        int phase_idx = static_cast<int>(normalized_phase * (phase_colormap.size() - 1));
        phase_idx = std::clamp(phase_idx, 0, (int)phase_colormap.size() - 1);
        return phase_colormap[phase_idx];
    } else  if (show_db_scale) {          
            float min_display_db = reference_level - dynamic_range;
            
            float normalized = (value - min_display_db) / dynamic_range;
                        
            normalized = std::clamp(normalized, 0.0f, 1.0f);
            
            int idx = static_cast<int>(normalized * 255.0f);
            idx = std::clamp(idx, 0, 255);
            
            return db_colormap[idx];
     } else {
        // Амплитуда: нормализуем к 0-1
        float normalized = 0.0f;
        if (max_value > min_value) {
            normalized = (value - min_value) / (max_value - min_value);
        }
        normalized = std::clamp(normalized, 0.0f, 1.0f);
        int idx = static_cast<int>(normalized * (magnitude_colormap.size() - 1));
        idx = std::clamp(idx, 0, (int)magnitude_colormap.size() - 1);
        return magnitude_colormap[idx];
    }
}

    void NRWaterfallVisualizer::HandleCellHover(ImDrawList* draw_list, ImVec2 rect_min, ImVec2 rect_max, int x, int y, float value) {
    // Подсветка ячейки
    draw_list->AddRect(rect_min, rect_max, IM_COL32(255, 255, 255, 200), 0, 0, 2.0f);
    
    if (ImGui::BeginTooltip()) {
        // Правильные подписи для водопадной диаграммы
        ImGui::Text("Position:");
        if (show_tx_data) {
            ImGui::BulletText("Subcarrier %d", x);
            ImGui::BulletText("Time (Symbol): %d", y);
            ImGui::Text("TX Antenna: %d", current_antenna_tx);
            ImGui::Text("Beam: %d", current_beam);
        }
        
        ImGui::Separator();
        
        // Значение
        if (show_phase) {
            ImGui::Text("Phase: %.2f rad", value);
            ImGui::Text("Phase: %.0f°", value * 180.0f / M_PI);
        } else if (show_db_scale) {
            ImGui::Text("Magnitude: %.2f dB", value);
        } else {
            ImGui::Text("Magnitude: %.2f", value);
        }
        
        ImGui::EndTooltip();
    }
}
    
    void NRWaterfallVisualizer::DrawAxes(ImDrawList* draw_list, ImVec2 canvas_pos, int width, int height, 
              float cell_width, float cell_height) {
    // Подписи осей
    
    // Ось X (горизонтальная) - время/символы
    ImVec2 x_axis_start = ImVec2(canvas_pos.x + 50, canvas_pos.y + height * cell_height + 20);
    ImVec2 x_axis_end = ImVec2(canvas_pos.x + width * cell_width - 50, x_axis_start.y);
    
    // Ось Y (вертикальная) - частота/поднесущие
    ImVec2 y_axis_start = ImVec2(canvas_pos.x + 30, canvas_pos.y + 20);
    ImVec2 y_axis_end = ImVec2(canvas_pos.x + 30, canvas_pos.y + height * cell_height - 20);
    
    // Ось X (горизонтальная)
    draw_list->AddLine(x_axis_start, x_axis_end, IM_COL32(255, 255, 255, 255), 2.0f);
    
    // Ось Y (вертикальная)
    draw_list->AddLine(y_axis_start, y_axis_end, IM_COL32(255, 255, 255, 255), 2.0f);
    
    // Подписи для оси X (время / символы)
    for (int i = 0; i < width; i += width/10) {
        ImVec2 tick_pos = ImVec2(
            canvas_pos.x + i * cell_width + 30,
            x_axis_start.y
        );
        draw_list->AddLine(tick_pos, ImVec2(tick_pos.x, tick_pos.y + 5), 
                         IM_COL32(255, 255, 255, 255), 2.0f);
        
        char label[16];
        snprintf(label, sizeof(label), "%d", i);
        draw_list->AddText(ImVec2(tick_pos.x - 5, tick_pos.y + 10), 
                         IM_COL32(200, 200, 200, 255), label);
    }
    
    // Подписи для оси Y (частота / поднесущие)
    for (int i = 0; i < height; i += height/10) {
        ImVec2 tick_pos = ImVec2(
            y_axis_start.x,
            canvas_pos.y + i * cell_height
        );
        draw_list->AddLine(tick_pos, ImVec2(tick_pos.x - 5, tick_pos.y), 
                         IM_COL32(255, 255, 255, 255), 2.0f);
        
        char label[16];
        snprintf(label, sizeof(label), "%d", i);
        draw_list->AddText(ImVec2(tick_pos.x - 25, tick_pos.y - 8), 
                         IM_COL32(200, 200, 200, 255), label);
    }
    
    // Названия осей
    if (show_rx_data) {
        // Для RX: X - символы, Y - поднесущие
        draw_list->AddText(ImVec2(x_axis_end.x + 10, x_axis_end.y - 10), 
                         IM_COL32(255, 255, 255, 255), "OFDM Symbols");
        
        draw_list->AddText(ImVec2(y_axis_start.x - 40, y_axis_start.y - 20), 
                         IM_COL32(255, 255, 255, 255), "Subcarriers");
    } else {
        // Для TX: X - сэмплы, Y - антенные порты
        draw_list->AddText(ImVec2(x_axis_end.x + 10, x_axis_end.y - 10), 
                         IM_COL32(255, 255, 255, 255), "Samples");
        
        draw_list->AddText(ImVec2(y_axis_start.x - 40, y_axis_start.y - 20), 
                         IM_COL32(255, 255, 255, 255), "Antenna Ports");
    }
}

    void NRWaterfallVisualizer::DrawStatistics() {
        ImGui::Columns(3, "stats_columns", false);
        
        ImGui::Text("Statistics:");
        ImGui::Separator();
        ImGui::Text("Min: %.4f", min_value);
        ImGui::Text("Max: %.4f", max_value);
        ImGui::Text("Avg: %.4f", avg_value);
        ImGui::NextColumn();
        
        ImGui::Text("Performance:");
        ImGui::Separator();
        ImGui::Text("Render: %.2f ms", render_time_ms);
        ImGui::NextColumn();
        
        ImGui::Text("View Info:");
        ImGui::Separator();
        
        if (show_rx_data) {
            ImGui::Text("RX Antenna: %d/%d", current_antenna_rx + 1, nb_antennas_rx);
            ImGui::Text("Symbols per TTI: %d", symbols_per_tti);
            ImGui::Text("OFDM Size: %d", ofdm_symbol_size);
        } else {
            ImGui::Text("TX Antenna: %d/%d", current_antenna_tx + 1, nb_antennas_tx);
            ImGui::Text("Beam: %d", current_beam);
            ImGui::Text("Samples: %d", samples_per_frame);
        }
        
        ImGui::NextColumn();
        
        ImGui::Text("Display:");
        ImGui::Separator();
        if (show_magnitude) {
            ImGui::Text("Mode: Magnitude");
        } else {
            ImGui::Text("Mode: Phase");
        }
        ImGui::Text("Zoom: %.2fx", zoom_level);
        ImGui::Text("Scale: %s", show_db_scale ? "dB" : "Linear");
        
        ImGui::Columns(1);
    }

