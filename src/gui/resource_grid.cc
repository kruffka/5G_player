#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>
#include <vector>
#include <cstdio>
#include <string>
#include <algorithm>
#include <iostream>
#include <cmath>
#include "NRResourceGrid.h"

void NRResourceGrid::InitializeGrid(int num_rbs, int symbols_per_slot, int num_slots) {

    num_rbs_ = num_rbs;
    num_symbols_ = symbols_per_slot;
    num_symbols_frame_ = symbols_per_slot * num_slots;
    grid_dl_.resize(num_rbs_, std::vector<ResourceBlock>(num_symbols_frame_));
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < num_symbols_frame_; ++j) {
            grid_dl_[i][j] = {i * num_symbols_frame_ + j, false, -1};
        }
    }

    grid_ul_.resize(num_rbs_, std::vector<ResourceBlock>(num_symbols_frame_));
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < num_symbols_frame_; ++j) {
            grid_ul_[i][j] = {i * num_symbols_frame_ + j, false, -1};
        }
    }
}

void NRResourceGrid::ClearSlot(int slot) {
    ClearAllocation(0, num_rbs_, slot*nof_symbols_per_slot, slot*nof_symbols_per_slot + nof_symbols_per_slot, grid_dl_);
    ClearAllocation(0, num_rbs_, slot*nof_symbols_per_slot, slot*nof_symbols_per_slot + nof_symbols_per_slot, grid_ul_);
}

void NRResourceGrid::UpdateSlot(int slot, uint32_t vrb_map[MAX_NUM_BEAM_PERIODS][MAX_BWP_SIZE], int vbr_map_ul_size, uint16_t *vrb_map_ul) {
    ClearSlot(slot);
    int beam = 0;

    int symbols_before = slot * nof_symbols_per_slot;
    
    for (int rb = 0; rb < MAX_BWP_SIZE; ++rb) {
        uint32_t entry = vrb_map[beam][rb];
        if (entry == 0) continue;

        uint16_t symbol_mask = entry & 0x3FFF;
        uint16_t rnti = 0xffff;

        if (symbol_mask == 0) continue;

        // Находим параметры текущего блока
        int start_sym = __builtin_ctz(symbol_mask);
        int duration  = __builtin_popcount(symbol_mask);
        int abs_sym_start = start_sym + symbols_before;
        int abs_sym_end   = abs_sym_start + duration - 1;

        // Поиск конца сплошного блока (склеиваем RB одного типа)
        int rb_end = rb;
        while (rb_end + 1 < MAX_BWP_SIZE && vrb_map[beam][rb_end + 1] == entry) {
            rb_end++;
        }
        if (entry & VRB_MAP_SSB_TAG) {
            // Для SSB вызываем вашу детальную отрисовку (PSS/SSS/PBCH)
            // Так как мы знаем, что SSB — это спецструктура
            AllocateSSB(rb, abs_sym_start); 
            rb += 19; // Прыгаем на ширину SSB
        }
        if (entry & VRB_MAP_PDCCH_TAG) {
            SetAllocation(rb, rb_end + 1, abs_sym_start, abs_sym_end, rnti, SIB1_DCI_COLOR, grid_dl_);
            rb = rb_end;
        }
        if (entry & VRB_MAP_PDSCH_TAG) {
            SetAllocation(rb, rb_end + 1, abs_sym_start, abs_sym_end, rnti, SIB1_DCI_COLOR, grid_dl_);
            rb = rb_end;
        }
    }

    for (int rb = 0; rb < vbr_map_ul_size; ++rb) {
        uint32_t entry = vrb_map_ul[rb];
        if (entry == 0) continue;

        uint16_t symbol_mask = entry & 0x3FFF;
        uint16_t rnti = 0xffff;
        uint8_t type = (entry >> 14) & 0x3;

        if (symbol_mask == 0) continue;

        // Находим параметры текущего блока
        int start_sym = __builtin_ctz(symbol_mask);
        int duration  = __builtin_popcount(symbol_mask);
        int abs_sym_start = start_sym + symbols_before;
        int abs_sym_end   = abs_sym_start + duration - 1;

        // Поиск конца сплошного блока (склеиваем RB одного типа)
        int rb_end = rb;
        while (rb_end + 1 < MAX_BWP_SIZE && vrb_map_ul[rb_end + 1] == entry) {
            rb_end++;
        }
        switch (type) {
            case VRB_MAP_PRACH_TAG: {
                SetAllocation(rb, rb_end + 1, abs_sym_start, abs_sym_end, rnti, PRACH_COLOR, grid_ul_);
                break;
            }
            case VRB_MAP_PUSCH_TAG: {
                SetAllocation(rb, rb_end + 1, abs_sym_start, abs_sym_end, rnti, PUSCH_COLOR, grid_ul_);
                break;
            }
            case VRB_MAP_PUCCH_TAG: {
                SetAllocation(rb, rb_end + 1, abs_sym_start, abs_sym_end, rnti, PUCCH_COLOR, grid_ul_);
                break;
            }
        }
        rb = rb_end;
    }
}

void NRResourceGrid::AllocateSSB(int start_rb, int abs_sym) {

    // --- Отрисовка всех 4-х символов SSB ---

    // Символ 0: PSS (занимает центральные 127 поднесущих ~ 10 RB)
    SetAllocation(start_rb + 5, start_rb + 15, abs_sym, abs_sym, SSB_ID, PSS_COLOR, grid_dl_);

    // Символ 1: PBCH (занимает все 20 RB)
    SetAllocation(start_rb, start_rb + 20, abs_sym + 1, abs_sym + 1, SSB_ID, PBCH_COLOR, grid_dl_);

    // Символ 2: SSS (центр) + PBCH (по бокам)
    SetAllocation(start_rb, start_rb + 3, abs_sym + 2, abs_sym + 2, SSB_ID, PBCH_COLOR, grid_dl_);
    SetAllocation(start_rb + 5, start_rb + 15, abs_sym + 2, abs_sym + 2, SSB_ID, SSS_COLOR, grid_dl_);
    SetAllocation(start_rb + 17, start_rb + 20, abs_sym + 2, abs_sym + 2, SSB_ID, PBCH_COLOR, grid_dl_);

    // Символ 3: PBCH (занимает все 20 RB)
    SetAllocation(start_rb, start_rb + 20, abs_sym + 3, abs_sym + 3, SSB_ID, PBCH_COLOR, grid_dl_);

    // Прыгаем через 20 RB, так как мы их только что полностью обработали
}

void NRResourceGrid::Update() {
    // Плавная интерполяция зума
    if (std::abs(zoom_level - target_zoom_level) > 0.001f) {
        zoom_level = zoom_level + (target_zoom_level - zoom_level) * zoom_smoothing;
    } else {
        zoom_level = target_zoom_level;
    }
}

void NRResourceGrid::DrawGrid() {

    // Обновляем состояние зума
    NRResourceGrid::Update();

    ImGui::BeginChild("SplitTabContent", ImVec2(0, 0), true);
    
    static float splitter_height = 0.1f; // Относительная высота (0.0-1.0)
    float available_height = ImGui::GetContentRegionAvail().y;
    
    // Верхняя часть
    ImGui::BeginChild("TopPane", ImVec2(0, available_height * splitter_height), true);
    NRResourceGrid::DrawZoomControls();
    NRResourceGrid::DrawLegend();
    ImGui::EndChild();
    
    // Splitter
    ImGui::InvisibleButton("##splitter", ImVec2(-1, 5.0f));
    if (ImGui::IsItemActive()) {
        splitter_height += ImGui::GetIO().MouseDelta.y / available_height;
        splitter_height = std::clamp(splitter_height, 0.1f, 0.9f);
    }
    if (ImGui::IsItemHovered()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
    }
    
    // Нижняя часть
    ImGui::BeginChild("BottomPane", ImVec2(0, 0), true);
    NRResourceGrid::DrawScrollableGrid();

    NRResourceGrid::DrawStatistics();
    ImGui::EndChild();
    
    ImGui::EndChild();


}

void NRResourceGrid::SetAllocation(int start_rb, int end_rb, 
                                   int start_sym, int end_sym, 
                                   int user_id, uint32_t color, 
                                   std::vector<std::vector<ResourceBlock>>& grid) {  
    for (int i = start_rb; i <= end_rb && i < num_rbs_; ++i) {
        for (int j = start_sym; j <= end_sym && j < num_symbols_frame_; ++j) {
            grid[i][j] = {i * num_symbols_frame_ + j, true, user_id, color};
        }
    }
}

void NRResourceGrid::ClearAllocation(int start_rb, int end_rb, 
                                     int start_sym, int end_sym, 
                                     std::vector<std::vector<ResourceBlock>>& grid) {    
    for (int i = start_rb; i <= end_rb && i < num_rbs_; ++i) {
        for (int j = start_sym; j <= end_sym && j < num_symbols_frame_; ++j) {
            grid[i][j] = {i * num_symbols_frame_ + j, false, -1, 0};
        }
    }
}

void NRResourceGrid::ResetAllocations() {
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < num_symbols_frame_; ++j) {
            grid_dl_[i][j].allocated = false;
            grid_dl_[i][j].user_id = -1;
            
            grid_ul_[i][j].allocated = false;
            grid_ul_[i][j].user_id = -1;
        }
    }
}

float NRResourceGrid::GetUtilization(std::vector<std::vector<ResourceBlock>>& grid) const {
    int allocated_blocks = 0;
    for (const auto& row : grid) {
        for (const auto& rb : row) {
            if (rb.allocated) allocated_blocks++;
        }
    }
    return (float)allocated_blocks / (num_rbs_ * num_symbols_frame_) * 100.0f;
}

int NRResourceGrid::GetAllocatedBlocksCount(std::vector<std::vector<ResourceBlock>>& grid) const {
    int count = 0;
    for (const auto& row : grid) {
        for (const auto& rb : row) {
            if (rb.allocated) count++;
        }
    }
    return count;
}

void NRResourceGrid::SetZoom(float zoom) {
    target_zoom_level = std::clamp(zoom, min_zoom, max_zoom);
}

float NRResourceGrid::GetZoom() const {
    return zoom_level;
}

void NRResourceGrid::ZoomIn() {
    SetZoom(target_zoom_level * 1.2f);
}

void NRResourceGrid::ZoomOut() {
    SetZoom(target_zoom_level / 1.2f);
}

void NRResourceGrid::ResetZoom() {
    target_zoom_level = 1.0f;
}

void NRResourceGrid::SmoothZoom(float zoom_delta, float mouse_rel_view_x, float mouse_rel_view_y) {
    float old_zoom = target_zoom_level;
    
    float zoom_factor = std::pow(1.1f, zoom_delta);
    target_zoom_level *= zoom_factor;
    target_zoom_level = std::clamp(target_zoom_level, min_zoom, max_zoom);
    
    if (target_zoom_level != old_zoom) {
        ImVec2 current_scroll = ImVec2(ImGui::GetScrollX(), ImGui::GetScrollY());
        
        // Позиция мыши в координатах контента (старый zoom)
        float mouse_content_x = (current_scroll.x + mouse_rel_view_x) / old_zoom;
        float mouse_content_y = (current_scroll.y + mouse_rel_view_y) / old_zoom;
        
        // Новый скролл
        float new_scroll_x = mouse_content_x * target_zoom_level - mouse_rel_view_x;
        float new_scroll_y = mouse_content_y * target_zoom_level - mouse_rel_view_y;
        
        // Размеры с НОВЫМ zoom
        float cell_size = 20.0f * target_zoom_level;
        float spacing   = 2.0f * target_zoom_level;
        float single_grid_height = 40.0f + num_rbs_ * (cell_size + spacing);
        float grid_gap = 30.0f * target_zoom_level;
        float grid_width  = num_symbols_frame_ * (cell_size + spacing) + 100.0f;
        float grid_height = 2.0f * single_grid_height + grid_gap;
        
        ImVec2 canvas_size = ImGui::GetContentRegionAvail();
        float max_scroll_x = std::max(0.0f, grid_width - canvas_size.x);
        float max_scroll_y = std::max(0.0f, grid_height - canvas_size.y);
        
        new_scroll_x = std::clamp(new_scroll_x, 0.0f, max_scroll_x);
        new_scroll_y = std::clamp(new_scroll_y, 0.0f, max_scroll_y);
        
        ImGui::SetScrollX(new_scroll_x);
        ImGui::SetScrollY(new_scroll_y);
    }
}

void NRResourceGrid::DrawZoomControls() {
    ImGui::Text("Zoom: %.1fx", zoom_level);
    ImGui::SameLine();
    
    if (ImGui::Button("Zoom In")) ZoomIn();
    ImGui::SameLine();
    if (ImGui::Button("Zoom Out")) ZoomOut();
    ImGui::SameLine();
    if (ImGui::Button("Reset Zoom")) ResetZoom();
    ImGui::SameLine();
    
    ImGui::SetNextItemWidth(100);
    if (ImGui::SliderFloat("##Zoom", &target_zoom_level, min_zoom, max_zoom, "%.1fx")) {
        target_zoom_level = std::clamp(target_zoom_level, min_zoom, max_zoom);
    }
}

void NRResourceGrid::DrawLegend() {
    ImGui::Text("Legend:");
    ImGui::SameLine();    
    ImGui::ColorButton("##Free", ImVec4(0.2f, 0.2f, 0.2f, 1.0f));
    ImGui::SameLine(); ImGui::Text("Free");
    ImGui::SameLine();
    ImGui::ColorButton("##SSB", ImVec4(0.0f, 0.8f, 0.0f, 1.0f));
    ImGui::SameLine(); ImGui::Text("User 1");
    ImGui::SameLine();
    ImGui::ColorButton("##User1", ImVec4(0.0f, 0.4f, 1.0f, 1.0f));
    ImGui::SameLine(); ImGui::Text("User 2");
    ImGui::SameLine();
    ImGui::ColorButton("##User2", ImVec4(1.0f, 0.4f, 0.0f, 1.0f));
    ImGui::SameLine(); ImGui::Text("User 3");

}

void NRResourceGrid::HandleScrollEvents(float grid_width, float grid_height) {
    if (!ImGui::IsWindowHovered()) return;
    
    ImGuiIO& io = ImGui::GetIO();
    float wheel = io.MouseWheel;
    
    if (wheel == 0) return;
    
    ImVec2 current_scroll = ImVec2(ImGui::GetScrollX(), ImGui::GetScrollY());
    ImVec2 canvas_size = ImGui::GetContentRegionAvail();
    
    // grid_width и grid_height УЖЕ включают zoom_level (это размер Dummy)
    float max_scroll_x = std::max(0.0f, grid_width - canvas_size.x);
    float max_scroll_y = std::max(0.0f, grid_height - canvas_size.y);
    
    if (ImGui::IsWindowHovered() && io.KeyCtrl) {
        // Ctrl + колесо = Zoom
        ImVec2 mouse_pos = ImGui::GetMousePos();
        ImVec2 canvas_pos = ImGui::GetCursorScreenPos();
        
        float mouse_rel_view_x = mouse_pos.x - canvas_pos.x;
        float mouse_rel_view_y = mouse_pos.y - canvas_pos.y;
        
        SmoothZoom(wheel, mouse_rel_view_x, mouse_rel_view_y);
    }
    else if (io.KeyShift) {
        // Shift + колесо = горизонтальный скролл
        float new_scroll_x = current_scroll.x - wheel * horizontal_scroll_speed;
        new_scroll_x = std::clamp(new_scroll_x, 0.0f, max_scroll_x);
        ImGui::SetScrollX(new_scroll_x);
    }
    else {
        // Обычное колесо = вертикальный скролл
        float new_scroll_y = current_scroll.y - wheel * vertical_scroll_speed;
        new_scroll_y = std::clamp(new_scroll_y, 0.0f, max_scroll_y);
        ImGui::SetScrollY(new_scroll_y);
    }
}

void NRResourceGrid::DrawScrollableGrid() {
    const float base_cell_size = 20.0f;
    const float base_spacing = 2.0f;
    
    float cell_size = base_cell_size * zoom_level;
    float spacing = base_spacing * zoom_level;
    
    float single_grid_height = 40.0f + num_rbs_ * (cell_size + spacing);
    float grid_gap = 30.0f * zoom_level;
    
    float grid_width = num_symbols_frame_ * (cell_size + spacing) + 100.0f;
    float grid_height = 2.0f * single_grid_height + grid_gap;
    
    ImVec2 available_size = ImGui::GetContentRegionAvail();
    available_size.y -= 100.0f;
    
    ImGui::BeginChild("##GridScroll", available_size, false, 
                 ImGuiWindowFlags_HorizontalScrollbar | ImGuiWindowFlags_AlwaysVerticalScrollbar);

    HandleScrollEvents(grid_width, grid_height);
    
    ImVec2 canvas_pos = ImGui::GetCursorScreenPos();
    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    
    scroll_pos = ImVec2(ImGui::GetScrollX(), ImGui::GetScrollY());
            
    ImGui::SetCursorPos(ImVec2(0, 0));
    ImGui::Dummy(ImVec2(grid_width, grid_height));
    
    DrawOptimizedGrid(draw_list, canvas_pos, cell_size, spacing, single_grid_height, grid_gap);
    DrawAxisLabels(draw_list, canvas_pos, cell_size, spacing, single_grid_height, grid_gap);
    
    ImGui::EndChild();
}
void NRResourceGrid::DrawOptimizedGrid(ImDrawList* draw_list, ImVec2 canvas_pos, 
                                       float cell_size, float spacing,
                                       float single_grid_height, float grid_gap) {
    
    ImVec2 window_pos = ImGui::GetWindowPos();
    ImVec2 window_size = ImGui::GetWindowSize();
    ImVec2 clip_min = window_pos;
    ImVec2 clip_max = ImVec2(window_pos.x + window_size.x, window_pos.y + window_size.y);
    
    draw_list->PushClipRect(clip_min, clip_max, true);
    
    // scroll_pos — это текущий скролл (пиксели контента)
    // canvas_pos — позиция левого верхнего угла видимой области
    // Ячейка видна, если: rect_min >= 0 && rect_max <= window_size (в координатах окна)
    
    float visible_top    = scroll_pos.y;                      // верх видимой области в координатах контента
    float visible_bottom = scroll_pos.y + window_size.y;      // низ видимой области
    
    int start_col = std::max(0, (int)((scroll_pos.x - 80) / (cell_size + spacing)) - 2);
    int end_col = std::min(num_symbols_frame_, 
                          (int)((scroll_pos.x + window_size.x - 80) / (cell_size + spacing)) + 2);
    
    // =====================================================================
    // DL-сетка
    // =====================================================================
    {
        float dl_grid_top = 40;  // относительно canvas_pos
        
        int dl_start_row = std::max(0, (int)((visible_top - dl_grid_top) / (cell_size + spacing)) - 2);
        int dl_end_row   = std::min(num_rbs_, (int)((visible_bottom - dl_grid_top) / (cell_size + spacing)) + 2);
        
        draw_list->AddText(ImVec2(canvas_pos.x + 80, canvas_pos.y + 5), 
                          IM_COL32(100, 150, 255, 255), "DOWNLINK (DL)");
        
        for (int i = dl_start_row; i < dl_end_row && i < num_rbs_; ++i) {
            for (int j = start_col; j < end_col; ++j) {
                ImVec2 rect_min = ImVec2(
                    canvas_pos.x + 80 + j * (cell_size + spacing),
                    canvas_pos.y + dl_grid_top + i * (cell_size + spacing)
                );
                ImVec2 rect_max = ImVec2(rect_min.x + cell_size, rect_min.y + cell_size);
                
                ImU32 color = GetCellColor(grid_dl_, i, j);
                draw_list->AddRectFilled(rect_min, rect_max, color);
                
                if (zoom_level > 0.5f) {
                    draw_list->AddRect(rect_min, rect_max, IM_COL32(255, 255, 255, 100), 0, 0, 1.0f);
                }
                
                HandleCellHover(draw_list, rect_min, rect_max, i, j, grid_dl_);
            }
        }
    }
    
    // =====================================================================
    // UL-сетка
    // =====================================================================
    {
        float ul_offset = single_grid_height + grid_gap;
        float ul_grid_top = 40 + ul_offset;  // относительно canvas_pos
        
        int ul_start_row = std::max(0, (int)((visible_top - ul_grid_top) / (cell_size + spacing)) - 2);
        int ul_end_row   = std::min(num_rbs_, (int)((visible_bottom - ul_grid_top) / (cell_size + spacing)) + 2);
        
        draw_list->AddText(ImVec2(canvas_pos.x + 80, canvas_pos.y + 5 + ul_offset), 
                          IM_COL32(255, 150, 100, 255), "UPLINK (UL)");
        
        for (int i = ul_start_row; i < ul_end_row && i < num_rbs_; ++i) {
            for (int j = start_col; j < end_col; ++j) {
                ImVec2 rect_min = ImVec2(
                    canvas_pos.x + 80 + j * (cell_size + spacing),
                    canvas_pos.y + ul_grid_top + i * (cell_size + spacing)
                );
                ImVec2 rect_max = ImVec2(rect_min.x + cell_size, rect_min.y + cell_size);
                
                ImU32 color = GetCellColor(grid_ul_, i, j);
                draw_list->AddRectFilled(rect_min, rect_max, color);
                
                if (zoom_level > 0.5f) {
                    draw_list->AddRect(rect_min, rect_max, IM_COL32(255, 255, 255, 100), 0, 0, 1.0f);
                }
                
                HandleCellHover(draw_list, rect_min, rect_max, i, j, grid_ul_);
            }
        }
    }
    
    draw_list->PopClipRect();
}

void NRResourceGrid::DrawAxisLabels(ImDrawList* draw_list, ImVec2 canvas_pos, float cell_size, float spacing, float single_grid_height, float grid_gap) {
    // =====================================================================
    // DL-сетка
    // =====================================================================
    // Подпись для RB (вертикальная ось)
    for (int i = 0; i < num_rbs_; i += 12) {
        ImVec2 text_pos = ImVec2(
            canvas_pos.x + 5,
            canvas_pos.y + 40 + i * (cell_size + spacing) + (cell_size / 2 - 7)
        );
        draw_list->AddText(text_pos, IM_COL32(200, 200, 200, 255), std::to_string(i).c_str());
    }            
    // Номера слотов 5G
    for (int j = 0; j < num_symbols_frame_; j += nof_symbols_per_slot) {
        int slot_number = j / nof_symbols_per_slot;
        ImVec2 slot_text_pos = ImVec2(
            canvas_pos.x + 80 + j * (cell_size + spacing) + (7 * (cell_size + spacing)) - 8,
            canvas_pos.y + 20
        );
        draw_list->AddText(slot_text_pos, IM_COL32(255, 255, 0, 255), std::to_string(slot_number).c_str());
        
        // Вертикальные линии разделения слотов
        if (j > 0) {
            ImVec2 line_start = ImVec2(
                canvas_pos.x + 80 + j * (cell_size + spacing) - spacing,
                canvas_pos.y + 40
            );
            ImVec2 line_end = ImVec2(
                line_start.x,
                canvas_pos.y + 40 + num_rbs_ * (cell_size + spacing)
            );
            draw_list->AddLine(line_start, line_end, IM_COL32(255, 255, 0, 150), 2.0f * zoom_level);
        }
    }
    
    ImVec2 subcarrier_label_pos = ImVec2(canvas_pos.x + 5, canvas_pos.y + 15);
    draw_list->AddText(subcarrier_label_pos, IM_COL32(255, 255, 255, 255), "Resource Blocks");

    ImVec2 symbols_label_pos = ImVec2(canvas_pos.x + 180, canvas_pos.y);
    draw_list->AddText(symbols_label_pos, IM_COL32(255, 255, 255, 255), "OFDM Symbols/Slots");

    // =====================================================================
    // UL-сетка
    // =====================================================================

    canvas_pos.y += single_grid_height + grid_gap;

    // Подпись для RB (вертикальная ось)
    for (int i = 0; i < num_rbs_; i += 12) {
        ImVec2 text_pos = ImVec2(
            canvas_pos.x + 5,
            canvas_pos.y + 40 + i * (cell_size + spacing) + (cell_size / 2 - 7)
        );
        draw_list->AddText(text_pos, IM_COL32(200, 200, 200, 255), std::to_string(i).c_str());
    }
    subcarrier_label_pos = ImVec2(canvas_pos.x + 5, canvas_pos.y + 15);
            
    // Номера слотов 5G
    for (int j = 0; j < num_symbols_frame_; j += nof_symbols_per_slot) {
        int slot_number = j / nof_symbols_per_slot;
        ImVec2 slot_text_pos = ImVec2(
            canvas_pos.x + 80 + j * (cell_size + spacing) + (7 * (cell_size + spacing)) - 8,
            canvas_pos.y + 20
        );
        draw_list->AddText(slot_text_pos, IM_COL32(255, 255, 0, 255), std::to_string(slot_number).c_str());
        
        // Вертикальные линии разделения слотов
        if (j > 0) {
            ImVec2 line_start = ImVec2(
                canvas_pos.x + 80 + j * (cell_size + spacing) - spacing,
                canvas_pos.y + 40
            );
            ImVec2 line_end = ImVec2(
                line_start.x,
                canvas_pos.y + 40 + num_rbs_ * (cell_size + spacing)
            );
            draw_list->AddLine(line_start, line_end, IM_COL32(255, 255, 0, 150), 2.0f * zoom_level);
        }
    }
}

void NRResourceGrid::HandleCellHover(ImDrawList* draw_list, ImVec2 rect_min, ImVec2 rect_max, int i, int j, std::vector<std::vector<ResourceBlock>>& grid) {
    if (ImGui::IsMouseHoveringRect(rect_min, rect_max)) {
        // Подсветка ячейки
        draw_list->AddRect(rect_min, rect_max, IM_COL32(255, 255, 255, 200), 0, 0, 2.0f);
        
        // Tooltip
        if (ImGui::BeginTooltip()) {
            const ResourceBlock& rb = grid[i][j];
            ImGui::Text("Resource Block Details:");
            ImGui::Separator();
            ImGui::Text("ID: %d", rb.id);
            ImGui::Text("Position: [%d, %d]", i, j);
            ImGui::Text("#RB: %d", i);
            ImGui::Text("#Symbol: %d", j % nof_symbols_per_slot);
            ImGui::Text("#Slot: %d", j / nof_symbols_per_slot);
            if (rb.allocated) {
                switch (rb.user_id) {
                    case SI_RNTI_ID: {
                        ImGui::TextColored(ImVec4(0, 1, 0, 1), "Broadcast SIB1");
                        break;
                    }
                    case SSB_ID: {
                        ImGui::TextColored(ImVec4(0, 1, 0, 1), "Broadcast SSB");
                        break;   
                    }
                    default: {
                        ImGui::TextColored(ImVec4(0, 1, 0, 1), "Allocated to User %d", rb.user_id);
                        break;
                    }
                }
        
            } else {
                ImGui::TextColored(ImVec4(1, 1, 0, 1), "Status: Free");
            }
            ImGui::EndTooltip();
        }
        
        // Обработка кликов для демонстрации
        // if (ImGui::IsMouseClicked(0)) { // Левый клик
        //     // Переключаем состояние ячейки
        //     grid[i][j].allocated = !grid[i][j].allocated;
        //     if (grid[i][j].allocated) {
        //         grid[i][j].user_id = (i + j) % 3 + 1;
        //     }
        // }
    }
}

void NRResourceGrid::DrawStatistics() {
    ImGui::Separator();
    ImGui::Text("Grid Statistics:");
    
    // DL статистика
    int allocated_dl = GetAllocatedBlocksCount(grid_dl_);
    int total_blocks = num_rbs_ * num_symbols_frame_;
    float utilization_dl = total_blocks > 0 ? 100.0f * allocated_dl / total_blocks : 0.0f;
    
    // UL статистика
    int allocated_ul = GetAllocatedBlocksCount(grid_ul_);
    float utilization_ul = total_blocks > 0 ? 100.0f * allocated_ul / total_blocks : 0.0f;
    
    // DL
    ImGui::TextColored(ImVec4(0.4f, 0.6f, 1.0f, 1.0f), "Downlink (DL):");
    ImGui::Text("  Allocated: %d/%d blocks (%.1f %%)", 
               allocated_dl, total_blocks, utilization_dl);
    ImGui::ProgressBar(utilization_dl / 100.0f, ImVec2(-1, 0), 
                      utilization_dl > 80.0f ? "High load" : "");
    
    // UL
    ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.4f, 1.0f), "Uplink (UL):");
    ImGui::Text("  Allocated: %d/%d blocks (%.1f %%)", 
               allocated_ul, total_blocks, utilization_ul);
    ImGui::ProgressBar(utilization_ul / 100.0f, ImVec2(-1, 0), 
                      utilization_ul > 80.0f ? "High load" : "");
    
    ImGui::Separator();
}

ImU32 NRResourceGrid::GetCellColor(std::vector<std::vector<ResourceBlock>>& grid, int i, int j) const {
    const ResourceBlock& rb = grid[i][j];
    if (!rb.allocated) {
        return IM_COL32(50, 50, 50, 255);
    }
    
    return rb.color;
}

#ifdef MAIN
// Global variables
static NRResourceGrid* resource_grid = nullptr;
int main(int, char**)
{
    // Setup GLFW
    glfwSetErrorCallback([](int error, const char* description) {
        fprintf(stderr, "GLFW Error %d: %s\n", error, description);
    });

    if (!glfwInit())
        return 1;

    // Decide GL+GLSL versions
#if defined(IMGUI_IMPL_OPENGL_ES2)
    // GL ES 2.0 + GLSL 100
    const char* glsl_version = "#version 100";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
    glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_ES_API);
#elif defined(__APPLE__)
    // GL 3.2 + GLSL 150
    const char* glsl_version = "#version 150";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#else
    // GL 3.0 + GLSL 130
    const char* glsl_version = "#version 130";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
#endif

    // Create window with graphics context
    GLFWwindow* window = glfwCreateWindow(1400, 900, "5G NR Resource Grid Visualizer", NULL, NULL);
    if (window == NULL)
        return 1;
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // Enable vsync

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO(); (void)io;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    // Setup Dear ImGui style
    ImGui::StyleColorsDark();

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init(glsl_version);

    // Create resource grid

    // Main loop
    while (!glfwWindowShouldClose(window))
    {
        glfwPollEvents();

        // Start the Dear ImGui frame
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        
        // Draw our 5G resource grid
        if (resource_grid) {
            resource_grid->DrawGrid();
        }

        // Rendering
        ImGui::Render();
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    // Cleanup
    delete resource_grid;
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    return 0;
}
#endif // MAIN