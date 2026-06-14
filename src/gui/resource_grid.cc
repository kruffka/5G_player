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

void NRResourceGrid::InitializeGrid(int num_rbs, int symbols_per_slot, int num_slots, int koffset_ntn_ul) {
    num_rbs_ = num_rbs;
    nof_symbols_per_slot = symbols_per_slot;
    num_slots_per_frame_ = num_slots;
    
    dl_frame_symbols_ = symbols_per_slot * num_slots;
    
    int ul_extra_symbols = koffset_ntn_ul * symbols_per_slot;
    ul_frame_symbols_ = dl_frame_symbols_ + ul_extra_symbols;
    
    // Инициализация DL сетки (только 1 кадр)
    grid_dl_.resize(num_rbs_, std::vector<ResourceBlock>(dl_frame_symbols_));
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < dl_frame_symbols_; ++j) {
            grid_dl_[i][j] = {i * dl_frame_symbols_ + j, false, -1, 0};
        }
    }
    
    // Инициализация UL сетки (может быть расширена)
    grid_ul_.resize(num_rbs_, std::vector<ResourceBlock>(ul_frame_symbols_));
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < ul_frame_symbols_; ++j) {
            grid_ul_[i][j] = {i * ul_frame_symbols_ + j, false, -1, 0};
        }
    }
    
    // Сохраняем koffset для NTN режима
    if (koffset_ntn_ul > 0) {
        is_ntn_mode_ = true;
        ntn_koffset_ul_slots_ = koffset_ntn_ul;
        ntn_koffset_dl_slots_ = 0;  // DL всегда 0 для NTN
    }
}

void NRResourceGrid::ConfigureNTN(int koffset_ul_slots, int koffset_dl_slots) {
    is_ntn_mode_ = true;
    ntn_koffset_ul_slots_ = koffset_ul_slots;
    ntn_koffset_dl_slots_ = 0;  // DL всегда 0 согласно 3GPP TS 38.213
    
    // Пересоздаем только UL сетку с новым расширением
    int total_ul_symbols = dl_frame_symbols_ + ntn_koffset_ul_slots_ * nof_symbols_per_slot;
    
    auto old_grid_ul = std::move(grid_ul_);
    grid_ul_.resize(num_rbs_, std::vector<ResourceBlock>(total_ul_symbols));
    
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < total_ul_symbols; ++j) {
            grid_ul_[i][j] = {i * total_ul_symbols + j, false, -1, 0};
        }
    }
    
    ul_frame_symbols_ = total_ul_symbols;
    // DL сетка остается без изменений!
}

void NRResourceGrid::ClearSlot(int slot) {
    int symbols_per_slot = nof_symbols_per_slot;
    int start_sym = slot * symbols_per_slot;
    int end_sym = start_sym + symbols_per_slot;
    
    // Очищаем DL слот (только в пределах DL кадра)
    int dl_max_symbols = grid_dl_[0].size();
    int dl_end_sym = std::min(end_sym, dl_max_symbols);
    ClearAllocation(0, num_rbs_, start_sym, dl_end_sym, grid_dl_);
    
    // Очищаем UL слот (может быть расширен)
    int ul_max_symbols = grid_ul_[0].size();
    int ul_end_sym = std::min(end_sym, ul_max_symbols);
    ClearAllocation(0, num_rbs_, start_sym, ul_end_sym, grid_ul_);
}

// NTN версия с учетом koffset (только для UL)
void NRResourceGrid::UpdateGrid(int frame, int slot, uint32_t *vrb_map_dl, uint32_t *vrb_map_ul, int current_timing_advance) {
    current_frame_num_ = frame;
    current_slot_num_ = slot;
    
    ntn_current_ta_ = current_timing_advance;
    ClearSlot(slot);
    
    int dl_symbols_before = slot * nof_symbols_per_slot;
    
    for (int rb = 0; rb < MAX_BWP_SIZE; ++rb) {
        uint32_t entry = vrb_map_dl[rb];
        if (entry == 0) continue;
        
        uint16_t symbol_mask = entry & 0x3FFF;
        uint16_t rnti = entry >> 16;
        if (symbol_mask == 0) continue;
        
        int start_sym = __builtin_ctz(symbol_mask);
        int duration  = __builtin_popcount(symbol_mask);
        int abs_sym_start = start_sym + dl_symbols_before;
        int abs_sym_end   = abs_sym_start + duration - 1;
        
        // Проверка границ DL сетки
        if (abs_sym_start >= dl_frame_symbols_) continue;
        if (abs_sym_end >= dl_frame_symbols_) {
            abs_sym_end = dl_frame_symbols_ - 1;
        }
        
        int rb_end = rb;
        while (rb_end + 1 < MAX_BWP_SIZE && vrb_map_dl[rb_end + 1] == entry) {
            rb_end++;
        }
        
        if (entry & VRB_MAP_SSB_TAG) {
            AllocateSSB(rb, abs_sym_start);
            rb += 19;
            continue;
        }
        
        uint32_t color = 0;
        if (entry & VRB_MAP_PDCCH_TAG) color = SIB1_DCI_COLOR;
        else if (entry & VRB_MAP_PDSCH_TAG) color = SIB1_DCI_COLOR;
        
        if (color) {
            SetAllocation(rb, rb_end + 1, abs_sym_start, abs_sym_end, rnti, color, grid_dl_);
        }
        rb = rb_end;
    }
    
    int physical_slot = slot + ntn_koffset_ul_slots_;
    int ul_symbols_before = physical_slot * nof_symbols_per_slot;
    
    printf("UL Update: logical_slot=%d, physical_slot=%d, offset=%d, before=%d, max_symbols=%d\n",
           slot, physical_slot, ntn_koffset_ul_slots_, ul_symbols_before, ul_frame_symbols_);
    
    for (int rb = 0; rb < MAX_BWP_SIZE; ++rb) {
        uint32_t entry = vrb_map_ul[rb];
        if (entry == 0) continue;
        
        uint16_t symbol_mask = entry & 0x3FFF;
        uint16_t rnti = entry >> 16;
        uint16_t type = entry & (0x3 << 14);
        
        if (symbol_mask == 0) continue;
        
        int start_sym = __builtin_ctz(symbol_mask);
        int duration  = __builtin_popcount(symbol_mask);
        int abs_sym_start = start_sym + ul_symbols_before; // + ntn_current_ta_;
        int abs_sym_end   = abs_sym_start + duration - 1;
        
        // UL может выходить за пределы - обрезаем
        if (abs_sym_start >= ul_frame_symbols_) continue;
        if (abs_sym_end >= ul_frame_symbols_) {
            abs_sym_end = ul_frame_symbols_ - 1;
        }
        
        int rb_end = rb;
        while (rb_end + 1 < MAX_BWP_SIZE && vrb_map_ul[rb_end + 1] == entry) {
            rb_end++;
        }
        
        uint32_t color = 0;
        switch (type) {
            case VRB_MAP_PRACH_TAG: color = PRACH_COLOR; break;
            case VRB_MAP_PUSCH_TAG: color = PUSCH_COLOR; break;
            case VRB_MAP_PUCCH_TAG: color = PUCCH_COLOR; break;
        }
        
        if (color) {
            SetAllocation(rb, rb_end + 1, abs_sym_start, abs_sym_end, rnti, color, grid_ul_);
        }
        rb = rb_end;
    }
}

void NRResourceGrid::AllocateSSB(int start_rb, int abs_sym) {
    // SSB занимает 20 RB
    if (start_rb + 20 > num_rbs_) return;
    
    // Символ 0: PSS (центр, 127 поднесущих ~ 10 RB)
    SetAllocation(start_rb + 5, start_rb + 15, abs_sym, abs_sym, SSB_ID, PSS_COLOR, grid_dl_);
    // Символ 1: PBCH (все 20 RB)
    SetAllocation(start_rb, start_rb + 20, abs_sym + 1, abs_sym + 1, SSB_ID, PBCH_COLOR, grid_dl_);
    // Символ 2: SSS + PBCH
    SetAllocation(start_rb, start_rb + 3, abs_sym + 2, abs_sym + 2, SSB_ID, PBCH_COLOR, grid_dl_);
    SetAllocation(start_rb + 5, start_rb + 15, abs_sym + 2, abs_sym + 2, SSB_ID, SSS_COLOR, grid_dl_);
    SetAllocation(start_rb + 17, start_rb + 20, abs_sym + 2, abs_sym + 2, SSB_ID, PBCH_COLOR, grid_dl_);
    // Символ 3: PBCH
    SetAllocation(start_rb, start_rb + 20, abs_sym + 3, abs_sym + 3, SSB_ID, PBCH_COLOR, grid_dl_);
}

void NRResourceGrid::Update() {
    if (std::abs(zoom_level - target_zoom_level) > 0.001f) {
        zoom_level = zoom_level + (target_zoom_level - zoom_level) * zoom_smoothing;
    } else {
        zoom_level = target_zoom_level;
    }
}

void NRResourceGrid::DrawGrid() {
    NRResourceGrid::Update();
    ImGui::BeginChild("SplitTabContent", ImVec2(0, 0), true);
    
    static float splitter_height = 0.1f;
    float available_height = ImGui::GetContentRegionAvail().y;
    
    ImGui::BeginChild("TopPane", ImVec2(0, available_height * splitter_height), true);
    NRResourceGrid::DrawZoomControls();
    NRResourceGrid::DrawLegend();
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "Current frame.slot: %d.%d", current_frame_num_, current_slot_num_);
    ImGui::EndChild();
    
    ImGui::InvisibleButton("##splitter", ImVec2(-1, 5.0f));
    if (ImGui::IsItemActive()) {
        splitter_height += ImGui::GetIO().MouseDelta.y / available_height;
        splitter_height = std::clamp(splitter_height, 0.1f, 0.9f);
    }
    if (ImGui::IsItemHovered()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
    }
    
    ImGui::BeginChild("BottomPane", ImVec2(0, 0), true);
    NRResourceGrid::DrawScrollableGrid();
    NRResourceGrid::DrawStatistics();
    ImGui::EndChild();
    ImGui::EndChild();
}

void NRResourceGrid::SetAllocation(int start_rb, int end_rb, int start_sym, int end_sym, 
                                   int user_id, uint32_t color, 
                                   std::vector<std::vector<ResourceBlock>>& grid) {  
    int max_sym = grid[0].size();
    for (int i = start_rb; i <= end_rb && i < num_rbs_; ++i) {
        for (int j = start_sym; j <= end_sym && j < max_sym; ++j) {
            grid[i][j] = {i * max_sym + j, true, user_id, color};
        }
    }
}

void NRResourceGrid::ClearAllocation(int start_rb, int end_rb, int start_sym, int end_sym, 
                                     std::vector<std::vector<ResourceBlock>>& grid) {    
    int max_sym = grid[0].size();
    for (int i = start_rb; i <= end_rb && i < num_rbs_; ++i) {
        for (int j = start_sym; j <= end_sym && j < max_sym; ++j) {
            grid[i][j] = {i * max_sym + j, false, -1, 0};
        }
    }
}

void NRResourceGrid::ResetAllocations() {
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < dl_frame_symbols_; ++j) {
            grid_dl_[i][j].allocated = false;
            grid_dl_[i][j].user_id = -1;
        }
        for (int j = 0; j < ul_frame_symbols_; ++j) {
            grid_ul_[i][j].allocated = false;
            grid_ul_[i][j].user_id = -1;
        }
    }
}

float NRResourceGrid::GetUtilization(std::vector<std::vector<ResourceBlock>>& grid) const {
    int allocated_blocks = 0;
    int total_blocks = num_rbs_ * grid[0].size();
    for (const auto& row : grid) {
        for (const auto& rb : row) {
            if (rb.allocated) allocated_blocks++;
        }
    }
    return (float)allocated_blocks / total_blocks * 100.0f;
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
        float mouse_content_x = (current_scroll.x + mouse_rel_view_x) / old_zoom;
        float mouse_content_y = (current_scroll.y + mouse_rel_view_y) / old_zoom;
        
        float cell_size = 20.0f * target_zoom_level;
        float spacing   = 2.0f * target_zoom_level;
        float single_grid_height = 40.0f + num_rbs_ * (cell_size + spacing);
        float grid_gap = 30.0f * target_zoom_level;
        
        // Используем максимальную ширину из DL и UL для скролла
        int max_symbols = std::max(dl_frame_symbols_, ul_frame_symbols_);
        float grid_width = max_symbols * (cell_size + spacing) + 100.0f;
        float grid_height = 2.0f * single_grid_height + grid_gap;
        
        ImVec2 canvas_size = ImGui::GetContentRegionAvail();
        float new_scroll_x = mouse_content_x * target_zoom_level - mouse_rel_view_x;
        float new_scroll_y = mouse_content_y * target_zoom_level - mouse_rel_view_y;
        float max_scroll_x = std::max(0.0f, grid_width - canvas_size.x);
        float max_scroll_y = std::max(0.0f, grid_height - canvas_size.y);
        
        ImGui::SetScrollX(std::clamp(new_scroll_x, 0.0f, max_scroll_x));
        ImGui::SetScrollY(std::clamp(new_scroll_y, 0.0f, max_scroll_y));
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
    ImGui::ColorButton("##PSS", ImVec4(0.0f, 0.8f, 0.0f, 1.0f));
    ImGui::SameLine(); ImGui::Text("PSS");
    ImGui::SameLine();
    ImGui::ColorButton("##SSS", ImVec4(0.8f, 0.8f, 0.0f, 1.0f));
    ImGui::SameLine(); ImGui::Text("SSS");
    ImGui::SameLine();
    ImGui::ColorButton("##PBCH", ImVec4(0.0f, 0.6f, 1.0f, 1.0f));
    ImGui::SameLine(); ImGui::Text("PBCH");
    ImGui::SameLine();
    ImGui::ColorButton("##PDSCH", ImVec4(0.0f, 0.4f, 0.8f, 1.0f));
    ImGui::SameLine(); ImGui::Text("PDSCH/PDCCH");
    ImGui::SameLine();
    ImGui::ColorButton("##PUSCH", ImVec4(0.8f, 0.4f, 0.0f, 1.0f));
    ImGui::SameLine(); ImGui::Text("PUSCH");
    ImGui::SameLine();
    ImGui::ColorButton("##PUCCH", ImVec4(0.8f, 0.0f, 0.8f, 1.0f));
    ImGui::SameLine(); ImGui::Text("PUCCH");
    ImGui::SameLine();
    ImGui::ColorButton("##PRACH", ImVec4(1.0f, 0.0f, 0.0f, 1.0f));
    ImGui::SameLine(); ImGui::Text("PRACH");
}

void NRResourceGrid::HandleScrollEvents(float grid_width, float grid_height) {
    if (!ImGui::IsWindowHovered()) return;
    
    ImGuiIO& io = ImGui::GetIO();
    float wheel = io.MouseWheel;
    if (wheel == 0) return;
    
    ImVec2 current_scroll = ImVec2(ImGui::GetScrollX(), ImGui::GetScrollY());
    ImVec2 canvas_size = ImGui::GetContentRegionAvail();
    float max_scroll_x = std::max(0.0f, grid_width - canvas_size.x);
    float max_scroll_y = std::max(0.0f, grid_height - canvas_size.y);
    
    if (ImGui::IsWindowHovered() && io.KeyCtrl) {
        ImVec2 mouse_pos = ImGui::GetMousePos();
        ImVec2 canvas_pos = ImGui::GetCursorScreenPos();
        float mouse_rel_view_x = mouse_pos.x - canvas_pos.x;
        float mouse_rel_view_y = mouse_pos.y - canvas_pos.y;
        SmoothZoom(wheel, mouse_rel_view_x, mouse_rel_view_y);
    }
    else if (io.KeyShift) {
        float new_scroll_x = current_scroll.x - wheel * horizontal_scroll_speed;
        ImGui::SetScrollX(std::clamp(new_scroll_x, 0.0f, max_scroll_x));
    }
    else {
        float new_scroll_y = current_scroll.y - wheel * vertical_scroll_speed;
        ImGui::SetScrollY(std::clamp(new_scroll_y, 0.0f, max_scroll_y));
    }
}

void NRResourceGrid::DrawScrollableGrid() {
    const float base_cell_size = 20.0f;
    const float base_spacing = 2.0f;
    
    float cell_size = base_cell_size * zoom_level;
    float spacing = base_spacing * zoom_level;
    float single_grid_height = 40.0f + num_rbs_ * (cell_size + spacing);
    float grid_gap = 30.0f * zoom_level;
    
    // Используем максимальную ширину из DL и UL для скролла
    int max_symbols = std::max(dl_frame_symbols_, ul_frame_symbols_);
    float grid_width = max_symbols * (cell_size + spacing) + 100.0f;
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
    draw_list->PushClipRect(window_pos, ImVec2(window_pos.x + window_size.x, window_pos.y + window_size.y), true);
    
    float visible_top = scroll_pos.y;
    float visible_bottom = scroll_pos.y + window_size.y;
    
    // =====================================================================
    // DL сетка (фиксированная длина - 1 кадр)
    // =====================================================================
    {
        float dl_grid_top = 40;
        int dl_start_row = std::max(0, (int)((visible_top - dl_grid_top) / (cell_size + spacing)) - 2);
        int dl_end_row   = std::min(num_rbs_, (int)((visible_bottom - dl_grid_top) / (cell_size + spacing)) + 2);
        
        // Определяем видимые колонки для DL
        int dl_start_col = std::max(0, (int)((scroll_pos.x - 80) / (cell_size + spacing)) - 2);
        int dl_end_col = std::min(dl_frame_symbols_, (int)((scroll_pos.x + window_size.x - 80) / (cell_size + spacing)) + 2);
        
        draw_list->AddText(ImVec2(canvas_pos.x + 80, canvas_pos.y + 5), 
                          IM_COL32(100, 150, 255, 255), "DOWNLINK (DL)");
        
        for (int i = dl_start_row; i < dl_end_row && i < num_rbs_; ++i) {
            for (int j = dl_start_col; j < dl_end_col; ++j) {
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
    // UL сетка (может быть расширена для NTN)
    // =====================================================================
    {
        float ul_offset = single_grid_height + grid_gap;
        float ul_grid_top = 40 + ul_offset;
        int ul_start_row = std::max(0, (int)((visible_top - ul_grid_top) / (cell_size + spacing)) - 2);
        int ul_end_row   = std::min(num_rbs_, (int)((visible_bottom - ul_grid_top) / (cell_size + spacing)) + 2);
        
        // UL может иметь больше символов
        int ul_start_col = std::max(0, (int)((scroll_pos.x - 80) / (cell_size + spacing)) - 2);
        int ul_end_col = std::min(ul_frame_symbols_, (int)((scroll_pos.x + window_size.x - 80) / (cell_size + spacing)) + 2);
        
        const char* ul_title = "UPLINK (UL)";
        draw_list->AddText(ImVec2(canvas_pos.x + 80, canvas_pos.y + 5 + ul_offset), 
                          IM_COL32(255, 150, 100, 255), ul_title);
        
        for (int i = ul_start_row; i < ul_end_row && i < num_rbs_; ++i) {
            for (int j = ul_start_col; j < ul_end_col; ++j) {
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

void NRResourceGrid::DrawAxisLabels(ImDrawList* draw_list, ImVec2 canvas_pos, float cell_size, float spacing, 
                                    float single_grid_height, float grid_gap) {
    int max_symbols = std::max(dl_frame_symbols_, ul_frame_symbols_);
    
    // =====================================================================
    // DL оси
    // =====================================================================
    // Подписи RB
    for (int i = 0; i < num_rbs_; i += 12) {
        ImVec2 text_pos = ImVec2(canvas_pos.x + 5, canvas_pos.y + 40 + i * (cell_size + spacing) + (cell_size / 2 - 7));
        draw_list->AddText(text_pos, IM_COL32(200, 200, 200, 255), std::to_string(i).c_str());
    }
    
    // Номера слотов для DL
    for (int j = 0; j < dl_frame_symbols_; j += nof_symbols_per_slot) {
        int slot_number = j / nof_symbols_per_slot;
        ImVec2 slot_text_pos = ImVec2(
            canvas_pos.x + 80 + j * (cell_size + spacing) + (7 * (cell_size + spacing)) - 8,
            canvas_pos.y + 20
        );
        draw_list->AddText(slot_text_pos, IM_COL32(255, 255, 0, 255), std::to_string(slot_number).c_str());
        
        if (j > 0) {
            ImVec2 line_start = ImVec2(canvas_pos.x + 80 + j * (cell_size + spacing) - spacing, canvas_pos.y + 40);
            ImVec2 line_end = ImVec2(line_start.x, canvas_pos.y + 40 + num_rbs_ * (cell_size + spacing));
            draw_list->AddLine(line_start, line_end, IM_COL32(255, 255, 0, 150), 2.0f * zoom_level);
        }
    }
    
    draw_list->AddText(ImVec2(canvas_pos.x + 5, canvas_pos.y + 15), IM_COL32(255, 255, 255, 255), "Resource Blocks");
    draw_list->AddText(ImVec2(canvas_pos.x + 180, canvas_pos.y), IM_COL32(255, 255, 255, 255), "OFDM Symbols/Slots");
    
    // =====================================================================
    // UL оси
    // =====================================================================
    canvas_pos.y += single_grid_height + grid_gap;
    
    // Подписи RB
    for (int i = 0; i < num_rbs_; i += 12) {
        ImVec2 text_pos = ImVec2(canvas_pos.x + 5, canvas_pos.y + 40 + i * (cell_size + spacing) + (cell_size / 2 - 7));
        draw_list->AddText(text_pos, IM_COL32(200, 200, 200, 255), std::to_string(i).c_str());
    }
    
    // Номера слотов для UL (учитываем koffset)
    for (int j = 0; j < ul_frame_symbols_; j += nof_symbols_per_slot) {
        int slot_number = j / nof_symbols_per_slot;
        ImVec2 slot_text_pos = ImVec2(
            canvas_pos.x + 80 + j * (cell_size + spacing) + (7 * (cell_size + spacing)) - 8,
            canvas_pos.y + 20
        );
        
        // Для NTN режима выделяем слоты со смещением
        if (is_ntn_mode_ && slot_number >= num_slots_per_frame_) {
            draw_list->AddText(slot_text_pos, IM_COL32(255, 200, 100, 255), 
                            std::to_string(slot_number).c_str());
            
            // Маленький текст с логическим слотом
            ImVec2 logical_text_pos = ImVec2(
                slot_text_pos.x,
                slot_text_pos.y + 12  // Ниже основного
            );
            draw_list->AddText(logical_text_pos, IM_COL32(200, 200, 200, 200), std::to_string(slot_number % num_slots_per_frame_).c_str());
        } else {
            draw_list->AddText(slot_text_pos, IM_COL32(255, 255, 0, 255), std::to_string(slot_number).c_str());
        }
        
        if (j > 0) {
            ImVec2 line_start = ImVec2(canvas_pos.x + 80 + j * (cell_size + spacing) - spacing, canvas_pos.y + 40);
            ImVec2 line_end = ImVec2(line_start.x, canvas_pos.y + 40 + num_rbs_ * (cell_size + spacing));
            draw_list->AddLine(line_start, line_end, IM_COL32(255, 255, 0, 150), 2.0f * zoom_level);
        }
    }
    
}

void NRResourceGrid::HandleCellHover(ImDrawList* draw_list, ImVec2 rect_min, ImVec2 rect_max, 
                                     int i, int j, std::vector<std::vector<ResourceBlock>>& grid) {
    if (ImGui::IsMouseHoveringRect(rect_min, rect_max)) {
        draw_list->AddRect(rect_min, rect_max, IM_COL32(255, 255, 255, 200), 0, 0, 2.0f);
        
        if (ImGui::BeginTooltip()) {
            const ResourceBlock& rb = grid[i][j];
            ImGui::Text("Resource Block Details:");
            ImGui::Separator();
            ImGui::Text("ID: %d", rb.id);
            ImGui::Text("Position: [RB %d, Symbol %d]", i, j);
            
            int slot = j / nof_symbols_per_slot;
            int sym_in_slot = j % nof_symbols_per_slot;
            ImGui::Text("Slot: %d, Symbol in slot: %d", slot, sym_in_slot);
            
            if (rb.allocated) {
                const char* type_name = "Unknown";
                if (rb.color == PSS_COLOR) type_name = "PSS (Primary Sync)";
                else if (rb.color == SSS_COLOR) type_name = "SSS (Secondary Sync)";
                else if (rb.color == PBCH_COLOR) type_name = "PBCH";
                else if (rb.color == SIB1_DCI_COLOR) type_name = "PDSCH/PDCCH";
                else if (rb.color == PUSCH_COLOR) type_name = "PUSCH";
                else if (rb.color == PUCCH_COLOR) type_name = "PUCCH";
                else if (rb.color == PRACH_COLOR) type_name = "PRACH";
                
                ImGui::TextColored(ImVec4(0, 1, 0, 1), "Status: Allocated");
                ImGui::Text("Type: %s", type_name);
                ImGui::Text("User ID: %d", rb.user_id);
            } else {
                ImGui::TextColored(ImVec4(1, 1, 0, 1), "Status: Free");
            }
            ImGui::EndTooltip();
        }
    }
}

void NRResourceGrid::DrawStatistics() {
    ImGui::Separator();
    ImGui::Text("Grid Statistics:");
    
    // DL статистика
    int total_blocks_dl = num_rbs_ * dl_frame_symbols_;
    int allocated_dl = GetAllocatedBlocksCount(grid_dl_);
    float utilization_dl = total_blocks_dl > 0 ? 100.0f * allocated_dl / total_blocks_dl : 0.0f;
    
    // UL статистика
    int total_blocks_ul = num_rbs_ * ul_frame_symbols_;
    int allocated_ul = GetAllocatedBlocksCount(grid_ul_);
    float utilization_ul = total_blocks_ul > 0 ? 100.0f * allocated_ul / total_blocks_ul : 0.0f;
    
    ImGui::TextColored(ImVec4(0.4f, 0.6f, 1.0f, 1.0f), "Downlink (DL):");
    ImGui::Text("  Allocated: %d/%d blocks (%.1f %%)", allocated_dl, total_blocks_dl, utilization_dl);
    ImGui::ProgressBar(utilization_dl / 100.0f, ImVec2(-1, 0));
    
    ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.4f, 1.0f), "Uplink (UL):");
    ImGui::Text("  Allocated: %d/%d blocks (%.1f %%)", allocated_ul, total_blocks_ul, utilization_ul);
    ImGui::ProgressBar(utilization_ul / 100.0f, ImVec2(-1, 0));
    
    if (is_ntn_mode_) {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "NTN Metrics:");
        ImGui::Text("  koffset_UL: %d slots (%d symbols)", ntn_koffset_ul_slots_, ntn_koffset_ul_slots_ * nof_symbols_per_slot);
        ImGui::Text("  Current TA: %d symbols", ntn_current_ta_);
        ImGui::Text("  DL Frame Size: %d symbols (1 frame)", dl_frame_symbols_);
        ImGui::Text("  UL Frame Size: %d symbols (%d + koffset)", ul_frame_symbols_, dl_frame_symbols_, ntn_koffset_ul_slots_ * nof_symbols_per_slot);
        
        // Эффективная утилизация UL с учетом TA
        int ta_overhead_symbols = std::abs(ntn_current_ta_);
        int ta_overhead_blocks = num_rbs_ * ta_overhead_symbols;
        float effective_utilization_ul = 100.0f * std::max(0, allocated_ul - ta_overhead_blocks) / total_blocks_ul;
        ImGui::Text("  Effective UL Utilization (w/ TA): %.1f %%", effective_utilization_ul);
        
        // Рекомендации
        if (utilization_ul > 80.0f && ntn_koffset_ul_slots_ > 0) {
            ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.0f, 1.0f), 
                              "  ! High UL load - consider increasing koffset or bandwidth");
        }
        if (std::abs(ntn_current_ta_) > nof_symbols_per_slot / 2) {
            ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.0f, 1.0f), 
                              "  ! Large TA (%d symbols) - may impact scheduling", ntn_current_ta_);
        }
    }
    
    ImGui::Separator();
}

ImU32 NRResourceGrid::GetCellColor(std::vector<std::vector<ResourceBlock>>& grid, int i, int j) const {
    const ResourceBlock& rb = grid[i][j];
    if (!rb.allocated) return IM_COL32(50, 50, 50, 255);
    return rb.color;
}