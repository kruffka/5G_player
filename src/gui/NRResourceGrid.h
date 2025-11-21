#ifndef NRRESOURCEGRID_H
#define NRRESOURCEGRID_H

#include <vector>
#include <cmath>
#include <algorithm>
#include "imgui.h"

struct ResourceBlock {
    int id;
    bool allocated;
    int user_id;
};

class NRResourceGrid {
private:
    std::vector<std::vector<ResourceBlock>> grid;
    int num_subcarriers;
    int num_symbols;
    float frequency_band;
    int nof_symbols_per_slot = 14;
    
    // Zoom и Scroll состояния
    float zoom_level = 1.0f;
    float target_zoom_level = 1.0f; // Для плавного перехода
    ImVec2 scroll_pos = ImVec2(0.0f, 0.0f);
    float min_zoom = 0.1f;
    float max_zoom = 5.0f;
    float zoom_smoothing = 0.3f; // Коэффициент сглаживания (0-1)

public:
    NRResourceGrid(int sc, int sym, float band = 3.5f);
    
    void InitializeGrid();
    void AddTestAllocations();
    void Update();
    void DrawGrid(ImVec2 model_panel_pos, ImVec2 model_panel_size);
    
    void SetAllocation(int start_sc, int end_sc, int start_sym, int end_sym, int user_id);
    void ClearAllocation(int start_sc, int end_sc, int start_sym, int end_sym);
    void ResetAllocations();
    
    float GetUtilization() const;
    int GetAllocatedBlocksCount() const;
    
    void SetZoom(float zoom);
    float GetZoom() const;
    void ZoomIn();
    void ZoomOut();
    void ResetZoom();
    void SmoothZoom(float zoom_delta, float mouse_rel_view_x, float mouse_rel_view_y);
    
    // Геттеры
    int getNumSubcarriers() const { return num_subcarriers; }
    int getNumSymbols() const { return num_symbols; }
    float getFrequencyBand() const { return frequency_band; }
    ImVec2 getScrollPos() const { return scroll_pos; }

private:
    void DrawZoomControls();
    void DrawLegend();
    void HandleScrollEvents(float grid_width, float grid_height);
    void DrawScrollableGrid();
    void DrawAxisLabels(ImDrawList* draw_list, ImVec2 canvas_pos, float cell_size, float spacing);
    void DrawOptimizedGrid(ImDrawList* draw_list, ImVec2 canvas_pos, float cell_size, float spacing);
    void HandleCellHover(ImDrawList* draw_list, ImVec2 rect_min, ImVec2 rect_max, int i, int j);
    void DrawStatistics();
    ImU32 GetCellColor(int i, int j) const;
    
    float horizontal_scroll_speed = 100.0f;
    float vertical_scroll_speed = 100.0f;
};

#endif // NRRESOURCEGRID_H