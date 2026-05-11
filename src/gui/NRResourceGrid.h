#ifndef NRRESOURCEGRID_H
#define NRRESOURCEGRID_H

#include <vector>
#include <cmath>
#include <algorithm>
#include "imgui.h"
#include "nr_common.h"

#define SI_RNTI_ID (0xffff)
#define SSB_ID (0x10000)

#define PSS_COLOR (0xffc24100)
#define SSS_COLOR (0xff69ba2a)
#define PBCH_COLOR (0xff21deff)
#define SIB1_DCI_COLOR (0xff71f210)
#define SIB1_COLOR (0xffed9564)

#define PRACH_COLOR (0xffed9564)
#define PUCCH_COLOR (0xffed9564)
#define PUSCH_COLOR (0xffed9564)

struct ResourceBlock {
    int id;
    bool allocated;
    int user_id;
    uint32_t color;
};

class NRResourceGrid {
private:

    std::vector<std::vector<ResourceBlock>> grid_dl_;
    std::vector<std::vector<ResourceBlock>> grid_ul_;

    int num_rbs_;
    int num_symbols_;
    int num_symbols_frame_;
    float frequency_band;
    int nof_symbols_per_slot = 14;
    
    // Zoom и Scroll состояния
    float zoom_level = 1.0f;
    float target_zoom_level = 1.0f; // Для плавного перехода
    ImVec2 scroll_pos = ImVec2(0.0f, 0.0f);
    float min_zoom = 0.1f;
    float max_zoom = 5.0f;
    float zoom_smoothing = 0.3f; // Коэффициент сглаживания (0-1)

    NRResourceGrid() = default;
    ~NRResourceGrid() = default;
public:

    static NRResourceGrid& getInstance() {
        static NRResourceGrid instance;
        return instance;
    }
    // Удаляем копирование и присваивание
    NRResourceGrid(const NRResourceGrid&) = delete;
    NRResourceGrid& operator=(const NRResourceGrid&) = delete;
    
    void InitializeGrid(int num_rbs, int symbols_per_slot, int num_slots);
    void ClearSlot(int slot);
    void UpdateSlot(int slot, uint32_t vrb_map[MAX_NUM_BEAM_PERIODS][MAX_BWP_SIZE], int vbr_map_ul_size, uint16_t *vrb_map_ul);
    void AllocateSSB(int start_rb, int abs_sym_start);
    void AllocatePDCCH(int ue_id, int slot, int start_rb, int start_sym, int end_sym);
    void AllocatePDSCH(int ue_id, int slot, int start_rb, int end_rb, int start_sym, int end_sym);
    void Update();
    void DrawGrid();
    
    void SetAllocation(int start_rb, int end_rb, 
                       int start_sym, int end_sym, 
                       int user_id, uint32_t color, 
                       std::vector<std::vector<ResourceBlock>>& grid);
    void ClearAllocation(int start_rb, int end_rb, int start_sym, int end_sym, std::vector<std::vector<ResourceBlock>>& grid);
    void ResetAllocations();
    
    float GetUtilization(std::vector<std::vector<ResourceBlock>>& grid) const;
    int GetAllocatedBlocksCount(std::vector<std::vector<ResourceBlock>>& grid) const;
    
    void SetZoom(float zoom);
    float GetZoom() const;
    void ZoomIn();
    void ZoomOut();
    void ResetZoom();
    void SmoothZoom(float zoom_delta, float mouse_rel_view_x, float mouse_rel_view_y);
    
    // Геттеры
    int getNumSubcarriers() const { return num_rbs_; }
    int getNumSymbols() const { return num_symbols_; }
    float getFrequencyBand() const { return frequency_band; }
    ImVec2 getScrollPos() const { return scroll_pos; }

private:
    void DrawZoomControls();
    void DrawLegend();
    void HandleScrollEvents(float grid_width, float grid_height);
    void DrawScrollableGrid();
    void DrawAxisLabels(ImDrawList* draw_list, ImVec2 canvas_pos, 
                        float cell_size, float spacing,
                        float single_grid_height, float grid_gap);
    void DrawOptimizedGrid(ImDrawList* draw_list, ImVec2 canvas_pos, 
                           float cell_size, float spacing,
                           float single_grid_height, float grid_gap);
    void HandleCellHover(ImDrawList* draw_list, ImVec2 rect_min, ImVec2 rect_max, int i, int j, std::vector<std::vector<ResourceBlock>>& grid);
    void DrawStatistics();
    ImU32 GetCellColor(std::vector<std::vector<ResourceBlock>>& grid, int i, int j) const;
    
    float horizontal_scroll_speed = 100.0f;
    float vertical_scroll_speed = 100.0f;
};

#endif // NRRESOURCEGRID_H