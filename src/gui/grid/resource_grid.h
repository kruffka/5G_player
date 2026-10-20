#ifndef NRRESOURCEGRID_H
#define NRRESOURCEGRID_H

#include <vector>
#include <cmath>
#include <algorithm>
#include "imgui.h"
#include "nr_common.h"
#include "nr_grid_types.h"

#define SI_RNTI_ID (0xffff)
#define SSB_ID (0x10000)

#define SIGNAL_TYPES_LIST \
    X(NR_GRID_UNKNOWN_TYPE,   -1, "Unknown") \
    X(NR_GRID_PSS_TYPE,   0, "PSS (Primary Sync)") \
    X(NR_GRID_SSS_TYPE,   1, "SSS (Secondary Sync)") \
    X(NR_GRID_PBCH_TYPE,  2, "PBCH") \
    X(NR_GRID_PDCCH_TYPE, 3, "PDCCH") \
    X(NR_GRID_PDSCH_TYPE, 4, "PDSCH") \
    X(NR_GRID_CSIRS_TYPE, 5, "CSIRS") \
    X(NR_GRID_PUSCH_TYPE, 6, "PUSCH") \
    X(NR_GRID_PUCCH_TYPE, 7, "PUCCH") \
    X(NR_GRID_PRACH_TYPE, 8, "PRACH") \
    X(NR_GRID_SRS_TYPE, 9, "SRS")

enum SignalColors {
#define X(name, value, text) name = value,
    SIGNAL_TYPES_LIST
#undef X
};

static inline const char* get_rb_type_name(int type) {
    switch (type) {
#define X(name, value, text) case name: return text;
        SIGNAL_TYPES_LIST
#undef X
        default: return "Unknown";
    }
}

#define PSS_COLOR (0xffc24100)
#define SSS_COLOR (0xff69ba2a)
#define PBCH_COLOR (0xff21deff)
#define PDCCH_COLOR (0xff71f210)
#define PDSCH_COLOR (0xffed9564)
#define CSIRS_COLOR (0xff00d7ff) // Насыщенный золотой (Gold)

#define PRACH_COLOR (0xff3232ed)  // Красный
#define PUCCH_COLOR (0xff21deff)
#define PUSCH_COLOR (0xffed9532)  // Синий
#define SRS_COLOR (0xff00d7ff)  // Синий

struct ResourceBlock {
    int id;
    bool allocated;
    int frame;
    int user_id;
    uint32_t color;
    uint32_t type;
    int beam;

    ResourceBlock() : id(0), allocated(false), frame(-1), user_id(-1), color(0), type(0), beam(-1) {}
    ResourceBlock(int _id, bool _allocated, int _frame, int _user_id, uint32_t _color = 0, uint32_t _type = 0, int _beam = -1)
        : id(_id), allocated(_allocated), frame(_frame), user_id(_user_id), color(_color), type(_type), beam(_beam) {}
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
    float zoom_level = 0.1f;
    float target_zoom_level = 0.1f; // Для плавного перехода
    ImVec2 scroll_pos = ImVec2(0.0f, 0.0f);
    float min_zoom = 0.1f;
    float max_zoom = 5.0f;
    float zoom_smoothing = 0.3f; // Коэффициент сглаживания (0-1)
    
    // NTN параметры
    bool is_ntn_mode_ = false;
    int ntn_koffset_ul_slots_ = 0;     // UL timing offset в слотах (3GPP TS 38.213)
    int ntn_koffset_dl_slots_ = 0;     // DL timing offset (обычно 0)
    int ntn_current_ta_ = 0;           // Текущий timing advance в символах
    int num_slots_per_frame_ = 0;
    int dl_frame_symbols_ = 280;       // DL всегда 1 кадр (14*20 по умолчанию)
    /// UL-вид тоже 1 кадр (80 слотов). Реальные UL-аллокации в vrb_map_UL
    /// кольцевые (Koffset + feedback), поэтому при отрисовке они смещаются
    /// на -ntn_koffset_ul_slots_ и берутся по модулю num_slots_per_frame_.
    int ul_frame_symbols_ = 280;
    int current_frame_num_ = 0;
    int current_slot_num_ = 0;
    int ntn_total_ul_slots_ = 0;
    // Фильтр отображения по лучу: -1 = все лучи, 0..3 = конкретный beam
    int beam_filter_ = -1;
    // Фильтр отображения по несущей: -1 = все CC, 0..num_cc_-1 = конкретный CC.
    // Для multi-CC "луч i живёт на CC i" (beam_to_cc = beam % num_cc), поэтому
    // CC можно отфильтровать по полю beam: cc = beam % num_cc_.
    int cc_filter_ = -1;
    int num_cc_ = 1;
    int max_beam_seen_ = 0;   // максимальный индекс луча, встреченный в аллокациях
    bool update_enabled_ = false; // см. setUpdateEnabled()
    // Аллокации текущего кадра для мгновенной перерисовки при смене фильтра
    // (важно, когда симуляция на паузе и нового UpdateGrid нет).
    std::vector<NRAllocation> frame_history_;
    std::vector<NRAllocation> prev_frame_history_;
    int history_frame_ = -1;

    NRResourceGrid() = default;
    ~NRResourceGrid() = default;
    
    // Приватные методы
    void DrawZoomControls();
    void DrawBeamFilter();
    void DrawCCFilter();
    void ApplyAllocation(const NRAllocation *alloc);
    void ReplayHistory();
    /// Абсолютный UL-индекс (ul_buffer_index 0..vrb_map_UL_size-1) -> слот
    /// отображаемого 80-слотового UL-кадра с учётом NTN Koffset.
    int UlDisplaySlot(int abs_slot) const;
    void DrawLegend();
    void HandleScrollEvents(float grid_width, float grid_height);
    void DrawScrollableGrid();
    void DrawAxisLabels(ImDrawList* draw_list, ImVec2 canvas_pos, 
                        float cell_size, float spacing,
                        float single_grid_height, float grid_gap);
    void DrawOptimizedGrid(ImDrawList* draw_list, ImVec2 canvas_pos, 
                           float cell_size, float spacing,
                           float single_grid_height, float grid_gap);
    void HandleCellHover(ImDrawList* draw_list, ImVec2 rect_min, ImVec2 rect_max, 
                        int i, int j, std::vector<std::vector<ResourceBlock>>& grid);
    void DrawStatistics();
    ImU32 GetCellColor(std::vector<std::vector<ResourceBlock>>& grid, int i, int j) const;
    void ApplyNTNTimingOffset(uint16_t *vrb_map, int num_rbs, int slot, int koffset_slots, 
                              std::vector<std::vector<ResourceBlock>>& grid, bool is_uplink);

public:
    static NRResourceGrid& getInstance() {
        static NRResourceGrid instance;
        return instance;
    }
    // Удаляем копирование и присваивание
    NRResourceGrid(const NRResourceGrid&) = delete;
    NRResourceGrid& operator=(const NRResourceGrid&) = delete;

    // Обновление сетки (ClearSlot/UpdateGrid на каждый слот) нужно только
    // тогда, когда GUI реально её рисует. Headless-раннер (run_sim) флаг не
    // включает — это убирает ~10 % времени тика.
    void setUpdateEnabled(bool enabled) { update_enabled_ = enabled; }
    bool updateEnabled() const { return update_enabled_; }
    
    // Основные методы
    void InitializeGrid(int num_rbs, int symbols_per_slot, int num_slots, int koffset_ntn_ul = 0, int num_beams = 1, int num_cc = 1);
    void setNumCCs(int n) { num_cc_ = (n > 0) ? n : 1; }
    int getNumCCs() const { return num_cc_; }
    int getCCFilter() const { return cc_filter_; }
    void setCCFilter(int cc) { cc_filter_ = cc; }
    void ClearSlot(int frame, int dl_slot, bool is_dl);
    void UpdateSlot(int slot, uint16_t *vrb_map_dl, uint16_t *vrb_map_ul);
    void UpdateGrid(int frame, int slot, int ul_future_slot, uint16_t *vrb_map_dl, uint16_t *vrb_map_ul, int current_timing_advance);
    void UpdateGrid(int frame, int slot, int ul_future_slot, int current_timing_advance, const NRResourceGridData *data);
    void AllocateSSB(int frame, int start_rb, int abs_sym_start, int beam = -1);
    void Update();
    void DrawGrid();
    void ConfigureNTN(int koffset_ul_slots, int koffset_dl_slots = 0);

    // Управление аллокациями
    void SetAllocation(int frame, int start_rb, int end_rb, 
                       int start_sym, int end_sym, 
                       int user_id, uint32_t color, uint32_t type,
                       std::vector<std::vector<ResourceBlock>>& grid,
                       int beam = -1);
    void ClearAllocation(int frame, int start_rb, int end_rb, int start_sym, int end_sym, 
                        std::vector<std::vector<ResourceBlock>>& grid);
    void ResetAllocations();
    
    // Статистика
    float GetUtilization(std::vector<std::vector<ResourceBlock>>& grid) const;
    int GetAllocatedBlocksCount(std::vector<std::vector<ResourceBlock>>& grid) const;
    
    // Управление зумом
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
    
    // NTN геттеры
    bool isNTNMode() const { return is_ntn_mode_; }
    int getNTNKoffsetUL() const { return ntn_koffset_ul_slots_; }
    int getNTNKoffsetDL() const { return ntn_koffset_dl_slots_; }
    int getNTNCurrentTA() const { return ntn_current_ta_; }
    int getDLFrameSymbols() const { return dl_frame_symbols_; }
    int getULFrameSymbols() const { return ul_frame_symbols_; }
    
private:
    float horizontal_scroll_speed = 100.0f;
    float vertical_scroll_speed = 100.0f;
};

#endif // NRRESOURCEGRID_H