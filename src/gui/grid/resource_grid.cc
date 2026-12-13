#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>
#include <vector>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <algorithm>
#include <iostream>
#include <cmath>
#include "resource_grid.h"
#include "nr_grid_types.h"

void NRResourceGrid::InitializeGrid(int num_rbs, int symbols_per_slot, int num_slots, int koffset_ntn_ul, int num_beams, int num_cc) {
    num_rbs_ = num_rbs;
    nof_symbols_per_slot = symbols_per_slot;
    num_slots_per_frame_ = num_slots;
    num_cc_ = (num_cc > 0) ? num_cc : 1;
    /* multi-CC: по умолчанию показываем CC0, иначе аллокации всех несущих
     * накладываются друг на друга и «80 слотов на луч» не видно. */
    cc_filter_ = (num_cc_ > 1) ? 0 : -1;
    beam_filter_ = -1;
    frame_history_.clear();
    prev_frame_history_.clear();
    history_frame_ = -1;
    
    // Лучи видны с самого старта: multi-beam включается по заданному числу лучей
    max_beam_seen_ = num_beams > 1 ? (num_beams - 1) : 0;
    dl_frame_symbols_ = symbols_per_slot * num_slots;
    
    /* UL-вид — всегда один кадр (как DL). Koffset применяется только при
     * отображении: абсолютный UL-индекс смещается на -Koffset и берётся
     * по модулю num_slots_per_frame_ (см. UlDisplaySlot). */
    ul_frame_symbols_ = dl_frame_symbols_;
    
    grid_dl_.resize(num_rbs_, std::vector<ResourceBlock>(dl_frame_symbols_));
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < dl_frame_symbols_; ++j) {
            grid_dl_[i][j] = {i * dl_frame_symbols_ + j, false, -1, -1, 0, 0};
        }
    }
    
    grid_ul_.resize(num_rbs_, std::vector<ResourceBlock>(ul_frame_symbols_));
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < ul_frame_symbols_; ++j) {
            grid_ul_[i][j] = {i * ul_frame_symbols_ + j, false, -1, -1, 0, 0};
        }
    }
    
    is_ntn_mode_ = (koffset_ntn_ul > 0);
    ntn_koffset_ul_slots_ = koffset_ntn_ul;
    ntn_koffset_dl_slots_ = 0;
    ntn_total_ul_slots_ = num_slots_per_frame_;
}

void NRResourceGrid::ConfigureNTN(int koffset_ul_slots, int koffset_dl_slots) {
    (void)koffset_dl_slots;
    is_ntn_mode_ = (koffset_ul_slots > 0);
    ntn_koffset_ul_slots_ = koffset_ul_slots;
    ntn_koffset_dl_slots_ = 0;

    /* UL-вид — всегда один кадр; Koffset только смещает отображаемый слот. */
    const int total_ul_symbols = dl_frame_symbols_;

    auto old_grid_ul = std::move(grid_ul_);
    grid_ul_.resize(num_rbs_, std::vector<ResourceBlock>(total_ul_symbols));

    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < total_ul_symbols; ++j) {
            grid_ul_[i][j] = {i * total_ul_symbols + j, false, -1, 0, 0};
        }
    }

    ul_frame_symbols_ = total_ul_symbols;
    ntn_total_ul_slots_ = num_slots_per_frame_;
    frame_history_.clear();
    prev_frame_history_.clear();
    history_frame_ = -1;
}

void NRResourceGrid::ClearSlot(int frame, int slot, bool is_dl) {
    int symbols_per_slot = nof_symbols_per_slot;
    int start_sym = slot * symbols_per_slot;
    int end_sym = start_sym + symbols_per_slot;

    if (is_dl) {
        int dl_max_symbols = grid_dl_[0].size();
        int dl_end_sym = std::min(end_sym, dl_max_symbols);
        ClearAllocation(frame, 0, num_rbs_, start_sym, dl_end_sym, grid_dl_);
    } else {        
        int ul_max_symbols = grid_ul_[0].size();
        int ul_end_sym = std::min(end_sym, ul_max_symbols);
        ClearAllocation(frame, 0, num_rbs_, start_sym, ul_end_sym, grid_ul_);
    }
}
inline uint32_t get_color(uint32_t base, uint16_t rnti) {
    uint32_t h = (uint32_t)rnti * 137;
    
    uint32_t r = (((base >> 16) & 0xFF) + (h & 0x7F)) % 256;
    uint32_t g = (((base >> 8)  & 0xFF) + ((h >> 4) & 0x7F)) % 256;
    uint32_t b = ((base         & 0xFF) + ((h >> 8) & 0x7F)) % 256;

    switch (rnti % 3) {
        case 1:  return 0xFF000000 | (g << 16) | (b << 8) | r;
        case 2:  return 0xFF000000 | (b << 16) | (r << 8) | g;
        default: return 0xFF000000 | (r << 16) | (g << 8) | b;
    }
}

// Этот updategrid лучший, т.к. вмещает в себя кучу инфы
void NRResourceGrid::UpdateGrid(int frame, int slot, int ul_future_slot, int current_timing_advance, const NRResourceGridData *data) {
    current_frame_num_ = frame;
    current_slot_num_ = slot;
    ntn_current_ta_ = current_timing_advance;
    
    (void)ul_future_slot;
    ClearSlot(frame, slot, 1);

    if (data == NULL) {
        return;
    }

    /* История аллокаций текущего кадра. Нужна, чтобы при смене фильтра
     * CC/Beam мгновенно перерисовать уже принятые слоты (важно, когда
     * симуляция поставлена на паузу и новых UpdateGrid нет).
     * Предыдущий кадр тоже храним: UL планируется на Koffset вперёд, и
     * аллокации для начала текущего 80-слотового вида могли быть выданы
     * в прошлом кадре. */
    if (history_frame_ != frame) {
        prev_frame_history_ = std::move(frame_history_);
        frame_history_.clear();
        history_frame_ = frame;
    }
    for (int i = 0; i < data->allocation_count; ++i)
        frame_history_.push_back(data->allocations[i]);

    for (int i = 0; i < data->allocation_count; ++i)
        ApplyAllocation(&data->allocations[i]);
}

void NRResourceGrid::ApplyAllocation(const NRAllocation *alloc) {
    if (alloc == NULL)
        return;
    const int frame = current_frame_num_;

    uint32_t color = 0;
    uint32_t channel_type = 0;
    switch (alloc->type) {
        case CHANNEL_SSB:
            AllocateSSB(frame, alloc->start_rb,
                        alloc->start_sym + alloc->slot * nof_symbols_per_slot,
                        alloc->beam);
            return;
        case CHANNEL_PDCCH:
            color = get_color(PDCCH_COLOR, alloc->rnti);
            channel_type = NR_GRID_PDCCH_TYPE;
            break;
        case CHANNEL_PDSCH:
            color = get_color(PDSCH_COLOR, alloc->rnti);
            channel_type = NR_GRID_PDSCH_TYPE;
            break;
        case CHANNEL_CSIRS:
            color = CSIRS_COLOR;
            channel_type = NR_GRID_CSIRS_TYPE;
            break;
        case CHANNEL_PRACH:
            color = PRACH_COLOR;
            channel_type = NR_GRID_PRACH_TYPE;
            break;
        case CHANNEL_PUSCH:
            color = get_color(PUSCH_COLOR, alloc->rnti);
            channel_type = NR_GRID_PUSCH_TYPE;
            break;
        case CHANNEL_PUCCH:
            color = get_color(PUCCH_COLOR, alloc->rnti);
            channel_type = NR_GRID_PUCCH_TYPE;
            break;
        case CHANNEL_SRS:
            color = get_color(SRS_COLOR, alloc->rnti);
            channel_type = NR_GRID_SRS_TYPE;
            break;
        default:
            color = 0x7F7F7F;
            channel_type = NR_GRID_UNKNOWN_TYPE;
            break;
    }

    /* end_rb в SetAllocation включающий — сохраняем прежнее поведение. */
    const int rb_start = alloc->start_rb;
    const int rb_end = alloc->start_rb + alloc->num_rb;

    if (alloc->direction) {
        const int sym_start = alloc->slot * nof_symbols_per_slot + alloc->start_sym;
        const int sym_end = sym_start + alloc->num_sym - 1;
        SetAllocation(frame, rb_start, rb_end, sym_start, sym_end, alloc->rnti,
                      color, channel_type, grid_dl_, alloc->beam);
    } else {
        const int ul_slot = UlDisplaySlot(alloc->slot);
        int sym_start = ul_slot * nof_symbols_per_slot + alloc->start_sym;
        int sym_end = sym_start + alloc->num_sym - 1;
        if (sym_start >= ul_frame_symbols_)
            return;
        if (sym_end >= ul_frame_symbols_)
            sym_end = ul_frame_symbols_ - 1;
        SetAllocation(frame, rb_start, rb_end, sym_start, sym_end, alloc->rnti,
                      color, channel_type, grid_ul_, alloc->beam);
    }
}

void NRResourceGrid::ReplayHistory() {
    for (const auto &a : prev_frame_history_)
        ApplyAllocation(&a);
    for (const auto &a : frame_history_)
        ApplyAllocation(&a);
}

int NRResourceGrid::UlDisplaySlot(int abs_slot) const {
    const int slots = (num_slots_per_frame_ > 0) ? num_slots_per_frame_ : 1;
    int s = abs_slot;
    /* UL в vrb_map_UL кольцевой и сдвинут на Koffset: PUSCH планируется
     * на Koffset слотов вперёд. Для отображения одного 80-слотового кадра
     * снимаем этот сдвиг и берём по модулю кадра. */
    if (ntn_koffset_ul_slots_ > 0)
        s -= ntn_koffset_ul_slots_;
    s %= slots;
    if (s < 0)
        s += slots;
    return s;
}

void NRResourceGrid::AllocateSSB(int frame, int start_rb, int abs_sym, int beam) {
    if (start_rb + 20 > num_rbs_) return;

    SetAllocation(frame, start_rb + 5, start_rb + 15, abs_sym, abs_sym, SSB_ID, PSS_COLOR, NR_GRID_PSS_TYPE, grid_dl_, beam);
    SetAllocation(frame, start_rb, start_rb + 20, abs_sym + 1, abs_sym + 1, SSB_ID, PBCH_COLOR, NR_GRID_PBCH_TYPE, grid_dl_, beam);
    SetAllocation(frame, start_rb, start_rb + 3, abs_sym + 2, abs_sym + 2, SSB_ID, PBCH_COLOR, NR_GRID_PBCH_TYPE, grid_dl_, beam);
    SetAllocation(frame, start_rb + 5, start_rb + 15, abs_sym + 2, abs_sym + 2, SSB_ID, SSS_COLOR, NR_GRID_SSS_TYPE, grid_dl_, beam);
    SetAllocation(frame, start_rb + 17, start_rb + 20, abs_sym + 2, abs_sym + 2, SSB_ID, PBCH_COLOR, NR_GRID_PBCH_TYPE, grid_dl_, beam);
    SetAllocation(frame, start_rb, start_rb + 20, abs_sym + 3, abs_sym + 3, SSB_ID, PBCH_COLOR, NR_GRID_PBCH_TYPE, grid_dl_, beam);
}

void NRResourceGrid::Update() {
    if (std::abs(zoom_level - target_zoom_level) > 0.001f) {
        zoom_level = zoom_level + (target_zoom_level - zoom_level) * zoom_smoothing;
    } else {
        zoom_level = target_zoom_level;
    }
}

// Комбо выбора луча (analogue beamforming) для фильтрации отображения сетки
// и комбо выбора несущей (multi-CC: луч i живёт на CC i).
void NRResourceGrid::DrawBeamFilter() {
    if (max_beam_seen_ < 1)
        return; // multi-beam не активен — фильтр не нужен

    char preview[40];
    if (beam_filter_ < 0)
        snprintf(preview, sizeof(preview), "All beams");
    else if (num_cc_ > 1)
        snprintf(preview, sizeof(preview), "Beam %d (CC%d)", beam_filter_,
                 beam_filter_ % num_cc_);
    else
        snprintf(preview, sizeof(preview), "Beam %d", beam_filter_);
    ImGui::Text("Beam:");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(150);
    if (ImGui::BeginCombo("##beam_filter", preview)) {
        if (ImGui::Selectable("All beams", beam_filter_ < 0)) {
            beam_filter_ = -1;
            ResetAllocations();
        }
        for (int b = 0; b <= max_beam_seen_ && b < 4; b++) {
            char label[32];
            if (num_cc_ > 1)
                snprintf(label, sizeof(label), "Beam %d (CC%d)", b, b % num_cc_);
            else
                snprintf(label, sizeof(label), "Beam %d", b);
            if (ImGui::Selectable(label, beam_filter_ == b)) {
                beam_filter_ = b;
                /* В multi-CC луч b живёт на CC b%num_cc — синхронизируем
                 * селектор CC, чтобы не получить пустую сетку. */
                if (num_cc_ > 1)
                    cc_filter_ = b % num_cc_;
                ResetAllocations();
            }
        }
        ImGui::EndCombo();
    }
    if (beam_filter_ >= 0) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.4f, 1.0f), "(filter: beam %d)",
                           beam_filter_);
    }
}

void NRResourceGrid::DrawCCFilter() {
    if (num_cc_ <= 1)
        return; // одна несущая — фильтр не нужен

    char preview[24];
    if (cc_filter_ < 0)
        snprintf(preview, sizeof(preview), "All CC");
    else
        snprintf(preview, sizeof(preview), "CC%d", cc_filter_);
    ImGui::Text("CC:");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(100);
    if (ImGui::BeginCombo("##cc_filter", preview)) {
        if (ImGui::Selectable("All CC", cc_filter_ < 0)) {
            cc_filter_ = -1;
            beam_filter_ = -1;
            ResetAllocations();
        }
        for (int c = 0; c < num_cc_ && c < 8; c++) {
            char label[16];
            snprintf(label, sizeof(label), "CC%d", c);
            if (ImGui::Selectable(label, cc_filter_ == c)) {
                cc_filter_ = c;
                /* Показываем все лучи этой несущей; если лучей на CC несколько,
                 * их можно затем отфильтровать комбо Beam. */
                beam_filter_ = -1;
                ResetAllocations();
            }
        }
        ImGui::EndCombo();
    }
}

void NRResourceGrid::DrawGrid() {
    /* Оффлайн-снимки: стартовый зум сетки из env (как SIM_SHOT_*). */
    static bool grid_env_init = false;
    if (!grid_env_init) {
        grid_env_init = true;
        if (const char *z = getenv("SIM_GRID_ZOOM")) {
            float v = atof(z);
            if (v > 0.0f) {
                zoom_level = target_zoom_level =
                    std::clamp(v, min_zoom, max_zoom);
            }
        }
    }
    NRResourceGrid::Update();
    ImGui::BeginChild("SplitTabContent", ImVec2(0, 0), true);
    
    static float splitter_height = 0.1f;
    float available_height = ImGui::GetContentRegionAvail().y;
    
    ImGui::BeginChild("TopPane", ImVec2(0, available_height * splitter_height), true);
    NRResourceGrid::DrawZoomControls();
    NRResourceGrid::DrawLegend();
    ImGui::SameLine();
    NRResourceGrid::DrawBeamFilter();
    ImGui::SameLine();
    NRResourceGrid::DrawCCFilter();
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
    
    NRResourceGrid::DrawScrollableGrid();
    NRResourceGrid::DrawStatistics();
    ImGui::EndChild();
}

void NRResourceGrid::SetAllocation(int frame, int start_rb, int end_rb, int start_sym, int end_sym, 
                                   int user_id, uint32_t color, uint32_t type,
                                   std::vector<std::vector<ResourceBlock>>& grid,
                                   int beam) {
    /* Фильтры отображения: выбранный луч и/или CC.
     * Для multi-CC каждый луч живёт на своём CC (beam_to_cc = beam % num_cc),
     * поэтому CC восстанавливается из поля beam. При активном фильтре чужие
     * аллокации не рисуются вовсе — клетка остаётся свободной (ClearSlot её
     * уже очистил), а не затирается наложением другого CC. */
    if (beam_filter_ >= 0 && beam != beam_filter_)
        return;
    if (cc_filter_ >= 0) {
        if (beam < 0)
            return;
        const int cc = (num_cc_ > 0) ? (beam % num_cc_) : 0;
        if (cc != cc_filter_)
            return;
    }
    if (beam > max_beam_seen_)
        max_beam_seen_ = beam;  // для списка выбора лучей в UI
    int max_sym = grid[0].size();
    for (int i = start_rb; i <= end_rb && i < num_rbs_; ++i) {
        for (int j = start_sym; j <= end_sym && j < max_sym; ++j) {
            grid[i][j] = {i * max_sym + j, true, frame, user_id, color, type, beam};
        }
    }
}

void NRResourceGrid::ClearAllocation(int frame, int start_rb, int end_rb, int start_sym, int end_sym, 
                                     std::vector<std::vector<ResourceBlock>>& grid) {    
    int max_sym = grid[0].size();
    for (int i = start_rb; i <= end_rb && i < num_rbs_; ++i) {
        for (int j = start_sym; j <= end_sym && j < max_sym; ++j) {
            grid[i][j] = {i * max_sym + j, false, -1, -1, 0, 0};
        }
    }
}

void NRResourceGrid::ResetAllocations() {
    for (int i = 0; i < num_rbs_; ++i) {
        for (int j = 0; j < dl_frame_symbols_; ++j) {
            grid_dl_[i][j].allocated = false;
            grid_dl_[i][j].user_id = -1;
            grid_dl_[i][j].type = 0;
            grid_dl_[i][j].frame = -1;
            grid_dl_[i][j].beam = -1;
        }
        for (int j = 0; j < ul_frame_symbols_; ++j) {
            grid_ul_[i][j].allocated = false;
            grid_ul_[i][j].user_id = -1;
            grid_ul_[i][j].type = 0;
            grid_ul_[i][j].frame = -1;
            grid_ul_[i][j].beam = -1;
        }
    }
    /* Сразу перерисовываем уже принятые слоты текущего кадра под новый
     * фильтр CC/Beam — иначе при паузе сетка остаётся пустой. */
    ReplayHistory();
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

#define COLOR_TO_IMVEC4(color) ImVec4((color & 0xFF) / 255.0f, ((color >> 8) & 0xFF) / 255.0f, ((color >> 16) & 0xFF) / 255.0f, 1.0f)

void NRResourceGrid::DrawLegend() {
    ImGui::Text("Legend:");
    ImGui::SameLine();    
    ImGui::ColorButton("##Free", ImVec4(0.2f, 0.2f, 0.2f, 1.0f));
    ImGui::SameLine(); ImGui::Text("Free");
    ImGui::SameLine();
    
    ImGui::ColorButton("##PSS", COLOR_TO_IMVEC4(PSS_COLOR));
    ImGui::SameLine(); ImGui::Text("PSS");
    ImGui::SameLine();
    
    ImGui::ColorButton("##SSS", COLOR_TO_IMVEC4(SSS_COLOR));
    ImGui::SameLine(); ImGui::Text("SSS");
    ImGui::SameLine();
    
    ImGui::ColorButton("##PBCH", COLOR_TO_IMVEC4(PBCH_COLOR));
    ImGui::SameLine(); ImGui::Text("PBCH");
    ImGui::SameLine();
    
    ImGui::ColorButton("##PDCCH", COLOR_TO_IMVEC4(get_color(PDCCH_COLOR, 0xffff)));
    ImGui::SameLine(); ImGui::Text("PDCCH(SI)");
    ImGui::SameLine();

    ImGui::ColorButton("##PDSCH", COLOR_TO_IMVEC4(get_color(PDSCH_COLOR, 0xffff)));
    ImGui::SameLine(); ImGui::Text("PDSCH(SI)");
    ImGui::SameLine();
        
    ImGui::ColorButton("##PRACH", COLOR_TO_IMVEC4(PRACH_COLOR));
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
    
    {
        float dl_grid_top = 40;
        int dl_start_row = std::max(0, (int)((visible_top - dl_grid_top) / (cell_size + spacing)) - 2);
        int dl_end_row   = std::min(num_rbs_, (int)((visible_bottom - dl_grid_top) / (cell_size + spacing)) + 2);
        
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
    
    {
        float ul_offset = single_grid_height + grid_gap;
        float ul_grid_top = 40 + ul_offset;
        int ul_start_row = std::max(0, (int)((visible_top - ul_grid_top) / (cell_size + spacing)) - 2);
        int ul_end_row   = std::min(num_rbs_, (int)((visible_bottom - ul_grid_top) / (cell_size + spacing)) + 2);
        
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
    
    for (int i = 0; i < num_rbs_; i += 12) {
        ImVec2 text_pos = ImVec2(canvas_pos.x + 5, canvas_pos.y + 40 + i * (cell_size + spacing) + (cell_size / 2 - 7));
        draw_list->AddText(text_pos, IM_COL32(200, 200, 200, 255), std::to_string(i).c_str());
    }
    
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
    
    canvas_pos.y += single_grid_height + grid_gap;
    
    for (int i = 0; i < num_rbs_; i += 12) {
        ImVec2 text_pos = ImVec2(canvas_pos.x + 5, canvas_pos.y + 40 + i * (cell_size + spacing) + (cell_size / 2 - 7));
        draw_list->AddText(text_pos, IM_COL32(200, 200, 200, 255), std::to_string(i).c_str());
    }
    
    for (int j = 0; j < ul_frame_symbols_; j += nof_symbols_per_slot) {
        int slot_number = j / nof_symbols_per_slot;
        ImVec2 slot_text_pos = ImVec2(
            canvas_pos.x + 80 + j * (cell_size + spacing) + (7 * (cell_size + spacing)) - 8,
            canvas_pos.y + 20
        );
        
        if (is_ntn_mode_ && slot_number >= num_slots_per_frame_) {
            draw_list->AddText(slot_text_pos, IM_COL32(255, 200, 100, 255), 
                            std::to_string(slot_number).c_str());
            
            ImVec2 logical_text_pos = ImVec2(
                slot_text_pos.x,
                slot_text_pos.y + 12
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
            if (&grid == &grid_ul_ && is_ntn_mode_ && ntn_koffset_ul_slots_ > 0) {
                ImGui::Text("UL view: one frame, Koffset=%d slots ahead",
                            ntn_koffset_ul_slots_);
            }
            
            if (rb.allocated) {
                const char* type_name = get_rb_type_name(rb.type);
                
                ImGui::TextColored(ImVec4(0, 1, 0, 1), "Status: Allocated");
                ImGui::Text("Type: %s", type_name);
                ImGui::Text("User ID: %d", rb.user_id);
                if (rb.beam >= 0)
                    ImGui::Text("Beam: %d", rb.beam);
            } else {
                ImGui::TextColored(ImVec4(1, 1, 0, 1), "Status: Free");
            }
            ImGui::EndTooltip();
        }
    }
}

void NRResourceGrid::DrawStatistics() {
    ImGui::Separator();
    
    int total_blocks_dl = num_rbs_ * dl_frame_symbols_;
    int allocated_dl = GetAllocatedBlocksCount(grid_dl_);
    float utilization_dl = total_blocks_dl > 0 ? 100.0f * allocated_dl / total_blocks_dl : 0.0f;
    
    int total_blocks_ul = num_rbs_ * ul_frame_symbols_;
    int allocated_ul = GetAllocatedBlocksCount(grid_ul_);
    float utilization_ul = total_blocks_ul > 0 ? 100.0f * allocated_ul / total_blocks_ul : 0.0f;
    
    ImGui::TextColored(ImVec4(0.4f, 0.6f, 1.0f, 1.0f), "Downlink (DL):");
    ImGui::SameLine();
    ImGui::Text("%d/%d (%.1f%%)", allocated_dl, total_blocks_dl, utilization_dl);
    
    ImGui::ProgressBar(utilization_dl / 100.0f, ImVec2(-1, 0));
    
    ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.4f, 1.0f), "Uplink (UL):");
    ImGui::SameLine();
    ImGui::Text("%d/%d (%.1f%%)", allocated_ul, total_blocks_ul, utilization_ul);
    ImGui::ProgressBar(utilization_ul / 100.0f, ImVec2(-1, 0));
    if (is_ntn_mode_ && ntn_koffset_ul_slots_ > 0) {
        ImGui::TextColored(ImVec4(0.8f, 0.8f, 1.0f, 1.0f),
                           "UL view: %d slots (one frame), Koffset=%d slots ahead",
                           ul_frame_symbols_ / nof_symbols_per_slot,
                           ntn_koffset_ul_slots_);
    }

    // Утилизация выбранного луча
    if (beam_filter_ >= 0) {
        int beam_dl = 0, beam_ul = 0;
        for (const auto& row : grid_dl_)
            for (const auto& rb : row)
                if (rb.allocated && rb.beam == beam_filter_) beam_dl++;
        for (const auto& row : grid_ul_)
            for (const auto& rb : row)
                if (rb.allocated && rb.beam == beam_filter_) beam_ul++;
        float beam_dl_pct = total_blocks_dl > 0 ? 100.f * beam_dl / total_blocks_dl : 0.f;
        float beam_ul_pct = total_blocks_ul > 0 ? 100.f * beam_ul / total_blocks_ul : 0.f;
        ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.4f, 1.0f), "Beam %d:", beam_filter_);
        ImGui::SameLine();
        ImGui::Text("DL %d/%d (%.1f%%) | UL %d/%d (%.1f%%)",
                    beam_dl, total_blocks_dl, beam_dl_pct,
                    beam_ul, total_blocks_ul, beam_ul_pct);
    }
    if (num_cc_ > 1) {
        if (cc_filter_ < 0)
            ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f),
                               "View: all CC (overlay)");
        else
            ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f),
                               "View: CC%d", cc_filter_);
    }

    // Многолучевая ёмкость: каждый луч имеет свою ресурсную сетку,
    // суммарно планировщик может выделить num_beams * сетку за кадр.
    if (max_beam_seen_ > 0) {
        const int nb = (max_beam_seen_ + 1 <= 8) ? (max_beam_seen_ + 1) : 8;
        int beam_dl_cnt[8] = {0};
        int beam_ul_cnt[8] = {0};
        for (const auto& row : grid_dl_)
            for (const auto& rb : row)
                if (rb.allocated && rb.beam >= 0 && rb.beam < nb) beam_dl_cnt[rb.beam]++;
        for (const auto& row : grid_ul_)
            for (const auto& rb : row)
                if (rb.allocated && rb.beam >= 0 && rb.beam < nb) beam_ul_cnt[rb.beam]++;

        char buf[192];
        int off = 0;
        int sum_dl = 0;
        for (int b = 0; b < nb; ++b) {
            sum_dl += beam_dl_cnt[b];
            off += snprintf(buf + off, sizeof(buf) - off, "%sB%d %.1f%%", b ? " | " : "", b,
                            total_blocks_dl > 0 ? 100.f * beam_dl_cnt[b] / total_blocks_dl : 0.f);
            if (off >= (int)sizeof(buf) - 1) break;
        }
        int total_agg = total_blocks_dl * nb;
        float agg_pct = total_agg > 0 ? 100.f * sum_dl / total_agg : 0.f;
        ImGui::TextColored(ImVec4(0.5f, 1.0f, 0.5f, 1.0f), "Beams DL (%d):", nb);
        ImGui::SameLine();
        ImGui::Text("%s", buf);
        ImGui::Text("Aggregate DL (%d beams):", nb);
        ImGui::SameLine();
        ImGui::Text("%d/%d (%.1f%%)", sum_dl, total_agg, agg_pct);
    }

    ImGui::Separator();
    
    if (is_ntn_mode_) {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "NTN Metrics:");
        ImGui::Text("  koffset_UL: %d slots (%d symbols)", ntn_koffset_ul_slots_, ntn_koffset_ul_slots_ * nof_symbols_per_slot);
        ImGui::Text("  Current TA: %d symbols", ntn_current_ta_);
        ImGui::Text("  DL Frame Size: %d symbols (1 frame)", dl_frame_symbols_);
        ImGui::Text("  UL view: %d symbols (%d slots), Koffset=%d slots ahead",
                    ul_frame_symbols_, ul_frame_symbols_ / nof_symbols_per_slot,
                    ntn_koffset_ul_slots_);
        
        int ta_overhead_symbols = std::abs(ntn_current_ta_);
        int ta_overhead_blocks = num_rbs_ * ta_overhead_symbols;
        float effective_utilization_ul = 100.0f * std::max(0, allocated_ul - ta_overhead_blocks) / total_blocks_ul;
        ImGui::Text("  Effective UL Utilization (w/ TA): %.1f %%", effective_utilization_ul);
        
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
    // Фильтр по лучу: аллокации других лучей показываем затемнёнными
    if (beam_filter_ >= 0 && rb.beam >= 0 && rb.beam != beam_filter_)
        return IM_COL32(60, 60, 70, 255);
    return rb.color;
}