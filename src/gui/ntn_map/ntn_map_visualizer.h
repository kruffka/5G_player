#pragma once

#include <vector>
#include <string>
#include <mutex>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <unordered_map>

#include <iomanip>
#include <sstream>
#include <fstream>
#include <cstdlib>
#include <cstdio>
#include <random>

#ifdef __APPLE__
    #include <OpenGL/gl.h>
#else
    #include <GL/gl.h>
#endif

#include <imgui.h>
#include <imgui_internal.h>

#include "sim/orbital_math.h"
#include <h3api.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


enum class MapMode {
    FLAT_2D = 0,
    GLOBE_3D = 1
};
struct UserEquipment {
    int id;
    double latitude, longitude;
    int serving_cell_id;
    bool is_connected;
    double rsrp, rsrq, sinr;
    float animation_phase;
    
    UserEquipment() : id(0), latitude(0), longitude(0),
                      serving_cell_id(-1), is_connected(false),
                      rsrp(-140), rsrq(-20), sinr(-10), animation_phase(0) {}
};

struct Satellite_gNB {
    int id;
    double latitude, longitude, altitude_km;
    double inclination, mean_motion, raan;
    double mean_anomaly_0, arg_periapsis;
    int total_ue_count;
    float glow_phase;
    
    // Полные орбитальные элементы (та же модель, что в симуляции)
    orbital_elements_t orbit;
    
    // H3 ячейки для этого спутника
    std::vector<H3Index> h3_cells;           // Все ячейки в зоне покрытия
    std::vector<H3Index> served_h3_cells;    // Только обслуживаемые ячейки
    std::vector<double> h3_loads;            // Нагрузка на каждую ячейку
    std::vector<int> h3_beam_indices;        // Для каждой ячейки h3_cells - какой луч (0..num_beams-1) её обслуживает, -1 если не обслуживается
    std::vector<double> h3_service_times;    // Для каждой ячейки — время обслуживания (сек), -1 если всегда
    std::vector<uint8_t> h3_lit;             // 1 = соту ПРЯМО СЕЙЧАС освещает DL-луч (иначе 0)
    std::vector<uint8_t> h3_lit_ul;          // 1 = соту ПРЯМО СЕЙЧАС освещает UL-луч (FDD, отдельный таймлайн)

    // Обслуживаемые соты из конфига: {lat, lon, beam, time_s}
    struct BeamCellCfg { double lat; double lon; int beam; double time_s; };
    std::vector<BeamCellCfg> beam_cells;

    // FDD: раздельные расписания обхода DL и UL (из cell_schedule_file / _ul).
    // Фаза p длится slots[p] слотов, луч b обслуживает beam_cells[cells[p][b]]
    // (индекс соты в beam_cells, -1 = никого). Период = сумма slots.
    struct BeamPhase { int slots = 0; int cells[8] = {-1,-1,-1,-1,-1,-1,-1,-1}; };
    std::vector<BeamPhase> dl_schedule;      // DL (SSB + данные)
    std::vector<BeamPhase> ul_schedule;      // UL (PRACH + данные)
    int dl_period_slots = 0;                 // период DL-расписания, слотов
    int ul_period_slots = 0;                 // период UL-расписания, слотов

    // Тайминги вращения лучей (из MAC-конфига)
    int beam_duration_slots = 0;             // длительность луча в слотах (0 = не задано)
    double slot_duration_s = 0.0;            // длительность слота, сек

    // Живая DL RB utilization по лучам (обновляется симуляцией каждый тик)
    float beam_loads[4] = {0.f, 0.f, 0.f, 0.f};

    // Параметры покрытия
    double coverage_radius_deg = 40.0;        // Радиус покрытия в градусах
    double beam_width_deg = 10.0;             // Ширина луча в градусах
    int max_served_cells = 7;                 // Максимум обслуживаемых ячеек
    int num_beams = 1;                        // Количество активных лучей (0/1 = выключено, 2..4 = multi-beam)

    Satellite_gNB() : id(0), latitude(0), longitude(0), altitude_km(600),
                      inclination(0), mean_motion(0.001), raan(0),
                      mean_anomaly_0(0), arg_periapsis(0), total_ue_count(0),
                      glow_phase(0) {}
};

struct H3CellInfo {
    H3Index index;
    double center_lat;
    double center_lon;
    std::vector<std::pair<double, double>> vertices;
    int resolution;
    bool is_active;                     // освещена DL-лучом прямо сейчас
    bool is_active_ul;                  // освещена UL-лучом прямо сейчас (FDD)
    bool is_served;                     // входит в расписание обслуживания (пул сот)
    float load;
    int satellite_id;
    int beam_idx;                        // Статическое закрепление соты за лучом (-1 = нет)
    int dl_beam_idx;                     // Луч, реально освещающий соту в DL сейчас
    int ul_beam_idx;                     // Луч, реально освещающий соту в UL сейчас (FDD)
    double service_time_s;               // Время обслуживания соты (сек), -1 = всегда
    std::vector<int> ue_ids;
    CellBoundary boundary;
    
    H3CellInfo() : index(0), center_lat(0), center_lon(0), resolution(4),
                   is_active(false), is_active_ul(false), is_served(false), load(0.0f),
                   satellite_id(-1), beam_idx(-1), dl_beam_idx(-1), ul_beam_idx(-1),
                   service_time_s(-1.0) {}
};

class NTN_MapVisualizer {
public:
    static NTN_MapVisualizer& getInstance();
    
    void initialize(const std::vector<Satellite_gNB>& gnbs, const std::vector<UserEquipment>& ues);
    void DrawNTNMap();
    void render();
    void updateSatellites(const std::vector<Satellite_gNB>& gnbs);
    // Живая DL RB utilization по лучам (вызывается из симуляции каждый тик)
    void updateBeamLoads(int sat_id, const float* loads, int num_beams);
    void updateUEs(const std::vector<UserEquipment>& ues);    
    void updateSatellitePosition(int sat_id, double lat, double lon, double alt);
    void updateUEPosition(int ue_id, double lat, double lon);
    void updateUEConnection(int ue_id, bool connected);
    void updateCellLoad(int sat_id, int cell_id, double load);
    void tick(double delta_time);
    void setPaused(bool paused) { is_paused_ = paused; }
    void setSpeed(double speed) { sim_speed_ = std::max(0.1, std::min(10.0, speed)); }
    void setH3GridEnabled(bool enabled) { show_h3_grid_ = enabled; }
    void setGroundTrackEnabled(bool enabled) { show_ground_track_ = enabled; }
    void setH3Resolution(int resolution) { 
        h3_resolution_ = std::max(0, std::min(15, resolution));
        need_h3_update_ = true;
    }
    
    bool isH3GridEnabled() const { return show_h3_grid_; }
    bool isGroundTrackEnabled() const { return show_ground_track_; }
    int getH3Resolution() const { return h3_resolution_; }
    void setSimulationTime(double time) { sim_time_ = time; }
    
private:
    NTN_MapVisualizer() = default;
    ~NTN_MapVisualizer();
    NTN_MapVisualizer(const NTN_MapVisualizer&) = delete;
    NTN_MapVisualizer& operator=(const NTN_MapVisualizer&) = delete;
    
    void drawFlatMap();
    ImVec2 geoToScreen2D(double lat, double lon) const;
    
    void drawGlobe();
    ImVec2 geoToScreen3D(double lat, double lon) const;
    bool isOnVisibleSide(double lat, double lon) const;
    
    void drawGroundTrack(const Satellite_gNB& sat);
    void drawH3Grid();
    // Анимация луча: пульсирующая подсветка H3-соты текущего активного луча
    void DrawBeamAnimation();
    void drawH3Cell(const H3CellInfo& cell, bool is_served);
    void drawH3CellOnGlobe(const H3CellInfo& cell, bool is_served);
    void setServedCells(int sat_id, const std::vector<H3Index>& cells);
    void drawH3CellOnMap(const H3CellInfo& cell, bool is_served);
    void updateH3Grid();
    void generateH3CellsForSatellite(Satellite_gNB& sat);
    ImU32 getH3CellColor(float load) const;
    void getH3CellVertices(H3Index index, std::vector<std::pair<double, double>>& vertices);
    
    void drawSpaceBackground();
    void drawSatellites();
    void drawSatelliteOnGlobe(const Satellite_gNB& sat);
    void drawSatelliteOnMap(const Satellite_gNB& sat);
    void drawUEs();
    void drawUEOnMap(const UserEquipment& ue);
    void drawUEOnGlobe(const UserEquipment& ue);
    void drawUEConnection(const UserEquipment& ue, const ImVec2& pos, ImDrawList* dl);
    void drawHUD();
    void drawStatusBar();
    void drawModeSwitch();
    void drawControls();
    
    void handleScrollZoom();
    void handleGlobeRotation();
    
    void updateSatellitePosition(Satellite_gNB& sat, double delta_time);
    void updateHandovers();
    
    bool loadEarthTexture(const std::string& path);
    void createProceduralTexture();
    unsigned int createGlowTexture();
    void drawCoordinateGrid();
    void drawTropicLines();
    void drawGridLabels();

    void drawSatelliteBody(const ImVec2& center, float size, int alpha = 255);
    void drawSolarPanels(const ImVec2& center, float angle, float size, int alpha = 255);
    void drawAntenna(const ImVec2& center, float angle, float size);

    static constexpr double NOVOSIBIRSK_LAT = 55.0;
    static constexpr double NOVOSIBIRSK_LON = 82.9;
    std::vector<Satellite_gNB> satellites_;
    std::vector<UserEquipment> ues_;
    std::vector<H3CellInfo> h3_cells_;
    double sim_time_ = 0.0;
    double sim_speed_ = 1.0;
    bool is_paused_ = false;
    
    MapMode map_mode_ = MapMode::GLOBE_3D;
    // Чистая карта для слайдов/гифки: без панелей, HUD, легенды и кнопок
    // (SIM_HIDE_UI=1).
    bool hide_ui_ = false;
    
    double zoom_level_ = 1.0;
    ImVec2 pan_offset_ = ImVec2(0, 0);
    double target_zoom_ = 1.0;
    ImVec2 target_pan_ = ImVec2(0, 0);

    // Оффлайн-снимки (GIF/отчёт): стартовый центр плоской карты из
    // SIM_MAP_CENTER="lat,lon"; применяется в render(), когда окно уже живо.
    double map_center_lat_ = 0.0;
    double map_center_lon_ = 0.0;
    bool map_center_pending_ = false;
    
    double globe_rotation_x_ = NOVOSIBIRSK_LON;
    double globe_rotation_y_ = NOVOSIBIRSK_LAT;
    double globe_zoom_ = 1.0;
    double target_globe_rot_x_ = globe_rotation_x_;
    double target_globe_rot_y_ = globe_rotation_y_;
    double globe_spin_deg_s_ = 0.0;   /* авто-вращение глобуса, deg/s (SIM_GLOBE_SPIN) */
    double target_globe_zoom_ = 1.0;
    double target_max_zoom_ = 1000.0;
    
    float max_satellite_zoom_3d_ = 25.0f;   // Максимальный зум для отображения 3D спутников
    float fade_zoom_start_ = 1.2f;         // Начало исчезновения
    float min_satellite_size_ = 2.0f;      // Минимальный размер для отображения

    bool is_grid_enabled_ = true;
    bool is_tropics_enabled_ = true;
    bool is_labels_enabled_ = true;
    bool show_h3_grid_ = true;
    bool show_ground_track_ = true;
    int h3_resolution_ = 4;
    double h3_update_timer_ = 0.0;
    const double H3_UPDATE_INTERVAL = 0.5;
    bool need_h3_update_ = true;
    
    std::unordered_map<int, std::vector<ImVec2>> track_cache_2d_;
    std::unordered_map<int, std::vector<ImVec2>> track_cache_3d_;
    double last_cache_update_ = -1.0;
    // Параметры вида, при которых построен кэш трека
    double track_cache_zoom_ = -1.0;
    double track_cache_globe_zoom_ = -1.0;
    double track_cache_rot_x_ = 0.0;
    double track_cache_rot_y_ = 0.0;
    ImVec2 track_cache_pan_ = ImVec2(0, 0);
    mutable std::mutex cache_mutex_;
    
    unsigned int earth_texture_id_ = 0;
    unsigned int glow_texture_id_ = 0;
    int texture_width_ = 0;
    int texture_height_ = 0;
    bool texture_loaded_ = false;
    
    float mode_transition_ = 0.0f;
    
    mutable std::mutex data_mutex_;

    struct H3TooltipInfo {
        bool is_hovered = false;
        H3Index index = 0;
        double center_lat = 0;
        double center_lon = 0;
        float load = 0.0f;
        int satellite_id = -1;
        int beam_idx = -1;
        double service_time_s = -1.0;
        bool is_served = false;
        int resolution = 4;
        std::vector<std::pair<double, double>> vertices;
        ImVec2 screen_pos = ImVec2(0, 0);
    };
    private:
        H3TooltipInfo hovered_h3_cell_;
        double hover_check_timer_ = 0.0;

    bool isPointInH3Cell(const ImVec2& point, const H3CellInfo& cell);
    void drawH3CellHighlighted(const H3CellInfo& cell, bool is_served);
    void drawH3Tooltip();
    std::string formatH3Index(H3Index index);
};

namespace Colors {
    constexpr ImU32 SpaceDark     = IM_COL32(5, 8, 20, 255);
    constexpr ImU32 SpaceGradient = IM_COL32(12, 20, 45, 255);
    constexpr ImU32 SatCore       = IM_COL32(255, 220, 60, 255);
    constexpr ImU32 SatGlow       = IM_COL32(255, 180, 30, 60);
    constexpr ImU32 SatTrail      = IM_COL32(255, 200, 50, 40);
    constexpr ImU32 CellFill      = IM_COL32(60, 140, 255, 20);
    constexpr ImU32 CellBorder    = IM_COL32(80, 170, 255, 100);
    constexpr ImU32 GridLine      = IM_COL32(50, 70, 100, 50);
    constexpr ImU32 HUDText       = IM_COL32(200, 210, 230, 255);
    constexpr ImU32 HUDDim        = IM_COL32(130, 145, 170, 255);
    constexpr ImU32 HUDAccent     = IM_COL32(255, 200, 60, 255);
    constexpr ImU32 HUDTitle      = IM_COL32(120, 200, 255, 255);
    constexpr ImU32 HUDBg         = IM_COL32(12, 16, 28, 230);
    constexpr ImU32 HUDBorder     = IM_COL32(40, 55, 85, 150);
    constexpr ImU32 TrackColor    = IM_COL32(0, 150, 255, 180);
    constexpr ImU32 TrackGlow     = IM_COL32(0, 100, 200, 60);
    constexpr ImU32 H3Fill        = IM_COL32(100, 80, 40, 180);
    constexpr ImU32 H3Border      = IM_COL32(200, 160, 80, 200);
    
    inline ImU32 UEColor(int id) {
        constexpr ImU32 cols[] = {
            IM_COL32(255, 120, 150, 255),
            IM_COL32(120, 255, 160, 255),
            IM_COL32(100, 180, 255, 255),
            IM_COL32(255, 220, 100, 255),
            IM_COL32(220, 150, 255, 255),
        };
        return cols[id % 5];
    }
    
    inline ImU32 H3LoadColor(float load) {
        int r = (int)(100 + 155 * load);
        int g = (int)(200 - 150 * load);
        int b = (int)(100 - 80 * load);
        return IM_COL32(r, g, b, 200);
    }
}

/* Цвет луча по индексу (0..N-1); -1 — тусклый (не обслуживается). */
inline ImU32 beamColor(int beam) {
    static const ImU32 cols[] = {
        IM_COL32(255,  90,  90, 190),  /* 0 — красный   */
        IM_COL32( 90, 210, 120, 190),  /* 1 — зелёный   */
        IM_COL32( 90, 150, 255, 190),  /* 2 — синий     */
        IM_COL32(255, 205,  70, 190),  /* 3 — жёлтый    */
        IM_COL32(200, 110, 255, 190),  /* 4 — фиолет.   */
        IM_COL32( 70, 220, 220, 190),  /* 5 — циан      */
        IM_COL32(255, 150,  70, 190),  /* 6 — оранжевый */
        IM_COL32(190, 190, 190, 190),  /* 7 — серый     */
    };
    if (beam < 0) return IM_COL32(40, 40, 60, 60);
    return cols[beam % 8];
}