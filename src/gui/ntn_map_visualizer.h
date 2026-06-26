#pragma once

#include <vector>
#include <string>
#include <mutex>
#include <chrono>
#include <cmath>
#include <algorithm>

#ifdef __APPLE__
    #include <OpenGL/gl.h>
#else
    #include <GL/gl.h>
#endif

#include <imgui.h>
#include <imgui_internal.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEG2RAD(x) ((x) * M_PI / 180.0)
#define RAD2DEG(x) ((x) * 180.0 / M_PI)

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

struct Cell {
    int id;
    double center_lat, center_lon, radius_km;
    int satellite_id;
    std::vector<int> ue_list;
    double load;
    float pulse_phase;
    
    Cell() : id(0), center_lat(0), center_lon(0), radius_km(150),
             satellite_id(-1), load(0.0), pulse_phase(0) {}
};

struct Satellite_gNB {
    int id;
    double latitude, longitude, altitude_km;
    double inclination, mean_motion, raan;
    double mean_anomaly_0, arg_periapsis;
    std::vector<Cell> cells;
    int total_ue_count;
    float glow_phase;
    
    Satellite_gNB() : id(0), latitude(0), longitude(0), altitude_km(600),
                      inclination(0), mean_motion(0.001), raan(0),
                      mean_anomaly_0(0), arg_periapsis(0), total_ue_count(0),
                      glow_phase(0) {}
};

class NTN_MapVisualizer {
public:
    static NTN_MapVisualizer& getInstance();
    
    void initialize();
    void render();
    void updateSimulation(double delta_time);
    
    void setPaused(bool paused) { is_paused_ = paused; }
    void setSpeed(double speed) { sim_speed_ = std::max(0.1, std::min(10.0, speed)); }
    
private:
    NTN_MapVisualizer() = default;
    ~NTN_MapVisualizer();
    NTN_MapVisualizer(const NTN_MapVisualizer&) = delete;
    NTN_MapVisualizer& operator=(const NTN_MapVisualizer&) = delete;
    
    void drawSpaceBackground();
    void drawEarthWithAtmosphere();
    void drawGridLines();
    void drawSatellites();
    void drawCells();
    void drawUEs();
    void drawHUD();
    void drawStatusBar();
    void drawMiniMap();
    void drawParticles();
    
    ImVec2 geoToScreen(double lat, double lon) const;
    void handleScrollZoom();
    
    void updateSatellitePosition(Satellite_gNB& sat, double delta_time);
    void updateHandovers();
    
    bool loadEarthTexture(const std::string& path);
    void createProceduralTexture();
    unsigned int createGlowTexture();
    unsigned int createParticleTexture();
    
    std::vector<Satellite_gNB> satellites_;
    std::vector<UserEquipment> ues_;
    
    double sim_time_ = 0.0;
    double sim_speed_ = 1.0;
    bool is_paused_ = false;
    
    double zoom_level_ = 1.0;
    ImVec2 pan_offset_ = ImVec2(0, 0);
    double target_zoom_ = 1.0;
    ImVec2 target_pan_ = ImVec2(0, 0);
    
    unsigned int earth_texture_id_ = 0;
    unsigned int glow_texture_id_ = 0;
    unsigned int  = 0;
    int texture_width_ = 0;
    int texture_height_ = 0;
    bool texture_loaded_ = false;
    
    float time_of_day_ = 0.5f;  // 0-1 для эффекта день/ночь
    
    mutable std::mutex data_mutex_;
    
    static constexpr double EARTH_RADIUS_KM = 6371.0;
    static constexpr double LEO_ALTITUDE_KM = 600.0;
    static constexpr double GRAVITATIONAL_CONSTANT = 398600.4418;
};

// Премиум цветовая схема
namespace Colors {
    // Фон
    constexpr ImU32 SpaceDark    = IM_COL32(5, 8, 20, 255);
    constexpr ImU32 SpaceGradient = IM_COL32(12, 20, 45, 255);
    
    // Атмосфера Земли
    constexpr ImU32 AtmoOuter    = IM_COL32(60, 140, 255, 15);
    constexpr ImU32 AtmoInner    = IM_COL32(80, 160, 255, 8);
    constexpr ImU32 AtmoGlow     = IM_COL32(100, 180, 255, 30);
    
    // Спутники
    constexpr ImU32 SatCore      = IM_COL32(255, 220, 60, 255);
    constexpr ImU32 SatGlow1     = IM_COL32(255, 180, 30, 60);
    constexpr ImU32 SatGlow2     = IM_COL32(255, 150, 20, 30);
    constexpr ImU32 SatTrail     = IM_COL32(255, 200, 50, 40);
    
    // Соты
    constexpr ImU32 CellFill     = IM_COL32(60, 140, 255, 18);
    constexpr ImU32 CellBorder   = IM_COL32(80, 170, 255, 100);
    constexpr ImU32 CellPulse    = IM_COL32(100, 200, 255, 40);
    
    // UE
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
    
    // Сетка
    constexpr ImU32 GridMajor   = IM_COL32(60, 80, 120, 50);
    constexpr ImU32 GridMinor   = IM_COL32(40, 55, 85, 30);
    
    // HUD
    constexpr ImU32 HUDBg       = IM_COL32(12, 16, 28, 230);
    constexpr ImU32 HUDBorder   = IM_COL32(40, 55, 85, 150);
    constexpr ImU32 HUDTitle    = IM_COL32(120, 200, 255, 255);
    constexpr ImU32 HUDText     = IM_COL32(200, 210, 230, 255);
    constexpr ImU32 HUDDim      = IM_COL32(130, 145, 170, 255);
    constexpr ImU32 HUDAccent   = IM_COL32(255, 200, 60, 255);
    
    // Статус бар
    constexpr ImU32 StatusBg    = IM_COL32(10, 14, 24, 240);
    constexpr ImU32 StatusLine  = IM_COL32(50, 70, 100, 100);
    
    // Частицы
    constexpr ImU32 StarBright  = IM_COL32(200, 220, 255, 200);
    constexpr ImU32 StarDim     = IM_COL32(150, 170, 210, 100);
}
void show_map_window();