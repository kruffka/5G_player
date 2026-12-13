#include "ntn_map_visualizer.h"
#include "stb_image.h"

#include <iomanip>
#include <sstream>
#include <fstream>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <random>
#include <chrono>

NTN_MapVisualizer& NTN_MapVisualizer::getInstance() {
    static NTN_MapVisualizer instance;
    return instance;
}

NTN_MapVisualizer::~NTN_MapVisualizer() {
    if (earth_texture_id_) glDeleteTextures(1, &earth_texture_id_);
    if (glow_texture_id_) glDeleteTextures(1, &glow_texture_id_);
}

void NTN_MapVisualizer::initialize(const std::vector<Satellite_gNB>& gnbs, const std::vector<UserEquipment>& ues) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    const char* paths[] = {"../assets/earth_day.jpg", "../assets/earth_night.jpg", "../assets/earth.jpg",
                           "assets/earth_day.jpg", "assets/earth_night.jpg", "assets/earth.jpg"};
    if (const char *env_tex = getenv("SIM_EARTH_TEX")) {
        if (loadEarthTexture(env_tex)) printf("[NTN] Map: %s (env)\n", env_tex);
    }
    for (const char* p : paths) {
        if (texture_loaded_) break;
        if (loadEarthTexture(p)) { printf("[NTN] Map: %s\n", p); break; }
    }
    if (!texture_loaded_) createProceduralTexture();
    
    glow_texture_id_ = createGlowTexture();
    
    satellites_ = gnbs;
    ues_ = ues;
     
    for (auto& s : satellites_) {
        s.total_ue_count = 0;
    }
    
    /* Снимки для отчётов: стартовый зум планеты и режим карты из env. */
    if (const char *z = getenv("SIM_GLOBE_ZOOM")) {
        double v = atof(z);
        if (v > 0.0) globe_zoom_ = v;
    }
    if (getenv("SIM_HIDE_UI")) hide_ui_ = true;

    /* Снимки для отчётов: режим карты, стартовый зум и центр плоской карты. */
    if (const char *m = getenv("SIM_MAP_MODE")) {
        if (strcmp(m, "flat") == 0 || strcmp(m, "flat2d") == 0)
            map_mode_ = MapMode::FLAT_2D;
        else if (strcmp(m, "globe") == 0 || strcmp(m, "globe3d") == 0)
            map_mode_ = MapMode::GLOBE_3D;
    }
    if (const char *spin = getenv("SIM_GLOBE_SPIN")) {
        globe_spin_deg_s_ = atof(spin);
    }
    if (const char *z = getenv("SIM_MAP_ZOOM")) {
        double v = atof(z);
        if (v > 0.0) zoom_level_ = v;
    }
    if (const char *c = getenv("SIM_MAP_CENTER")) {
        double lat = 0.0, lon = 0.0;
        if (sscanf(c, "%lf,%lf", &lat, &lon) == 2) {
            map_center_lat_ = lat;
            map_center_lon_ = lon;
            map_center_pending_ = true;
        }
    }
    target_zoom_ = zoom_level_;
    target_pan_ = pan_offset_;
    target_globe_zoom_ = globe_zoom_;
    target_globe_rot_x_ = globe_rotation_x_;
    target_globe_rot_y_ = globe_rotation_y_;
    
    need_h3_update_ = true;
    
    printf("[NTN] Init: %zu sats, %zu UEs\n", satellites_.size(), ues_.size());
}

void NTN_MapVisualizer::updateSatellites(const std::vector<Satellite_gNB>& gnbs) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    satellites_ = gnbs;
    need_h3_update_ = true;
}

void NTN_MapVisualizer::updateUEs(const std::vector<UserEquipment>& ues) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    ues_ = ues;
}

void NTN_MapVisualizer::updateSatellitePosition(int sat_id, double lat, double lon, double alt) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    for (auto& sat : satellites_) {
        if (sat.id == sat_id) {
            sat.latitude = lat;
            sat.longitude = lon;
            sat.altitude_km = alt;
            need_h3_update_ = true;
            break;
        }
    }
}

void NTN_MapVisualizer::updateUEPosition(int ue_id, double lat, double lon) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    for (auto& ue : ues_) {
        if (ue.id == ue_id) {
            ue.latitude = lat;
            ue.longitude = lon;
            break;
        }
    }
}

void NTN_MapVisualizer::updateUEConnection(int ue_id, bool connected) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    for (auto& ue : ues_) {
        if (ue.id == ue_id) {
            ue.is_connected = connected;
            break;
        }
    }
}

// void NTN_MapVisualizer::tick(double dleta_time) {
//     std::lock_guard<std::mutex> lock(data_mutex_);
//     if (is_paused_) return;
//     sim_time_ += delta_time * sim_speed_;
    
//     for (auto& sat : satellites_) {
//         double ma = sat.mean_anomaly_0 + sat.mean_motion * sim_time_;
//         double lat = std::asin(std::sin(sat.inclination) * std::sin(ma));
//         double lon = sat.raan + std::atan2(std::cos(sat.inclination) * std::sin(ma), std::cos(ma));
//         sat.latitude = RAD2DEG(lat);
//         sat.longitude = RAD2DEG(lon);
//         while (sat.longitude > 180) sat.longitude -= 360;
//         while (sat.longitude < -180) sat.longitude += 360;
//     }

//     if (need_h3_update_) {
//         updateH3Grid();
//         need_h3_update_ = false;
//     }
// }

void NTN_MapVisualizer::DrawNTNMap() {
    render();
}