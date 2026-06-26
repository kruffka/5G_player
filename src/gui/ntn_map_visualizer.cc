#include "ntn_map_visualizer.h"

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

#include <iomanip>
#include <sstream>
#include <fstream>
#include <cstdlib>
#include <cstdio>
#include <random>

// ============================================================
// Синглтон
// ============================================================
NTN_MapVisualizer& NTN_MapVisualizer::getInstance() {
    static NTN_MapVisualizer instance;
    return instance;
}

NTN_MapVisualizer::~NTN_MapVisualizer() {
    if (earth_texture_id_) glDeleteTextures(1, &earth_texture_id_);
    if (glow_texture_id_) glDeleteTextures(1, &glow_texture_id_);
    if () glDeleteTextures(1, &);
}

// ============================================================
// Инициализация
// ============================================================
void NTN_MapVisualizer::initialize() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Текстура Земли
    const char* paths[] = {
        "assets/earth_texture.jpg",
        "assets/earth.jpg",
        "earth_texture.jpg",
        "../assets/earth_texture.jpg"
    };
    
    for (const char* p : paths) {
        if (loadEarthTexture(p)) {
            printf("[NTN] Map loaded: %s\n", p);
            break;
        }
    }
    
    if (!texture_loaded_) {
        printf("[NTN] Creating procedural map\n");
        createProceduralTexture();
    }
    
    // Текстура свечения
    glow_texture_id_ = createGlowTexture();
     = createParticleTexture();
    
    // Спутники
    Satellite_gNB sat1;
    sat1.id = 1;
    sat1.altitude_km = LEO_ALTITUDE_KM;
    sat1.inclination = DEG2RAD(53.0);
    sat1.raan = DEG2RAD(45.0);
    double sma = EARTH_RADIUS_KM + sat1.altitude_km;
    sat1.mean_motion = std::sqrt(GRAVITATIONAL_CONSTANT / (sma * sma * sma));
    sat1.glow_phase = 0;
    
    Cell c1; c1.id = 1; c1.center_lat = 0; c1.center_lon = 0; c1.satellite_id = 1; c1.load = 0.3; c1.pulse_phase = 0;
    Cell c2; c2.id = 2; c2.center_lat = 1.5; c2.center_lon = 1; c2.satellite_id = 1; c2.load = 0.5; c2.pulse_phase = 1.5f;
    Cell c3; c3.id = 3; c3.center_lat = -1; c3.center_lon = -0.5; c3.satellite_id = 1; c3.load = 0.2; c3.pulse_phase = 3.0f;
    sat1.cells = {c1, c2, c3};
    
    Satellite_gNB sat2;
    sat2.id = 2;
    sat2.altitude_km = LEO_ALTITUDE_KM;
    sat2.inclination = DEG2RAD(97.4);
    sat2.raan = DEG2RAD(120.0);
    sat2.mean_anomaly_0 = DEG2RAD(180.0);
    sat2.mean_motion = sat1.mean_motion;
    sat2.latitude = 2;
    sat2.longitude = 8;
    sat2.glow_phase = 3.14f;
    
    Cell c4; c4.id = 4; c4.center_lat = 2; c4.center_lon = 8; c4.satellite_id = 2; c4.load = 0.4; c4.pulse_phase = 2.0f;
    Cell c5; c5.id = 5; c5.center_lat = 0.5; c5.center_lon = 7; c5.satellite_id = 2; c5.load = 0.6; c5.pulse_phase = 4.0f;
    sat2.cells = {c4, c5};
    
    satellites_ = {sat1, sat2};
    
    // Абоненты
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> lat_dist(-4.0, 4.0);
    std::uniform_real_distribution<double> lon_dist(-3.0, 9.0);
    
    for (int i = 0; i < 15; ++i) {
        UserEquipment ue;
        ue.id = i + 1;
        ue.latitude = lat_dist(rng);
        ue.longitude = lon_dist(rng);
        ue.is_connected = true;
        ue.rsrp = -85.0 + (rand() % 15);
        ue.rsrq = -10.0 + (rand() % 5);
        ue.sinr = 8.0 + (rand() % 12);
        ue.animation_phase = (float)(rand() % 100) / 100.0f * 6.28f;
        
        double min_d = 1e9;
        for (auto& sat : satellites_)
            for (auto& cell : sat.cells) {
                double d = std::hypot(ue.latitude - cell.center_lat, ue.longitude - cell.center_lon);
                if (d < min_d) { min_d = d; ue.serving_cell_id = cell.id; }
            }
        ues_.push_back(ue);
        
        for (auto& sat : satellites_)
            for (auto& cell : sat.cells)
                if (cell.id == ue.serving_cell_id)
                    cell.ue_list.push_back(ue.id);
    }
    
    for (auto& sat : satellites_) {
        sat.total_ue_count = 0;
        for (auto& c : sat.cells) sat.total_ue_count += c.ue_list.size();
    }
    
    target_zoom_ = zoom_level_;
    target_pan_ = pan_offset_;
    
    printf("[NTN] Initialized: %zu sats, %zu UEs\n", satellites_.size(), ues_.size());
}

// ============================================================
// Текстуры
// ============================================================
bool NTN_MapVisualizer::loadEarthTexture(const std::string& path) {
    int w, h, ch;
    unsigned char* data = stbi_load(path.c_str(), &w, &h, &ch, 4);
    
    if (!data) {
        printf("[NTN] Failed: %s\n", stbi_failure_reason());
        return false;
    }
    
    if (w > 8192 || h > 8192) {
        printf("[NTN] Too large (%dx%d)\n", w, h);
        stbi_image_free(data);
        return false;
    }
    
    if (earth_texture_id_) glDeleteTextures(1, &earth_texture_id_);
    glGenTextures(1, &earth_texture_id_);
    glBindTexture(GL_TEXTURE_2D, earth_texture_id_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
    
    stbi_image_free(data);
    texture_width_ = w;
    texture_height_ = h;
    texture_loaded_ = true;
    return true;
}

void NTN_MapVisualizer::createProceduralTexture() {
    const int W = 2048, H = 1024;
    std::vector<unsigned char> px(W * H * 4);
    
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            int i = (y * W + x) * 4;
            double lon = (double)x / W * 360.0 - 180.0;
            double lat = 90.0 - (double)y / H * 180.0;
            
            bool land = false;
            if (lon > -170 && lon < -50 && lat > 15 && lat < 75) land = true;
            if (lon > -80 && lon < -35 && lat > -55 && lat < 10) land = true;
            if (lon > -10 && lon < 40 && lat > 35 && lat < 70) land = true;
            if (lon > -20 && lon < 50 && lat > -35 && lat < 35) land = true;
            if (lon > 40 && lon < 180 && lat > 5 && lat < 75) land = true;
            if (lon > 110 && lon < 155 && lat > -40 && lat < -10) land = true;
            if (lat < -65) land = true;
            
            // Градиент для красоты
            double shore = 0;
            if (!land) {
                shore = (lat > -60 && lat < 70) ? 0.1 : 0;
            }
            
            px[i]   = land ? 45 + shore*30 : 15 + shore*20;
            px[i+1] = land ? 110 + shore*20 : 25 + shore*15;
            px[i+2] = land ? 45 + shore*10 : 55 + shore*20;
            px[i+3] = 255;
        }
    }
    
    if (earth_texture_id_) glDeleteTextures(1, &earth_texture_id_);
    glGenTextures(1, &earth_texture_id_);
    glBindTexture(GL_TEXTURE_2D, earth_texture_id_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    
    texture_width_ = W;
    texture_height_ = H;
    texture_loaded_ = true;
}

unsigned int NTN_MapVisualizer::createGlowTexture() {
    const int S = 64;
    unsigned char data[S][S][4];
    
    for (int y = 0; y < S; y++) {
        for (int x = 0; x < S; x++) {
            float dx = (x - S/2) / (S/2.0f);
            float dy = (y - S/2) / (S/2.0f);
            float d = std::sqrt(dx*dx + dy*dy);
            float alpha = std::max(0.0f, 1.0f - d);
            alpha = alpha * alpha;
            
            data[y][x][0] = 255;
            data[y][x][1] = 200;
            data[y][x][2] = 100;
            data[y][x][3] = (unsigned char)(alpha * 255);
        }
    }
    
    unsigned int tex;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, S, S, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
    return tex;
}

unsigned int NTN_MapVisualizer::createParticleTexture() {
    const int S = 16;
    unsigned char data[S][S][4];
    
    for (int y = 0; y < S; y++) {
        for (int x = 0; x < S; x++) {
            float dx = (x - S/2) / (S/2.0f);
            float dy = (y - S/2) / (S/2.0f);
            float d = std::sqrt(dx*dx + dy*dy);
            float alpha = std::max(0.0f, (1.0f - d) * 1.5f);
            alpha = std::min(1.0f, alpha * alpha * alpha);
            
            data[y][x][0] = 255;
            data[y][x][1] = 255;
            data[y][x][2] = 255;
            data[y][x][3] = (unsigned char)(alpha * 200);
        }
    }
    
    unsigned int tex;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, S, S, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
    return tex;
}

// ============================================================
// Координаты
// ============================================================
ImVec2 NTN_MapVisualizer::geoToScreen(double lat, double lon) const {
    ImVec2 ws = ImGui::GetWindowSize();
    ImVec2 wp = ImGui::GetWindowPos();
    
    double cx = wp.x + ws.x * 0.5 + pan_offset_.x;
    double cy = wp.y + ws.y * 0.5 + pan_offset_.y;
    
    double x = cx + lon * zoom_level_ * 3.0;
    
    double clamp_lat = std::max(-85.0, std::min(85.0, lat));
    double merc = std::log(std::tan(M_PI / 4.0 + DEG2RAD(clamp_lat) / 2.0));
    double y = cy - merc * zoom_level_ * 50.0;
    
    return ImVec2((float)x, (float)y);
}

// ============================================================
// Рендеринг
// ============================================================
void NTN_MapVisualizer::render() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Плавная камера
    zoom_level_ += (target_zoom_ - zoom_level_) * 0.15f;
    pan_offset_.x += (target_pan_.x - pan_offset_.x) * 0.15f;
    pan_offset_.y += (target_pan_.y - pan_offset_.y) * 0.15f;
    
    drawSpaceBackground();
    drawEarthWithAtmosphere();
    drawGridLines();
    drawCells();
    drawSatellites();
    drawUEs();
    drawHUD();
    drawStatusBar();
    drawMiniMap();
    handleScrollZoom();
}

void NTN_MapVisualizer::drawSpaceBackground() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 wp = ImGui::GetWindowPos();
    ImVec2 ws = ImGui::GetWindowSize();
    
    // Градиент космоса
    dl->AddRectFilledMultiColor(
        wp, ImVec2(wp.x + ws.x, wp.y + ws.y),
        Colors::SpaceDark, Colors::SpaceGradient,
        Colors::SpaceGradient, Colors::SpaceDark
    );
    
    // Звёзды
    static std::vector<ImVec2> stars;
    static float star_brightness[200];
    static bool stars_init = false;
    
    if (!stars_init) {
        stars.resize(200);
        std::mt19937 rng(12345);
        std::uniform_real_distribution<float> dist(0, 1);
        for (int i = 0; i < 200; i++) {
            stars[i] = ImVec2(dist(rng), dist(rng));
            star_brightness[i] = dist(rng);
        }
        stars_init = true;
    }
    
    for (int i = 0; i < 200; i++) {
        float sx = wp.x + stars[i].x * ws.x;
        float sy = wp.y + stars[i].y * ws.y;
        float twinkle = 0.5f + 0.5f * std::sin(sim_time_ * 2.0f + i * 1.7f);
        float alpha = star_brightness[i] * twinkle;
        ImU32 color = ImGui::ColorConvertFloat4ToU32(
            ImVec4(0.8f, 0.85f, 1.0f, alpha * 0.8f)
        );
        dl->AddCircleFilled(ImVec2(sx, sy), 1.0f + alpha * 1.5f, color);
    }
}

void NTN_MapVisualizer::drawEarthWithAtmosphere() {
    if (!texture_loaded_) return;
    
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 wp = ImGui::GetWindowPos();
    ImVec2 ws = ImGui::GetWindowSize();
    
    float scale = (float)zoom_level_;
    float tw = ws.x * scale;
    float th = tw * (float)texture_height_ / texture_width_;
    
    float tx = wp.x + (ws.x - tw) * 0.5f + pan_offset_.x;
    float ty = wp.y + (ws.y - th) * 0.5f + pan_offset_.y;
    
    // Атмосфера (внешнее свечение)
    float atmo_size = 8.0f;
    dl->AddImage((ImTextureID)(intptr_t)glow_texture_id_,
                 ImVec2(tx - atmo_size, ty - atmo_size),
                 ImVec2(tx + tw + atmo_size, ty + th + atmo_size),
                 ImVec2(0, 0), ImVec2(1, 1),
                 IM_COL32(80, 160, 255, 20));
    
    // Тень Земли (ночная сторона)
    dl->AddImage((ImTextureID)(intptr_t)earth_texture_id_,
                 ImVec2(tx, ty), ImVec2(tx + tw, ty + th));
    
    // Затемнение краёв (виньетка)
    ImVec2 center(tx + tw/2, ty + th/2);
    float radius = std::max(tw, th) * 0.7f;
    dl->AddCircleFilled(center, radius, IM_COL32(0, 0, 0, 30), 0);
    
    // Блик на атмосфере
    float pulse = 0.5f + 0.5f * std::sin(sim_time_ * 0.5f);
    dl->AddImage((ImTextureID)(intptr_t)glow_texture_id_,
                 ImVec2(tx - atmo_size*2, ty - atmo_size*2),
                 ImVec2(tx + tw + atmo_size*2, ty + atmo_size*2),
                 ImVec2(0, 0), ImVec2(1, 1),
                 IM_COL32(100, 200, 255, (int)(10 + pulse * 10)));
}

void NTN_MapVisualizer::drawGridLines() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    // Основные линии
    for (int lat = -80; lat <= 80; lat += 20) {
        ImVec2 a = geoToScreen(lat, -180);
        ImVec2 b = geoToScreen(lat, 180);
        float alpha = (lat == 0) ? 1.0f : 0.5f;
        ImU32 color = ImGui::ColorConvertFloat4ToU32(ImVec4(0.25f, 0.35f, 0.55f, alpha * 0.4f));
        dl->AddLine(a, b, color, (lat == 0) ? 1.5f : 0.5f);
    }
    
    for (int lon = -180; lon <= 180; lon += 30) {
        ImVec2 a = geoToScreen(-80, lon);
        ImVec2 b = geoToScreen(80, lon);
        dl->AddLine(a, b, Colors::GridMinor, 0.5f);
    }
    
    // Экватор ярче
    ImVec2 eq_a = geoToScreen(0, -180);
    ImVec2 eq_b = geoToScreen(0, 180);
    dl->AddLine(eq_a, eq_b, IM_COL32(100, 150, 200, 80), 2.0f);
}

void NTN_MapVisualizer::drawSatellites() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    for (auto& sat : satellites_) {
        ImVec2 pos = geoToScreen(sat.latitude, sat.longitude);
        
        // Орбитальный след
        ImVec2 prev;
        bool first = true;
        for (double t = -150; t <= 150; t += 15) {
            double ma = sat.mean_anomaly_0 + sat.mean_motion * (sim_time_ + t);
            double lat = std::asin(std::sin(sat.inclination) * std::sin(ma));
            double lon = sat.raan + std::atan2(std::cos(sat.inclination) * std::sin(ma), std::cos(ma));
            ImVec2 p = geoToScreen(RAD2DEG(lat), RAD2DEG(lon));
            if (!first) {
                float alpha = 1.0f - std::abs(t) / 200.0f;
                ImU32 col = ImGui::ColorConvertFloat4ToU32(ImVec4(1.0f, 0.78f, 0.2f, alpha * 0.3f));
                dl->AddLine(prev, p, col, 1.5f);
            }
            prev = p; first = false;
        }
        
        // Свечение
        sat.glow_phase += 0.03f;
        float pulse = 0.7f + 0.3f * std::sin(sat.glow_phase);
        
        dl->AddImage((ImTextureID)(intptr_t)glow_texture_id_,
                     ImVec2(pos.x - 25*pulse, pos.y - 25*pulse),
                     ImVec2(pos.x + 25*pulse, pos.y + 25*pulse),
                     ImVec2(0,0), ImVec2(1,1),
                     IM_COL32(255, 180, 30, (int)(80*pulse)));
        
        dl->AddImage((ImTextureID)(intptr_t)glow_texture_id_,
                     ImVec2(pos.x - 15, pos.y - 15),
                     ImVec2(pos.x + 15, pos.y + 15),
                     ImVec2(0,0), ImVec2(1,1),
                     IM_COL32(255, 200, 50, 150));
        
        // Ядро спутника
        dl->AddCircleFilled(pos, 5.0f, Colors::SatCore);
        dl->AddCircle(pos, 5.0f, IM_COL32(255, 240, 150, 200), 0, 1.5f);
        
        // Подпись с тенью
        char label[32];
        snprintf(label, sizeof(label), "gNB-%d", sat.id);
        dl->AddText(ImVec2(pos.x - 14, pos.y - 22), IM_COL32(0, 0, 0, 150), label);
        dl->AddText(ImVec2(pos.x - 15, pos.y - 23), Colors::HUDTitle, label);
        
        // Высота орбиты
        if (zoom_level_ > 0.7f) {
            char alt[16];
            snprintf(alt, sizeof(alt), "%.0f km", sat.altitude_km);
            dl->AddText(ImVec2(pos.x - 12, pos.y + 8), Colors::HUDDim, alt);
        }
        
        // Tooltip
        if (ImGui::IsMouseHoveringRect(ImVec2(pos.x-20, pos.y-20), ImVec2(pos.x+20, pos.y+20))) {
            ImGui::BeginTooltip();
            ImGui::TextColored(ImVec4(1, 0.8f, 0.2f, 1), "Satellite gNB-%d", sat.id);
            ImGui::Separator();
            ImGui::Text("Altitude: %.0f km", sat.altitude_km);
            ImGui::Text("Speed: %.2f km/s", sat.mean_motion * (EARTH_RADIUS_KM + sat.altitude_km));
            ImGui::Text("Inclination: %.1f°", RAD2DEG(sat.inclination));
            ImGui::Text("Position: %.3f°, %.3f°", sat.latitude, sat.longitude);
            ImGui::Text("Connected UEs: %d", sat.total_ue_count);
            ImGui::EndTooltip();
        }
    }
}

void NTN_MapVisualizer::drawCells() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    for (auto& sat : satellites_) {
        for (auto& cell : sat.cells) {
            ImVec2 center = geoToScreen(cell.center_lat, cell.center_lon);
            float radius = cell.radius_km * zoom_level_ * 0.12f;
            
            cell.pulse_phase += 0.02f;
            float pulse = 0.9f + 0.1f * std::sin(cell.pulse_phase);
            
            // Пульсирующая заливка
            dl->AddCircleFilled(center, radius * pulse, Colors::CellFill);
            
            // Граница
            dl->AddCircle(center, radius, Colors::CellBorder, 0, 1.5f);
            
            // Внутренний пунктир
            dl->AddCircle(center, radius * 0.7f, IM_COL32(80, 170, 255, 40), 0, 1.0f);
            
            // Подпись при достаточном зуме
            if (zoom_level_ > 0.6f) {
                char buf[16];
                snprintf(buf, sizeof(buf), "Beam %d", cell.id);
                dl->AddText(ImVec2(center.x - 18, center.y - radius - 15), Colors::HUDDim, buf);
            }
            
            // Нагрузка
            if (zoom_level_ > 1.0f) {
                char load[16];
                snprintf(load, sizeof(load), "%.0f%%", cell.load * 100);
                dl->AddText(ImVec2(center.x - 12, center.y + radius + 5), Colors::HUDDim, load);
            }
            
            // Tooltip
            if (ImGui::IsMouseHoveringRect(
                    ImVec2(center.x - radius, center.y - radius),
                    ImVec2(center.x + radius, center.y + radius))) {
                ImGui::BeginTooltip();
                ImGui::TextColored(ImVec4(0.4f, 0.7f, 1.0f, 1), "Cell %d", cell.id);
                ImGui::Separator();
                ImGui::Text("Satellite: gNB-%d", cell.satellite_id);
                ImGui::Text("UEs connected: %zu", cell.ue_list.size());
                ImGui::Text("Load: %.0f%%", cell.load * 100);
                ImGui::Text("Radius: %.0f km", cell.radius_km);
                ImGui::EndTooltip();
            }
        }
    }
}

void NTN_MapVisualizer::drawUEs() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    for (auto& ue : ues_) {
        if (!ue.is_connected) continue;
        
        ImVec2 pos = geoToScreen(ue.latitude, ue.longitude);
        ue.animation_phase += 0.05f;
        
        ImU32 color = Colors::UEColor(ue.id);
        
        // Свечение
        float glow = 0.6f + 0.4f * std::sin(ue.animation_phase);
        dl->AddImage((ImTextureID)(intptr_t)glow_texture_id_,
                     ImVec2(pos.x - 6*glow, pos.y - 6*glow),
                     ImVec2(pos.x + 6*glow, pos.y + 6*glow),
                     ImVec2(0,0), ImVec2(1,1),
                     IM_COL32(255, 255, 255, (int)(40*glow)));
        
        // Точка
        dl->AddCircleFilled(pos, 3.0f, color);
        dl->AddCircle(pos, 3.0f, IM_COL32(255, 255, 255, 150), 0, 1.0f);
        
        // Подпись при зуме
        if (zoom_level_ > 1.0f) {
            char buf[8];
            snprintf(buf, sizeof(buf), "%d", ue.id);
            dl->AddText(ImVec2(pos.x + 5, pos.y - 8), IM_COL32(0, 0, 0, 150), buf);
            dl->AddText(ImVec2(pos.x + 4, pos.y - 9), Colors::HUDText, buf);
        }
        
        // Качество сигнала (цветная дуга)
        if (zoom_level_ > 1.5f) {
            float signal_quality = (ue.sinr + 10) / 30.0f;
            signal_quality = std::max(0.0f, std::min(1.0f, signal_quality));
            
            ImU32 sig_color;
            if (signal_quality > 0.7f) sig_color = IM_COL32(100, 255, 120, 200);
            else if (signal_quality > 0.4f) sig_color = IM_COL32(255, 220, 80, 200);
            else sig_color = IM_COL32(255, 120, 100, 200);
            
            dl->PathArcTo(pos, 8.0f, -1.57f, -1.57f + signal_quality * 6.28f, 8);
            dl->PathStroke(sig_color, false, 1.5f);
        }
        
        // Tooltip
        if (ImGui::IsMouseHoveringRect(ImVec2(pos.x-8, pos.y-8), ImVec2(pos.x+8, pos.y+8))) {
            ImGui::BeginTooltip();
            ImGui::TextColored(ImVec4(0.6f, 1.0f, 0.6f, 1), "UE-%d", ue.id);
            ImGui::Separator();
            ImGui::Text("Position: %.4f°, %.4f°", ue.latitude, ue.longitude);
            ImGui::Text("Cell: %d", ue.serving_cell_id);
            ImGui::Text("RSRP: %.1f dBm", ue.rsrp);
            ImGui::Text("RSRQ: %.1f dB", ue.rsrq);
            ImGui::Text("SINR: %.1f dB", ue.sinr);
            ImGui::EndTooltip();
        }
    }
}

void NTN_MapVisualizer::drawHUD() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 wp = ImGui::GetWindowPos();
    ImVec2 ws = ImGui::GetWindowSize();
    
    float pw = 300, ph = 110;
    float px = wp.x + 15, py = wp.y + 15;
    
    // Фон с закруглениями
    dl->AddRectFilled(ImVec2(px, py), ImVec2(px + pw, py + ph), Colors::HUDBg, 10.0f);
    dl->AddRect(ImVec2(px, py), ImVec2(px + pw, py + ph), Colors::HUDBorder, 10.0f, 0, 1.5f);
    
    // Акцентная линия сверху
    dl->AddLine(ImVec2(px + 10, py + 2), ImVec2(px + pw - 10, py + 2), 
                IM_COL32(100, 180, 255, 100), 2.0f);
    
    // Заголовок
    dl->AddText(ImVec2(px + 15, py + 12), Colors::HUDTitle, "5G NTN Simulator");
    
    // Разделитель
    dl->AddLine(ImVec2(px + 15, py + 35), ImVec2(px + pw - 15, py + 35), 
                IM_COL32(40, 60, 90, 80), 1.0f);
    
    // Информация в две колонки
    char buf[128];
    snprintf(buf, sizeof(buf), "Time: %.1fs", sim_time_);
    dl->AddText(ImVec2(px + 15, py + 42), Colors::HUDText, buf);
    
    snprintf(buf, sizeof(buf), "Speed: %.1fx", sim_speed_);
    dl->AddText(ImVec2(px + 15, py + 60), Colors::HUDDim, buf);
    
    snprintf(buf, sizeof(buf), "Zoom: %.2fx", zoom_level_);
    dl->AddText(ImVec2(px + 15, py + 78), Colors::HUDDim, buf);
    
    snprintf(buf, sizeof(buf), "Sats: %zu", satellites_.size());
    dl->AddText(ImVec2(px + 160, py + 42), Colors::HUDAccent, buf);
    
    snprintf(buf, sizeof(buf), "UEs: %zu", ues_.size());
    dl->AddText(ImVec2(px + 160, py + 60), Colors::HUDAccent, buf);
    
    size_t cells = 0;
    for (auto& s : satellites_) cells += s.cells.size();
    snprintf(buf, sizeof(buf), "Cells: %zu", cells);
    dl->AddText(ImVec2(px + 160, py + 78), Colors::HUDAccent, buf);
    
    // Подсказка управления
    ImVec2 hint_pos(px + 15, wp.y + ws.y - 35);
    dl->AddText(hint_pos, IM_COL32(70, 85, 110, 180), "Scroll to zoom  |  Drag to pan");
}

void NTN_MapVisualizer::drawStatusBar() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 wp = ImGui::GetWindowPos();
    ImVec2 ws = ImGui::GetWindowSize();
    
    float bh = 28;
    float by = wp.y + ws.y - bh;
    
    dl->AddRectFilled(ImVec2(wp.x, by), ImVec2(wp.x + ws.x, by + bh), Colors::StatusBg);
    dl->AddLine(ImVec2(wp.x, by), ImVec2(wp.x + ws.x, by), Colors::StatusLine, 1.5f);
    
    char status[256];
    snprintf(status, sizeof(status), "  %s  |  Sats: %zu  |  UEs: %zu  |  Time: %.0fs",
             is_paused_ ? "⏸ PAUSED" : "▶ RUNNING",
             satellites_.size(), ues_.size(), sim_time_);
    
    dl->AddText(ImVec2(wp.x + 10, by + 6), Colors::HUDDim, status);
}

void NTN_MapVisualizer::drawMiniMap() {
    if (zoom_level_ > 3.0f) return;  // Скрываем при большом зуме
    
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 wp = ImGui::GetWindowPos();
    ImVec2 ws = ImGui::GetWindowSize();
    
    float ms = 150;
    float mx = wp.x + ws.x - ms - 20;
    float my = wp.y + ws.y - ms - 40;
    
    // Фон
    dl->AddRectFilled(ImVec2(mx - 5, my - 5), ImVec2(mx + ms + 5, my + ms + 5), 
                      Colors::HUDBg, 8.0f);
    dl->AddRect(ImVec2(mx - 5, my - 5), ImVec2(mx + ms + 5, my + ms + 5), 
                Colors::HUDBorder, 8.0f);
    
    // Упрощённая карта
    dl->AddImage((ImTextureID)(intptr_t)earth_texture_id_,
                 ImVec2(mx, my), ImVec2(mx + ms, my + ms));
    
    // Область видимости
    float view_x = mx + ms * 0.5f;
    float view_y = my + ms * 0.5f;
    float view_w = ms / zoom_level_ * 0.3f;
    float view_h = ms / zoom_level_ * 0.3f;
    
    dl->AddRect(ImVec2(view_x - view_w, view_y - view_h),
                ImVec2(view_x + view_w, view_y + view_h),
                IM_COL32(255, 200, 50, 150), 0, 0, 2.0f);
    
    // Точки спутников на миникарте
    for (auto& sat : satellites_) {
        float sx = mx + (sat.longitude + 180) / 360.0f * ms;
        float sy = my + (90 - sat.latitude) / 180.0f * ms;
        dl->AddCircleFilled(ImVec2(sx, sy), 2.5f, Colors::SatCore);
    }
}

// ============================================================
// Взаимодействие
// ============================================================
void NTN_MapVisualizer::handleScrollZoom() {
    if (!ImGui::IsWindowHovered()) return;
    
    ImGuiIO& io = ImGui::GetIO();
    
    // Зум
    if (io.MouseWheel != 0) {
        ImVec2 mouse = ImGui::GetMousePos();
        ImVec2 ws = ImGui::GetWindowSize();
        ImVec2 wp = ImGui::GetWindowPos();
        
        double cx = wp.x + ws.x * 0.5;
        double cy = wp.y + ws.y * 0.5;
        
        double old_zoom = target_zoom_;
        target_zoom_ *= (io.MouseWheel > 0) ? 1.12 : 0.88;
        target_zoom_ = std::max(0.05, std::min(30.0, target_zoom_));
        
        double ratio = target_zoom_ / old_zoom;
        target_pan_.x = mouse.x - ratio * (mouse.x - cx - target_pan_.x) - cx;
        target_pan_.y = mouse.y - ratio * (mouse.y - cy - target_pan_.y) - cy;
    }
    
    // Перетаскивание
    if (ImGui::IsMouseDragging(ImGuiMouseButton_Right)) {
        ImVec2 delta = ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);
        target_pan_.x += delta.x;
        target_pan_.y += delta.y;
        ImGui::ResetMouseDragDelta(ImGuiMouseButton_Right);
    }
}

// ============================================================
// Симуляция
// ============================================================
void NTN_MapVisualizer::updateSimulation(double delta_time) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (is_paused_) return;
    
    sim_time_ += delta_time * sim_speed_;
    
    for (auto& sat : satellites_) {
        double ma = sat.mean_anomaly_0 + sat.mean_motion * sim_time_;
        double lat = std::asin(std::sin(sat.inclination) * std::sin(ma));
        double lon = sat.raan + std::atan2(std::cos(sat.inclination) * std::sin(ma), std::cos(ma));
        
        sat.latitude = RAD2DEG(lat);
        sat.longitude = RAD2DEG(lon);
        while (sat.longitude > 180) sat.longitude -= 360;
        while (sat.longitude < -180) sat.longitude += 360;
        
        for (auto& cell : sat.cells) {
            cell.center_lat = sat.latitude + (cell.id % 3 - 1) * 1.5;
            cell.center_lon = sat.longitude + (cell.id % 2) * 1.2;
        }
    }
    
    for (auto& ue : ues_) {
        if (!ue.is_connected) continue;
        double min_d = 1e9;
        int best = ue.serving_cell_id;
        for (auto& sat : satellites_)
            for (auto& cell : sat.cells) {
                double d = std::hypot(ue.latitude - cell.center_lat, ue.longitude - cell.center_lon);
                if (d < min_d) { min_d = d; best = cell.id; }
            }
        ue.serving_cell_id = best;
    }
    
    for (auto& sat : satellites_) {
        sat.total_ue_count = 0;
        for (auto& c : sat.cells) sat.total_ue_count += c.ue_list.size();
    }
}

// ============================================================
// Интеграция
// ============================================================
void show_map_window() {
    auto& viz = NTN_MapVisualizer::getInstance();
    
    static bool init = false;
    if (!init) {
        viz.initialize();
        init = true;
    }
    
    static auto last = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    if (dt > 0.1) dt = 0.016;
    
    viz.updateSimulation(dt);
    viz.render();
}