#include "ntn_map_visualizer.h"

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

#include <iomanip>
#include <sstream>
#include <fstream>
#include <cstdlib>
#include <cstdio>
#include <random>
#include <chrono>

// ============================================================
// H3 методы
// ============================================================
void NTN_MapVisualizer::getH3CellVertices(H3Index index, std::vector<std::pair<double, double>>& vertices) {
    CellBoundary boundary;
    if (H3_EXPORT(cellToBoundary)(index, &boundary) == 0) {
        vertices.clear();
        vertices.reserve(boundary.numVerts);
        for (int i = 0; i < boundary.numVerts; i++) {
            double lat = RAD2DEG(boundary.verts[i].lat);
            double lon = RAD2DEG(boundary.verts[i].lng);
            vertices.push_back({lat, lon});
        }
    }
}

void NTN_MapVisualizer::generateH3CellsForSatellite(Satellite_gNB& sat) {
    if (!show_h3_grid_) return;
    
    sat.h3_cells.clear();
    sat.h3_loads.clear();
    
    double coverage_radius = 40.0; // градусов
    
    // Конвертируем координаты спутника в радианы
    LatLng center;
    center.lat = DEG2RAD(sat.latitude);
    center.lng = DEG2RAD(sat.longitude);
    
    // Получаем центральную H3 ячейку
    H3Index center_cell;
    if (H3_EXPORT(latLngToCell)(&center, h3_resolution_, &center_cell) != 0) {
        return;
    }
    
    // Вычисляем радиус в H3 ячейках
    int k = (int)(coverage_radius / 8.0) + 2;
    
    // maxGridDiskSize в v4.5.0 принимает 2 аргумента: k и указатель на результат
    int64_t max_cells = 0;
    if (H3_EXPORT(maxGridDiskSize)(k, &max_cells) != 0) {
        return;
    }
    
    if (max_cells <= 0) return;
    
    // Получаем все ячейки в радиусе
    std::vector<H3Index> cells(max_cells);
    H3_EXPORT(gridDisk)(center_cell, k, cells.data());
    
    // Фильтруем ячейки по расстоянию от спутника
    for (int i = 0; i < max_cells; i++) {
        if (cells[i] == 0) continue;
        
        LatLng cell_center;
        if (H3_EXPORT(cellToLatLng)(cells[i], &cell_center) == 0) {
            double lat_deg = RAD2DEG(cell_center.lat);
            double lon_deg = RAD2DEG(cell_center.lng);
            
            // Вычисляем расстояние по сфере
            double dlat = cell_center.lat - center.lat;
            double dlng = cell_center.lng - center.lng;
            double a = sin(dlat/2) * sin(dlat/2) +
                      cos(center.lat) * cos(cell_center.lat) *
                      sin(dlng/2) * sin(dlng/2);
            double c = 2 * atan2(sqrt(a), sqrt(1-a));
            double dist_deg = RAD2DEG(c);
            
            if (dist_deg <= coverage_radius) {
                sat.h3_cells.push_back(cells[i]);
                
                // Расчет нагрузки ячейки
                double dist_factor = 1.0 - dist_deg / coverage_radius;
                float load = 0.2f + 0.8f * dist_factor * 
                            (0.5f + 0.5f * std::sin(lat_deg * 0.1 + lon_deg * 0.05 + sim_time_));
                sat.h3_loads.push_back(load);
            }
        }
    }
    
    // Обновляем глобальный список H3 ячеек
    h3_cells_.clear();
    for (auto& s : satellites_) {
        for (size_t i = 0; i < s.h3_cells.size(); i++) {
            H3CellInfo info;
            info.index = s.h3_cells[i];
            info.satellite_id = s.id;
            info.load = (float)s.h3_loads[i];
            info.resolution = h3_resolution_;
            info.is_active = true;
            
            LatLng center_ll;
            H3_EXPORT(cellToLatLng)(info.index, &center_ll);
            info.center_lat = RAD2DEG(center_ll.lat);
            info.center_lon = RAD2DEG(center_ll.lng);
            
            getH3CellVertices(info.index, info.vertices);
            
            h3_cells_.push_back(info);
        }
    }
}

void NTN_MapVisualizer::updateH3Grid() {
    if (!show_h3_grid_) return;
    
    for (auto& sat : satellites_) {
        generateH3CellsForSatellite(sat);
    }
}

ImU32 NTN_MapVisualizer::getH3CellColor(float load) const {
    int r = (int)(100 + 155 * load);
    int g = (int)(200 - 150 * load);
    int b = (int)(100 - 80 * load);
    return IM_COL32(r, g, b, 180);
}

void NTN_MapVisualizer::drawH3CellOnMap(const H3CellInfo& cell) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    std::vector<ImVec2> screen_vertices;
    
    for (const auto& v : cell.vertices) {
        screen_vertices.push_back(geoToScreen2D(v.first, v.second));
    }
    
    if (screen_vertices.size() < 3) return;
    
    ImU32 fill_color = getH3CellColor(cell.load);
    ImU32 border_color = IM_COL32(
        200 - (int)(100 * cell.load),
        200 - (int)(100 * cell.load),
        200 - (int)(100 * cell.load),
        200
    );
    
    dl->AddConvexPolyFilled(screen_vertices.data(), screen_vertices.size(), fill_color);
    dl->AddPolyline(screen_vertices.data(), screen_vertices.size(), border_color, ImDrawFlags_Closed, 1.0f);
    
    if (zoom_level_ > 0.8f) {
        ImVec2 center = geoToScreen2D(cell.center_lat, cell.center_lon);
        char buf[16];
        snprintf(buf, sizeof(buf), "%.0f%%", cell.load * 100);
        dl->AddText(ImVec2(center.x - 12, center.y - 6), IM_COL32(255, 255, 255, 200), buf);
    }
}

void NTN_MapVisualizer::drawH3CellOnGlobe(const H3CellInfo& cell) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    std::vector<ImVec2> screen_vertices;
    bool all_visible = true;
    
    for (const auto& v : cell.vertices) {
        if (!isOnVisibleSide(v.first, v.second)) {
            all_visible = false;
            break;
        }
        screen_vertices.push_back(geoToScreen3D(v.first, v.second));
    }
    
    if (!all_visible || screen_vertices.size() < 3) return;
    
    ImU32 fill_color = getH3CellColor(cell.load);
    ImU32 border_color = IM_COL32(
        200 - (int)(100 * cell.load),
        200 - (int)(100 * cell.load),
        200 - (int)(100 * cell.load),
        200
    );
    
    dl->AddConvexPolyFilled(screen_vertices.data(), screen_vertices.size(), fill_color);
    dl->AddPolyline(screen_vertices.data(), screen_vertices.size(), border_color, ImDrawFlags_Closed, 1.0f);
    
    if (globe_zoom_ > 0.8f) {
        ImVec2 center = geoToScreen3D(cell.center_lat, cell.center_lon);
        char buf[16];
        snprintf(buf, sizeof(buf), "%.0f%%", cell.load * 100);
        dl->AddText(ImVec2(center.x - 12, center.y - 6), IM_COL32(255, 255, 255, 200), buf);
    }
}

void NTN_MapVisualizer::drawH3Cell(const H3CellInfo& cell) {
    if (map_mode_ == MapMode::GLOBE_3D) {
        drawH3CellOnGlobe(cell);
    } else {
        drawH3CellOnMap(cell);
    }
}

void NTN_MapVisualizer::drawH3Grid() {
    if (!show_h3_grid_) return;
    
    h3_update_timer_ += 0.016;
    if (h3_update_timer_ > H3_UPDATE_INTERVAL || need_h3_update_) {
        updateH3Grid();
        h3_update_timer_ = 0.0;
        need_h3_update_ = false;
    }
    
    for (const auto& cell : h3_cells_) {
        drawH3Cell(cell);
    }
}
// ============================================================
// Улучшенная траектория спутника
// ============================================================

void NTN_MapVisualizer::drawGroundTrack(const Satellite_gNB& sat) {
    if (!show_ground_track_) return;
    
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 ws = ImGui::GetWindowSize();
    
    // Адаптивное количество точек
    int num_points = (int)(400 * (map_mode_ == MapMode::GLOBE_3D ? globe_zoom_ : zoom_level_));
    num_points = std::max(150, std::min(1000, num_points));
    
    const double TIME_WINDOW = 360.0; // 6 минут трека
    
    auto& track_cache = (map_mode_ == MapMode::FLAT_2D) ? track_cache_2d_ : track_cache_3d_;
    auto& track_points = track_cache[sat.id];
    
    // Обновляем кеш
    bool needs_update = track_points.empty() || (sim_time_ - last_cache_update_) > 0.5;
    
    if (needs_update) {
        track_points.clear();
        track_points.reserve(num_points);
        
        double step = (TIME_WINDOW * 2.0) / num_points;
        
        for (int i = 0; i < num_points; i++) {
            double t = -TIME_WINDOW + step * i;
            double ma = sat.mean_anomaly_0 + sat.mean_motion * (sim_time_ + t);
            double lat = std::asin(std::sin(sat.inclination) * std::sin(ma));
            double lon = sat.raan + std::atan2(std::cos(sat.inclination) * std::sin(ma), std::cos(ma));
            
            double lat_deg = RAD2DEG(lat);
            double lon_deg = RAD2DEG(lon);
            
            while (lon_deg > 180) lon_deg -= 360;
            while (lon_deg < -180) lon_deg += 360;
            
            if (map_mode_ == MapMode::GLOBE_3D) {
                if (isOnVisibleSide(lat_deg, lon_deg)) {
                    track_points.push_back(geoToScreen3D(lat_deg, lon_deg));
                } else {
                    track_points.push_back(ImVec2(-1, -1));
                }
            } else {
                track_points.push_back(geoToScreen2D(lat_deg, lon_deg));
            }
        }
        last_cache_update_ = sim_time_;
    }
    
    if (track_points.size() < 2) return;
    
    // Рендеринг траектории
    if (map_mode_ == MapMode::FLAT_2D) {
        // Собираем валидные точки
        std::vector<ImVec2> valid_points;
        valid_points.reserve(track_points.size());
        for (const auto& p : track_points) {
            valid_points.push_back(p);
        }
        
        if (valid_points.size() < 2) return;
        
        // Основная полоса
        float base_width = 3.0f + 2.0f * (float)zoom_level_;
        float glow_width = base_width * 4.0f;
        
        // Рисуем траекторию с градиентом яркости
        for (size_t i = 0; i < valid_points.size() - 1; i++) {
            float alpha = 0.1f + 0.9f * (float)i / valid_points.size();
            
            // Будущее (ярче)
            float future_factor = (float)i / valid_points.size();
            ImU32 color_main = IM_COL32(
                0, 
                180 + (int)(75 * alpha), 
                255, 
                (int)(220 * alpha)
            );
            
            // Свечение
            ImU32 color_glow = IM_COL32(
                0, 
                100 + (int)(100 * alpha), 
                255, 
                (int)(30 * alpha)
            );
            
            dl->AddLine(valid_points[i], valid_points[i + 1], color_main, base_width);
            if (base_width > 2.0f) {
                dl->AddLine(valid_points[i], valid_points[i + 1], color_glow, glow_width);
            }
            
            // Маркеры на траектории
            if (i % 20 == 0) {
                float marker_alpha = 0.3f + 0.7f * (float)i / valid_points.size();
                float marker_size = 2.0f + 0.5f * (float)zoom_level_;
                dl->AddCircleFilled(valid_points[i], marker_size, 
                                  IM_COL32(100, 200, 255, (int)(150 * marker_alpha)));
            }
        }
        
        // Отметка текущей позиции спутника
        if (!valid_points.empty()) {
            ImVec2 last = valid_points.back();
            float pulse = 0.7f + 0.3f * std::sin(sim_time_ * 4.0f);
            float marker_size = 8.0f + 4.0f * pulse;
            
            // Большое свечение
            for (int i = 3; i >= 0; i--) {
                float radius = marker_size * (1.0f + i * 0.5f);
                int alpha = (int)(60 * pulse / (i + 1));
                dl->AddCircleFilled(last, radius, IM_COL32(0, 200, 255, alpha));
            }
            
            // Ядро маркера
            dl->AddCircleFilled(last, marker_size, IM_COL32(0, 220, 255, 255));
            dl->AddCircle(last, marker_size, IM_COL32(255, 255, 255, 200), 0, 2.0f);
            
            // Крест на маркере
            float cross = marker_size * 1.5f;
            dl->AddLine(ImVec2(last.x - cross, last.y), ImVec2(last.x + cross, last.y), 
                       IM_COL32(255, 255, 255, 150), 1.5f);
            dl->AddLine(ImVec2(last.x, last.y - cross), ImVec2(last.x, last.y + cross), 
                       IM_COL32(255, 255, 255, 150), 1.5f);
            
            // Направление движения (стрелка)
            if (valid_points.size() > 5) {
                ImVec2 prev = valid_points[valid_points.size() - 5];
                ImVec2 dir = ImVec2(last.x - prev.x, last.y - prev.y);
                float len = std::sqrt(dir.x * dir.x + dir.y * dir.y);
                if (len > 10.0f) {
                    dir.x /= len;
                    dir.y /= len;
                    ImVec2 arrow_end(last.x + dir.x * 30.0f, last.y + dir.y * 30.0f);
                    dl->AddLine(last, arrow_end, IM_COL32(255, 255, 255, 150), 2.0f);
                    
                    // Стрелка
                    float angle = std::atan2(dir.y, dir.x);
                    for (int side = -1; side <= 1; side += 2) {
                        float a = angle + side * 0.4f;
                        ImVec2 tip(arrow_end.x + 10.0f * std::cos(a), 
                                  arrow_end.y + 10.0f * std::sin(a));
                        dl->AddLine(arrow_end, tip, IM_COL32(255, 255, 255, 150), 1.5f);
                    }
                }
            }
        }
        
    } else {
        // 3D глобус
        std::vector<ImVec2> valid_points;
        valid_points.reserve(track_points.size());
        
        for (const auto& p : track_points) {
            if (p.x > 0 && p.y > 0) {
                valid_points.push_back(p);
            }
        }
        
        if (valid_points.size() > 1) {
            int step_3d = std::max(1, (int)(valid_points.size() / 200));
            
            for (size_t i = 0; i < valid_points.size() - step_3d; i += step_3d) {
                size_t j = std::min(i + step_3d, valid_points.size() - 1);
                float alpha = 0.2f + 0.8f * (float)i / valid_points.size();
                float width = 1.5f + 0.5f * (float)globe_zoom_;
                
                dl->AddLine(valid_points[i], valid_points[j], 
                           IM_COL32(0, 180, 255, (int)(180 * alpha)), width);
                dl->AddLine(valid_points[i], valid_points[j], 
                           IM_COL32(0, 100, 255, (int)(30 * alpha)), width * 3.0f);
            }
            
            // Текущая позиция на глобусе
            if (!valid_points.empty()) {
                ImVec2 last = valid_points.back();
                float pulse = 0.7f + 0.3f * std::sin(sim_time_ * 4.0f);
                float size = 5.0f + 2.0f * pulse;
                
                dl->AddCircleFilled(last, size * 3.0f, 
                                  IM_COL32(0, 150, 255, (int)(30 * pulse)));
                dl->AddCircleFilled(last, size * 1.5f, 
                                  IM_COL32(0, 200, 255, (int)(60 * pulse)));
                dl->AddCircleFilled(last, size, IM_COL32(0, 220, 255, 255));
                dl->AddCircle(last, size, IM_COL32(255, 255, 255, 150), 0, 1.5f);
            }
        }
    }
}

// Инициализация, текстура и пр.

void NTN_MapVisualizer::drawCoordinateGrid() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    // --- Параллели (широты) ---
    for (int lat = -90; lat <= 90; lat += 10) {
        bool isMajor = (lat % 30 == 0);
        bool isEquator = (lat == 0);
        
        ImU32 color;
        float thickness;
        
        if (isEquator) {
            color = IM_COL32(255, 200, 50, 150);
            thickness = 2.5f;
        } else if (isMajor) {
            color = IM_COL32(100, 160, 220, 80);
            thickness = 1.5f;
        } else {
            color = IM_COL32(60, 90, 130, 40);
            thickness = 0.5f;
        }
        
        if (map_mode_ == MapMode::GLOBE_3D) {
            for (double lon = -180; lon < 180; lon += 2) {
                if (isOnVisibleSide(lat, lon) && isOnVisibleSide(lat, lon + 2)) {
                    ImVec2 start = geoToScreen3D(lat, lon);
                    ImVec2 end = geoToScreen3D(lat, lon + 2);
                    dl->AddLine(start, end, color, thickness);
                }
            }
        } else {
            // Теперь от -180 до 180, lat от -90 до 90
            ImVec2 start = geoToScreen2D(lat, -180);
            ImVec2 end = geoToScreen2D(lat, 180);
            dl->AddLine(start, end, color, thickness);
        }
    }
    
    // --- Меридианы (долготы) ---
    for (int lon = -180; lon < 180; lon += 10) {
        bool isMajor = (lon % 30 == 0);
        bool isPrime = (lon == 0);
        bool isDateLine = (abs(lon) == 180);
        
        ImU32 color;
        float thickness;
        
        if (isPrime || isDateLine) {
            color = IM_COL32(255, 150, 100, 150);
            thickness = 2.0f;
        } else if (isMajor) {
            color = IM_COL32(100, 160, 220, 80);
            thickness = 1.5f;
        } else {
            color = IM_COL32(60, 90, 130, 40);
            thickness = 0.5f;
        }
        
        if (map_mode_ == MapMode::GLOBE_3D) {
            for (double lat = -85; lat < 85; lat += 2) {
                if (isOnVisibleSide(lat, lon) && isOnVisibleSide(lat + 2, lon)) {
                    ImVec2 start = geoToScreen3D(lat, lon);
                    ImVec2 end = geoToScreen3D(lat + 2, lon);
                    dl->AddLine(start, end, color, thickness);
                }
            }
        } else {
            // От южного полюса до северного (-90 до 90)
            ImVec2 start = geoToScreen2D(-90, lon);
            ImVec2 end = geoToScreen2D(90, lon);
            dl->AddLine(start, end, color, thickness);
        }
    }
}

void NTN_MapVisualizer::drawTropicLines() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    struct SpecialLine {
        double lat;
        const char* name;
        ImU32 color;
    };
    
    static const SpecialLine lines[] = {
        {66.5, "Arctic Circle", IM_COL32(150, 200, 255, 100)},
        {23.5, "Tropic of Cancer", IM_COL32(255, 180, 100, 100)},
        {0, "Equator", IM_COL32(255, 220, 80, 150)},
        {-23.5, "Tropic of Capricorn", IM_COL32(255, 180, 100, 100)},
        {-66.5, "Antarctic Circle", IM_COL32(150, 200, 255, 100)},
    };
    
    for (const auto& line : lines) {
        if (map_mode_ == MapMode::GLOBE_3D) {
            for (double lon = -180; lon < 180; lon += 4) {
                if (isOnVisibleSide(line.lat, lon)) {
                    ImVec2 start = geoToScreen3D(line.lat, lon);
                    ImVec2 end = geoToScreen3D(line.lat, lon + 2);
                    dl->AddLine(start, end, line.color, 2.0f);
                }
            }
        } else {
            // Пунктир через всю карту от -180 до 180
            for (double lon = -180; lon < 180; lon += 4) {
                ImVec2 start = geoToScreen2D(line.lat, lon);
                ImVec2 end = geoToScreen2D(line.lat, lon + 2);
                dl->AddLine(start, end, line.color, 2.0f);
            }
        }
        
        // Подпись
        ImVec2 label_pos;
        if (map_mode_ == MapMode::GLOBE_3D) {
            if (!isOnVisibleSide(line.lat, -160)) continue;
            label_pos = geoToScreen3D(line.lat, -160);
        } else {
            label_pos = geoToScreen2D(line.lat, -170);
        }
        
        dl->AddText(ImVec2(label_pos.x - 29, label_pos.y - 7), IM_COL32(0, 0, 0, 150), line.name);
        dl->AddText(ImVec2(label_pos.x - 30, label_pos.y - 8), line.color, line.name);
    }
}
void NTN_MapVisualizer::drawGridLabels() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    if (zoom_level_ < 0.5f && map_mode_ == MapMode::FLAT_2D) return;
    if (globe_zoom_ < 0.7f && map_mode_ == MapMode::GLOBE_3D) return;
    
    // Широты (слева)
    for (int lat = -90; lat <= 90; lat += 30) {
        char buf[16];
        snprintf(buf, sizeof(buf), "%d°%s", abs(lat), lat >= 0 ? "N" : "S");
        
        ImVec2 pos;
        if (map_mode_ == MapMode::GLOBE_3D) {
            if (!isOnVisibleSide(lat, -175)) continue;
            pos = geoToScreen3D(lat, -175);
        } else {
            pos = geoToScreen2D(lat, -175);
        }
        
        dl->AddText(ImVec2(pos.x - 40, pos.y - 6), IM_COL32(180, 200, 230, 150), buf);
    }
    
    // Долготы (снизу)
    for (int lon = -180; lon < 180; lon += 30) {
        char buf[16];
        snprintf(buf, sizeof(buf), "%d°%s", abs(lon), lon >= 0 ? "E" : "W");
        
        ImVec2 pos;
        if (map_mode_ == MapMode::GLOBE_3D) {
            if (!isOnVisibleSide(-85, lon)) continue;
            pos = geoToScreen3D(-85, lon);
        } else {
            pos = geoToScreen2D(-85, lon);
        }
        
        dl->AddText(ImVec2(pos.x - 15, pos.y + 5), IM_COL32(180, 200, 230, 150), buf);
    }
    
    // Экватор
    ImVec2 eq_pos = (map_mode_ == MapMode::GLOBE_3D) ? 
                    geoToScreen3D(0, -175) : geoToScreen2D(0, -175);
    dl->AddText(ImVec2(eq_pos.x - 45, eq_pos.y - 8), 
               IM_COL32(255, 220, 80, 200), "0° Equator");
    
    // Гринвич
    ImVec2 gm_pos = (map_mode_ == MapMode::GLOBE_3D) ? 
                    geoToScreen3D(-80, 0) : geoToScreen2D(-80, 0);
    dl->AddText(ImVec2(gm_pos.x - 25, gm_pos.y + 10), 
               IM_COL32(255, 150, 100, 200), "0° Greenwich");
}

NTN_MapVisualizer& NTN_MapVisualizer::getInstance() {
    static NTN_MapVisualizer instance;
    return instance;
}

NTN_MapVisualizer::~NTN_MapVisualizer() {
    if (earth_texture_id_) glDeleteTextures(1, &earth_texture_id_);
    if (glow_texture_id_) glDeleteTextures(1, &glow_texture_id_);
}

void NTN_MapVisualizer::initialize() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    const char* paths[] = {"../assets/earth_day.jpg", "../assets/earth_night.jpg",  "../assets/earth.jpg"};
    for (const char* p : paths) {
        if (loadEarthTexture(p)) { printf("[NTN] Map: %s\n", p); break; }
    }
    if (!texture_loaded_) createProceduralTexture();
    
    glow_texture_id_ = createGlowTexture();
    
    Satellite_gNB sat1;
    sat1.id = 1; sat1.altitude_km = LEO_ALTITUDE_KM;
    sat1.inclination = DEG2RAD(53.0); sat1.raan = DEG2RAD(45.0);
    double sma = EARTH_RADIUS_KM + sat1.altitude_km;
    sat1.mean_motion = std::sqrt(GRAVITATIONAL_CONSTANT / (sma * sma * sma));
    
    Cell c1; c1.id=1; c1.center_lat=0; c1.center_lon=0; c1.satellite_id=1; c1.load=0.3;
    Cell c2; c2.id=2; c2.center_lat=1.5; c2.center_lon=1; c2.satellite_id=1; c2.load=0.5;
    Cell c3; c3.id=3; c3.center_lat=-1; c3.center_lon=-0.5; c3.satellite_id=1; c3.load=0.2;
    sat1.cells = {c1, c2, c3};
    
    Satellite_gNB sat2;
    sat2.id = 2; sat2.altitude_km = LEO_ALTITUDE_KM;
    sat2.inclination = DEG2RAD(97.4); sat2.raan = DEG2RAD(120.0);
    sat2.mean_anomaly_0 = DEG2RAD(180.0); sat2.mean_motion = sat1.mean_motion;
    sat2.latitude = 2; sat2.longitude = 8;
    
    Cell c4; c4.id=4; c4.center_lat=2; c4.center_lon=8; c4.satellite_id=2; c4.load=0.4;
    Cell c5; c5.id=5; c5.center_lat=0.5; c5.center_lon=7; c5.satellite_id=2; c5.load=0.6;
    sat2.cells = {c4, c5};
    
    satellites_ = {sat1, sat2};
    
    std::mt19937 rng(42);
    for (int i = 0; i < 15; ++i) {
        UserEquipment ue;
        ue.id = i+1;
        ue.latitude = std::uniform_real_distribution<double>(-4,4)(rng);
        ue.longitude = std::uniform_real_distribution<double>(-3,9)(rng);
        ue.is_connected = true;
        ue.rsrp = -85 + rand()%15; ue.rsrq = -10 + rand()%5; ue.sinr = 8 + rand()%12;
        ue.animation_phase = (rand()%100)/100.0f * 6.28f;
        
        double min_d=1e9;
        for(auto& s:satellites_) for(auto& c:s.cells){
            double d=std::hypot(ue.latitude-c.center_lat, ue.longitude-c.center_lon);
            if(d<min_d){min_d=d; ue.serving_cell_id=c.id;}
        }
        ues_.push_back(ue);
        for(auto& s:satellites_) for(auto& c:s.cells)
            if(c.id==ue.serving_cell_id) c.ue_list.push_back(ue.id);
    }
    for(auto& s:satellites_){s.total_ue_count=0; for(auto& c:s.cells) s.total_ue_count+=c.ue_list.size();}
    
    target_zoom_=zoom_level_; target_pan_=pan_offset_;
    target_globe_zoom_=globe_zoom_;
    target_globe_rot_x_=globe_rotation_x_;
    target_globe_rot_y_=globe_rotation_y_;
    
    printf("[NTN] Init: %zu sats, %zu UEs\n", satellites_.size(), ues_.size());
}

bool NTN_MapVisualizer::loadEarthTexture(const std::string& path) {
    int w,h,ch;
    unsigned char* data = stbi_load(path.c_str(), &w, &h, &ch, 4);
    if(!data) return false;
    if(w>8192||h>8192){stbi_image_free(data); return false;}
    
    if(earth_texture_id_) glDeleteTextures(1, &earth_texture_id_);
    glGenTextures(1, &earth_texture_id_);
    glBindTexture(GL_TEXTURE_2D, earth_texture_id_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
    stbi_image_free(data);
    texture_width_=w; texture_height_=h; texture_loaded_=true;
    return true;
}

void NTN_MapVisualizer::createProceduralTexture() {
    const int W=2048, H=1024;
    std::vector<unsigned char> px(W*H*4);
    for(int y=0;y<H;y++) for(int x=0;x<W;x++){
        int i=(y*W+x)*4;
        double lon=(double)x/W*360-180, lat=90-(double)y/H*180;
        bool land=false;
        if(lon>-170&&lon<-50&&lat>15&&lat<75)land=true;
        if(lon>-80&&lon<-35&&lat>-55&&lat<10)land=true;
        if(lon>-10&&lon<40&&lat>35&&lat<70)land=true;
        if(lon>-20&&lon<50&&lat>-35&&lat<35)land=true;
        if(lon>40&&lon<180&&lat>5&&lat<75)land=true;
        if(lon>110&&lon<155&&lat>-40&&lat<-10)land=true;
        if(lat<-65)land=true;
        px[i]=land?50:18; px[i+1]=land?115:30; px[i+2]=land?50:65; px[i+3]=255;
    }
    if(earth_texture_id_)glDeleteTextures(1,&earth_texture_id_);
    glGenTextures(1,&earth_texture_id_); glBindTexture(GL_TEXTURE_2D,earth_texture_id_);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA,W,H,0,GL_RGBA,GL_UNSIGNED_BYTE,px.data());
    texture_width_=W; texture_height_=H; texture_loaded_=true;
}

unsigned int NTN_MapVisualizer::createGlowTexture() {
    const int S=64; unsigned char d[S][S][4];
    for(int y=0;y<S;y++) for(int x=0;x<S;x++){
        float dx=(x-S/2)/(S/2.0f), dy=(y-S/2)/(S/2.0f);
        float dist=std::sqrt(dx*dx+dy*dy), a=std::max(0.0f,1.0f-dist);
        a=a*a;
        d[y][x][0]=255; d[y][x][1]=200; d[y][x][2]=100; d[y][x][3]=(unsigned char)(a*255);
    }
    unsigned int t; glGenTextures(1,&t); glBindTexture(GL_TEXTURE_2D,t);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA,S,S,0,GL_RGBA,GL_UNSIGNED_BYTE,d);
    return t;
}

// ============================================================
// 2D проекция
// ============================================================
ImVec2 NTN_MapVisualizer::geoToScreen2D(double lat, double lon) const {
    ImVec2 ws = ImGui::GetWindowSize();
    ImVec2 wp = ImGui::GetWindowPos();
    
    double cx = wp.x + ws.x * 0.5 + pan_offset_.x;
    double cy = wp.y + ws.y * 0.5 + pan_offset_.y;
    
    // Equirectangular: линейно по широте и долготе
    // x: -180..180 -> вся ширина окна
    // y: -90..90 -> вся высота окна (юг внизу, север вверху)
    double x = cx + (lon / 180.0) * ws.x * 0.5 * zoom_level_;
    double y = cy - (lat / 90.0) * ws.y * 0.5 * zoom_level_;
    
    return ImVec2((float)x, (float)y);
}

// ============================================================
// 3D проекция (глобус)
// ============================================================
ImVec2 NTN_MapVisualizer::geoToScreen3D(double lat, double lon) const {
    ImVec2 ws=ImGui::GetWindowSize(), wp=ImGui::GetWindowPos();
    double cx=wp.x+ws.x*0.5, cy=wp.y+ws.y*0.45;
    double R=std::min(ws.x,ws.y)*0.35*globe_zoom_;
    
    // Поворот
    double rlat=DEG2RAD(lat), rlon=DEG2RAD(lon-globe_rotation_x_);
    
    // 3D координаты на сфере
    double x3=std::cos(rlat)*std::sin(rlon);
    double y3=std::sin(rlat);
    double z3=std::cos(rlat)*std::cos(rlon);
    
    // Поворот по широте
    double ry=DEG2RAD(globe_rotation_y_);
    double y3r=y3*std::cos(ry)-z3*std::sin(ry);
    double z3r=y3*std::sin(ry)+z3*std::cos(ry);
    
    // Ортографическая проекция
    double sx=cx+x3*R;
    double sy=cy-y3r*R;
    
    return ImVec2((float)sx,(float)sy);
}

bool NTN_MapVisualizer::isOnVisibleSide(double lat, double lon) const {
    double rlat=DEG2RAD(lat), rlon=DEG2RAD(lon-globe_rotation_x_);
    double z3=std::cos(rlat)*std::cos(rlon);
    double ry=DEG2RAD(globe_rotation_y_);
    double y3=std::sin(rlat);
    double z3r=y3*std::sin(ry)+z3*std::cos(ry);
    return z3r > 0;
}

// ============================================================
// Рендеринг
// ============================================================
void NTN_MapVisualizer::render() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    float target = (map_mode_ == MapMode::GLOBE_3D) ? 1.0f : 0.0f;
    mode_transition_ += (target - mode_transition_) * 0.1f;
    
    zoom_level_ += (target_zoom_-zoom_level_)*0.15;
    pan_offset_.x += (target_pan_.x-pan_offset_.x)*0.15;
    pan_offset_.y += (target_pan_.y-pan_offset_.y)*0.15;
    globe_rotation_x_ += (target_globe_rot_x_-globe_rotation_x_)*0.1;
    globe_rotation_y_ += (target_globe_rot_y_-globe_rotation_y_)*0.1;
    globe_zoom_ += (target_globe_zoom_-globe_zoom_)*0.1;
    
    drawSpaceBackground();

    if (map_mode_ == MapMode::GLOBE_3D) {
        for (auto& sat : satellites_) {
            if (!isOnVisibleSide(sat.latitude, sat.longitude)) continue;
            ImVec2 pos = geoToScreen3D(sat.latitude, sat.longitude);
            for (int i = 0; i < 5; i++) {
                float a = i * 1.2f + sim_time_ * 2.0f;
                float r = 15.0f + std::sin(sim_time_ * 3.0f + i) * 5.0f;
                ImVec2 p(pos.x + std::cos(a) * r, pos.y + std::sin(a) * r);
                ImDrawList* dl = ImGui::GetWindowDrawList();
                dl->AddCircleFilled(p, 1.5f, IM_COL32(150, 200, 255, 150));
            }
        }
    }
    
    if (map_mode_ == MapMode::GLOBE_3D) {
        drawGlobe();
    } else {
        drawFlatMap();
    }
    
    // H3 сетка
    drawH3Grid();
    
    // Траектории спутников
    for (auto& sat : satellites_) {
        drawGroundTrack(sat);
    }
    
    if (is_grid_enabled_) drawCoordinateGrid();
    if (is_tropics_enabled_) drawTropicLines();
    if (is_labels_enabled_) drawGridLabels();
    
    drawSatellites();
    drawCells();
    drawUEs();
    drawHUD();
    drawModeSwitch();
    drawControls();
    
    if (map_mode_ == MapMode::FLAT_2D) handleScrollZoom();
    else handleGlobeRotation();
}

// ============================================================
// Controls панель
// ============================================================

void NTN_MapVisualizer::drawControls() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 wp = ImGui::GetWindowPos(), ws = ImGui::GetWindowSize();
    
    float pw = 200, ph = 160;
    float px = wp.x + 15;
    float py = wp.y + ws.y - ph - 45;
    
    dl->AddRectFilled(ImVec2(px, py), ImVec2(px + pw, py + ph), Colors::HUDBg, 10);
    dl->AddRect(ImVec2(px, py), ImVec2(px + pw, py + ph), Colors::HUDBorder, 10, 0, 1.5f);
    
    // H3 Grid кнопка
    ImVec2 h3_pos(px + 10, py + 10);
    ImVec2 h3_size(pw - 20, 30);
    bool h3_hover = ImGui::IsMouseHoveringRect(h3_pos, 
        ImVec2(h3_pos.x + h3_size.x, h3_pos.y + h3_size.y));
    
    ImU32 h3_bg = show_h3_grid_ ? IM_COL32(200, 100, 50, 200) : IM_COL32(40, 50, 70, 150);
    if (h3_hover) h3_bg = show_h3_grid_ ? IM_COL32(220, 120, 70, 220) : IM_COL32(60, 70, 90, 180);
    
    dl->AddRectFilled(h3_pos, ImVec2(h3_pos.x + h3_size.x, h3_pos.y + h3_size.y), h3_bg, 5);
    dl->AddRect(h3_pos, ImVec2(h3_pos.x + h3_size.x, h3_pos.y + h3_size.y), Colors::HUDBorder, 5);
    dl->AddText(ImVec2(h3_pos.x + 15, h3_pos.y + 8), 
        show_h3_grid_ ? Colors::HUDText : Colors::HUDDim, 
        show_h3_grid_ ? "H3 Grid: ON" : "H3 Grid: OFF");
    
    if (h3_hover && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        show_h3_grid_ = !show_h3_grid_;
        need_h3_update_ = true;
    }
    
    // Ground Track кнопка
    ImVec2 track_pos(px + 10, py + 50);
    ImVec2 track_size(pw - 20, 30);
    bool track_hover = ImGui::IsMouseHoveringRect(track_pos, 
        ImVec2(track_pos.x + track_size.x, track_pos.y + track_size.y));
    
    ImU32 track_bg = show_ground_track_ ? IM_COL32(0, 150, 200, 200) : IM_COL32(40, 50, 70, 150);
    if (track_hover) track_bg = show_ground_track_ ? IM_COL32(0, 170, 220, 220) : IM_COL32(60, 70, 90, 180);
    
    dl->AddRectFilled(track_pos, ImVec2(track_pos.x + track_size.x, track_pos.y + track_size.y), track_bg, 5);
    dl->AddRect(track_pos, ImVec2(track_pos.x + track_size.x, track_pos.y + track_size.y), Colors::HUDBorder, 5);
    dl->AddText(ImVec2(track_pos.x + 15, track_pos.y + 8), 
        show_ground_track_ ? Colors::HUDText : Colors::HUDDim, 
        show_ground_track_ ? "Ground Track: ON" : "Ground Track: OFF");
    
    if (track_hover && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        show_ground_track_ = !show_ground_track_;
    }
    
    // H3 Resolution контрол
    ImVec2 res_pos(px + 10, py + 95);
    char res_buf[32];
    snprintf(res_buf, sizeof(res_buf), "H3 Res: %d", h3_resolution_);
    dl->AddText(res_pos, Colors::HUDDim, res_buf);
    
    ImVec2 res_minus(px + 90, py + 95);
    ImVec2 res_plus(px + 150, py + 95);
    
    dl->AddRectFilled(ImVec2(res_minus.x - 5, res_minus.y - 2), 
                     ImVec2(res_minus.x + 15, res_minus.y + 20), 
                     IM_COL32(40, 50, 70, 200), 3);
    dl->AddText(res_minus, Colors::HUDText, "-");
    
    dl->AddRectFilled(ImVec2(res_plus.x - 5, res_plus.y - 2), 
                     ImVec2(res_plus.x + 15, res_plus.y + 20), 
                     IM_COL32(40, 50, 70, 200), 3);
    dl->AddText(res_plus, Colors::HUDText, "+");
    
    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        ImVec2 m = ImGui::GetMousePos();
        if (m.x >= res_minus.x - 5 && m.x <= res_minus.x + 15 && 
            m.y >= res_minus.y - 2 && m.y <= res_minus.y + 20) {
            h3_resolution_ = std::max(0, h3_resolution_ - 1);
            need_h3_update_ = true;
        }
        if (m.x >= res_plus.x - 5 && m.x <= res_plus.x + 15 && 
            m.y >= res_plus.y - 2 && m.y <= res_plus.y + 20) {
            h3_resolution_ = std::min(15, h3_resolution_ + 1);
            need_h3_update_ = true;
        }
    }
    
    // Информация о количестве H3 ячеек
    char info_buf[64];
    snprintf(info_buf, sizeof(info_buf), "H3 Cells: %zu", h3_cells_.size());
    dl->AddText(ImVec2(px + 10, py + 130), Colors::HUDDim, info_buf);
}



void NTN_MapVisualizer::drawSpaceBackground() {
    ImDrawList* dl=ImGui::GetWindowDrawList();
    ImVec2 wp=ImGui::GetWindowPos(), ws=ImGui::GetWindowSize();
    dl->AddRectFilledMultiColor(wp, ImVec2(wp.x+ws.x,wp.y+ws.y),
        Colors::SpaceDark, Colors::SpaceGradient, Colors::SpaceGradient, Colors::SpaceDark);
    
    static std::vector<ImVec2> stars; static float sb[200]; static bool init=false;
    if(!init){stars.resize(200); std::mt19937 r(12345);
        for(int i=0;i<200;i++){stars[i]=ImVec2(std::uniform_real_distribution<float>(0,1)(r),
            std::uniform_real_distribution<float>(0,1)(r)); sb[i]=std::uniform_real_distribution<float>(0,1)(r);}
        init=true;}
    for(int i=0;i<200;i++){
        float sx=wp.x+stars[i].x*ws.x, sy=wp.y+stars[i].y*ws.y;
        float tw=0.5f+0.5f*std::sin(sim_time_*2+i*1.7f);
        dl->AddCircleFilled(ImVec2(sx,sy),1+tw*1.5f,
            ImGui::ColorConvertFloat4ToU32(ImVec4(0.8f,0.85f,1.0f,sb[i]*tw*0.8f)));
    }
}

void NTN_MapVisualizer::drawFlatMap() {
    if (!texture_loaded_) return;
    
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 wp = ImGui::GetWindowPos();
    ImVec2 ws = ImGui::GetWindowSize();
    
    float scale = (float)zoom_level_;
    
    // Вся текстура на всё окно (Equirectangular не искажает)
    float tw = ws.x * scale;
    float th = ws.y * scale;
    
    float tx = wp.x + (ws.x - tw) * 0.5f + pan_offset_.x;
    float ty = wp.y + (ws.y - th) * 0.5f + pan_offset_.y;
    
    dl->AddImage((ImTextureID)(intptr_t)earth_texture_id_,
                 ImVec2(tx, ty), ImVec2(tx + tw, ty + th));
}

void NTN_MapVisualizer::drawGlobe() {
    if(!texture_loaded_) return;
    ImDrawList* dl=ImGui::GetWindowDrawList();
    ImVec2 ws=ImGui::GetWindowSize(), wp=ImGui::GetWindowPos();
    
    double cx=wp.x+ws.x*0.5, cy=wp.y+ws.y*0.45;
    double R=std::min(ws.x,ws.y)*0.35*globe_zoom_;
    
    // Атмосфера
    dl->AddImage((ImTextureID)(intptr_t)glow_texture_id_,
        ImVec2(cx-R-25,cy-R-25), ImVec2(cx+R+25,cy+R+25),
        ImVec2(0,0),ImVec2(1,1), IM_COL32(80,160,255,30));
    
    // Сфера (через AddCircleFilled с текстурой не получится, делаем эллипс)
    dl->AddCircleFilled(ImVec2(cx,cy), R, IM_COL32(20,40,80,255));
    
    // Текстурная карта на сфере через множество квадов
    const int SEGS=60;
    for(int i=0;i<SEGS;i++){
        double lat1=-90.0+180.0*i/SEGS, lat2=-90.0+180.0*(i+1)/SEGS;
        // Инвертируем V для правильной ориентации на сфере
        float v1 = 1.0f - (float)i / SEGS;
        float v2 = 1.0f - (float)(i + 1) / SEGS;        
        for(int j=0;j<SEGS;j++){
            double lon1=-180.0+360.0*j/SEGS, lon2=-180.0+360.0*(j+1)/SEGS;
            float u1=(float)j/SEGS, u2=(float)(j+1)/SEGS;
            
            if(!isOnVisibleSide(lat1,lon1) && !isOnVisibleSide(lat2,lon1) &&
               !isOnVisibleSide(lat1,lon2) && !isOnVisibleSide(lat2,lon2)) continue;
            
            ImVec2 p1=geoToScreen3D(lat1,lon1), p2=geoToScreen3D(lat1,lon2);
            ImVec2 p3=geoToScreen3D(lat2,lon2), p4=geoToScreen3D(lat2,lon1);
            
            dl->AddImageQuad((ImTextureID)(intptr_t)earth_texture_id_,
                p1,p2,p3,p4, ImVec2(u1,v1),ImVec2(u2,v1),ImVec2(u2,v2),ImVec2(u1,v2));
        }
    }
    
    // Контур шара
    dl->AddCircle(ImVec2(cx,cy), R, IM_COL32(100,180,255,60), 0, 2.0f);
    dl->AddCircle(ImVec2(cx,cy), R+1, IM_COL32(60,120,200,30), 0, 3.0f);
    
    // Экватор
    for(int lon=-180;lon<180;lon+=10){
        if(isOnVisibleSide(0,lon) && isOnVisibleSide(0,lon+10)){
            ImVec2 a=geoToScreen3D(0,lon), b=geoToScreen3D(0,lon+10);
            dl->AddLine(a,b,IM_COL32(100,150,200,40),1.0f);
        }
    }
}
void NTN_MapVisualizer::draw3DSatellite(const Satellite_gNB& sat) {
    if (!isOnVisibleSide(sat.latitude, sat.longitude)) return;
    
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 pos = geoToScreen3D(sat.latitude, sat.longitude);
    
    float size = 12.0f * globe_zoom_;
    float orbit_angle = sim_time_ * 0.5f + sat.id * 1.5f;
    
    // Солнечные панели
    drawSolarPanels(pos, orbit_angle, size);
    
    // Корпус спутника
    drawSatelliteBody(pos, size);
    
    // --- BEAM SWEEPING: перебор сот ---
    // Период сканирования: каждые 2 секунды переключаем соту
    int beam_index = (int)(sim_time_ * 0.5) % sat.cells.size();
    
    for (size_t i = 0; i < sat.cells.size(); i++) {
        const Cell& cell = sat.cells[i];
        
        // Находим позицию соты на поверхности
        if (isOnVisibleSide(cell.center_lat, cell.center_lon)) {
            ImVec2 cell_pos = geoToScreen3D(cell.center_lat, cell.center_lon);
            
            bool is_active = (i == beam_index);
            
            if (is_active) {
                // АКТИВНАЯ сота — яркий луч
                float antenna_angle = std::atan2(cell_pos.y - pos.y, cell_pos.x - pos.x);
                drawAntenna(pos, antenna_angle, size);
                
                // Основной луч к соте
                dl->AddLine(pos, cell_pos, IM_COL32(100, 200, 255, 200), 3.0f);
                
                // Подсветка соты
                float cell_radius = cell.radius_km / EARTH_RADIUS_KM * 
                    std::min(ImGui::GetWindowSize().x, ImGui::GetWindowSize().y) * 0.35 * globe_zoom_;
                dl->AddCircleFilled(cell_pos, cell_radius, IM_COL32(100, 180, 255, 60));
                dl->AddCircle(cell_pos, cell_radius, IM_COL32(100, 200, 255, 200), 0, 2.0f);
            } else {
                // Неактивные соты — тонкая пунктирная линия
                float alpha = 0.15f + 0.05f * std::sin(sim_time_ * 3.0f + i);
                dl->AddLine(pos, cell_pos, IM_COL32(60, 120, 200, (int)(alpha * 255)), 1.0f);
                
                float cell_radius = cell.radius_km / EARTH_RADIUS_KM * 
                    std::min(ImGui::GetWindowSize().x, ImGui::GetWindowSize().y) * 0.35 * globe_zoom_;
                dl->AddCircle(cell_pos, cell_radius, IM_COL32(60, 120, 200, (int)(alpha * 150)), 0, 1.0f);
            }
        }
    }
    
    // Свечение двигателей
    float engine_glow = 0.5f + 0.5f * std::sin(sim_time_ * 3.0f + sat.id);
    dl->AddCircleFilled(pos, size * 0.8f, IM_COL32(100, 200, 255, (int)(30 * engine_glow)));
    
    // Подпись
    char label[32];
    snprintf(label, sizeof(label), "gNB-%d", sat.id);
    dl->AddText(ImVec2(pos.x + size + 5, pos.y - size - 10), Colors::HUDTitle, label);
    
    // Высота орбиты
    char alt[16];
    snprintf(alt, sizeof(alt), "%.0f km", sat.altitude_km);
    dl->AddText(ImVec2(pos.x + size + 5, pos.y + size + 2), Colors::HUDDim, alt);
}
void NTN_MapVisualizer::drawSolarPanels(const ImVec2& center, float angle, float size) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    // Две панели по бокам
    for (int side = -1; side <= 1; side += 2) {
        float panel_angle = angle + side * 0.3f;
        float cos_a = std::cos(panel_angle);
        float sin_a = std::sin(panel_angle);
        
        // Прямоугольник панели
        ImVec2 p1(center.x + side * size * 0.8f - size * 0.4f * cos_a,
                  center.y - size * 1.5f - size * 0.4f * sin_a);
        ImVec2 p2(center.x + side * size * 0.8f + size * 0.4f * cos_a,
                  center.y - size * 1.5f + size * 0.4f * sin_a);
        ImVec2 p3(center.x + side * size * 0.8f + size * 0.4f * cos_a,
                  center.y + size * 1.5f + size * 0.4f * sin_a);
        ImVec2 p4(center.x + side * size * 0.8f - size * 0.4f * cos_a,
                  center.y + size * 1.5f - size * 0.4f * sin_a);
        
        // Панель (тёмно-синяя с голубым отливом)
        dl->AddQuadFilled(p1, p2, p3, p4, IM_COL32(20, 40, 80, 200));
        dl->AddQuad(p1, p2, p3, p4, IM_COL32(100, 180, 255, 150), 1.0f);
        
        // Линии на панелях (ячейки)
        for (float t = -1.0f; t <= 1.0f; t += 0.5f) {
            ImVec2 l1(center.x + side * size * 0.8f - size * 0.4f * cos_a,
                      center.y + t * size * 1.5f - size * 0.4f * sin_a);
            ImVec2 l2(center.x + side * size * 0.8f + size * 0.4f * cos_a,
                      center.y + t * size * 1.5f + size * 0.4f * sin_a);
            dl->AddLine(l1, l2, IM_COL32(150, 200, 255, 80), 0.5f);
        }
    }
}

void NTN_MapVisualizer::drawSatelliteBody(const ImVec2& center, float size) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    // Основной корпус (шестиугольник)
    ImVec2 hex[6];
    for (int i = 0; i < 6; i++) {
        float a = i * 60.0f * M_PI / 180.0f;
        hex[i] = ImVec2(center.x + size * 0.7f * std::cos(a),
                        center.y + size * 0.7f * std::sin(a));
    }
    dl->AddConvexPolyFilled(hex, 6, IM_COL32(180, 180, 200, 220));
    
    // Исправлено: AddPolyline(точки, количество, цвет, флаги, толщина)
    dl->AddPolyline(hex, 6, IM_COL32(220, 220, 240, 200), ImDrawFlags_Closed, 1.5f);
    
    // Центральный модуль (круг)
    dl->AddCircleFilled(center, size * 0.4f, IM_COL32(200, 200, 220, 230));
    dl->AddCircle(center, size * 0.4f, IM_COL32(240, 240, 255, 200), 0, 1.5f);
    
    // Иллюминатор или датчик
    dl->AddCircleFilled(center, size * 0.15f, IM_COL32(100, 200, 255, 200));
}

void NTN_MapVisualizer::drawAntenna(const ImVec2& center, float angle, float size) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    float ant_x = center.x + size * 1.2f * std::cos(angle);
    float ant_y = center.y + size * 1.2f * std::sin(angle);
    
    // Штанга
    dl->AddLine(center, ImVec2(ant_x, ant_y), IM_COL32(200, 200, 210, 200), 2.0f);
    
    // Тарелка (дуга)
    float dish_radius = size * 0.6f;
    dl->PathArcTo(ImVec2(ant_x, ant_y), dish_radius, 
                  angle - 0.8f, angle + 0.8f, 8);
    // Исправлено: PathStroke(цвет, флаги, толщина)
    dl->PathStroke(IM_COL32(220, 220, 240, 200), ImDrawFlags_None, 2.0f);
    
    // Заполнение тарелки
    ImVec2 dish_center(ant_x + dish_radius * 0.3f * std::cos(angle),
                       ant_y + dish_radius * 0.3f * std::sin(angle));
    dl->AddCircleFilled(dish_center, dish_radius * 0.8f, IM_COL32(40, 60, 100, 150));
    
    // Луч
    ImVec2 beam_end(ant_x + size * 3.0f * std::cos(angle),
                    ant_y + size * 3.0f * std::sin(angle));
    dl->AddLine(ImVec2(ant_x, ant_y), beam_end, 
               IM_COL32(100, 200, 255, 60), 3.0f);
    
    // Сигнальные волны
    for (float w = 0.2f; w <= 1.0f; w += 0.2f) {
        float wave_alpha = 0.3f + 0.2f * std::sin(sim_time_ * 5.0f + w * 10.0f);
        ImVec2 wave_pos(ant_x + size * 2.0f * w * std::cos(angle),
                        ant_y + size * 2.0f * w * std::sin(angle));
        dl->AddCircle(wave_pos, size * 0.8f * w, 
                     IM_COL32(100, 200, 255, (int)(40 * wave_alpha)), 0, 1.0f);
    }
}

void NTN_MapVisualizer::drawSatellites() {
    for(auto& sat:satellites_){
        if(map_mode_==MapMode::GLOBE_3D) drawSatelliteOnGlobe(sat);
        else drawSatelliteOnMap(sat);
    }
}

void NTN_MapVisualizer::drawSatelliteOnMap(const Satellite_gNB& sat) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 pos = geoToScreen2D(sat.latitude, sat.longitude);
    
    // Траектория
    ImVec2 prev; bool first = true;
    for (double t = -150; t <= 150; t += 15) {
        double ma = sat.mean_anomaly_0 + sat.mean_motion * (sim_time_ + t);
        double lat = std::asin(std::sin(sat.inclination) * std::sin(ma));
        double lon = sat.raan + std::atan2(std::cos(sat.inclination) * std::sin(ma), std::cos(ma));
        ImVec2 p = geoToScreen2D(RAD2DEG(lat), RAD2DEG(lon));
        if (!first) dl->AddLine(prev, p, Colors::SatTrail, 1.5f);
        prev = p; first = false;
    }
    
    // Beam sweeping по сотам
    int beam_index = (int)(sim_time_ * 0.5) % sat.cells.size();
    
    for (size_t i = 0; i < sat.cells.size(); i++) {
        const Cell& cell = sat.cells[i];
        ImVec2 cell_pos = geoToScreen2D(cell.center_lat, cell.center_lon);
        bool is_active = (i == beam_index);
        
        if (is_active) {
            // Активный луч
            dl->AddLine(pos, cell_pos, IM_COL32(100, 200, 255, 200), 3.0f);
            
            // Подсветка соты
            float r = cell.radius_km * zoom_level_ * 0.12f;
            dl->AddCircleFilled(cell_pos, r, IM_COL32(100, 180, 255, 80));
            dl->AddCircle(cell_pos, r, IM_COL32(100, 200, 255, 200), 0, 2.5f);
        } else {
            // Неактивные соты
            float alpha = 0.15f;
            dl->AddLine(pos, cell_pos, IM_COL32(60, 120, 200, (int)(alpha * 255)), 1.0f);
        }
    }
    
    // Спутник
    dl->AddImage((ImTextureID)(intptr_t)glow_texture_id_,
        ImVec2(pos.x - 20, pos.y - 20), ImVec2(pos.x + 20, pos.y + 20),
        ImVec2(0, 0), ImVec2(1, 1), Colors::SatGlow);
    dl->AddCircleFilled(pos, 6, Colors::SatCore);
    dl->AddCircle(pos, 6, IM_COL32(255, 240, 150, 200), 0, 1.5f);
    
    char lbl[32]; snprintf(lbl, sizeof(lbl), "gNB-%d", sat.id);
    dl->AddText(ImVec2(pos.x - 14, pos.y - 22), IM_COL32(0, 0, 0, 150), lbl);
    dl->AddText(ImVec2(pos.x - 15, pos.y - 23), Colors::HUDTitle, lbl);
}

void NTN_MapVisualizer::drawSatelliteOnGlobe(const Satellite_gNB& sat) {
    draw3DSatellite(sat);
}

void NTN_MapVisualizer::drawCells() {
    for(auto& sat:satellites_) for(auto& cell:sat.cells){
        cell.pulse_phase+=0.02f;
        if(map_mode_==MapMode::GLOBE_3D) drawCellOnGlobe(cell,sat);
        else drawCellOnMap(cell);
    }
}

void NTN_MapVisualizer::drawCellOnMap(const Cell& cell) {
    ImDrawList* dl=ImGui::GetWindowDrawList();
    ImVec2 c=geoToScreen2D(cell.center_lat, cell.center_lon);
    float r=cell.radius_km*zoom_level_*0.12f;
    float p=0.9f+0.1f*std::sin(cell.pulse_phase);
    
    dl->AddCircleFilled(c,r*p,Colors::CellFill);
    dl->AddCircle(c,r,Colors::CellBorder,0,1.5f);
    
    if(zoom_level_>0.6f){
        char b[16]; snprintf(b,sizeof(b),"B%d",cell.id);
        dl->AddText(ImVec2(c.x-10,c.y-r-14),Colors::HUDDim,b);
    }
}

void NTN_MapVisualizer::drawCellOnGlobe(const Cell& cell, const Satellite_gNB& sat) {
    if(!isOnVisibleSide(cell.center_lat, cell.center_lon)) return;
    
    ImDrawList* dl=ImGui::GetWindowDrawList();
    ImVec2 c=geoToScreen3D(cell.center_lat, cell.center_lon);
    
    // Радиус в пикселях (приблизительно)
    double R=std::min(ImGui::GetWindowSize().x,ImGui::GetWindowSize().y)*0.35*globe_zoom_;
    float r=cell.radius_km/EARTH_RADIUS_KM*R;
    float p=0.9f+0.1f*std::sin(cell.pulse_phase);
    
    dl->AddCircleFilled(c,r*p,Colors::CellFill);
    dl->AddCircle(c,r,Colors::CellBorder,0,1.0f);
}

void NTN_MapVisualizer::drawUEs() {
    for(auto& ue:ues_){
        if(!ue.is_connected) continue;
        ue.animation_phase+=0.05f;
        if(map_mode_==MapMode::GLOBE_3D) drawUEOnGlobe(ue);
        else drawUEOnMap(ue);
    }
}

void NTN_MapVisualizer::drawUEOnMap(const UserEquipment& ue) {
    ImDrawList* dl=ImGui::GetWindowDrawList();
    ImVec2 pos=geoToScreen2D(ue.latitude, ue.longitude);
    ImU32 col=Colors::UEColor(ue.id);
    
    float g=0.6f+0.4f*std::sin(ue.animation_phase);
    dl->AddImage((ImTextureID)(intptr_t)glow_texture_id_,
        ImVec2(pos.x-5*g,pos.y-5*g),ImVec2(pos.x+5*g,pos.y+5*g),
        ImVec2(0,0),ImVec2(1,1),IM_COL32(255,255,255,(int)(30*g)));
    dl->AddCircleFilled(pos,2.5f,col);
    dl->AddCircle(pos,2.5f,IM_COL32(255,255,255,100),0,1.0f);
}

void NTN_MapVisualizer::drawUEOnGlobe(const UserEquipment& ue) {
    if(!isOnVisibleSide(ue.latitude, ue.longitude)) return;
    
    ImDrawList* dl=ImGui::GetWindowDrawList();
    ImVec2 pos=geoToScreen3D(ue.latitude, ue.longitude);
    ImU32 col=Colors::UEColor(ue.id);
    
    dl->AddCircleFilled(pos,2.5f,col);
    dl->AddCircle(pos,2.5f,IM_COL32(255,255,255,100),0,1.0f);
}
void NTN_MapVisualizer::drawHUD() {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 wp = ImGui::GetWindowPos(), ws = ImGui::GetWindowSize();
    
    float pw = 280, ph = 140;
    // Правый нижний угол с отступом 15 пикселей
    float px = wp.x + ws.x - pw - 15;
    float py = wp.y + ws.y - ph - 45;  // -45 чтобы не перекрывать статус-бар
    
    dl->AddRectFilled(ImVec2(px, py), ImVec2(px + pw, py + ph), Colors::HUDBg, 10);
    dl->AddRect(ImVec2(px, py), ImVec2(px + pw, py + ph), Colors::HUDBorder, 10, 0, 1.5f);
    dl->AddLine(ImVec2(px + 10, py + 2), ImVec2(px + pw - 10, py + 2), IM_COL32(100, 180, 255, 100), 2);
    
    dl->AddText(ImVec2(px + 15, py + 12), Colors::HUDTitle, "5G NTN Simulator");
    dl->AddLine(ImVec2(px + 15, py + 32), ImVec2(px + pw - 15, py + 32), IM_COL32(40, 60, 90, 80), 1);
    
    char b[128];
    snprintf(b, sizeof(b), "Time: %.1fs | Speed: %.1fx", sim_time_, sim_speed_);
    dl->AddText(ImVec2(px + 15, py + 40), Colors::HUDText, b);
    
    snprintf(b, sizeof(b), "%s mode", map_mode_ == MapMode::GLOBE_3D ? "Globe" : "Flat Map");
    dl->AddText(ImVec2(px + 15, py + 58), Colors::HUDDim, b);
    
    snprintf(b, sizeof(b), "Sats: %zu | UEs: %zu", satellites_.size(), ues_.size());
    dl->AddText(ImVec2(px + 15, py + 76), Colors::HUDAccent, b);
    
    // Кнопки переключения сетки
    float btn_y = py + 100;
    float btn_w = 80, btn_h = 24;
    float gap = 8;
    
    // Кнопка Grid
    ImVec2 grid_btn_pos(px + 10, btn_y);
    ImVec2 grid_btn_size(btn_w, btn_h);
    bool grid_hover = ImGui::IsMouseHoveringRect(grid_btn_pos, 
        ImVec2(grid_btn_pos.x + grid_btn_size.x, grid_btn_pos.y + grid_btn_size.y));
    
    ImU32 grid_bg = is_grid_enabled_ ? IM_COL32(60, 120, 200, 200) : IM_COL32(40, 50, 70, 150);
    if (grid_hover) grid_bg = is_grid_enabled_ ? IM_COL32(80, 140, 220, 220) : IM_COL32(60, 70, 90, 180);
    
    dl->AddRectFilled(grid_btn_pos, 
        ImVec2(grid_btn_pos.x + grid_btn_size.x, grid_btn_pos.y + grid_btn_size.y), 
        grid_bg, 5);
    dl->AddRect(grid_btn_pos, 
        ImVec2(grid_btn_pos.x + grid_btn_size.x, grid_btn_pos.y + grid_btn_size.y), 
        Colors::HUDBorder, 5);
    dl->AddText(ImVec2(grid_btn_pos.x + 12, grid_btn_pos.y + 4), 
        is_grid_enabled_ ? Colors::HUDText : Colors::HUDDim, "Grid");
    
    if (grid_hover && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        is_grid_enabled_ = !is_grid_enabled_;
    }
    
    // Кнопка Tropics
    ImVec2 trop_btn_pos(px + 10 + btn_w + gap, btn_y);
    ImVec2 trop_btn_size(btn_w, btn_h);
    bool trop_hover = ImGui::IsMouseHoveringRect(trop_btn_pos, 
        ImVec2(trop_btn_pos.x + trop_btn_size.x, trop_btn_pos.y + trop_btn_size.y));
    
    ImU32 trop_bg = is_tropics_enabled_ ? IM_COL32(200, 140, 40, 200) : IM_COL32(40, 50, 70, 150);
    if (trop_hover) trop_bg = is_tropics_enabled_ ? IM_COL32(220, 160, 60, 220) : IM_COL32(60, 70, 90, 180);
    
    dl->AddRectFilled(trop_btn_pos, 
        ImVec2(trop_btn_pos.x + trop_btn_size.x, trop_btn_pos.y + trop_btn_size.y), 
        trop_bg, 5);
    dl->AddRect(trop_btn_pos, 
        ImVec2(trop_btn_pos.x + trop_btn_size.x, trop_btn_pos.y + trop_btn_size.y), 
        Colors::HUDBorder, 5);
    dl->AddText(ImVec2(trop_btn_pos.x + 8, trop_btn_pos.y + 4), 
        is_tropics_enabled_ ? Colors::HUDText : Colors::HUDDim, "Tropics");
    
    if (trop_hover && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        is_tropics_enabled_ = !is_tropics_enabled_;
    }
    
    // Кнопка Labels
    ImVec2 lbl_btn_pos(px + 10 + (btn_w + gap) * 2, btn_y);
    ImVec2 lbl_btn_size(btn_w, btn_h);
    bool lbl_hover = ImGui::IsMouseHoveringRect(lbl_btn_pos, 
        ImVec2(lbl_btn_pos.x + lbl_btn_size.x, lbl_btn_pos.y + lbl_btn_size.y));
    
    ImU32 lbl_bg = is_labels_enabled_ ? IM_COL32(60, 180, 120, 200) : IM_COL32(40, 50, 70, 150);
    if (lbl_hover) lbl_bg = is_labels_enabled_ ? IM_COL32(80, 200, 140, 220) : IM_COL32(60, 70, 90, 180);
    
    dl->AddRectFilled(lbl_btn_pos, 
        ImVec2(lbl_btn_pos.x + lbl_btn_size.x, lbl_btn_pos.y + lbl_btn_size.y), 
        lbl_bg, 5);
    dl->AddRect(lbl_btn_pos, 
        ImVec2(lbl_btn_pos.x + lbl_btn_size.x, lbl_btn_pos.y + lbl_btn_size.y), 
        Colors::HUDBorder, 5);
    dl->AddText(ImVec2(lbl_btn_pos.x + 10, lbl_btn_pos.y + 4), 
        is_labels_enabled_ ? Colors::HUDText : Colors::HUDDim, "Labels");
    
    if (lbl_hover && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        is_labels_enabled_ = !is_labels_enabled_;
    }
}
void NTN_MapVisualizer::drawStatusBar() {
    ImDrawList* dl=ImGui::GetWindowDrawList();
    ImVec2 wp=ImGui::GetWindowPos(), ws=ImGui::GetWindowSize();
    float bh=28, by=wp.y+ws.y-bh;
    
    dl->AddRectFilled(ImVec2(wp.x,by),ImVec2(wp.x+ws.x,by+bh),IM_COL32(10,14,24,240));
    dl->AddLine(ImVec2(wp.x,by),ImVec2(wp.x+ws.x,by),IM_COL32(50,70,100,100),1.5f);
    
    char s[256];
    snprintf(s,sizeof(s),"  %s  |  Sats: %zu  |  UEs: %zu  |  Time: %.0fs",
        is_paused_?"PAUSED":"RUNNING", satellites_.size(), ues_.size(), sim_time_);
    dl->AddText(ImVec2(wp.x+10,by+6),Colors::HUDDim,s);
}

void NTN_MapVisualizer::drawModeSwitch() {
    ImDrawList* dl=ImGui::GetWindowDrawList();
    ImVec2 wp=ImGui::GetWindowPos(), ws=ImGui::GetWindowSize();
    
    float bw=160, bh=36, bx=wp.x+ws.x-bw-20, by=wp.y+20;
    
    dl->AddRectFilled(ImVec2(bx,by),ImVec2(bx+bw,by+bh),Colors::HUDBg,8);
    dl->AddRect(ImVec2(bx,by),ImVec2(bx+bw,by+bh),Colors::HUDBorder,8);
    
    // Кнопка Flat
    ImVec2 flat_pos(bx+4, by+3), flat_size(bw/2-6, bh-6);
    bool is_flat = (map_mode_ == MapMode::FLAT_2D);
    dl->AddRectFilled(flat_pos, ImVec2(flat_pos.x+flat_size.x, flat_pos.y+flat_size.y),
        is_flat?IM_COL32(60,100,180,180):IM_COL32(30,40,60,100), 6);
    dl->AddText(ImVec2(flat_pos.x+10, flat_pos.y+7),
        is_flat?Colors::HUDText:Colors::HUDDim, "Flat 2D");
    
    // Кнопка Globe
    ImVec2 globe_pos(bx+bw/2+2, by+3), globe_size(bw/2-6, bh-6);
    bool is_globe = (map_mode_ == MapMode::GLOBE_3D);
    dl->AddRectFilled(globe_pos, ImVec2(globe_pos.x+globe_size.x, globe_pos.y+globe_size.y),
        is_globe?IM_COL32(60,100,180,180):IM_COL32(30,40,60,100), 6);
    dl->AddText(ImVec2(globe_pos.x+8, globe_pos.y+7),
        is_globe?Colors::HUDText:Colors::HUDDim, "Globe 3D");
    
    // Обработка кликов
    if(ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
        ImVec2 m=ImGui::GetMousePos();
        if(m.x>=flat_pos.x&&m.x<=flat_pos.x+flat_size.x&&m.y>=flat_pos.y&&m.y<=flat_pos.y+flat_size.y)
            map_mode_=MapMode::FLAT_2D;
        if(m.x>=globe_pos.x&&m.x<=globe_pos.x+globe_size.x&&m.y>=globe_pos.y&&m.y<=globe_pos.y+globe_size.y)
            map_mode_=MapMode::GLOBE_3D;
    }
}

void NTN_MapVisualizer::handleScrollZoom() {
    if(!ImGui::IsWindowHovered()) return;
    ImGuiIO& io=ImGui::GetIO();
    
    if(io.MouseWheel!=0){
        ImVec2 m=ImGui::GetMousePos();
        ImVec2 ws=ImGui::GetWindowSize(), wp=ImGui::GetWindowPos();
        double cx=wp.x+ws.x*0.5, cy=wp.y+ws.y*0.5;
        double oz=target_zoom_;
        target_zoom_*=(io.MouseWheel>0)?1.12:0.88;
        target_zoom_=std::max(0.05,std::min(30.0,target_zoom_));
        double r=target_zoom_/oz;
        target_pan_.x=m.x-r*(m.x-cx-target_pan_.x)-cx;
        target_pan_.y=m.y-r*(m.y-cy-target_pan_.y)-cy;
    }
    if(ImGui::IsMouseDragging(ImGuiMouseButton_Right)){
        ImVec2 d=ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);
        target_pan_.x+=d.x; target_pan_.y+=d.y;
        ImGui::ResetMouseDragDelta(ImGuiMouseButton_Right);
    }
}

void NTN_MapVisualizer::handleGlobeRotation() {
    if(!ImGui::IsWindowHovered()) return;
    ImGuiIO& io=ImGui::GetIO();
    
    if(io.MouseWheel!=0){
        target_globe_zoom_*=(io.MouseWheel>0)?1.12:0.88;
        target_globe_zoom_=std::max(0.3,std::min(5.0,target_globe_zoom_));
    }
    if(ImGui::IsMouseDragging(ImGuiMouseButton_Right)){
        ImVec2 d=ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);
        target_globe_rot_x_-=d.x*0.3;
        target_globe_rot_y_+=d.y*0.3;
        target_globe_rot_y_=std::max(-85.0,std::min(85.0,target_globe_rot_y_));
        ImGui::ResetMouseDragDelta(ImGuiMouseButton_Right);
    }
}

void NTN_MapVisualizer::updateSimulation(double delta_time) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if(is_paused_) return;
    sim_time_+=delta_time*sim_speed_;
    
    for(auto& sat:satellites_){
        double ma=sat.mean_anomaly_0+sat.mean_motion*sim_time_;
        double lat=std::asin(std::sin(sat.inclination)*std::sin(ma));
        double lon=sat.raan+std::atan2(std::cos(sat.inclination)*std::sin(ma),std::cos(ma));
        sat.latitude=RAD2DEG(lat); sat.longitude=RAD2DEG(lon);
        while(sat.longitude>180)sat.longitude-=360;
        while(sat.longitude<-180)sat.longitude+=360;
        for(auto& c:sat.cells){
            c.center_lat=sat.latitude+(c.id%3-1)*1.5;
            c.center_lon=sat.longitude+(c.id%2)*1.2;
        }
    }
    for(auto& ue:ues_){
        double min_d=1e9; int best=ue.serving_cell_id;
        for(auto& s:satellites_) for(auto& c:s.cells){
            double d=std::hypot(ue.latitude-c.center_lat,ue.longitude-c.center_lon);
            if(d<min_d){min_d=d; best=c.id;}
        }
        ue.serving_cell_id=best;
    }
    for(auto& s:satellites_){s.total_ue_count=0; for(auto& c:s.cells)s.total_ue_count+=c.ue_list.size();}
}

void show_map_window() {
    auto& viz=NTN_MapVisualizer::getInstance();
    static bool init=false;
    if(!init){viz.initialize(); init=true;}
    static auto last=std::chrono::steady_clock::now();
    auto now=std::chrono::steady_clock::now();
    double dt=std::chrono::duration<double>(now-last).count();
    last=now; if(dt>0.1)dt=0.016;
    viz.updateSimulation(dt);
    viz.render();
}