#include "ntn_map_visualizer.h"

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