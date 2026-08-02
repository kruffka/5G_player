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

bool NTN_MapVisualizer::isPointInH3Cell(const ImVec2& point, const H3CellInfo& cell) {
    // Проверяем, находится ли точка внутри полигона (ячейки)
    std::vector<ImVec2> screen_vertices;
    
    for (const auto& v : cell.vertices) {
        ImVec2 screen_pos;
        if (map_mode_ == MapMode::GLOBE_3D) {
            screen_pos = geoToScreen3D(v.first, v.second);
        } else {
            screen_pos = geoToScreen2D(v.first, v.second);
        }
        screen_vertices.push_back(screen_pos);
    }
    
    if (screen_vertices.size() < 3) return false;
    
    // Алгоритм проверки точки в полигоне (Ray casting)
    bool inside = false;
    int n = screen_vertices.size();
    
    for (int i = 0, j = n - 1; i < n; j = i++) {
        const ImVec2& vi = screen_vertices[i];
        const ImVec2& vj = screen_vertices[j];
        
        bool intersect = ((vi.y > point.y) != (vj.y > point.y)) &&
                         (point.x < (vj.x - vi.x) * (point.y - vi.y) / (vj.y - vi.y) + vi.x);
        if (intersect) inside = !inside;
    }
    
    return inside;
}

double haversineDistance(double lat1, double lon1, double lat2, double lon2) {
    double dlat = lat2 - lat1;
    double dlng = lon2 - lon1;
    double a = sin(dlat/2) * sin(dlat/2) +
               cos(lat1) * cos(lat2) *
               sin(dlng/2) * sin(dlng/2);
    return 2 * atan2(sqrt(a), sqrt(1-a));
}

void NTN_MapVisualizer::generateH3CellsForSatellite(Satellite_gNB& sat) {
    if (!show_h3_grid_) return;
    
    sat.h3_cells.clear();
    sat.served_h3_cells.clear();
    sat.h3_loads.clear();
    
    // Радиус покрытия спутника (в градусах)
    double coverage_radius = 40.0; // ~4000 км
    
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
    
    // Получаем максимальное количество ячеек в радиусе
    int64_t max_cells = 0;
    if (H3_EXPORT(maxGridDiskSize)(k, &max_cells) != 0) {
        return;
    }
    
    if (max_cells <= 0) return;
    
    // Получаем все ячейки в радиусе
    std::vector<H3Index> cells(max_cells);
    H3_EXPORT(gridDisk)(center_cell, k, cells.data());
    
    // Фильтруем ячейки по расстоянию от спутника и определяем обслуживаемые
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
            
            // Проверяем, находится ли ячейка в зоне покрытия
            if (dist_deg <= coverage_radius) {
                sat.h3_cells.push_back(cells[i]);
                
                // Определяем нагрузку для ячейки (для всех ячеек в зоне)
                double dist_factor = 1.0 - dist_deg / coverage_radius;
                float load = 0.2f + 0.8f * dist_factor * 
                            (0.5f + 0.5f * std::sin(lat_deg * 0.1 + lon_deg * 0.05 + sim_time_));
                sat.h3_loads.push_back(load);
            }
        }
    }
    
    // Определяем обслуживаемые ячейки (те, которые ближе всего к спутнику)
    // Сортируем ячейки по расстоянию до спутника
    struct CellDist {
        H3Index index;
        double distance;
        double load;
    };
    
    std::vector<CellDist> sorted_cells;
    for (size_t i = 0; i < sat.h3_cells.size(); i++) {
        LatLng cell_center;
        if (H3_EXPORT(cellToLatLng)(sat.h3_cells[i], &cell_center) == 0) {
            double dist = haversineDistance(center.lat, center.lng, 
                                           cell_center.lat, cell_center.lng);
            sorted_cells.push_back({sat.h3_cells[i], dist, sat.h3_loads[i]});
        }
    }
    
    // Сортируем по расстоянию
    std::sort(sorted_cells.begin(), sorted_cells.end(),
              [](const CellDist& a, const CellDist& b) {
                  return a.distance < b.distance;
              });
    
    // Берем первые max_served_cells ячеек как обслуживаемые
    int num_served = std::min((int)sorted_cells.size(), sat.max_served_cells);
    for (int i = 0; i < num_served; i++) {
        sat.served_h3_cells.push_back(sorted_cells[i].index);
    }
}

void NTN_MapVisualizer::updateH3Grid() {
    if (!show_h3_grid_) return;
    
    // Генерируем ячейки для всех спутников
    for (auto& sat : satellites_) {
        generateH3CellsForSatellite(sat);
    }
    
    // Обновляем глобальный список H3 ячеек
    h3_cells_.clear();
    for (auto& sat : satellites_) {
        // Добавляем все ячейки в зоне покрытия
        for (size_t i = 0; i < sat.h3_cells.size(); i++) {
            H3CellInfo info;
            info.index = sat.h3_cells[i];
            info.satellite_id = sat.id;
            info.load = (float)sat.h3_loads[i];
            info.resolution = h3_resolution_;
            info.is_active = true;
            
            // Проверяем, обслуживается ли эта ячейка
            bool is_served = false;
            for (const auto& served_cell : sat.served_h3_cells) {
                if (served_cell == info.index) {
                    is_served = true;
                    break;
                }
            }
            info.is_active = is_served;
            
            LatLng center_ll;
            H3_EXPORT(cellToLatLng)(info.index, &center_ll);
            info.center_lat = RAD2DEG(center_ll.lat);
            info.center_lon = RAD2DEG(center_ll.lng);
            
            getH3CellVertices(info.index, info.vertices);
            
            h3_cells_.push_back(info);
        }
    }
    
    need_h3_update_ = false;
}

ImU32 NTN_MapVisualizer::getH3CellColor(float load) const {
    int r = (int)(100 + 155 * load);
    int g = (int)(200 - 150 * load);
    int b = (int)(100 - 80 * load);
    return IM_COL32(r, g, b, 180);
}

void NTN_MapVisualizer::drawH3CellOnMap(const H3CellInfo& cell, bool is_served) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    std::vector<ImVec2> screen_vertices;
    
    for (const auto& v : cell.vertices) {
        screen_vertices.push_back(geoToScreen2D(v.first, v.second));
    }
    
    if (screen_vertices.size() < 3) return;
    
    ImU32 fill_color;
    ImU32 border_color;
    
    if (is_served) {
        // Обслуживаемая ячейка - яркая, цвет зависит от нагрузки
        fill_color = getH3CellColor(cell.load);
        border_color = IM_COL32(255, 255, 255, 200);
    } else {
        // Необслуживаемая ячейка - бледная, полупрозрачная
        fill_color = IM_COL32(40, 40, 60, 60);
        border_color = IM_COL32(60, 60, 80, 80);
    }
    
    dl->AddConvexPolyFilled(screen_vertices.data(), screen_vertices.size(), fill_color);
    dl->AddPolyline(screen_vertices.data(), screen_vertices.size(), border_color, ImDrawFlags_Closed, 
                    is_served ? 1.5f : 0.5f);
    
    // Для обслуживаемых ячеек показываем нагрузку
    if (is_served && zoom_level_ > 0.5f) {
        ImVec2 center = geoToScreen2D(cell.center_lat, cell.center_lon);
        char buf[16];
        snprintf(buf, sizeof(buf), "%.0f%%", cell.load * 100);
        dl->AddText(ImVec2(center.x - 12, center.y - 6), IM_COL32(255, 255, 255, 220), buf);
    }
}

void NTN_MapVisualizer::drawH3CellOnGlobe(const H3CellInfo& cell, bool is_served) {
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
    
    ImU32 fill_color;
    ImU32 border_color;
    
    if (is_served) {
        fill_color = getH3CellColor(cell.load);
        border_color = IM_COL32(255, 255, 255, 200);
    } else {
        fill_color = IM_COL32(40, 40, 60, 60);
        border_color = IM_COL32(60, 60, 80, 80);
    }
    
    dl->AddConvexPolyFilled(screen_vertices.data(), screen_vertices.size(), fill_color);
    dl->AddPolyline(screen_vertices.data(), screen_vertices.size(), border_color, ImDrawFlags_Closed, 
                    is_served ? 1.5f : 0.5f);
    
    if (is_served && globe_zoom_ > 0.5f) {
        ImVec2 center = geoToScreen3D(cell.center_lat, cell.center_lon);
        char buf[16];
        snprintf(buf, sizeof(buf), "%.0f%%", cell.load * 100);
        dl->AddText(ImVec2(center.x - 12, center.y - 6), IM_COL32(255, 255, 255, 220), buf);
    }
}

void NTN_MapVisualizer::drawH3CellHighlighted(const H3CellInfo& cell, bool is_served) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    std::vector<ImVec2> screen_vertices;
    
    for (const auto& v : cell.vertices) {
        if (map_mode_ == MapMode::GLOBE_3D) {
            if (!isOnVisibleSide(v.first, v.second)) return;
            screen_vertices.push_back(geoToScreen3D(v.first, v.second));
        } else {
            screen_vertices.push_back(geoToScreen2D(v.first, v.second));
        }
    }
    
    if (screen_vertices.size() < 3) return;
    
    // Яркая подсветка при наведении
    ImU32 fill_color;
    ImU32 border_color;
    
    if (is_served) {
        fill_color = getH3CellColor(cell.load);
        // Увеличиваем яркость
        fill_color = IM_COL32(
            std::min(255, (int)((fill_color >> 0) & 0xFF) + 60),
            std::min(255, (int)((fill_color >> 8) & 0xFF) + 60),
            std::min(255, (int)((fill_color >> 16) & 0xFF) + 60),
            220
        );
        border_color = IM_COL32(255, 255, 100, 255);
    } else {
        fill_color = IM_COL32(80, 80, 120, 150);
        border_color = IM_COL32(200, 200, 255, 200);
    }
    
    dl->AddConvexPolyFilled(screen_vertices.data(), screen_vertices.size(), fill_color);
    dl->AddPolyline(screen_vertices.data(), screen_vertices.size(), border_color, ImDrawFlags_Closed, 2.5f);
    
    // Добавляем пульсирующую анимацию
    float pulse = 0.7f + 0.3f * std::sin(sim_time_ * 4.0f);
    dl->AddPolyline(screen_vertices.data(), screen_vertices.size(), 
                   IM_COL32(255, 255, 255, (int)(50 * pulse)), 
                   ImDrawFlags_Closed, 1.0f);
}

void NTN_MapVisualizer::drawH3Tooltip() {
    if (!hovered_h3_cell_.is_hovered) return;
    
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 mouse_pos = hovered_h3_cell_.screen_pos;
    
    // Подготавливаем информацию
    char buffer[512];
    char h3_str[17];
    
    // Конвертируем H3Index в строку
    snprintf(h3_str, sizeof(h3_str), "%llx", (unsigned long long)hovered_h3_cell_.index);
    
    // Форматируем информацию
    int line_count = 0;
    if (hovered_h3_cell_.is_served) {
        snprintf(buffer, sizeof(buffer), 
                "H3 Index: %s\n"
                "Resolution: %d\n"
                "Center: %.4f°, %.4f°\n"
                "Satellite: gNB-%d\n"
                "Status: SERVED\n"
                "Load: %.1f%%",
                h3_str,
                hovered_h3_cell_.resolution,
                hovered_h3_cell_.center_lat,
                hovered_h3_cell_.center_lon,
                hovered_h3_cell_.satellite_id,
                hovered_h3_cell_.load * 100.0f);
        line_count = 6;
    } else {
        snprintf(buffer, sizeof(buffer), 
                "H3 Index: %s\n"
                "Resolution: %d\n"
                "Center: %.4f°, %.4f°\n"
                "Satellite: gNB-%d\n"
                "Status: NOT SERVED",
                h3_str,
                hovered_h3_cell_.resolution,
                hovered_h3_cell_.center_lat,
                hovered_h3_cell_.center_lon,
                hovered_h3_cell_.satellite_id);
        line_count = 5;
    }
    
    // Разбиваем на строки для отображения
    std::vector<std::string> lines;
    std::string str(buffer);
    size_t pos = 0;
    while ((pos = str.find('\n')) != std::string::npos) {
        lines.push_back(str.substr(0, pos));
        str.erase(0, pos + 1);
    }
    if (!str.empty()) lines.push_back(str);
    
    // Вычисляем размеры тултипа
    float padding = 10.0f;
    float line_height = 18.0f;
    float text_width = 0.0f;
    
    ImGuiIO& io = ImGui::GetIO();
    for (const auto& line : lines) {
        float w = io.Fonts->Fonts[0]->CalcTextSizeA(14.0f, FLT_MAX, 0.0f, line.c_str()).x;
        text_width = std::max(text_width, w);
    }
    
    float tooltip_width = text_width + padding * 2;
    float tooltip_height = lines.size() * line_height + padding * 2;
    
    // Позиция тултипа (смещаем вправо-вниз, чтобы не перекрывать курсор)
    ImVec2 tooltip_pos = ImVec2(mouse_pos.x + 15, mouse_pos.y + 15);
    
    // Корректируем, чтобы тултип не выходил за экран
    ImVec2 ws = ImGui::GetWindowSize();
    ImVec2 wp = ImGui::GetWindowPos();
    if (tooltip_pos.x + tooltip_width > wp.x + ws.x) {
        tooltip_pos.x = mouse_pos.x - tooltip_width - 15;
    }
    if (tooltip_pos.y + tooltip_height > wp.y + ws.y) {
        tooltip_pos.y = mouse_pos.y - tooltip_height - 15;
    }
    
    // Рисуем фон тултипа
    dl->AddRectFilled(
        ImVec2(tooltip_pos.x - padding, tooltip_pos.y - padding),
        ImVec2(tooltip_pos.x + tooltip_width, tooltip_pos.y + tooltip_height),
        IM_COL32(10, 14, 28, 240),
        8.0f
    );
    dl->AddRect(
        ImVec2(tooltip_pos.x - padding, tooltip_pos.y - padding),
        ImVec2(tooltip_pos.x + tooltip_width, tooltip_pos.y + tooltip_height),
        IM_COL32(60, 100, 180, 200),
        8.0f, 0, 1.5f
    );
    
    // Рисуем каждую строку
    for (size_t i = 0; i < lines.size(); i++) {
        ImVec2 text_pos(tooltip_pos.x, tooltip_pos.y + i * line_height);
        
        // Определяем цвет для разных типов строк
        ImU32 color = IM_COL32(200, 210, 230, 255);
        
        if (i == 0) {
            // Заголовок (H3 Index) - ярче
            color = IM_COL32(120, 200, 255, 255);
        } else if (lines[i].find("Status: SERVED") != std::string::npos) {
            color = IM_COL32(100, 255, 100, 255);
        } else if (lines[i].find("Status: NOT SERVED") != std::string::npos) {
            color = IM_COL32(200, 200, 200, 150);
        } else if (lines[i].find("Load:") != std::string::npos) {
            // Парсим нагрузку для цвета
            float load = hovered_h3_cell_.load;
            int r = (int)(100 + 155 * load);
            int g = (int)(200 - 150 * load);
            int b = (int)(100 - 80 * load);
            color = IM_COL32(r, g, b, 255);
        }
        
        dl->AddText(text_pos, color, lines[i].c_str());
    }
}
std::string NTN_MapVisualizer::formatH3Index(H3Index index) {
    char buffer[17];
    snprintf(buffer, sizeof(buffer), "%016llx", (unsigned long long)index);
    
    // Форматируем с разделителями для читаемости
    std::string result;
    result.reserve(20);
    for (int i = 0; i < 16; i++) {
        if (i > 0 && i % 4 == 0) result += ' ';
        result += buffer[i];
    }
    return result;
}

void NTN_MapVisualizer::drawH3Grid() {
    if (!show_h3_grid_) return;
    
    h3_update_timer_ += 0.016;
    if (h3_update_timer_ > H3_UPDATE_INTERVAL || need_h3_update_) {
        updateH3Grid();
        h3_update_timer_ = 0.0;
        need_h3_update_ = false;
    }
    
    // Сбрасываем состояние наведения
    hovered_h3_cell_.is_hovered = false;
    
    // Получаем позицию мыши
    ImVec2 mouse_pos = ImGui::GetMousePos();
    bool is_window_hovered = ImGui::IsWindowHovered();
    
    // Сначала рисуем все ячейки и проверяем наведение
    for (const auto& cell : h3_cells_) {
        bool is_served = cell.is_active;
        
        // Проверяем наведение мыши (только если окно активно)
        if (is_window_hovered && isPointInH3Cell(mouse_pos, cell)) {
            hovered_h3_cell_.is_hovered = true;
            hovered_h3_cell_.index = cell.index;
            hovered_h3_cell_.center_lat = cell.center_lat;
            hovered_h3_cell_.center_lon = cell.center_lon;
            hovered_h3_cell_.load = cell.load;
            hovered_h3_cell_.satellite_id = cell.satellite_id;
            hovered_h3_cell_.is_served = is_served;
            hovered_h3_cell_.resolution = cell.resolution;
            hovered_h3_cell_.vertices = cell.vertices;
            hovered_h3_cell_.screen_pos = mouse_pos;
            
            // Рисуем подсвеченную ячейку поверх всех
            drawH3CellHighlighted(cell, is_served);
        } else {
            drawH3Cell(cell, is_served);
        }
    }
    
    // Рисуем тултип с информацией, если есть наведение
    if (hovered_h3_cell_.is_hovered) {
        drawH3Tooltip();
    }
}
void NTN_MapVisualizer::drawH3Cell(const H3CellInfo& cell, bool is_served) {
    if (map_mode_ == MapMode::GLOBE_3D) {
        drawH3CellOnGlobe(cell, is_served);
    } else {
        drawH3CellOnMap(cell, is_served);
    }
}

void NTN_MapVisualizer::setServedCells(int sat_id, const std::vector<H3Index>& cells) {
    for (auto& sat : satellites_) {
        if (sat.id == sat_id) {
            sat.served_h3_cells = cells;
            need_h3_update_ = true;
            break;
        }
    }
}