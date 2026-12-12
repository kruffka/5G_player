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

// Азимут (bearing) от точки 1 к точке 2 в градусах [0..360). Координаты в градусах.
static double bearingDeg(double lat1, double lon1, double lat2, double lon2) {
    double lat1r = DEG2RAD(lat1), lon1r = DEG2RAD(lon1);
    double lat2r = DEG2RAD(lat2), lon2r = DEG2RAD(lon2);
    double dLon = lon2r - lon1r;
    double y = sin(dLon) * cos(lat2r);
    double x = cos(lat1r) * sin(lat2r) -
               sin(lat1r) * cos(lat2r) * cos(dLon);
    double brg = RAD2DEG(atan2(y, x));
    if (brg < 0) brg += 360.0;
    return brg;
}

// Связывает лучи gNB (= Satellite_gNB::num_beams) с обслуживаемыми H3-сотами.
// Лучи вращаются каждые beam_duration_slots слотов — соты "бегают" вместе с ними.
// Если в конфиге задан beam_cells (сота -> луч + время обслуживания), используется он,
// иначе - секторная разбивка по азимуту внутри footprint.
static void assignBeamCellsToSatellite(Satellite_gNB& sat, double sim_time, int h3_res) {
    sat.served_h3_cells.clear();
    sat.h3_beam_indices.assign(sat.h3_cells.size(), -1);
    sat.h3_lit.assign(sat.h3_cells.size(), 0);
    sat.h3_lit_ul.assign(sat.h3_cells.size(), 0);
    if (sat.h3_service_times.size() != sat.h3_cells.size())
        sat.h3_service_times.assign(sat.h3_cells.size(), -1.0);

    const size_t ncells = sat.h3_cells.size();
    if (sat.num_beams <= 1 || ncells == 0)
        return;

    // Текущий период луча (лучи переключаются каждые beam_duration_slots)
    double period_len_s = 0.25; // fallback: 250 мс
    if (sat.beam_duration_slots > 0 && sat.slot_duration_s > 0.0)
        period_len_s = sat.beam_duration_slots * sat.slot_duration_s;
    const long period = (period_len_s > 0.0) ? (long)(sim_time / period_len_s) : 0;

    if (!sat.beam_cells.empty()) {
        // 1) Все обслуживаемые соты из расписания (пул beam_cells) — показываем.
        // 2) Из них одну на луч — освещаемую ПРЯМО СЕЙЧАС (ротация по периоду).
        auto resolve = [&](const Satellite_gNB::BeamCellCfg &cfg, int b,
                           bool avoid_assigned) -> int {
            LatLng ll;
            ll.lat = DEG2RAD(cfg.lat);
            ll.lng = DEG2RAD(cfg.lon);
            H3Index cell = 0;
            if (H3_EXPORT(latLngToCell)(&ll, h3_res, &cell) != 0 || cell == 0)
                return -1;
            for (size_t i = 0; i < ncells; i++)
                if (sat.h3_cells[i] == cell)
                    return (int)i;
            const double step = 360.0 / sat.num_beams;
            const double target_bearing = b * step;
            int best = -1;
            double best_err = 1e9;
            for (size_t i = 0; i < ncells; i++) {
                if (avoid_assigned && sat.h3_beam_indices[i] >= 0)
                    continue;
                LatLng cl;
                if (H3_EXPORT(cellToLatLng)(sat.h3_cells[i], &cl) != 0)
                    continue;
                const double brg = bearingDeg(sat.latitude, sat.longitude,
                                              RAD2DEG(cl.lat), RAD2DEG(cl.lng));
                double err = fabs(brg - target_bearing);
                if (err > 180.0) err = 360.0 - err;
                if (err < best_err) { best_err = err; best = (int)i; }
            }
            return best;
        };

        std::vector<int> ci2cell(sat.beam_cells.size(), -1);
        for (size_t ci = 0; ci < sat.beam_cells.size(); ci++) {
            const auto &cfg = sat.beam_cells[ci];
            const int b = (cfg.beam >= 0 && cfg.beam < sat.num_beams) ? cfg.beam : 0;
            const int best = resolve(cfg, b, true);
            ci2cell[ci] = best;
            if (best >= 0 && sat.h3_beam_indices[best] < 0) {
                sat.h3_beam_indices[best] = b;
                sat.h3_service_times[best] = cfg.time_s;
                sat.served_h3_cells.push_back(sat.h3_cells[best]);
            }
        }

        // FDD: DL-луч и UL-луч освещают соты по СВОИМ расписаниям обхода.
        // Индекс соты в фазе — позиция в beam_cells (ci2cell уже построен).
        auto lit_from_schedule = [&](const std::vector<Satellite_gNB::BeamPhase>& sched,
                                     int period_slots, std::vector<uint8_t>& lit) {
            lit.assign(ncells, 0);
            if (sched.empty() || period_slots <= 0 || sat.slot_duration_s <= 0.0)
                return;
            const long abs_slot = (long)(sim_time / sat.slot_duration_s);
            int s = (int)(abs_slot % (long)period_slots);
            int p = 0;
            while (p < (int)sched.size() && s >= sched[p].slots) {
                s -= sched[p].slots;
                p++;
            }
            if (p >= (int)sched.size())
                p = (int)sched.size() - 1;
            for (int b = 0; b < sat.num_beams && b < 8; b++) {
                const int c = sched[p].cells[b];
                if (c < 0 || c >= (int)ci2cell.size())
                    continue;
                const int best = ci2cell[c];
                if (best >= 0 && best < (int)lit.size())
                    lit[best] = (uint8_t)(b + 1);  /* beam+1: кто светит */
            }
        };
        lit_from_schedule(sat.dl_schedule, sat.dl_period_slots, sat.h3_lit);
        lit_from_schedule(sat.ul_schedule, sat.ul_period_slots, sat.h3_lit_ul);
        return;
    }

    // Fallback: секторная разбивка по азимуту с ротацией вместе с лучами
    const double center_lat = sat.latitude;
    const double center_lon = sat.longitude;
    const double step = 360.0 / sat.num_beams;

    for (int b = 0; b < sat.num_beams; b++) {
        // Луч b в периоде period обслуживает сектор (b + period*shift)
        const double target_bearing = fmod((b + period) * step, 360.0);
        int best = -1;
        double best_error = 1e9;

        for (size_t i = 0; i < ncells; i++) {
            // Соту уже закрепили за другим лучом — пропускаем
            if (sat.h3_beam_indices[i] >= 0) continue;

            LatLng ll;
            if (H3_EXPORT(cellToLatLng)(sat.h3_cells[i], &ll) != 0) continue;
            double lat_deg = RAD2DEG(ll.lat);
            double lon_deg = RAD2DEG(ll.lng);

            // Угловая ошибка относительно целевого азимута луча
            double brg = bearingDeg(center_lat, center_lon, lat_deg, lon_deg);
            double err = fabs(brg - target_bearing);
            if (err > 180.0) err = 360.0 - err;

            if (err < best_error) {
                best_error = err;
                best = (int)i;
            }
        }

        if (best >= 0) {
            sat.h3_beam_indices[best] = b;
            sat.h3_lit[best] = (uint8_t)(b + 1);  /* beam+1 */
            sat.served_h3_cells.push_back(sat.h3_cells[best]);
        }
    }
}

void NTN_MapVisualizer::generateH3CellsForSatellite(Satellite_gNB& sat) {
    if (!show_h3_grid_) return;
    
    sat.h3_cells.clear();
    sat.h3_loads.clear();
    sat.h3_service_times.clear();

    // Всегда строим "облако" H3-сот в зоне покрытия спутника (диск заданного
    // радиуса вокруг подспутниковой точки) на разрешении h3_resolution_.
    // Обслуживаемые соты из конфига (beam_cells) добавляются поверх этого облака
    // в assignBeamCellsToSatellite и подсвечиваются как активные.
    double coverage_radius = 40.0;
    
    LatLng center;
    center.lat = DEG2RAD(sat.latitude);
    center.lng = DEG2RAD(sat.longitude);
    
    H3Index center_cell;
    if (H3_EXPORT(latLngToCell)(&center, h3_resolution_, &center_cell) != 0) {
        return;
    }
    
    int k = (int)(coverage_radius / 8.0) + 2;
    
    int64_t max_cells = 0;
    if (H3_EXPORT(maxGridDiskSize)(k, &max_cells) != 0) {
        return;
    }
    
    if (max_cells <= 0) return;
    
    std::vector<H3Index> cells(max_cells);
    H3_EXPORT(gridDisk)(center_cell, k, cells.data());
    
    for (int i = 0; i < max_cells; i++) {
        if (cells[i] == 0) continue;
        
        LatLng cell_center;
        if (H3_EXPORT(cellToLatLng)(cells[i], &cell_center) == 0) {
            double lat_deg = RAD2DEG(cell_center.lat);
            double lon_deg = RAD2DEG(cell_center.lng);
            
            double dlat = cell_center.lat - center.lat;
            double dlng = cell_center.lng - center.lng;
            double a = sin(dlat/2) * sin(dlat/2) +
                      cos(center.lat) * cos(cell_center.lat) *
                      sin(dlng/2) * sin(dlng/2);
            double c = 2 * atan2(sqrt(a), sqrt(1-a));
            double dist_deg = RAD2DEG(c);
            
            if (dist_deg <= coverage_radius) {
                sat.h3_cells.push_back(cells[i]);
                
                double dist_factor = 1.0 - dist_deg / coverage_radius;
                float load = 0.2f + 0.8f * dist_factor * 
                            (0.5f + 0.5f * std::sin(lat_deg * 0.1 + lon_deg * 0.05 + sim_time_));
                sat.h3_loads.push_back(load);
                sat.h3_service_times.push_back(-1.0);
            }
        }
    }

    // Гарантируем, что обслуживаемые соты из конфига (beam_cells) присутствуют
    // в списке, даже если они вне малого геометрического диска (спутник сместился).
    // Так они всегда рисуются и подсвечиваются как активные в assignBeamCellsToSatellite.
    for (const auto& bc : sat.beam_cells) {
        LatLng ll;
        ll.lat = DEG2RAD(bc.lat);
        ll.lng = DEG2RAD(bc.lon);
        H3Index cell = 0;
        if (H3_EXPORT(latLngToCell)(&ll, h3_resolution_, &cell) != 0 || cell == 0)
            continue;
        bool present = false;
        for (size_t i = 0; i < sat.h3_cells.size(); i++) {
            if (sat.h3_cells[i] == cell) { present = true; break; }
        }
        if (present) continue;
        sat.h3_cells.push_back(cell);
        sat.h3_loads.push_back(0.0);
        sat.h3_service_times.push_back(bc.time_s);
    }

    // Связываем лучи gNB с обслуживаемыми H3-сотами
    assignBeamCellsToSatellite(sat, sim_time_, h3_resolution_);
}

void NTN_MapVisualizer::updateH3Grid() {
    if (!show_h3_grid_) return;
    
    // Генерируем ячейки для всех спутников
    for (auto& sat : satellites_) {
        generateH3CellsForSatellite(sat);
    }
    
    // Функция-проверка: есть ли UE с H3-центром == cell
    // (привязка UE к соте по фактическим координатам)
    auto cellHasUE = [&](H3Index cell) -> bool {
        for (const auto& um : ues_) {
            LatLng ul;
            ul.lat = DEG2RAD(um.latitude);
            ul.lng = DEG2RAD(um.longitude);
            H3Index uc = 0;
            if (H3_EXPORT(latLngToCell)(&ul, h3_resolution_, &uc) == 0 && uc == cell)
                return true;
        }
        return false;
    };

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

            // Активна (обслуживается) сота, закреплённая за активным лучом gNB
            const int beam_idx = (i < sat.h3_beam_indices.size()) ? sat.h3_beam_indices[i] : -1;
            info.beam_idx = beam_idx;
            info.is_served = beam_idx >= 0;
            info.is_active = (i < sat.h3_lit.size()) && (sat.h3_lit[i] != 0);
            info.is_active_ul = (i < sat.h3_lit_ul.size()) && (sat.h3_lit_ul[i] != 0);
            info.dl_beam_idx = info.is_active ? (int)sat.h3_lit[i] - 1 : -1;
            info.ul_beam_idx = info.is_active_ul ? (int)sat.h3_lit_ul[i] - 1 : -1;
            info.service_time_s = (i < sat.h3_service_times.size()) ? sat.h3_service_times[i] : -1.0;
            // Загрузка показывается только в соте, где есть UE (по гео-координатам),
            // независимо от того, какой луч её временно обслуживает.
            const bool has_ue = cellHasUE(info.index);
            if (beam_idx >= 0 && beam_idx < 4 && has_ue)
                info.load = sat.beam_loads[beam_idx];
            else if (!has_ue)
                info.load = 0.0f;
            // при активном луче, но без UE в соте — load остаётся прежним
            // (они из sat.h3_loads) либо 0, чтобы не рисовать нагрузку там, где нет UE

            LatLng center_ll;
            H3_EXPORT(cellToLatLng)(info.index, &center_ll);
            info.center_lat = RAD2DEG(center_ll.lat);
            info.center_lon = RAD2DEG(center_ll.lng);
            
            getH3CellVertices(info.index, info.vertices);
            
            h3_cells_.push_back(info);
        }
    }
    
    // Глобальной сетки по всей планете здесь нет — рисуем только "облако"
    // H3-сот в зоне покрытия каждого спутника (см. generateH3CellsForSatellite)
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
        // Обслуживаемая ячейка - цвет по лучу (индекс), иначе по нагрузке
        fill_color = (cell.dl_beam_idx >= 0) ? beamColor(cell.dl_beam_idx)
                                             : getH3CellColor(cell.load);
        border_color = IM_COL32(255, 255, 255, 200);
    } else if (cell.is_active_ul) {
        // UL-луч (FDD) освещает соту сейчас — отдельный оранжевый цвет
        fill_color = IM_COL32(255, 150, 60, 190);
        border_color = IM_COL32(255, 255, 255, 200);
    } else if (cell.is_served) {
        // В расписании, но не освещена сейчас — приглушённый контур луча
        fill_color = IM_COL32(60, 70, 90, 40);
        border_color = (cell.beam_idx >= 0) ? beamColor(cell.beam_idx)
                                            : IM_COL32(120, 140, 170, 120);
    } else {
        // Необслуживаемая ячейка - бледная, полупрозрачная
        fill_color = IM_COL32(40, 40, 60, 60);
        border_color = IM_COL32(60, 60, 80, 80);
    }
    
    dl->AddConvexPolyFilled(screen_vertices.data(), screen_vertices.size(), fill_color);
    dl->AddPolyline(screen_vertices.data(), screen_vertices.size(), border_color, ImDrawFlags_Closed, 
                    is_served ? 1.5f : 0.5f);
    
    // Для обслуживаемых ячеек показываем индекс луча (или нагрузку)
    if ((is_served || cell.is_active_ul) && zoom_level_ > 0.5f) {
        ImVec2 center = geoToScreen2D(cell.center_lat, cell.center_lon);
        char buf[24];
        float ty = center.y - 6.0f;
        if (is_served) {
            const int b = (cell.dl_beam_idx >= 0) ? cell.dl_beam_idx : cell.beam_idx;
            snprintf(buf, sizeof(buf), "B%d DL", b);
            dl->AddText(ImVec2(center.x - 8, ty), IM_COL32(255, 255, 255, 235), buf);
            ty += 11.0f;
        }
        if (cell.is_active_ul) {
            const int b = (cell.ul_beam_idx >= 0) ? cell.ul_beam_idx : cell.beam_idx;
            snprintf(buf, sizeof(buf), "B%d UL", b);
            dl->AddText(ImVec2(center.x - 8, ty), IM_COL32(255, 215, 150, 240), buf);
        }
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
        fill_color = (cell.dl_beam_idx >= 0) ? beamColor(cell.dl_beam_idx)
                                             : getH3CellColor(cell.load);
        border_color = IM_COL32(255, 255, 255, 200);
    } else if (cell.is_active_ul) {
        // UL-луч (FDD) освещает соту сейчас — отдельный оранжевый цвет
        fill_color = IM_COL32(255, 150, 60, 190);
        border_color = IM_COL32(255, 255, 255, 200);
    } else if (cell.is_served) {
        fill_color = IM_COL32(60, 70, 90, 40);
        border_color = (cell.beam_idx >= 0) ? beamColor(cell.beam_idx)
                                            : IM_COL32(120, 140, 170, 120);
    } else {
        fill_color = IM_COL32(40, 40, 60, 60);
        border_color = IM_COL32(60, 60, 80, 80);
    }
    
    dl->AddConvexPolyFilled(screen_vertices.data(), screen_vertices.size(), fill_color);
    dl->AddPolyline(screen_vertices.data(), screen_vertices.size(), border_color, ImDrawFlags_Closed, 
                    is_served ? 1.5f : 0.5f);
    
    // Для обслуживаемых ячеек показываем индекс луча (или нагрузку)
    if ((is_served || cell.is_active_ul) && globe_zoom_ > 0.5f) {
        ImVec2 center = geoToScreen3D(cell.center_lat, cell.center_lon);
        char buf[24];
        float ty = center.y - 6.0f;
        if (is_served) {
            const int b = (cell.dl_beam_idx >= 0) ? cell.dl_beam_idx : cell.beam_idx;
            snprintf(buf, sizeof(buf), "B%d DL", b);
            dl->AddText(ImVec2(center.x - 8, ty), IM_COL32(255, 255, 255, 235), buf);
            ty += 11.0f;
        }
        if (cell.is_active_ul) {
            const int b = (cell.ul_beam_idx >= 0) ? cell.ul_beam_idx : cell.beam_idx;
            snprintf(buf, sizeof(buf), "B%d UL", b);
            dl->AddText(ImVec2(center.x - 8, ty), IM_COL32(255, 215, 150, 240), buf);
        }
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
                "Beam: %d\n"
                "Status: SERVED\n"
                "Load (DL RB): %.1f%%\n"
                "Service time: %s",
                h3_str,
                hovered_h3_cell_.resolution,
                hovered_h3_cell_.center_lat,
                hovered_h3_cell_.center_lon,
                hovered_h3_cell_.satellite_id,
                hovered_h3_cell_.beam_idx,
                hovered_h3_cell_.load * 100.0f,
                hovered_h3_cell_.service_time_s > 0 ? "windowed" : "always");
        line_count = 8;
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
    
    // Показываем только соты, привязанные к лучу (обслуживаемые). Фоновое
    // "облако покрытия" (beam_idx < 0) не рисуем — иначе кажется, что лучей
    // больше, чем есть (в конфиге 16 сот = 4 луча × 4 соты на луч).
    for (const auto& cell : h3_cells_) {
        // Обслуживаемые соты из расписания показываем всегда; освещаемые
        // прямо сейчас — отдельным ярким стилем (см. drawH3Cell*).
        if (!cell.is_served && !cell.is_active && !cell.is_active_ul) continue;
        bool is_served = cell.is_active;
        
        // Проверяем наведение мыши (только если окно активно)
        if (is_window_hovered && isPointInH3Cell(mouse_pos, cell)) {
            hovered_h3_cell_.is_hovered = true;
            hovered_h3_cell_.index = cell.index;
            hovered_h3_cell_.center_lat = cell.center_lat;
            hovered_h3_cell_.center_lon = cell.center_lon;
            hovered_h3_cell_.load = cell.load;
            hovered_h3_cell_.satellite_id = cell.satellite_id;
            hovered_h3_cell_.beam_idx = cell.beam_idx;
            hovered_h3_cell_.service_time_s = cell.service_time_s;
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

    // --- Легенда лучей (FDD: DL и UL раздельные) ---
    if (!hide_ui_) {
        int nb = 4;
        if (!satellites_.empty() && satellites_[0].num_beams > 1)
            nb = satellites_[0].num_beams;
        if (nb > 8) nb = 8;
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 wp = ImGui::GetWindowPos();
        ImVec2 ws = ImGui::GetWindowSize();
        const float bw = 170.0f, bh = (float)(nb * 16 + 12 + 34);
        ImVec2 p0(wp.x + 10, wp.y + ws.y - bh - 10);
        dl->AddRectFilled(p0, ImVec2(p0.x + bw, p0.y + bh),
                          IM_COL32(0, 0, 0, 120), 4.0f);
        for (int b = 0; b < nb; b++) {
            ImVec2 r0(p0.x + 6, p0.y + 6 + b * 16);
            dl->AddRectFilled(r0, ImVec2(r0.x + 12, r0.y + 12), beamColor(b), 2.0f);
            char buf[24];
            snprintf(buf, sizeof(buf), "DL BEAM %d", b);
            dl->AddText(ImVec2(r0.x + 18, r0.y), IM_COL32(220, 230, 245, 230), buf);
        }
        // UL-луч — отдельный оранжевый ряд (FDD, собственный таймлайн)
        ImVec2 rU(p0.x + 6, p0.y + 6 + nb * 16);
        dl->AddRectFilled(rU, ImVec2(rU.x + 12, rU.y + 12), IM_COL32(255, 150, 60, 220), 2.0f);
        dl->AddText(ImVec2(rU.x + 18, rU.y), IM_COL32(220, 230, 245, 230), "UL BEAM (FDD)");
        dl->AddText(ImVec2(p0.x + 6, p0.y + 6 + nb * 16 + 16),
                    IM_COL32(200, 210, 225, 200), "FDD: DL/UL separate sweeps");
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

void NTN_MapVisualizer::updateBeamLoads(int sat_id, const float* loads, int num_beams) {
    for (auto& sat : satellites_) {
        if (sat.id != sat_id) continue;
        const int n = (num_beams < 4) ? num_beams : 4;
        for (int b = 0; b < n; b++)
            sat.beam_loads[b] = loads ? loads[b] : 0.f;
        return;
    }
}
