#include "ntn_map_visualizer.h"

bool NTN_MapVisualizer::isOnVisibleSide(double lat, double lon) const {
    double rlat=DEG2RAD(lat), rlon=DEG2RAD(lon-globe_rotation_x_);
    double z3=std::cos(rlat)*std::cos(rlon);
    double ry=DEG2RAD(globe_rotation_y_);
    double y3=std::sin(rlat);
    double z3r=y3*std::sin(ry)+z3*std::cos(ry);
    return z3r > 0;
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
    
    // Обновляем кеш: пересчёт по времени (движение спутника) и по изменению
    // вида карты (зум/панорама/поворот меняют экранные координаты трека)
    bool needs_update = track_points.empty() || (sim_time_ - last_cache_update_) > 0.5;
    if (map_mode_ == MapMode::FLAT_2D) {
        needs_update |= (zoom_level_ != track_cache_zoom_) ||
                        (pan_offset_.x != track_cache_pan_.x) ||
                        (pan_offset_.y != track_cache_pan_.y);
    } else {
        needs_update |= (globe_zoom_ != track_cache_globe_zoom_) ||
                        (globe_rotation_x_ != track_cache_rot_x_) ||
                        (globe_rotation_y_ != track_cache_rot_y_);
    }
    
    if (needs_update) {
        track_points.clear();
        track_points.reserve(num_points);
        
        double step = (TIME_WINDOW * 2.0) / num_points;
        
        // =========================================================
        // Траектория спутника: используем ту же модель, что и симуляция
        // (ECI -> ECEF -> LLA) для согласованного отображения.
        // Симуляция (model.c) считает позицию по орбитальным элементам
        // и учитывает вращение Земли, поэтому трек должен совпадать
        // с реальной позицией gNB, иначе он выглядит "кривым", а
        // стрелка направления показывает неверный вектор движения.
        // =========================================================
        // Локальная копия орбиты (calculate_satellite_position принимает не-const указатель)
        orbital_elements_t orbit = sat.orbit;
        
        for (int i = 0; i < num_points; i++) {
            double t = -TIME_WINDOW + step * i;
            double time = sim_time_ + t;
            
            // Позиция в инерциальной системе (ECI)
            double x_eci, y_eci, z_eci;
            calculate_satellite_position(&orbit, time, &x_eci, &y_eci, &z_eci);
            
            // Поворот Земли к этому моменту времени (ECI -> ECEF)
            double x_ecef, y_ecef, z_ecef;
            eci_to_ecef(x_eci, y_eci, z_eci, time, &x_ecef, &y_ecef, &z_ecef);
            
            // Геодезическая широта/долгота (ECEF -> LLA, уже в градусах)
            double lat_deg, lon_deg, alt_km;
            ecef_to_lla(x_ecef, y_ecef, z_ecef, &lat_deg, &lon_deg, &alt_km);
            
            // Нормализация долготы
            while (lon_deg > 180.0) lon_deg -= 360.0;
            while (lon_deg < -180.0) lon_deg += 360.0;
            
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
        
        // Сохраняем параметры вида, при которых построен кэш
        track_cache_zoom_ = zoom_level_;
        track_cache_pan_ = pan_offset_;
        track_cache_globe_zoom_ = globe_zoom_;
        track_cache_rot_x_ = globe_rotation_x_;
        track_cache_rot_y_ = globe_rotation_y_;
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
        
        // Рисуем траекторию с градиентом яркости (пропускаем сегменты через ±180°)
        for (size_t i = 0; i < valid_points.size() - 1; i++) {
            // При пересечении линии перемены дат большой скачок по X — не соединяем
            if (std::abs(valid_points[i + 1].x - valid_points[i].x) > ws.x * 0.4f) {
                continue;
            }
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
        
        // Отметка текущей позиции спутника: рисуем ровно там, где
        // находится иконка gNB (sat.latitude/longitude — из симуляции).
        if (!valid_points.empty()) {
            ImVec2 last = geoToScreen2D(sat.latitude, sat.longitude);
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
            
            // Направление движения (стрелка): касательная в текущей точке
            // (середина окна трека соответствует моменту t = sim_time_)
            if (valid_points.size() > 5) {
                size_t mid = valid_points.size() / 2;
                ImVec2 prev = valid_points[mid];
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
            
            // Текущая позиция на глобусе (совпадает с иконкой gNB)
            if (!valid_points.empty()) {
                ImVec2 last = geoToScreen3D(sat.latitude, sat.longitude);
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
    
    // Плавный вертикальный градиент без резких полос.
    // Разбиваем фон на сегменты и интерполируем цвет между SpaceDark (верх) и SpaceGradient (низ).
    const int GRAD_SEGMENTS = 16;
    for (int i = 0; i < GRAD_SEGMENTS; i++) {
        float t0 = (float)i / GRAD_SEGMENTS;
        float t1 = (float)(i + 1) / GRAD_SEGMENTS;
        float t = (t0 + t1) * 0.5f;
        int r = (int)(5 + (12 - 5) * t);
        int g = (int)(8 + (20 - 8) * t);
        int b = (int)(20 + (45 - 20) * t);
        ImU32 col = IM_COL32(r, g, b, 255);
        float y0 = wp.y + ws.y * t0;
        float y1 = wp.y + ws.y * t1;
        dl->AddRectFilled(ImVec2(wp.x, y0), ImVec2(wp.x + ws.x, y1), col);
    }
    
    // Звёзды с мерцанием на основе реального времени (не зависит от симуляции)
    static std::vector<ImVec2> stars; static float sb[200]; static bool init=false;
    if(!init){stars.resize(200); std::mt19937 r(12345);
        for(int i=0;i<200;i++){stars[i]=ImVec2(std::uniform_real_distribution<float>(0,1)(r),
            std::uniform_real_distribution<float>(0,1)(r)); sb[i]=std::uniform_real_distribution<float>(0,1)(r);}
        init=true;}
    
    double time = ImGui::GetTime(); // реальное время в секундах
    
    for(int i=0;i<200;i++){
        float sx=wp.x+stars[i].x*ws.x, sy=wp.y+stars[i].y*ws.y;
        float tw=0.5f+0.5f*std::sin(time*2+i*1.7f);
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
// Обновленные методы с поддержкой прозрачности
void NTN_MapVisualizer::drawSatelliteBody(const ImVec2& center, float size, int alpha) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    // Основной корпус (шестиугольник) с прозрачностью
    ImVec2 hex[6];
    for (int i = 0; i < 6; i++) {
        float a = i * 60.0f * M_PI / 180.0f;
        hex[i] = ImVec2(center.x + size * 0.7f * std::cos(a),
                        center.y + size * 0.7f * std::sin(a));
    }
    dl->AddConvexPolyFilled(hex, 6, IM_COL32(180, 180, 200, alpha));
    dl->AddPolyline(hex, 6, IM_COL32(220, 220, 240, alpha), ImDrawFlags_Closed, 1.5f);
    
    // Центральный модуль
    dl->AddCircleFilled(center, size * 0.4f, IM_COL32(200, 200, 220, alpha));
    dl->AddCircle(center, size * 0.4f, IM_COL32(240, 240, 255, alpha), 0, 1.5f);
    
    // Иллюминатор
    dl->AddCircleFilled(center, size * 0.15f, IM_COL32(100, 200, 255, alpha));
}

void NTN_MapVisualizer::drawSolarPanels(const ImVec2& center, float angle, float size, int alpha) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    
    for (int side = -1; side <= 1; side += 2) {
        float panel_angle = angle + side * 0.3f;
        float cos_a = std::cos(panel_angle);
        float sin_a = std::sin(panel_angle);
        
        ImVec2 p1(center.x + side * size * 0.8f - size * 0.4f * cos_a,
                  center.y - size * 1.5f - size * 0.4f * sin_a);
        ImVec2 p2(center.x + side * size * 0.8f + size * 0.4f * cos_a,
                  center.y - size * 1.5f + size * 0.4f * sin_a);
        ImVec2 p3(center.x + side * size * 0.8f + size * 0.4f * cos_a,
                  center.y + size * 1.5f + size * 0.4f * sin_a);
        ImVec2 p4(center.x + side * size * 0.8f - size * 0.4f * cos_a,
                  center.y + size * 1.5f - size * 0.4f * sin_a);
        
        dl->AddQuadFilled(p1, p2, p3, p4, IM_COL32(20, 40, 80, alpha));
        dl->AddQuad(p1, p2, p3, p4, IM_COL32(100, 180, 255, alpha), 1.0f);
        
        // Линии на панелях
        for (float t = -1.0f; t <= 1.0f; t += 0.5f) {
            ImVec2 l1(center.x + side * size * 0.8f - size * 0.4f * cos_a,
                      center.y + t * size * 1.5f - size * 0.4f * sin_a);
            ImVec2 l2(center.x + side * size * 0.8f + size * 0.4f * cos_a,
                      center.y + t * size * 1.5f + size * 0.4f * sin_a);
            dl->AddLine(l1, l2, IM_COL32(150, 200, 255, alpha), 0.5f);
        }
    }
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
        if(map_mode_==MapMode::GLOBE_3D) {
            if (globe_zoom_ > max_satellite_zoom_3d_) return;
            drawSatelliteOnGlobe(sat); 
        } else {
            drawSatelliteOnMap(sat);
        }
    }
}

void NTN_MapVisualizer::drawSatelliteOnMap(const Satellite_gNB& sat) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 pos = geoToScreen2D(sat.latitude, sat.longitude);
    
    // Траектория (та же модель ECI->ECEF->LLA, что и в drawGroundTrack)
    orbital_elements_t orbit = sat.orbit;
    ImVec2 prev; bool first = true;
    for (double t = -150; t <= 150; t += 15) {
        double time = sim_time_ + t;
        double x_eci, y_eci, z_eci;
        calculate_satellite_position(&orbit, time, &x_eci, &y_eci, &z_eci);
        double x_ecef, y_ecef, z_ecef;
        eci_to_ecef(x_eci, y_eci, z_eci, time, &x_ecef, &y_ecef, &z_ecef);
        double lat_deg, lon_deg, alt;
        ecef_to_lla(x_ecef, y_ecef, z_ecef, &lat_deg, &lon_deg, &alt);
        while (lon_deg > 180) lon_deg -= 360;
        while (lon_deg < -180) lon_deg += 360;
        ImVec2 p = geoToScreen2D(lat_deg, lon_deg);
        if (!first) dl->AddLine(prev, p, Colors::SatTrail, 1.5f);
        prev = p; first = false;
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
    if (!isOnVisibleSide(sat.latitude, sat.longitude)) return;
    
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 pos = geoToScreen3D(sat.latitude, sat.longitude);
    
    float size = 12.0f * globe_zoom_;
    
    // Плавное исчезновение при приближении
    float alpha = 1.0f;
    if (globe_zoom_ > fade_zoom_start_) {
        alpha = 1.0f - (globe_zoom_ - fade_zoom_start_) / (max_satellite_zoom_3d_ - fade_zoom_start_);
        alpha = std::clamp(alpha, 0.0f, 1.0f);
    }
    
    if (alpha < 0.01f || size < min_satellite_size_) return;
    
    // Применяем альфу ко всем элементам спутника
    int alpha_byte = (int)(255 * alpha);
    
    // Солнечные панели с прозрачностью
    drawSolarPanels(pos, sim_time_ * 0.5f + sat.id * 1.5f, size, alpha_byte);
    
    // Корпус спутника с прозрачностью
    drawSatelliteBody(pos, size, alpha_byte);
    
    // Свечение двигателей
    float engine_glow = 0.5f + 0.5f * std::sin(sim_time_ * 3.0f + sat.id);
    dl->AddCircleFilled(pos, size * 0.8f, 
                       IM_COL32(100, 200, 255, (int)(30 * engine_glow * alpha)));
    
    // Подпись тоже с прозрачностью (если размер позволяет)
    if (size > 8.0f && alpha > 0.3f) {
        char label[32];
        snprintf(label, sizeof(label), "gNB-%d", sat.id);
        ImU32 text_color = IM_COL32(200, 220, 255, alpha_byte);
        dl->AddText(ImVec2(pos.x + size + 5, pos.y - size - 10), text_color, label);
        
        char alt[16];
        snprintf(alt, sizeof(alt), "%.0f km", sat.altitude_km);
        ImU32 alt_color = IM_COL32(150, 180, 210, alpha_byte);
        dl->AddText(ImVec2(pos.x + size + 5, pos.y + size + 2), alt_color, alt);
    }
}
void NTN_MapVisualizer::drawUEs() {
    for (auto& ue : ues_) {
        ue.animation_phase += 0.05f;
        
        float zoom = (map_mode_ == MapMode::GLOBE_3D) ? globe_zoom_ : zoom_level_;
        if (zoom < 0.1f) continue;
        
        if (map_mode_ == MapMode::GLOBE_3D && !isOnVisibleSide(ue.latitude, ue.longitude)) {
            continue;
        }
        
        if (map_mode_ == MapMode::GLOBE_3D) {
            drawUEOnGlobe(ue);
        } else {
            drawUEOnMap(ue);
        }
    }
}

void NTN_MapVisualizer::drawUEOnMap(const UserEquipment& ue) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 pos = geoToScreen2D(ue.latitude, ue.longitude);
    
    float size = 3.0f + zoom_level_ * 0.3f;
    size = std::min(size, 6.0f);
    
    float pulse = 0.8f + 0.2f * std::sin(ue.animation_phase);
    float final_size = size * (0.9f + 0.1f * pulse);
    
    ImU32 color;
    if (ue.is_connected) {
        color = Colors::UEColor(ue.id);
        dl->AddCircleFilled(pos, final_size * 4.0f, IM_COL32(100, 200, 255, 20));
        dl->AddCircleFilled(pos, final_size * 2.0f, IM_COL32(100, 200, 255, 40));
    } else {
        color = IM_COL32(120, 120, 120, 150);
    }
    
    dl->AddCircleFilled(pos, final_size, color);
    dl->AddCircle(pos, final_size, IM_COL32(255, 255, 255, 120), 0, 1.0f);
    
    // Подпись для всех
    if (zoom_level_ > 0.3f) {
        char label[32];
        snprintf(label, sizeof(label), "UE-%d", ue.id);
        
        ImVec2 text_size = ImGui::CalcTextSize(label);
        float padding = 4.0f;
        float text_x = pos.x - text_size.x / 2;
        float text_y = pos.y - final_size - text_size.y - padding - 2;
        
        dl->AddRectFilled(
            ImVec2(text_x - padding, text_y - padding),
            ImVec2(text_x + text_size.x + padding, text_y + text_size.y + padding),
            IM_COL32(0, 0, 0, 180), 3.0f
        );
        
        ImU32 text_color = ue.is_connected ? 
            IM_COL32(200, 230, 255, 255) : 
            IM_COL32(150, 150, 150, 200);
        
        dl->AddText(ImVec2(text_x, text_y), text_color, label);
    }
}

void NTN_MapVisualizer::drawUEOnGlobe(const UserEquipment& ue) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 pos = geoToScreen3D(ue.latitude, ue.longitude);
    
    float size = 3.0f + globe_zoom_ * 0.3f;
    size = std::min(size, 6.0f);
    
    float pulse = 0.8f + 0.2f * std::sin(ue.animation_phase);
    float final_size = size * (0.9f + 0.1f * pulse);
    
    ImU32 color;
    if (ue.is_connected) {
        color = Colors::UEColor(ue.id);
        dl->AddCircleFilled(pos, final_size * 4.0f, IM_COL32(100, 200, 255, 20));
        dl->AddCircleFilled(pos, final_size * 2.0f, IM_COL32(100, 200, 255, 40));
    } else {
        color = IM_COL32(120, 120, 120, 150);
    }
    
    dl->AddCircleFilled(pos, final_size, color);
    dl->AddCircle(pos, final_size, IM_COL32(255, 255, 255, 120), 0, 1.0f);
    
    // Подпись для всех
    if (globe_zoom_ > 0.3f) {
        char label[32];
        snprintf(label, sizeof(label), "UE-%d", ue.id);
        
        ImVec2 text_size = ImGui::CalcTextSize(label);
        float padding = 4.0f;
        float text_x = pos.x - text_size.x / 2;
        float text_y = pos.y - final_size - text_size.y - padding - 2;
        
        dl->AddRectFilled(
            ImVec2(text_x - padding, text_y - padding),
            ImVec2(text_x + text_size.x + padding, text_y + text_size.y + padding),
            IM_COL32(0, 0, 0, 180), 3.0f
        );
        
        ImU32 text_color = ue.is_connected ? 
            IM_COL32(200, 230, 255, 255) : 
            IM_COL32(150, 150, 150, 200);
        
        dl->AddText(ImVec2(text_x, text_y), text_color, label);
    }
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

void NTN_MapVisualizer::render() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Оффлайн-снимки: один раз выставляем pan под SIM_MAP_CENTER, когда
    // размер окна уже известен (equirectangular-проекция geoToScreen2D).
    if (map_center_pending_) {
        ImVec2 ws = ImGui::GetWindowSize();
        if (ws.x > 1.0f && ws.y > 1.0f && zoom_level_ > 0.0) {
            pan_offset_.x = -(float)((map_center_lon_ / 180.0) * ws.x * 0.5 * zoom_level_);
            pan_offset_.y =  (float)((map_center_lat_ /  90.0) * ws.y * 0.5 * zoom_level_);
            target_pan_ = pan_offset_;
            map_center_pending_ = false;
        }
    }
    float target = (map_mode_ == MapMode::GLOBE_3D) ? 1.0f : 0.0f;
    mode_transition_ += (target - mode_transition_) * 0.1f;
    
    zoom_level_ += (target_zoom_-zoom_level_)*0.15;
    pan_offset_.x += (target_pan_.x-pan_offset_.x)*0.15;
    pan_offset_.y += (target_pan_.y-pan_offset_.y)*0.15;
    if (globe_spin_deg_s_ != 0.0 && map_mode_ == MapMode::GLOBE_3D)
        target_globe_rot_y_ += globe_spin_deg_s_ * ImGui::GetIO().DeltaTime;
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
    // Анимация активного луча по H3-сотам
    DrawBeamAnimation();
    
    // Траектории спутников
    for (auto& sat : satellites_) {
        drawGroundTrack(sat);
    }
    
    if (is_grid_enabled_) drawCoordinateGrid();
    if (is_tropics_enabled_) drawTropicLines();
    if (is_labels_enabled_) drawGridLabels();
    
    drawSatellites();
    drawUEs();
    if (!hide_ui_) {
        drawHUD();
        drawModeSwitch();
        drawControls();
    }
    
    if (map_mode_ == MapMode::FLAT_2D) handleScrollZoom();
    else handleGlobeRotation();
}

// ============================================================
// Анимация луча по H3-сотам: подсвечивает соты, освещаемые прямо сейчас
// (sat.h3_lit — по одной соте на каждый из num_beams лучей, см.
// assignBeamCellsToSatellite). Все num_beams лучей активны одновременно,
// каждый в своей соте; вспышка в начале периода, к концу — затухание.
// ============================================================
void NTN_MapVisualizer::DrawBeamAnimation() {
    if (!show_h3_grid_) return;
    ImDrawList* dl = ImGui::GetWindowDrawList();

    for (auto& sat : satellites_) {
        if (sat.num_beams <= 1 || sat.h3_beam_indices.empty() || sat.h3_cells.empty())
            continue;

        // Длительность периода вращения лучей (как в MAC beam_allocation_procedure)
        double period_len_s = 0.25;  // fallback
        if (sat.beam_duration_slots > 0 && sat.slot_duration_s > 0.0)
            period_len_s = sat.beam_duration_slots * sat.slot_duration_s;
        if (period_len_s <= 0.0) continue;

        // Освещаемые сейчас соты задаёт assignBeamCellsToSatellite по расписаниям
        // обхода: sat.h3_lit — DL-луч (4 соты), sat.h3_lit_ul — UL-луч (4 соты).
        // FDD: DL и UL раздельные, рисуем оба таймлайна.
        const float phase = (float)(std::fmod(sim_time_, period_len_s) / period_len_s);
        const float fade = 1.0f - phase;              // вспышка -> затухание

        // Экранная позиция спутника (начало "луча")
        bool sat_visible = true;
        ImVec2 sat_pos(0, 0);
        if (map_mode_ == MapMode::GLOBE_3D) {
            if (!isOnVisibleSide(sat.latitude, sat.longitude)) sat_visible = false;
            else sat_pos = geoToScreen3D(sat.latitude, sat.longitude);
        } else {
            sat_pos = geoToScreen2D(sat.latitude, sat.longitude);
        }

        // Отрисовка освещаемых сот одного таймлайна (DL или UL) с заданным цветом.
        auto draw_lit = [&](const std::vector<uint8_t>& lit, ImU32 (*color_of)(int)) {
            for (size_t ci = 0; ci < sat.h3_cells.size(); ci++) {
                if (ci >= lit.size() || !lit[ci]) continue;

                // Находим H3CellInfo этой соты (вершины + центр)
                const H3CellInfo* cell = nullptr;
                for (const auto& info : h3_cells_) {
                    if (info.satellite_id == sat.id && info.index == sat.h3_cells[ci]) {
                        cell = &info;
                        break;
                    }
                }
                if (!cell) continue;

                // Проекция вершин соты на экран
                std::vector<ImVec2> verts;
                bool visible = true;
                for (const auto& v : cell->vertices) {
                    if (map_mode_ == MapMode::GLOBE_3D) {
                        if (!isOnVisibleSide(v.first, v.second)) { visible = false; break; }
                        verts.push_back(geoToScreen3D(v.first, v.second));
                    } else {
                        verts.push_back(geoToScreen2D(v.first, v.second));
                    }
                }
                if (!visible || verts.size() < 3) continue;

                // Цвет луча: DL — по индексу луча (beamColor), UL — единый оранжевый.
                const ImU32 c = color_of((int)lit[ci] - 1);
                const int r = (int)(c & 0xFF);
                const int g = (int)((c >> 8) & 0xFF);
                const int b = (int)((c >> 16) & 0xFF);

                // Пульсирующие цвета: яркость ~ fade (вспышка -> затухание)
                const int alpha_line = (int)(90 + 165 * fade);
                const int alpha_fill = (int)(50 * fade);
                const ImU32 col_fill = IM_COL32(r, g, b, alpha_fill);
                const ImU32 col_line = IM_COL32(r, g, b, alpha_line);
                const float thickness = 1.5f + 3.5f * fade;

                dl->AddConvexPolyFilled(verts.data(), (int)verts.size(), col_fill);
                dl->AddPolyline(verts.data(), (int)verts.size(), col_line,
                                ImDrawFlags_Closed, thickness);

                // "Луч" от спутника к центру соты
                if (sat_visible) {
                    ImVec2 center;
                    if (map_mode_ == MapMode::GLOBE_3D)
                        center = geoToScreen3D(cell->center_lat, cell->center_lon);
                    else
                        center = geoToScreen2D(cell->center_lat, cell->center_lon);
                    dl->AddLine(sat_pos, center, IM_COL32(r, g, b, (int)(70 * fade)),
                                1.0f + 1.5f * fade);
                }
            }
        };

        // FDD: DL-луч — в цвет своего луча, UL-луч — единый оранжевый.
        draw_lit(sat.h3_lit, beamColor);
        draw_lit(sat.h3_lit_ul, [](int) { return IM_COL32(255, 150, 60, 255); });
    }
}
