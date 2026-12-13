#include "imgui.h"
#include "imgui_internal.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include <string>
#include "grid/resource_grid.h"
#include "sim/simulation_controller.h"
#include "waterfall/waterfall.h"
#include "iq_const/iq_const.h"
#include "stats/statistics.h"
#include "stats/ntn_metrics.h"
#include "ntn_map/ntn_map_visualizer.h"

#ifdef __cplusplus
extern "C" {
#endif
#include "core/config/config.h"
#include "config/gui_config.h"

nr_model_config_t *model_cfg = NULL;

struct Icon  {
    ImVec2 pos;
    ImVec2 size;
    ImU32 color;
    const char* label;
};

std::vector<Icon> icons = {
    {ImVec2(100, 100), ImVec2(50, 50), IM_COL32(255, 0, 0, 255), "Icon 1"},
    {ImVec2(200, 150), ImVec2(50, 50), IM_COL32(0, 255, 0, 255), "Icon 2"},
    {ImVec2(150, 200), ImVec2(50, 50), IM_COL32(0, 0, 255, 255), "Icon 3"}
};

void show_gnb_config_editor(nr_gNB_config_t *gNBs) {
    if (!gNBs) {
        return;
    }

    std::string id = "Configuration##gnb" + std::to_string(gNBs->gNB_id);
    ImGui::PushID(id.c_str());
    ImGui::Separator();
    ImGui::Text("gNB ID: %u", gNBs->gNB_id);
    ImGui::InputScalar("gNB ID", ImGuiDataType_U32, &gNBs->gNB_id);
    
    if (ImGui::CollapsingHeader(id.c_str())) {
        show_rlc_config_editor(gNBs->rlc);
        show_mac_gnb_config_editor(gNBs->mac);
    }
    ImGui::PopID();

}

void show_ue_config_editor(nr_ue_config_t *UEs) {
    if (!UEs) {
        return;
    }
    std::string id = "Configuration##ue" + std::to_string(UEs->ue_id);
    ImGui::PushID(id.c_str());

    ImGui::Separator();
    ImGui::Text("UE ID: %u", UEs->ue_id);
    ImGui::InputScalar("UE ID", ImGuiDataType_U32, &UEs->ue_id);
    
    if (ImGui::CollapsingHeader(id.c_str())) {
        show_rlc_config_editor(UEs->rlc);
        show_mac_ue_config_editor(UEs->mac);
    }
    ImGui::PopID();

}

void show_model_playground(ImVec2 model_panel_pos, ImVec2 model_panel_size) {    

    // Создаем область с белым фоном
    ImGui::SetNextWindowPos(model_panel_pos);
    ImGui::SetNextWindowSize(model_panel_size);
    ImGui::Begin("Model Playground", nullptr,
                ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);

    // Рисуем белый фон
    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    draw_list->AddRectFilled(model_panel_pos, 
                           ImVec2(model_panel_pos.x + model_panel_size.x, 
                                 model_panel_pos.y + model_panel_size.y), 
                           IM_COL32(40, 100, 142, 127));

    ImVec2 canvas_pos = ImGui::GetCursorScreenPos();
    ImGuiIO& io = ImGui::GetIO();

     // Обработка перетаскивания иконок
    static Icon* dragged_icon = nullptr;
    static ImVec2 drag_offset;
    
    for (auto& icon : icons)
    {
        ImVec2 icon_min(canvas_pos.x + icon.pos.x, canvas_pos.y + icon.pos.y);
        ImVec2 icon_max(icon_min.x + icon.size.x, icon_min.y + icon.size.y);
        
        // Рисуем иконку
        draw_list->AddRectFilled(icon_min, icon_max, icon.color);
        draw_list->AddText(ImVec2(icon_min.x + 5, icon_min.y + 15), 
                         IM_COL32(255, 255, 255, 255), icon.label);
        
        // Обработка перетаскивания
        if (ImGui::IsMouseHoveringRect(icon_min, icon_max))
        {
            if (ImGui::IsMouseClicked(0))
            {
                dragged_icon = &icon;
                drag_offset = ImVec2(io.MousePos.x - icon_min.x, 
                                    io.MousePos.y - icon_min.y);
            }
        }
    }
    if (dragged_icon && ImGui::IsMouseDragging(0))
    {
        dragged_icon->pos.x = io.MousePos.x - canvas_pos.x - drag_offset.x;
        dragged_icon->pos.y = io.MousePos.y - canvas_pos.y - drag_offset.y;
    }
    
    if (!ImGui::IsMouseDown(0))
    {
        dragged_icon = nullptr;
    }

    ImGui::End();
}

typedef enum {
    NO_CONFIG = 0,
    LOAD_CONFIG,
    NEW_CONFIG,
    NOT_SAVED_CONFIG,
    SAVED_CONFIG,
    ERROR_CONFIG,
    MAX_NUM_CONFIG_STATUS
} cfg_status_e;

static char cfg_stat[MAX_NUM_CONFIG_STATUS][256] = {"No config loaded", "New config loaded", "Create new config", "New config not saved", "Config saved", "Error config"};

static cfg_status_e cfg_cur_status = NO_CONFIG;
static cfg_status_e cfg_prev_status = cfg_cur_status;

void show_config_window(char *config_file_path) {
    
    ImGui::Text("Config status: %s", cfg_stat[cfg_cur_status]);

    // Панель управления
    if (ImGui::Button("New Config")) {
        cfg_prev_status = cfg_cur_status;
        cfg_cur_status = NEW_CONFIG;

    }
    if (cfg_cur_status == NEW_CONFIG) {
        ImVec2 center = ImGui::GetMainViewport()->GetCenter();
        ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowSize(ImVec2(200, 100));

        ImGui::OpenPopup("New Configuration");
        if (ImGui::BeginPopupModal("New Configuration", NULL, ImGuiWindowFlags_AlwaysAutoResize)) {
            
            ImGui::Text("Create new configuration?");
                
            if (ImGui::Button("Yes")) {
                int rc = save_json_file(&model_cfg, config_file_path);
                if (rc == 0) {
                    cfg_cur_status = SAVED_CONFIG;
                } else {
                    cfg_cur_status = ERROR_CONFIG;
                }
                ImGui::CloseCurrentPopup();
            }
                
            ImGui::SameLine();
            if (ImGui::Button("No")) {
                cfg_cur_status = cfg_prev_status;
                ImGui::CloseCurrentPopup();
            }

            ImGui::EndPopup();
        }
    }

    ImGui::SameLine();
    if (ImGui::Button("Load Config")) {
        cfg_cur_status = LOAD_CONFIG;
        model_cfg = parse_json_file(config_file_path);

        if (model_cfg == NULL) {
            LOG_E(GUI, "Error loading config from file\n");
            cfg_cur_status = ERROR_CONFIG;
        } else {
            LOG_D(GUI, "Successfully loaded config from file\n");
            print_config(model_cfg);
        }
    }
    
    ImGui::SameLine();
    if (ImGui::Button("Save Config")) {
        int rc = save_json_file(&model_cfg, config_file_path);
        if (rc == 0) {
            cfg_cur_status = SAVED_CONFIG;
        } else {
            cfg_cur_status = ERROR_CONFIG;
        }    
    }
    
    ImGui::InputText("Config Path", config_file_path, IM_ARRAYSIZE(config_file_path));

    if (model_cfg == NULL) {
        ImGui::Text("Before start 5G Player please load config\n");
        return;
    }
    // Если конфигурация загружена

    // Редактор конфигурации
    if (ImGui::Button("Add new gNB")) {

    }

    for (int i = 0; i < model_cfg->num_gNBs; i++) {
        std::string id = "config##gnb" + std::to_string(i);
        ImGui::PushID(id.c_str());
        show_gnb_config_editor(model_cfg->gNBs);
        ImGui::PopID();
    }
    for (int i = 0; i < model_cfg->num_UEs; i++) {
        std::string id = "config##ue" + std::to_string(i);
        ImGui::PushID(id.c_str());
        show_ue_config_editor(model_cfg->UEs);
        ImGui::PopID();
    }
}

void renderControls() {
    auto& simulator = SimulationController::getInstance();
    
    ImGui::Begin("5G Player Controls", nullptr, 
                 ImGuiWindowFlags_NoMove | 
                 ImGuiWindowFlags_NoResize | 
                 ImGuiWindowFlags_NoCollapse);
    
    const char* status = simulator.isPaused() ? "PAUSED" : "RUNNING";
    ImVec4 status_color = simulator.isPaused() ? 
        ImVec4(1.0f, 0.8f, 0.2f, 1.0f) : 
        ImVec4(0.2f, 1.0f, 0.4f, 1.0f);
    ImGui::TextColored(status_color, "%s", status);
    
    ImGui::SameLine(0, 20);

    int sim_h, sim_m, sim_s;
    simulator.getSimulationTimeFormatted(sim_h, sim_m, sim_s);
    
    int real_h, real_m, real_s;
    simulator.getRealTimeFormatted(real_h, real_m, real_s);

    ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f), 
                       "Real: %02d:%02d:%02d", real_h, real_m, real_s);
    
    ImGui::SameLine(0, 20);

    ImGui::TextColored(ImVec4(0.6f, 0.9f, 1.0f, 1.0f), 
                       "Sim: %02d:%02d:%02d", sim_h, sim_m, sim_s);

    ImGui::SameLine(0, 20);
    
    ImGui::Text("Ticks: %lu", simulator.getTicksCompleted());
    
    ImGui::Separator();
    
    float button_width = ImGui::GetContentRegionAvail().x / 6.0f - 5.0f;
    
    if (ImGui::Button(simulator.isPaused() ? "Resume (R)" : "Pause (P)", 
                      ImVec2(button_width, 0))) {
        simulator.togglePause();
    }
    ImGui::SameLine();
    
    if (ImGui::Button("Step (S)", ImVec2(button_width, 0))) {
        simulator.step();
    }
    ImGui::SameLine();
    
    if (ImGui::Button("Reset", ImVec2(button_width, 0))) {
        simulator.reset();
    }
    ImGui::SameLine();
    
    ImGui::SetNextItemWidth(70.0f);
    static const char* speeds[] = {"0.001x", "0.01x", "0.1x", "0.25x", "0.5x", "1x"};
    static int idx = 5;
    if (ImGui::Combo("##speed", &idx, speeds, IM_ARRAYSIZE(speeds))) {
        float vals[] = {0.001f, 0.01f, 0.1f, 0.25f, 0.5f, 1.0f};
        simulator.setSpeed(vals[idx]);
    }

    ImGui::SameLine();
    
    ImGui::Text("Stop:");
    ImGui::SameLine(0, 3);
    ImGui::SetNextItemWidth(80.0f);
    static uint64_t target_tick = 0;
    static char tick_buf[32] = "0";
    if (ImGui::InputText("##target_tick", tick_buf, sizeof(tick_buf), 
                         ImGuiInputTextFlags_CharsDecimal)) {
        target_tick = strtoull(tick_buf, NULL, 10);
        simulator.setTargetTick(target_tick);
    }
    ImGui::SameLine(0, 3);
    if (ImGui::Button("Clear", ImVec2(45.0f, 0))) {
        target_tick = 0;
        snprintf(tick_buf, sizeof(tick_buf), "0");
        simulator.setTargetTick(0);
    }
    
    ImGui::End();
}

void main_gui_loop(char *config_file_path) {
    ImGuiIO& io = ImGui::GetIO();

    // Презентационный режим: только карта, без вкладок, статус-бара и панелей.
    static const bool hide_ui = (getenv("SIM_HIDE_UI") != nullptr);
    if (hide_ui) {
        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(io.DisplaySize);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::Begin("Map Presentation", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                     ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoBackground);
        NTN_MapVisualizer::getInstance().DrawNTNMap();
        ImGui::End();
        ImGui::PopStyleVar(2);
        return;
    }
    
    // Получаем размер всего окна viewport
    ImVec2 viewport_size = io.DisplaySize;
    float control_panel_height = viewport_size.y / 10.0f;  // 1/10 высоты
    float main_content_height = viewport_size.y - control_panel_height;
    
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(viewport_size.x, main_content_height));
    
    if (ImGui::Begin("Main Content", nullptr, 
                     ImGuiWindowFlags_NoTitleBar | 
                     ImGuiWindowFlags_NoResize | 
                     ImGuiWindowFlags_NoMove | 
                     ImGuiWindowFlags_NoCollapse)) {
    

        if (ImGui::BeginTabBar("MainTabBar")) {
            /* Оффлайн-снимки: выбрать вкладку по имени (SIM_GUI_TAB=...). */
            if (const char *want = getenv("SIM_GUI_TAB")) {
                ImGuiTabBar *tb = ImGui::GetCurrentTabBar();
                if (tb && tb->SelectedTabId != ImGui::GetID(want))
                    tb->NextSelectedTabId = ImGui::GetID(want);
            }
            ImVec2 window_pos = ImGui::GetCursorPos();
            ImGui::SetNextWindowPos(window_pos);
            ImGui::SetNextWindowSize(ImGui::GetContentRegionAvail());

            if (ImGui::BeginTabItem("5G Player Map")) {
                NTN_MapVisualizer* ntn_map = &NTN_MapVisualizer::getInstance();
                if (ntn_map) {
                    ntn_map->DrawNTNMap();
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Configuration")) {
                show_config_window(config_file_path);
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Resource Grid")) {
                NRResourceGrid* resource_grid = &NRResourceGrid::getInstance();
                if (resource_grid) {
                    resource_grid->DrawGrid();
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Waterfall")) {
                // Создание визуализатора
                NRWaterfallVisualizer* visualizer = &NRWaterfallVisualizer::getInstance();
                if (visualizer) {
                    visualizer->DrawWaterfall();
                }
                ImGui::EndTabItem();
            }
            
            if (ImGui::BeginTabItem("Constellation")) {
                NRConstellationDisplay* constellation = &NRConstellationDisplay::getInstance();
                if (constellation) {
                    constellation->Draw();
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Statistics")) {
                RenderNTN_MAC_Tab();
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("NTN Metrics")) {
                RenderNTN_Metrics_Tab();
                ImGui::EndTabItem();
            }
                        
            ImGui::EndTabBar();
        }
    }
    ImGui::End();
    
    // Кнопочки плеера (продолжит/пауза и т.д.)
    ImGui::SetNextWindowPos(ImVec2(0, main_content_height));
    ImGui::SetNextWindowSize(ImVec2(viewport_size.x, control_panel_height));
    renderControls();
}


int main_gui(char *config_file_path) {

    // Setup GLFW
    glfwSetErrorCallback([](int error, const char* description) {
        fprintf(stderr, "GLFW Error %d: %s\n", error, description);
    });

    // Инициализация GLFW и ImGui
    if (!glfwInit()) return 1;

    // Decide GL+GLSL versions
#if defined(IMGUI_IMPL_OPENGL_ES2)
    // GL ES 2.0 + GLSL 100
    const char* glsl_version = "#version 100";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
    glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_ES_API);
#elif defined(__APPLE__)
    // GL 3.2 + GLSL 150
    const char* glsl_version = "#version 150";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#else
    // GL 3.0 + GLSL 130
    const char* glsl_version = "#version 130";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
#endif

    GLFWwindow* window = glfwCreateWindow(1280, 720, "5G NR Player", NULL, NULL);
    if (window == NULL) {
        return -1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // Enable vsync

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    // Setup Dear ImGui style
    ImGui::StyleColorsDark();

    // Инициализация ImGui для GLFW
    if (!ImGui_ImplGlfw_InitForOpenGL(window, true)) {
        LOG_E(GUI, "Error init ImGui for GLFW\n");
        glfwTerminate();
        return -1;
    }

    // Инициализация ImGui для OpenGL 3
    if (!ImGui_ImplOpenGL3_Init("#version 130")) {
        LOG_E(GUI, "Error init ImGui for OpenGL 3\n");
        ImGui_ImplGlfw_Shutdown();
        glfwTerminate();
        return -1;
    }

    // Окно GUI реально существует: разрешаем обновление ресурсной сетки
    // каждый слот (в headless-прогонах оно выключено, см. resource_grid.h).
    NRResourceGrid::getInstance().setUpdateEnabled(true);
    
    // Инициализация симуляции
    auto& simulator = SimulationController::getInstance();
    if (!simulator.initialize(config_file_path)) {
        LOG_E(TEST_MAC, "Failed to initialize simulation\n");
        return -1;
    }
    simulator.start();
    simulator.resume();

    // Основной цикл
    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        main_gui_loop(config_file_path);

        ImGui::Render();
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClear(GL_COLOR_BUFFER_BIT);
        glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        /* Снимки кадров GUI в PPM (без внешних зависимостей).
         * SIM_SHOT_DIR — каталог, SIM_SHOT_EVERY — каждый N-й кадр,
         * SIM_SHOT_MAX — сколько кадров сохранить,
         * SIM_SHOT_START — сколько первых кадров пропустить (прогрев),
         * SIM_SHOT_AT_SIM_S — сохранить один кадр при достижении этого
         * модельного времени (секунды; приоритетнее EVERY/START). */
        {
            static int shot_frame = 0;
            static int shot_every = 0, shot_max = 0, shot_start = 0;
            static float shot_at_sim = -1.0f;
            static bool shot_at_done = false;
            const char *shot_dir = getenv("SIM_SHOT_DIR");
            if (shot_dir && !shot_every) {
                const char *e = getenv("SIM_SHOT_EVERY");
                const char *m = getenv("SIM_SHOT_MAX");
                const char *s = getenv("SIM_SHOT_START");
                const char *at = getenv("SIM_SHOT_AT_SIM_S");
                shot_every = e ? atoi(e) : 5;
                shot_max = m ? atoi(m) : 60;
                shot_start = s ? atoi(s) : 0;
                shot_at_sim = at ? (float)atof(at) : -1.0f;
                if (shot_every < 1) shot_every = 5;
                if (shot_start < 0) shot_start = 0;
            }
            bool do_shot = false;
            int idx = 0;
            if (shot_dir && shot_at_sim > 0.0f) {
                if (!shot_at_done &&
                    SimulationController::getInstance().getSimulationTime() >=
                        (double)shot_at_sim) {
                    do_shot = true;
                    shot_at_done = true;
                }
            } else if (shot_dir && shot_frame >= shot_start &&
                       (shot_frame - shot_start) % shot_every == 0 &&
                       (shot_frame - shot_start) / shot_every < shot_max) {
                idx = (shot_frame - shot_start) / shot_every;
                do_shot = true;
            }
            if (do_shot) {
                unsigned char *px = (unsigned char *)malloc((size_t)3 * display_w * display_h);
                if (px) {
                    glPixelStorei(GL_PACK_ALIGNMENT, 1);
                    glReadPixels(0, 0, display_w, display_h, GL_RGB, GL_UNSIGNED_BYTE, px);
                    char path[512];
                    snprintf(path, sizeof path, "%s/f%04d.ppm", shot_dir, idx);
                    FILE *f = fopen(path, "wb");
                    if (f) {
                        fprintf(f, "P6\n%d %d\n255\n", display_w, display_h);
                        for (int y = display_h - 1; y >= 0; --y)
                            fwrite(px + (size_t)3 * display_w * y, 1, (size_t)3 * display_w, f);
                        fclose(f);
                    }
                    free(px);
                }
            }
            shot_frame++;
        }
        glfwSwapBuffers(window);
    }
    
    // Очистка
    // Cleanup
    simulator.stop();

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();
    
    return 0;
}

#ifdef __cplusplus
}
#endif