#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include <string>

#ifdef __cplusplus
extern "C" {
#endif
#include "utils/config.h"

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


// Функции ImGui
void show_rlc_entity_editor(rlc_entity_conf_t* entity) {
    
    if (!entity) {
        return;
    }

    ImGui::Separator();
    
    // Выбор режима
    const char* modes[] = {"Acknowledged Mode", "Unacknowledged Mode", "Transparent Mode"};
    ImGui::Combo("Mode", (int*)&entity->mode, modes, IM_ARRAYSIZE(modes));

    // Общие параметры
    ImGui::InputInt("TX Max Size", &entity->tx_maxsize);
    
    // Параметры для UM/AM
    if (entity->mode != RLC_MODE_TM) {
        ImGui::InputInt("RX Max Size", &entity->rx_maxsize);
        ImGui::InputInt("T-Reassembly (ms)", &entity->t_reassembly);
        ImGui::InputInt("SN Field Length", &entity->sn_field_length);
    }
    
    // Параметры только для AM
    if (entity->mode == RLC_MODE_AM) {
        ImGui::InputInt("T-PollRetransmit (ms)", &entity->t_poll_retransmit);
        ImGui::InputInt("T-StatusProhibit (ms)", &entity->t_status_prohibit);
        ImGui::InputInt("Poll PDU", &entity->poll_pdu);
        ImGui::InputInt("Poll Byte", &entity->poll_byte);
        ImGui::InputInt("Max Retx Threshold", &entity->max_retx_threshold);
    }
}

void show_rlc_config_editor(rlc_config_t *rlc) {
    char buf[32];
    for (int i = 0; i < MAX_SRBS_PER_INST; i++) {
        snprintf(buf, sizeof(buf), "SRB%u", i);
        ImGui::PushID(buf);
        ImGui::Text("%s Configuration", buf);
        show_rlc_entity_editor(rlc->srb[i]);
        ImGui::PopID();
    }
    for (int i = 0; i < MAX_DRBS_PER_INST; i++) {
        snprintf(buf, sizeof(buf), "DRB%u", i);
        ImGui::PushID(buf);
        ImGui::Text("%s Configuration", buf);
        show_rlc_entity_editor(rlc->drb[i]);
        ImGui::PopID();
    }
}

void show_gnb_config_editor(nr_gNB_config_t *gNBs) {
    if (!gNBs) {
        return;
    }

    std::string id = "RLC Configuration##gnb" + std::to_string(gNBs->gNB_id);
    ImGui::PushID(id.c_str());
    ImGui::Separator();
    ImGui::Text("gNB ID: %u", gNBs->gNB_id);
    ImGui::InputScalar("gNB ID", ImGuiDataType_U32, &gNBs->gNB_id);
    
    if (ImGui::CollapsingHeader(id.c_str())) {
        show_rlc_config_editor(gNBs->rlc);
    }
    ImGui::PopID();
}

void show_ue_config_editor(nr_ue_config_t *UEs) {
    if (!UEs) {
        return;
    }
    std::string id = "RLC Configuration##ue" + std::to_string(UEs->ue_id);
    ImGui::PushID(id.c_str());

    ImGui::Separator();
    ImGui::Text("UE ID: %u", UEs->ue_id);
    ImGui::InputScalar("UE ID", ImGuiDataType_U32, &UEs->ue_id);
    
    if (ImGui::CollapsingHeader(id.c_str())) {
        show_rlc_config_editor(UEs->rlc);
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

static char config_file_path[256] = "../configs/test_rlc.json";
static char cfg_stat[MAX_NUM_CONFIG_STATUS][256] = {"No config loaded", "New config loaded", "Create new config", "New config not saved", "Config saved", "Error config"};

static cfg_status_e cfg_cur_status = NO_CONFIG;
static cfg_status_e cfg_prev_status = cfg_cur_status;

void show_config_window(ImVec2 model_panel_pos, ImVec2 model_panel_size) {
    
    ImGui::SetNextWindowPos(model_panel_pos);
    ImGui::SetNextWindowSize(model_panel_size);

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
        return;
    }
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

int main_gui() {
    // Инициализация GLFW и ImGui
    if (!glfwInit()) return 1;
    
    GLFWwindow* window = glfwCreateWindow(1280, 720, "NR Model UI", NULL, NULL);
    if (window == NULL) {
        return -1;
    }
    glfwMakeContextCurrent(window);
    
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    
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
    
    // Основной цикл
    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        ImGui::SetNextWindowPos(ImGui::GetWindowViewport()->Pos);
        ImGui::SetNextWindowSize(ImGui::GetWindowViewport()->Size);
        ImGui::Begin(" ", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    
        if (ImGui::BeginTabBar("MyTabBar")) {
            ImVec2 window_pos = ImGui::GetCursorPos();
            ImVec2 window_size = ImGui::GetWindowViewport()->Size;
            if (ImGui::BeginTabItem("NR Model configuration")) {
                show_config_window(window_pos, window_size);
                ImGui::EndTabItem();
            }
            
            if (ImGui::BeginTabItem("Statistics")) {
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Model Playground")) {
                show_model_playground(window_pos, window_size);
                ImGui::EndTabItem();
            }
            
            ImGui::EndTabBar();
        }

        ImGui::End();

        ImGui::Render();
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }
    
    // Очистка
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