#include "gui_stack.h"

#ifdef __cplusplus
extern "C" {
#endif

void show_mac_entity_editor(const char *label, void* entity) {
    
    if (!entity) {
        return;
    }
    ImGui::PushID(label);
    ImGui::Text("%s Configuration", label);
    ImGui::Separator();
    
    ImGui::PopID();
}

void show_mac_config_editor(mac_config_t *mac) {
    char buf[32];

    // show_mac_entity_editor();
}

#ifdef __cplusplus
}
#endif