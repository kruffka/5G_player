#include "gui_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// Функции ImGui
void show_rlc_entity_editor(const char *label, rlc_entity_conf_t* entity) {
    
    if (!entity) {
        return;
    }
    ImGui::PushID(label);
    ImGui::Text("%s Configuration", label);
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
    ImGui::PopID();
}

void show_rlc_config_editor(rlc_config_t *rlc) {
    if (!rlc) {
        return;
    }
    char buf[32];
    for (int i = 0; i < MAX_SRBS_PER_INST; i++) {
        snprintf(buf, sizeof(buf), "SRB%u", i);
        show_rlc_entity_editor(buf, rlc->srb[i]);
    }
    for (int i = 0; i < MAX_DRBS_PER_INST; i++) {
        snprintf(buf, sizeof(buf), "DRB%u", i);
        show_rlc_entity_editor(buf, rlc->drb[i]);
    }
}


#ifdef __cplusplus
}
#endif