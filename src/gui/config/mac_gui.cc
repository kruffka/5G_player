#include "gui_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// Редактор для таймеров MAC
void show_mac_timers_editor(nr_mac_timers_t* timers) {
    if (!timers) return;
    
    ImGui::Text("MAC Timers Configuration");
    ImGui::InputInt("SR Prohibit Timer", &timers->sr_ProhibitTimer);
    ImGui::InputInt("SR Trans Max", &timers->sr_TransMax);
    ImGui::InputInt("SR Prohibit Timer v1700", &timers->sr_ProhibitTimer_v1700);
    ImGui::InputInt("T300", &timers->t300);
    ImGui::InputInt("T301", &timers->t301);
    ImGui::InputInt("T310", &timers->t310);
    ImGui::InputInt("N310", &timers->n310);
    ImGui::InputInt("T311", &timers->t311);
    ImGui::InputInt("N311", &timers->n311);
    ImGui::InputInt("T319", &timers->t319);
}

// Редактор для конфигурации PDSCH антенных портов
void show_pdsch_antenna_ports_editor(nr_pdsch_AntennaPorts_t* ports) {
    if (!ports) return;
    
    ImGui::Text("PDSCH Antenna Ports Configuration");
    ImGui::InputInt("N1", &ports->N1);
    ImGui::InputInt("N2", &ports->N2);
    ImGui::InputInt("XP", &ports->XP);
}

// Редактор для RedCap конфигурации
void show_redcap_config_editor(nr_redcap_config_t* redcap) {
    if (!redcap) return;
    
    ImGui::Text("RedCap Configuration");
    ImGui::InputScalar("Cell Barred RedCap 1Rx r17", ImGuiDataType_S8, &redcap->cellBarredRedCap1Rx_r17);
    ImGui::InputScalar("Cell Barred RedCap 2Rx r17", ImGuiDataType_S8, &redcap->cellBarredRedCap2Rx_r17);
    ImGui::InputScalar("Intra Freq Reselection RedCap r17", ImGuiDataType_U8, &redcap->intraFreqReselectionRedCap_r17);
}

// Редактор для Serving Cell Config Common
void show_serving_cell_config_editor(NRconfig_servingCellConfigCommon_t* scc) {
    if (!scc) return;
    
    ImGui::Text("Serving Cell Configuration Common");
    
    // Basic cell parameters
    ImGui::InputInt("Physical Cell ID", (int*)&scc->physCellId);
    ImGui::InputInt("N Timing Advance Offset", (int*)&scc->n_TimingAdvanceOffset);
    ImGui::InputInt("SSB Subcarrier Spacing", (int*)&scc->ssbSubcarrierSpacing);
    
    // Frequency and bandwidth parameters
    ImGui::InputScalar("Absolute Frequency SSB", ImGuiDataType_U32, &scc->absoluteFrequencySSB);
    ImGui::InputScalar("DL Frequency Band", ImGuiDataType_U8, &scc->dl_frequencyBand);
    ImGui::InputScalar("DL Absolute Frequency Point A", ImGuiDataType_U32, &scc->dl_absoluteFrequencyPointA);
    ImGui::InputScalar("DL Offset To Carrier", ImGuiDataType_U16, &scc->dl_offsetToCarrier);
    ImGui::InputScalar("DL Subcarrier Spacing", ImGuiDataType_U8, &scc->dl_subcarrierSpacing);
    ImGui::InputScalar("DL Carrier Bandwidth", ImGuiDataType_U8, &scc->dl_carrierBandwidth);
    
    // BWP configuration
    ImGui::InputScalar("Initial DL BWP Location And Bandwidth", ImGuiDataType_U16, &scc->initialDLBWPlocationAndBandwidth);
    ImGui::InputScalar("Initial DL BWP Subcarrier Spacing", ImGuiDataType_U8, &scc->initialDLBWPsubcarrierSpacing);
    ImGui::InputScalar("Initial DL BWP Control Resource Set Zero", ImGuiDataType_U8, &scc->initialDLBWPcontrolResourceSetZero);
    ImGui::InputScalar("Initial DL BWP Search Space Zero", ImGuiDataType_U8, &scc->initialDLBWPsearchSpaceZero);
    
    // UL configuration
    ImGui::InputScalar("UL Frequency Band", ImGuiDataType_U8, &scc->ul_frequencyBand);
    ImGui::InputScalar("UL Absolute Frequency Point A", ImGuiDataType_U32, &scc->ul_absoluteFrequencyPointA);
    ImGui::InputScalar("UL Offset To Carrier", ImGuiDataType_U16, &scc->ul_offsetToCarrier);
    ImGui::InputScalar("UL Subcarrier Spacing", ImGuiDataType_U8, &scc->ul_subcarrierSpacing);
    ImGui::InputScalar("UL Carrier Bandwidth", ImGuiDataType_U8, &scc->ul_carrierBandwidth);
    ImGui::InputScalar("P Max", ImGuiDataType_S8, &scc->pMax);
    
    // UL BWP
    ImGui::InputScalar("Initial UL BWP Location And Bandwidth", ImGuiDataType_U16, &scc->initialULBWPlocationAndBandwidth);
    ImGui::InputScalar("Initial UL BWP Subcarrier Spacing", ImGuiDataType_U8, &scc->initialULBWPsubcarrierSpacing);
    
    // PRACH configuration
    ImGui::Text("PRACH Configuration");
    ImGui::InputScalar("PRACH Configuration Index", ImGuiDataType_U8, &scc->prach_ConfigurationIndex);
    ImGui::InputScalar("PRACH MSG1 FDM", ImGuiDataType_U8, &scc->prach_msg1_FDM);
    ImGui::InputScalar("PRACH MSG1 Frequency Start", ImGuiDataType_U16, &scc->prach_msg1_FrequencyStart);
    ImGui::InputScalar("Zero Correlation Zone Config", ImGuiDataType_U8, &scc->zeroCorrelationZoneConfig);
    ImGui::InputScalar("Preamble Received Target Power", ImGuiDataType_S16, &scc->preambleReceivedTargetPower);
    ImGui::InputScalar("Preamble Trans Max", ImGuiDataType_U8, &scc->preambleTransMax);
    ImGui::InputScalar("Power Ramping Step", ImGuiDataType_U8, &scc->powerRampingStep);
    ImGui::InputScalar("RA Response Window", ImGuiDataType_U8, &scc->ra_ResponseWindow);
    
    // SSB and RA configuration
    ImGui::InputScalar("SSB per RACH Occasion And CB Preambles Per SSB PR", ImGuiDataType_U8, &scc->ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR);
    ImGui::InputScalar("SSB per RACH Occasion And CB Preambles Per SSB", ImGuiDataType_U8, &scc->ssb_perRACH_OccasionAndCB_PreamblesPerSSB);
    ImGui::InputScalar("RA Contention Resolution Timer", ImGuiDataType_U8, &scc->ra_ContentionResolutionTimer);
    ImGui::InputScalar("RSRP Threshold SSB", ImGuiDataType_U8, &scc->rsrp_ThresholdSSB);
    
    // Additional PRACH parameters
    ImGui::InputScalar("PRACH Root Sequence Index PR", ImGuiDataType_U8, &scc->prach_RootSequenceIndex_PR);
    ImGui::InputScalar("PRACH Root Sequence Index", ImGuiDataType_U16, &scc->prach_RootSequenceIndex);
    ImGui::InputScalar("MSG1 Subcarrier Spacing", ImGuiDataType_U8, &scc->msg1_SubcarrierSpacing);
    ImGui::InputScalar("Restricted Set Config", ImGuiDataType_U8, &scc->restrictedSetConfig);
    ImGui::InputScalar("MSG3 Delta Preamble", ImGuiDataType_U8, &scc->msg3_DeltaPreamble);
    
    // Power control
    ImGui::InputScalar("P0 Nominal With Grant", ImGuiDataType_S16, &scc->p0_NominalWithGrant);
    ImGui::InputScalar("P0 Nominal", ImGuiDataType_S16, &scc->p0_nominal);
    
    // Uplink configuration
    ImGui::InputScalar("PUCCH Group Hopping", ImGuiDataType_U8, &scc->pucchGroupHopping);
    ImGui::InputScalar("Hopping ID", ImGuiDataType_U8, &scc->hoppingId);
    
    // Cell timing and structure
    ImGui::InputScalar("SSB Periodicity Serving Cell", ImGuiDataType_U8, &scc->ssb_periodicityServingCell);
    ImGui::InputScalar("DMRS Type A Position", ImGuiDataType_U8, &scc->dmrs_TypeA_Position);
    ImGui::InputScalar("Subcarrier Spacing", ImGuiDataType_U8, &scc->subcarrierSpacing);
    ImGui::InputScalar("Reference Subcarrier Spacing", ImGuiDataType_U8, &scc->referenceSubcarrierSpacing);
    
    // TDD configuration
    ImGui::InputScalar("DL UL Transmission Periodicity", ImGuiDataType_U8, &scc->dl_UL_TransmissionPeriodicity);
    ImGui::InputScalar("Number of Downlink Slots", ImGuiDataType_U8, &scc->nrofDownlinkSlots);
    ImGui::InputScalar("Number of Downlink Symbols", ImGuiDataType_U8, &scc->nrofDownlinkSymbols);
    ImGui::InputScalar("Number of Uplink Slots", ImGuiDataType_U8, &scc->nrofUplinkSlots);
    ImGui::InputScalar("Number of Uplink Symbols", ImGuiDataType_U8, &scc->nrofUplinkSymbols);
    
    // Power configuration
    ImGui::InputScalar("SS PBCH Block Power", ImGuiDataType_S8, &scc->ssPBCH_BlockPower);
}

// Редактор для агрегационных уровней PDCCH
void show_pdcch_aggregation_editor(int num_agg_level_candidates[]) {
    ImGui::Text("PDCCH Aggregation Level Candidates");
    for (int i = 0; i < NUM_PDCCH_AGG_LEVELS; i++) {
        char label[32];
        snprintf(label, sizeof(label), "Agg Level %d", i);
        ImGui::InputInt(label, &num_agg_level_candidates[i]);
    }
}

// Главный редактор MAC конфигурации
void show_mac_gnb_config_editor(gnb_mac_config_t *mac) {
    if (!mac) {
        return;
    }
    
    ImGui::PushID("MAC_Config");
    
    // Основные параметры
    ImGui::Text("Basic MAC Configuration");
    ImGui::InputInt("MAC ID", (int*)&mac->id);
    ImGui::InputInt("Numerology (SCS)", &mac->numerology);
    ImGui::InputInt("Min RX/TX Time", &mac->minRXTXTIME);
    
    // Serving Cell Configuration
    if (ImGui::TreeNode("Serving Cell Configuration Common")) {
        show_serving_cell_config_editor(&mac->scc);
        ImGui::TreePop();
    }
    
    // SIB1 TDA
    ImGui::InputInt("SIB1 TDA", &mac->sib1_tda);
    
    // Антенные порты
    if (ImGui::TreeNode("Antenna Ports Configuration")) {
        show_pdsch_antenna_ports_editor(&mac->pdsch_AntennaPorts);
        ImGui::InputInt("PUSCH Antenna Ports", &mac->pusch_AntennaPorts);
        ImGui::TreePop();
    }
    
    // Флаги функций
    ImGui::Text("Feature Flags");
    ImGui::Checkbox("CSI-RS Enabled", (bool*)&mac->do_CSIRS);
    ImGui::Checkbox("SRS Enabled", (bool*)&mac->do_SRS);
    ImGui::Checkbox("Force 256QAM OFF", &mac->force_256qam_off);
    ImGui::Checkbox("Force UL 256QAM OFF", &mac->force_UL256qam_off);
    ImGui::Checkbox("Use Delta MCS", (bool*)&mac->use_deltaMCS);
    ImGui::Checkbox("Disable HARQ", &mac->disable_harq);
    ImGui::Checkbox("UL full buffer (no BSR window)", &mac->ul_full_buffer);
    ImGui::InputDouble("UL BSR window scale", &mac->ul_bsr_window_scale, 0.1, 1.0, "%.2f");
    ImGui::Checkbox("SINR Measurement", &mac->do_SINR);
    ImGui::Checkbox("Keep UE stats across RLF", &mac->keep_ue_stats_on_rlf);
    ImGui::Checkbox("Disable RLF (keep UE attached)", &mac->disable_rlf);
    
    // HARQ и MIMO параметры
    ImGui::Text("HARQ and MIMO Configuration");
    ImGui::InputInt("Max MIMO Layers", &mac->maxMIMO_layers);
    ImGui::InputInt("DL HARQ Processes", &mac->num_dlharq);
    ImGui::InputInt("UL HARQ Processes", &mac->num_ulharq);
    
    // Beamforming
    ImGui::Text("Beamforming Configuration");
    ImGui::InputInt2("BF Weight Matrix Size", mac->nb_bfw);
    
    // BW List (упрощенная версия)
    if (mac->bw_list && mac->num_agg_level_candidates[0] > 0) {
        ImGui::Text("Bandwidth List (first 10 elements)");
        for (int i = 0; i < 10 && i < mac->num_agg_level_candidates[0]; i++) {
            char label[32];
            snprintf(label, sizeof(label), "BW[%d]", i);
            ImGui::InputInt(label, &mac->bw_list[i]);
        }
    }
    
    // PDCCH Aggregation Levels
    if (ImGui::TreeNode("PDCCH Aggregation Levels")) {
        show_pdcch_aggregation_editor(mac->num_agg_level_candidates);
        ImGui::TreePop();
    }
    
    // RedCap конфигурация
    if (mac->redcap) {
        if (ImGui::TreeNode("RedCap Configuration")) {
            show_redcap_config_editor(mac->redcap);
            ImGui::TreePop();
        }
    }
    
    // SSB Bitmap
    ImGui::Text("SSB Configuration");
    ImGui::InputScalar("SSB Bitmap", ImGuiDataType_U64, &mac->ssb_bitmap);
    
    // Таймеры MAC
    if (ImGui::TreeNode("MAC Timers")) {
        show_mac_timers_editor(&mac->timer_config);
        ImGui::TreePop();
    }
    
    ImGui::PopID();

}

void show_mac_ue_config_editor(ue_mac_config_t *mac) {
    if (!mac) {
        return;
    }
    ImGui::PushID("UE_MAC_Config");
    
    // Основные параметры
    ImGui::Text("UE MAC Basic Configuration");
    ImGui::InputInt("UE MAC ID", (int*)&mac->id);
    ImGui::InputInt("Numerology (SCS)", &mac->numerology);
    ImGui::InputInt("Min RX/TX Time", &mac->minRXTXTIME);
    
    // Параметры下行ного канала
    ImGui::Text("Downlink Configuration");
    ImGui::InputScalar("DL Carrier Frequency", ImGuiDataType_U64, &mac->dl_CarrierFreq);
    ImGui::InputInt("Number of DL RBs", &mac->N_RB_DL);
    
    ImGui::PopID();
}

#ifdef __cplusplus
}
#endif