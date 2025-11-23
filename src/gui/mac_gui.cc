#include "gui_stack.h"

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
    ImGui::InputInt("Cell Barred RedCap 1Rx r17", (int*)&redcap->cellBarredRedCap1Rx_r17);
    ImGui::InputInt("Cell Barred RedCap 2Rx r17", (int*)&redcap->cellBarredRedCap2Rx_r17);
    ImGui::InputInt("Intra Freq Reselection RedCap r17", (int*)&redcap->intraFreqReselectionRedCap_r17);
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
    ImGui::InputInt("Absolute Frequency SSB", (int*)&scc->absoluteFrequencySSB);
    ImGui::InputInt("DL Frequency Band", (int*)&scc->dl_frequencyBand);
    ImGui::InputInt("DL Absolute Frequency Point A", (int*)&scc->dl_absoluteFrequencyPointA);
    ImGui::InputInt("DL Offset To Carrier", (int*)&scc->dl_offsetToCarrier);
    ImGui::InputInt("DL Subcarrier Spacing", (int*)&scc->dl_subcarrierSpacing);
    ImGui::InputInt("DL Carrier Bandwidth", (int*)&scc->dl_carrierBandwidth);
    
    // BWP configuration
    ImGui::InputInt("Initial DL BWP Location And Bandwidth", (int*)&scc->initialDLBWPlocationAndBandwidth);
    ImGui::InputInt("Initial DL BWP Subcarrier Spacing", (int*)&scc->initialDLBWPsubcarrierSpacing);
    ImGui::InputInt("Initial DL BWP Control Resource Set Zero", (int*)&scc->initialDLBWPcontrolResourceSetZero);
    ImGui::InputInt("Initial DL BWP Search Space Zero", (int*)&scc->initialDLBWPsearchSpaceZero);
    
    // UL configuration
    ImGui::InputInt("UL Frequency Band", (int*)&scc->ul_frequencyBand);
    ImGui::InputInt("UL Absolute Frequency Point A", (int*)&scc->ul_absoluteFrequencyPointA);
    ImGui::InputInt("UL Offset To Carrier", (int*)&scc->ul_offsetToCarrier);
    ImGui::InputInt("UL Subcarrier Spacing", (int*)&scc->ul_subcarrierSpacing);
    ImGui::InputInt("UL Carrier Bandwidth", (int*)&scc->ul_carrierBandwidth);
    ImGui::InputInt("P Max", (int*)&scc->pMax);
    
    // UL BWP
    ImGui::InputInt("Initial UL BWP Location And Bandwidth", (int*)&scc->initialULBWPlocationAndBandwidth);
    ImGui::InputInt("Initial UL BWP Subcarrier Spacing", (int*)&scc->initialULBWPsubcarrierSpacing);
    
    // PRACH configuration
    ImGui::Text("PRACH Configuration");
    ImGui::InputInt("PRACH Configuration Index", (int*)&scc->prach_ConfigurationIndex);
    ImGui::InputInt("PRACH MSG1 FDM", (int*)&scc->prach_msg1_FDM);
    ImGui::InputInt("PRACH MSG1 Frequency Start", (int*)&scc->prach_msg1_FrequencyStart);
    ImGui::InputInt("Zero Correlation Zone Config", (int*)&scc->zeroCorrelationZoneConfig);
    ImGui::InputInt("Preamble Received Target Power", (int*)&scc->preambleReceivedTargetPower);
    ImGui::InputInt("Preamble Trans Max", (int*)&scc->preambleTransMax);
    ImGui::InputInt("Power Ramping Step", (int*)&scc->powerRampingStep);
    ImGui::InputInt("RA Response Window", (int*)&scc->ra_ResponseWindow);
    
    // SSB and RA configuration
    ImGui::InputInt("SSB per RACH Occasion And CB Preambles Per SSB PR", (int*)&scc->ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR);
    ImGui::InputInt("SSB per RACH Occasion And CB Preambles Per SSB", (int*)&scc->ssb_perRACH_OccasionAndCB_PreamblesPerSSB);
    ImGui::InputInt("RA Contention Resolution Timer", (int*)&scc->ra_ContentionResolutionTimer);
    ImGui::InputInt("RSRP Threshold SSB", (int*)&scc->rsrp_ThresholdSSB);
    
    // Additional PRACH parameters
    ImGui::InputInt("PRACH Root Sequence Index PR", (int*)&scc->prach_RootSequenceIndex_PR);
    ImGui::InputInt("PRACH Root Sequence Index", (int*)&scc->prach_RootSequenceIndex);
    ImGui::InputInt("MSG1 Subcarrier Spacing", (int*)&scc->msg1_SubcarrierSpacing);
    ImGui::InputInt("Restricted Set Config", (int*)&scc->restrictedSetConfig);
    ImGui::InputInt("MSG3 Delta Preamble", (int*)&scc->msg3_DeltaPreamble);
    
    // Power control
    ImGui::InputInt("P0 Nominal With Grant", (int*)&scc->p0_NominalWithGrant);
    ImGui::InputInt("P0 Nominal", (int*)&scc->p0_nominal);
    
    // Uplink configuration
    ImGui::InputInt("PUCCH Group Hopping", (int*)&scc->pucchGroupHopping);
    ImGui::InputInt("Hopping ID", (int*)&scc->hoppingId);
    
    // Cell timing and structure
    ImGui::InputInt("SSB Periodicity Serving Cell", (int*)&scc->ssb_periodicityServingCell);
    ImGui::InputInt("DMRS Type A Position", (int*)&scc->dmrs_TypeA_Position);
    ImGui::InputInt("Subcarrier Spacing", (int*)&scc->subcarrierSpacing);
    ImGui::InputInt("Reference Subcarrier Spacing", (int*)&scc->referenceSubcarrierSpacing);
    
    // TDD configuration
    ImGui::InputInt("DL UL Transmission Periodicity", (int*)&scc->dl_UL_TransmissionPeriodicity);
    ImGui::InputInt("Number of Downlink Slots", (int*)&scc->nrofDownlinkSlots);
    ImGui::InputInt("Number of Downlink Symbols", (int*)&scc->nrofDownlinkSymbols);
    ImGui::InputInt("Number of Uplink Slots", (int*)&scc->nrofUplinkSlots);
    ImGui::InputInt("Number of Uplink Symbols", (int*)&scc->nrofUplinkSymbols);
    
    // Power configuration
    ImGui::InputInt("SS PBCH Block Power", (int*)&scc->ssPBCH_BlockPower);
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
    ImGui::Checkbox("SINR Measurement", &mac->do_SINR);
    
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