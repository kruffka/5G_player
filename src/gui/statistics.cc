#include "imgui.h"
#include <vector>
#include <string>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <random>

// -----------------------------------------------------------------------------------------------------------------
// Структуры данных (Пример того, как данные приходят из ядра gNB)
// -----------------------------------------------------------------------------------------------------------------
struct MAC_Core_Metrics {
    // Timing Advance
    float taValue_us;             // текущий TA в мкс
    float taDriftRate_us_per_s;   // дрейф TA
    float taCommandRate_Hz;       // частота команд TA
    float taError_us;             // ошибка отслеживания

    // HARQ
    float harqRTT_ms;
    int   harqReTxCount;
    int   harqFailureCause;       // 0: None, 1: Timeout, 2: MaxReTx
    int   harqProcessState;       // 0: Idle, 1: Pending, 2: Active, 3: Suspended
    float harqAckDelay_ms;

    // Ошибки управления
    float dciFalseAlarmRate_perc;
    float nackToAckErrorRate_perc;

    // Планировщик
    float srToGrantDelay_ms;
    float schedulingOpportunityGap_ms;
    int   mcsIndex;
    int   rbAllocated;
    float dlBufferAge_ms;
    float ulBufferAge_ms;

    // Адаптация к задержке
    int k_offset_slots;
};

struct Cell_Resource_Metrics {
    float prbUtilization_total;
    float prbUtilization_data;
    float prbUtilization_empty;
    float spectralEfficiency_DL_bps_per_Hz;
    float spectralEfficiency_UL_bps_per_Hz;
    float spectralEfficiency_per_UE;
    float spectralEfficiency_loss_due_to_guard;
    float jainFairnessIndex;
};

struct Beam_UE_Group_Metrics {
    float differentialDelay_ms; // Разница RTT между крайними UE в луче
    int activeUEs;
};

// Условная "статическая" база данных UE для демонстрации
static std::vector<int> ueIdList;
static int selectedUEId = -1;
static char ueFilterBuffer[64] = "";

// Переменные для хранения метрик (в реальном проекте это будут указатели на память ядра или callback-функции)
static MAC_Core_Metrics dummyUEMetrics;
static Cell_Resource_Metrics cellMetrics;
static Beam_UE_Group_Metrics beamMetrics;

// -----------------------------------------------------------------------------------------------------------------
// Вспомогательные функции для рисования
// -----------------------------------------------------------------------------------------------------------------
static void SetupDemoData() {
    // Генерация демо-списка UE (например, 150 UE в луче)
    static bool initialized = false;
    if (!initialized) {
        ueIdList.clear();
        for (int i = 1; i <= 150; ++i) ueIdList.push_back(i);
        std::sort(ueIdList.begin(), ueIdList.end());
        initialized = true;
    }

    // Случайные статические данные для примера
    dummyUEMetrics.taValue_us = 2.45f;
    dummyUEMetrics.taDriftRate_us_per_s = 0.01f;
    dummyUEMetrics.taCommandRate_Hz = 200.0f;
    dummyUEMetrics.taError_us = 0.05f;
    dummyUEMetrics.harqRTT_ms = 45.2f;
    dummyUEMetrics.harqReTxCount = 1;
    dummyUEMetrics.harqFailureCause = 0;
    dummyUEMetrics.harqProcessState = 2;
    dummyUEMetrics.harqAckDelay_ms = 12.5f;
    dummyUEMetrics.dciFalseAlarmRate_perc = 2.1f;
    dummyUEMetrics.nackToAckErrorRate_perc = 0.5f;
    dummyUEMetrics.srToGrantDelay_ms = 8.3f;
    dummyUEMetrics.schedulingOpportunityGap_ms = 25.0f;
    dummyUEMetrics.mcsIndex = 14;
    dummyUEMetrics.rbAllocated = 12;
    dummyUEMetrics.dlBufferAge_ms = 5.0f;
    dummyUEMetrics.ulBufferAge_ms = 11.0f;
    dummyUEMetrics.k_offset_slots = 560;

    cellMetrics.prbUtilization_total = 78.5f;
    cellMetrics.prbUtilization_data = 65.2f;
    cellMetrics.prbUtilization_empty = 13.3f;
    cellMetrics.spectralEfficiency_DL_bps_per_Hz = 3.2f;
    cellMetrics.spectralEfficiency_UL_bps_per_Hz = 1.8f;
    cellMetrics.spectralEfficiency_per_UE = 0.8f;
    cellMetrics.spectralEfficiency_loss_due_to_guard = 0.4f;
    cellMetrics.jainFairnessIndex = 0.85f;

    beamMetrics.differentialDelay_ms = 10.5f;
    beamMetrics.activeUEs = ueIdList.size();
}

// Отображение цветного индикатора состояния
static void StateIndicator(int state) {
    switch (state) {
    case 0: ImGui::TextColored(ImVec4(0.5f,0.5f,0.5f,1.0f), "Idle"); break;
    case 1: ImGui::TextColored(ImVec4(1.0f,0.8f,0.0f,1.0f), "Pending"); break;
    case 2: ImGui::TextColored(ImVec4(0.0f,1.0f,0.0f,1.0f), "Active"); break;
    case 3: ImGui::TextColored(ImVec4(1.0f,0.0f,0.0f,1.0f), "Suspended"); break;
    default: ImGui::Text("Unknown");
    }
}

static const char* FailureCauseStr(int cause) {
    switch (cause) {
    case 0: return "None";
    case 1: return "Timeout";
    case 2: return "MaxReTx";
    default: return "Invalid";
    }
}

// -----------------------------------------------------------------------------------------------------------------
// Главная функция отрисовки вкладки MAC / PHY NTN
// -----------------------------------------------------------------------------------------------------------------
void RenderNTN_MAC_Tab() {
    SetupDemoData();

    // --- Верхняя панель: выбор UE ---
    ImGui::Text("UE Selection (gNB Scope)");
    ImGui::SameLine();
    ImGui::PushItemWidth(150);
    ImGui::InputText("Filter", ueFilterBuffer, IM_ARRAYSIZE(ueFilterBuffer));
    ImGui::SameLine();
    if (ImGui::Button("Clear")) {
        ueFilterBuffer[0] = '\0';
        selectedUEId = -1;
    }
    ImGui::SameLine();
    ImGui::Text("Active UEs in beam: %d", beamMetrics.activeUEs);
    ImGui::SameLine();
    ImGui::ProgressBar(beamMetrics.activeUEs / 200.0f, ImVec2(-1,0), "Load");

    // Combo box с фильтрацией
    std::string currentUEStr = (selectedUEId > 0) ? ("UE #" + std::to_string(selectedUEId)) : "Select a UE...";
    if (ImGui::BeginCombo("##UECombo", currentUEStr.c_str())) {
        std::string filter(ueFilterBuffer);
        for (int id : ueIdList) {
            if (!filter.empty()) {
                std::string idStr = std::to_string(id);
                if (idStr.find(filter) == std::string::npos)
                    continue;
            }
            std::string label = "UE #" + std::to_string(id);
            if (ImGui::Selectable(label.c_str(), selectedUEId == id)) {
                selectedUEId = id;
                // Здесь в реальном проекте происходит запрос метрик конкретного UE
            }
        }
        ImGui::EndCombo();
    }
    ImGui::Separator();

    if (selectedUEId <= 0) {
        ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.0f, 1.0f), "Select a UE to see detailed per-UE metrics (MAC/HARQ).");
        // Все равно показываем агрегированную статистику соты/луча
    }

    // --- Основной layout с вкладками/колонками ---
    ImGui::Columns(2, "ntn_mac_cols", true);

    // Левая колонка: Метрики конкретного UE (если выбран)
    ImGui::BeginChild("UE_Metrics", ImVec2(0, 0), true);
    if (selectedUEId > 0) {
        ImGui::Text("UE #%d Metrics", selectedUEId);
        ImGui::Separator();

        // --- Timing Advance (TA) ---
        if (ImGui::CollapsingHeader("Timing Advance", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Text("TA Value: %.2f us", dummyUEMetrics.taValue_us);
            ImGui::Text("TA Drift Rate: %.4f us/s", dummyUEMetrics.taDriftRate_us_per_s);
            ImGui::Text("TA Command Rate: %.1f Hz", dummyUEMetrics.taCommandRate_Hz);
            ImGui::Text("TA Error: %.3f us", dummyUEMetrics.taError_us);
        }

        // --- HARQ ---
        if (ImGui::CollapsingHeader("HARQ", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Text("RTT: %.2f ms", dummyUEMetrics.harqRTT_ms);
            ImGui::Text("ReTx Count: %d", dummyUEMetrics.harqReTxCount);
            ImGui::Text("Ack Delay: %.2f ms", dummyUEMetrics.harqAckDelay_ms);

            ImGui::Text("Process State: "); ImGui::SameLine();
            StateIndicator(dummyUEMetrics.harqProcessState);

            ImGui::Text("Failure Cause: "); ImGui::SameLine();
            if (dummyUEMetrics.harqFailureCause != 0)
                ImGui::TextColored(ImVec4(1,0.3f,0.3f,1), "%s", FailureCauseStr(dummyUEMetrics.harqFailureCause));
            else
                ImGui::Text("None");
        }

        // --- Ошибки управления (DC) ---
        if (ImGui::CollapsingHeader("Control Errors (PDCCH)", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Text("DCI False Alarm: %.2f %%", dummyUEMetrics.dciFalseAlarmRate_perc);
            ImGui::Text("NACK->ACK Error: %.2f %%", dummyUEMetrics.nackToAckErrorRate_perc);
            if (dummyUEMetrics.dciFalseAlarmRate_perc > 5.0f)
                ImGui::TextColored(ImVec4(1,0,0,1), "High false alarm rate! Check SINR/Doppler.");
        }

        // --- Планировщик ---
        if (ImGui::CollapsingHeader("Scheduler", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Text("SR to Grant Delay: %.2f ms", dummyUEMetrics.srToGrantDelay_ms);
            ImGui::Text("Scheduling Opp. Gap: %.2f ms", dummyUEMetrics.schedulingOpportunityGap_ms);
            ImGui::Text("MCS Index: %d", dummyUEMetrics.mcsIndex);
            ImGui::Text("RB Allocated: %d", dummyUEMetrics.rbAllocated);
            ImGui::Text("DL Buffer Age: %.2f ms", dummyUEMetrics.dlBufferAge_ms);
            ImGui::Text("UL Buffer Age: %.2f ms", dummyUEMetrics.ulBufferAge_ms);
        }

        // --- K_offset ---
        if (ImGui::CollapsingHeader("Delay Adaptation", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Text("K_offset: %d slots", dummyUEMetrics.k_offset_slots);
            if (dummyUEMetrics.k_offset_slots > 600)
                ImGui::TextColored(ImVec4(1,0.8f,0,1), "Large K_offset (GEO-like)");
        }
    } else {
        ImGui::Text("No UE selected.");
    }
    ImGui::EndChild();

    // Переход ко второй колонке
    ImGui::NextColumn();

    // Правая колонка: Агрегированные метрики соты/луча
    ImGui::BeginChild("Cell_Beam_Metrics", ImVec2(0, 0), true);

    // --- Эффективность ресурсов ---
    if (ImGui::CollapsingHeader("Resource Efficiency", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Text("PRB Utilization (Total): %.1f%%", cellMetrics.prbUtilization_total);
        ImGui::ProgressBar(cellMetrics.prbUtilization_total / 100.0f, ImVec2(-1,0));
        ImGui::Text("  Data: %.1f%%", cellMetrics.prbUtilization_data);
        ImGui::SameLine();
        ImGui::TextColored(cellMetrics.prbUtilization_empty > 10.0f ? ImVec4(1,0.3f,0.3f,1) : ImVec4(0.7f,0.7f,0.7f,1),
            "Empty/Unused: %.1f%%", cellMetrics.prbUtilization_empty);

        ImGui::Separator();
        ImGui::Text("Spectral Efficiency DL: %.2f bps/Hz", cellMetrics.spectralEfficiency_DL_bps_per_Hz);
        ImGui::Text("Spectral Efficiency UL: %.2f bps/Hz", cellMetrics.spectralEfficiency_UL_bps_per_Hz);
        ImGui::Text("Per-UE Avg Eff.: %.3f bps/Hz", cellMetrics.spectralEfficiency_per_UE);
        ImGui::Text("Eff. Loss (Guard): %.3f bps/Hz", cellMetrics.spectralEfficiency_loss_due_to_guard);
    }

    // --- Справедливость ---
    if (ImGui::CollapsingHeader("Fairness (Jain Index)", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Text("Jain Index (window ~2-3xRTT): %.3f", cellMetrics.jainFairnessIndex);
        float jainFair = cellMetrics.jainFairnessIndex;
        ImVec4 color = (jainFair > 0.9f) ? ImVec4(0,1,0,1) : (jainFair > 0.7f ? ImVec4(1,0.8f,0,1) : ImVec4(1,0,0,1));
        ImGui::TextColored(color, "Status: %s", jainFair > 0.9f ? "Excellent" : (jainFair > 0.7f ? "Moderate" : "Starvation"));
        ImGui::ProgressBar(jainFair, ImVec2(-1,0));
    }

    // --- Много-UE метрики луча ---
    if (ImGui::CollapsingHeader("Beam Multi-UE Metrics (NTN)", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Text("Differential Delay (edge-to-edge): %.2f ms", beamMetrics.differentialDelay_ms);
        if (beamMetrics.differentialDelay_ms > 8.0f) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1,0.5f,0,1), "Large beam footprint! Check RACH Window.");
        }
        ImGui::Text("Active UEs: %d", beamMetrics.activeUEs);
        ImGui::Separator();
        ImGui::TextWrapped("Note: Window for fairness and scheduling adapted to RTT (GEO ~1200ms). Guard bands and K_offset compensate differential delay.");
    }

    // --- Глобальное состояние gNB (можно добавить) ---
    ImGui::Separator();
    ImGui::Text("gNB NTN Mode: Transparent");
    ImGui::SameLine();
    ImGui::TextDisabled("(c) 5G NTN Profiler");

    ImGui::EndChild();

    ImGui::Columns(1);
}