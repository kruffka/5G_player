#ifndef _NR_MAC_UE_ENTITY_H_
#define _NR_MAC_UE_ENTITY_H_

#include <stdint.h>
#include "stack/mac_nr/NR_MAC_UE/mac_defs.h"

/* xorshift32 RNG для симуляции потерь TB (mac2mac SINR/BLER, см. nr_mac_api.h).
 * Определён здесь (а не в nr_mac_api.h, который включает этот заголовок),
 * чтобы избежать циклического #include: nr_mac_ue_t ниже хранит по одному
 * экземпляру на направление (DL/UL). */
typedef struct { uint32_t state; } drop_rng_t;

#define MAX_NUM_DLSCH_SEGMENTS 13
#define MAX_NUM_ULSCH_SEGMENTS MAX_NUM_DLSCH_SEGMENTS
#define MAX_DLSCH_PAYLOAD_BYTES (MAX_NUM_DLSCH_SEGMENTS*768)
#define MAX_ULSCH_PAYLOAD_BYTES (MAX_NUM_ULSCH_SEGMENTS*768)
typedef struct {
  int rsrp_dBm;
  uint8_t ri;
  uint16_t i1;
  uint8_t i2;
  uint8_t cqi;
} NR_CSIRS_meas_t;

/* ---- Б3/Б4: гейт PRACH по расписанию обхода сот + метрика обнаружения ----
 * Зачем. В сотовом обходе (beam hopping, mac_config.beam_hopping_mode == 3)
 * луч B раз за период T_ssb наводится на каждую соту. Пока луч не на своей
 * соте, UE этой соты физически не может ни принять SSB, ни быть услышанной:
 * её преамбула уходит в луч, наведённый на другую соту. Раньше UE начинала
 * RA в момент t=0 независимо от расписания — время доступа получалось равно
 * нулю «по построению» и не зависело от T_ssb.
 *
 * Состояние заполняет модель (src/sim/model.c, nr_model_prach_gate_tick()),
 * у которой уже есть и расписание (gNB->beam_info), и карта UE->сота
 * (g_ue_cell). UE-стек только читает эти поля, поэтому структуры расписания
 * не дублируются.
 *
 * При выключенных ключах (или при on_ms=0, значении по умолчанию) поля
 * инициализируются так, что ни одна ветка кода не меняет поведение старых
 * конфигов: on = 1, illum/seen_ssb не проверяются (гейт выключен),
 * t_first_* = -1 и только печатаются при discovery_report.
 */
typedef struct nr_ue_prach_gate_s {
  int    enabled;        /* mac_config.prach_gate_by_schedule (копия) */
  int    report;         /* mac_config.discovery_report (копия) */
  double on_ms;          /* момент включения UE, мс (UEs[i].on_ms); 0 = с начала */
  double now_ms;         /* текущее модельное время, мс (ставит модель) */
  int    on;             /* now_ms >= on_ms */
  int    illum;          /* луч в текущей фазе наведён на соту UE */
  int    bc_illum;       /* то же, и фаза broadcast => приём SSB возможен */
  int    seen_ssb;       /* был хотя бы один bc-визит соты UE после on_ms */
  /* ---- Двухпериодное расписание SSB/PRACH () ----
   * Если в расписании есть фазы типа 2 (prach), то Msg1 разрешается только
   * в prach-фазе своей соты И при достаточно «свежем» SSB (age >= delta).
   * prach_phase_mode = 1 — расписание двухпериодное (есть prach-фазы);
   * 0 — старое расписание (bc+data), гейт работает по-прежнему (illum). */
  int    prach_phase_mode;
  int    prach_illum;    /* теперь фаза prach и луч наведён на соту UE */
  double ssb_age_ms;     /* время с последнего bc-визита соты UE (-1 = не было) */
  double t_last_ssb_ms;  /* абсолютное время последнего bc-визита, мс */
  double delta_ms;       /* требуемый зазор bc->prach, мс (mac_config.prach_delta_ms) */
  double t_first_ssb_ms;    /* -1 = ещё не было */
  double t_first_prach_ms;  /* -1 = ещё не было */
  double t_first_access_ms; /* -1 = ещё не было */
  uint64_t ro_skipped;      /* окна RO, пропущенные из-за гейта (UE-сторона) */
} nr_ue_prach_gate_t;
typedef struct nr_mac_ue_s {
    int id;
    uint64_t dl_frequency;
    uint64_t ul_frequency;

    NR_SSB_meas_t ssb_measurements;
    int ssb_start_subcarrier;
    frequency_range_t frequency_range;
    int dmrs_TypeA_Position;
    int p_Max;
    int p_Max_alt;
    uint8_t ssb_subcarrier_offset;

    ue_mac_stats_t stats;
    dci_pdu_rel15_t def_dci_pdu_rel15[NR_MAX_SLOTS_PER_FRAME][8];

    NR_UE_L2_STATE_t state;
    int servCellIndex;
    long physCellId;
    bool get_sib1;
    bool get_otherSI[MAX_SI_GROUPS];
    NR_MIB_t *mib;

    si_schedInfo_t si_SchedInfo;
    ssb_list_info_t ssb_list;

    NR_UE_ServingCell_Info_t sc_info;
    A_SEQUENCE_OF(NR_UE_DL_BWP_t) dl_BWPs;
    A_SEQUENCE_OF(NR_UE_UL_BWP_t) ul_BWPs;
    NR_BWP_PDCCH_t config_BWP_PDCCH[MAX_NUM_BWP_UE];
    NR_ControlResourceSet_t *coreset0;
    NR_SearchSpace_t *search_space_zero;
    NR_UE_DL_BWP_t *current_DL_BWP;
    NR_UE_UL_BWP_t *current_UL_BWP;

    bool harq_ACK_SpatialBundlingPUCCH;
    bool harq_ACK_SpatialBundlingPUSCH;
    NR_Type0_PDCCH_CSS_config_t type0_PDCCH_CSS_config;
    int numerology;
    int nr_band;
    int N_RB_DL;

    long pdsch_HARQ_ACK_Codebook;

    /* Random Access */
    /// CRNTI
    uint16_t crnti;
    /// RA configuration
    RA_config_t ra;
        /// SSB index from MIB decoding
    uint8_t mib_ssb;
    uint32_t mib_additional_bits;
    /// Cell/CC (beam) the UE attaches to. 0 = CC0.
    /// Used to steer RA preamble selection toward a specific beam/CC.
    int cc_index;
    int mib_frame;
    NR_TDD_UL_DL_ConfigCommon_t *tdd_UL_DL_ConfigurationCommon;
    NR_UL_TIME_ALIGNMENT_t ul_time_alignment;

    NR_TimeAlignmentTimer_t timeAlignmentTimerCommon;
    NR_timer_t time_alignment_timer;

    frame_structure_t frame_structure;
    NR_UE_DL_HARQ_STATUS_t dl_harq_info[NR_MAX_HARQ_PROCESSES];
    NR_UE_UL_HARQ_INFO_t ul_harq_info[NR_MAX_HARQ_PROCESSES];

    ////	FAPI-like interface message
    fapi_nr_dl_config_request_t *dl_config_request;
    fapi_nr_ul_config_request_t *ul_config_request;

    ///     Interface module instances
    // nr_ue_if_module_t       *if_module;
    nr_phy_config_t         phy_config;
    // nr_synch_request_t      synch_request;
    A_SEQUENCE_OF(nr_lcordered_info_t) lc_ordered_list;
    NR_UE_SCHEDULING_INFO scheduling_info;
    NR_timer_t *data_inactivity_timer;
    
    uint32_t uecap_maxMIMO_PDSCH_layers;
    uint32_t uecap_maxMIMO_PUSCH_layers_cb;
    uint32_t uecap_maxMIMO_PUSCH_layers_nocb;
    // PUCCH closed loop power control state
    int G_b_f_c;
    bool pucch_power_control_initialized;
    int f_b_f_c;
    bool pusch_power_control_initialized;
    int delta_msg2;
    bool msg3_C_RNTI;
    NR_TAG_Id_t tag_Id;
    A_SEQUENCE_OF(NR_TAG_t) TAG_list;
    int frame;
    int slot;
    long ntn_koffset_slots;
    pthread_mutex_t dl_if;
    pthread_mutex_t ul_if;
    nr_ue_if_module_t *if_module;
    nr_csi_report_t csi_report_template[MAX_CSI_REPORTCONFIG];
    NR_CSIRS_meas_t csirs_measurements;
    int dci_format_type;
    struct nr_ue_stack_s *stack_p;
    /* UE-side RLC instance (ue->stack.rlc). Нужен MAC-пути для re-establishment
     * при RLF: инстанс RLC на UE персистентный, а gNB создаёт новый на каждый
     * attach, поэтому после RLF UE обязан сбросить состояние RLC (SN с нуля),
     * иначе он не подтверждает SN 0 нового инстанса gNB (см. nr_ue_declare_rlf). */
    struct nr_rlc_s *rlc_inst;

    /* ---- mac2mac TB/slot loss simulation (SINR/BLER), см. nr_mac_api.h ----
     * dl_bler/ul_bler: текущий BLER для направления (статика: init из
     * конфига channel_model; динамика: пересчитывается моделью раз в N
     * слотов). RNG хранится персистентно на UE, а не пересоздаётся каждый
     * раз, чтобы поток случайных чисел был воспроизводимым при фиксированном
     * seed по всей длительности симуляции. */
    double     dl_bler;
    double     ul_bler;
    drop_rng_t dl_drop_rng;
    drop_rng_t ul_drop_rng;

    /* ---- RLF: уведомление gNB о потере радиолинка ----
     * gNB сам не может детектировать пропажу UE: нет SR/PUSCH => нет
     * pusch_consecutive_dtx_cnt => ul_failure не срабатывает, и старый контекст
     * UE навсегда остаётся в connected_ue_list (до исчерпания MAX_MOBILES_PER_GNB).
     * Поэтому при объявлении RLF UE через rlf_notify() кладёт свой старый C-RNTI
     * в отложенную очередь релиза gNB (nr_mac_process_pending_rlf()).
     * Wiring (rlf_notify/serving_gnb_mac) выполняется в src/sim/model.c. */
    void (*rlf_notify)(int rnti, void *gnb_mac);
    void *serving_gnb_mac;

    bool disable_rlf;

    /* Диагностика RLF: число успешно декодированных DL MAC PDU с момента
     * последнего атача/сброса. Логируется при объявлении RLF: 0 => UE вообще
     * ничего не получал в DL после атача (проблема DL-пути/планировщика). */
    uint64_t dl_mac_pdus_ok;

    /* ---- RLF (radio link failure) watchdog ----
     * Counts down slots in UE_CONNECTED without any successfully decoded DL
     * PDSCH (reset on each successful DL reception). On expiry the UE declares
     * RLF, resets its MAC state and re-attaches from scratch (see
     * nr_ue_declare_rlf() in nr_ra_procedures.c). */
    int rlf_watchdog_slots;
    /* Сконфигурированный таймаут (в слотах): на него пере-армируется
     * rlf_watchdog_slots. Выставляется при создании MAC (конфиг UE
     * rlf_watchdog_slots, 0 = NR_UE_RLF_WATCHDOG_SLOTS). */
    int rlf_watchdog_timeout_slots;

    /* Б3/Б4: гейт PRACH по расписанию обхода + метрика обнаружения.
     * См. nr_ue_prach_gate_t выше и mac_config.prach_gate_by_schedule. */
    nr_ue_prach_gate_t prach_gate;

    /* D2: сброс DL HARQ-состояния на RA success (mac_config.ue_harq_reset_on_ra).
     * Прокидывается моделью из конфига gNB (src/sim/model.c). 0 = выключено. */
    int ue_harq_reset_on_ra;
} nr_mac_ue_t;

/* UE RLF watchdog: UL-slot ticks in UE_CONNECTED without any decoded
 * PDCCH/PDSCH before declaring RLF. 8000 UL ticks ~= 1 s sim time
 * (TDD ~half slots are UL) — matches the configured T310 (1000 ms) and
 * is still far above the ~50-slot NTN propagation delay, so it does not
 * fire spuriously during normal scheduling gaps. */
#define NR_UE_RLF_WATCHDOG_SLOTS 8000

/* Сконфигурированный таймаут watchdog (слоты), дефолт — макрос выше. */
static inline int nr_ue_rlf_watchdog_timeout(const nr_mac_ue_t *mac) {
  return mac->rlf_watchdog_timeout_slots > 0
             ? mac->rlf_watchdog_timeout_slots
             : NR_UE_RLF_WATCHDOG_SLOTS;
}

#endif // _NR_MAC_UE_ENTITY_H_