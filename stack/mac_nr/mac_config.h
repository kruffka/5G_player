#ifndef _MAC_CONFIG_H_
#define _MAC_CONFIG_H_

#include <stdint.h>
#include <stdbool.h>
#include "stack/mac_nr/NR_MAC_COMMON/platform_types.h"

/* configuration of NR RLC, coming from configuration file */
typedef struct {
  struct {
    int t_poll_retransmit;
    int t_reassembly;
    int t_status_prohibit;
    int poll_pdu;
    int poll_byte;
    int max_retx_threshold;
    int sn_field_length;
  } srb;
  struct {
    int t_poll_retransmit;
    int t_reassembly;
    int t_status_prohibit;
    int poll_pdu;
    int poll_byte;
    int max_retx_threshold;
    int sn_field_length;
  } drb_am;
  struct {
    int t_reassembly;
    int sn_field_length;
  } drb_um;
} nr_rlc_configuration_t;


typedef struct nr_pdsch_AntennaPorts_t {
  int N1;
  int N2;
  int XP;
} nr_pdsch_AntennaPorts_t;

typedef struct nr_mac_timers {
  int sr_ProhibitTimer;
  int sr_TransMax;
  int sr_ProhibitTimer_v1700;
  int t300;
  int t301;
  int t310;
  int n310;
  int t311;
  int n311;
  int t319;
} nr_mac_timers_t;

typedef struct nr_redcap_config {
  int8_t cellBarredRedCap1Rx_r17;
  int8_t cellBarredRedCap2Rx_r17;
  uint8_t intraFreqReselectionRedCap_r17;
} nr_redcap_config_t;
typedef struct {
    long physCellId;
    long n_TimingAdvanceOffset;
    long ssbSubcarrierSpacing;

    uint32_t absoluteFrequencySSB;
    uint16_t dl_frequencyBand;
    uint32_t dl_absoluteFrequencyPointA;
    uint16_t dl_offsetToCarrier;
    uint8_t dl_subcarrierSpacing;
    uint8_t dl_carrierBandwidth;
    uint16_t initialDLBWPlocationAndBandwidth;
    uint8_t initialDLBWPsubcarrierSpacing;
    uint8_t initialDLBWPcontrolResourceSetZero;
    uint8_t initialDLBWPsearchSpaceZero;
    uint16_t ul_frequencyBand;
    uint32_t ul_absoluteFrequencyPointA;
    uint16_t ul_offsetToCarrier;
    uint8_t ul_subcarrierSpacing;
    uint8_t ul_carrierBandwidth;
    int8_t pMax;
    uint16_t initialULBWPlocationAndBandwidth;
    uint8_t initialULBWPsubcarrierSpacing;
    uint8_t prach_ConfigurationIndex;
    uint8_t prach_msg1_FDM;
    uint16_t prach_msg1_FrequencyStart;
    uint8_t zeroCorrelationZoneConfig;
    int16_t preambleReceivedTargetPower;
    uint8_t preambleTransMax;
    uint8_t powerRampingStep;
    uint8_t ra_ResponseWindow;
    uint8_t ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR;
    uint8_t ssb_perRACH_OccasionAndCB_PreamblesPerSSB;
    uint8_t ra_ContentionResolutionTimer;
    uint8_t rsrp_ThresholdSSB;
    uint8_t prach_RootSequenceIndex_PR;
    uint16_t prach_RootSequenceIndex;
    uint8_t msg1_SubcarrierSpacing;
    uint8_t restrictedSetConfig;
    uint8_t msg3_DeltaPreamble;
    int16_t p0_NominalWithGrant;
    uint8_t pucchGroupHopping;
    uint8_t hoppingId;
    int16_t p0_nominal;
    uint8_t ssb_periodicityServingCell;
    uint8_t dmrs_TypeA_Position;
    uint8_t subcarrierSpacing;
    uint8_t referenceSubcarrierSpacing;
    uint8_t dl_UL_TransmissionPeriodicity;
    uint8_t nrofDownlinkSlots;
    uint8_t nrofDownlinkSymbols;
    uint8_t nrofUplinkSlots;
    uint8_t nrofUplinkSymbols;
    int8_t ssPBCH_BlockPower;
} NRconfig_servingCellConfigCommon_t;
 
typedef struct {
  int id;
  int scs;
  int location_and_bw;
} nr_bwp_config_t;

typedef struct {
int dl_FreqDensity0_0;
int dl_FreqDensity1_0;
int dl_TimeDensity0_0;
int dl_TimeDensity1_0;
int dl_TimeDensity2_0;
int dl_EpreRatio_0;
int dl_ReOffset_0;
int ul_FreqDensity0_0;
int ul_FreqDensity1_0;
int ul_TimeDensity0_0;
int ul_TimeDensity1_0;
int ul_TimeDensity2_0;
int ul_ReOffset_0;
int ul_MaxPorts_0;
int ul_Power_0;
} nr_ptrs_config_t;

typedef enum {
  SSB_RSRP,
  CRI_RSRP,
  SSB_SINR,
} nr_config_report_type_t;
/* NTN ephemeris (SIB19) — encoded ASN.1 integers (decoded as value * scale on UE) */
typedef struct {
    int64_t positionX_r17;
    int64_t positionY_r17;
    int64_t positionZ_r17;
    int64_t velocityVX_r17;
    int64_t velocityVY_r17;
    int64_t velocityVZ_r17;
    int kmac_r17;            // K_mac
    int ntn_UlSyncValidityDuration_r17; // [мс]
    int ta_Common_r17;       // [мкс]
    int ta_CommonDrift_r17;  // [мкс/с]
    int ta_CommonDriftVariant_r17; // [мкс/с²]
} nr_ntn_ephemeris_config_t;

/* Обслуживаемая сота (H3) в конфигурации gNB: позиция центра, закреплённый луч
 * и время обслуживания (сек). Используется картой NTN для отображения лучей. */
#define MAX_CONFIG_BEAM_CELLS 16
typedef struct {
    double lat;        // широта центра соты, градусы
    double lon;        // долгота центра соты, градусы
    int beam;          // индекс луча 0..num_beams-1 (-1 = назначить автоматически)
    double time_s;     // время обслуживания, сек (-1 = всегда)
} nr_beam_cell_config_t;

/* Максимальное число компонентных несущих (CC) в конфигурации: один CC на луч/соту */
#define MAX_CC_CONFIG 4

typedef struct mac_config_s {
    uint32_t id;
    int numerology; // scs
    int minRXTXTIME;
    int enable_TCI;
    nr_ptrs_config_t *ptrs_cfg; // TODO!
    NRconfig_servingCellConfigCommon_t scc;
    /// Число компонентных несущих (1..MAX_CC_CONFIG). scc всегда является CC0.
    int num_cc;
    /// Дополнительные CC (scc_list[0] == scc). Каждый CC — независимая сота
    /// со своим PCI и частотным планом.
    NRconfig_servingCellConfigCommon_t scc_list[MAX_CC_CONFIG];
    int sib1_tda;
    nr_pdsch_AntennaPorts_t pdsch_AntennaPorts;
    int pusch_AntennaPorts;
    int do_CSIRS;
    int do_SRS;
    bool force_256qam_off;
    bool force_UL256qam_off;
    bool use_deltaMCS;
    int maxMIMO_layers;
    bool disable_harq;
    /// Границы MCS для индивидуальных UE (планировщик), из конфига
    int dl_min_mcs;
    int dl_max_mcs;
    int ul_min_mcs;
    int ul_max_mcs;
    nr_mac_timers_t timer_config;
    int num_dlharq;
    int num_ulharq;
    /// Число раундов HARQ (попыток внутри одного процесса). Дефолт 4.
    /// Максимум 8 - ограничено массивом rounds[8] в статистике MAC.
    /// При disable_harq принудительно становится 1 (без ретрансмиссий).
    int dl_harq_rounds;
    int ul_harq_rounds;
    /// Вкл/выкл адаптивной MCS по BLER (отдельно для DL и UL).
    /// Только эти флаги управляют адаптивной MCS в планировщике (не зависят
    /// от harq_round_max / disable_harq). По умолчанию (нет в конфиге) —
    /// включена, если не disable_harq (сохраняет прежнее поведение).
    bool adaptive_mcs_dl;
    bool adaptive_mcs_ul;
    /// UL: снятие/ослабление окна "BSR vs уже выданное"
    /// (estimated_ul_buffer - sched_ul_bytes), из-за которого UL-гранты идут
    /// пачками и утилизация PRB держится ~20% даже при full-buffer у UE (в
    /// отличие от DL, который всегда в потолке). Ключи в JSON mac_config gNB:
    ///   ul_full_buffer = true — окно убрано: gNB выдаёт максимальный UL-грант
    ///                           каждый слот, игнорируя BSR (UL грузится как DL);
    ///   ul_bsr_window_scale    — множитель окна: > 1.0 ослабляет (окно шире),
    ///                            1.0 (по умолчанию) = штатное поведение.
    /// Оба ключа опциональны; по умолчанию логика планировщика не меняется.
    bool ul_full_buffer;
    double ul_bsr_window_scale;
    /// Целевая полоса BLER первой попытки для адаптивной MCS (доли 0..1).
    /// Задаётся в JSON ключами dl_bler_lower/dl_bler_upper/ul_bler_lower/
    /// ul_bler_upper (по отдельности). Значение < 0 = не задано, тогда:
    ///   disable_harq: [0.02, 0.08] — HARQ-ретраксов нет, RLC должен успевать
    ///                  добивать потери сам, высокая первая-попытка BLER
    ///                  (старые [0.15, 0.35]) приводит к ложному RLF;
    ///   HARQ включён:  legacy [0.15, 0.35].
    float dl_bler_lower;
    float dl_bler_upper;
    float ul_bler_lower;
    float ul_bler_upper;
    /// beamforming weight matrix size
    int nb_bfw[2];
    int32_t *bw_list;
    int bw_list_size;
    /// analogue multi-beam configuration (0/1 = disabled, 2..MAX_NUM_BEAM_PERIODS = number of beams)
    int beam_num;
    /// beam duration in slots; must divide the number of slots per frame (0 = auto)
    int beam_duration;
    /// список обслуживаемых сот (H3) с привязкой к лучам и временем обслуживания
    int num_beam_cells;
    nr_beam_cell_config_t beam_cells[MAX_CONFIG_BEAM_CELLS];
    // BWP information
    int num_additional_bwps;
    int first_active_bwp;
    nr_bwp_config_t bwp_config[4];
    int num_agg_level_candidates[NUM_PDCCH_AGG_LEVELS];
    nr_redcap_config_t *redcap;
    bool do_SINR;
    int cellSpecificKoffset_r17;
    /* Режим задержки NTN-канала (из конфига `ntn_delay_mode`, строка):
     * 0 - "none"    : задержки нет,
     * 1 - "static"  : по наклонной дальности на инициализации, фиксируется,
     * 2 - "dynamic" : пересчёт по орбите каждый слот (округление до слота вверх),
     * -1 - авто      : выводится из cellSpecificKoffset_r17 (по умолчанию). */
    int ntn_delay_mode;
    /* Сохранять накопленную per-UE статистику (counters.ue_stats[uid]) через
     * RLF / повторный attach. По умолчанию (false) слот ue_stats[uid] сбрасывается
     * при освобождении UE - иначе uid переиспользуется (линейный распределитель
     * по младшему свободному биту) и аккумуляторы BLER/SINR разных циклов
     * «склеиваются». При true аккумуляторы продолжают накапливаться, позволяя
     * наблюдать историю через несколько RLF-циклов одного UE. */
    bool keep_ue_stats_on_rlf;
    /* Отключает фактический релиз UE при RLF (например при достижении max
     * retx threshold). При true UE остаётся в connected_ue_list и продолжает
     * обмениваться с gNB, однако каждый эпизод RLF ВСЁ РАВНО засчитывается в
     * счётчик "RLF events (max RLC retx)". Т.к. UE не освобождается, его
     * per-entity stats.rlf_events суммируются в таблице напрямую, а защёлка
     * rlf_reported сбрасывается после каждого эпизода - поэтому следующий
     * max-retx снова даёт +1 к счётчику (каждый раз с нового эпизода). */
    bool disable_rlf;
    uint64_t ssb_bitmap;
    nr_config_report_type_t report_type;
    int max_num_rsrp;

    // SIB19 NTN ephemeris (from config)
    nr_ntn_ephemeris_config_t ntn_ephemeris;

} gnb_mac_config_t;


typedef struct ue_mac_config_s {
    uint32_t id;
    int numerology; // scs
    int minRXTXTIME;

    uint64_t dl_CarrierFreq;
    int N_RB_DL;
    /// Число CC, известных UE (1..MAX_CC_CONFIG). dl_CarrierFreq/N_RB_DL — CC0.
    int num_cc;
    /// Частоты/полосы по CC (cc_list[i][0] == dl_CarrierFreq/N_RB_DL)
    uint64_t dl_CarrierFreq_list[MAX_CC_CONFIG];
    int N_RB_DL_list[MAX_CC_CONFIG];
    /// Индекс соты (CC), к которой подключается UE: 0..num_cc-1 (по умолчанию 0)
    int cc_index;
    /// UE RLF watchdog: сколько слотов без успешного DL (PDCCH/PDSCH) в
    /// UE_CONNECTED ждать до объявления RLF/re-attach. 0 = дефолт
    /// NR_UE_RLF_WATCHDOG_SLOTS (8000). Ключ в JSON: rlf_watchdog_slots.
    int rlf_watchdog_slots;
} ue_mac_config_t;

#endif // _MAC_CONFIG_H_
