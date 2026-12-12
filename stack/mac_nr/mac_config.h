#ifndef _MAC_CONFIG_H_
#define _MAC_CONFIG_H_

#include <stdint.h>
#include <stdbool.h>
#include "stack/mac_nr/NR_MAC_COMMON/platform_types.h"
#include "stack/mac_nr/NR_MAC_COMMON/nr_common.h"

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
    /// Расширенное окно RAR (Rel-17 `ra-ResponseWindow-v1700`): 0 = выключено (используется `ra_ResponseWindow`), иначе — длина
    /// окна в СЛОТАХ из набора {240, 320, 640, 960, 1280, 1920, 2560}. Нужно для
    /// out-of-sample MEO/GEO: при 8000 км односторонняя задержка ≈ 213 слотов, а
    /// штатное окно (sl80 + K_offset) короче удвоенной односторонней, поэтому RAR
    /// «не успевает» и UE уходит в preambleTransMax → RLF. Значение доставляется
    /// в UE стандартным путём (поле ext2 RRC `ra-ResponseWindow-v1700`), поэтому
    /// UE-сторона уже умеет его обрабатывать без правок.
    int ra_ResponseWindow_v1700_slots;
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
/* Предел числа обслуживаемых сот. Поднят с 16 для задач обхода сот (beam
 * hopping): при реалистичном пятне покрытия LEO сот сотни, и кампания
 * «сколько времени луч тратит на обязательную программу пустых сот» требует
 * списка в тысячи элементов. 32 байта на соту => 4096 сот = 128 КБ на gNB,
 * что для конфигурации приемлемо. */
#define MAX_CONFIG_BEAM_CELLS 4096
typedef struct {
    double lat;        // широта центра соты, градусы
    double lon;        // долгота центра соты, градусы
    int beam;          // индекс луча 0..num_beams-1 (-1 = назначить автоматически)
    double time_s;     // время обслуживания, сек (-1 = всегда)
    int    active;     // 1 = в соте есть абоненты (для расписания обхода)
} nr_beam_cell_config_t;

/* --- SDM: многолучевое разделение (space division multiplexing). -------------
 * Задаётся вложенным объектом "sdm" внутри "beam_config" (допустим и верхний
 * уровень, ключ "sdm" в mac_config). Отсутствие объекта или mode = 0 => SDM
 * выключен, метрики канала считаются по прежней модели (совместимость, 1 луч —
 * бит-в-бит прежние значения). Поля:
 *   mode            0 = off, 1 = SDM с межлучевыми помехами;
 *   activity        "slot" (по умолчанию) — доля занятых PRB текущего слота,
 *                   "ewma" — сглаженная занятость полосы (ewma_alpha);
 *   n_az, n_el      размер антенной решётки (число элементов) — для G_max =
 *                   10log10(n_az*n_el*eta) (только репортинг/логи);
 *   eta             КИП решётки (0 < eta <= 1);
 *   theta_3db_deg   ширина луча по половинной мощности, градусы;
 *   sll_db          уровень боковых лепестков (положительное число дБ);
 *   iso_extra_db    дополнительная (цифровая) изоляция между лучами, дБ;
 *   fallback_radius_km радиус синтетического кольца лучей для лучей, не покрытых
 *                   beam_cells (<= 0 => авто: 0.5 разброса UE, минимум 100 км);
 *   beam_hyst_db    гистерезис переключения UE между лучами по RSRP, дБ;
 *   rsrp_report     1 (по умолчанию) — синтезировать SSB-RSRP-отчёт для
 *                   штатной процедуры beam_selection_procedures().
 * -------------------------------------------------------------------------- */
typedef struct {
    int    mode;
    int    activity_ewma;
    int    n_az;
    int    n_el;
    double eta;
    double theta_3db_deg;
    double sll_db;
    double iso_extra_db;
    double ewma_alpha;
    double fallback_radius_km;
    double beam_hyst_db;
    int    rsrp_report;
    int    load_aware;
    double load_sinr_margin_db;
    int    freq_reuse;   /* 0 = full reuse (все лучи на всей полосе), 1 = orthogonal */
    int    csi_with_interf; /* 1 = честный CQI видит межлучевую помеху (I8); 0 = чистый линк-бюджет */
    int    interf_correct;  /* I7: 1 = CSI следит за чистым каналом, помеха гранта вычитается в правиле MCS; 0 = off */
    int    interf_per_prb;  /* I5: 1 = помеха по фактическому пересечению PRB гранта (не по доле полосы); 0 = wideband activity */
    int    sfr_enabled;     /* SFR: 1 = краевые UE обслуживаются в «чистой» зоне (без межлучевой помехи) */
    double sfr_edge_roll_db;/* SFR: порог rolloff своего луча, дБ (≤ порога => краевой UE) */
    double sfr_frac;        /* SFR: доля полосы на защищённую зону одного луча (для аналитики/разметки) */
} nr_sdm_config_t;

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
    /// --- BSR age/rate и общая fairness DL/UL (новый режим) ------------
    /// ul_bsr_age_comp: компенсировать возраст BSR оценкой темпа прихода:
    ///   B_hat = B_bsr + rate_ewma * age - sched_ul_bytes + margin.
    /// ul_bsr_margin_bytes — статический запас к B_hat (байты), 0 = без запаса.
    /// joint_fairness: знаменатель PF в DL и UL — общая скорость UE
    ///   dl_thr_ue + kappa * ul_thr_ue; kappa задаёт масштаб UL/DL.
    /// Все ключи выключены по умолчанию, поведение прежних прогонов не меняется.
    bool ul_bsr_age_comp;
    double ul_bsr_margin_bytes;
    int ul_bsr_age_max_slots;
    /// --- Delay-aware adaptive grant (DAAG, новый режим) ----------------
    /// ul_pred_grant_mode: 0 = off; 1 = прогноз объёма по RTT:
    ///   B_eff = max(0, max(B_remaining, lambda * H_rtt)
    ///                   - sched_ul_bytes + margin).
    /// B_remaining — текущий estimated_ul_buffer (он уже уменьшается при
    /// приёме данных, поэтому served повторно не вычитается).
    /// Сумма B_remaining и lambda*H не используется: при большом BSR она даёт
    /// пере-грант; max оставляет запас только когда очередь меньше ожидаемого
    /// прихода за RTT.
    /// H_rtt = ul_pred_horizon_rtt * 2 * cellSpecificKoffset_slots.
    /// lambda — EWMA фактического полезного UL-потока (байт/слот) с окном
    /// ul_pred_rate_tau_ms (0 => историческое окно ~125 мс).
    /// Все ключи по умолчанию выключены/нейтральны, поведение старых прогонов
    /// не меняется.
    int ul_pred_grant_mode;
    double ul_pred_rate_tau_ms;
    double ul_pred_horizon_rtt;
    double ul_pred_margin_bytes;
    bool joint_fairness;
    double joint_fairness_kappa;
    /// --- Проактивный минимальный UL-грант («keep-alive grant») ----------------
    /// В NTN при пустом UL-буфере UE обязан сначала попросить ресурс (SR/BSR),
    /// а запрос и ответ стоят порядка RTT: первый байт всплеска ждёт ~RTT
    /// (см. описание метрики). Планировщик вместо этого периодически выдаёт
    /// малый грант тем UE, которые с высокой вероятностью активны, а долю
    /// «пустых» грантов удерживает онлайн-корректором по цели w*.
    /// Ключи в JSON mac_config gNB:
    ///   ul_min_grant_mode: 0 = off (штатное поведение), 1 = только «поллинг»
    ///     (минимальный грант по предсказанию активности), 2 = + STATUS-минимум
    ///     для UE с активным DL AM-потоком (нужен для канала обратной связи RLC);
    ///   ul_min_grant_prd   — период минимального гранта T_min, слоты;
    ///   ul_min_grant_prb   — размер T_min-гранта, PRB (>= nr_mac->min_grant_prb);
    ///   ul_proactive_w_target — целевая доля «пустых» грантов w* (0..1);
    ///   ul_proactive_eta      — шаг корректора порога (в единицах логита);
    ///   ul_proactive_off_hint_slots — сколько слотов без полезных UL-байт
    ///     считать состоянием «off» (затравка для оценки цепи on/off).
    int ul_min_grant_mode;
    int ul_min_grant_prd;
    int ul_min_grant_prb;
    /// ul_min_grant_adaptive: размер минимального/soft-CG гранта не фиксированные
    /// 5 PRB, а оценка lambda * T_min (ожидаемый приход за период). По умолчанию
    /// false — прежнее поведение.
    bool ul_min_grant_adaptive;
    double ul_proactive_w_target;
    double ul_proactive_eta;
    int ul_proactive_off_hint_slots;
    /// Период «поллинга» UL для UE без данных, кадры (по умолчанию 1 = каждый
    /// кадр, как исторически в стенде). Нужен, чтобы воспроизвести реальный NTN,
    /// где частый поллинг дорог: при большом значении цена рукопожатия
    /// «данные -> SR/BSR -> грант» (≈RTT) становится измеримой, а проактивный
    /// минимальный грант — полезным.
    int ulsch_max_frame_inactivity;

    /// --- Тесты рассогласования модели -------------
    /// `bler_curve_offset_db`: истинная PHY-кривая стенда сдвинута на X дБ
    /// относительно номинальной (той, которую «знает» правило/таблица MCS).
    /// Отрицательное значение = канал хуже, чем думает планировщик. Сдвиг
    /// применяется ТОЛЬКО к «истине» (реальные потери TB), а план получает
    /// номинальную оценку — именно это и должен компенсировать корректор.
    /// `csi_delay_scale`: множитель возраста наблюдения τ (RTT в CSI- и
    /// SR/BSR-пути). 1.0 — штатно; 2.0/4.0 моделируют MEO-подобную задержку.
    double bler_curve_offset_db;
    double csi_delay_scale;
    /// --- Онлайн-корректор порога λ ((19а)/(19б)) ---------------------
    /// pred_lambda_eta > 0 включает корректор: λ_raw ← λ_raw + η·(err − p*),
    /// |λ_raw| ≤ λ_max. Носитель наблюдаемого исхода задаётся парой ключей
    /// pred_lambda_fb / pred_lambda_dl_weight (см. ниже). Корректор компенсирует
    /// рассогласование модели (кривая BLER, σ̂, квантование) и держит цель p*.
    double pred_lambda_eta;
    double pred_lambda_max;
    /// Нижняя граница λ (дБ). По умолчанию −pred_lambda_max. Значение 0 —
    /// асимметричный кламп λ ≥ 0: корректору разрешено только осторожничать,
    /// так как отрицательная λ поднимает применённый MCS и в сценариях с
    /// контуром очереди запускает лавину RLC-ретрансмиссий (Ф9).
    double pred_lambda_min;
    /// Вес наблюдений DL (RLC STATUS) в обновлении λ, 0..1.
    /// По умолчанию 0 — λ обучается ТОЛЬКО по UL-CRC. Обоснование (измерено на
    /// стенде): в NTN «по-ТБ» обратной связи DL нет; оценка по
    /// NACK-ретрансмиссиям AM-RLC даёт долю потерь SDU на сущности, несущей
    /// ~130 SDU за окно 0.25 с, дисперсия ±30 % при 99 % доверия, а приведение
    /// SDU→TB даёт p_TB ≈ 0.006..0.02 против фактических 1..3 %, т.е. смещение
    /// в сторону «потерь нет»; подмешивание такого наблюдения с весом ~2000 TB
    /// перевешивает 8·10^2 UL-исходов в секунду и уводит λ от равновесия
    /// (измерено: λ гуляет −1.4..0 при |d_raw| до 1.2 дБ/с и p_act 3 % против
    /// 1 % при весе 0). Значение > 0 (например 1.0) — абляция «UL+DL STATUS».
    double pred_lambda_dl_weight;
    /// Ограничение скорости изменения ПРИМЕНЯЕМОГО λ, дБ/с (0 = выключено).
    /// Следящее звено: λ ← λ + clamp(λ_raw − λ, ±rate·Δt) — знак дрейфа
    /// сохраняется. Величина шага SA на событие умножается на число исходов
    /// (10^2..10^3/с на UE), поэтому без ограничения λ может «звенеть» в
    /// ±λ_max. 0 (по умолчанию) = чистый SA (λ = λ_raw) — legacy-семантика
    /// прогонов Ф5 сохраняется; > 0 — сглаженное применение.
    double pred_lambda_rate_max;
    /// --- Конкурент: классический OLLA (аддитивные шаги) ----------------------
    /// Сравнение «правило × корректор» (работа: 2×2 + 2 перекрёстные клетки).
    /// Смещение OLLA занимает ТО ЖЕ место, что λ (см. ntn_csi_offset_db), —
    /// отличаются только закон обновления: OLLA меняет смещение на ФИКСИРОВАННЫЙ
    /// шаг (+up при ошибке, −down при успехе) с клампом, без цели p* в шаге,
    /// тогда как λ — стохастический градиент η·(err − p*).
    /// pred_olla_up_db > 0 включает режим. Классическая настройка шагов —
    /// Δ_down/Δ_up = p* / (1 − p*): если pred_olla_down_db не задан, он берётся
    /// равным up·p* / (1 − p*) при загрузке конфигурации.
    double pred_olla_up_db;
    double pred_olla_down_db;
    /// Кламп смещения, дБ (по умолчанию 4.0): |O| ≤ pred_olla_max_db.
    double pred_olla_max_db;
    /// Нижний кламп смещения OLLA, дБ. Не задан (-999) = −pred_olla_max_db
    /// (прежнее симметричное поведение). 0 запрещает отрицательное смещение:
    /// петля не поднимает MCS выше расчётного (защита от каскада RLF на краю).
    double pred_olla_min_db;
    /// Источник обратной связи OLLA. 0 = прежний путь UL CRC, 1 = счетчики
    /// RLC STATUS по переданным и повторно переданным PDU.
    int pred_olla_fb;
    /// Квантование ПРИМЕНЯЕМОГО смещения, дБ (0 = выключено): классический
    /// «стакан» OLLA — смещение двигается ступенями, например 0.5 дБ.
    double pred_olla_quant_db;
    /// Начальное смещение, дБ (0 = старт с нуля). Ненулевой старт избавляет от
    /// длинного переходного процесса, когда начальная рабочая точка далека.
    double pred_olla_init_db;
    /// Ограничение скорости изменения ПРИМЕНЯЕМОГО смещения OLLA, дБ/с
    /// (0 = выключено) — симметрично pred_lambda_rate_max_db_per_s. При
    /// 10^2..10^3 исходах/с аддитивные шаги дают десятки дБ/с; чтобы сравнение
    /// «OLLA vs λ» было честным, лимитеру задаётся одно и то же значение.
    double pred_olla_rate_max;
    /// Источник исхода TB для корректора λ:
    ///   1 (по умолчанию) = РЕАЛЬНЫЕ наблюдения gNB — UL: CRC
    ///      (mac_stats.ul.errors); DL: либо per-TB HARQ-обратная связь UE
    ///      (mac_stats.dl.errors, растёт только при включённом HARQ), либо
    ///      оценка по RLC STATUS с весом pred_lambda_dl_weight (см. выше).
    ///      Это и есть информационное множество бортового планировщика
    ///      ((19а)/(19б)).
    ///   0 = legacy: исход разыгрывается локально по фактической p_err
    ///      (нужен только для воспроизведения ранних прогонов F5).
    int pred_lambda_fb;
    /// Risk-aware PF ((23)): вес UE в PF умножается на ожидаемую
    /// полезную долю (1 − Ē)^α. 0 (по умолчанию) = штатный PF.
    /// Ключ `risk_aware_pf` в JSON — числовой: 0 = выключено, 1 = α = 1
    /// (прежнее поведение, бит-в-бит), 2 = α = 2 и т.д.; при этом ключ
    /// `risk_aware_pf_alpha` (double, > 0) задаёт α напрямую и имеет
    /// приоритет (нужен для α = 1.5, 3 …). См. описание.
    bool   risk_aware_pf;
    double risk_aware_pf_alpha;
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
    /// Beam hopping (time-multiplexing) by MAC: 0 = off (all beams active every slot),
    /// 1 = on (each slot one beam, dwell per beam proportional to load).
    int beam_hopping_mode;
    int beam_hopping_period_slots; // длина периода hopping, слотов (0 = auto)
    int beam_hopping_max_active;   // максимум одновременно активных лучей (поддерживается 1)
    /// 1 = все лучи активны каждый слот даже на одной несущей (FRF1, пространственное
    /// переиспользование одной частоты). Требует beam_num > 1. При 0 на одной несущей
    /// лучи делят время (прежнее поведение); при num_cc > 1 параллельны всегда.
    int parallel_beams;
    int prb_order;                 // I6: 0 = low (все лучи с PRB 0), 1 = stagger (чётные снизу, нечётные сверху)
    int two_pass;                  // I9: 1 = двухпроходный DL (PRB во всех лучах, затем MCS/TBS по фактической помехе)
    int cc_load_aware_ra;          // 1 = балансировать стартовый CC по нагрузке ДО PRACH (UE side); на gNB CC не меняется
    /// 0 = static (cc_index из конфига), 1 = load-aware (как cc_load_aware_ra),
    /// 2 = SINR-ограниченная load-aware ассоциация (RSRP/луч + штраф за нагрузку),
    /// 3 = rate-aware: UE садится на CC с максимальной ожидаемой долей скорости
    ///     eta(SINR_c) / (L_c + 1), где eta — спектральная эффективность MCS,
    ///     который AMC выберет при данном SINR (целевой BLER cc_assoc_bler_target).
    ///     Без порогов и весов: единственный параметр — целевой BLER.
    int cc_assoc_mode;
    /// Штраф за одного UE на CC в score ассоциации, дБ/UE (mode 2).
    double cc_assoc_load_weight_db;
    /// Допустимая просадка RSRP/SINR относительно лучшего луча, дБ (mode 2).
    double cc_assoc_sinr_margin_db;
    /// Целевой BLER первой попытки для оценки MCS в mode 3 (0 → 0.10).
    double cc_assoc_bler_target;
    /// Лог-нормальное затенение RSRP при ассоциации, СКО в дБ (0 = выключено).
    /// Имитирует ошибку ИЗМЕРЕНИЯ RSRP на attach (рабочий SINR не меняется),
    /// т.е. ровно тот риск, из-за которого правило (7) может выбрать «не тот» CC.
    double cc_assoc_shadow_sigma_db;
    /// Seed затенения: N(0,1) детерминированно от (seed, UE, луч).
    unsigned cc_assoc_shadow_seed;
    double cc_rtt_beta;             // зарезервировано: вес RTT в score выбора CC (слоты); сейчас не используется
    /// MAC-гистерезис переключения луча по RSRP, дБ (0 = прежнее поведение:
    /// переключаться на первый же максимум). Отдельный ключ, чтобы не менять
    /// поведение старых multi-beam прогонов через sdm.beam_hyst_db.
    double beam_mac_hyst_db;
    /// список обслуживаемых сот (H3) с привязкой к лучам и временем обслуживания
    int num_beam_cells;
    nr_beam_cell_config_t beam_cells[MAX_CONFIG_BEAM_CELLS];
    /// Сотовый обход (cell sweep): расписание фаз из отдельного файла.
    /// Фаза p длится cell_hop_phase_slots[p] слотов, луч b обслуживает
    /// cell_hop_cells[p][b]. Заполняется из mac_config.cell_schedule_file.
    char cell_schedule_file[512];
    int  cell_hop_n_phases;
    int  cell_hop_period_slots;
    int  cell_hop_phase_slots[MAX_CELL_HOP_PHASES];
    int  cell_hop_phase_type[MAX_CELL_HOP_PHASES];   /* 0 = SSB/broadcast, 1 = данные */
    int  cell_hop_cells[MAX_CELL_HOP_PHASES][MAX_NUM_BEAM_PERIODS];
    /// Полнодуплексный FDD: отдельный UL-таймлайн обхода (PRACH). DL-луч
    /// использует cell_schedule_file, UL-луч — cell_schedule_file_ul; тип 2 = prach.
    char cell_schedule_file_ul[512];
    int  cell_hop_ul_n_phases;
    int  cell_hop_ul_period_slots;
    int  cell_hop_ul_phase_slots[MAX_CELL_HOP_PHASES];
    int  cell_hop_ul_phase_type[MAX_CELL_HOP_PHASES];
    int  cell_hop_ul_cells[MAX_CELL_HOP_PHASES][MAX_NUM_BEAM_PERIODS];
    /// Б3: гейт PRACH по расписанию обхода сот (0 = выкл, по умолчанию).
    /// При 1 UE не передаёт преамбулу, пока луч в текущей фазе расписания не
    /// наведён на ЕЁ соту, и пока после включения UE (UEs[i].on_ms) не было
    /// ни одного broadcast-визита этой соты (модель «приёма SSB»). gNB со
    /// своей стороны не резервирует RO в фазах, где ни один луч ни на что не
    /// наведён. Старые конфиги (ключа нет) воспроизводятся бит-в-бит.
    /// Runtime DL beam-time policy (выбор СОТЫ на DL data-срез):
    /// 0 = "schedule" (default, круговой обход из *.sched.json — бит-в-бит),
    /// 1 = "rr", 2 = "pf", 3 = "maxci", 4 = "drr(w)" — дефицит с квантом,
    /// пропорциональным скорости соты (поощряет быстрые соты), 5 = "pfue",
    /// 6 = "cdrr" — канонический DRR: равный квант на соту за фазу.
    /// UL следует за DL по построению (FDD, согласованный режим): UL-луч в
    /// слоте s повторяет DL-выбор из слота s − cellSpecificKoffset_r17, и пара
    /// DCI→PUSCH выполняется всегда, кроме хвоста k2 на границе фазы.
    /// UL-расписание (cell_schedule_file_ul) осталось только для PRACH.
    /// UL selection/pointing всегда берутся из независимого UL schedule.
    /// Обязательные SSB/PRACH фазы не меняются.
    /// См. 
    int  cell_hop_policy;
    /// alpha EWMA DL scheduled-TBS rate R̄_c (0.01 по умолчанию)
    double cell_hop_pf_alpha;
    /// Показатель alpha в метрике PF: m = r_c / Rbar_c^alpha.
    /// 0 = max-CI (максимум суммы), 1 = классический PF, >1 = ближе
    /// к max-min (максимум справедливости). По умолчанию 1.
    double cell_hop_pf_exp;
    /// PF по абонентам (policy 5): порог в знаменателе r_u/R̄_u, байт/слот.
    /// 1.0 — исходный вариант; меньшее значение поднимает «голодных».
    double cell_hop_pfue_eps;
    /// PF по абонентам: 1 = делить вес соты на число её абонентов (снимает
    /// двойной вес сот с двумя абонентами), 0 = исходное суммирование.
    int    cell_hop_pfue_norm;
    /// PF по абонентам: относительный порог eps_u = k * r_u (0 = выключен).
    /// При k > 0 отношение r_u/R̄_u ограничено сверху 1/k, поэтому приоритет
    /// «голодного» абонента не перелетает равновесие на высоких скоростях.
    double cell_hop_pfue_k;
    /// Внутрисотовый планировщик UE (второй уровень, task A5):
    /// 0 = "pf" (default, бит-в-бит прежняя формула tbs/thr),
    /// 1 = "rr", 2 = "maxci", 3 = "drr".
    /// Действует и на DL (pf_dl в gNB_scheduler_dlsch.c), и на UL (pf_ul в
    /// gNB_scheduler_ulsch.c) — один ключ на оба направления; выбор СОТЫ на
    /// data-срез задаётся отдельно ключом cell_hop_policy. См.
    /// 
    int    ue_sched_policy;
    /// Starvation-вес PF: w = 1 + α·gap слотов, потолок w_max = pf_starvation_max.
    /// Дефолты 0.5 / 7.0 повторяют прежний хардкод (NR_PF_STARVATION_*_DEFAULT
    /// в nr_mac_gNB.h) => при pf и дефолтах поведение бит-в-бит.
    double pf_starvation_alpha;
    double pf_starvation_max;
    int  prach_gate_by_schedule;
    /// Б4: печать метрики обнаружения нового абонента ([discovery] в логе).
    /// 0 = выкл (по умолчанию) — лог не меняется. Метрика имеет смысл при
    /// заданном UEs[i].on_ms (момент включения UE).
    int  discovery_report;
    /// Двухпериодное расписание SSB/PRACH: зазор между bc-визитом соты и её
    /// UL-визитом (PRACH-окном), мс. Пишется генератором (--delta-ms).
    /// Используется гейтом Msg1: ssb_age >= prach_delta_ms. 0 = не проверять.
    double prach_delta_ms;
    /// D2: сброс DL HARQ-состояния UE на успешном RA (0 = выкл, по умолчанию).
    /// При (пере)входе UE gNB создаёт НОВЫЙ контекст и свежие HARQ-процессы
    /// (ndi=0, TBS=0), а UE хранит last_ndi/TBS от прошлого соединения: первый
    /// DCI после attach читается как ретрансляция и сравнивается со старым TBS
    /// («NDI indicates re-transmission but computed TBS …», ~1 на каждый attach).
    /// Ключ = 1 сбрасывает dl_harq_info на RA success (38.321 5.12) => mismatch 0.
    int  ue_harq_reset_on_ra;
    /// D2: UL-гейт по обходу сот при НЕВЫПОЛНИМОМ расписании (0 = выкл).
    /// UL-грант требует, чтобы луч был на соте UE и в слоте DCI, и в слоте
    /// PUSCH (+K2 = minRXTXTIME + cellSpecificKoffset·2^mu). Если в расписании
    /// SDM (space division multiplexing): межлучевые помехи и выбор луча по RSRP
    nr_sdm_config_t sdm;
    // BWP information
    int num_additional_bwps;
    int first_active_bwp;
    nr_bwp_config_t bwp_config[4];
    int num_agg_level_candidates[NUM_PDCCH_AGG_LEVELS];
    nr_redcap_config_t *redcap;
    bool do_SINR;
    int cellSpecificKoffset_r17;
    /* Смещение PUSCH k2 в слотах. UL-луч должен повторять DL-выбор через
     * полную задержку K = k2 + cellSpecificKoffset_r17, иначе на границе
     * фазы теряется k2 слотов UL (feasibility ~0.91). 0 - авто (6 слотов,
     * 120 кГц). */
    int pusch_k2_slots;
    /* Режим задержки NTN-канала (из конфига `ntn_delay_mode`, строка):
     * 0 - "none"    : задержки нет,
     * 1 - "static"  : по наклонной дальности на инициализации, фиксируется,
     * 2 - "dynamic" : пересчёт по орбите каждый слот (округление до слота вверх),
     * -1 - авто      : выводится из cellSpecificKoffset_r17 (по умолчанию). */
    int ntn_delay_mode;
    /* --- Ф0-пилот: предиктивное управление CSI (политика планировщика) ------
     * pred_mode — режим предиктора состояния канала (для выбора MCS):
     *   0/"off"        — прежнее поведение (мгновенный BLER модели);
     *   1/"hold"       — по последнему полученному отчёту UE (hold-last);
     *   2/"eph"        — + детерминированный дрейф SINR из эфемерид;
     *   3/"eph_kalman" — + фильтр Калмана на остатке (шум канала/квантование).
     * csi_feedback_mode — источник CSI у планировщика:
     *   0/"perfect"           — мгновенный BLER канала (как раньше);
     *   1/"delayed_quantized" — отчёт UE приходит с задержкой RTT(ε) и
     *                           квантован 4-битным wideband CQI (честный контур).
     * pred_q_db2_per_slot — Q фильтра (дБ^2 на слот), спектральная плотность
     *                       случайной составляющей SINR.
     * pred_margin_z — запас на ошибку прогноза в единицах sigma (0 = нет).
     * csi_report_period_slots — период отправки CSI-отчёта UE (0 = каждый слот). */
    int    pred_mode;
    int    csi_feedback_mode;
    double pred_q_db2_per_slot;
    double pred_margin_z;
    /// Масштаб оценки σ̂ (СКО ошибки прогноза SINR), серия 7.2:
    /// абляция «σ̂ × {0.5, 2}» — правило видит σ̂, умноженную на этот множитель
    /// (и в запасе z·σ̂ (16), и в квадратуре ожидаемого BLER (17)), тогда как
    /// фактическая ошибка прогноза считается по истинному SINR. 1.0 (по
    /// умолчанию) = нейтрально. Так тестируется чувствительность правила к
    /// рассогласованию «заявленная σ̂ ↔ действительная», которого нельзя
    /// получить одной лишь формой кривой (`bler_curve_offset_db`).
    double pred_sigma_scale;
    int    csi_report_period_slots;
    /* Бюджет линии (для сценариев вне LEO-600: MEO/иная аппаратура).
     * 0 = значения по умолчанию из src/sim/ntn_channel.h
     * (EIRP 66 дБм, усиление приёмной антенны UE 35 дБи). */
    double eirp_dbm;
    double g_rx_db;
    /* Правило выбора MCS:
     *   "band"/0       — как сейчас: следование полосе BLER (get_mcs_from_bler);
     *   "predictive"/1 — замкнутое правило по прогнозу:
     *        MCS = max{ mcs : S*(mcs, p*) <= Ŝ(t+Δ) - z_{1-eps}·σ̂ },
     *        S*(mcs,p*) = SINR50(mcs) + ln((1-p*)/p*)/slope(mcs)
     *   "risk"/2       — max{ mcs : E[BLER(mcs)] <= p* }, E[·] — квадратура
     *                    Гаусса–Эрмита по ошибке прогноза (эталон);
     *   "risk_table"/3 — та же семантика, 2D-таблица MCS*(μ,σ) (без exp);
     *   "lut"/4        — таблица поправок δ_m(σ, p*): S*(m,p*) <= μ̂ - δ_m(σ̂)
     *                    (бортовой вариант, 0 exp; см. src/sim/rule_lut.h).
     *   (logistic-модель BLER стенда, см. src/sim/ntn_channel.h). Реализуется
     *   «мягко»: планировщику выставляется потолок dl_max_mcs/ul_max_mcs и
     *   channel_bler на прогнозном SINR при этом MCS — так внутренняя петля
     *   не дрейфует, а правило задаёт точку. */
    int    pred_mcs_rule;
    double pred_bler_target;   /* p* для замкнутого правила (доли 0..1) */
    /* Фиксированный отступ SINR (дБ) для бейзлайна «fixed backoff»: вычитается
     * из прогноза в band-ветке (pred_mcs_rule = 0) перед расчётом channel_bler
     * для DL и UL. В ветках правил (>= 1) не применяется: там консерватизм
     * задаёт само правило (δ_m(σ,p*) либо z·σ̂), и внешний отступ исказил бы
     * сравнение. 0 (по умолчанию) = выключен. */
    double pred_const_backoff_db;
    /* UL: предсказание бэклога и учёт in-flight для сайзинга гранта
     * (B̂ = B_bsr + λ̂·τ − X(t), τ = задержка отчёта). */
    bool   ul_pred_enable;
    /* Коэффициент AR(1) отклонения SINR от эфемеридной базы (на слот).
     * 0 = авто: exp(-T_slot/tau_corr) из channel_model.sh_tau_ms при включённых
     * добавочных потерях, иначе 1.0 (случайное блуждание). */
    double pred_ar1_rho;
    /* Нормировка возраста в признаке LSTM age_rx/tau (слотов). 0 = авто
     * (средний delay_slots). Должен совпадать с tau обучения (train_lstm.py). */
    double pred_lstm_tau_slots;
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
