#ifndef _NR_MAC_GNB_ENTITY_H_
#define _NR_MAC_GNB_ENTITY_H_

#include "NR_MAC_gNB/nr_mac_gNB.h"
#include "threadPool/notified_fifo.h"
#include "src/gui/grid/nr_grid_types.h"

typedef struct nr_mac_gnb_s {
    int id;

    int num_cc; // число активных CC (1..MAX_NUM_CCs)

    pthread_mutex_t sched_lock;

    NR_COMMON_channels_t common_channels[NFAPI_CC_MAX];
    NR_UE_sched_ctrl_t *sched_ctrlCommon;
    NR_sched_pdcch_t *sched_pdcch_otherSI;
    uint16_t cset0_bwp_start;
    uint16_t cset0_bwp_size;
    NR_Type0_PDCCH_CSS_config_t type0_PDCCH_CSS_config[NFAPI_CC_MAX][64]; 
    NR_beam_info_t beam_info;
    /// DL RB utilization per beam (0..1), updated by the DL scheduler each slot
    float beam_dl_load[MAX_NUM_BEAM_PERIODS];
    /// SDM: занятость полосы по лучам в текущем слоте (доля занятых PRB, 0..1).
    /// Публикуется моделью (src/sim/model.c, nr_model_sdm_slot_update) каждый
    /// слот при beam_config.sdm.mode = 1; вне SDM остаётся нулями. Это
    /// ФАКТИЧЕСКАЯ переиспользуемость ресурса между лучами: именно она, а не
    /// номинальная загрузка, определяет межлучевые помехи (их считает
    /// nr_sdm_ue_sinr в src/sim/ntn_channel.c).
    float beam_activity_dl[MAX_NUM_BEAM_PERIODS];
    float beam_activity_ul[MAX_NUM_BEAM_PERIODS];
    /// SDM: число активных UE на луч в текущем слоте (для печати и оценки
    /// «сколько UE делит луч»); заполняется моделью.
    uint8_t beam_ue_count[MAX_NUM_BEAM_PERIODS];
    frame_structure_t frame_structure;
    /// maximum number of slots before a UE will be scheduled ULSCH automatically
    uint32_t ulsch_max_frame_inactivity;
    /// Subcarrier Offset
    int ssb_SubcarrierOffset;
    int ssb_OffsetPointA;


    bool first_MIB;
    NR_bler_options_t dl_bler;
    NR_bler_options_t ul_bler;
    uint16_t min_grant_prb;
    bool identity_pm;
    int precoding_matrix_size[NR_MAX_NB_LAYERS];
    int fapi_beam_index[MAX_NUM_OF_SSB];
    nr_mac_rrc_ul_if_t mac_rrc;
    f1_config_t f1_config;
    int16_t frame;

    nfapi_nr_config_request_scf_t config[NFAPI_CC_MAX];

    int rx_frame;
    int rx_slot;
    int tx_frame;
    int tx_slot;
    /* Монотонный (не переполняемый) счётчик слотов TX. SFN tx_frame сбрасывается
     * каждые 1024 кадра (~10.24 c), поэтому для усреднённых за весь прогон
     * метрик (rate/utilization/stall share) в print_gnb_counters_table()
     * использовать tx_frame нельзя: в момент сброса кумулятивные счётчики
     * делятся на ~0 и дают выбросы на порядки. tx_slot_abs инкрементируется
     * ровно один раз за слот в mac_gnb_tx_tick(). */
    uint64_t tx_slot_abs;
    int sib1_tda;
    uint16_t pdu_index[NFAPI_CC_MAX];
    uint64_t ssb_bitmap;

    gnb_mac_config_t *mac_config;
    /// Внутрисотовый планировщик UE (mac_config.ue_sched_policy=rr): курсор
    /// кругового обхода среди допустимых UE, отдельно для DL и UL. Индекс —
    /// позиция в списке собранных кандидатов pf_dl/pf_ul за слот. 0 после
    /// calloc = первый слот начинает с первого допустимого UE.
    int ue_rr_cursor_dl;
    int ue_rr_cursor_ul;
    NR_UEs_t UE_info;
    nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu_idx[NFAPI_CC_MAX][MAX_NUM_CORESET];
    /// NFAPI UL TTI Request Structure for future TTIs, dynamically allocated
    /// because length depends on number of slots
    nfapi_nr_ul_tti_request_t        *UL_tti_req_ahead[NFAPI_CC_MAX];
    int UL_tti_req_ahead_size;
    int vrb_map_UL_size;

    /// UL PRBs blacklist
    uint32_t ulprbbl[MAX_BWP_SIZE];

    uint64_t num_scheduled_prach_rx;
    /// Pusch target SNR
    int                             pusch_target_snrx10;
    /// RSSI threshold for power control. Limits power control commands when RSSI reaches threshold.
    int                             pusch_rssi_threshold;
    /// Pucch target SNR
    int                             pucch_target_snrx10;
    /// RSSI threshold for PUCCH power control. Limits power control commands when RSSI reaches threshold.
    int                             pucch_rssi_threshold;
    /// SNR threshold needed to put or not a PRB in the black list
    int                             ul_prbblack_SNR_threshold;
    /// PUCCH Failure threshold (compared to consecutive PUCCH DTX)
    int                             pucch_failure_thres;
    /// PUSCH Failure threshold (compared to consecutive PUSCH DTX)
    int                             pusch_failure_thres;

    struct nr_gNB_stack_s *stack_p;
    void *phy_p;

    int minRXTXTIME;

    void (*updateGrid)(struct nr_mac_gnb_s *gNB, int frame, int slot);

  /// timing advance group
  NR_TAG_t                        *tag;
    struct {
        // =========================== COMMON ===========================
        uint64_t nof_ues_connected;
        uint64_t timestamp_last_update_ms; // Время последнего обновления
        uint64_t timestamp_last_reset_ms; // Время последнего сброса
        uint64_t measurement_window_ms; // Текущее окно измерения (ms)

        // =========================== PHY ===========================
        // Системные блоки и каналы
        uint64_t nof_ssb_scheduled;
        uint64_t nof_pdcch_sib1_scheduled;
        uint64_t nof_pdsch_sib1_scheduled;
        uint64_t nof_pdcch_sib_oth_scheduled;
        uint64_t nof_pdsch_sib_oth_scheduled;
        uint64_t nof_pdcch_oth_scheduled;
        uint64_t nof_pdsch_oth_scheduled;
        
        uint64_t nof_prach_scheduled;
        uint64_t nof_prach_received;
        /* Б3: сколько RO не запланировано гейтом PRACH (в текущей фазе
         * расписания обхода ни один луч не наведён ни на одну соту, поэтому
         * преамбулу физически некому принять). См. mac_config.prach_gate_by_schedule
         * и gNB_scheduler_RA.c:schedule_nr_prach(). */
        uint64_t nof_prach_ro_skipped;
        
        uint64_t nof_pucch_received;
        uint64_t nof_harq_failed;
        uint64_t nof_harq_success;
        uint64_t nof_pusch_scheduled;
        uint64_t nof_pusch_ack_received;
                uint64_t nof_pusch_nack_received;
        /* Persistent gNB-level RLF events counter. Accumulates rlf_events
         * from UEs that were released due to RLF (max RLC retx) and are no
         * longer in the connected_ue_list. Without this, RLF stats from
         * removed UEs are invisible because nr_mac_update_timers() (which
         * releases them) runs before print_gnb_counters_table(). */
        uint64_t rlf_events;
        /* Persistent gNB-level AM TX-window counters. Accumulate the per-entity
         * RLC window metrics (see nr_rlc_statistics_t) of UEs released due to
         * RLF, whose RLC entities are deleted and thus not summed per-UE in
         * print_gnb_counters_table(). Units: ms / SN·ms / counts. */
        uint64_t rlc_window_stall_ms;
        uint64_t rlc_window_near_stall_ms;
        uint64_t rlc_window_util_sum;
        uint64_t rlc_window_observed_ms;
        uint64_t rlc_window_stall_events;
        uint32_t rlc_window_max_dist;
        /* Persistent gNB-level счётчик переданных AM poll'ов (data PDU с P=1 ==
         * старты/перезапуски t-PollRetransmit) от UE, релизнутых по RLF. */
        uint64_t rlc_poll_pkts;
        /* Persistent gNB-level счётчики t-Reassembly / незакрытых дыр от UE,
         * релизнутых по RLF (см. nr_rlc_statistics_t.t_reassembly_*). */
        uint64_t rlc_t_reassembly_expiries;
        uint64_t rlc_t_reassembly_expiry_with_hole;
        uint64_t rlc_t_reassembly_holes;
        uint32_t rlc_t_reassembly_hole_retry_max;
        uint64_t rlc_t_reassembly_hole_open_ms;
        /* --- Снимок сумм отчёта [RLC counters] на момент предыдущей печати.
         * Нужен для rate/share-метрик в окне 1 c: функция вызывается раз в
         * 100 кадров (= 1 c сим. времени), поэтому (текущая сумма - снимок)
         * — это ровно средняя за последнюю секунду. slot = tx_slot_abs. --- */
        uint64_t rlc_win_prev_slot;
        uint64_t rlc_win_prev_dl_rbs;
        /* Мульти-CC: счётчик нарушений инварианта «число PDSCH-PDU в DL_req[cc] ==
         * число data-PDU в TX_req[cc]» (иначе UE подставит чужой payload). */
        uint32_t pdsch_tx_mismatch[NFAPI_CC_MAX];
        /* Мульти-CC: утилизация ресурса ПО КАЖДОЙ соте. Суммируются фактически
         * выданные PRB (DL — PDSCH, UL — PUSCH), накопительно; окно и печать —
         * в print_gnb_counters_table() ([Per-CC utilization]). */
        uint64_t cc_dl_rbs[NFAPI_CC_MAX];
        uint64_t cc_ul_rbs[NFAPI_CC_MAX];
        uint64_t cc_win_prev_dl_rbs[NFAPI_CC_MAX];
        uint64_t cc_win_prev_ul_rbs[NFAPI_CC_MAX];
        uint64_t cc_win_prev_slot;
        uint64_t rlc_win_prev_ul_rbs;
        uint64_t rlc_win_prev_dl_retx_rbs;
        uint64_t rlc_win_prev_ul_retx_rbs;
        uint64_t rlc_win_prev_tx_bytes;
        uint64_t rlc_win_prev_retx_bytes;
        uint64_t rlc_win_prev_status_bytes;
        uint64_t rlc_win_prev_useful_retx_bytes;
        uint64_t rlc_win_prev_false_retx_bytes;
        uint64_t rlc_win_prev_poll_expiries;
        uint64_t rlc_win_prev_poll_pkts;
        /* Снимок счётчиков t-Reassembly/дыр для оконных метрик отчёта. */
        uint64_t rlc_win_prev_t_reassembly_expiries;
        uint64_t rlc_win_prev_t_reassembly_expiry_with_hole;
        uint64_t rlc_win_prev_window_stall_ms;
        uint64_t rlc_win_prev_window_near_stall_ms;
        uint64_t rlc_win_prev_window_util_sum;
        uint64_t rlc_win_prev_window_observed_ms;
        /* Снимок агрегированной (по всем подключённым UE) гистограммы
         * задержки доставки SDU на момент предыдущей печати — для оконных
         * (1 c) E[D]/D95 и доли замеров за диапазоном гистограммы.
         * Абсолютные (накопленные) значения остаются в rlc_*_delay_hist
         * per-entity (nr_rlc_entity_t). */
        uint64_t rlc_win_prev_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS];
        uint64_t rlc_win_prev_delay_overflow;
        /* Снимок агрегированной (по всем подключённым UE) гистограммы MAC
         * Scheduling Delay (приход SDU -> выделение гранта MAC-планировщиком)
         * на момент предыдущей печати — для оконных (1 c) E[D]/D95. Абсолютные
         * значения остаются в txsdu_sched_delay_hist per-entity (nr_rlc_entity_t). */
        uint64_t rlc_win_prev_sched_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS];
        uint64_t rlc_win_prev_sched_delay_overflow;
        // Метрики PDCCH (общие)
        uint64_t nof_dci_false_alarm; // Ошибки управления (PDCCH False Alarm)

        // =========================== Эффективность (Агрегированная) ===========================
        uint64_t total_prbs_available; // Всего доступных PRB за период
        uint64_t total_prbs_used_data; // Использовано под данные
        uint64_t total_prbs_used_empty; // Выделены, но не использованы
        float spectral_efficiency_dl; // бит/с/Гц (текущая)
        uint64_t spectral_efficiency_dl_bits_sum; // Сумма битрейтов DL
        uint64_t spectral_efficiency_ul_bits_sum;
        float spectral_efficiency_loss_guard; // Потери из-за защитных интервалов

        // Jain Fairness Index (накапливаем для окна 2-3×RTT)
        uint64_t fairness_throughput_sum; // Сумма пропускных способностей UE
        uint64_t fairness_throughput_sq_sum; // Сумма квадратов
        uint32_t fairness_ue_count; // Количество UE в окне

        // =========================== Много-UE метрики (спутниковый луч) ===========================
        float diff_delay_ms; // Differential Delay внутри луча (разница RTT)
        uint32_t min_rtt_ms; // Минимальный RTT среди UE в луче
        uint32_t max_rtt_ms; // Максимальный RTT среди UE
        uint64_t rtt_measurement_count; //

        // ========================================================================
        // ИНДИВИДУАЛЬНЫЕ МЕТРИКИ ПО КАЖДОМУ UE
        // ========================================================================
        struct {
            uint32_t ue_id;
            bool is_active;

            // =========================== PHY (UE) ===========================


            // Качественные метрики PHY (с накоплением для статистики)
            float last_sinr_db; // Текущий SINR (дБ)
            float sinr_sum_db; // Сумма SINR для среднего
            float sinr_min_db; // Минимальный SINR
            float sinr_max_db; // Максимальный SINR
            uint64_t sinr_sample_count; // Количество измерений SINR
            float last_doppler_hz; // Текущий Doppler Shift (Гц)
            float doppler_max_abs_hz; // Максимальный |Doppler|
            
            uint16_t last_cqi; // Последний сообщенный CQI индекс
            uint16_t cqi_min; // Минимальный CQI
            uint16_t cqi_max; // Максимальный CQI
            uint64_t cqi_sample_count; // Количество отчётов CQI

            // BLER (до HARQ-коррекции)
            uint64_t nof_bler_total_blocks; // Всего блоков для BLER (DL)
            uint64_t nof_bler_error_blocks; // Блоков с ошибкой (DL)

            // mac2mac TB/slot loss simulation (SINR/BLER), UL - симметрично DL выше.
            float    ul_last_sinr_db;          // Текущий SINR UL (дБ)
            uint64_t ul_nof_bler_total_blocks; // Всего PUSCH TB для BLER (UL)
            uint64_t ul_nof_bler_error_blocks; // PUSCH TB с ошибкой (CRC fail, UL)

            // Текущий угол места луча соты (gNB/спутник) от этого UE, град.
            // Считается геометрически в nr_model_recompute_channel_bler() и
            // обновляется каждые N слотов независимо от RLF/состояния UE.
            float    beam_elev_deg;

            // Текущий RTT(ε) этого UE, мс — round-trip задержка распространения
            // для текущего угла места ε: 2·d(ε)/c (d — наклонная дальность
            // спутник-UE). Публикуется моделью в
            // nr_model_recompute_channel_bler() рядом с beam_elev_deg.
            // Используется для NTN-оценки требуемого числа HARQ-процессов
            // N_HARQ,req(ε) и эффективности n_HARQ(ε) в
            // print_gnb_counters_table() (nr_mac_api.c). 0 = линк без NTN-
            // задержки (mode "none") либо геометрия ещё не посчитана.
            float    beam_rtt_ms;

            // --- SDM: многолучевая геометрия и межлучевые помехи (по UE) ----
            // Заполняется моделью (src/sim/model.c, nr_model_sdm_slot_update)
            // каждый слот при включённом SDM (beam_config.sdm.mode = 1).
            // Вне SDM остаются нулями. Значения — на текущий слот.
            uint8_t  beam_idx;          // Обслуживающий луч UE (0..beams-1)
            float    beam_rolloff_db;   // Диаграмма своего луча к UE, дБ (<= 0)
            float    beam_cn_db;        // C/N без помех (относительно шума), дБ
            float    beam_ci_db;        // C/I = C/N - I/N, дБ (120 => помех нет)
            float    beam_inter_db;     // I/N (шум = 0 дБ), дБ (-120 => нет помех)
            float    beam_ul_ci_db;     // C/I UL (обратная диаграмма), дБ
            uint8_t  beam_n_interf;     // Число лучей, внесших вклад в I/N
            float    beam_n_ue;         // UE на обслуживающем луче (n_ue[beam])
            uint64_t beam_switches;     // Смен луча по SSB-RSRP (по этому UE)

            // =========================== MAC/HARQ (UE) ===========================

            uint64_t nof_harq_total; // Всего HARQ попыток
            uint64_t nof_pdsch_initial_trans; // Первичные передачи (для расчета BLER)
            uint64_t nof_nack_to_ack_errors; // Ошибки декодирования HARQ (NACK->ACK)

            // HARQ RTT (Round Trip Time)
            uint64_t total_harq_rtt_ms; // Сумма RTT в миллисекундах
            uint64_t harq_rtt_max_ms; // Максимальный RTT
            uint64_t harq_rtt_count; // Количество измерений RTT
            uint64_t harq_re_tx_count_total; // Общее число повторных передач HARQ
            uint64_t harq_re_tx_max_per_process; // Максимум повторных передач на процесс
            
            // HARQ Process State (текущее состояние)
            uint8_t harq_active_processes; // Количество активных HARQ процессов

            // =========================== NTN Timing Advance (UE) ===========================
            uint32_t current_ta_value; // Текущий TA (в TA units)
            float ta_drift_rate; // Скорость дрейфа (мкс/с)
            float ta_drift_rate_sum; // Сумма для среднего
            uint64_t ta_drift_rate_count;
            uint32_t ta_command_rate_hz; // Частота команд TA (Гц)
            float ta_error_sum_us; // Сумма ошибок слежения
            uint64_t ta_error_count;

            // =========================== Планировщик и адаптация (UE) ===========================
            uint32_t current_k_offset; // Текущий k_offset (индикатор адаптации)
            uint32_t k_offset_min;
            uint32_t k_offset_max;
            uint64_t k_offset_count;

            // SR (Scheduling Request) to Grant Delay - ГЛАВНЫЙ KPI.
            // Единицы — МИКРОсекунды (при μ=3 слот = 125 мкс, целых мс мало).
            uint64_t total_sr_to_grant_delay_us; // Сумма задержек SR->Grant (мкс)
            // Число ПРИНЯТЫХ SR: UE повторяет SR каждую sr-Periodicity, пока не
            // получит грант (38.321), поэтому это «реакции», а не «рукопожатия».
            // Для диагностики (сравнение с sr_triggered на стороне UE).
            uint64_t nof_sr_received;
            // Число SR, ЗАКРЫТЫХ грантом — знаменатель среднего SR->grant
            // (тайминг ведётся от первого необслуженного SR, см. gNB_scheduler_uci.c).
            uint64_t nof_sr_served;
            uint64_t sr_to_grant_delay_max_us; // Максимальная задержка (мкс)

            // Scheduling Opportunity Gap ("голодание" планировщика), мкс
            uint32_t sched_opportunity_gap_us; // Последнее значение
            uint64_t total_sched_opportunity_gap_us;
            uint64_t sched_opportunity_gap_count;
            uint64_t sched_opportunity_gap_max_us;

            // «Потери» DL-гранта: Σ TBS выданных грантов против Σ фактически
            // отправленных байт данных (разница — паддинг/недозагрузка гранта).
            uint64_t dl_granted_bytes;
            uint64_t dl_useful_bytes;
            // Число выданных (новых) DL-грантов: «waste samples» в таблице KPI.
            uint64_t dl_grant_count;
            /* Снимок dl_useful_bytes для оконной метрики «новые данные» (Мбит/с)
             * в per-UE таблице KPI: Jain справедливости считается по НОВЫМ
             * данным, а не по «достигнутой» скорости (последняя награждает
             * повторные передачи — см. Ф3/F5 в docs). */
            uint64_t kpi_dl_useful_prev;
            
            // Новизна: Pre-scheduling
            uint64_t nof_pre_scheduled_grants;
            uint64_t nof_pre_scheduled_wasted;

            // Возраст буферов
            uint32_t current_dl_buffer_age_ms; // Возраст данных в буфере DL
            uint32_t current_ul_buffer_age_ms; // Возраст данных в буфере UL
            uint64_t total_dl_buffer_age_ms;
            uint64_t total_ul_buffer_age_ms;
            uint64_t buffer_age_max_ms;
            uint64_t buffer_age_count;

            // MCS и ресурсы
            uint8_t last_mcs_index; // Последний MCS
            uint8_t mcs_min;
            uint8_t mcs_max;
            uint64_t mcs_sample_count;
            uint64_t total_rb_allocated; // Сумма выделенных RB
            uint64_t rb_allocation_count; //

            // =========================== RLC (UE) ===========================
            uint64_t nof_rlc_discard_timer; // Сбросы по таймауту (Discard Timer)
            uint64_t nof_rlc_reassembly_fail; // Ошибки сборки PDU
            uint64_t nof_rlc_window_stalls; // Кол-во блокировок окна RLC
            uint64_t rlc_window_stall_time_ms; // Суммарное время блокировки (мс)
            uint64_t rlc_total_time_ms; // Общее время наблюдения
            /* Снимок per-UE гистограммы задержки доставки SDU на момент
             * предыдущей печати: даёт оконные (1 c) E[D]/D95 в таблице
             * [UE radio quality + RLC delay] — иначе накопленное среднее
             * зависит от длительности прогона и «размазывается» по времени.
             * Обнуляется вместе с остальной per-UE статистикой при создании
             * UE-контекста (gNB_scheduler_primitives.c). */
            uint64_t rlc_win_prev_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS];
            uint64_t rlc_win_prev_delay_overflow;
            /* Снимок компонент задержки RLC AM (сумма мкс + число замеров)
             * на момент предыдущей печати: [0]=poll->STATUS, [1]=ожидание
             * запрета STATUS, [2]=время жизни дырки t-Reassembly. Даёт
             * оконные средние в таблице [UE radio quality + RLC delay]. */
            uint64_t rlc_win_prev_comp_us[3];
            uint64_t rlc_win_prev_comp_n[3];
        } ue_stats[MAX_MOBILES_PER_GNB];

    } counters;


    NR_IF_Module_t *fapi;
    
    // MAC function execution peformance profiler
    /// processing time of gNB scheduler
    time_stats_t gNB_scheduler;
    /// processing time of gNB scheduler for Random access
    time_stats_t schedule_ra;
    /// processing time of gNB DLSCH scheduler
    time_stats_t schedule_ulsch;  // include preprocessor
    /// processing time of gNB DLSCH scheduler
    time_stats_t schedule_dlsch;  // include rlc_data_req + MAC header + preprocessor
    /// processing time of rlc_data_req
    time_stats_t rlc_data_req;
    /// processing time of nr_srs_ri_computation
    time_stats_t nr_srs_ri_computation_timer;
    /// processing time of nr_srs_tpmi_estimation
    time_stats_t nr_srs_tpmi_computation_timer;
    /// processing time of gNB ULSCH reception
    time_stats_t rx_ulsch_sdu;  // include rlc_data_ind
    mac_stats_t mac_stats;
    /// DL preprocessor for differentiated scheduling
    nr_pp_impl_dl pre_processor_dl;
    /// UL preprocessor for differentiated scheduling
    nr_pp_impl_ul pre_processor_ul;
    /* Сколько data-PDU ещё влезает в этот слот в FAPI TX_req:
     * NFAPI_NR_MAX_TX_REQUEST_PDUS минус уже записанные SIB1/otherSIB/RA
     * PDU. nr_schedule_ue_spec() выставляет его перед вызовом препроцессора,
     * а nr_dlsch_preprocessor() ограничивает им число запланированных UE,
     * чтобы не писать за границы pdu_list[] (см. guard в nr_schedule_ue_spec).
     * Инициализируется полным размером массива. */
    int dl_tx_pdu_slots;
    /* Мульти-CC: то же самое, но по каждому CC (у каждого CC свой TX_req).
     * Индекс — CC_id; препроцессор берёт значение того CC, в котором работает
     * луч UE (beam_to_cc). nr_dlsch_preprocessor() и nr_schedule_ue_spec()
     * держат это поле актуальным (см. gNB_dl_scheduler). */
    uint8_t dl_tx_pdu_slots_cc[NFAPI_CC_MAX];

    gnb_mac_config_t radio_config;
    int cellSpecificKoffset_slots;
    NRResourceGridData resourceGridData;

    int default_dl_tda_idx;
} nr_mac_gnb_t;

/// Соответствие "луч -> компонентная несущая (сота)": beam i обслуживается CC (i % num_cc).
/// При num_cc == 1 все лучи живут на единственной несущей (как раньше).
static inline int beam_to_cc(const nr_mac_gnb_t *mac, int beam_idx)
{
    if (mac->num_cc <= 1)
        return 0;
    return beam_idx % mac->num_cc;
}




#endif // _NR_MAC_GNB_ENTITY_H_