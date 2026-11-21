#ifndef _UE_API_H_
#define _UE_API_H_

#include "log.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "stack/mac_nr/nr_mac_api.h"
#include "stack/phy_nr/nr_phy_api.h"
#include "stack/mac_nr/nr_rrc_ue_defs.h"

/* Статическая/начальная конфигурация SINR/BLER канала для mac2mac (см.
 * "channel_model" в блоке UEs[] JSON-конфига). Если bler_dl/bler_ul заданы
 * явно (has_bler_dl/has_bler_ul), они используются напрямую (в обход
 * формулы SINR->BLER); иначе BLER вычисляется из sinr_*_db сигмоидой
 * (nr_channel_bler_sigmoid(), см. src/sim/ntn_channel.h). В динамике
 * (is_static == false) эти поля - только начальное приближение до первого
 * пересчёта моделью по орбите. */
typedef struct nr_channel_model_cfg_s {
    bool     is_static;    // true = спутник "заморожен", BLER/SINR не пересчитываются
    bool     has_bler_dl;  // bler_dl задан явно в конфиге (приоритет над sinr_dl_db)
    bool     has_bler_ul;  // bler_ul задан явно в конфиге (приоритет над sinr_ul_db)
    double   sinr_dl_db;
    double   sinr_ul_db;
    double   bler_dl;
    double   bler_ul;
    int8_t   mcs_dl;       // MCS для BLER DL: -1=auto (scheduler), >=0=фиксированный
    int8_t   mcs_ul;       // MCS для BLER UL: -1=auto (scheduler), >=0=фиксированный
    uint32_t seed;         // база сида RNG потерь TB (DL: seed, UL: seed+1)

    /* Ф0-пилот: добавочные потери канала (сцинтилляция/затенение), AR(1) в дБ.
     * extra_loss_mode: 0 = off (прежнее поведение), 1 = lognormal AR(1).
     *   sigma_sh(el) = sh_sigma0_db / sin(el)^sh_exponent
     *   rho = exp(-T_slot / (sh_tau_ms/1000)), время корреляции sh_tau_ms.
     * Физически: угломестное затенение/сцинтилляция Ka-диапазона (ITU-R P.681);
     * нужны как источник остатка для предиктора состояния канала. */
    int      extra_loss_mode; // 2 = "markov": + цепь LOS/NLOS (см. ниже)
    double   static_loss_db; // статические доп. потери пары (дБ), 0 = выкл.
    double   sh_sigma0_db;   // СКО при зените, дБ
    double   sh_exponent;    // показатель угломестной зависимости
    double   sh_tau_ms;      // время корреляции, мс

    /* Марковская цепь LOS/NLOS (extra_loss_mode == 2): ступенчатые потери
     * NLOS поверх AR(1), средние длительности состояний. Источник динамики,
     * которую линейно-гауссовский фильтр Калмана не моделирует (глава 3/4). */
    double   mk_nlos_db;        // добавочные потери в NLOS, дБ (дефолт 6)
    double   mk_sigma_nlos_db;  // СКО AR(1) в NLOS, дБ (0 = как в LOS)
    double   mk_mean_los_ms;    // средняя длительность LOS, мс (дефолт 2000)
    double   mk_mean_nlos_ms;   // средняя длительность NLOS, мс (дефолт 300)

    /* Канал по TR 38.811 (extra_loss_mode == 3): крупномасштабные потери
     * по §6.6 (LOS-вероятность, застройка, затенение) и профиль NTN-TDL
     * по §6.9.2. Таблицы — src/sim/ntn_38811_tables.h. */
    int      ntn_env;           // 0 = dense urban, 1 = urban, 2 = suburban/rural
    int      ntn_tdl;           // 0..3 = профиль NTN-TDL A..D
    double   ntn_los_mean_ms;   // средняя длительность LOS, мс
    double   ntn_nlos_mean_ms;  // средняя длительность NLOS, мс
    double   ntn_tap_tau_ms;    // время корреляции рэлеевских лучей, мс
} nr_channel_model_cfg_t;

typedef struct nr_ue_config_s {
    uint32_t ue_id;
    int32_t cell_id;
    rlc_config_t *rlc;
    ue_mac_config_t *mac;
    phy_config_t  *phy;

    double latitude;      // [градусы] - начальная широта UE
    double longitude;     // [градусы] - начальная долгота UE

    /* Б4: момент включения UE, мс модельного времени (UEs[i].on_ms).
     * 0 (по умолчанию) = UE включена с начала прогона, поведение прежнее.
     * >0 = до этого момента UE не передаёт ничего в UL (в т.ч. преамбулу
     * PRACH), поэтому RA начинается не раньше t_on. Ось для метрики
     * задержки обнаружения нового абонента ([discovery], discovery_report). */
    double on_ms;

    nr_channel_model_cfg_t channel_model; // SINR/BLER канала (статика/начало для динамики)
} nr_ue_config_t;

typedef struct nr_ue_stack_s {
    nr_rrc_ue_t *rrc;
    nr_rlc_t *rlc;
    nr_mac_ue_t *mac;
    PHY_VARS_NR_UE *phy;
} nr_ue_stack_t;

typedef struct nr_ue_s {
    uint32_t ue_id;
    uint32_t cell_id;
    nr_ue_stack_t stack;
    int frame_rx;
    int slot_rx;
    int frame_tx;
    int slot_tx;
    int slots_per_frame;
} nr_ue_t;

/* Стартовые BLER DL/UL по channel_model UE (та же логика, что раньше была
 * внутри ue_app_init; без логов). Нужна и UE-процессу, и gNB-процессу
 * split-режима: gNB инициализирует model->ue_dl_bler/ue_ul_bler теми же
 * значениями (DESIGN_zmq_split.md §4).
 * Приоритет: bler_dl/ul > mcs_dl/ul > default (MCS 0). */
void nr_ue_channel_bler_init(const nr_ue_config_t *ue_cfg, double *out_dl_bler,
                             double *out_ul_bler);

void nr_ue_app_deinit(nr_ue_t *ue);

nr_ue_t *nr_ue_app_init(nr_ue_config_t *ue_cfg);

void ue_rx_tick(void *arg, void *data_in);
void ue_tx_tick(void *arg, void *data_out);

#endif // _UE_API_H_
