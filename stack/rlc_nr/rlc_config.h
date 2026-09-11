#ifndef _RLC_CONFIG_H_
#define _RLC_CONFIG_H_

#include <stdint.h>

#define MAX_SRBS_PER_INST         (4)
#define MAX_DRBS_PER_INST         (32)  /* Maximum number of Data Radio Bearers per UE
                                       * defined for NGAP in TS 38.413 - maxnoofDRBs */

typedef enum nr_lcid_rb_type { NR_LCID_NONE = 0, NR_LCID_SRB = 1, NR_LCID_DRB = 2 } nr_lcid_rb_type;
typedef enum { RLC_MODE_AM = 0, RLC_MODE_UM = 1, RLC_MODE_TM = 2 } rlc_mode_e;

typedef struct nr_lcid_rb_t {
  nr_lcid_rb_type type;
  union {
    int srb_id;
    int drb_id;
  } choice;
} nr_lcid_rb_t;

/* Модель генерации трафика в RLC (задаётся полем "traffic_mode" в конфиге:
 * число 0..4 или строка "off"/"full"/"poisson"/"pareto"/"cbr").
 *   OFF            — трафика нет;
 *   FULL_LOAD      — full buffer: буфер RLC постоянно забит MTU-пакетами;
 *   POISSON        — пуассоновский поток пакетов со случайным размером;
 *   POISSON_PARETO — пуассоновские приходы с тяжёлым (Pareto) хвостом размера;
 *   CBR            — постоянная скорость (fixed size, детерминированные приходы).
 * Параметры потока (traffic_*) опциональны и имеют разумные дефолты. */
typedef enum {
    TRAFFIC_OFF,
    TRAFFIC_FULL_LOAD,
    TRAFFIC_POISSON,
    TRAFFIC_POISSON_PARETO,
    TRAFFIC_CBR
} traffic_mode_t;
typedef struct rlc_entity_conf_s {
    rlc_mode_e mode;
    traffic_mode_t traffic_mode;

    /* --- Параметры генератора трафика (опционально) --- */
    int    traffic_pkt_size;      /* размер пакета, байт (по умолчанию MTU=1500) */
    int    traffic_pkt_size_min;  /* мин. размер для POISSON/PARETO, байт */
    double traffic_rate_pps;      /* интенсивность прихода, пакетов/с */
    double traffic_pareto_alpha;  /* форма хвоста распределения Pareto */

    /* AM */
    int t_poll_retransmit;
    int t_status_prohibit;
    int poll_pdu;
    int poll_byte;
    int max_retx_threshold;

    /* AM/UM */
    int t_reassembly;
    int sn_field_length;
    int rx_maxsize;

    /* AM/UM/TM */
    int tx_maxsize;

    /* ================================================================
     * Динамическая (RTT-зависимая) адаптация таймеров RLC AM.
     *
    * Если dynamic_timers == true, таймеры t_Reassembly / t_PollRetransmit /
    * t_StatusProhibit пересчитываются из RTT с периодом 1 с, округляются к
    * допустимым значениям TS 38.331 и ограничиваются диапазонами [_min, _max]
    * (в мс). Изменение на один соседний шаг подавляется гистерезисом. Если
    * для какого-то таймера диапазон не задан (_min < 0 ИЛИ _max < 0), этот
    * таймер НЕ адаптируется и остаётся на статическом значении из конфига.
     *
     * При dynamic_timers == false (по умолчанию) поведение не меняется —
     * используются статические значения таймеров как раньше.
     * ================================================================ */
    bool dynamic_timers;
    double status_prohibit_alpha;
    double delta_pr_ms;
    double delta_ry_ms;
    double t_proc_ms;
    double t_sched_ul_ms;
    double t_grant_ms;
    int t_reassembly_min;
    int t_reassembly_max;
    int t_poll_retransmit_min;
    int t_poll_retransmit_max;
    int t_status_prohibit_min;
    int t_status_prohibit_max;
} rlc_entity_conf_t;

typedef struct rlc_config_s {
    uint32_t id;
    rlc_entity_conf_t *srb[MAX_SRBS_PER_INST];
    rlc_entity_conf_t *drb[MAX_DRBS_PER_INST];
} rlc_config_t;
#endif // _RLC_CONFIG_H_