/*
 * Бюджет времени луча: сколько слотов уходит на обязательную программу
 * (SSB/SIB/PRACH) и сколько остаётся данным.
 *
 * Зачем. В NTN сот в пятне сотни, а одновременно включить можно B лучей.
 * У каждой соты есть обязательство: излучить SSB не реже, чем раз в T_ssb,
 * и дать PRACH-окно. Это периодическая задача реального времени: загрузка
 *     U = N * c_bc / (B * T_ssb)
 * и остаток 1-U доступен данным. Без счётчика U нельзя ни поставить
 * эксперимент, ни объяснить, почему при больших N данных не остаётся.
 *
 * Модуль ничего не планирует по-настоящему: он считает расписание и бюджет,
 * чтобы измерить U, период обхода T_cycle и долю потерянного времени.
 * Включается ключом beam_hopping_mode (0 = выключено, поведение прежнее).
 */
#ifndef NR_BEAM_BUDGET_H
#define NR_BEAM_BUDGET_H

#include <stdint.h>

#define NR_BEAM_BUDGET_MAX_CELLS 4096

typedef enum {
    NR_BEAM_HOP_FIXED = 0,     /* фиксированный обход: каждой соте полный dwell */
    NR_BEAM_HOP_ACTIVITY = 1   /* обязательная программа всем, данные — активным */
} nr_beam_hop_mode_t;

typedef struct {
    int      enabled;
    int      mode;              /* nr_beam_hop_mode_t */
    int      n_cells;           /* число сот в пятне */
    int      n_beams;           /* одновременно включённых лучей (SDMA) */
    int      t_ssb_slots;       /* период обязательного визита, слотов */
    int      c_bc_slots;        /* длительность broadcast-среза, слотов */
    int      data_slots;        /* длительность data-среза, слотов */

    uint64_t slot;              /* текущий слот от начала прогона */
    int      cur_cell;          /* какую соту луч обслуживает сейчас */
    int      cur_phase_bc;      /* 1 = идёт broadcast-срез, 0 = data-срез */
    int      cur_left;          /* слотов осталось в текущем срезе */

    uint64_t slots_bc;          /* слотов на обязательную программу */
    uint64_t slots_data_act;    /* слотов данных в сотах с абонентами */
    uint64_t slots_data_empty;  /* слотов данных в сотах без абонентов (потери) */
    uint64_t slots_idle;        /* слотов, когда луч не обслуживал ни одну соту */

    uint64_t visits;            /* число визитов (для T_cycle) */
    uint64_t cycle_sum;         /* сумма интервалов между визитами одной и той же соты */
    uint64_t *last_slot;        /* [n_cells] слот последнего визита, UINT64_MAX = не было */

    int      n_active;          /* сколько сот с абонентами наблюдалось в init */
} nr_beam_budget_t;

/* Инициализация. n_active_hint — сколько сот ожидается активными (для печати).
 * При mode != 0 и корректных параметрах выставляет enabled = 1. */
void nr_beam_budget_init(nr_beam_budget_t *bb, int mode, int n_cells, int n_beams,
                         int t_ssb_slots, int c_bc_slots, int data_slots,
                         int n_active_hint);

/* Один слот: продвигает расписание и копит бюджет.
 * active[c] != 0 — в соте c есть абоненты с непросроченными данными. */
void nr_beam_budget_tick(nr_beam_budget_t *bb, const uint8_t *active);

/* Освободить ресурсы (вызывать при завершении прогона). */
void nr_beam_budget_done(nr_beam_budget_t *bb);

/* Доля бюджета на обязательную программу (0..1). */
double nr_beam_budget_overhead(const nr_beam_budget_t *bb);

/* Доля времени луча на обязательную программу в фактическом расписании. */

/* Средний измеренный период обхода одной соты, мс (0, если визитов мало). */
double nr_beam_budget_cycle_ms(const nr_beam_budget_t *bb, double slot_ms);

/* Период обхода по формуле N/B * data_slots, мс. */
double nr_beam_budget_cycle_formula_ms(const nr_beam_budget_t *bb, double slot_ms);

/* Выполняется ли обязательство по периодичности SSB: T_cycle <= T_ssb.
 * 1 — да; 0 — нет (расписание не успевает возвращаться к сотам вовремя). */
int nr_beam_budget_meets_ssb(const nr_beam_budget_t *bb, double slot_ms);

/* Загрузка обязательной программой по формуле N*c_bc/(B*T_ssb). */
double nr_beam_budget_mandatory_load(const nr_beam_budget_t *bb);

#endif /* NR_BEAM_BUDGET_H */
