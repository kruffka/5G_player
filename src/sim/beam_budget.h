/*
 * Бюджет времени луча и аудит расписания обхода сот (cell sweep).
 *
 * Зачем. В NTN сот в пятне сотни, а одновременно включить можно B лучей.
 * У каждой соты два разных обязательства:
 *   1) SSB/SIB/PRACH — излучить не реже, чем раз в T_ssb (жёсткое требование
 *      стандарта; без него сота не обнаруживается и UE не входит в сеть);
 *   2) данные — мягкое, по спросу.
 * Смешивать их нельзя: именно смешение (каждой соте полный срез в одном
 * круговом обходе) и приводит к «нарушению SSB» — визит SSB становится равен
 * периоду обхода данных.
 *
 * Модуль — чистый аудитор: расписание ему передаётся (единственный источник
 * правды — файл расписания, загруженный в mac_config/beam_info), а модуль
 * считает по нему:
 *   - измеренный период SSB-визита каждой соты и его соответствие T_ssb;
 *   - измеренный период визита данных;
 *   - долю бюджета на broadcast и на данные (в активных и пустых сотах).
 */
#ifndef NR_BEAM_BUDGET_H
#define NR_BEAM_BUDGET_H

#include <stdint.h>

#define NR_BEAM_BUDGET_MAX_CELLS 4096
#define NR_BEAM_BUDGET_MAX_BEAMS 8
#define NR_BEAM_BUDGET_MAX_PHASES 16384

/* Тип фазы расписания. */
typedef enum {
    NR_BB_PHASE_BC = 0,   /* broadcast-срез: SSB/SIB */
    NR_BB_PHASE_DATA = 1, /* срез данных */
    NR_BB_PHASE_PRACH = 2 /* окно PRACH (UL-визит), двухпериодное расписание */
} nr_bb_phase_type_t;

typedef struct {
    int      enabled;
    int      n_cells;
    int      n_beams;
    int      t_ssb_slots;                 /* требуемый период SSB, слотов */

    /* Расписание (копия из beam_info) */
    int      n_phases;
    int      period_slots;                /* сумма длительностей фаз */
    int      phase_slots[NR_BEAM_BUDGET_MAX_PHASES];
    int      phase_type[NR_BEAM_BUDGET_MAX_PHASES];
    int      phase_cells[NR_BEAM_BUDGET_MAX_PHASES][NR_BEAM_BUDGET_MAX_BEAMS];

    uint64_t slot;                        /* текущий слот от начала прогона */

    /* Бюджет */
    uint64_t slots_bc;
    uint64_t slots_prach;                 /* фазы типа 2 (окна PRACH, UL) */
    uint64_t slots_data_act;
    uint64_t slots_data_empty;
    uint64_t slots_idle;                  /* фазы, где луч не обслуживает ни одной соты */

    /* Аудит периодов: для каждой соты — слот последнего SSB- и data-визита */
    uint64_t *last_bc;                    /* [n_cells], UINT64_MAX = не было */
    uint64_t *last_data;                  /* [n_cells] */
    uint64_t bc_gap_sum, bc_gap_n;        /* сумма/число интервалов SSB-визитов (все) */
    uint64_t bc_gap_sum_act, bc_gap_n_act;     /* то же для сот с абонентами */
    uint64_t bc_gap_sum_idle, bc_gap_n_idle;   /* то же для сот без абонентов */
    uint64_t data_gap_sum, data_gap_n;    /* то же для данных */

    int      bc_cells_seen;               /* сколько сот получили SSB хотя бы раз */
    int      phase_prev;                  /* индекс фазы на прошлом тике (-1 = старт) */
} nr_beam_budget_t;

/* Задать расписание. Возвращает 1, если аудит включён. */
int nr_beam_budget_set_schedule(nr_beam_budget_t *bb,
                                int n_cells, int n_beams, int t_ssb_slots,
                                int n_phases, int period_slots,
                                const int *phase_slots,
                                const int *phase_type,
                                const int *phase_cells_flat /* [phase*MAX_BEAMS + b] */);

/* Один слот: определить текущую фазу, обновить бюджет и интервалы визитов.
 * active[c] != 0 — в соте c есть абоненты. */
void nr_beam_budget_tick(nr_beam_budget_t *bb, const uint8_t *active);

void nr_beam_budget_done(nr_beam_budget_t *bb);

/* Доля бюджета луча на broadcast (0..1). */
double nr_beam_budget_bc_share(const nr_beam_budget_t *bb);

/* Измеренный средний период SSB-визита, мс (0 = визитов ещё нет). */
double nr_beam_budget_ssb_period_ms(const nr_beam_budget_t *bb, double slot_ms);
/* То же отдельно по классам: активные соты и пустые. */
double nr_beam_budget_ssb_period_active_ms(const nr_beam_budget_t *bb, double slot_ms);
double nr_beam_budget_ssb_period_idle_ms(const nr_beam_budget_t *bb, double slot_ms);

/* Измеренный средний период визита данных, мс (0 = визитов ещё нет). */
double nr_beam_budget_data_period_ms(const nr_beam_budget_t *bb, double slot_ms);

/* 1 — измеренный период SSB укладывается в T_ssb. */
int nr_beam_budget_meets_ssb(const nr_beam_budget_t *bb, double slot_ms);

/* Обязательная загрузка по формуле N*c_bc/(B*T_ssb) — сколько бюджета
 * потребует SSB-развёртка при заданном периоде (для сравнения с измеренным). */
double nr_beam_budget_mandatory_load(const nr_beam_budget_t *bb);

#endif /* NR_BEAM_BUDGET_H */
