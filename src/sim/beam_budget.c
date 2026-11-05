/* Бюджет времени луча и аудит расписания обхода сот — см. beam_budget.h. */
#include "beam_budget.h"

#include <stdlib.h>
#include <string.h>

static void bb_note_visit(uint64_t *last, uint64_t slot, uint64_t *sum, uint64_t *n, int *seen)
{
    if (last == NULL)
        return;
    if (*last != UINT64_MAX && slot >= *last) {
        *sum += slot - *last;
        (*n)++;
    } else if (*last == UINT64_MAX && seen != NULL) {
        (*seen)++;
    }
    *last = slot;
}

int nr_beam_budget_set_schedule(nr_beam_budget_t *bb,
                                int n_cells, int n_beams, int t_ssb_slots,
                                int n_phases, int period_slots,
                                const int *phase_slots,
                                const int *phase_type,
                                const int *phase_cells_flat)
{
    if (bb == NULL)
        return 0;
    nr_beam_budget_done(bb);
    memset(bb, 0, sizeof(*bb));

    if (n_cells <= 0 || n_beams <= 0 || n_phases <= 0 || period_slots <= 0 ||
        phase_slots == NULL || phase_type == NULL || phase_cells_flat == NULL)
        return 0;
    if (n_cells > NR_BEAM_BUDGET_MAX_CELLS)
        n_cells = NR_BEAM_BUDGET_MAX_CELLS;
    if (n_beams > NR_BEAM_BUDGET_MAX_BEAMS)
        n_beams = NR_BEAM_BUDGET_MAX_BEAMS;
    if (n_phases > NR_BEAM_BUDGET_MAX_PHASES)
        n_phases = NR_BEAM_BUDGET_MAX_PHASES;

    /* Сумма фаз должна совпадать с заявленным периодом, иначе расписание
     * противоречиво и аудит бессмысленен. */
    int sum = 0;
    for (int p = 0; p < n_phases; p++) {
        if (phase_slots[p] <= 0)
            return 0;
        sum += phase_slots[p];
    }
    if (sum != period_slots)
        return 0;

    bb->n_cells = n_cells;
    bb->n_beams = n_beams;
    bb->t_ssb_slots = t_ssb_slots;
    bb->n_phases = n_phases;
    bb->period_slots = period_slots;
    for (int p = 0; p < n_phases; p++) {
        bb->phase_slots[p] = phase_slots[p];
        bb->phase_type[p] = phase_type[p];
        for (int b = 0; b < n_beams; b++)
            bb->phase_cells[p][b] = phase_cells_flat[p * NR_BEAM_BUDGET_MAX_BEAMS + b];
    }

    bb->last_bc = (uint64_t *)malloc((size_t)n_cells * sizeof(uint64_t));
    bb->last_data = (uint64_t *)malloc((size_t)n_cells * sizeof(uint64_t));
    if (bb->last_bc == NULL || bb->last_data == NULL) {
        nr_beam_budget_done(bb);
        return 0;
    }
    for (int c = 0; c < n_cells; c++) {
        bb->last_bc[c] = UINT64_MAX;
        bb->last_data[c] = UINT64_MAX;
    }
    bb->enabled = 1;
    bb->phase_prev = -1;
    return 1;
}

void nr_beam_budget_done(nr_beam_budget_t *bb)
{
    if (bb == NULL)
        return;
    free(bb->last_bc);
    free(bb->last_data);
    bb->last_bc = NULL;
    bb->last_data = NULL;
    bb->enabled = 0;
}

void nr_beam_budget_tick(nr_beam_budget_t *bb, const uint8_t *active)
{
    if (bb == NULL || !bb->enabled)
        return;

    /* Текущая фаза по абсолютному слоту. */
    int s = (int)(bb->slot % (uint64_t)bb->period_slots);
    int p = 0;
    for (; p < bb->n_phases; p++) {
        if (s < bb->phase_slots[p])
            break;
        s -= bb->phase_slots[p];
    }
    if (p >= bb->n_phases)
        p = bb->n_phases - 1;

    const int is_bc = (bb->phase_type[p] == NR_BB_PHASE_BC);
    const int is_prach = (bb->phase_type[p] == NR_BB_PHASE_PRACH);
    if (is_bc) {
        bb->slots_bc++;
    } else if (is_prach) {
        /* UL-окно PRACH — отдельный класс: не путать с data-срезами */
        bb->slots_prach++;
    } else {
        int any_active = 0;
        int any_cell = 0;
        for (int b = 0; b < bb->n_beams; b++) {
            const int c = bb->phase_cells[p][b];
            if (c >= 0 && c < bb->n_cells) {
                any_cell = 1;
                if (active != NULL && active[c]) {
                    any_active = 1;
                    break;
                }
            }
        }
        if (!any_cell)
            bb->slots_idle++;
        else if (any_active)
            bb->slots_data_act++;
        else
            bb->slots_data_empty++;
    }

    /* Визиты отмечаем при СМЕНЕ фазы (фаза может начинаться в любом слоте).
     * Интервал считаем ОДИН раз на визит, а класс (активная/пустая) только
     * выбирает счётчик — иначе повторный вызов сбрасывает last и gap = 0. */
    if (p != bb->phase_prev) {
        bb->phase_prev = p;
        for (int b = 0; b < bb->n_beams; b++) {
            const int c = bb->phase_cells[p][b];
            if (c < 0 || c >= bb->n_cells)
                continue;
            const int is_act = (active != NULL && active[c]) ? 1 : 0;
            uint64_t *last = is_bc ? &bb->last_bc[c] : &bb->last_data[c];
            if (*last != UINT64_MAX && bb->slot >= *last) {
                const uint64_t gap = bb->slot - *last;
                if (is_bc) {
                    bb->bc_gap_sum += gap;
                    bb->bc_gap_n++;
                    if (is_act) {
                        bb->bc_gap_sum_act += gap;
                        bb->bc_gap_n_act++;
                    } else {
                        bb->bc_gap_sum_idle += gap;
                        bb->bc_gap_n_idle++;
                    }
                } else {
                    bb->data_gap_sum += gap;
                    bb->data_gap_n++;
                }
            } else if (is_bc) {
                bb->bc_cells_seen++;
            }
            *last = bb->slot;
        }
    }

    bb->slot++;
}

double nr_beam_budget_bc_share(const nr_beam_budget_t *bb)
{
    if (bb == NULL || !bb->enabled)
        return 0.0;
    const uint64_t total = bb->slots_bc + bb->slots_prach + bb->slots_data_act +
                           bb->slots_data_empty + bb->slots_idle;
    if (total == 0)
        return 0.0;
    return (double)bb->slots_bc / (double)total;
}

double nr_beam_budget_ssb_period_ms(const nr_beam_budget_t *bb, double slot_ms)
{
    if (bb == NULL || !bb->enabled || bb->bc_gap_n == 0)
        return 0.0;
    return ((double)bb->bc_gap_sum / (double)bb->bc_gap_n) * slot_ms;
}

double nr_beam_budget_ssb_period_active_ms(const nr_beam_budget_t *bb, double slot_ms)
{
    if (bb == NULL || !bb->enabled || bb->bc_gap_n_act == 0)
        return 0.0;
    return ((double)bb->bc_gap_sum_act / (double)bb->bc_gap_n_act) * slot_ms;
}

double nr_beam_budget_ssb_period_idle_ms(const nr_beam_budget_t *bb, double slot_ms)
{
    if (bb == NULL || !bb->enabled || bb->bc_gap_n_idle == 0)
        return 0.0;
    return ((double)bb->bc_gap_sum_idle / (double)bb->bc_gap_n_idle) * slot_ms;
}

double nr_beam_budget_data_period_ms(const nr_beam_budget_t *bb, double slot_ms)
{
    if (bb == NULL || !bb->enabled || bb->data_gap_n == 0)
        return 0.0;
    return ((double)bb->data_gap_sum / (double)bb->data_gap_n) * slot_ms;
}

int nr_beam_budget_meets_ssb(const nr_beam_budget_t *bb, double slot_ms)
{
    if (bb == NULL || !bb->enabled)
        return 1;
    const double per = nr_beam_budget_ssb_period_ms(bb, slot_ms);
    if (per <= 0.0)
        return 1;   /* ещё нет данных — не обвиняем */
    return (per <= (double)bb->t_ssb_slots * slot_ms + 1e-9) ? 1 : 0;
}

double nr_beam_budget_mandatory_load(const nr_beam_budget_t *bb)
{
    if (bb == NULL || !bb->enabled || bb->n_beams <= 0 || bb->t_ssb_slots <= 0)
        return 0.0;
    /* c_bc = длительность самой короткой broadcast-фазы расписания. */
    int c_bc = 0;
    for (int p = 0; p < bb->n_phases; p++) {
        if (bb->phase_type[p] == NR_BB_PHASE_BC &&
            (c_bc == 0 || bb->phase_slots[p] < c_bc))
            c_bc = bb->phase_slots[p];
    }
    if (c_bc <= 0)
        return 0.0;
    return (double)bb->n_cells * (double)c_bc /
           ((double)bb->n_beams * (double)bb->t_ssb_slots);
}
