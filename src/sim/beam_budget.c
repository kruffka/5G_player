/* Бюджет времени луча — см. beam_budget.h. */
#include "beam_budget.h"

#include <stdlib.h>
#include <string.h>

#define NR_BB_MAX_BEAMS 16

typedef struct {
    int cell;      /* какую соту луч обслуживает */
    int phase_bc;  /* 1 = broadcast-срез, 0 = data-срез */
    int left;      /* слотов осталось в срезе */
} bb_track_t;

/* Расписание на прогон одно; состояние держим внутри модуля. */
static bb_track_t g_tr[NR_BB_MAX_BEAMS];

static void bb_visit(nr_beam_budget_t *bb, int cell)
{
    if (bb->last_slot == NULL || cell < 0 || cell >= bb->n_cells)
        return;
    if (bb->last_slot[cell] != UINT64_MAX && bb->slot >= bb->last_slot[cell]) {
        bb->cycle_sum += bb->slot - bb->last_slot[cell];
        bb->visits++;
    }
    bb->last_slot[cell] = bb->slot;
}

void nr_beam_budget_init(nr_beam_budget_t *bb, int mode, int n_cells, int n_beams,
                         int t_ssb_slots, int c_bc_slots, int data_slots,
                         int n_active_hint)
{
    if (bb == NULL)
        return;
    memset(bb, 0, sizeof(*bb));
    memset(g_tr, 0, sizeof(g_tr));

    if (n_cells <= 0 || n_beams <= 0 || n_beams > NR_BB_MAX_BEAMS ||
        t_ssb_slots <= 0 || c_bc_slots <= 0 || data_slots <= 0)
        return;
    if (n_cells > NR_BEAM_BUDGET_MAX_CELLS)
        n_cells = NR_BEAM_BUDGET_MAX_CELLS;

    bb->mode        = mode;
    bb->n_cells     = n_cells;
    bb->n_beams     = n_beams;
    bb->t_ssb_slots = t_ssb_slots;
    bb->c_bc_slots  = c_bc_slots;
    bb->data_slots  = data_slots;
    bb->n_active    = n_active_hint;

    bb->last_slot = (uint64_t *)malloc((size_t)n_cells * sizeof(uint64_t));
    if (bb->last_slot == NULL)
        return;
    for (int i = 0; i < n_cells; i++)
        bb->last_slot[i] = UINT64_MAX;

    /* Луч b стартует с соты b и идёт с шагом B: пулы сот не пересекаются. */
    for (int b = 0; b < n_beams; b++) {
        g_tr[b].cell     = b % n_cells;
        g_tr[b].phase_bc = 1;
        g_tr[b].left     = c_bc_slots;
    }
    bb->enabled = 1;
}

void nr_beam_budget_done(nr_beam_budget_t *bb)
{
    if (bb != NULL && bb->last_slot != NULL) {
        free(bb->last_slot);
        bb->last_slot = NULL;
        bb->enabled = 0;
    }
}

void nr_beam_budget_tick(nr_beam_budget_t *bb, const uint8_t *active)
{
    if (bb == NULL || !bb->enabled)
        return;

    for (int b = 0; b < bb->n_beams; b++) {
        bb_track_t *t = &g_tr[b];

        /* Визит фиксируем на входе в broadcast-срез: это «новый заход» в соту,
         * следующий за ним data-срез визитом не считается. */
        if (t->phase_bc && t->left == bb->c_bc_slots)
            bb_visit(bb, t->cell);

        const int act =
            (active != NULL && t->cell < bb->n_cells && active[t->cell]) ? 1 : 0;

        if (t->phase_bc)
            bb->slots_bc++;
        else if (act)
            bb->slots_data_act++;
        else
            bb->slots_data_empty++;

        if (--t->left > 0)
            continue;

        if (t->phase_bc) {
            if (bb->mode == NR_BEAM_HOP_ACTIVITY && !act) {
                t->cell     = (t->cell + bb->n_beams) % bb->n_cells;
                t->phase_bc = 1;
                t->left     = bb->c_bc_slots;
            } else {
                t->phase_bc = 0;
                t->left     = bb->data_slots;
            }
        } else {
            t->cell     = (t->cell + bb->n_beams) % bb->n_cells;
            t->phase_bc = 1;
            t->left     = bb->c_bc_slots;
        }
    }
    bb->slot++;
}

double nr_beam_budget_overhead(const nr_beam_budget_t *bb)
{
    if (bb == NULL || !bb->enabled)
        return 0.0;
    const uint64_t total = bb->slots_bc + bb->slots_data_act + bb->slots_data_empty;
    if (total == 0)
        return 0.0;
    return (double)bb->slots_bc / (double)total;
}

double nr_beam_budget_cycle_ms(const nr_beam_budget_t *bb, double slot_ms)
{
    if (bb == NULL || !bb->enabled || bb->visits == 0)
        return 0.0;
    return ((double)bb->cycle_sum / (double)bb->visits) * slot_ms;
}

int nr_beam_budget_meets_ssb(const nr_beam_budget_t *bb, double slot_ms)
{
    if (bb == NULL || !bb->enabled)
        return 1;
    const double cyc = nr_beam_budget_cycle_ms(bb, slot_ms);
    if (cyc <= 0.0)
        return 1;
    return (cyc <= (double)bb->t_ssb_slots * slot_ms + 1e-9) ? 1 : 0;
}

double nr_beam_budget_mandatory_load(const nr_beam_budget_t *bb)
{
    if (bb == NULL || !bb->enabled)
        return 0.0;
    return (double)bb->n_cells * (double)bb->c_bc_slots /
           ((double)bb->n_beams * (double)bb->t_ssb_slots);
}

double nr_beam_budget_cycle_formula_ms(const nr_beam_budget_t *bb, double slot_ms)
{
    if (bb == NULL || !bb->enabled)
        return 0.0;
    if (bb->mode == NR_BEAM_HOP_ACTIVITY) {
        const int act  = bb->n_active > 0 ? bb->n_active : 1;
        const int rest = bb->n_cells - act;
        const double slots =
            ((double)act * (bb->data_slots + bb->c_bc_slots) +
             (double)rest * bb->c_bc_slots) / (double)bb->n_beams;
        return slots * slot_ms;
    }
    return ((double)bb->n_cells / (double)bb->n_beams) *
           (double)(bb->c_bc_slots + bb->data_slots) * slot_ms;
}
