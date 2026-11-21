#include <stdbool.h>
#include <stdio.h>

#include "stack/mac_nr/NR_MAC_gNB/cell_hop_ul_gate.h"

static int failures;

static void check(bool actual, bool expected, const char *name)
{
  if (actual != expected) {
    printf("FAIL: %s\n", name);
    failures++;
  }
}

int main(void)
{
  check(nr_sfn_slot_to_absolute(81919, true, 1023, 79, 80) == 81919,
    true, "current slot remains stable at the end of the SFN cycle");
  check(nr_sfn_slot_to_absolute(81919, true, 0, 0, 80) == 81920,
    true, "future slot unwraps across SFN 1023 to 0");
  check(nr_cell_hop_ul_gate_allows(1, 23, 23), true,
        "UL data follows the UL schedule cell");
  check(nr_cell_hop_ul_gate_allows(1, 23, 7), false,
        "a different runtime DL choice cannot replace the UL cell");
  check(nr_cell_hop_ul_gate_allows(2, 23, 23), false,
        "PRACH phase does not admit PUSCH");
  check(nr_cell_hop_ul_gate_allows(0, 23, 23), true,
        "non-PRACH UL phases follow their scheduled cell");

  /* Часы планировщика: без модели (clock_valid=false) — периодический слот,
   * с моделью — монотонный, чтобы таймеры не вырождались в 0. */
  check(nr_sched_now_abs_slot(1234, true, 5, 7, 80) == 1234, true,
        "scheduler clock prefers the monotonic model slot");
  check(nr_sched_now_abs_slot(0, false, 5, 7, 80) == 5 * 80 + 7, true,
        "invalid scheduler clock falls back to frame/slot");

  /* Метки приёма (SR/BSR) — в прошлом: они не должны уезжать на +81920. */
  check(nr_sfn_slot_to_absolute_past(81930, true, 0, 5, 80) == 81925, true,
        "past conversion maps a receive slot right after the SFN wrap");
  check(nr_sfn_slot_to_absolute_past(81930, true, 1023, 79, 80) == 81919, true,
        "past conversion keeps the last slot of the wrapped frame");
  check(nr_sfn_slot_to_absolute_past(1000, true, 12, 32, 80) == 992, true,
        "past conversion is exact inside one SFN cycle");

  if (failures != 0)
    return 1;
  puts("cell-hop UL gate checks passed");
  return 0;
}