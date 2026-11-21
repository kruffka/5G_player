#ifndef CELL_HOP_UL_GATE_H
#define CELL_HOP_UL_GATE_H

#include <stdbool.h>
#include <stdint.h>

/* (frame, slot) -> монотонный абсолютный слот. Годится для ТЕКУЩЕГО и
 * БУДУЩЕГО слота (например, target-slot PUSCH = DCI + k2 + Koffset).
 * ВНИМАНИЕ: для ПРОШЛОГО (frame, slot) функция вернёт «следующий такой же
 * кадр» (+81920 слотов), а не отрицательную дельту — вызывать только для
 * текущего/будущего слота. */
static inline uint64_t nr_sfn_slot_to_absolute(uint64_t current_abs_slot,
                                                bool clock_valid,
                                                int frame,
                                                int slot,
                                                int slots_per_frame)
{
  if (!clock_valid || slots_per_frame <= 0)
    return (uint64_t)frame * (uint64_t)slots_per_frame + (uint64_t)slot;

  const uint64_t sfn_cycle = 1024ULL * (uint64_t)slots_per_frame;
  const uint64_t requested =
      ((uint64_t)(frame % 1024) * (uint64_t)slots_per_frame + (uint64_t)slot) % sfn_cycle;
  const uint64_t current_mod = current_abs_slot % sfn_cycle;
  const uint64_t delta = (requested + sfn_cycle - current_mod) % sfn_cycle;
  return current_abs_slot + delta;
}

/* (frame, slot) -> монотонный абсолютный слот для ПРОШЛОГО события (метка
 * приёма SR/BSR в gNB-времени): берётся ближайшее прошедшее вхождение этого
 * (frame, slot). Нужно, чтобы метрики задержки не ломались на обороте 10-бит
 * SFN: сравнение периодического frame/slot с монотонным слотом гранта после
 * 10.24 с давало задержку в десятки секунд. */
static inline uint64_t nr_sfn_slot_to_absolute_past(uint64_t current_abs_slot,
                                                    bool clock_valid,
                                                    int frame,
                                                    int slot,
                                                    int slots_per_frame)
{
  if (!clock_valid || slots_per_frame <= 0)
    return (uint64_t)frame * (uint64_t)slots_per_frame + (uint64_t)slot;

  const uint64_t sfn_cycle = 1024ULL * (uint64_t)slots_per_frame;
  const uint64_t requested =
      ((uint64_t)(frame % 1024) * (uint64_t)slots_per_frame + (uint64_t)slot) % sfn_cycle;
  const uint64_t current_mod = current_abs_slot % sfn_cycle;
  const uint64_t back = (current_mod + sfn_cycle - requested) % sfn_cycle;
  return (current_abs_slot >= back) ? current_abs_slot - back : 0;
}

/* Монотонный номер слота планировщика. Модель (src/sim/model.c) выставляет
 * beam_info.cell_hop_abs_slot каждый тик ДО планирования этого слота; при
 * запуске без модели (юнит-тесты, прямой вызов gNB) часы невалидны — тогда
 * fallback на периодический номер слота, чтобы таймеры не вырождались в 0.
 * Все чтения абсолютного времени в горячем пути идут через этот helper:
 * иначе на непроинициализированных часах получается now_slot = 0, и
 * gap-метрики, starvation-вес и SR/min-grant-таймеры молча деградируют. */
static inline uint64_t nr_sched_now_abs_slot(uint64_t abs_slot, bool clock_valid,
                                             int frame, int slot,
                                             int slots_per_frame)
{
  if (!clock_valid || slots_per_frame <= 0)
    return (uint64_t)frame * (uint64_t)slots_per_frame + (uint64_t)slot;
  return abs_slot;
}

static inline bool nr_cell_hop_ul_gate_allows(int phase_type,
                                               int scheduled_cell,
                                               int ue_cell)
{
  if (phase_type == 2)
    return false;
  return scheduled_cell == ue_cell;
}

#endif