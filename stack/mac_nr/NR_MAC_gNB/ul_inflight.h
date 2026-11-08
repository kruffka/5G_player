/*
 * Учёт объёма UL, выданного грантами, но ещё не принятого (sched_ul_bytes).
 *
 * Окно BSR в ul_effective_backlog() считается как
 *     B = estimated_ul_buffer - sched_ul_bytes,
 * поэтому каждый грант обязан быть возвращён из этого счётчика ровно один раз:
 *   - при успешном приёме PUSCH — на объём принятого MAC PDU (nr_rx_sdu);
 *   - при неудачной передаче (CRC fail / DTX) — на объём выданного TB.
 * Если неудачу не вернуть, счётчик растёт монотонно, окно схлопывается в 0 и
 * UL деградирует, хотя каждая отдельная ошибка единичная (регрессия A3:
 * radio_config.disable_harq включал ветку без HARQ-фидбека, где возврата не
 * было, — [UL legacy] inflight ≫ B_bsr при B_eff = 0).
 *
 * Функция вынесена в заголовок, чтобы контракт проверялся юнит-тестом
 * tests/test_ul_inflight.c без линковки всего стека MAC.
 */
#ifndef UL_INFLIGHT_H
#define UL_INFLIGHT_H

#include <stdint.h>

/* Вернуть bytes из бюджета in-flight.
 * Возвращает новое значение счётчика; отрицательным он не становится
 * (пере-возврат — это ошибка учёта, а не кредит на будущие гранты). */
static inline int nr_ul_inflight_release(int sched_ul_bytes, uint32_t bytes)
{
  if (bytes == 0)
    return sched_ul_bytes;
  if ((int64_t)bytes >= (int64_t)sched_ul_bytes)
    return 0;
  return sched_ul_bytes - (int)bytes;
}

#endif /* UL_INFLIGHT_H */
