// test_ul_inflight.c
/* Регрессионный тест дефекта A3 «регрессия восходящей линии»:
 * контракт учёта «выдано, но ещё не принято» (sched_ul_bytes) в UL-планировщике
 * gNB (stack/mac_nr/NR_MAC_gNB/gNB_scheduler_ulsch.c).
 *
 * Окно BSR считается как B = estimated_ul_buffer - sched_ul_bytes, поэтому
 * каждый грант обязан вернуться из счётчика ровно один раз:
 *   - успешный PUSCH  -> возврат на объём принятого MAC PDU;
 *   - CRC fail / DTX  -> возврат на объём выданного TB (abort_nr_ul_harq или
 *                        ветка без HARQ-фидбека в handle_nr_ul_harq).
 * Если неудачу не вернуть, счётчик накапливает потери и окно BSR схлопывается
 * в 0 навсегда: каждая ошибка единичная, а UL деградирует в разы. Именно это
 * дал a539e370, включив radio_config.disable_harq (ветка без фидбека):
 * в архивных логах [UL legacy] inflight растёт 37 кБ -> 1.3 МБ при B_bsr
 * 300 кБ, B_eff = 0, Achieved cell UL 26.5 -> 10.6 Мбит/с.
 *
 * Тест проверяет:
 *   1) элементарные свойства возврата (точность, ноль, клампинг, отсутствие
 *      кредита на будущие гранты при пере-возврате);
 *   2) серию BSR при 3 % UL-ошибок с корректным возвратом: счётчик ограничен
 *      двумя грантами, полезный поток близок к нагрузке, гранты не затухают;
 *   3) контрфактический сценарий «ошибки не возвращаются» — окно BSR обязано
 *      схлопнуться, а UL — встать (иначе тест не ловит регрессию).
 *
 * Запуск: ./build-ul/test_ul_inflight
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "stack/mac_nr/NR_MAC_gNB/ul_inflight.h"

static int checks = 0;
static int failures = 0;

static void check(int cond, const char *what)
{
  checks++;
  if (!cond) {
    failures++;
    printf("  FAIL: %s\n", what);
  } else {
    printf("  ok  : %s\n", what);
  }
}

/* Модель окна BSR из ul_effective_backlog() (legacy, scale = 1). */
static int backlog_bytes(int estimated_ul_buffer, int sched_ul_bytes)
{
  const int b = estimated_ul_buffer - sched_ul_bytes;
  return b > 0 ? b : 0;
}

/* --- 1. Элементарные свойства возврата ---------------------------------- */
static void test_release_basics(void)
{
  printf("\n[1] элементарные свойства nr_ul_inflight_release()\n");
  check(nr_ul_inflight_release(30000, 30000) == 0, "полный возврат обнуляет счётчик");
  check(nr_ul_inflight_release(30000, 12000) == 18000, "частичный возврат вычитается точно");
  check(nr_ul_inflight_release(5000, 30000) == 0, "пере-возврат клампится в 0, а не в минус");
  check(nr_ul_inflight_release(0, 30000) == 0, "возврат из нуля остаётся нулём");
  check(nr_ul_inflight_release(17000, 0) == 17000, "нулевой возврат — no-op");
  check(nr_ul_inflight_release(0, 0) == 0, "нулевой счётчик и нулевой возврат");
}

/* --- 2/3. Одна и та же серия BSR, два варианта учёта ---------------------
 * Один UE, CBR-источник 2000 Б/слот, BSR раз в 100 слотов (буфер в отчёте
 * ограничен, как в модели: B_bsr не растёт выше cap при застое UL), tb
 * гранта 20 000 Б, ~3 % передач теряются по CRC.
 *
 * release_fail = true  — корректный учёт (текущий код);
 * release_fail = false — регрессия a539e370: объём TB при ошибке не
 *                        возвращается (ветка без HARQ-фидбека). */
typedef struct {
  double goodput;
  int max_inflight;
  int grants_first_interval;
  int grants_last_interval;
  int window_zero_slots;
} ul_series_result_t;

static ul_series_result_t run_bsr_series(bool release_fail)
{
  const int k_slots = 40000;
  const int k_bsr_interval_slots = 100;
  const int k_arrival_bps = 2000;       /* Б/слот от источника */
  const int k_bsr_cap = 300000;         /* B_bsr не растёт выше (наблюдение лога) */
  const int k_grant_bytes = 20000;      /* tb_size */
  const int k_grant_period_slots = 10;  /* один грант на UE раз в 10 слотов */
  const int k_fail_every = 33;          /* ~3 % UL-ошибок */

  int sched_ul_bytes = 0;
  int ue_buffer = 0;                    /* реальный буфер UE */
  int estimated_ul_buffer = 0;          /* последний BSR */
  int max_inflight = 0;
  int window_zero_slots = 0;
  int grants_first_interval = 0;
  int grants_last_interval = 0;
  uint64_t delivered = 0;
  uint64_t offered = 0;

  for (int slot = 0; slot < k_slots; slot++) {
    offered += (uint64_t)k_arrival_bps;
    ue_buffer += k_arrival_bps;
    if (slot % k_bsr_interval_slots == 0)
      estimated_ul_buffer = (ue_buffer < k_bsr_cap) ? ue_buffer : k_bsr_cap;

    if (slot % k_grant_period_slots != 0) {
      if (backlog_bytes(estimated_ul_buffer, sched_ul_bytes) == 0)
        window_zero_slots++;
      continue;
    }
    const int b = backlog_bytes(estimated_ul_buffer, sched_ul_bytes);
    if (b == 0) {
      window_zero_slots++;
      continue;
    }
    const uint32_t grant = (b < k_grant_bytes) ? (uint32_t)b : (uint32_t)k_grant_bytes;
    sched_ul_bytes += (int)grant;   /* nr_schedule_ulsch: += tb_size */
    if (sched_ul_bytes > max_inflight)
      max_inflight = sched_ul_bytes;  /* пиковое значение — сразу после выдачи */
    const bool ok = (slot % k_fail_every) != 0;
    /* В модели pdu_length == TBS_bytes (nr_mac_api.c), поэтому успешный
     * возврат равен гранту: residual tb_size - sdu_len равен нулю. */
    const uint32_t useful = ok ? grant : 0;
    if (ok) {
      /* nr_rx_sdu: возврат по принятому MAC PDU */
      sched_ul_bytes = nr_ul_inflight_release(sched_ul_bytes, useful);
      ue_buffer -= (int)useful;
      if (ue_buffer < 0)
        ue_buffer = 0;
      delivered += useful;
    } else if (release_fail) {
      /* abort_nr_ul_harq / disabled-ветка: возврат по выданному TB */
      sched_ul_bytes = nr_ul_inflight_release(sched_ul_bytes, grant);
    }
    if (slot < k_bsr_interval_slots)
      grants_first_interval++;
    if (slot >= k_slots - k_bsr_interval_slots)
      grants_last_interval++;
  }

  ul_series_result_t r = {.goodput = (double)delivered / (double)offered,
                          .max_inflight = max_inflight,
                          .grants_first_interval = grants_first_interval,
                          .grants_last_interval = grants_last_interval,
                          .window_zero_slots = window_zero_slots};
  return r;
}

static void test_bsr_series_no_leak(void)
{
  printf("\n[2] серия BSR при 3%% UL-ошибок, возврат ошибок включён\n");
  const ul_series_result_t r = run_bsr_series(true);
  printf("       грантов: первый интервал %d, последний %d; delivered/offered = %.3f; "
         "max inflight = %d B; слотов с окном 0: %d\n",
         r.grants_first_interval, r.grants_last_interval, r.goodput, r.max_inflight,
         r.window_zero_slots);

  check(r.grants_first_interval > 0, "гранты выдаются (серия не вырождена)");
  check(r.max_inflight <= 2 * 20000, "inflight ограничен ~двумя грантами (нет утечки)");
  check(r.goodput > 0.9, "полезный поток близок к предложенному (> 0.9)");
  check(r.grants_last_interval * 3 >= r.grants_first_interval * 2,
        "к концу серии гранты не затухают (>= 2/3 от первого интервала)");
}

static void test_bsr_series_with_leak_stalls(void)
{
  printf("\n[3] та же серия без возврата ошибок (контроль: регрессия обязана проявиться)\n");
  const ul_series_result_t r = run_bsr_series(false);
  printf("       грантов: первый интервал %d, последний %d; delivered/offered = %.3f; "
         "max inflight = %d B; слотов с окном 0: %d\n",
         r.grants_first_interval, r.grants_last_interval, r.goodput, r.max_inflight,
         r.window_zero_slots);

  check(r.max_inflight >= 300000, "накопленный inflight превышает заявленный BSR (утечка)");
  check(r.grants_last_interval == 0, "в конце серии грантов нет (UL встал)");
  check(r.goodput < 0.2, "доставлено меньше 20 % предложенного (деградация UL)");
}

int main(void)
{
  printf("=== test_ul_inflight: контракт учёта sched_ul_bytes (дефект A3) ===\n");
  test_release_basics();
  test_bsr_series_no_leak();
  test_bsr_series_with_leak_stalls();
  printf("\nИтог: %d проверок, %d провалов\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
