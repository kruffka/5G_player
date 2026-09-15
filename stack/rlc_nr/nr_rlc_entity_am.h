/*
 * Licensed to the OpenAirInterface (OAI) Software Alliance under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.
 * The OpenAirInterface Software Alliance licenses this file to You under
 * the OAI Public License, Version 1.1  (the "License"); you may not use this file
 * except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.openairinterface.org/?page_id=698
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *-------------------------------------------------------------------------------
 * For more information about the OpenAirInterface (OAI) Software Alliance:
 *      contact@openairinterface.org
 */

#ifndef _NR_RLC_ENTITY_AM_H_
#define _NR_RLC_ENTITY_AM_H_

#include "nr_rlc_entity.h"
#include "nr_rlc_sdu.h"
#include "nr_rlc_pdu.h"
#include "nr_rlc_rx_manager.h"

typedef struct {
  nr_rlc_entity_t common;

  /* configuration */
  int t_poll_retransmit;
  int t_reassembly;
  int t_status_prohibit;
  int poll_pdu;              /* -1 means infinity */
  int poll_byte;             /* -1 means infinity */
  int max_retx_threshold;
  int sn_field_length;

  /* Динамическая (RTT-зависимая) адаптация таймеров. См. rlc_entity_conf_t.
   * Ранги [_min,_max] в мс; _min<0 или _max<0 = не адаптировать этот таймер.
   * last_rtt_ms - последний применённый RTT (анти-трепет: не переписываем
   * таймеры, если RTT не изменился). */
  bool   dynamic_timers;
  double status_prohibit_alpha;
  /* Порог «пренебрежимого» t-StatusProhibit (мс): ниже него таймер квантуется
   * в 0 («запрет снят»), иначе округляется вверх к сетке TS 38.331.
   * См. nr_rlc_am_adapt_timers(). */
  double status_prohibit_zero_band_ms;
  /* Шаг квантования таймеров (мс): 0 = сетка TS 38.331, > 0 = арифметическая
   * сетка с этим шагом. См. apply_timer_target(). */
  double timer_quantum_ms;
  double delta_pr_ms;
  double delta_ry_ms;
  double t_proc_ms;
  double t_sched_ul_ms;
  double t_grant_ms;
  int    t_reassembly_min;
  int    t_reassembly_max;
  int    t_poll_retransmit_min;
  int    t_poll_retransmit_max;
  int    t_status_prohibit_min;
  int    t_status_prohibit_max;
  double last_rtt_ms;
  uint64_t last_timer_update_ms;
  bool timer_update_initialized;
  /* Диагностика последнего пересчёта (для таблицы [AM timer adaptation] в
   * отчёте): цели до квантования/гистерезиса, RTT и признак того, что
   * гистерезис отклонил смену. Применённые значения — это сами t_* (их читает
   * nr_rlc_am_get_timer_state()). Заполняется в nr_rlc_am_adapt_timers(). */
  bool   dyn_have_rtt;
  double dyn_rtt_ms;
  double dyn_target_reasm_ms;
  double dyn_target_poll_ms;
  double dyn_target_sp_ms;
  /* Квантованная к допустимым значениям TS 38.331 и ограниченная диапазоном
   * [min..max] цель — то, что реально может быть поставлено (может отличаться
   * от dyn_target_* и от t_*, если мешает гистерезис). */
  int    dyn_legal_reasm;
  int    dyn_legal_poll;
  int    dyn_legal_sp;
  bool   dyn_blocked_reasm;
  bool   dyn_blocked_poll;
  bool   dyn_blocked_sp;

  int sn_modulus;
  int window_size;

  /* runtime rx */
  int rx_next;
  int rx_next_status_trigger;
  int rx_highest_status;
  int rx_next_highest;

  int status_triggered;

  /* runtime tx */
  int tx_next;
  int tx_next_ack;
  int poll_sn;
  int pdu_without_poll;
  int byte_without_poll;
  int force_poll;

  /* set to the latest know time by the user of the module. Unit: us
   * (слот-точное время; таймеры конфигурации в мс домножаются на 1000). */
  uint64_t t_current;

  /* deal with logging of buffer full */
  uint64_t t_log_buffer_full;
  int      sdu_rejected;

  /* Timers (stores the TTI of activation, 0 means not active) */
  uint64_t t_poll_retransmit_start;
  uint64_t t_reassembly_start;
  uint64_t t_status_prohibit_start;
  /* Интегратор занятости окна SN (см. rlc_am_window_stats_update): последний
   * такт интегрирования (us, слот-точный) и dist на нём (SN).
   * last_t == 0 => ещё не начат. */
  uint64_t win_util_last_t;
  uint32_t win_util_last_dist;
  /* Остаток времени (<1 мс) между тактами интегрирования, чтобы оконные
   * метрики оставались в мс при тиках каждые 125 us. */
  uint64_t win_dt_acc_us;
  /* true, пока окно занято на 100% — для подсчёта эпизодов столла. */
  bool window_stall_active;

  /* RLF по исчерпанию ретрансмиссий: докладываем верхнему уровню один раз на
   * "эпизод" (сброс при re-establishment), а не для каждого SDU, дошедшего до
   * max_retx_threshold. Иначе лог заваливается повторными max-retx событиями и
   * счётчик rlf_events многократно завышается для одного и того же сбоя. */
  bool rlf_reported;

  /* rx management */
  nr_rlc_rx_manager_t *rx;
  int                 rx_size;
  int                 rx_maxsize;

  /* tx management */
  nr_rlc_sdu_segment_t *tx_list;
  nr_rlc_sdu_segment_t *tx_end;
  int                  tx_size;
  int                  tx_maxsize;

  nr_rlc_sdu_segment_t *wait_list;
  nr_rlc_sdu_segment_t *wait_end;

  nr_rlc_sdu_segment_t *retransmit_list;
} nr_rlc_entity_am_t;

void nr_rlc_entity_am_recv_sdu(nr_rlc_entity_t *entity,
                               char *buffer, int size,
                               int sdu_id);
void nr_rlc_entity_am_recv_pdu(nr_rlc_entity_t *entity,
                               char *buffer, int size);
nr_rlc_entity_buffer_status_t nr_rlc_entity_am_buffer_status(
    nr_rlc_entity_t *entity, int maxsize);
int nr_rlc_entity_am_generate_pdu(nr_rlc_entity_t *entity,
                                  char *buffer, int size);
void nr_rlc_entity_am_set_time(nr_rlc_entity_t *entity, uint64_t now);
void nr_rlc_entity_am_discard_sdu(nr_rlc_entity_t *_entity, int sdu_id);
void nr_rlc_entity_am_reestablishment(nr_rlc_entity_t *_entity);
void nr_rlc_entity_am_delete(nr_rlc_entity_t *entity);
int nr_rlc_entity_am_available_tx_space(nr_rlc_entity_t *entity);

#endif /* _NR_RLC_ENTITY_AM_H_ */
