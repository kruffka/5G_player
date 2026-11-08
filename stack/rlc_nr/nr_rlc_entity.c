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

#include "nr_rlc_entity.h"

#include <math.h>
#include <stdlib.h>

#include "nr_rlc_entity_am.h"
#include "nr_rlc_entity_um.h"
#include "nr_rlc_entity_tm.h"

#include "nr_rlc_configuration.h"


#include "log.h"

#include "time_stat.h"
#include "assertions.h"

static void nr_rlc_entity_get_stats(
    nr_rlc_entity_t *entity,
    nr_rlc_statistics_t *out)
{
// printf("Stats from the RLC entity asked\n");
  uint64_t time_now = time_average_now();
  *out = entity->stats;

  // Get the correct HOL RLC-SDU
  nr_rlc_sdu_segment_t* sdu;
  if (entity->stats.mode == NR_RLC_AM) {
    nr_rlc_entity_am_t* am_entity = (nr_rlc_entity_am_t *) entity;
    if (am_entity->retransmit_list != NULL) {
      sdu = am_entity->retransmit_list;
    } else {
      sdu = am_entity->tx_list;
    }
  } else if (entity->stats.mode == NR_RLC_UM) {
    nr_rlc_entity_um_t* um_entity = (nr_rlc_entity_um_t *) entity;
    sdu = um_entity->tx_list;
  } else {
    nr_rlc_entity_tm_t* tm_entity = (nr_rlc_entity_tm_t *) entity;
    sdu = tm_entity->tx_list;
  }

  // Compute HOL waittime, make sure that segmented packets don't have 'zero' time-of-arrival
  if (sdu != NULL) {
    out->txsdu_wt_us = time_now - sdu->sdu->time_of_arrival;
  } else {
    // No HOL packets --> wait-time == 0
    out->txsdu_wt_us = 0;
  }

  if (entity->avg_time_is_on)
    out->txsdu_avg_time_to_tx = time_average_get_average(entity->txsdu_avg_time_to_tx, time_now);
  else
    out->txsdu_avg_time_to_tx = 0;
}

nr_rlc_entity_t *new_nr_rlc_entity_am(
    int rx_maxsize,
    int tx_maxsize,
    void (*deliver_sdu)(void *deliver_sdu_data, struct nr_rlc_entity_t *entity,
                      char *buf, int size),
    void *deliver_sdu_data,
    void (*sdu_successful_delivery)(void *sdu_successful_delivery_data,
                                    struct nr_rlc_entity_t *entity,
                                    int sdu_id),
    void *sdu_successful_delivery_data,
    void (*max_retx_reached)(void *max_retx_reached_data,
                             struct nr_rlc_entity_t *entity),
    void *max_retx_reached_data,
    int t_poll_retransmit,
    int t_reassembly,
    int t_status_prohibit,
    int poll_pdu,
    int poll_byte,
    int max_retx_threshold,
    int sn_field_length)
{
  nr_rlc_entity_am_t *ret;

  ret = calloc(1, sizeof(nr_rlc_entity_am_t));
  if (ret == NULL) {
    LOG_E(RLC, "%s:%d:%s: out of memory\n", __FILE__, __LINE__, __FUNCTION__);
    exit(1);
  }

  ret->tx_maxsize = tx_maxsize * 5;
  ret->rx_maxsize = rx_maxsize * 5;

  ret->t_poll_retransmit  = t_poll_retransmit;
  ret->t_reassembly       = t_reassembly;
  ret->t_status_prohibit  = t_status_prohibit;
  ret->poll_pdu           = poll_pdu;
  ret->poll_byte          = poll_byte;
  ret->max_retx_threshold = max_retx_threshold;
  ret->sn_field_length    = sn_field_length;

  AssertFatal(sn_field_length == 12 || sn_field_length == 18, "Wrong SN field_length (%d), must be 12 or 18\n", sn_field_length);

  ret->sn_modulus = 1 << ret->sn_field_length;
  ret->window_size = ret->sn_modulus / 2;
  /* Размер окна доступен из статистики (для нормировки метрик окна). */
  ret->common.stats.window_size = (uint32_t)ret->window_size;
  /* Трекер незакрытой дыры сборки: -1 = дыры нет (см. nr_rlc_entity_am.h). */
  ret->hole_sn = -1;
  ret->hole_retries = 0;

  ret->common.recv_pdu           = nr_rlc_entity_am_recv_pdu;
  ret->common.buffer_status      = nr_rlc_entity_am_buffer_status;
  ret->common.generate_pdu       = nr_rlc_entity_am_generate_pdu;
  ret->common.recv_sdu           = nr_rlc_entity_am_recv_sdu;
  ret->common.set_time           = nr_rlc_entity_am_set_time;
  ret->common.discard_sdu        = nr_rlc_entity_am_discard_sdu;
  ret->common.reestablishment    = nr_rlc_entity_am_reestablishment;
  ret->common.delete_entity      = nr_rlc_entity_am_delete;
  ret->common.available_tx_space = nr_rlc_entity_am_available_tx_space;
  ret->common.get_stats       = nr_rlc_entity_get_stats;

  ret->common.deliver_sdu                  = deliver_sdu;
  ret->common.deliver_sdu_data             = deliver_sdu_data;
  ret->common.sdu_successful_delivery      = sdu_successful_delivery;
  ret->common.sdu_successful_delivery_data = sdu_successful_delivery_data;
  ret->common.max_retx_reached             = max_retx_reached;
  ret->common.max_retx_reached_data        = max_retx_reached_data;

  ret->common.stats.mode = NR_RLC_AM;

  ret->common.stats.rxsdu_bytes = 0;  // init default arrivals (SDU) counter
  ret->common.stats.txsdu_bytes = 0;  // init default transmits (SDU) counter

  /* let's take average over the last 100 milliseconds
   * initial_size of 1024 (packets) is arbitrary
   */
  ret->common.txsdu_avg_time_to_tx = time_average_new(100 * 1000, 1024);

  ret->rx = nr_rlc_new_rx_manager(1 << (sn_field_length - 1));

  /* Диагностика RLC_TX_DEBUG=1: счётчик живых AM-сущностей (см.
   * nr_rlc_entity_am.h). На поведение не влияет. */
  nr_rlc_am_alive_count++;

  return (nr_rlc_entity_t *)ret;
}

nr_rlc_entity_t *new_nr_rlc_entity_um(
    int rx_maxsize,
    int tx_maxsize,
    void (*deliver_sdu)(void *deliver_sdu_data, struct nr_rlc_entity_t *entity,
                      char *buf, int size),
    void *deliver_sdu_data,
    int t_reassembly,
    int sn_field_length)
{
  nr_rlc_entity_um_t *ret;

  ret = calloc(1, sizeof(nr_rlc_entity_um_t));
  if (ret == NULL) {
    LOG_E(RLC, "%s:%d:%s: out of memory\n", __FILE__, __LINE__, __FUNCTION__);
    exit(1);
  }

  ret->tx_maxsize = tx_maxsize;
  ret->rx_maxsize = rx_maxsize;

  ret->t_reassembly    = t_reassembly;
  ret->sn_field_length = sn_field_length;

  AssertFatal(sn_field_length == 6 || sn_field_length == 12, "Wrong SN field_length (%d), must be 6 or 12\n", sn_field_length);

  ret->sn_modulus = 1 << ret->sn_field_length;
  ret->window_size = ret->sn_modulus / 2;

  ret->common.recv_pdu           = nr_rlc_entity_um_recv_pdu;
  ret->common.buffer_status      = nr_rlc_entity_um_buffer_status;
  ret->common.generate_pdu       = nr_rlc_entity_um_generate_pdu;
  ret->common.recv_sdu           = nr_rlc_entity_um_recv_sdu;
  ret->common.set_time           = nr_rlc_entity_um_set_time;
  ret->common.discard_sdu        = nr_rlc_entity_um_discard_sdu;
  ret->common.reestablishment    = nr_rlc_entity_um_reestablishment;
  ret->common.delete_entity      = nr_rlc_entity_um_delete;
  ret->common.available_tx_space = nr_rlc_entity_um_available_tx_space;
  ret->common.get_stats       = nr_rlc_entity_get_stats;

  ret->common.deliver_sdu                  = deliver_sdu;
  ret->common.deliver_sdu_data             = deliver_sdu_data;

  ret->common.stats.mode = NR_RLC_UM;

  /* let's take average over the last 100 milliseconds
   * initial_size of 1024 is arbitrary
   */
  ret->common.txsdu_avg_time_to_tx = time_average_new(100 * 1000, 1024);

  return (nr_rlc_entity_t *)ret;
}

nr_rlc_entity_t *new_nr_rlc_entity_tm(
    int tx_maxsize,
    void (*deliver_sdu)(void *deliver_sdu_data, struct nr_rlc_entity_t *entity,
                      char *buf, int size),
    void *deliver_sdu_data)
{
  nr_rlc_entity_tm_t *ret;

  ret = calloc(1, sizeof(nr_rlc_entity_tm_t));
  if (ret == NULL) {
    LOG_E(RLC, "%s:%d:%s: out of memory\n", __FILE__, __LINE__, __FUNCTION__);
    exit(1);
  }

  ret->tx_maxsize = tx_maxsize;

  ret->common.recv_pdu           = nr_rlc_entity_tm_recv_pdu;
  ret->common.buffer_status      = nr_rlc_entity_tm_buffer_status;
  ret->common.generate_pdu       = nr_rlc_entity_tm_generate_pdu;
  ret->common.recv_sdu           = nr_rlc_entity_tm_recv_sdu;
  ret->common.set_time           = nr_rlc_entity_tm_set_time;
  ret->common.discard_sdu        = nr_rlc_entity_tm_discard_sdu;
  ret->common.reestablishment    = nr_rlc_entity_tm_reestablishment;
  ret->common.delete_entity      = nr_rlc_entity_tm_delete;
  ret->common.available_tx_space = nr_rlc_entity_tm_available_tx_space;
  ret->common.get_stats       = nr_rlc_entity_get_stats;

  ret->common.deliver_sdu                  = deliver_sdu;
  ret->common.deliver_sdu_data             = deliver_sdu_data;

  ret->common.stats.mode = NR_RLC_TM;

  /* let's take average over the last 100 milliseconds
   * initial_size of 1024 is arbitrary
   */
  ret->common.txsdu_avg_time_to_tx = time_average_new(100 * 1000, 1024);

  return (nr_rlc_entity_t *)ret;
}

void nr_rlc_entity_um_reconfigure(nr_rlc_entity_t *_entity, int t_reassembly, int *sn_field_length)
{
  nr_rlc_entity_um_t *entity = (nr_rlc_entity_um_t *)_entity;
  entity->t_reassembly = t_reassembly;
  if (sn_field_length)
    entity->sn_field_length = *sn_field_length;
}

void nr_rlc_entity_am_reconfigure(nr_rlc_entity_t *_entity,
                                  int t_poll_retransmit,
                                  int t_reassembly,
                                  int t_status_prohibit,
                                  int poll_pdu,
                                  int poll_byte,
                                  int max_retx_threshold,
                                  int *sn_field_length)
{
  nr_rlc_entity_am_t *entity = (nr_rlc_entity_am_t *)_entity;
  entity->t_poll_retransmit = t_poll_retransmit;
  entity->t_reassembly = t_reassembly;
  entity->t_status_prohibit = t_status_prohibit;
  entity->poll_pdu = poll_pdu;
  entity->poll_byte = poll_byte;
  entity->max_retx_threshold = max_retx_threshold;
  if (sn_field_length)
    entity->sn_field_length = *sn_field_length;
}

/* Конфигурация динамических (RTT-зависимых) таймеров RLC AM. Вызывается при
 * создании сущности из rlc_entity_conf_t. Диапазоны в мс. Диапазон, в котором
 * _min < 0 или _max < 0, считается не заданным -> соответствующий таймер не
 * адаптируется (остаётся на статическом значении из конфига). */
void nr_rlc_am_configure_dynamic_timers(nr_rlc_entity_t *_entity,
                                        bool enable,
                                        double status_prohibit_alpha,
                                        double status_prohibit_zero_band_ms,
                                        double timer_quantum_ms,
                                        double delta_pr_ms,
                                        double delta_ra_ms,
                                        int rtt_source,
                                        double rtt_offset_ms,
                                        double rtt_ewma_beta,
                                        int reasm_min, int reasm_max,
                                        int poll_min,  int poll_max,
                                        int sp_min,    int sp_max)
{
  nr_rlc_entity_am_t *entity = (nr_rlc_entity_am_t *)_entity;
  if (!entity)
    return;
  entity->dynamic_timers           = enable;
  entity->status_prohibit_alpha = status_prohibit_alpha;
  entity->status_prohibit_zero_band_ms = status_prohibit_zero_band_ms;
  entity->timer_quantum_ms = timer_quantum_ms;
  entity->delta_pr_ms = delta_pr_ms;
  entity->delta_ra_ms = delta_ra_ms;
  entity->rtt_source = rtt_source;
  entity->rtt_offset_ms = rtt_offset_ms;
  entity->rtt_ewma_beta = rtt_ewma_beta;
  /* Измерение RTT уровнем RLC (rtt_source == MEASURED): замеров ещё нет,
   * первый poll после подключения запустит измерение (см. include_poll). */
  entity->poll_rtt_pending = false;
  entity->poll_rtt_tx_us = 0;
  entity->poll_rtt_sn = 0;
  entity->rtt_meas_valid = false;
  entity->rtt_meas_ms = 0.0;
  entity->rtt_meas_samples = 0;
  entity->rtt_meas_last_ms = 0;
  entity->rtt_meas_rejected = 0;
  entity->rtt_phy_ms = 0.0;
  entity->rtt_meas_last_t_us = 0;
  entity->t_reassembly_min       = reasm_min;
  entity->t_reassembly_max       = reasm_max;
  entity->t_poll_retransmit_min  = poll_min;
  entity->t_poll_retransmit_max  = poll_max;
  entity->t_status_prohibit_min  = sp_min;
  entity->t_status_prohibit_max  = sp_max;
  entity->last_rtt_ms             = -1.0; /* применить на первом вызове */
  entity->last_timer_update_ms    = 0;
  entity->timer_update_initialized = false;
  /* Диагностика адаптации (см. nr_rlc_am_timer_state_t) — обнуляем, чтобы
   * отчёт до первого пересчёта показывал have_rtt=false, а не мусор. */
  entity->dyn_have_rtt    = false;
  entity->dyn_rtt_ms      = 0.0;
  entity->dyn_target_reasm_ms = 0.0;
  entity->dyn_target_poll_ms  = 0.0;
  entity->dyn_target_sp_ms    = 0.0;
  entity->dyn_legal_reasm     = entity->t_reassembly;
  entity->dyn_legal_poll      = entity->t_poll_retransmit;
  entity->dyn_legal_sp        = entity->t_status_prohibit;
  entity->dyn_blocked_reasm = false;
  entity->dyn_blocked_poll  = false;
  entity->dyn_blocked_sp    = false;
}

/* Выбор допустимого значения сетки TS 38.331.
 *   round_up == false — обычное округление к ближайшему (t-Reassembly,
 *                        t-PollRetransmit);
 *   round_up == true  — округление ВВЕРХ: берётся минимальное допустимое
 *                        значение >= target (t-StatusProhibit). Запрет — это
 *                        нижняя граница интервала, поэтому округление вниз
 *                        «в 0» полностью его выключает (на сетке 5 мс любая
 *                        малая alpha*RTT схлопывалась в 0 и ручка alpha
 *                        переставала влиять). Безопаснее пере-задержать STATUS
 *                        на <=1 шаг сетки. Если цель выше верхней границы
 *                        диапазона, берём максимальное допустимое значение. */
static int nearest_timer_value(double target_ms, int current_ms,
                               const int *values, int value_count,
                               int mn, int mx, bool round_up, double quantum_ms,
                               bool *valid)
{
  *valid = false;
  if (mn < 0 || mx < 0 || mn > mx)
    return current_ms;

  /* Без «квантования к 3GPP»: арифметическая сетка с шагом quantum_ms.
   * round_up сохраняет смысл (для t-StatusProhibit — не опускаться ниже цели),
   * значения зажимаются [mn..mx]. */
  if (quantum_ms > 0.0) {
    double t = round_up ? ceil(target_ms / quantum_ms) * quantum_ms
                        : floor(target_ms / quantum_ms + 0.5) * quantum_ms;
    if (t < (double)mn) t = (double)mn;
    if (t > (double)mx) t = (double)mx;
    *valid = true;
    return (int)lround(t);
  }

  int best = current_ms;
  double best_distance = 0.0;
  for (int i = 0; i < value_count; i++) {
    if (values[i] < mn || values[i] > mx)
      continue;
    if (round_up && (double)values[i] < target_ms)
      continue;
    const double distance = fabs((double)values[i] - target_ms);
    if (!*valid || distance < best_distance) {
      best = values[i];
      best_distance = distance;
      *valid = true;
    }
  }
  if (!*valid && round_up) {
    /* Цель выше сетки — минимально возможная пере-задержка: максимум. */
    for (int i = 0; i < value_count; i++) {
      if (values[i] < mn || values[i] > mx)
        continue;
      if (!*valid || values[i] > best) {
        best = values[i];
        *valid = true;
      }
    }
  }
  return best;
}

/* Применение цели к текущему таймеру.
 *   round_up    — округлять вверх (см. nearest_timer_value);
 *   block_steps — гистерезис: смена, при которой между cur и legal лежит не
 *                 более block_steps допустимых значений сетки (считая сами
 *                 cur/legal), не применяется. block_steps=2 (только
 *                 t-Reassembly) — шаг на один соседний элемент TS 38.331
 *                 подавляется; block_steps=1 — разрешена смена на один шаг
 *                 (t-StatusProhibit: 0 <-> 5 <-> 10 и t-PollRetransmit:
 *                 10 <-> 15; иначе таймер «залипает» на стартовом значении и
 *                 не может догнать RTT — а t_PR ещё и задаёт темп повторных
 *                 передач, см. check_t_poll_retransmit()). */
static int apply_timer_target(int current_ms, double target_ms,
                              const int *values, int value_count,
                              int mn, int mx, bool round_up, int block_steps,
                              double quantum_ms,
                              bool *blocked, int *legal_out)
{
  if (blocked)
    *blocked = false;
  bool target_valid;
  const int target_ms_legal = nearest_timer_value(target_ms, current_ms,
                                                  values, value_count,
                                                  mn, mx, round_up, quantum_ms,
                                                  &target_valid);
  if (legal_out)
    *legal_out = target_ms_legal; /* при невалидном диапазоне = current_ms */
  if (!target_valid)
    return current_ms;

  bool current_valid = false;
  int steps = 0;
  if (quantum_ms > 0.0) {
    /* Своя сетка: допустимо любое целое значение, шаг = quantum_ms. */
    current_valid = true;
    steps = (int)(fabs((double)(target_ms_legal - current_ms)) / quantum_ms + 0.5) + 1;
  } else {
    for (int i = 0; i < value_count; i++) {
      if (values[i] == current_ms)
        current_valid = true;
      if (values[i] >= mn && values[i] <= mx &&
          values[i] >= (current_ms < target_ms_legal ? current_ms : target_ms_legal) &&
          values[i] <= (current_ms < target_ms_legal ? target_ms_legal : current_ms))
        steps++;
    }
  }

  /* Hysteresis: change over <= block_steps grid values is not enough.
   * Текущее значение вне [min..max] гистерезисом не защищаем: диапазон — это
   * жёсткое ограничение, и таймер обязан в него вернуться (иначе, подняв,
   * например, t_poll_retransmit_min выше стартового значения, таймер «залипнет»
   * ниже минимума). */
  const bool current_in_range = (current_ms >= mn && current_ms <= mx);
  if (current_valid && current_in_range && steps > 0 && steps <= block_steps) {
    if (blocked)
      *blocked = (target_ms_legal != current_ms);
    return current_ms;
  }
  return target_ms_legal;
}

/* «Срок годности» измеренного RTT (мс): если замеров не было дольше (сущность
 * молчит — нет данных, а значит и poll'ов), измерение считается устаревшим и
 * вместо него берётся эфемеридный RTT (см. nr_rlc_am_adapt_timers). Значение
 * заметно больше периода пересчёта таймеров (Tupd = 1 с), чтобы не терять
 * свежие замеры на «рваном» трафике. */
#define NR_RLC_AM_RTT_MEAS_TTL_MS 2000

/* Recalculate RLC AM timers from RTT. Updates are sampled at Tupd=1 s,
 * quantized to TS 38.331 values, and do not touch already running timers.
 *
 * Формулы (см. rlc_config.h):
 *   t_SP = clamp(alpha * RTT, SP_min, SP_max)
 *   t_PR = clamp(RTT + t_SP + Δ_PR, PR_min, PR_max)
 *   t_RA = clamp(RTT + Δ_RA, RA_min, RA_max)
 * В правой части — только известные самой сущности величины: RTT и собственный
 * (ПРИМЕНЁННЫЙ) запрет STATUS t_SP. Планировочные задержки (T_align/T_sched) и
 * время обработки (T_proc) в формулы не входят: при измеренном RTT они уже в
 * замере, при эфемеридном — покрываются Δ_PR/Δ_RA.
 *
 * Источник RTT:
 *   RLC_RTT_SRC_EPHEMERIS — аргумент rtt_ms (модель считает его из эфемерид
 *       спутника и геопозиции UE) + rtt_offset_ms (фидерное плечо);
 *   RLC_RTT_SRC_MEASURED  — собственный замер RLC (poll -> STATUS, EWMA), но
 *       не ниже физического RTT: если последний замер меньше эфемеридного RTT
 *       (устаревший/«чужой» STATUS или замеров давно не было), используется
 *       эфемеридный. Так таймер гарантированно не опускается ниже реального
 *       цикла обратной связи (иначе — «шторм» ложных повторов poll).
 */
void nr_rlc_am_adapt_timers(nr_rlc_entity_t *_entity, double rtt_ms)
{
  nr_rlc_entity_am_t *entity = (nr_rlc_entity_am_t *)_entity;
  if (!entity || !entity->dynamic_timers)
    return;
  if (rtt_ms < 0.0)
    rtt_ms = 0.0;
  /* Физический («эфемеридный») RTT = 2·d_UE-Sat/c + 2·D_Sat-GW/c: нижняя
   * граница для замеров и запасное значение при их отсутствии. Обновляем
   * каждый такт (модель зовёт эту функцию каждый такт), фильтр замеров
   * (nr_rlc_am_rtt_meas_complete) берёт его отсюда. */
  const double rtt_phy_ms = rtt_ms + entity->rtt_offset_ms;
  entity->rtt_phy_ms = rtt_phy_ms;
  double rtt_used_ms = rtt_phy_ms;
  if (entity->rtt_source == RLC_RTT_SRC_MEASURED && entity->rtt_meas_valid) {
    const uint64_t ttl_us = (uint64_t)NR_RLC_AM_RTT_MEAS_TTL_MS * 1000;
    const bool fresh = entity->t_current <= entity->rtt_meas_last_t_us ||
                       entity->t_current - entity->rtt_meas_last_t_us <= ttl_us;
    /* Измерение не может быть меньше физического RTT (иначе таймеры уйдут
     * ниже реального цикла обратной связи). */
    if (fresh && entity->rtt_meas_ms > rtt_phy_ms)
      rtt_used_ms = entity->rtt_meas_ms;
  }
  rtt_ms = rtt_used_ms;
  const uint64_t now_ms = entity->common.set_time ? entity->t_current / 1000 : 0;
  if (entity->timer_update_initialized &&
      now_ms < entity->last_timer_update_ms + 1000)
    return;

  static const int poll_values[] = {VALUES_NR_RLC_T_POLL_RETRANSMIT};
  static const int reassembly_values[] = {VALUES_NR_RLC_T_REASSEMBLY};
  static const int status_values[] = {VALUES_NR_RLC_T_STATUS_PROHIBIT};

  /* Целевые выражения (см. rlc_config.h), порядок принципиален:
   *   t_SP = clamp(α·RTT, SP_min, SP_max)      — считается ПЕРВЫМ;
   *   t_PR = clamp(RTT + t_SP + Δ_PR, PR_min, PR_max);
   *   t_RA = clamp(RTT + Δ_RA, RA_min, RA_max).
   * В t_PR подставляется ПРИМЕНЁННЫЙ t_SP (после квантования к сетке, зажима
   * диапазоном и гистерезиса) — именно он будет действовать у приемника, и poll
   * обязан его пережить; иначе начинается «шторм» ложных повторов (NTN-защита от
   * устаревших NACK в process_control_pdu тоже завязана на t_poll_retransmit).
   * Исключение: t-StatusProhibit = infinity — STATUS уходит только в ответ на
   * poll, слагаемое запрета обнуляется. Планирование/процессинг в формулы не
   * входят (их не знает ни UE, ни gNB): их покрывают Δ_PR и Δ_RA. */
  const double status_prohibit_target = entity->status_prohibit_alpha * rtt_ms;
  const double reassembly_target = rtt_ms + entity->delta_ra_ms;
  const int reasm = apply_timer_target(entity->t_reassembly,
                                       reassembly_target,
                                       reassembly_values, INT_LIST_SIZE(VALUES_NR_RLC_T_REASSEMBLY),
                                       entity->t_reassembly_min, entity->t_reassembly_max,
                                       /*round_up=*/false, /*block_steps=*/2,
                                       entity->timer_quantum_ms,
                                       &entity->dyn_blocked_reasm, &entity->dyn_legal_reasm);

  /* t-StatusProhibit: округляем ВВЕРХ к сетке TS 38.331 и разрешаем смену на
   * один шаг сетки (0 <-> 5 <-> 10), чтобы таймер реально следовал за RTT.
   * 0 («запрет снят») допускаем только когда цель ниже шумового порога
   * status_prohibit_zero_band_ms и 0 входит в [min..max]. Иначе старая логика
   * «ближайшего» значения схлопывала любую малую alpha*RTT в 0, запрет
   * отключался и alpha перестала влиять на поведение. */
  double sp_target = status_prohibit_target;
  if (entity->status_prohibit_zero_band_ms > 0.0 &&
      sp_target < entity->status_prohibit_zero_band_ms &&
      entity->t_status_prohibit_min <= 0)
    sp_target = 0.0;
  const int sp    = apply_timer_target(entity->t_status_prohibit,
                                       sp_target,
                                       status_values, INT_LIST_SIZE(VALUES_NR_RLC_T_STATUS_PROHIBIT),
                                       entity->t_status_prohibit_min, entity->t_status_prohibit_max,
                                       /*round_up=*/true, /*block_steps=*/1,
                                       entity->timer_quantum_ms,
                                       &entity->dyn_blocked_sp, &entity->dyn_legal_sp);

  /* t-PollRetransmit — от ПРИМЕНЁННОГО t_SP (sp): см. комментарий выше. Если
   * запрета нет (infinity), слагаемое равно 0. */
  const double sp_applied = (entity->t_status_prohibit == NR_RLC_T_STATUS_PROHIBIT_INFINITY)
                                ? 0.0 : (double)sp;
  const double poll_retransmit_target = rtt_ms + sp_applied + entity->delta_pr_ms;
  int poll  = apply_timer_target(entity->t_poll_retransmit,
                                 poll_retransmit_target,
                                 poll_values, INT_LIST_SIZE(VALUES_NR_RLC_T_POLL_RETRANSMIT),
                                 entity->t_poll_retransmit_min, entity->t_poll_retransmit_max,
                                 /*round_up=*/false, /*block_steps=*/1,
                                 entity->timer_quantum_ms,
                                 &entity->dyn_blocked_poll, &entity->dyn_legal_poll);

  /* Защита инварианта «poll переживает запрет STATUS»: на грубой сетке TS 38.331
   * квантование к ближайшему может дать t_PR < RTT + t_SP (например, RTT = 5.1,
   * t_SP = 10 -> цель 15.1, а ближайшее допустимое 15). Тогда берём МИНИМАЛЬНОЕ
   * допустимое значение >= RTT + t_SP (не выходя за PR_max): таймер длиннее
   * безопасен — он лишь реже шлёт poll, а короткий даёт «шторм» холостых poll'ов
   * и преждевременные ретрансмиссии. */
  const double poll_min_needed = rtt_ms + sp_applied;
  if (sp_applied > 0.0 && (double)poll < poll_min_needed) {
    bool guard_valid = false;
    const int guarded = nearest_timer_value(poll_min_needed, poll,
                                            poll_values, INT_LIST_SIZE(VALUES_NR_RLC_T_POLL_RETRANSMIT),
                                            entity->t_poll_retransmit_min,
                                            entity->t_poll_retransmit_max,
                                            /*round_up=*/true,
                                            entity->timer_quantum_ms, &guard_valid);
    if (guard_valid && guarded > poll) {
      LOG_D(RLC, "RLC AM t_PollRetransmit guard: %d -> %d ms (нужно >= RTT+ t_SP = %.1f)\n",
            poll, guarded, poll_min_needed);
      poll = guarded;
      if (entity->dyn_legal_poll < poll)
        entity->dyn_legal_poll = poll;
    }
  }

  /* Диагностика для отчёта: RTT, цели до квантования и то, что реально встало.
   * Печатается в [AM timer adaptation] — по ней видно, почему адаптация
   * «молчит» (цель в пределах гистерезиса / диапазон не задан / таймер
   * квантуется обратно в текущее значение). */
  entity->dyn_have_rtt        = true;
  entity->dyn_rtt_ms          = rtt_ms;
  entity->dyn_target_reasm_ms = reassembly_target;
  entity->dyn_target_poll_ms  = poll_retransmit_target;
  entity->dyn_target_sp_ms    = status_prohibit_target;

  int changed = 0;
  if (reasm != entity->t_reassembly) {
    entity->t_reassembly = reasm;
    changed++;
  }
  if (poll != entity->t_poll_retransmit) {
    entity->t_poll_retransmit = poll;
    changed++;
  }
  if (sp != entity->t_status_prohibit) {
    entity->t_status_prohibit = sp;
    changed++;
  }
  if (changed)
    entity->common.stats.timer_reconfig_count++;
  entity->last_timer_update_ms = now_ms;
  entity->timer_update_initialized = true;
  entity->last_rtt_ms        = rtt_ms;

  LOG_D(RLC, "RLC AM dynamic timers: RTT=%.2fms -> t_Reassembly=%dms "
             "t_PollRetransmit=%dms t_StatusProhibit=%dms\n",
        rtt_ms, reasm, poll, sp);
}

/* Снимок состояния RTT-адаптации таймеров AM для отчётной таблицы
 * ([AM timer adaptation] в print_gnb_counters_table). Возвращает false и не
 * трогает *out, если сущность не AM (или NULL) — вызывающий код по этому
 * признаку пропускает не-AM сущности (SRB0 = TM). */
bool nr_rlc_am_get_timer_state(const nr_rlc_entity_t *entity,
                               nr_rlc_am_timer_state_t *out)
{
  if (!entity || !out || entity->stats.mode != NR_RLC_AM)
    return false;
  const nr_rlc_entity_am_t *e = (const nr_rlc_entity_am_t *)entity;
  out->dynamic         = e->dynamic_timers;
  out->have_rtt        = e->dyn_have_rtt;
  out->rtt_ms          = e->dyn_rtt_ms;
  out->last_update_ms  = e->last_timer_update_ms;
  out->target_reasm_ms = e->dyn_target_reasm_ms;
  out->target_poll_ms  = e->dyn_target_poll_ms;
  out->target_sp_ms    = e->dyn_target_sp_ms;
  out->legal_reasm_ms  = e->dyn_legal_reasm;
  out->legal_poll_ms   = e->dyn_legal_poll;
  out->legal_sp_ms     = e->dyn_legal_sp;
  out->cur_reasm_ms    = e->t_reassembly;
  out->cur_poll_ms     = e->t_poll_retransmit;
  out->cur_sp_ms       = e->t_status_prohibit;
  out->blocked_reasm   = e->dyn_blocked_reasm;
  out->blocked_poll    = e->dyn_blocked_poll;
  out->blocked_sp      = e->dyn_blocked_sp;
  out->range_reasm_min = e->t_reassembly_min;
  out->range_reasm_max = e->t_reassembly_max;
  out->range_poll_min  = e->t_poll_retransmit_min;
  out->range_poll_max  = e->t_poll_retransmit_max;
  out->range_sp_min    = e->t_status_prohibit_min;
  out->range_sp_max    = e->t_status_prohibit_max;
  out->alpha           = e->status_prohibit_alpha;
  out->delta_pr_ms     = e->delta_pr_ms;
  out->delta_ra_ms     = e->delta_ra_ms;
  out->rtt_source      = e->rtt_source;
  out->rtt_offset_ms   = e->rtt_offset_ms;
  out->quantum_ms      = e->timer_quantum_ms;
  out->have_meas_rtt   = e->rtt_meas_valid;
  out->meas_rtt_ms     = e->rtt_meas_ms;
  out->meas_samples    = e->rtt_meas_samples;
  out->reconfigs       = entity->stats.timer_reconfig_count;
  return true;
}

/* Re-arm the "one RLF report per episode" latch: after the owner (UE MAC)
 * has reacted to the RLF (re-attach), the entity must be allowed to report
 * the next max-retx episode.  Called on UE-side re-attach; on the gNB side a
 * fresh RLC instance is created per attach, so this is not needed there.
 *
 * NB: this writes the AM-only field rlf_reported, so it must NEVER be called
 * on a non-AM entity.  _entity->stats.mode is checked here (same guard as
 * nr_rlc_reset_rlf_reported()): without it, calling this on a TM/UM entity
 * (e.g. SRB0 is TM) casts the smaller allocation to nr_rlc_entity_am_t and
 * writes rlf_reported ~185 bytes past its end -> heap corruption/segfault. */
void nr_rlc_am_reset_rlf_reported(nr_rlc_entity_t *_entity)
{
  if (_entity == NULL || _entity->stats.mode != NR_RLC_AM)
    return;
  nr_rlc_entity_am_t *entity = (nr_rlc_entity_am_t *)_entity;
  entity->rlf_reported = false;
}

/* Re-arm the RLF latch for the NEXT episode, but only if the current episode is
 * over: i.e. no unacknowledged SDU is still at/over max_retx_threshold.
 *
 * Used when the UE is kept attached after RLF (disable_rlf): there the RLC
 * entity persists, so the latch is re-armed to be able to count further
 * episodes.  Unlike the unconditional nr_rlc_am_reset_rlf_reported(), this must
 * not clear the latch while the SDU that caused the RLF is still stuck, because
 * that would re-fire max_retx_reached() on every slot (RLF storm) instead of
 * once per episode.  The latch is cleared only after the stuck SDU(s) have been
 * acknowledged and removed from the retransmission/wait lists. */
void nr_rlc_am_rearm_rlf_reported(nr_rlc_entity_t *_entity)
{
  if (_entity == NULL || _entity->stats.mode != NR_RLC_AM)
    return;
  nr_rlc_entity_am_t *entity = (nr_rlc_entity_am_t *)_entity;
  if (!entity->rlf_reported)
    return;
  for (nr_rlc_sdu_segment_t *cur = entity->wait_list; cur != NULL; cur = cur->next)
    if (cur->sdu != NULL && cur->sdu->retx_count >= entity->max_retx_threshold)
      return; /* still the same (unresolved) episode */
  for (nr_rlc_sdu_segment_t *cur = entity->retransmit_list; cur != NULL; cur = cur->next)
    if (cur->sdu != NULL && cur->sdu->retx_count >= entity->max_retx_threshold)
      return; /* still the same (unresolved) episode */
  entity->rlf_reported = false;
}
