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

#include <stdlib.h>

#include "nr_rlc_entity_am.h"
#include "nr_rlc_entity_um.h"
#include "nr_rlc_entity_tm.h"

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
                                        int reasm_min, int reasm_max,
                                        int poll_min,  int poll_max,
                                        int sp_min,    int sp_max)
{
  nr_rlc_entity_am_t *entity = (nr_rlc_entity_am_t *)_entity;
  if (!entity)
    return;
  entity->dynamic_timers           = enable;
  entity->t_reassembly_min       = reasm_min;
  entity->t_reassembly_max       = reasm_max;
  entity->t_poll_retransmit_min  = poll_min;
  entity->t_poll_retransmit_max  = poll_max;
  entity->t_status_prohibit_min  = sp_min;
  entity->t_status_prohibit_max  = sp_max;
  entity->last_rtt_ms             = -1.0; /* применить на первом вызове */
}

/* Линейная адаптация таймера в диапазоне [min,max] из RTT (мс):
 *   new = round( a * RTT + b ),  зажато в [min,max].
 * Возвращает статическое значение, если диапазон не задан. */
static int adapt_timer_from_rtt(int cur, double rtt_ms, int mn, int mx,
                                double a, double b)
{
  if (mn < 0 || mx < 0)
    return cur;                       /* не адаптируем этот таймер */
  int v = (int)(a * rtt_ms + b + 0.5);
  if (v < mn) v = mn;
  if (v > mx) v = mx;
  return v;
}

/* Пересчёт таймеров RLC AM из текущего RTT (мс). Ранги берутся из конфига.
 * Функция ничего не делает, если сущность не создана, динамические таймеры
 * выключены или RTT не изменился с прошлого вызова. */
void nr_rlc_am_adapt_timers(nr_rlc_entity_t *_entity, double rtt_ms)
{
  nr_rlc_entity_am_t *entity = (nr_rlc_entity_am_t *)_entity;
  if (!entity || !entity->dynamic_timers)
    return;
  if (rtt_ms < 0.0)
    rtt_ms = 0.0;
  if (entity->last_rtt_ms == rtt_ms)
    return;

  /* Эмпирические коэффициенты (RTT-нормируемые, см. работу):
   *  t-Reassembly ~ покрывает приход повторной передачи после NACK,
   *  t-PollRetransmit ~ RTT + запас, t-StatusProhibit ~ половина RTT. */
  const int reasm = adapt_timer_from_rtt(entity->t_reassembly,
                                         rtt_ms,
                                         entity->t_reassembly_min,
                                         entity->t_reassembly_max,
                                         0.35, 1.0);
  const int poll  = adapt_timer_from_rtt(entity->t_poll_retransmit,
                                         rtt_ms,
                                         entity->t_poll_retransmit_min,
                                         entity->t_poll_retransmit_max,
                                         0.80, 2.0);
  const int sp    = adapt_timer_from_rtt(entity->t_status_prohibit,
                                         rtt_ms,
                                         entity->t_status_prohibit_min,
                                         entity->t_status_prohibit_max,
                                         0.50, 0.0);

  entity->t_reassembly       = reasm;
  entity->t_poll_retransmit  = poll;
  entity->t_status_prohibit  = sp;
  entity->last_rtt_ms        = rtt_ms;

  LOG_D(RLC, "RLC AM dynamic timers: RTT=%.2fms -> t_Reassembly=%dms "
             "t_PollRetransmit=%dms t_StatusProhibit=%dms\n",
        rtt_ms, reasm, poll, sp);
}
