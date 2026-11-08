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

#ifndef _NR_RLC_ENTITY_H_
#define _NR_RLC_ENTITY_H_

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "rlc_config.h"
#include "time_stat.h"

#define NR_SDU_MAX 16384   /* max NR PDCP SDU size is 9000, let's take more */

/* Гистограмма задержки доставки RLC SDU (от прихода SDU в TX-буфер до полного
 * ACK в AM / выдачи в MAC в UM/TM), единица - микросекунды.
 * Бин i покрывает [i*NR_RLC_SDU_DELAY_HIST_BIN_US, (i+1)*NR_RLC_SDU_DELAY_HIST_BIN_US);
 * значения >= NR_RLC_SDU_DELAY_HIST_MAX_US клампаются в последний бин И
 * дополнительно считаются в txsdu_delay_overflow. Без этого счётчика E[D]/D95
 * молча упирались в верхнюю границу (в LEO-прогонах задержка >0.5 с, поэтому
 * старый диапазон 512 мс был полностью насыщен).
 * Диапазон 4096 мс × 1 мс выбран так, чтобы покрывать очередные задержки LEO
 * (RTT + накопление очереди) и при этом оставаться детальным на масштабе
 * миллисекунд. Память: 32 КБ на RLC-сущность. */
#define NR_RLC_SDU_DELAY_HIST_BINS 4096
#define NR_RLC_SDU_DELAY_HIST_BIN_US 1000
#define NR_RLC_SDU_DELAY_HIST_MAX_US \
  ((uint64_t)NR_RLC_SDU_DELAY_HIST_BINS * NR_RLC_SDU_DELAY_HIST_BIN_US)

/* Порог "near-stall" для метрик окна AM (в процентах от размера окна).
 * Используется при накоплении window_near_stall_ms. */
#define NR_RLC_AM_NEAR_STALL_PCT 90

typedef enum {
  NR_RLC_AM,
  NR_RLC_UM,
  NR_RLC_TM,
} nr_rlc_mode_t;

typedef struct {
  nr_rlc_mode_t mode;          /* AM, UM, or TM */

  /* PDU stats */
  /* TX */
  uint32_t txpdu_pkts;         /* aggregated number of transmitted RLC PDUs */
  uint32_t txpdu_bytes;        /* aggregated amount of transmitted bytes in RLC PDUs */
  uint32_t txpdu_wt_ms;        /* TODO: aggregated head-of-line tx packet waiting time to be transmitted (i.e. send to the MAC layer) */
  uint32_t txpdu_dd_pkts;      /* aggregated number of dropped or discarded tx packets by RLC */
  uint32_t txpdu_dd_bytes;     /* aggregated amount of bytes dropped or discarded tx packets by RLC */
  uint32_t txpdu_retx_pkts;    /* aggregated number of tx pdus/pkts to be re-transmitted (only applicable to RLC AM) */
  uint32_t txpdu_retx_bytes;   /* aggregated amount of bytes to be re-transmitted (only applicable to RLC AM) */
  /* Повторы с разбиением по причине: NACK = «полезные», t-PollRetransmit = «ложные». */
  uint32_t txpdu_useful_retx_pkts;
  uint32_t txpdu_useful_retx_bytes;
  /* Наблюдаемая на gNB потеря DL ((19б)): число SDU, впервые
   * потребовавших NACK-инициированного повтора. В отличие от
   * txpdu_useful_retx_* не содержит «хвостовой» инфляции от повторных STATUS
   * по одной и той же дыре, поэтому используется как оценка доли потерь. */
  uint32_t txpdu_loss_events;
  uint32_t txpdu_false_retx_pkts;
  uint32_t txpdu_false_retx_bytes;
  uint32_t timer_reconfig_count; /* число фактических изменений таймеров AM (адаптация) */
  uint32_t t_poll_retransmit_expiries;
  /* --- t-Reassembly и незакрытые «дыры» (пропуски SN) на RX стороне AM ------
   *   t_reassembly_expiries           — всего истечений t-Reassembly;
   *   t_reassembly_expiry_with_hole   — из них с НЕзакрытой дырой: окно сборки
   *                                     сдвинуть не удалось, таймер перезапущен,
   *                                     NACK/STATUS повторяется (при слишком
   *                                     малом t-Reassembly это вырождается в
   *                                     «NACK-шторм», при слишком большом —
   *                                     в долгую задержку всех последующих SDU);
   *   t_reassembly_holes              — сколько дыр потребовало хотя бы одного
   *                                     повторного истечения (худший случай
   *                                     «выживания» дыры);
   *   t_reassembly_hole_retry_max     — максимум повторных истечений на одну дыру;
   *   t_reassembly_hole_open_ms       — суммарное время жизни дыр (от первого
   *                                     истечения до закрытия головы окна).
   *                                     Среднее = /число дыр: показывает, сколько
   *                                     ждёт выдача последующих SDU.
   * NB: в этой реализации незакрытая дыра НЕ «выбрасывается» с выдачей SDU вверх
   * (rx_next не сдвигается через пропуск), поэтому цена дыры — остановка выдачи
   * последующих SDU и повторные STATUS, а не разрыв в потоке наверху. */
  uint32_t t_reassembly_expiries;
  uint32_t t_reassembly_expiry_with_hole;
  uint32_t t_reassembly_holes;
  uint32_t t_reassembly_hole_retry_max;
  uint64_t t_reassembly_hole_open_ms;
  /* Число переданных RLC data PDU с выставленным poll'ом (P=1). Это ровно число
   * стартов/перезапусков t-PollRetransmit (include_poll()), т.е. верхняя граница
   * для числа срабатываний таймера: expiries <= polls. only applicable to AM. */
  uint32_t txpdu_poll_pkts;
  uint32_t rlf_events;
  uint64_t window_stall_ms;
  /* --- AM TX-окно (окно SN) — время-взвешенные метрики для исследований.
   * Все длины времени в мс, dist в SN; интегрируются в
   * rlc_am_window_stats_update() (nr_rlc_entity_am.c), вызывается из set_time.
   *   window_stall_ms      — время, когда окно занято на 100% (dist == window_size);
   *   window_near_stall_ms — время, когда dist >= NR_RLC_AM_NEAR_STALL_PCT% окна;
   *   window_util_sum      — ∫ dist dt (SN·мс) для средней занятости;
   *   window_observed_ms   — Σ dt наблюдения (знаменатель нормировки);
   *   window_stall_events  — число эпизодов входа в полный столл;
   *   window_max_dist      — максимум dist за прогон (SN);
   *   window_size          — размер окна (SN) = 2^(sn_field_length-1). */
  uint64_t window_near_stall_ms;
  uint64_t window_util_sum;
  uint64_t window_observed_ms;
  uint32_t window_stall_events;
  uint32_t window_max_dist;
  uint32_t window_size;
  uint32_t txpdu_segmented;    /* aggregated number of segmentations */
  uint32_t txpdu_status_pkts;  /* aggregated number of tx status pdus/pkts (only applicable to RLC AM) */
  uint32_t txpdu_status_bytes; /* aggregated amount of tx status bytes  (only applicable to RLC AM) */
  uint32_t txbuf_occ_bytes;    /* (IMPLEMENTED) transmitting bytes currently in buffer */
  uint32_t txbuf_occ_pkts;     /* TODO: current tx buffer occupancy in terms of number of packets (average: NOT IMPLEMENTED) */
  /* txbuf_wd_ms: the time window for which the txbuf  occupancy value is obtained - NOT IMPLEMENTED */

  /* RX */
  uint32_t rxpdu_pkts;         /* aggregated number of received RLC PDUs */
  uint32_t rxpdu_bytes;        /* amount of bytes received by the RLC */
  uint32_t rxpdu_dup_pkts;     /* aggregated number of duplicate packets */
  uint32_t rxpdu_dup_bytes;    /* aggregated amount of duplicated bytes */
  uint32_t rxpdu_dd_pkts;      /* aggregated number of rx packets dropped or discarded by RLC */
  uint32_t rxpdu_dd_bytes;     /* aggregated amount of rx bytes dropped or discarded by RLC */
  uint32_t rxpdu_ow_pkts;      /* aggregated number of out of window received RLC pdu */
  uint32_t rxpdu_ow_bytes;     /* aggregated number of out of window bytes received RLC pdu */
  uint32_t rxpdu_status_pkts;  /* aggregated number of rx status pdus/pkts (only applicable to RLC AM) */
  uint32_t rxpdu_status_bytes; /* aggregated amount of rx status bytes  (only applicable to RLC AM) */
  /* rxpdu_rotout_ms: flag indicating rx reordering  timeout in ms - NOT IMPLEMENTED */
  /* rxpdu_potout_ms: flag indicating the poll retransmit time out in ms - NOT IMPLEMENTED */
  /* rxpdu_sptout_ms: flag indicating status prohibit timeout in ms - NOT IMPLEMENTED */
  uint32_t rxbuf_occ_bytes;    /* (IMPLEMENTED) received bytes currently in buffer */
  uint32_t rxbuf_occ_pkts;     /* TODO: current rx buffer occupancy in terms of number of packets (average: NOT IMPLEMENTED) */

  /* SDU stats */
  /* TX */
  uint32_t txsdu_pkts;         /* number of SDUs delivered */
  uint64_t txsdu_bytes;        /* (UPDATED) number of SDUs bytes successfully transmitted so far (counter) */
  /* Average time for an SDU to be passed to MAC:
   * Actually measures the time it takes for THE FULL SDU to be passed to MAC FOR THE FIRST TIME.
   * Since the MAC schedules in advance, it does not measure the time of
   * transmission over the air, just the time to reach the MAC layer.
   * => to control it, 'txsdu_wt_us' that measures the current HOL-delay is added.
   */
  double txsdu_avg_time_to_tx; /* (100ms-windowed) per-packet sojourn (SDU to PDU) in microseconds */
  uint32_t txsdu_wt_us;        /* HOL delay of the current radio bearer, in microseconds */

  /* RX */
  uint32_t rxsdu_pkts;         /* number of SDUs received */
  uint64_t rxsdu_bytes;        /* (UPDATED) number of SDUs bytes arrived so far (counter) */
  uint32_t rxsdu_dd_pkts;      /* number of dropped or discarded SDUs */
  uint32_t rxsdu_dd_bytes;     /* number of bytes of SDUs dropped or discarded */

} nr_rlc_statistics_t;

typedef struct {
  int status_size;
  int tx_size;
  int retx_size;
} nr_rlc_entity_buffer_status_t;

typedef struct nr_rlc_entity_t {
  /* functions provided by the RLC module */
  void (*recv_pdu)(struct nr_rlc_entity_t *entity, char *buffer, int size);
  nr_rlc_entity_buffer_status_t (*buffer_status)(
      struct nr_rlc_entity_t *entity, int maxsize);
  int (*generate_pdu)(struct nr_rlc_entity_t *entity, char *buffer, int size);

  void (*recv_sdu)(struct nr_rlc_entity_t *entity, char *buffer, int size,
                   int sdu_id);

  void (*set_time)(struct nr_rlc_entity_t *entity, uint64_t now);

  void (*discard_sdu)(struct nr_rlc_entity_t *entity, int sdu_id);

  void (*reestablishment)(struct nr_rlc_entity_t *entity);

  void (*delete_entity)(struct nr_rlc_entity_t *entity);

  int (*available_tx_space)(struct nr_rlc_entity_t *entity);

  void (*get_stats)(struct nr_rlc_entity_t *entity, nr_rlc_statistics_t *out);

  /* callbacks provided to the RLC module */
  void (*deliver_sdu)(void *deliver_sdu_data, struct nr_rlc_entity_t *entity,
                      char *buf, int size);
  void *deliver_sdu_data;

  void (*sdu_successful_delivery)(void *sdu_successful_delivery_data,
                                  struct nr_rlc_entity_t *entity,
                                  int sdu_id);
  void *sdu_successful_delivery_data;

  void (*max_retx_reached)(void *max_retx_reached_data,
                           struct nr_rlc_entity_t *entity);
  void *max_retx_reached_data;
  /* buffer status computation */
  nr_rlc_entity_buffer_status_t bstatus;

  nr_rlc_statistics_t stats;
  time_average_t *txsdu_avg_time_to_tx;
  int             avg_time_is_on;
  /* Гистограмма задержки доставки RLC SDU (мкс) для расчёта среднего и
   * 95-го процентиля в print_gnb_counters_table(). Накопленная, сбрасывается
   * только вместе с сущностью RLC.
   * txsdu_delay_overflow — подмножество последнего бина: замеры с задержкой
   * >= NR_RLC_SDU_DELAY_HIST_MAX_US. Нужен, чтобы отчёт мог честно показать
   * долю замеров за пределами диапазона гистограммы (иначе E[D] — нижняя
   * оценка, а D95 «прилипает» к верхней границе). */
  uint64_t txsdu_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS];
  uint64_t txsdu_delay_overflow;
  /* Гистограмма "MAC scheduling delay" (мкс): время от прихода SDU в RLC/MAC до
   * момента, когда MAC-планировщик фактически выделил под него грант (Resource
   * Grant), т.е. до выдачи RLC data PDU в MAC в generate_tx_pdu(). Единицы и
   * диапазон те же, что у txsdu_delay_hist (см. выше).
   * txsdu_sched_delay_overflow — подмножество последнего бина: замеры с задержкой
   * >= NR_RLC_SDU_DELAY_HIST_MAX_US. Накопленная, сбрасывается вместе с
   * сущностью RLC. */
  uint64_t txsdu_sched_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS];
  uint64_t txsdu_sched_delay_overflow;

  /* --- Задержка доступа UL: приход ПЕРВОГО пакета «всплеска» -> первый грант.
   * В NTN именно она определяется рукопожатием «данные -> SR/BSR -> грант»
   * (см. работу, разд. 2.5, формула (5а)): пока очередь пуста, UE без гранта
   * обязан сначала попросить ресурс, и это стоит ≈RTT. Всплеск отделяем по
   * разрыву между моментами прихода пакетов (очередь успела опустеть), поэтому
   * метрика не смешивается с «хвостом» уже идущего потока. */
  uint64_t txsdu_first_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS];
  uint64_t txsdu_first_delay_n;
  /* (поле last_sdu_arrival_us и эвристика по разрыву удалены: всплеск теперь
   *  определяется началом ON-фазы, см. burst_pending ниже) */
  /* Начало всплеска (появление данных в ПУСТОЙ очереди после простоя).
   * burst_pending поднимает генератор трафика (начало ON-фазы), а снимает
   * первый SDU, реально отданный в MAC: их разница и есть задержка доступа UL. */
  bool     burst_pending;
  uint64_t burst_start_us;
  traffic_mode_t traffic_mode;
  bool is_active;

  /* Параметры генератора трафика (копируются из rlc_entity_conf_t при
   * создании сущности; см. rlc_sdu_arrival_tick/rlc_traffic_arrivals). */
  int    traffic_pkt_size;
  int    traffic_pkt_size_min;
  double traffic_rate_pps;
  double traffic_pareto_alpha;
  double traffic_acc;   /* дробный аккумулятор числа пакетов за слот */

  /* --- ON/OFF источник (TRAFFIC_ONOFF): пачки данных с простоями.
   * Простои нужны, чтобы очереди UE реально опустошались и MAC UE выдавал SR
   * (см. nr_ue_scheduler.c, триггер SR только при пустых очередях). Без
   * простоев метрика SR->grant инертна, а рукопожатие (5а) не измеримо. */
  bool   traffic_on;             /* текущая фаза: true = ON (данные идут) */
  double traffic_on_mean_ms;     /* средняя длительность фазы ON, мс */
  double traffic_off_mean_ms;    /* средняя длительность фазы OFF, мс */
  double traffic_on_ratio;       /* π = доля времени ON (пик rate_on = rate/π) */
  /* > 1 — Парето-распределение длительностей фаз (немарковский источник),
   * 0 — экспоненциальное (марковская цепь, см. traffic_onoff_pareto_alpha
   * в rlc_config.h). */
  double traffic_onoff_pareto_alpha;
  double traffic_phase_left_ms;  /* остаток текущей фазы, мс */
  /* Детерминированный ГПСЧ генератора трафика (xorshift64*), свой на каждую
   * сущность: результат больше не зависит от interleaving потоков (раньше был
   * общий rand(), из-за чего два прогона одного конфига расходились).
   * Сидируется из rlc_config_t.seed + id RB, см. nr_rlc_set_traffic_seed(). */
  uint64_t traffic_rng;

  /* --- Компоненты задержки для сверки с аналитической моделью
   * (analit_model.txt): накопленные суммы (мкс) и счётчики. Оконные средние
   * считает nr_mac_api.c (diff к предыдущему отчёту):
   *   poll_status — poll (P=1) -> приход ответного STATUS;
   *   status_wait — первый триггер STATUS -> фактическая отправка STATUS PDU
   *                 (ожидание запрета t-StatusProhibit на приёмнике);
   *   reasm_wait  — старт t-Reassembly (дырка) -> остановка/закрытие таймера. */
  uint64_t acc_poll_status_us;
  uint64_t acc_poll_status_n;
  uint64_t acc_status_wait_us;
  uint64_t acc_status_wait_n;
  uint64_t acc_reasm_wait_us;
  uint64_t acc_reasm_wait_n;
} nr_rlc_entity_t;

/* Добавляет измеренную задержку доставки SDU (мкс) в гистограмму сущности.
 * Значения за верхней границей диапазона клампаются в последний бин и
 * дополнительно учитываются в txsdu_delay_overflow (см. комментарий к полю). */
static inline void nr_rlc_record_sdu_delay_us(nr_rlc_entity_t *entity, uint64_t delay_us)
{
  if (entity == NULL)
    return;
  if (delay_us >= NR_RLC_SDU_DELAY_HIST_MAX_US) {
    entity->txsdu_delay_overflow++;
    entity->txsdu_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS - 1]++;
    return;
  }
  entity->txsdu_delay_hist[delay_us / NR_RLC_SDU_DELAY_HIST_BIN_US]++;
}

/* Вычисляет задержку доставки по моменту прихода SDU (мкс) и записывает её в
 * гистограмму. arrival_us == 0 означает, что момент прихода не зафиксирован. */
static inline void nr_rlc_record_sdu_delay_from_arrival(nr_rlc_entity_t *entity, uint64_t arrival_us)
{
  if (entity == NULL || arrival_us == 0)
    return;
  const uint64_t now = time_average_now();
  nr_rlc_record_sdu_delay_us(entity, now > arrival_us ? now - arrival_us : 0);
}

/* Добавляет измеренную задержку MAC-планирования SDU (мкс) в гистограмму
 * сущности. Значения за верхней границей диапазона клампаются в последний бин и
 * дополнительно учитываются в txsdu_sched_delay_overflow. */
static inline void nr_rlc_record_sched_delay_us(nr_rlc_entity_t *entity, uint64_t delay_us)
{
  if (entity == NULL)
    return;
  if (delay_us >= NR_RLC_SDU_DELAY_HIST_MAX_US) {
    entity->txsdu_sched_delay_overflow++;
    entity->txsdu_sched_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS - 1]++;
    return;
  }
  entity->txsdu_sched_delay_hist[delay_us / NR_RLC_SDU_DELAY_HIST_BIN_US]++;
}

/* Вычисляет задержку MAC-планирования по моменту прихода SDU (мкс) и записывает
 * её в гистограмму: время от прихода пакета в RLC/MAC до фактического выделения
 * под него гранта (Resource Grant) MAC-планировщиком. arrival_us == 0 означает,
 * что момент прихода не зафиксирован. */
static inline void nr_rlc_record_sched_delay_from_arrival(nr_rlc_entity_t *entity, uint64_t arrival_us)
{
  if (entity == NULL || arrival_us == 0)
    return;
  const uint64_t now = time_average_now();
  nr_rlc_record_sched_delay_us(entity, now > arrival_us ? now - arrival_us : 0);
}

/* Задержка доступа UL для первого пакета всплеска (мкс). Признак всплеска
 * поднимает генератор трафика (начало ON-фазы), а не эвристика по разрыву
 * между выдачами в MAC — иначе пачки уже идущего потока давали ложные замеры. */
static inline void nr_rlc_record_first_sched_delay_us(nr_rlc_entity_t *entity, uint64_t delay_us)
{
  if (entity == NULL)
    return;
  entity->txsdu_first_delay_n++;
  if (delay_us >= NR_RLC_SDU_DELAY_HIST_MAX_US) {
    entity->txsdu_first_delay_hist[NR_RLC_SDU_DELAY_HIST_BINS - 1]++;
    return;
  }
  entity->txsdu_first_delay_hist[delay_us / NR_RLC_SDU_DELAY_HIST_BIN_US]++;
}

/* Накопление компоненты задержки (мкс): сумма + счётчик замеров. */
static inline void nr_rlc_acc_add(uint64_t *sum, uint64_t *n, uint64_t v)
{
  if (sum == NULL || n == NULL)
    return;
  *sum += v;
  (*n)++;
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
    int sn_field_length);

nr_rlc_entity_t *new_nr_rlc_entity_um(
    int rx_maxsize,
    int tx_maxsize,
    void (*deliver_sdu)(void *deliver_sdu_data, struct nr_rlc_entity_t *entity,
                      char *buf, int size),
    void *deliver_sdu_data,
    int t_reassembly,
    int sn_field_length);

nr_rlc_entity_t *new_nr_rlc_entity_tm(
    int tx_maxsize,
    void (*deliver_sdu)(void *deliver_sdu_data, struct nr_rlc_entity_t *entity,
                      char *buf, int size),
    void *deliver_sdu_data);

void nr_rlc_entity_um_reconfigure(nr_rlc_entity_t *_entity, int t_reassembly, int *sn_field_length);

void nr_rlc_entity_am_reconfigure(nr_rlc_entity_t *_entity,
                                  int t_poll_retransmit,
                                  int t_reassembly,
                                  int t_status_prohibit,
                                  int poll_pdu,
                                  int poll_byte,
                                  int max_retx_threshold,
                                  int *sn_field_length);

/* Динамическая (RTT-зависимая) адаптация таймеров RLC AM.
 * configure_... задаёт флаг и диапазоны (мс) для каждого таймера; диапазон с
 * _min<0 или _max<0 не адаптируется. adapt_... пересчитывает таймеры из
 * текущего RTT (мс); ничего не делает, если динамика отключена или RTT не
 * изменился. */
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
                                        int sp_min,    int sp_max);
void nr_rlc_am_adapt_timers(nr_rlc_entity_t *_entity, double rtt_ms);

/* Снимок состояния RTT-адаптации таймеров AM — для таблицы отчёта.
 *   cur_*      — текущие значения таймеров сущности (мс);
 *   target_*   — цели, посчитанные из последнего RTT (уравнения (13)-(15)),
 *                ДО квантования к допустимым значениям TS 38.331 и ДО
 *                гистерезиса: по разнице cur/target видно, что и почему
 *                не применилось;
 *   legal_*    — та же цель, но квантованная к TS 38.331 и ограниченная
 *                диапазоном [min..max] — то, что реально может быть поставлено
 *                (если диапазон не задан, равно cur);
 *   blocked_*  — цель была законной, но гистерезис (не менять таймер, если
 *                разница <= 2 соседних допустимых значений) её не пропустил;
 *   range_*    — диапазон адаптации; min<0 или max<0 = таймер не адаптируется.
 * have_rtt == false означает, что пересчёта ещё не было (target_* не валидны). */
typedef struct {
  bool     dynamic;
  bool     have_rtt;
  double   rtt_ms;
  uint64_t last_update_ms;
  double   target_reasm_ms;
  double   target_poll_ms;
  double   target_sp_ms;
  int      legal_reasm_ms;
  int      legal_poll_ms;
  int      legal_sp_ms;
  int      cur_reasm_ms;
  int      cur_poll_ms;
  int      cur_sp_ms;
  bool     blocked_reasm;
  bool     blocked_poll;
  bool     blocked_sp;
  int      range_reasm_min;
  int      range_reasm_max;
  int      range_poll_min;
  int      range_poll_max;
  int      range_sp_min;
  int      range_sp_max;
  /* Коэффициенты формул адаптации из конфига (мс):
   *   t_StatusProhibit = clamp(alpha*RTT, SP_min, SP_max);
   *   t_PollRetransmit = clamp(RTT + t_StatusProhibit + delta_PR, PR_min, PR_max);
   *   t_Reassembly     = clamp(RTT + delta_RA, RA_min, RA_max).
   * Печатаются в отчёте, чтобы tgt из таблицы можно было проверить вручную. */
  double   alpha;
  double   delta_pr_ms;
  double   delta_ra_ms;
  /* Источник RTT (rlc_rtt_source_t) и константа фидерного плеча (мс). */
  int      rtt_source;
  double   rtt_offset_ms;
  /* Δ_PR / Δ_RA и шаг квантования из конфига — печатаются в шапке отчёта. */
  double   quantum_ms;
  /* Измеренный RLC-уровнем RTT (только при rtt_source = MEASURED):
   * have_meas_rtt = был хотя бы один замер; meas_samples — их число. */
  bool     have_meas_rtt;
  double   meas_rtt_ms;
  uint32_t meas_samples;
  uint32_t reconfigs;
} nr_rlc_am_timer_state_t;

/* Заполняет снимок для AM-сущности. false — если entity == NULL или это не AM
 * (снимок в этом случае не изменяется). Безопасна для любого режима. */
bool nr_rlc_am_get_timer_state(const nr_rlc_entity_t *entity,
                               nr_rlc_am_timer_state_t *out);

/* Сбросить защёлку "один RLF-отчёт на эпизод" (rlf_reported) AM-сущности:
 * вызывается при re-attach на стороне UE, чтобы следующий эпизод исчерпания
 * ретрансмиссий снова был доложен MAC (на gNB-стороне RLC создаётся заново).
 * Безопасна для не-AM сущностей (проверяет stats.mode). */
void nr_rlc_am_reset_rlf_reported(nr_rlc_entity_t *_entity);

/* Пере-взвести защёлку RLF на СЛЕДУЮЩИЙ эпизод _только_ если текущий эпизод
 * завершён (нет неот-ACK-нутых SDU на пороге max_retx). Используется на
 * gNB при disable_rlf (UE остаётся подключён, RLC-сущность живёт): не даёт
 * "застрявшему" SDU перезапускать RLF каждый слот (шторм) и раздувать счётчик.
 * Безопасна для не-AM сущностей (проверяет stats.mode). */
void nr_rlc_am_rearm_rlf_reported(nr_rlc_entity_t *_entity);



/* RLF handler registered on an RLC instance: called by max_retx_reached()
 * when an AM entity exhausts retransmissions.  @param rnti  gNB-side RNTI of
 * the owning UE (0 = not wired, e.g. UE-side instances),
 * @param rlc_p  the reporting nr_rlc_t instance (identity token). */
typedef void (*rlf_handler_t)(int rnti, void *rlc_p);

typedef void (*srb0)(const void *stack_p,
                     void *UE_p,
                     char *buffer_pP,
                     const unsigned int tb_sizeP);


/* Структура для сбора метрик — обязательна для графиков в работе */
typedef struct {
    uint64_t total_sdu;           // всего SDU
    uint64_t total_bytes;         // всего байт
    uint64_t queue_len_samples;   // число замеров очереди
    double   avg_queue_len;       // средняя длина очереди
} rlc_stats_t;


typedef struct nr_rlc_s {
  nr_rlc_entity_t *srb[MAX_SRBS_PER_INST];
  nr_rlc_entity_t *drb[MAX_DRBS_PER_INST];
  rlf_handler_t rlf_handler;
  uint64_t nr_rlc_current_time; // us (обновляется каждый слот: nr_rlc_current_time += slot_duration_us)
  uint64_t nr_rlc_current_time_slots;
  int slots_in_ms;
  /* Длительность одного слота в микросекундах (1000/slots_in_ms;
   * для SCS120 slots_in_ms=8 -> 125 us). Таймеры RLC сравниваются
   * с t_current в us, значения конфигурации в мс домножаются на 1000. */
  uint64_t slot_duration_us;
  void *stack_p;
  srb0 srb0_recv_func;
  void *UE_info;

  traffic_mode_t mode[MAX_DRBS_PER_INST];
  rlc_stats_t stats;
  unsigned int id;
  /* RNTI of the UE owning this RLC instance (gNB side). Used to notify the
   * MAC via rlf_handler when RLC declares RLF (max retransmissions reached).
   * 0 = not set (e.g. UE-side instances without RLF handling). */
  int rnti;

  /* --- Отложенный re-establishment (A1: расхождение SN после реконнекта) ----
   * Инстанс RLC на UE персистентный, а gNB создаёт новый на каждый attach
   * (SN с 0). Если UE не сбросить SN-пространство, он продолжает нумерацию с
   * прежних значений: новый SN 0 от gNB отбрасывается как «старый»
   * (rxpdu_ow_pkts), а SN новых UL-SDU UE не попадают в RX-окно gNB.
   *
   * Сбросить состояние прямо из обработчика RLF нельзя: max_retx_reached()
   * вызывается ИЗ RLC (check_t_poll_retransmit / process_control_pdu), которые
   * в этот момент обходят wait_list/retransmit_list — освобождение списков даёт
   * use-after-free (проверено: полный re-establish из nr_ue_declare_rlf()
   * ронял симулятор). Поэтому RLF-путь только ВЗВОДИТ флаг, а применяется он в
   * начале RLC-тика (rlc_sdu_arrival_tick), где никакие указатели RLC наружу не
   * выданы. См. nr_rlc_request_reestablish_all() в nr_rlc_api.h. */
  volatile int reestablish_pending;

} nr_rlc_t;

#endif /* _NR_RLC_ENTITY_H_ */
