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

#ifndef _NR_RLC_SDU_H_
#define _NR_RLC_SDU_H_

#include <stdint.h>

/* Причина, по которой сегмент SDU попал в retransmit list. Используется для
 * разложения ресурса повторных передач на «полезные» (по NACK) и «ложные»
 * (по истечению t-PollRetransmit) повторы. */
typedef enum {
  NR_RLC_RETX_REASON_NONE = 0,
  NR_RLC_RETX_REASON_NACK = 1,
  NR_RLC_RETX_REASON_POLL = 2,
} nr_rlc_retx_reason_t;

typedef struct nr_rlc_sdu_t {
  int sn;
  int upper_layer_id;
  char *data;
  int size;
  int retx_count;

  int ref_count;      /* incremented each time the SDU is segmented */
  int free_count;     /* incremented each time a segment is freed
                       * when it equals ref_count we can free the SDU
                       * completely
                       */

  /* for statistics, will be set to 0 after SDU (or first part of it) has
   * been serialized for MAC for the first time so that only the first
   * transmission is used for statistics
   */
  uint64_t time_of_arrival;  /* unit microsecond */

  /* Время (RLC t_current, в us с переводом RLC на слот-точное время)
   * последней ретрансляции SDU. Используется,
   * чтобы не считать «устаревшие» NACK, которые уже были в пути при большой
   * NTN-задержке, за новые ретрансмиссии (иначе retx_count раздувается и
   * случается ложный RLF). */
  uint64_t last_retx_time;
} nr_rlc_sdu_t;

typedef struct nr_rlc_sdu_segment_t {
  nr_rlc_sdu_t *sdu;
  int size;
  int so;
  int is_first;
  int is_last;
  /* Причина последнего помещения сегмента в retransmit list (см. enum выше). */
  nr_rlc_retx_reason_t retx_reason;
  struct nr_rlc_sdu_segment_t *next;
} nr_rlc_sdu_segment_t;

nr_rlc_sdu_segment_t *nr_rlc_new_sdu(
    char *buffer, int size,
    int upper_layer_id);
/* return 1 if the SDU has been freed too, 0 if not (more segments to free) */
int nr_rlc_free_sdu_segment(nr_rlc_sdu_segment_t *sdu);
void nr_rlc_sdu_segment_list_append(nr_rlc_sdu_segment_t **list,
                                    nr_rlc_sdu_segment_t **end,
                                    nr_rlc_sdu_segment_t *sdu);
void nr_rlc_free_sdu_segment_list(nr_rlc_sdu_segment_t *l);

/* Выделить сегмент SDU с учётом статистики памяти (calloc + счётчики).
 * NULL = нет памяти. Используется и в nr_rlc_new_sdu(), и в resegment()
 * (nr_rlc_entity_am.c), поэтому учёт остаётся точным при сегментации. */
nr_rlc_sdu_segment_t *nr_rlc_new_sdu_segment(void);

/* --- Учёт памяти SDU/сегментов (диагностика «утечка vs очередь») ------------
 * Живые величины — сколько занято СЕЙЧАС (выделено и не освобождено). Нужны,
 * чтобы отличить рост очереди (данные ждут отправки: живые байты объясняются
 * суммой размеров сегментов в списках tx/wait/retransmit) от утечки (живые
 * байты растут, а списки — нет) и сверить прирост с RSS процесса.
 * Счётчики обновляются всегда (по инкременту на SDU/сегмент) и никуда не
 * печатаются без RLC_TX_DEBUG=1, т.е. поведение и вывод лога не меняются.
 * См. am_tx_dump() в nr_rlc_entity_am.c. */
typedef struct {
  uint64_t sdu_live_bytes;  /* sizeof(nr_rlc_sdu_t)+size по всем живым SDU */
  uint64_t sdu_live_n;      /* число живых SDU-буферов */
  uint64_t seg_live;        /* число живых nr_rlc_sdu_segment_t */
  uint64_t sdu_alloc_bytes; /* всего выделено байт SDU-буферов за прогон */
  uint64_t seg_alloc;       /* всего выделено сегментов за прогон */
} nr_rlc_sdu_mem_t;

void nr_rlc_sdu_mem_get(nr_rlc_sdu_mem_t *out);

#endif /* _NR_RLC_SDU_H_ */
