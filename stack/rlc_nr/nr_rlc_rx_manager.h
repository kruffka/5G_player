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

#ifndef _NR_RLC_RX_MANAGER_H_
#define _NR_RLC_RX_MANAGER_H_

#include <stddef.h>
#include <stdint.h>
#include "nr_rlc_pdu.h"

/* Двухуровневый битмап SN (см. комментарий в nr_rlc_rx_manager_t). */
typedef struct {
  uint64_t *l0;      /* 1 бит на SN: size/64 слов */
  uint64_t *l1;      /* 1 бит на слово l0 */
  int words;
  int l1_words;
} nr_rlc_sn_bitmap_t;

typedef struct {
  /* 'rx_list' is managed as a circular buffer
   * starts at rx_list[start] where is stored 'sn_start'
   * for an RLC entity with an SN of n bits, its size is 2^(n-1)
   * corresponding the the window size
   */
  nr_rlc_pdu_t **rx_list;
  int size;
  int start;
  int sn_start;
  /* --- Битмапы SN окна (индекс бита = sn % size) --------------------------
   * present: для SN есть хотя бы один принятый PDU в rx_list;
   * nack:    SDU на этом SN принят НЕ полностью (есть дырки в байтах) —
   *          обновляется из nr_rlc_entity_am.c (sdu_full()) при приёме PDU.
   * Вместе они позволяют пропускать целые участки полностью принятых SDU, не
   * перебирая их PDU: до этого status_size() обходил ВСЁ окно (для 18-битного
   * SN до 2^17 SN) на каждый слот и каждый LC обоих стеков — это давало ~87 %
   * времени прогона. Уровни: l0 — 1 бит на SN (size/64 слов), l1 — 1 бит на
   * слово l0 (пропуск 4096 SN за проверку).
   * Если выделение памяти не удалось (l0 == NULL), вызывающий код работает
   * старым перебором. */
  nr_rlc_sn_bitmap_t present;
  nr_rlc_sn_bitmap_t nack;
  /* Быстрый индекс SN: size — степень двойки (окно = 2^(sn_field_length-1)),
   * поэтому sn % size считается маской, без целочисленного деления на каждой
   * операции с битмапом и на каждом get_pdu_from_sn (это были проценты CPU на
   * 10-UE профиле). pow2 = 0 — страховка для не-степени-двойки: тогда %. */
  int mask;
  int pow2;
} nr_rlc_rx_manager_t;

nr_rlc_rx_manager_t *nr_rlc_new_rx_manager(int size);
void nr_rlc_free_rx_manager(nr_rlc_rx_manager_t *m);
void nr_rlc_clear_rx_manager(nr_rlc_rx_manager_t *m);

nr_rlc_pdu_t *nr_rlc_rx_manager_get_pdu_from_sn(nr_rlc_rx_manager_t *m, int sn);
void nr_rlc_rx_manager_clear_pdu(nr_rlc_rx_manager_t *m, int sn);
void nr_rlc_rx_manager_advance(nr_rlc_rx_manager_t *m, int count);
void nr_rlc_rx_manager_set_start(nr_rlc_rx_manager_t *m, int sn_start);
void nr_rlc_rx_manager_add_pdu(nr_rlc_rx_manager_t *m, nr_rlc_pdu_t *pdu);

/* Смещение (0..count-1) до ближайшего SN, для которого в rx_list есть PDU,
 * считая от sn_from (SN идут подряд: sn_from, sn_from+1, ...). Диапазон
 * просматривается не более чем на count SN (count <= size окна).
 * Возвращает -1, если в диапазоне нет ни одного PDU. */
int nr_rlc_rx_manager_next_present_offset(nr_rlc_rx_manager_t *m, int sn_from,
                                          int count);

/* То же, но для «дырки»: ближайший SN без PDU (next_absent) и ближайший SN,
 * чей SDU принят не полностью (next_nack). */
int nr_rlc_rx_manager_next_absent_offset(nr_rlc_rx_manager_t *m, int sn_from,
                                         int count);
int nr_rlc_rx_manager_next_nack_offset(nr_rlc_rx_manager_t *m, int sn_from,
                                       int count);

/* Бит «SDU на этом SN неполный» (см. nack выше). Ставит/снимает RLC AM при
 * приёме PDU; get — для проверок/диагностики. */
void nr_rlc_rx_manager_set_nack_bit(nr_rlc_rx_manager_t *m, int sn, int on);
int nr_rlc_rx_manager_get_nack_bit(nr_rlc_rx_manager_t *m, int sn);

#endif /* _NR_RLC_RX_MANAGER_H_ */
