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

#include "nr_rlc_rx_manager.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static inline void *calloc_or_fail(size_t nmemb, size_t size)
{
  void *ptr = calloc(nmemb, size);

  if (ptr == NULL) {
    fprintf(stderr, "Failed to calloc() %zu elements of %zu bytes: out of memory", nmemb, size);
    abort();
  }

  return ptr;
}

/* =========================================================================
 * Битмапы SN окна (см. nr_rlc_rx_manager.h).
 *
 * Индекс бита = sn % size, он стабилен: advance()+set_start() сдвигают
 * start и sn_start согласованно, поэтому позиция SN в rx_list не меняется.
 * Уровни: l0 — 1 бит на SN (size/64 слов), l1 — 1 бит на слово l0, что
 * позволяет пропускать 64 слова (4096 SN) за одну проверку.
 * ========================================================================= */

static inline int bm_idx(const nr_rlc_rx_manager_t *m, int sn)
{
  /* Индекс = sn mod size. size ВСЕГДА степень двойки (1 << (sn_field_length-1),
   * sn_field_length ∈ {12,18}), поэтому остаток берётся маской & (size-1) вместо
   * дорогого целочисленного деления `%`. Для отрицательного sn (он приходит
   * отрицательным — см. get_pos()) two's-complement маска даёт ТОТ ЖЕ результат
   * в [0, size-1], что и прежний `sn % size` + коррекция: бит-в-бит идентично,
   * но без деления. (Прежний `sn % size` без коррекции давал бы -1 и порчу памяти
   * перед массивом — проверено на кампании C_het.) */
  return sn & (m->size - 1);
}

static int bm_alloc(nr_rlc_rx_manager_t *m, nr_rlc_sn_bitmap_t *b)
{
  b->words = (m->size + 63) / 64;
  b->l1_words = (b->words + 63) / 64;
  b->l0 = calloc((size_t)b->words, sizeof(*b->l0));
  b->l1 = calloc((size_t)b->l1_words, sizeof(*b->l1));
  if (b->l0 == NULL || b->l1 == NULL) {
    free(b->l0);
    free(b->l1);
    b->l0 = NULL;
    b->l1 = NULL;
    b->words = 0;
    b->l1_words = 0;
    return -1;
  }
  return 0;
}

static void bm_free(nr_rlc_sn_bitmap_t *b)
{
  free(b->l0);
  free(b->l1);
  b->l0 = NULL;
  b->l1 = NULL;
  b->words = 0;
  b->l1_words = 0;
}

static void bm_reset(nr_rlc_sn_bitmap_t *b)
{
  if (b->l0 != NULL)
    memset(b->l0, 0, (size_t)b->words * sizeof(*b->l0));
  if (b->l1 != NULL)
    memset(b->l1, 0, (size_t)b->l1_words * sizeof(*b->l1));
}

static inline void bm_put(const nr_rlc_rx_manager_t *m, nr_rlc_sn_bitmap_t *b,
                          int sn)
{
  const int idx = bm_idx(m, sn);
  const int w = idx >> 6;
  b->l0[w] |= (uint64_t)1 << (idx & 63);
  b->l1[w >> 6] |= (uint64_t)1 << (w & 63);
}

static inline void bm_del(const nr_rlc_rx_manager_t *m, nr_rlc_sn_bitmap_t *b,
                          int sn)
{
  const int idx = bm_idx(m, sn);
  const int w = idx >> 6;
  b->l0[w] &= ~((uint64_t)1 << (idx & 63));
  /* Биты l1 нужны только для пропуска пустых групп: снимаем их, когда слово
   * l0 опустело (иначе возможен лишний проход, но не ошибка). */
  if (b->l0[w] == 0)
    b->l1[w >> 6] &= ~((uint64_t)1 << (w & 63));
}

static inline int bm_get(const nr_rlc_rx_manager_t *m,
                         const nr_rlc_sn_bitmap_t *b, int sn)
{
  const int idx = bm_idx(m, sn);
  return (int)((b->l0[idx >> 6] >> (idx & 63)) & 1ULL);
}

/* Первый бит со значением want_set (0/1) в полуинтервале [a, b).
 * Возвращает индекс или -1. Группы слов, где все биты уже имеют нужное
 * значение, пропускаются по битам l1 (64 слова = 4096 SN за шаг). */
static int bm_scan(const nr_rlc_sn_bitmap_t *b, int size, int a, int wend_max,
                   int want_set)
{
  int e = wend_max;
  if (a < 0)
    a = 0;
  if (e > size)
    e = size;
  while (a < e && (a & 63)) {
    const int bit = (int)((b->l0[a >> 6] >> (a & 63)) & 1ULL);
    if (bit == want_set)
      return a;
    a++;
  }
  int w = a >> 6;
  const int wend = e >> 6; /* полные слова [w, wend) */
  while (w < wend) {
    if ((w & 63) == 0 && w + 64 <= wend) {
      const uint64_t grp = b->l1[w >> 6];
      if ((want_set && grp == 0) || (!want_set && grp == ~(uint64_t)0)) {
        w += 64;
        continue;
      }
    }
    const uint64_t word = want_set ? b->l0[w] : ~b->l0[w];
    if (word == 0) {
      w++;
      continue;
    }
    return (w << 6) + __builtin_ctzll(word);
  }
  for (int p = wend << 6; p < e; p++) {
    const int bit = (int)((b->l0[p >> 6] >> (p & 63)) & 1ULL);
    if (bit == want_set)
      return p;
  }
  return -1;
}

/* Смещение (0..count-1) до ближайшего SN в диапазоне от sn_from, у которого
 * бит bitmap равен want_set. -1 — не найдено. */
static int bm_find_offset(const nr_rlc_rx_manager_t *m,
                          const nr_rlc_sn_bitmap_t *b, int sn_from, int count,
                          int want_set)
{
  if (b == NULL || b->l0 == NULL || count <= 0)
    return -1;
  if (count > m->size)
    count = m->size; /* больше окна просматривать бессмысленно */

  const int pos = bm_idx(m, sn_from);
  int first = m->size - pos;
  if (first > count)
    first = count;

  int r = bm_scan(b, m->size, pos, pos + first, want_set);
  if (r >= 0)
    return r - pos;
  if (first == count) /* диапазон не переходит через границу массива */
    return -1;

  r = bm_scan(b, m->size, 0, count - first, want_set);
  if (r < 0)
    return -1;
  return first + r;
}

nr_rlc_rx_manager_t *nr_rlc_new_rx_manager(int size)
{
  nr_rlc_rx_manager_t *ret = calloc_or_fail(1, sizeof(*ret));

  ret->rx_list = calloc_or_fail(size, sizeof(*ret->rx_list));
  ret->size = size;
  /* Битмапы небольшие: для 18-битного SN это 16 КБ на сущность. При неудаче
   * выделения остаётся рабочий (медленный) путь перебора SN. */
  if (bm_alloc(ret, &ret->present) != 0)
    fprintf(stderr, "RLC rx manager: no memory for the present bitmap\n");
  if (bm_alloc(ret, &ret->nack) != 0)
    fprintf(stderr, "RLC rx manager: no memory for the nack bitmap\n");

  return ret;
}

void nr_rlc_clear_rx_manager(nr_rlc_rx_manager_t *m)
{
  for (int i = 0; i < m->size; i++) {
    nr_rlc_pdu_t *cur = m->rx_list[i];
    while (cur) {
      nr_rlc_pdu_t *f = cur;
      cur = cur->next;
      nr_rlc_free_pdu(f);
    }
    m->rx_list[i] = 0;
  }
  m->start = 0;
  m->sn_start = 0;
  bm_reset(&m->present);
  bm_reset(&m->nack);
}

void nr_rlc_free_rx_manager(nr_rlc_rx_manager_t *m)
{
  nr_rlc_clear_rx_manager(m);
  bm_free(&m->present);
  bm_free(&m->nack);
  free(m->rx_list);
  free(m);
}

/* (битмапы SN — см. bm_* в начале файла) */

static inline int get_pos(nr_rlc_rx_manager_t *m, int sn)
{
  /* size — степень двойки, остаток берётся маской. Слагаемое +size*2 было нужно
   * только чтобы сделать операнд `%` неотрицательным; маска нормализует знак сама
   * (два случая совпадают для всех sn в окне), поэтому оно опущено. */
  return (m->start + (sn - m->sn_start)) & (m->size - 1);
}

nr_rlc_pdu_t *nr_rlc_rx_manager_get_pdu_from_sn(nr_rlc_rx_manager_t *m, int sn)
{
  int pos = get_pos(m, sn);
  return m->rx_list[pos];
}

void nr_rlc_rx_manager_clear_pdu(nr_rlc_rx_manager_t *m, int sn)
{
  int pos = get_pos(m, sn);
  m->rx_list[pos] = 0;
  bm_del(m, &m->present, sn);
  /* SN уходит из окна (rx_next продвинулся) — NACK по нему больше не нужен. */
  bm_del(m, &m->nack, sn);
}

/* beware: after calling this function 'sn_start' is invalid, caller has
 * to call nr_rlc_rx_manager_set_start() just after
 */
void nr_rlc_rx_manager_advance(nr_rlc_rx_manager_t *m, int count)
{
  m->start += count;
  m->start %= m->size;
}

void nr_rlc_rx_manager_set_start(nr_rlc_rx_manager_t *m, int sn_start)
{
  m->sn_start = sn_start;
}

void nr_rlc_rx_manager_add_pdu(nr_rlc_rx_manager_t *m, nr_rlc_pdu_t *pdu)
{
  int pos = get_pos(m, pdu->sn);

  nr_rlc_pdu_t head;
  nr_rlc_pdu_t *cur;
  nr_rlc_pdu_t *prev;

  head.next = m->rx_list[pos];
  cur = m->rx_list[pos];
  prev = &head;

  /* order by 'so' */
  while (cur != NULL) {
    /* check if 'pdu' is before 'cur' in the list */
    if (cur->so > pdu->so) {
      break;
    }
    prev = cur;
    cur = cur->next;
  }
  prev->next = pdu;
  pdu->next = cur;

  m->rx_list[pos] = head.next;
  bm_put(m, &m->present, pdu->sn);
}

/* ===== запросы к битмапам =============================================== */

int nr_rlc_rx_manager_next_present_offset(nr_rlc_rx_manager_t *m, int sn_from,
                                          int count)
{
  if (m == NULL)
    return -1;
  return bm_find_offset(m, &m->present, sn_from, count, 1);
}

int nr_rlc_rx_manager_next_absent_offset(nr_rlc_rx_manager_t *m, int sn_from,
                                         int count)
{
  if (m == NULL)
    return -1;
  return bm_find_offset(m, &m->present, sn_from, count, 0);
}

int nr_rlc_rx_manager_next_nack_offset(nr_rlc_rx_manager_t *m, int sn_from,
                                       int count)
{
  if (m == NULL)
    return -1;
  return bm_find_offset(m, &m->nack, sn_from, count, 1);
}

void nr_rlc_rx_manager_set_nack_bit(nr_rlc_rx_manager_t *m, int sn, int on)
{
  if (m == NULL || m->nack.l0 == NULL)
    return;
  if (on)
    bm_put(m, &m->nack, sn);
  else
    bm_del(m, &m->nack, sn);
}

int nr_rlc_rx_manager_get_nack_bit(nr_rlc_rx_manager_t *m, int sn)
{
  if (m == NULL || m->nack.l0 == NULL)
    return 0;
  return bm_get(m, &m->nack, sn);
}
