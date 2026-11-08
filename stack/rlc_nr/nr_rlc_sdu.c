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

#include "nr_rlc_sdu.h"

#include <stdlib.h>
#include <string.h>

#include "log.h"
#include "assertions.h"

/* --- Учёт занятой памяти (см. nr_rlc_sdu_mem_get в nr_rlc_sdu.h) -----------
 * Обновляется всегда; печатается только диагностикой под RLC_TX_DEBUG=1.
 * Не атомарные: все обращения идут из потока модели (как и остальные
 * счётчики сущностей RLC). */
static uint64_t g_sdu_live_bytes;
static uint64_t g_sdu_live_n;
static uint64_t g_sdu_alloc_bytes;
static uint64_t g_seg_live;
static uint64_t g_seg_alloc;

nr_rlc_sdu_segment_t *nr_rlc_new_sdu_segment(void)
{
  nr_rlc_sdu_segment_t *seg = calloc(1, sizeof(nr_rlc_sdu_segment_t));
  if (seg != NULL) {
    g_seg_live++;
    g_seg_alloc++;
  }
  return seg;
}

void nr_rlc_sdu_mem_get(nr_rlc_sdu_mem_t *out)
{
  if (out == NULL)
    return;
  out->sdu_live_bytes  = g_sdu_live_bytes;
  out->sdu_live_n      = g_sdu_live_n;
  out->seg_live        = g_seg_live;
  out->sdu_alloc_bytes = g_sdu_alloc_bytes;
  out->seg_alloc       = g_seg_alloc;
}

nr_rlc_sdu_segment_t *nr_rlc_new_sdu(
    char *buffer, int size,
    int upper_layer_id)
{
  /* allocate sdu header and data together */
  nr_rlc_sdu_t *sdu = malloc(sizeof(nr_rlc_sdu_t) + size);
  nr_rlc_sdu_segment_t *ret = nr_rlc_new_sdu_segment();

  DevAssert(sdu != NULL);
  DevAssert(ret != NULL);

  g_sdu_live_bytes  += (uint64_t)(sizeof(nr_rlc_sdu_t) + size);
  g_sdu_live_n      += 1;
  g_sdu_alloc_bytes += (uint64_t)(sizeof(nr_rlc_sdu_t) + size);

  /* only memset the header */
  memset(sdu, 0 , sizeof(*sdu));

  sdu->ref_count      = 1;
  sdu->sn             = -1;                 /* set later */
  sdu->upper_layer_id = upper_layer_id;
  sdu->data           = (char*)(sdu + 1);
  memcpy(sdu->data, buffer, size);
  sdu->size           = size;
  sdu->retx_count     = -1;

  ret->sdu      = sdu;
  ret->size     = size;
  ret->so       = 0;
  ret->is_first = 1;
  ret->is_last  = 1;

  return ret;
}

int nr_rlc_free_sdu_segment(nr_rlc_sdu_segment_t *sdu)
{
  int ret = 0;

  sdu->sdu->free_count++;
  if (sdu->sdu->free_count == sdu->sdu->ref_count) {
    if (g_sdu_live_bytes >= (uint64_t)(sizeof(nr_rlc_sdu_t) + sdu->sdu->size))
      g_sdu_live_bytes -= (uint64_t)(sizeof(nr_rlc_sdu_t) + sdu->sdu->size);
    else
      g_sdu_live_bytes = 0; /* страховка от рассинхронизации счётчика */
    if (g_sdu_live_n > 0)
      g_sdu_live_n--;
    free(sdu->sdu);
    ret = 1;
  }
  if (g_seg_live > 0)
    g_seg_live--;
  free(sdu);

  return ret;
}

void nr_rlc_sdu_segment_list_append(nr_rlc_sdu_segment_t **list,
                                    nr_rlc_sdu_segment_t **end,
                                    nr_rlc_sdu_segment_t *sdu)
{
  if (*list == NULL) {
    *list = sdu;
    *end = sdu;
    return;
  }

  (*end)->next = sdu;
  *end = sdu;
}

void nr_rlc_free_sdu_segment_list(nr_rlc_sdu_segment_t *l)
{
  nr_rlc_sdu_segment_t *cur;

  while (l != NULL) {
    cur = l;
    l = l->next;
    nr_rlc_free_sdu_segment(cur);
  }
}
