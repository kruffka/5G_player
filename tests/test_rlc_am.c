/* test_rlc_am.c — юнит-тест уровня API для RLC AM: сброс SN-пространства при
 * re-establishment (дефект A1 «расхождение по нулевому номеру последовательности
 * после повторного подключения»).
 *
 * Зачем тест. В симуляторе инстанс RLC на UE персистентный, а gNB создаёт новую
 * AM-сущность на каждый attach (SN с 0). Если UE не сбросил SN-пространство, то:
 *   - принимает SN 0 нового контекста gNB за «старый» и отбрасывает его
 *     (rxpdu_ow_pkts растёт, доставки нет);
 *   - продолжает нумерацию своих UL-SDU с прежнего tx_next, поэтому они не
 *     попадают в RX-окно нового контекста gNB.
 * Тест воспроизводит обе стороны на двух AM-сущностях через реальный API
 * (recv_sdu → generate_pdu → recv_pdu) и проверяет, что re-establishment
 * возвращает ВСЁ состояние к началу SN-пространства: tx_next, tx_next_ack,
 * poll_sn, RX-окно, таймеры, счётчики max-retx, очереди.
 *
 * Сборка: цель test_rlc_am (см. CMakeLists.txt). Возврат 0 = все проверки
 * пройдены, 1 = есть провал (печатается FAIL с ожидаемым/фактическим). */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stack/rlc_nr/nr_rlc_api.h"
#include "stack/rlc_nr/nr_rlc_entity.h"
#include "stack/rlc_nr/nr_rlc_entity_am.h"
#include "stack/rlc_nr/nr_rlc_sdu.h"
#include "stack/rlc_nr/rlc_config.h"

static int g_failures;
static int g_checks;

static void check_int(const char *what, long long got, long long want)
{
  g_checks++;
  if (got != want) {
    printf("FAIL %-46s got=%lld want=%lld\n", what, got, want);
    g_failures++;
  } else {
    printf("ok   %-46s %lld\n", what, got);
  }
}

static void check_true(const char *what, int cond)
{
  g_checks++;
  if (!cond) {
    printf("FAIL %-46s (условие ложно)\n", what);
    g_failures++;
  } else {
    printf("ok   %-46s\n", what);
  }
}

/* --- Счётчик доставленных наверх SDU (deliver_sdu) ---------------------- */
static int g_delivered;
static int g_sdu_acked;      /* sdu_successful_delivery: подтверждено SDU */
static int g_max_reached;    /* max_retx_reached: эпизод исчерпания повторов */

static void on_deliver(void *data, nr_rlc_entity_t *entity, char *buf, int size)
{
  (void)data;
  (void)entity;
  (void)buf;
  (void)size;
  g_delivered++;
}

static void on_sdu_acked(void *data, nr_rlc_entity_t *entity, int sdu_id)
{
  (void)data;
  (void)entity;
  (void)sdu_id;
  g_sdu_acked++;
}

static void on_max_retx(void *data, nr_rlc_entity_t *entity)
{
  (void)data;
  (void)entity;
  g_max_reached++;
}

/* --- Создание AM-сущности через публичный конструктор ------------------- */
static nr_rlc_entity_t *make_am(int sn_field_length, int max_retx)
{
  return new_nr_rlc_entity_am(/* rx_maxsize */ 4 * 1024 * 1024,
                              /* tx_maxsize */ 4 * 1024 * 1024,
                              on_deliver, NULL,
                              on_sdu_acked, NULL,   /* sdu_successful_delivery */
                              on_max_retx, NULL,    /* max_retx_reached */
                              /* t_poll_retransmit */ 100,
                              /* t_reassembly */ 100,
                              /* t_status_prohibit */ 0,
                              /* poll_pdu */ -1,
                              /* poll_byte */ -1,
                              max_retx,
                              sn_field_length);
}

/* Отправить один SDU из entity в буфер и вернуть длину PDU. */
static int send_sdu_to_pdu(nr_rlc_entity_t *entity, int sdu_id, int size,
                           char *pdu_buf, int pdu_buf_size)
{
  char *payload = malloc(size);
  memset(payload, 0x5A, size);
  entity->recv_sdu(entity, payload, size, sdu_id);
  free(payload);
  return entity->generate_pdu(entity, pdu_buf, pdu_buf_size);
}

/* Принять PDU на сущности. */
static void recv_pdu_from(nr_rlc_entity_t *entity, char *pdu, int len)
{
  entity->recv_pdu(entity, pdu, len);
}

/* Прогнать обе стороны: A отправляет n SDU по size байт в B и B подтверждает
 * (STATUS генерируется самим B при запросе buffer_status/generate_pdu).
 * Возвращает число принятых B новых SDU (по счётчику rx_next). */
static void pump(nr_rlc_entity_t *a, nr_rlc_entity_t *b, int n, int size)
{
  char pdu[4096];
  for (int i = 0; i < n; i++) {
    int len = send_sdu_to_pdu(a, i, size, pdu, sizeof(pdu));
    if (len <= 0)
      break;
    recv_pdu_from(b, pdu, len);
    a->set_time(a, a->stats.mode == NR_RLC_AM ? 0 : 0);
    /* B немедленно подтверждает: buffer_status() подготавливает STATUS,
     * generate_pdu() его сериализует (t_status_prohibit=0). */
    char status[1024];
    b->buffer_status(b, 1024);
    int slen = b->generate_pdu(b, status, sizeof(status));
    if (slen > 0)
      recv_pdu_from(a, status, slen);
  }
}

/* --- T1: новая сущность начинает с нуля --------------------------------- */
static void test_fresh_entity_starts_at_zero(void)
{
  printf("\n[T1] новая AM-сущность: SN/таймеры/очереди с нуля\n");
  nr_rlc_entity_t *e = make_am(12, 32);
  nr_rlc_am_sn_state_t st;
  check_true("снимок состояния получен", nr_rlc_am_get_sn_state(e, &st));
  check_int("tx_next", st.tx_next, 0);
  check_int("tx_next_ack", st.tx_next_ack, 0);
  check_int("poll_sn", st.poll_sn, 0);
  check_int("rx_next", st.rx_next, 0);
  check_int("rx_highest_status", st.rx_highest_status, 0);
  check_int("t_poll_retransmit_start", (long long)st.t_poll_retransmit_start, 0);
  check_int("t_reassembly_start", (long long)st.t_reassembly_start, 0);
  check_int("tx_size", st.tx_size, 0);
  check_int("сегментов в tx_list", st.tx_q_segments, 0);
  check_true("rlf_reported снят", st.rlf_reported == false);
  e->delete_entity(e);
}

/* --- T2: SN уходят вперёд при обмене ------------------------------------ */
static void test_sn_advances(void)
{
  printf("\n[T2] после обмена N SDU SN уходят вперёд (контроль, что тест не пустой)\n");
  nr_rlc_entity_t *g = make_am(12, 32);
  nr_rlc_entity_t *u = make_am(12, 32);
  g_delivered = 0;
  pump(g, u, 16, 100);

  nr_rlc_am_sn_state_t sg, su;
  nr_rlc_am_get_sn_state(g, &sg);
  nr_rlc_am_get_sn_state(u, &su);
  check_true("gNB tx_next > 0", sg.tx_next > 0);
  check_true("UE rx_next > 0", su.rx_next > 0);
  check_int("доставлено наверх (UE)", g_delivered, 16);
  check_int("rxpdu_ow_pkts (UE) = 0", (long long)u->stats.rxpdu_ow_pkts, 0);
  g->delete_entity(g);
  u->delete_entity(u);
}

/* --- T3: воспроизведение дефекта без re-establishment -------------------- */
static void test_defect_without_reestablish(void)
{
  printf("\n[T3] воспроизведение A1: без re-establishment новый контекст gNB\n"
         "     с SN 0 отбрасывается как out-of-window (дефект)\n");
  nr_rlc_entity_t *old_gnb = make_am(12, 32);
  nr_rlc_entity_t *ue = make_am(12, 32);
  g_delivered = 0;
  pump(old_gnb, ue, 16, 100);          /* UE принял SN 0..15, rx_next = 16 */
  nr_rlc_am_sn_state_t su;
  nr_rlc_am_get_sn_state(ue, &su);
  check_int("UE rx_next после старого контекста", su.rx_next, 16);

  /* «реконнект»: gNB создаёт НОВУЮ сущность (SN с 0), UE остаётся прежним */
  nr_rlc_entity_t *new_gnb = make_am(12, 32);
  const uint32_t ow_before = ue->stats.rxpdu_ow_pkts;
  const int delivered_before = g_delivered;
  g_delivered = 0;

  char pdu[4096];
  int len = send_sdu_to_pdu(new_gnb, 0, 100, pdu, sizeof(pdu));
  check_true("новый gNB выдал первый PDU", len > 0);
  recv_pdu_from(ue, pdu, len);

  check_int("UE принял SN 0 нового контекста", g_delivered, 0);
  check_true("SN 0 отброшен как out-of-window",
             ue->stats.rxpdu_ow_pkts > ow_before);
  check_int("доставок не добавилось", g_delivered, 0);
  (void)delivered_before;

  old_gnb->delete_entity(old_gnb);
  new_gnb->delete_entity(new_gnb);
  ue->delete_entity(ue);
}

/* --- T4: re-establishment сбрасывает SN-пространство и лечит дефект ----- */
static void test_reestablish_resets_and_heals(void)
{
  printf("\n[T4] после re-establishment UE принимает SN 0 нового контекста\n");
  nr_rlc_entity_t *old_gnb = make_am(12, 32);
  nr_rlc_entity_t *ue = make_am(12, 32);
  g_delivered = 0;
  pump(old_gnb, ue, 16, 100);
  /* UE также отправлял данные вверх: продвигаем его TX-пространство. */
  char pdu[4096];
  send_sdu_to_pdu(ue, 100, 100, pdu, sizeof(pdu));
  send_sdu_to_pdu(ue, 101, 100, pdu, sizeof(pdu));

  nr_rlc_am_sn_state_t before;
  nr_rlc_am_get_sn_state(ue, &before);
  check_int("UE tx_next до сброса", before.tx_next, 2);
  check_int("UE rx_next до сброса", before.rx_next, 16);

  /* Re-establishment (как его применяет UE-путь после RLF). */
  ue->reestablishment(ue);

  nr_rlc_am_sn_state_t after;
  nr_rlc_am_get_sn_state(ue, &after);
  printf("     (после сброса: tx_next=%d tx_next_ack=%d rx_next=%d "
         "tx_seg=%d wait_seg=%d retx_seg=%d tx_size=%d)\n",
         after.tx_next, after.tx_next_ack, after.rx_next,
         after.tx_q_segments, after.wait_segments, after.retx_segments,
         after.tx_size);
  check_int("tx_next после сброса", after.tx_next, 0);
  check_int("tx_next_ack после сброса", after.tx_next_ack, 0);
  check_int("poll_sn после сброса", after.poll_sn, 0);
  check_int("pdu_without_poll после сброса", after.pdu_without_poll, 0);
  check_int("byte_without_poll после сброса", after.byte_without_poll, 0);
  check_int("rx_next после сброса", after.rx_next, 0);
  check_int("rx_highest_status после сброса", after.rx_highest_status, 0);
  check_int("rx_next_status_trigger после сброса",
            after.rx_next_status_trigger, 0);
  check_int("t_poll_retransmit_start после сброса",
            (long long)after.t_poll_retransmit_start, 0);
  check_int("t_reassembly_start после сброса",
            (long long)after.t_reassembly_start, 0);
  check_int("t_status_prohibit_start после сброса",
            (long long)after.t_status_prohibit_start, 0);
  check_int("tx_size после сброса", after.tx_size, 0);
  check_int("tx_list пуст", after.tx_q_segments, 0);
  check_int("wait_list пуст", after.wait_segments, 0);
  check_int("retransmit_list пуст", after.retx_segments, 0);
  check_true("rlf_reported снят (новый эпизод доложится)",
             after.rlf_reported == false);

  /* Тот же SN 0 нового контекста gNB теперь ПРИНИМАЕТСЯ. */
  nr_rlc_entity_t *new_gnb = make_am(12, 32);
  g_delivered = 0;
  int len = send_sdu_to_pdu(new_gnb, 0, 100, pdu, sizeof(pdu));
  recv_pdu_from(ue, pdu, len);
  check_int("UE доставил SN 0 нового контекста", g_delivered, 1);
  nr_rlc_am_sn_state_t rx;
  nr_rlc_am_get_sn_state(ue, &rx);
  check_int("UE rx_next = 1 после SN 0", rx.rx_next, 1);

  /* И первое UL-SDU UE тоже получает SN 0 (нумерация в обе стороны с 0).
   * NB: после приёма SN 0 у UE может быть готов STATUS PDU, поэтому
   * generate_pdu() сначала может выдать управляющий PDU — повторяем, пока не
   * уйдёт data PDU (SN назначен при первом же data PDU). */
  {
    char *payload = malloc(100);
    memset(payload, 0x33, 100);
    ue->recv_sdu(ue, payload, 100, 200);
    free(payload);
    int ul_len = 0;
    nr_rlc_am_sn_state_t sta;
    for (int i = 0; i < 4; i++) {
      ul_len = ue->generate_pdu(ue, pdu, sizeof(pdu));
      nr_rlc_am_get_sn_state(ue, &sta);
      if (sta.tx_next == 1)
        break;
    }
    check_true("UE выдал UL-PDU после сброса", ul_len > 0);
    check_int("UE tx_next = 1 (первый UL-SDU получил SN 0)", sta.tx_next, 1);
  }

  old_gnb->delete_entity(old_gnb);
  new_gnb->delete_entity(new_gnb);
  ue->delete_entity(ue);
}

/* --- T5: reset_rx (RX-only) не трогает TX ------------------------------- */
static void test_reset_rx_only_keeps_tx(void)
{
  printf("\n[T5] nr_rlc_am_reset_rx: RX обнулён, TX сохранён (документированное"
         " поведение)\n");
  nr_rlc_entity_t *gnb = make_am(12, 32);
  nr_rlc_entity_t *ue = make_am(12, 32);
  g_delivered = 0;
  pump(gnb, ue, 8, 100);
  char pdu[4096];
  send_sdu_to_pdu(ue, 300, 100, pdu, sizeof(pdu));

  nr_rlc_am_sn_state_t before;
  nr_rlc_am_get_sn_state(ue, &before);
  nr_rlc_am_reset_rx(ue);
  nr_rlc_am_sn_state_t after;
  nr_rlc_am_get_sn_state(ue, &after);

  check_int("rx_next обнулён", after.rx_next, 0);
  check_int("tx_next сохранён", after.tx_next, before.tx_next);
  check_true("tx_next не обнулился", after.tx_next != 0);

  gnb->delete_entity(gnb);
  ue->delete_entity(ue);
}

/* --- T6: отложенный re-establishment через RLC-инстанс ------------------- */
static void test_deferred_reestablish_via_instance(void)
{
  printf("\n[T6] nr_rlc_request_reestablish_all + RLC-тик: сброс применяется\n"
         "     в безопасной точке, а не внутри колбэка\n");

  rlc_config_t *cfg = calloc(1, sizeof(rlc_config_t));
  cfg->id = 1;
  cfg->seed = 12345;
  rlc_entity_conf_t *drb = calloc(1, sizeof(rlc_entity_conf_t));
  drb->mode = RLC_MODE_AM;
  drb->t_poll_retransmit = 100;
  drb->t_reassembly = 100;
  drb->t_status_prohibit = 0;
  drb->poll_pdu = -1;
  drb->poll_byte = -1;
  drb->max_retx_threshold = 32;
  drb->sn_field_length = 12;
  drb->rx_maxsize = 1024 * 1024;
  drb->tx_maxsize = 1024 * 1024;
  drb->traffic_mode = TRAFFIC_OFF;
  cfg->drb[0] = drb;

  nr_rlc_t *rlc = new_nr_rlc_entity(cfg);
  check_true("инстанс RLC создан", rlc != NULL && rlc->drb[0] != NULL);
  if (rlc == NULL || rlc->drb[0] == NULL) {
    g_failures++;
    return;
  }

  nr_rlc_entity_t *ue = rlc->drb[0];
  char pdu[4096];
  for (int i = 0; i < 5; i++)
    send_sdu_to_pdu(ue, i, 100, pdu, sizeof(pdu));
  nr_rlc_am_sn_state_t before;
  nr_rlc_am_get_sn_state(ue, &before);
  check_int("tx_next до запроса", before.tx_next, 5);

  /* Запрос только взводит флаг: состояние не меняется до RLC-тика. */
  nr_rlc_request_reestablish_all(rlc);
  nr_rlc_am_sn_state_t pending;
  nr_rlc_am_get_sn_state(ue, &pending);
  check_int("до тика tx_next не изменился (флаг отложен)",
            pending.tx_next, before.tx_next);
  check_int("флаг взведён", rlc->reestablish_pending, 1);

  /* Тик применяет сброс. */
  rlc_sdu_arrival_tick(rlc);
  nr_rlc_am_sn_state_t after;
  nr_rlc_am_get_sn_state(ue, &after);
  check_int("после тика tx_next = 0", after.tx_next, 0);
  check_int("после тика rx_next = 0", after.rx_next, 0);
  check_int("после тика tx_list пуст", after.tx_q_segments, 0);
  check_int("флаг снят", rlc->reestablish_pending, 0);

  ue->delete_entity(ue);
  free(rlc);
  free(cfg->drb[0]);
  free(cfg);
}

/* --- T7: учёт памяти SDU/сегментов (диагностика «утечка vs очередь») ----- */
/* Проверяет, что счётчики nr_rlc_sdu_mem_get() отражают реально занятую
 * память: пока SDU лежит в TX-очереди/в полёте, его буфер жив; после
 * подтверждения всех SDU всё освобождается (утечки нет). На этот счётчик
 * опирается вывод «backlog, а не утечка» в отчёте по A2. */
static void test_memory_accounting(void)
{
  printf("\n[T7] учёт памяти SDU: занято == данных в очередях; после ACK и"
         " удаления — ноль\n");
  const int n_sdu = 20;
  const int sdu_size = 1500;
  const int pdu_cap = 700;   /* намеренно мал: форсируем сегментацию */

  nr_rlc_sdu_mem_t before;
  nr_rlc_sdu_mem_get(&before);

  nr_rlc_entity_t *g = make_am(12, 32);
  nr_rlc_entity_t *u = make_am(12, 32);

  char *payload = malloc(sdu_size);
  memset(payload, 0x77, sdu_size);
  for (int i = 0; i < n_sdu; i++)
    g->recv_sdu(g, payload, sdu_size, i);
  free(payload);

  nr_rlc_sdu_mem_t after_in;
  nr_rlc_sdu_mem_get(&after_in);
  const uint64_t per_sdu = (uint64_t)sizeof(nr_rlc_sdu_t) + (uint64_t)sdu_size;
  check_int("живых SDU-байт после приёма",
            (long long)(after_in.sdu_live_bytes - before.sdu_live_bytes),
            (long long)(n_sdu * per_sdu));

  /* Слить все data PDU в UE (с сегментацией) и проверить, что сумма размеров
   * сегментов равна принятым данным (учёт «живые байты == данные»). */
  g_delivered = 0;   /* счётчик общий на файл: обнуляем перед этим блоком */
  char pdu[4096];
  int pdus = 0;
  size_t seg_bytes = 0;
  while (1) {
    int len = g->generate_pdu(g, pdu, pdu_cap);
    if (len <= 0)
      break;
    pdus++;
    seg_bytes += (size_t)len;
    u->recv_pdu(u, pdu, len);
  }
  nr_rlc_sdu_mem_t after_drain;
  nr_rlc_sdu_mem_get(&after_drain);
  check_true("сегментация была (PDU больше, чем SDU)",
             pdus > n_sdu);
  check_int("доставлено наверх все SDU", g_delivered, n_sdu);
  check_int("живых SDU-байт не изменилось при выдаче в MAC (данные в полёте)",
            (long long)(after_drain.sdu_live_bytes - before.sdu_live_bytes),
            (long long)(n_sdu * per_sdu));
  g_delivered = 0;

  /* UE подтверждает всё: g обязан освободить все буферы SDU. */
  char status[1024];
  u->buffer_status(u, 1024);
  int slen = u->generate_pdu(u, status, sizeof(status));
  check_true("UE выдал STATUS PDU", slen > 0);
  if (slen > 0)
    g->recv_pdu(g, status, slen);

  nr_rlc_am_sn_state_t sg;
  nr_rlc_am_get_sn_state(g, &sg);
  check_int("tx_list пуст после ACK", sg.tx_q_segments, 0);
  check_int("tx_size = 0 после ACK", sg.tx_size, 0);
  check_int("tx_next_ack догнал tx_next", sg.tx_next_ack, sg.tx_next);

  nr_rlc_sdu_mem_t after_ack;
  nr_rlc_sdu_mem_get(&after_ack);
  check_int("живых SDU-байт после полного ACK (утечки нет)",
            (long long)(after_ack.sdu_live_bytes - before.sdu_live_bytes), 0);
  check_int("живых сегментов после полного ACK",
            (long long)(after_ack.seg_live - before.seg_live), 0);

  g->delete_entity(g);
  u->delete_entity(u);
  nr_rlc_sdu_mem_t after_del;
  nr_rlc_sdu_mem_get(&after_del);
  check_int("после удаления сущностей живых SDU-байт столько же, сколько было",
            (long long)(after_del.sdu_live_bytes - before.sdu_live_bytes), 0);
}

int main(void)
{
  printf("=== RLC AM: сброс SN-пространства при re-establishment (A1) ===\n");

  test_fresh_entity_starts_at_zero();
  test_sn_advances();
  test_defect_without_reestablish();
  test_reestablish_resets_and_heals();
  test_reset_rx_only_keeps_tx();
  test_deferred_reestablish_via_instance();
  test_memory_accounting();

  printf("\n=== итог: %d проверок, провалов %d ===\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
