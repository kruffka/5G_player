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
  /* Слагаемые формул адаптации (мс), см. rlc_entity_conf_t:
   *   t_SP = clamp(status_prohibit_alpha * RTT, SP_min, SP_max)
   *   t_PR = clamp(RTT + t_SP + delta_pr_ms, PR_min, PR_max)
   *   t_RA = clamp(RTT + delta_ra_ms, RA_min, RA_max)
   * Планировочные/процессинговые слагаемые (T_proc/T_align/T_sched/T_grant) в
   * формулы не входят: их не знает ни UE, ни gNB — при измеренном RTT они уже в
   * самом замере, при эфемеридном их покрывает защитный интервал delta_*_ms.
   * В t_PR подставляется ПРИМЕНЁННЫЙ t_SP (после квантования/зажима), а не
   * сырая цель alpha*RTT; при t-StatusProhibit = infinity слагаемое = 0. */
  double delta_pr_ms;
  double delta_ra_ms;
  /* Источник RTT (rlc_rtt_source_t) и константа фидерного плеча (мс). */
  int    rtt_source;
  double rtt_offset_ms;
  double rtt_ewma_beta;
  /* --- Измерение RTT уровнем RLC (rtt_source == RLC_RTT_SRC_MEASURED) -----
   * Передатчик ставит poll (include_poll) и запоминает время и poll_sn; когда
   * приходит STATUS, подтверждающий этот SN, получаем замер сквозного цикла
   * «poll -> STATUS» (включая эфир, обработку, ожидание гранта и запрет
   * STATUS). Замеры сглаживаются EWMA (rtt_ewma_beta) — это и есть «линейная
   * адаптация по замеру». poll_rtt_pending=false => замера в полёте нет. */
  bool     poll_rtt_pending;
  uint64_t poll_rtt_tx_us;
  int      poll_rtt_sn;
  /* Независимая от rtt_source метка poll -> STATUS: по приходу STATUS,
   * подтверждающего polled SN, накапливается компонента acc_poll_status. */
  bool     poll_cyc_pending;
  uint64_t poll_cyc_tx_us;
  int      poll_cyc_sn;
  bool     rtt_meas_valid;
  double   rtt_meas_ms;
  uint32_t rtt_meas_samples;
  uint32_t rtt_meas_last_ms;
  /* Отбракованные замеры: sample < физического (эфемеридного) RTT — значит,
   * замер закрыл «чужой» STATUS, сгенерированный до прихода нашего poll'а
   * (например, запоздавший отчёт на предыдущий poll). Такие замеры не
   * применяются. */
  uint32_t rtt_meas_rejected;
  /* Время последнего принятого замера (us) и «срок годности» замера
   * (NR_RLC_AM_RTT_MEAS_TTL_MS): у «молчащей» сущности (нет данных -> нет
   * poll'ов) измерение стареет, и вместо него используется эфемеридный RTT. */
  uint64_t rtt_meas_last_t_us;
  /* Последний известный физический («эфемеридный») RTT, мс: обновляется в
   * nr_rlc_am_adapt_timers() каждый такт; используется как нижняя граница
   * валидности замеров и как значение-запасное при отсутствии свежих замеров. */
  double   rtt_phy_ms;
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
  /* STATUS PDU запрошен poll'ом (P=1) в принятом data PDU. Нужен, чтобы при
   * t-StatusProhibit = infinity (см. rlc_config.h) отвечать на poll, но не
   * отправлять «самостоятельные» отчёты: status_to_report() в этом режиме
   * смотрит только на этот флаг. */
  bool status_poll_triggered;
  /* Момент первого триггера STATUS, ещё не отправленного (0 = нет).
   * От него до фактической отправки STATUS PDU измеряется ожидание
   * запрета t-StatusProhibit (компонента acc_status_wait). */
  uint64_t status_trigger_us;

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

  /* --- Потолок TX-очереди (rlc_config.tx_queue_cap_bytes, 0 = выключен) -----
   * См. комментарий в rlc_config.h. tx_queue_cap_bytes == 0 => поведение
   * прежнее (queued-очередь ограничена только tx_maxsize).
   * tx_discarded_* — сколько SDU/байт отброшено «как самой старой» при
   * достижении потолка (аналог PDCP discard timer). Считается только при
   * включённом ключе и печатается в диагностике RLC_TX_DEBUG=1. */
  int      tx_queue_cap_bytes;
  uint64_t tx_discarded_pkts;
  uint64_t tx_discarded_bytes;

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

  /* --- Учёт незакрытых «дыр» (пропусков SN) в RX-окне сборки ---------------
   * hole_sn — устойчивый идентификатор дыры: голова несобранного окна
   * (entity->rx_next — первый SN, который ещё не собран целиком; он не
   * сдвигается, пока дыра не закроется). -1 = открытой дыры нет;
   * hole_retries — сколько истечений t-Reassembly подряд упёрлись в эту же
   * голову (то есть сколько раз NACK/STATUS был повторён впустую);
   * hole_start_us — момент, когда дыра была впервые замечена (для метрики
   * «сколько живёт дыра», t_reassembly_hole_open_ms). */
  int      hole_sn;
  uint32_t hole_retries;
  uint64_t hole_start_us;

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

/* --- Снимок SN-состояния AM-сущности (для тестов и аудита A1) --------------
 * Собирает всё, что должно быть СОГЛАСОВАНО с SN-пространством пира: номер
 * следующего нового SDU (tx_next), TX_Next_Ack, poll SN, RX-окно
 * (rx_next/rx_highest_status/rx_next_status_trigger/rx_next_highest), счётчики
 * poll'ов, таймеры и размеры очередей. Используется тестом
 * tests/test_rlc.c (re-establishment должен вернуть всё к началу SN-пространства
 * и очистить очереди) и диагностикой. Поведение не меняет. */
typedef struct {
  int tx_next;
  int tx_next_ack;
  int poll_sn;
  int pdu_without_poll;
  int byte_without_poll;
  int force_poll;
  int rx_next;
  int rx_highest_status;
  int rx_next_status_trigger;
  int rx_next_highest;
  uint64_t t_poll_retransmit_start;
  uint64_t t_reassembly_start;
  uint64_t t_status_prohibit_start;
  int tx_size;      /* учтённые байты SDU в очереди (см. entity->tx_size) */
  int tx_q_segments;/* число сегментов в списке tx_list */
  int wait_segments;
  int retx_segments;
  bool rlf_reported;
  uint32_t rlf_events;
} nr_rlc_am_sn_state_t;

/* Число ЖИВЫХ AM-сущностей в процессе (создано минус удалено). Нужно
 * диагностике RLC_TX_DEBUG=1: если живых сущностей заметно больше, чем
 * печатается за секунду, значит часть AM-сущностей больше не тикается
 * (осиротевшие контексты) и держит свои TX-очереди в памяти. На это число
 * опирается вывод «backlog vs утечка» в отчёте A2. */
extern uint64_t nr_rlc_am_alive_count;

/* true — снимок заполнен; false — entity == NULL или режим не AM. */
bool nr_rlc_am_get_sn_state(const nr_rlc_entity_t *entity,
                            nr_rlc_am_sn_state_t *out);

/* Включить/сменить потолок TX-очереди AM (байт). cap_bytes <= 0 — потолок
 * выключен (поведение как до правки). Ограничение действует на СУММУ
 * неподтверждённых байт SDU (тот же счётчик, что сверяется с tx_maxsize), а
 * отбрасываются только SDU, которым ещё не назначен SN (TS 38.322 §5.4). */
void nr_rlc_am_configure_tx_queue_cap(nr_rlc_entity_t *entity, int cap_bytes);

#endif /* _NR_RLC_ENTITY_AM_H_ */
