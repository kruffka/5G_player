#ifndef _NR_RLC_API_H_
#define _NR_RLC_API_H_

#include <stdbool.h>
#include "nr_rlc_entity.h"
#include "rlc_config.h"
#include "platform_types.h"

//-----------------------------------------------------------------------------
// RLC TYPES
//-----------------------------------------------------------------------------
typedef unsigned int mui_t;
typedef unsigned int confirm_t;
typedef unsigned int rlc_tx_status_t;
typedef int16_t rlc_sn_t;
typedef uint16_t rlc_usn_t;
typedef int32_t rlc_buffer_occupancy_t;
typedef signed int rlc_op_status_t;

typedef struct {
  rlc_buffer_occupancy_t bytes_in_buffer; /*!< \brief Bytes buffered in RLC protocol instance. */
  rlc_buffer_occupancy_t pdus_in_buffer; /*!< \brief Number of PDUs buffered in RLC protocol instance (OBSOLETE). */
  uint32_t head_sdu_creation_time; /*!< \brief Head SDU creation time. */
  int32_t head_sdu_remaining_size_to_send; /*!< \brief remaining size of sdu: could be the total size or the remaining size of
                                                 already segmented sdu */
  bool head_sdu_is_segmented; /*!< \brief 0 if head SDU has not been segmented, 1 if already segmented */
} mac_rlc_status_resp_t;

size_t rlc_tx_tick(void *, void *, size_t);
void rlc_rx_tick(void *, void *, size_t);

void rlc_sdu_arrival_tick(nr_rlc_t *rlc);

/* Пере-сидировать детерминированный генератор трафика всех сущностей инстанса
 * (SRB+DRB). Используется для gNB-side per-UE RLC-инстансов, которые создаются
 * из общего rlc_config: каждому UE передаётся свой seed, иначе поток пакетов
 * у всех UE был бы одинаковым. UE-side инстанс сидируется из rlc_config->seed
 * (который парсер берёт из channel_model.seed). */
void nr_rlc_set_traffic_seed(nr_rlc_t *rlc, uint32_t seed);

/* Адаптация таймеров всех AM-сущностей инстанса RLC к текущему RTT (мс).
 * Трогает только сущности с включённой динамикой (dynamic_timers); сама
 * сущность ограничивает обновления периодом 1 с и применяет гистерезис. */
void nr_rlc_adapt_am_timers(nr_rlc_t *rlc, double rtt_ms);
/* Сброс защёлки rlf_reported (re-arm RLF-отчётов) у всех AM-сущностей. */
void nr_rlc_reset_rlf_reported(nr_rlc_t *rlc);
/* Re-establish всех AM-сущностей инстанса (TX/RX state → SN с 0). Вызывается
 * UE-стороной при RLF, чтобы синхронизироваться с новым инстансом RLC на gNB.
 * ВНИМАНИЕ: освобождает TX-списки — нельзя вызывать, пока MAC держит указатели
 * на SDU (см. nr_rlc_am_reset_rx — безопасный вариант только для RX) и нельзя
 * вызывать ИЗ обработчика max_retx_reached (он работает внутри обхода
 * wait_list/retransmit_list). Для RLF-пути используйте
 * nr_rlc_request_reestablish_all() — она откладывает сброс до безопасной точки. */
void nr_rlc_reestablish_all(nr_rlc_t *rlc);
/* Сбросить только RX-состояние всех AM-сущностей (безопасно в работе). */
void nr_rlc_reset_rx_all(nr_rlc_t *rlc);
/* Отложенный (безопасный) re-establishment: только взводит флаг, а сам сброс
 * выполняется в начале следующего RLC-тика (rlc_sdu_arrival_tick), то есть вне
 * RLC-колбэков и вне выдачи данных в MAC. Это правильная точка для RLF:
 * обработчик max_retx_reached работает внутри обхода списков RLC, поэтому
 * немедленный сброс даёт use-after-free. Зачем сбрасывать TX вместе с RX: gNB
 * создаёт новую AM-сущность с SN 0, поэтому UE обязан начать нумерацию с 0 в
 * ОБЕ стороны, иначе (а) SN 0 от gNB отбрасывается как out-of-window, (б) UL-SDU
 * UE не попадают в RX-окно gNB (дефект A1: «расхождение по нулевому SN»). */
void nr_rlc_request_reestablish_all(nr_rlc_t *rlc);

nr_rlc_t *new_nr_rlc_entity(rlc_config_t *rlc_cfg);

void print_nr_rlc_entity_stats(const char* title, const nr_rlc_statistics_t* stats);
mac_rlc_status_resp_t nr_mac_rlc_status_ind(nr_rlc_t *ue, const uint32_t frame, const unsigned int channel_idP);
bool nr_rlc_activate_srb0(nr_rlc_t *rlc,
                          int ue_id,
                          void (*send_initial_ul_rrc_message)(int ue_id, const uint8_t *sdu, int32_t sdu_len, void *data));
void nr_mac_rlc_data_ind(nr_rlc_t *rlc,
                         const logical_chan_id_t channel_idP,
                         char *buffer_pP,
                         const tb_size_t tb_sizeP);

int nr_mac_rlc_data_req(nr_rlc_t *rlc,
                        const logical_chan_id_t channel_idP,
                        const int id,
                        const int tb_sizeP,
                        char *buffer_pP);
void nr_rlc_srb_recv_sdu(nr_rlc_t *rlc, const int ue_id, const logical_chan_id_t channel_id, unsigned char *buf, int size);
#endif // _NR_RLC_API_H_