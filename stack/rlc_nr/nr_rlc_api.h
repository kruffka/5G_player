#ifndef _NR_RLC_API_H_
#define _NR_RLC_API_H_

#include <stdbool.h>
#include "nr_rlc_entity.h"
#include "rlc_config.h"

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

nr_rlc_t *new_nr_rlc_entity(rlc_config_t *rlc_cfg);

void print_nr_rlc_entity_stats(const char* title, const nr_rlc_statistics_t* stats);
mac_rlc_status_resp_t nr_mac_rlc_status_ind(nr_rlc_t *ue, const uint32_t frame, const unsigned int channel_idP);
bool nr_rlc_activate_srb0(int ue_id,
                          void *data,
                          void (*send_initial_ul_rrc_message)(int ue_id, const uint8_t *sdu, int32_t sdu_len, void *data));

#endif // _NR_RLC_API_H_