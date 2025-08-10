#ifndef _NR_RLC_API_H_
#define _NR_RLC_API_H_

#include "rlc_config.h"
#include "nr_rlc_entity.h"


size_t rlc_tx_tick(void *, void *, size_t);
void rlc_rx_tick(void *, void *, size_t);

nr_rlc_t *new_nr_rlc_entity(rlc_config_t *rlc_cfg);

void print_nr_rlc_entity_stats(const char* title, const nr_rlc_statistics_t* stats);

#endif // _NR_RLC_API_H_