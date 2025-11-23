#ifndef _NR_MAC_API_H_
#define _NR_MAC_API_H_

#include "stack/mac_nr/mac_config.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"
#include "stack/mac_nr/nr_mac_ue_entity.h"

nr_mac_ue_t *new_nr_ue_mac_entity(ue_mac_config_t *mac_cfg);
nr_mac_gnb_t *new_nr_gnb_mac_entity(gnb_mac_config_t *mac_cfg);

void mac_ue_rx_tick(nr_mac_ue_t *mac, NR_Sched_Rsp_t *sched_resp);
size_t mac_ue_tx_tick(void *arg, void *data_out, size_t size_out);
void mac_gnb_rx_tick(void *arg, void *data_in, size_t size_in);
void mac_gnb_tx_tick(nr_mac_gnb_t *gNB, NR_Sched_Rsp_t *sched_info);

#endif // _NR_MAC_API_H_