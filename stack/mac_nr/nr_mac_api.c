#include "nr_mac_api.h"
#include "log.h"
#include "stack/mac_nr/NR_MAC_UE/mac_proto.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_mac_gNB.h"
#include "src/gnb/gnb_api.h"

nr_mac_ue_t *new_nr_ue_mac_entity(gnb_mac_config_t *mac_cfg) {

  nr_mac_ue_t *mac = calloc(1, sizeof(nr_mac_ue_t));
  if (mac == NULL) {
    LOG_E(MAC, "Error calloc mac ue\n");
    return NULL;
  }

  // mac->id = mac_cfg->id;
  // nr_ue_init_mac(&mac->mac_inst);
  // mac->mac_inst.numerology = mac_cfg->numerology;
  // int ret = pthread_mutex_init(&mac->mac_inst.if_mutex, NULL);
  // AssertFatal(ret == 0, "Mutex init failed\n");
  // nr_ue_mac_default_configs(mac);
  // ue_init_config_request(mac, mac_cfg->numerology);

  return mac;
}

nr_mac_gnb_t *new_nr_gnb_mac_entity(gnb_mac_config_t *mac_cfg) {

  nr_mac_gnb_t *mac = calloc(1, sizeof(nr_mac_gnb_t));


  return mac;
}

void mac_ue_rx_tick(void *arg, void *data_in, size_t size_in) {
  LOG_I(MAC_UE, "rx tick\n");

}

size_t mac_ue_tx_tick(void *arg, void *data_out, size_t size_out) {
  LOG_I(MAC_UE, "tx tick\n");

  return 0;
}

void mac_gnb_rx_tick(void *arg, void *data_in, size_t size_in) {
  LOG_I(MAC_gNB, "rx tick\n");

}

size_t mac_gnb_tx_tick(void *arg, void *data_out, size_t size_out) {

  // где-то тут будет scheduler()?
  LOG_I(MAC_gNB, "tx tick\n");

  gNB_MAC_INST *gNB = (gNB_MAC_INST *)arg;
  NR_Sched_Rsp_t sched_info = {}; // sched response (todo maybe take from pool)
  gNB_dlsch_scheduler(gNB, 0, 0, &sched_info);

  return 0;
}