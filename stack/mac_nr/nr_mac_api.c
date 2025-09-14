#include "nr_mac_api.h"
#include "log.h"
#include "stack/mac_nr/NR_MAC_UE/mac_proto.h"

nr_mac_t *new_nr_mac_entity(mac_config_t *mac_cfg) {

  nr_mac_t *mac = calloc(1, sizeof(nr_mac_t));
  if (mac == NULL) {
    LOG_E(MAC, "Error calloc mac ue\n");
    return NULL;
  }

  mac->id = mac_cfg->id;
  nr_ue_init_mac(mac);
  mac->mac_inst.numerology = mac_cfg->numerology;
  int ret = pthread_mutex_init(&mac->mac_inst.if_mutex, NULL);
  AssertFatal(ret == 0, "Mutex init failed\n");
  nr_ue_mac_default_configs(mac);
  ue_init_config_request(mac, mac_cfg->numerology);

  return mac;
}