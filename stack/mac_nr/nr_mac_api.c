#include "nr_mac_api.h"
#include "log.h"

nr_mac_t *new_nr_mac_entity(mac_config_t *mac_cfg) {

  nr_mac_t *mac = calloc(1, sizeof(nr_mac_t));
  if (mac == NULL) {
    LOG_E(MAC, "Error calloc mac ue\n");
    return NULL;
  }

  return mac;
}