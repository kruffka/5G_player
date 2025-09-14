#ifndef _MAC_CONFIG_H_
#define _MAC_CONFIG_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct mac_config_s {
    uint32_t id;
    bool is_gNB;
    int numerology; // scs
    // union {

    // };
} mac_config_t;
#endif // _MAC_CONFIG_H_