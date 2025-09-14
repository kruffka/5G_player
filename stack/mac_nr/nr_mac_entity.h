#ifndef _NR_MAC_ENTITY_H_
#define _NR_MAC_ENTITY_H_

#include "stack/mac_nr/NR_MAC_UE/mac_defs.h"

typedef struct nr_mac_s {
    int id;
    NR_UE_MAC_INST_t mac_inst;
    
} nr_mac_t;


#endif // _NR_MAC_ENTITY_H_