#ifndef _NR_MAC_UE_ENTITY_H_
#define _NR_MAC_UE_ENTITY_H_

#include "stack/mac_nr/NR_MAC_UE/mac_defs.h"

typedef struct nr_mac_ue_s {
    int id;

    NR_SSB_meas_t ssb_measurements;
    uint8_t mib_ssb;
    uint16_t physCellId;
    uint32_t mib_additional_bits;
    int ssb_start_subcarrier;
    frequency_range_t frequency_range;
    int dmrs_TypeA_Position;

    NR_UE_L2_STATE_t state;

    NR_MIB_t *mib;

    int mib_frame;
    uint8_t ssb_subcarrier_offset;


    pthread_mutex_t dl_if;
    pthread_mutex_t ul_if;

} nr_mac_ue_t;

#endif // _NR_MAC_UE_ENTITY_H_