#ifndef _NR_MAC_GNB_ENTITY_H_
#define _NR_MAC_GNB_ENTITY_H_

#include "NR_MAC_gNB/nr_mac_gNB.h"
typedef struct nr_mac_gnb_s {
    int id;

    pthread_mutex_t sched_lock;

    NR_COMMON_channels_t common_channels[MAX_NUM_CCs];
    NR_Type0_PDCCH_CSS_config_t type0_PDCCH_CSS_config[64];
    NR_beam_info_t beam_info;
    frame_structure_t frame_structure;
    /// Subcarrier Offset
    int ssb_SubcarrierOffset;
    int ssb_OffsetPointA;

} nr_mac_gnb_t;




#endif // _NR_MAC_GNB_ENTITY_H_