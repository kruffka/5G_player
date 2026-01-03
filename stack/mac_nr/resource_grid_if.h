#ifndef NR_GRID_INTERFACE_H
#define NR_GRID_INTERFACE_H

#include "stack/mac_nr/NR_PHY_INTERFACE/NR_IF_Module.h"
#include "stack/phy_nr/PHY/TOOLS/tools_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

void nr_grid_update(NR_Sched_Rsp_t *sched_info, int frame, int slot);

void nr_waterfall_update(c16_t*** txdataF, 
          int nb_antennas, int ofdm_symbol_size, 
          int symbols_per_tti, int current_slot_index);

#ifdef __cplusplus
}
#endif

#endif