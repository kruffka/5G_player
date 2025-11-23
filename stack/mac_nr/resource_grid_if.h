#ifndef NR_GRID_INTERFACE_H
#define NR_GRID_INTERFACE_H

#include "stack/mac_nr/NR_PHY_INTERFACE/NR_IF_Module.h"

#ifdef __cplusplus
extern "C" {
#endif

void nr_grid_update(NR_Sched_Rsp_t *sched_info, int frame, int slot);

#ifdef __cplusplus
}
#endif

#endif