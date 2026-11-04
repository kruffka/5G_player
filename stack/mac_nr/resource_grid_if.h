#ifndef NR_GRID_INTERFACE_H
#define NR_GRID_INTERFACE_H

#include "stack/mac_nr/NR_PHY_INTERFACE/NR_IF_Module.h"
#include "stack/phy_nr/PHY/TOOLS/tools_defs.h"
#include "stack/mac_nr/nr_mac_gnb_entity.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef NR_RESOURCE_GRID_USE_VRB
void nr_grid_update(nr_mac_gnb_t *gNB, NR_Sched_Rsp_t *sched_info, int frame, int slot);
#else // NR_RESOURCE_GRID_USE_VRB
void nr_grid_update(nr_mac_gnb_t *gNB, int frame, int slot);
#endif // NR_RESOURCE_GRID_USE_VRB
/* Снапшот последней аллокации сетки для не-GUI потребителей (web/API):
 * копия NRResourceGridData под мьютексом, заполняется в nr_grid_update при
 * включённом capture (или когда GUI-сетка обновляется). */
void nr_grid_capture(int on);
int  nr_grid_snapshot_get(NRResourceGridData *out);
void updateDataF_display(c16_t* txdataF, int samples_per_slot_wCP, int prod, int beam, int antenna, int offset);

void nr_waterfall_setup(int sym_size, int antennas_tx, int symbols_per_tti, int samples_per_frame_woCP, int slots_per_frame);
#ifdef __cplusplus
}
#endif

#endif