#include "resource_grid_if.h"
#include "src/gui/grid/resource_grid.h"
#include "src/gui/waterfall/waterfall.h"
#include "src/gui/iq_const/iq_const.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef NR_RESOURCE_GRID_USE_VRB
void nr_grid_update(nr_mac_gnb_t *gNB, int frame, int slot) {
    
    NRResourceGrid* resource_grid = &NRResourceGrid::getInstance();
    if (!resource_grid || !sched_info) {
        return;
    }
    /* Сетка обновляется, только если GUI её отображает (см.
     * NRResourceGrid::setUpdateEnabled): headless-прогоны не платят за
     * ClearSlot/UpdateGrid каждый слот. */
    if (!resource_grid->updateEnabled())
        return;
    NR_COMMON_channels_t *cc = &gNB->common_channels[0];
    const int ul_future_slot = (frame * gNB->frame_structure.numb_slots_frame + slot) % gNB->vrb_map_UL_size;
    const int index = ul_future_slot * MAX_BWP_SIZE;
    resource_grid->UpdateGrid(frame, slot, ul_future_slot, cc->vrb_map[0], &cc->vrb_map_UL[0][index], 0);
}
#else // NR_RESOURCE_GRID_USE_VRB
void nr_grid_update(nr_mac_gnb_t *gNB, int frame, int slot) {
    
    NRResourceGrid* resource_grid = &NRResourceGrid::getInstance();
    if (!resource_grid) {
        return;
    }
    /* Сетка обновляется, только если GUI её отображает (см.
     * NRResourceGrid::setUpdateEnabled): headless-прогоны не платят за
     * ClearSlot/UpdateGrid каждый слот. */
    if (!resource_grid->updateEnabled())
        return;
    NRResourceGridData *data = &gNB->resourceGridData;
    NR_COMMON_channels_t *cc = &gNB->common_channels[0];
    const int ul_future_slot = (frame * gNB->frame_structure.numb_slots_frame + slot) % gNB->vrb_map_UL_size;
    resource_grid->UpdateGrid(frame, slot, ul_future_slot, 0, data);
}
#endif // NR_RESOURCE_GRID_USE_VRB
void nr_waterfall_setup(int sym_size, int antennas_tx, int symbols_per_tti, int samples_per_frame_woCP, int slots_per_frame) {
    NRWaterfallVisualizer* waterfall = &NRWaterfallVisualizer ::getInstance();
    if (waterfall) {
        waterfall->setup(sym_size, antennas_tx, symbols_per_tti, samples_per_frame_woCP, slots_per_frame);
    }
}

void updateDataF_display(c16_t* txdataF, int samples_per_slot_wCP, int prod, int beam, int antenna, int offset) {
    NRWaterfallVisualizer* waterfall = &NRWaterfallVisualizer ::getInstance();
    if (!waterfall || !txdataF) {
        return;
    }
    waterfall->SetTRxData(txdataF, samples_per_slot_wCP, prod, beam, antenna, offset);
    
    NRConstellationDisplay* constellation = &NRConstellationDisplay ::getInstance();
    if (!constellation || !txdataF) {
        return;
    }
    constellation->UpdateData(txdataF, samples_per_slot_wCP, prod, beam, antenna, offset);}

#ifdef __cplusplus
}
#endif