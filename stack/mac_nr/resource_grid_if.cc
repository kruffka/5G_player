#include "resource_grid_if.h"
#include "src/gui/NRResourceGrid.h"
#include "src/gui/waterfall.h"
#include "src/gui/iq_const.h"

#ifdef __cplusplus
extern "C" {
#endif

void nr_grid_update(NR_Sched_Rsp_t *sched_info, int frame, int slot) {
    
    NRResourceGrid* resource_grid = &NRResourceGrid::getInstance();
    if (!resource_grid || !sched_info) {
        return;
    }
    
    resource_grid->ClearSlot(slot);

    nfapi_nr_dl_tti_request_body_t *dl_tti_req = &sched_info->DL_req.dl_tti_request_body;
    for (int pdu = 0; pdu < dl_tti_req->nPDUs; pdu++) {
        
        switch (dl_tti_req->dl_tti_pdu_list[pdu].PDUType) {
            case NFAPI_NR_DL_TTI_PDCCH_PDU_TYPE: {
                nfapi_nr_dl_tti_pdcch_pdu_rel15_t *pdcch_pdu = &dl_tti_req->dl_tti_pdu_list[pdu].pdcch_pdu.pdcch_pdu_rel15;
                for (int d = 0; d < pdcch_pdu->numDlDci; d++) {
                    // TODO.. rb start from agg lvl and cce idx
                    resource_grid->AllocatePDCCH(pdcch_pdu->dci_pdu[d].RNTI, slot, pdcch_pdu->BWPStart, pdcch_pdu->StartSymbolIndex, pdcch_pdu->StartSymbolIndex + pdcch_pdu->DurationSymbols - 1);
                }
                break;
            }
            case NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE: {
                nfapi_nr_dl_tti_pdsch_pdu_rel15_t *pdsch_pdu = &dl_tti_req->dl_tti_pdu_list[pdu].pdsch_pdu.pdsch_pdu_rel15;
                resource_grid->AllocatePDSCH(pdsch_pdu->rnti, slot, pdsch_pdu->BWPStart + pdsch_pdu->rbStart, pdsch_pdu->BWPStart + pdsch_pdu->rbStart + pdsch_pdu->rbSize, pdsch_pdu->StartSymbolIndex, pdsch_pdu->StartSymbolIndex + pdsch_pdu->NrOfSymbols - 1);
                break;
            }
            case NFAPI_NR_DL_TTI_SSB_PDU_TYPE: {
                nfapi_nr_dl_tti_ssb_pdu_rel15_t *ssb_pdu = &dl_tti_req->dl_tti_pdu_list[pdu].ssb_pdu.ssb_pdu_rel15;
                resource_grid->AllocateSSB(slot, 0, 4);

                break;
            }
            default:
                break;
        }
    }
}

void nr_waterfall_setup(int sym_size, int antennas_tx, int symbols_per_tti, int samples_per_frame_woCP, int slots_per_frame) {
    NRWaterfallVisualizer* waterfall = &NRWaterfallVisualizer ::getInstance();
    if (waterfall) {
        waterfall->setup(sym_size, antennas_tx, symbols_per_tti, samples_per_frame_woCP, slots_per_frame);
    }
}

void nr_constellation_update(c16_t* txdataF, int samples_per_slot_wCP, int beam, int antenna, int offset) {
    NRConstellationDisplay* constellation = &NRConstellationDisplay ::getInstance();
    if (!constellation || !txdataF) {
        return;
    }
    constellation->UpdateData(txdataF, samples_per_slot_wCP, beam, antenna, offset);
}

void nr_waterfall_update(c16_t* txdataF, int samples_per_slot_wCP, int prod, int beam, int antenna, int offset) {
    NRWaterfallVisualizer* waterfall = &NRWaterfallVisualizer ::getInstance();
    if (!waterfall || !txdataF) {
        return;
    }
    waterfall->SetTRxData(txdataF, samples_per_slot_wCP, prod, beam, antenna, offset);
    
    nr_constellation_update(txdataF, samples_per_slot_wCP, beam, antenna, offset);
}

#ifdef __cplusplus
}
#endif