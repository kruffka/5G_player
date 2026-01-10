#ifndef __MODULATION_UE__H__
#define __MODULATION_UE__H__
#include "PHY/defs_nr_common.h"
#include "modulation_common.h"
#include "PHY/defs_nr_UE.h"

/** @addtogroup __MODULATION_UE__H__
 * @{
*/

int nr_slot_fep(PHY_VARS_NR_UE *ue,
                const NR_DL_FRAME_PARMS *frame_parms,
                unsigned int slot,
                unsigned int symbol,
                c16_t rxdataF[][frame_parms->samples_per_slot_wCP],
                enum nr_Link linktype,
                uint32_t sample_offset,
                c16_t **rxdata);


/** @}*/
#endif
