/*
 * Licensed to the OpenAirInterface (OAI) Software Alliance under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.
 * The OpenAirInterface Software Alliance licenses this file to You under
 * the OAI Public License, Version 1.0  (the "License"); you may not use this file
 * except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.openairinterface.org/?page_id=698
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *-------------------------------------------------------------------------------
 * For more information about the OpenAirInterface (OAI) Software Alliance:
 *      contact@openairinterface.org
 */

#include "PHY/defs_nr_UE.h"
#include "PHY/CODING/nrPolar_tools/nr_polar_psbch_defs.h"
#include "PHY/CODING/nrPolar_tools/nr_polar_defs.h"
#include "log.h"
#include "PHY/NR_UE_TRANSPORT/nr_transport_proto_ue.h"
#include "PHY/TOOLS/phy_scope_interface.h"

// #define DEBUG_PSBCH

static void nr_psbch_extract(uint32_t rxdataF_sz,
                             c16_t rxdataF[][rxdataF_sz],
                             int estimateSz,
                             struct complex16 dl_ch_estimates[][estimateSz],
                             struct complex16 rxdataF_ext[][SL_NR_NUM_PSBCH_DATA_RE_IN_ONE_SYMBOL],
                             struct complex16 dl_ch_estimates_ext[][SL_NR_NUM_PSBCH_DATA_RE_IN_ONE_SYMBOL],
                             uint32_t symbol,
                             NR_DL_FRAME_PARMS *frame_params)
{
  uint16_t rb;
  uint8_t i, j, aarx;
  struct complex16 *dl_ch0, *dl_ch0_ext, *rxF, *rxF_ext;
  const uint8_t nb_rb = SL_NR_NUM_PSBCH_RBS_IN_ONE_SYMBOL;

  AssertFatal((symbol == 0 || symbol >= 5), "SIDELINK: PSBCH DMRS not contained in symbol %d \n", symbol);

  for (aarx = 0; aarx < frame_params->nb_antennas_rx; aarx++) {
    unsigned int rx_offset = frame_params->first_carrier_offset + frame_params->ssb_start_subcarrier;
    rx_offset = rx_offset % frame_params->ofdm_symbol_size;

    rxF = &rxdataF[aarx][symbol * frame_params->ofdm_symbol_size];
    rxF_ext = &rxdataF_ext[aarx][0];

    dl_ch0 = &dl_ch_estimates[aarx][symbol * frame_params->ofdm_symbol_size];
    dl_ch0_ext = &dl_ch_estimates_ext[aarx][0];

#ifdef DEBUG_PSBCH
    LOG_I(PHY, "extract_rbs: rx_offset=%d, symbol %u\n", (rx_offset + (symbol * frame_params->ofdm_symbol_size)), symbol);
#endif

    for (rb = 0; rb < nb_rb; rb++) {
      j = 0;

      for (i = 0; i < NR_NB_SC_PER_RB; i++) {
        if (i % 4 != 0) {
          rxF_ext[j] = rxF[rx_offset];
          dl_ch0_ext[j] = dl_ch0[i];

#ifdef DEBUG_PSBCH

          LOG_I(PHY,
                "rxF ext[%d] = (%d,%d) rxF [%u]= (%d,%d)\n",
                (9 * rb) + j,
                rxF_ext[j].r,
                rxF_ext[j].i,
                rx_offset,
                rxF[rx_offset].r,
                rxF[rx_offset].i);
          LOG_I(PHY,
                "dl ch0 ext[%d] = (%d,%d)  dl_ch0 [%d]= (%d,%d)\n",
                (9 * rb) + j,
                dl_ch0_ext[j].r,
                dl_ch0_ext[j].i,
                i,
                dl_ch0[i].r,
                dl_ch0[i].i);
#endif
          j++;
        }
        rx_offset = (rx_offset + 1) % (frame_params->ofdm_symbol_size);
      }

      rxF_ext += SL_NR_NUM_PSBCH_DATA_RE_IN_ONE_RB;
      dl_ch0_ext += SL_NR_NUM_PSBCH_DATA_RE_IN_ONE_RB;
      dl_ch0 += NR_NB_SC_PER_RB;
    }

#ifdef DEBUG_PSBCH
    char filename[40], varname[25];
    sprintf(filename, "psbch_dlch_sym_%d.m", symbol);
    sprintf(varname, "psbch_dlch%d.m", symbol);
    LOG_M(filename, varname, (void *)dl_ch0, frame_params->ofdm_symbol_size, 1, 1);
    sprintf(filename, "psbch_dlchext_sym_%d.m", symbol);
    sprintf(varname, "psbch_dlchext%d.m", symbol);
    LOG_M(filename, varname, (void *)&dl_ch_estimates_ext[0][0], SL_NR_NUM_PSBCH_DATA_RE_IN_ONE_SYMBOL, 1, 1);
#endif
  }

  return;
}
