#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include "ue_api.h"
#include "stack/mac_nr/nr_rrc_ue_defs.h"
#include "stack/mac_nr/NR_MAC_UE/mac_proto.h" /* nr_ue_rlc_rlf, nr_ue_declare_rlf */
#include "stack/rrc_nr/rrc.h"
#include "sim/ntn_channel.h"

void nr_ue_app_deinit(nr_ue_t *ue) {
    if (ue) {
        free(ue->stack.rlc);
        free(ue->stack.mac);
        free(ue->stack.phy);
    }
    free(ue);
}

/* Стартовые BLER DL/UL по channel_model UE. Вынесено из ue_app_init: та же
 * пара нужна gNB-процессу в split-режиме, чтобы инициализировать
 * model->ue_dl_bler/ue_ul_bler теми же значениями (DESIGN_zmq_split.md §4).
 * Без логов — логирует вызывающий.
 * Приоритет: bler_dl/ul > mcs_dl/ul > default (MCS 0), BLER = f(SINR, MCS);
 * MCS 0 = стартовый MCS планировщика (dl/ul_min_mcs): до первого назначения
 * MCS модель считает BLER по самому устойчивому MCS, а не по MCS-независимой
 * LUT (SINR_50=8 дБ, при откалиброванном ~1 дБ SINR на краю зоны она давала
 * BLER=0.99 и блокировала подключение). */
void nr_ue_channel_bler_init(const nr_ue_config_t *ue_cfg, double *out_dl_bler,
                             double *out_ul_bler) {
    const nr_channel_model_cfg_t *cm = &ue_cfg->channel_model;

    /* BLER DL: приоритет bler_dl > mcs_dl > default (MCS 0). */
    if (cm->has_bler_dl) {
        *out_dl_bler = cm->bler_dl;
    } else {
        const int mcs = cm->mcs_dl >= 0 ? cm->mcs_dl : 0;
        *out_dl_bler = nr_channel_bler_fast_mcs(cm->sinr_dl_db, mcs, true);
    }

    /* BLER UL: приоритет bler_ul > mcs_ul > default (MCS 0). */
    if (cm->has_bler_ul) {
        *out_ul_bler = cm->bler_ul;
    } else {
        const int mcs = cm->mcs_ul >= 0 ? cm->mcs_ul : 0;
        *out_ul_bler = nr_channel_bler_fast_mcs(cm->sinr_ul_db, mcs, true);
    }
}

nr_ue_t *nr_ue_app_init(nr_ue_config_t *ue_cfg) {

    // init l1/l2
    nr_ue_t *ue = calloc(1, sizeof(nr_ue_t));
    if (ue == NULL) {
        LOG_E(UE_APP, "Error calloc NR UE vars\n");
        goto exit;
    }
    ue->ue_id = ue_cfg->ue_id;
    ue->cell_id = ue_cfg->cell_id;

    // rlc
    if (ue_cfg->rlc) {
        LOG_D(UE_APP, "RLC enabled\n");

        ue->stack.rlc = new_nr_rlc_entity(ue_cfg->rlc);
        if (ue->stack.rlc == NULL) {
            LOG_E(UE_APP, "Error calloc RLC vars\n");
            goto exit;
        }
        /* Воспроизводимый генератор трафика: seed из конфига (parser берёт его
         * из channel_model.seed), иначе — из ue_id. */
        nr_rlc_set_traffic_seed(ue->stack.rlc,
                                ue_cfg->rlc->seed
                                    ? ue_cfg->rlc->seed
                                    : (0x5eed0000u + (uint32_t)ue_cfg->ue_id));
        // nr_rlc_activate_srb0(ue->stack.rlc, ue_cfg->ue_id, NULL);

        ue->stack.rlc->stack_p = &ue->stack;
        ue->stack.rlc->srb0_recv_func = nr_rrc_ue_decode_ccch;
    }

    // mac
    if (ue_cfg->mac) {
        ue->stack.rrc = calloc(1, sizeof(nr_rrc_ue_t));
        ue->stack.rrc->fiveG_S_TMSI = UINT64_MAX;
        LOG_I(UE_APP, "MAC enabled\n");
        ue_cfg->mac->id = ue_cfg->ue_id;
        ue->stack.mac = new_nr_ue_mac_entity(ue_cfg->mac);
        if (ue->stack.mac == NULL) {
            LOG_E(UE_APP, "Error calloc MAC vars\n");
            goto exit;
        }
        ue->stack.mac->stack_p = &ue->stack;
        ue->stack.mac->rlc_inst = ue->stack.rlc;
        ue->stack.rrc->stack_p = &ue->stack;
        ue->slots_per_frame = (1 << ue_cfg->mac->numerology) * NR_NUMBER_OF_SUBFRAMES_PER_FRAME;

        /* UE-side RLF handler: когда собственная RLC-инстанция UE исчерпает
         * ретрансмиссии (маленькие RLC таймеры / потеря линка), UE объявляет
         * RLF и пере-регистрируется вместо того, чтобы вечно висеть в
         * UE_CONNECTED. Зеркально gNB-стороне (nr_mac_gnb_rlc_rlf). */
        if (ue->stack.rlc)
            ue->stack.rlc->rlf_handler = nr_ue_rlc_rlf;

        /* mac2mac TB/slot loss simulation: BLER init (статика/начало для
         * динамики) + сидирование персистентных RNG на UE.
         * BLER = f(SINR, MCS): приоритет bler_dl > mcs_dl > default(MCS 0). */
        {
            nr_channel_model_cfg_t *cm = &ue_cfg->channel_model;

            double dl_bler, ul_bler;
            nr_ue_channel_bler_init(ue_cfg, &dl_bler, &ul_bler);

            ue->stack.mac->dl_bler = dl_bler;
            ue->stack.mac->ul_bler = ul_bler;
            drop_rng_seed(&ue->stack.mac->dl_drop_rng, cm->seed);
            drop_rng_seed(&ue->stack.mac->ul_drop_rng, cm->seed + 1);
            LOG_I(UE_APP, "UE %d channel_model: %s dl_bler=%.4f (sinr=%.1fdB MCS=%d) "
                  "ul_bler=%.4f (sinr=%.1fdB MCS=%d) seed=%u\n",
                  ue_cfg->ue_id, cm->is_static ? "static" : "dynamic",
                  dl_bler, cm->sinr_dl_db, cm->mcs_dl,
                  ul_bler, cm->sinr_ul_db, cm->mcs_ul, cm->seed);
        }
    }

    // phy
    if (ue_cfg->phy) {
        LOG_I(UE_APP, "PHY enabled\n");

        ue_cfg->phy->downlink_frequency = ue_cfg->mac->dl_CarrierFreq;
        ue_cfg->phy->uplink_frequency = ue_cfg->phy->downlink_frequency;
        ue_cfg->phy->nr_band = 512;
        ue_cfg->phy->ofdm_offset_divisor = UINT_MAX; //UINT_MAX;
        ue_cfg->phy->numerology = ue_cfg->mac->numerology;
        ue_cfg->phy->nb_antennas_rx = 1;
        ue_cfg->phy->nb_antennas_tx = 1;
        ue_cfg->phy->N_RB_DL = ue_cfg->mac->N_RB_DL;
        ue_cfg->phy->ssb_start_subcarrier = ue->stack.mac->ssb_start_subcarrier;
        ue_cfg->phy->max_ldpc_iterations = 8;
        ue_cfg->phy->cont_fo_comp = 0;
        ue->stack.phy = new_nr_ue_phy_entity(ue_cfg->phy);
        if (ue->stack.phy == NULL) {
            LOG_E(UE_APP, "Error calloc PHY vars\n");
            goto exit;
        }
        ue->stack.phy->stack_p = &ue->stack;
        ue->slots_per_frame = ue->stack.phy->frame_parms.slots_per_frame;
    }
    return ue;

exit:
    nr_ue_app_deinit(ue);
    return NULL;

}



void ue_rx_tick(void *arg, void *data_in) {

    nr_ue_t *UE = (nr_ue_t *)arg;

    // phy
    if (UE->stack.phy) {
        phy_ue_rx_tick(UE->stack.phy, data_in, UE->frame_rx, UE->slot_rx);
    } else if (UE->stack.mac) {
        mac_ue_rx_tick(UE->stack.mac, (NR_Sched_Rsp_t *)data_in);
    }

    // rlc

    UE->slot_rx = (UE->slot_rx + 1) % UE->slots_per_frame;
    if (UE->slot_rx == 0) {
        UE->frame_rx = (UE->frame_rx + 1) % 1024;
    }
}

void ue_tx_tick(void *arg, void *data_out) {

    nr_ue_t *UE = (nr_ue_t *)arg;

    // rlc
    if (UE->stack.rlc) {
        rlc_sdu_arrival_tick(UE->stack.rlc);
    }

    // phy
    if (UE->stack.phy) {
        phy_ue_tx_tick(UE->stack.phy, data_out, UE->frame_tx, UE->slot_tx);
    } else if (UE->stack.mac) {
        // mac
        mac_ue_tx_tick(UE->stack.mac, data_out);
    }
 }