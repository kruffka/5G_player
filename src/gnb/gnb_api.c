#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "gnb_api.h"
#include "stack/mac_nr/NR_MAC_gNB/mac_proto.h"
#include "stack/mac_nr/NR_MAC_gNB/cell_hop_ul_gate.h"
#include "stack/mac_nr/NR_MAC_gNB/mac_config.h"
#include "stack/rrc_nr/rrc.h"
#include "sim/orbital_math.h"

void nr_gnb_app_deinit(nr_gnb_t *gnb) {
    if (gnb) {
        free(gnb->stack.rlc);
        free(gnb->stack.mac);
        free(gnb->stack.phy);
    }
    free(gnb);
}

nr_gnb_t *nr_gnb_app_init(nr_gNB_config_t *gnb_cfg) {

    // init l1/l2
    nr_gnb_t *gnb = calloc(1, sizeof(nr_gnb_t));
    if (gnb == NULL) {
        LOG_E(gNB_APP, "Error calloc NR gNB vars\n");
        goto exit;
    }
    gnb->gNB_id = gnb_cfg->gNB_id;
    gnb->cell_id = gnb_cfg->cell_id;

    // rlc
    if (gnb_cfg->rlc) {
        LOG_D(gNB_APP, "RLC enabled\n");

        gnb->stack.rlc = new_nr_rlc_entity(gnb_cfg->rlc);
        if (gnb->stack.rlc == NULL) {
            LOG_E(gNB_APP, "Error calloc RLC vars\n");
            goto exit;
        }
        gnb->stack.rlc->stack_p = &gnb->stack;
        gnb->stack.gnb_cfg = gnb_cfg;
    }

    // mac
    if (gnb_cfg->mac) {
        LOG_I(gNB_APP, "MAC enabled\n");

        gnb->stack.mac = calloc(1, sizeof(nr_mac_gnb_t));
        if (gnb_cfg->phy) {
            gnb->stack.phy = calloc(1, sizeof(PHY_VARS_gNB));
            gnb->stack.mac->phy_p = gnb->stack.phy;
        }

        int rc = new_nr_gnb_mac_entity(gnb->stack.mac, gnb_cfg->mac);
        if (rc < 0) {
            LOG_E(gNB_APP, "Error init MAC vars\n");
            goto exit;
        }
        gnb->stack.mac->stack_p = &gnb->stack;
        if (gnb->stack.rlc) {
            gnb->stack.rlc->srb0_recv_func = nr_rrc_gnb_proc_msg3_send_msg4;
        }
    }

    // phy
    if (gnb_cfg->phy) {
        LOG_I(gNB_APP, "PHY enabled\n");
        phy_config_t phy_cfg = *gnb_cfg->phy;
        if (phy_cfg.id == 0)
            phy_cfg.id = gnb_cfg->gNB_id;
        int rc = new_nr_gnb_phy_entity(gnb->stack.phy, &phy_cfg);
        if (rc < 0) {
            LOG_E(gNB_APP, "Error init PHY vars\n");
            goto exit;
        }
        gnb->stack.phy->mac_p = gnb->stack.mac;
    }

    // Орбитальные параметры берутся из конфига (configs/*.json)
    // Если не заданы - используются значения по умолчанию (LEO 600 км)
    orbital_elements_t* orb = &gnb->orbit;
    orb->semi_major_axis = EARTH_RADIUS_KM + gnb_cfg->altitude_km;
    orb->eccentricity = gnb_cfg->eccentricity;
    orb->inclination = DEG2RAD(gnb_cfg->inclination_deg);
    orb->raan = DEG2RAD(gnb_cfg->raan_deg);
    orb->arg_perigee = DEG2RAD(gnb_cfg->arg_perigee_deg);
    orb->mean_anomaly = DEG2RAD(gnb_cfg->mean_anomaly_deg);
    orb->epoch = 0.0;
    orb->mean_motion = sqrt(GRAVITATIONAL_CONSTANT / 
                            (orb->semi_major_axis * orb->semi_major_axis * orb->semi_major_axis)); 
    double x_eci, y_eci, z_eci;
    calculate_satellite_position(orb, 0.0, &x_eci, &y_eci, &z_eci);
    
    double x_ecef, y_ecef, z_ecef;
    eci_to_ecef(x_eci, y_eci, z_eci, 0.0, &x_ecef, &y_ecef, &z_ecef);
    
    double alt = 0.0;
    ecef_to_lla(x_ecef, y_ecef, z_ecef, &gnb_cfg->initial_latitude, &gnb_cfg->initial_longitude, &alt);
    
    return gnb;

exit:
    nr_gnb_app_deinit(gnb);
    return NULL;

}

bool nr_gnb_update_sib19_ephemeris(nr_gnb_t *gnb, double time_sec)
{
    if (!gnb || !gnb->stack.mac || !gnb->stack.mac->mac_config)
        return false;

    double x_ecef, y_ecef, z_ecef, vx_ecef, vy_ecef, vz_ecef;
    calculate_satellite_ecef_state(&gnb->orbit, time_sec,
                                   &x_ecef, &y_ecef, &z_ecef,
                                   &vx_ecef, &vy_ecef, &vz_ecef);

    return nr_gnb_update_sib19_ephemeris_state(gnb,
                                               x_ecef, y_ecef, z_ecef,
                                               vx_ecef, vy_ecef, vz_ecef);
}

bool nr_gnb_update_sib19_ephemeris_state(nr_gnb_t *gnb,
                                         double x_ecef, double y_ecef, double z_ecef,
                                         double vx_ecef, double vy_ecef, double vz_ecef)
{
    if (!gnb || !gnb->stack.mac || !gnb->stack.mac->mac_config)
        return false;

    nr_mac_gnb_t *mac = gnb->stack.mac;
    gnb_mac_config_t *mac_cfg = mac->mac_config;

    sib19_ephemeris_encoded_t encoded = {0};
    ecef_to_sib19_ephemeris(x_ecef, y_ecef, z_ecef, vx_ecef, vy_ecef, vz_ecef, &encoded);

    mac_cfg->ntn_ephemeris.positionX_r17 = encoded.positionX_r17;
    mac_cfg->ntn_ephemeris.positionY_r17 = encoded.positionY_r17;
    mac_cfg->ntn_ephemeris.positionZ_r17 = encoded.positionZ_r17;
    mac_cfg->ntn_ephemeris.velocityVX_r17 = encoded.velocityVX_r17;
    mac_cfg->ntn_ephemeris.velocityVY_r17 = encoded.velocityVY_r17;
    mac_cfg->ntn_ephemeris.velocityVZ_r17 = encoded.velocityVZ_r17;

    const int numerology = mac_cfg->numerology;
    const int slots_per_subframe = 1 << numerology;
    gnb_sat_position_update_t update = {0};
    update.sfn = gnb->frame_tx;
    update.subframe = gnb->slot_tx / slots_per_subframe;
    update.delay = mac_cfg->ntn_ephemeris.ta_Common_r17;
    update.drift = mac_cfg->ntn_ephemeris.ta_CommonDrift_r17;
    update.accel = mac_cfg->ntn_ephemeris.ta_CommonDriftVariant_r17;
    update.position.X = (int)encoded.positionX_r17;
    update.position.Y = (int)encoded.positionY_r17;
    update.position.Z = (int)encoded.positionZ_r17;
    update.velocity.X = (int)encoded.velocityVX_r17;
    update.velocity.Y = (int)encoded.velocityVY_r17;
    update.velocity.Z = (int)encoded.velocityVZ_r17;

    return nr_update_sib19(mac, &update);
}

void clear_nr_nfapi_information(nr_mac_gnb_t *gNB,
                                int CC_idP,
                                frame_t frameP,
                                slot_t slotP,
                                nfapi_nr_dl_tti_request_t *DL_req,
                                nfapi_nr_tx_data_request_t *TX_req,
                                nfapi_nr_ul_dci_request_t *UL_dci_req)
{
  /* called below and in simulators, so we assume a lock but don't require it */
  const int num_slots = gNB->frame_structure.numb_slots_frame;
  UL_tti_req_ahead_initialization(gNB, num_slots, CC_idP, frameP, slotP);

  nfapi_nr_dl_tti_pdcch_pdu_rel15_t **pdcch = (nfapi_nr_dl_tti_pdcch_pdu_rel15_t **)gNB->pdcch_pdu_idx[CC_idP];

  gNB->pdu_index[CC_idP] = 0;

  DL_req[CC_idP].SFN = frameP;
  DL_req[CC_idP].Slot = slotP;
  DL_req[CC_idP].dl_tti_request_body.nPDUs             = 0;
  DL_req[CC_idP].dl_tti_request_body.nGroup = 0;
  memset(pdcch, 0, sizeof(*pdcch) * MAX_NUM_CORESET);

  UL_dci_req[CC_idP].SFN = frameP;
  UL_dci_req[CC_idP].Slot = slotP;
  UL_dci_req[CC_idP].numPdus = 0;

  /* advance last round's future UL_tti_req to be ahead of current frame/slot */
  const int size = gNB->UL_tti_req_ahead_size;
  const int prev_slot = frameP * num_slots + slotP + size - 1;
  nfapi_nr_ul_tti_request_t *future_ul_tti_req = &gNB->UL_tti_req_ahead[CC_idP][prev_slot % size];
  future_ul_tti_req->SFN = (prev_slot / num_slots) % 1024;
  LOG_D(NR_MAC, "%d.%d UL_tti_req_ahead SFN.slot = %d.%d for index %d \n", frameP, slotP, future_ul_tti_req->SFN, future_ul_tti_req->Slot, prev_slot % size);
  /* future_ul_tti_req->Slot is fixed! */
  for (int i = 0; i < future_ul_tti_req->n_pdus; i++) {
    future_ul_tti_req->pdus_list[i].pdu_type = 0;
    future_ul_tti_req->pdus_list[i].pdu_size = 0;
  }
  future_ul_tti_req->n_pdus = 0;
  future_ul_tti_req->n_ulsch = 0;
  future_ul_tti_req->n_ulcch = 0;
  future_ul_tti_req->n_group = 0;

  TX_req[CC_idP].Number_of_PDUs = 0;
}

void gNB_dl_scheduler(nr_mac_gnb_t *gNB, frame_t frame, slot_t slot, NR_Sched_Rsp_t *sched_info)
{
    NR_SCHED_LOCK(&gNB->sched_lock);

    sched_info->frame = frame;
    sched_info->slot = slot;
    int slots_frame = gNB->frame_structure.numb_slots_frame;

    // clear vrb_maps
    NR_COMMON_channels_t *cc = gNB->common_channels;
    for (int CC_id = 0; CC_id < gNB->num_cc; CC_id++) {
        int num_beams = 1;
        if(gNB->beam_info.beam_allocation)
            num_beams = gNB->beam_info.beams_per_period;
        // clear vrb_maps
        for (int i = 0; i < num_beams; i++)
            memset(cc[CC_id].vrb_map[i], 0, sizeof(uint16_t) * MAX_BWP_SIZE);
        // clear last scheduled slot's content (only)!
        const int size = gNB->vrb_map_UL_size;
        const int prev_slot = frame * slots_frame + slot + size - 1;
        for (int i = 0; i < num_beams; i++) {
            uint16_t *vrb_map_UL = cc[CC_id].vrb_map_UL[i];
            memcpy(&vrb_map_UL[prev_slot % size * MAX_BWP_SIZE], &gNB->ulprbbl, sizeof(uint32_t) * MAX_BWP_SIZE);
        }
    }
    /* Мульти-CC: каждый CC планируется в СВОЙ запрос sched_info->DL_req[CC_id]
     * (TX_req/UL_dci_req — тоже по CC). CC_id прокидывается в функции
     * планирования, чтобы они не путали соты (свои PCI/частоты/vrb_map).
     * Порядок: сначала широковещание/RA по всем CC (они занимают data-PDU в
     * TX_req своих CC), затем ОДИН вызов препроцессора (он распределяет RB по
     * лучам с учётом свободных слотов TX_req каждого CC), затем выдача
     * UE-специфичных грантов по CC. */
    for (int CC_id = 0; CC_id < gNB->num_cc; CC_id++) {
        sched_info->CC_id = (uint8_t)CC_id;
        /* ВАЖНО: clear_nr_nfapi_information() внутри индексирует параметры как
         * МАССИВ по CC_idP (DL_req[CC_idP], TX_req[CC_idP], UL_dci_req[CC_idP]),
         * поэтому сюда передаётся БАЗА массивов, а не &...[CC_id]: иначе для
         * CC1 не чистились бы его собственные запросы (накопление stale PDU),
         * а для CC>=2 запись уходила бы за границы массивов (порча соседних
         * членов NR_Sched_Rsp_t / пула) — это давало SEGV в UE-RRC и
         * "cc0 PDSCH/TX mismatch" при num_cc >= 3. */
        clear_nr_nfapi_information(gNB, CC_id, frame, slot,
                                   sched_info->DL_req,
                                   sched_info->TX_req,
                                   sched_info->UL_dci_req);

        // This schedules MIB (SSB) for this CC
        schedule_nr_mib(gNB, frame, slot, CC_id, &sched_info->DL_req[CC_id]);

        // This schedules SIB1
        // SIB19 will be scheduled if ntn_Config_r17 is initialized
        schedule_nr_sib1(gNB, frame, slot, CC_id, &sched_info->DL_req[CC_id], &sched_info->TX_req[CC_id]);
        schedule_nr_other_sib(gNB, frame, slot, CC_id, &sched_info->DL_req[CC_id], &sched_info->TX_req[CC_id]);

        nr_schedule_RA(gNB, frame, slot, CC_id, &sched_info->UL_dci_req[CC_id],
                       &sched_info->DL_req[CC_id], &sched_info->TX_req[CC_id]);
    }

    if (is_dl_slot(slot, &gNB->frame_structure)) {
        /* Свободные data-PDU в TX_req каждого CC (после SIB/RA). */
        for (int CC_id = 0; CC_id < NFAPI_CC_MAX; CC_id++) {
            const int used = (CC_id < gNB->num_cc) ? sched_info->TX_req[CC_id].Number_of_PDUs
                                                   : NFAPI_NR_MAX_TX_REQUEST_PDUS;
            const int free_pdus = NFAPI_NR_MAX_TX_REQUEST_PDUS - used;
            gNB->dl_tx_pdu_slots_cc[CC_id] = free_pdus > 0 ? (uint8_t)free_pdus : 0;
        }
        gNB->dl_tx_pdu_slots = NFAPI_NR_MAX_TX_REQUEST_PDUS;
        for (int CC_id = 0; CC_id < gNB->num_cc; CC_id++)
            if (gNB->dl_tx_pdu_slots_cc[CC_id] < gNB->dl_tx_pdu_slots)
                gNB->dl_tx_pdu_slots = gNB->dl_tx_pdu_slots_cc[CC_id];

        /* PREPROCESSOR: RB по лучам, у каждого луча — бюджет RB и vrb_map его CC */
        start_meas(&gNB->schedule_dlsch);
        gNB->pre_processor_dl(gNB, frame, slot);

        for (int CC_id = 0; CC_id < gNB->num_cc; CC_id++) {
            sched_info->CC_id = (uint8_t)CC_id;
            // This schedules the DCI for Downlink and PDSCH (только UE этого CC)
            nr_schedule_ue_spec(gNB, frame, slot, CC_id,
                                &sched_info->DL_req[CC_id], &sched_info->TX_req[CC_id]);
        }
        stop_meas(&gNB->schedule_dlsch);
    }

    /* I1-fix: снимок фактического DL-гранта каждого UE (rbStart/rbSize) из
     * PDSCH-PDU, которые только что сформировал планировщик. В этом форке
     * sched_pdsch в UE_sched_ctrl не всегда доносит rbSize, поэтому берём из
     * авторитетного источника. Модель SDM читает эти же поля на следующем слоте
     * (SDM-update идёт ДО dl_tick), т.е. видит грант прошлого слота — как и нужно
     * для оценки межлучевой помехи по пересечению PRB. */
    for (int CC_id = 0; CC_id < gNB->num_cc; CC_id++) {
        const nfapi_nr_dl_tti_request_body_t *body =
            &sched_info->DL_req[CC_id].dl_tti_request_body;
        for (int i = 0; i < body->nPDUs; i++) {
            const nfapi_nr_dl_tti_request_pdu_t *p = &body->dl_tti_pdu_list[i];
            if (p->PDUType != NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE)
                continue;
            const nfapi_nr_dl_tti_pdsch_pdu_rel15_t *d = &p->pdsch_pdu.pdsch_pdu_rel15;
            NR_UE_info_t *ue = find_nr_UE(&gNB->UE_info, d->rnti);
            if (ue == NULL)
                continue;
            ue->UE_sched_ctrl.sched_pdsch.rbStart = d->rbStart;
            ue->UE_sched_ctrl.sched_pdsch.rbSize  = d->rbSize;
        }
    }

    /* Инвариант согласованности: UE читает payload из TX_req по СВОЕМУ счётчику
     * PDSCH-PDU в DL_req (см. mac_ue_rx_tick). Если число PDSCH-PDU и data-PDU
     * разойдётся, UE подставит чужой/устаревший payload (garbage). */
    for (int CC_id = 0; CC_id < gNB->num_cc; CC_id++) {
        int n_pdsch = 0;
        for (int i = 0; i < sched_info->DL_req[CC_id].dl_tti_request_body.nPDUs; i++)
            if (sched_info->DL_req[CC_id].dl_tti_request_body.dl_tti_pdu_list[i].PDUType ==
                NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE)
                n_pdsch++;
        const int n_tx = sched_info->TX_req[CC_id].Number_of_PDUs;
        if (n_pdsch != n_tx) {
            gNB->counters.pdsch_tx_mismatch[CC_id]++;
            if (gNB->counters.pdsch_tx_mismatch[CC_id] < 20) {
                LOG_W(NR_MAC, "[multi-CC] %d.%d cc%d PDSCH/TX mismatch: pdsch=%d tx=%d\n",
                      frame, slot, CC_id, n_pdsch, n_tx);
                for (int i = 0; i < sched_info->DL_req[CC_id].dl_tti_request_body.nPDUs; i++) {
                    const nfapi_nr_dl_tti_request_pdu_t *p =
                        &sched_info->DL_req[CC_id].dl_tti_request_body.dl_tti_pdu_list[i];
                    LOG_W(NR_MAC, "[multi-CC]   dl_pdu[%d] type=%d\n", i, p->PDUType);
                    if (p->PDUType == NFAPI_NR_DL_TTI_PDSCH_PDU_TYPE)
                        LOG_W(NR_MAC, "[multi-CC]     pdsch rnti=%04x rb=%d:%d tbs=%d pdu_idx=%d\n",
                              p->pdsch_pdu.pdsch_pdu_rel15.rnti,
                              p->pdsch_pdu.pdsch_pdu_rel15.rbStart,
                              p->pdsch_pdu.pdsch_pdu_rel15.rbSize,
                              p->pdsch_pdu.pdsch_pdu_rel15.TBSize[0],
                              p->pdsch_pdu.pdsch_pdu_rel15.pduIndex);
                }
                for (int i = 0; i < n_tx; i++)
                    LOG_W(NR_MAC, "[multi-CC]   tx_pdu[%d] PDU_index=%d len=%u\n", i,
                          sched_info->TX_req[CC_id].pdu_list[i].PDU_index,
                          sched_info->TX_req[CC_id].pdu_list[i].TLVs[0].length);
            }
        }
    }

    // Per-beam DL RB utilization (0..1) for this slot — used by the NTN map GUI
    if (gNB->beam_info.beam_allocation) {
        const int nrb = (gNB->mac_config && gNB->mac_config->scc.dl_carrierBandwidth > 0)
                            ? gNB->mac_config->scc.dl_carrierBandwidth : MAX_BWP_SIZE;
        const int nb = gNB->beam_info.beams_per_period;
        for (int b = 0; b < nb && b < MAX_NUM_BEAM_PERIODS; b++) {
            int used = 0;
            /* Луч b живёт на CC beam_to_cc(b): занятость читаем из его карты. */
            const int ccb = beam_to_cc(gNB, b);
            const uint16_t *row = cc[ccb].vrb_map[b];
            const int lim = nrb < MAX_BWP_SIZE ? nrb : MAX_BWP_SIZE;
            if (row) {
                for (int rb = 0; rb < lim; rb++)
                    if (row[rb]) used++;
            }
            // Сглаживание (EMA): быстрая атака / медленный спад, чтобы индикатор
            // не мигал между 0% и 100% на слотах без аллокаций
            const float inst = used / (float)lim;
            const float prev = gNB->beam_dl_load[b];
            gNB->beam_dl_load[b] = (inst > prev) ? (0.5f * prev + 0.5f * inst)
                                                 : (0.9f * prev + 0.1f * inst);
        }
        for (int b = nb; b < MAX_NUM_BEAM_PERIODS; b++)
            gNB->beam_dl_load[b] = 0.0f;
    }
    NR_SCHED_UNLOCK(&gNB->sched_lock);
}

/* the structure nfapi_nr_ul_tti_request_t is very big, let's copy only what is necessary */
static void copy_ul_tti_req(nfapi_nr_ul_tti_request_t *to, nfapi_nr_ul_tti_request_t *from)
{
  int i;

  to->header = from->header;
  to->SFN = from->SFN;
  to->Slot = from->Slot;
  to->n_pdus = from->n_pdus;
  to->rach_present = from->rach_present;
  to->n_ulsch = from->n_ulsch;
  to->n_ulcch = from->n_ulcch;
  to->n_group = from->n_group;

  for (i = 0; i < from->n_pdus; i++) {
    to->pdus_list[i].pdu_type = from->pdus_list[i].pdu_type;
    to->pdus_list[i].pdu_size = from->pdus_list[i].pdu_size;

    switch (from->pdus_list[i].pdu_type) {
      case NFAPI_NR_UL_CONFIG_PRACH_PDU_TYPE:
        to->pdus_list[i].prach_pdu = from->pdus_list[i].prach_pdu;
        break;
      case NFAPI_NR_UL_CONFIG_PUSCH_PDU_TYPE:
        to->pdus_list[i].pusch_pdu = from->pdus_list[i].pusch_pdu;
        break;
      case NFAPI_NR_UL_CONFIG_PUCCH_PDU_TYPE:
        to->pdus_list[i].pucch_pdu = from->pdus_list[i].pucch_pdu;
        break;
      case NFAPI_NR_UL_CONFIG_SRS_PDU_TYPE:
        to->pdus_list[i].srs_pdu = from->pdus_list[i].srs_pdu;
        break;
    }
  }

  for (i = 0; i < from->n_group; i++)
    to->groups_list[i] = from->groups_list[i];
}

static void clear_beam_information(NR_beam_info_t *beam_info, int frame, int slot, int slots_per_frame)
{
  // for now we use the same logic of UL_tti_req_ahead
  // reset after 1 frame with the exception of 15kHz
  if(!beam_info->beam_allocation)
    return;
  if (beam_info->one_map_per_beam)
    return; /* карты закреплены за физическими лучами — период не нужен */
  // initialization done only once
  AssertFatal(beam_info->beam_allocation_size >= 0, "Beam information not initialized\n");
  /* Монотонный слот (та же clock, что в get_beam_index/nr_beam_hop_active):
   * индекс периода не должен оборачиваться вместе с 10-битным SFN. При
   * невалидных часах helper возвращает frame*slots_per_frame + slot. */
  const uint64_t abs_slot = nr_sched_now_abs_slot(
      beam_info->cell_hop_abs_slot, beam_info->cell_hop_clock_valid, frame, slot,
      slots_per_frame);
  int idx_to_clear = (int)(abs_slot / (uint64_t)beam_info->beam_duration);
  idx_to_clear = (idx_to_clear + beam_info->beam_allocation_size - 1) % beam_info->beam_allocation_size;
  if (slot % beam_info->beam_duration == 0) {
    // resetting previous period allocation
    LOG_D(NR_MAC, "%d.%d Clear beam information for index %d\n", frame, slot, idx_to_clear);
    for (int i = 0; i < beam_info->beams_per_period; i++)
      beam_info->beam_allocation[i][idx_to_clear] = -1;
  }
}

void gNB_ul_scheduler(nr_mac_gnb_t *gNB, frame_t frame, slot_t slot, NR_Sched_Rsp_t *sched_info) {
    NR_SCHED_LOCK(&gNB->sched_lock);

    int slots_frame = gNB->frame_structure.numb_slots_frame;
    clear_beam_information(&gNB->beam_info, frame, slot, slots_frame);

    /* PRACH: у каждого CC свои ресурсы (своя scc/prach config) — планируем по CC. */
    for (int CC_id = 0; CC_id < gNB->num_cc; CC_id++) {
        NR_COMMON_channels_t *cc = &gNB->common_channels[CC_id];
        NR_ServingCellConfigCommon_t *scc = cc->ServingCellConfigCommon;
        if (!scc)
            continue;
        const int n_slots_ahead = slots_frame - cc->prach_len + get_NTN_Koffset(scc);
        const frame_t f = (frame + (slot + n_slots_ahead) / slots_frame) % 1024;
        const slot_t s = (slot + n_slots_ahead) % slots_frame;
        schedule_nr_prach(gNB, CC_id, f, s);
    }

    /* CSI-RS / UL DCI / SRS / PUCCH: планируются на всех UE соты сразу, адрес
     * СВОЕГО CC выбирается внутри по beam_to_cc(UE->UE_beam_index). */
    nr_csirs_scheduling(gNB, frame, slot, sched_info->DL_req);

    // Schedule CSI measurement reporting
    nr_csi_meas_reporting(gNB, frame, slot);

    nr_schedule_srs(gNB, frame, slot);

    // This schedules the DCI for Uplink and subsequently PUSCH
    start_meas(&gNB->schedule_ulsch);
    nr_schedule_ulsch(gNB, frame, slot, sched_info->UL_dci_req);
    stop_meas(&gNB->schedule_ulsch);

    nr_sr_reporting(gNB, frame, slot);

    nr_schedule_pucch(gNB, frame, slot);

    /* UL_tti_req_ahead у каждого CC свой: копируем в UL_tti_req[CC_id]. */
    const int current_index = ul_buffer_index(frame, slot, slots_frame, gNB->UL_tti_req_ahead_size);
    for (int CC_id = 0; CC_id < gNB->num_cc; CC_id++) {
      if (gNB->UL_tti_req_ahead[CC_id])
        copy_ul_tti_req(&sched_info->UL_tti_req[CC_id], &gNB->UL_tti_req_ahead[CC_id][current_index]);
    }

    NR_SCHED_UNLOCK(&gNB->sched_lock);
}

void gnb_tx_tick(nr_gnb_t *gNB, void *data) {

    // rlc
    if (gNB->stack.rlc && gNB->stack.mac) {
        UE_iterator(gNB->stack.mac->UE_info.connected_ue_list, UE) {
            rlc_sdu_arrival_tick(UE->rlc_inst);
        }
    }

    // mac
    if (gNB->stack.mac) {
        nr_mac_gnb_t *mac = gNB->stack.mac;
        mac->tx_frame = gNB->frame_tx;
        mac->tx_slot = gNB->slot_tx;
        mac->rx_slot = gNB->slot_rx;
        mac->rx_frame = gNB->frame_rx;
        mac_gnb_tx_tick(mac, (NR_Sched_Rsp_t *)data);
    }

    // phy
    if (gNB->stack.phy) {
        PHY_VARS_gNB *phy = gNB->stack.phy;
        phy_gnb_tx_tick(phy, data, gNB->frame_tx, gNB->slot_tx);
    }
}


void gnb_rx_tick(nr_gnb_t *gNB, void *data) {
    // rlc

    // phy
    // тут и mac и rlc rx tick
    if (gNB->stack.phy) {        
        PHY_VARS_gNB *phy = gNB->stack.phy;
        phy_gnb_rx_tick(phy, data, gNB->frame_rx, gNB->slot_rx);
    } else if (gNB->stack.mac) {
        nr_mac_gnb_t *mac = gNB->stack.mac;
        mac->rx_frame = gNB->frame_rx;
        mac->rx_slot = gNB->slot_rx;
        mac_gnb_rx_tick(gNB->stack.mac, (ul_model_request_t *)data);
    }

}