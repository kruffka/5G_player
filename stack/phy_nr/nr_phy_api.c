#include <stdio.h>
#include "stack/phy_nr/nr_phy_api.h"
#include "log.h"
#include <stdlib.h>
#include "defs_gNB.h"
#include "stack/phy_nr/SCHED_NR/sched_nr.h"
#include "stack/phy_nr/SCHED_NR/fapi_nr_l1.h"
#include "stack/mac_nr/resource_grid_if.h"
#include "stack/phy_nr/PHY/INIT/nr_phy_init.h"
#include "stack/phy_nr/PHY/NR_UE_TRANSPORT/nr_transport_proto_ue.h"
#include "stack/phy_nr/PHY/NR_TRANSPORT/nr_transport_proto.h"
#include "src/core/time/time_meas.h"
#include "ue/ue_api.h"

extern double cpuf;

// set PHY vars from command line
void set_options(PHY_VARS_NR_UE *UE, phy_config_t *phy_cfg){
  NR_DL_FRAME_PARMS *fp = &UE->frame_parms;

  // Set UE variables
  UE->rx_total_gain_dB     = phy_cfg->rx_total_gain_dB;
  UE->tx_total_gain_dB     = phy_cfg->tx_total_gain_dB;
  UE->tx_power_max_dBm     = phy_cfg->tx_power_max_dBm;
  UE->rf_map.card          = 0;
  UE->rf_map.chain         = 0;
  UE->max_ldpc_iterations  = phy_cfg->max_ldpc_iterations;
  UE->UE_scan_carrier      = phy_cfg->UE_scan_carrier;
  UE->UE_fo_compensation   = phy_cfg->UE_fo_compensation;
  UE->if_freq              = phy_cfg->if_freq;
  UE->if_freq_off          = phy_cfg->if_freq_off;
  UE->chest_freq           = phy_cfg->chest_freq;
  UE->chest_time           = phy_cfg->chest_time;
  UE->no_timing_correction = phy_cfg->no_timing_correction;
  UE->initial_fo           = phy_cfg->initial_fo;
  UE->cont_fo_comp         = phy_cfg->cont_fo_comp;
  UE->dlsch_threads = 1;

  LOG_I(PHY,"Set UE_fo_compensation %d, UE_scan_carrier %d, UE_no_timing_correction %d \n, chest-freq %d, chest-time %d\n",
        UE->UE_fo_compensation, UE->UE_scan_carrier, UE->no_timing_correction, UE->chest_freq, UE->chest_time);

  // Set FP variables

  fp->nb_antennas_rx       = phy_cfg->nb_antennas_rx;
  fp->nb_antennas_tx       = phy_cfg->nb_antennas_tx;
  fp->threequarter_fs = 0;
  fp->N_RB_DL              = phy_cfg->N_RB_DL;
  fp->ssb_start_subcarrier = phy_cfg->ssb_start_subcarrier;
  fp->ofdm_offset_divisor  = phy_cfg->ofdm_offset_divisor;

  LOG_I(PHY, "Set UE nb_rx_antenna %d, nb_tx_antenna %d, threequarter_fs %d, ssb_start_subcarrier %d\n", fp->nb_antennas_rx, fp->nb_antennas_tx, fp->threequarter_fs, fp->ssb_start_subcarrier);

}

void init_nr_ue_vars(PHY_VARS_NR_UE *ue)
{
  int nb_connected_gNB = 1;

  ue->if_inst     = nr_ue_if_module_init(ue->Mod_id);
  ue->dci_thres   = 0;
  ue->target_Nid_cell = -1;
#if ENABLE_GUI 
  ue->updateDataF = updateDataF_display;
#else
  ue->updateDataF = NULL;
#endif

  ue->ntn_config_message = calloc(1, sizeof(*ue->ntn_config_message));
  ue->ntn_config_message->update = false;
  ue->nframes_sync = 1;
  // initialize all signal buffers
  init_nr_ue_signal(ue, nb_connected_gNB);

  // intialize transport
  init_nr_ue_transport(ue);

  ue->ta_frame = -1;
  ue->ta_slot = -1;

  // for(int i = 0; i < NUM_PROCESS_SLOT_TX_BARRIERS; i++) {
  //   dynamic_barrier_init(&ue->process_slot_tx_barriers[i]);
  // }
}
PHY_VARS_NR_UE *new_nr_ue_phy_entity(phy_config_t *phy_cfg) {
    
  cpuf = get_cpu_freq_GHz();
  cpumeas(1);
  PHY_VARS_NR_UE *UE = calloc(1, sizeof(PHY_VARS_NR_UE));
  if (UE == NULL) {
    LOG_E(PHY, "Error calloc phy ue\n");
    return NULL;
  }
  UE->Mod_id = phy_cfg->id;

  set_options(UE, phy_cfg);
  nr_init_frame_parms_ue_sa(&UE->frame_parms,
                            phy_cfg->downlink_frequency,
                            phy_cfg->uplink_frequency,
                            phy_cfg->numerology,
                            phy_cfg->nr_band);
  nr_dump_frame_parms(&UE->frame_parms);

  init_nr_ue_vars(UE);
  UE->curMsg = calloc(1, sizeof(*UE->curMsg));
  UE->curMsg->UE = UE;
  UE->duration_rx_to_tx = NR_UE_CAPABILITY_SLOT_RX_TO_TX;
  // init_openair0(); // RF TODO
  // lock_memory_to_ram();
  // init_NR_UE_threads(UE);

  return UE;
}



/**
 * @brief Initialize gNB struct in RAN context
 */
void init_gNB(PHY_VARS_gNB *gNB, int inst)
{
  LOG_I(NR_PHY, "Initializing gNB RAN context\n");
  LOG_D(NR_PHY, "gNB L1 structure gNB allocated @ %p\n", gNB);

  LOG_D(NR_PHY, "Initializing gNB %d\n", inst);
  // Init module ID
  gNB->Mod_id = inst;

  // Register MAC interface module
  // AssertFatal((gNB->if_inst = NR_IF_Module_init(inst)) != NULL, "Cannot register interface");

  LOG_I(NR_PHY, "Registered with MAC interface module (%p)\n", gNB->if_inst);
  // gNB->if_inst->NR_Schedule_response = nr_schedule_response;
  // gNB->if_inst->NR_PHY_config_req = nr_phy_config_request;
  gNB->prach_energy_counter = 0;
  // gNB->chest_time = get_softmodem_params()->chest_time;
  // gNB->chest_freq = get_softmodem_params()->chest_freq;
  init_sched_response();
  phy_init_nr_gNB(gNB);

  notifiedFIFO_elt_t *msgL1Tx = newNotifiedFIFO_elt(sizeof(processingData_L1tx_t), 0, &gNB->L1_tx_out, NULL);
  processingData_L1tx_t *msgDataTx = (processingData_L1tx_t *)NotifiedFifoData(msgL1Tx);
  memset(msgDataTx, 0, sizeof(processingData_L1tx_t));
  init_DLSCH_struct(gNB, msgDataTx);
  memset(msgDataTx->ssb, 0, 64 * sizeof(NR_gNB_SSB_t));
  // this will be removed when the msgDataTx is not necessary anymore
  gNB->msgDataTx = msgDataTx;
 
#if ENABLE_GUI 
  gNB->updateDataF = updateDataF_display;
#else
  gNB->updateDataF = NULL;
#endif


}



#define ALL_SYMBOLS_TAKEN 0x3FFF

/**
 * @brief Get number or blacklisted UL PRBs and their mapping from gNB config
 */
static int get_prb_blacklist(uint16_t *prbbl)
{
  int num_prbbl = 0;
  char *ulprbbl = NULL;//*GNBParamList.paramarray[0][GNB_ULPRBBLACKLIST_IDX].strptr;

  if (!ulprbbl)
    return -1;

  LOG_D(NR_PHY, "PRB blacklist found: %s\n", ulprbbl);
  char *save = NULL;
  char *pt = strtok_r(ulprbbl, ",", &save);

  while (pt) {
    const int rb = atoi(pt);
    AssertFatal(rb < MAX_BWP_SIZE, "RB %d out of bounds (max 275 PRBs)\n", rb);
    prbbl[rb] = ALL_SYMBOLS_TAKEN;
    LOG_D(NR_PHY, "Blacklisting prb %d\n", rb);
    pt = strtok_r(NULL, ",", &save);
    num_prbbl++;
  }
  return num_prbbl;
}

#include "stack/mac_nr/mac_config.h"
static void set_antenna_ports(nr_pdsch_AntennaPorts_t *p, int *N1, int *N2, int *XP)
{
  *N1 = p->N1;
  *N2 = p->N2;
  *XP = p->XP;
}

void RCconfig_NR_L1(PHY_VARS_gNB *gNB)
{

    AssertFatal(gNB != NULL, "gNB L1 instance is null, cannot complete L1 configuration\n");
    // gNB params
    // if (NFAPI_MODE != NFAPI_MODE_PNF) {
      // PRB Blacklist
      uint16_t prbbl[MAX_BWP_SIZE] = {0};
      int num_ulprbbl = get_prb_blacklist(prbbl);
      if (num_ulprbbl != -1) {
        gNB->num_ulprbbl = num_ulprbbl;
        LOG_D(NR_PHY, "Copying %d blacklisted PRB to L1 context\n", gNB->num_ulprbbl);
        memcpy(gNB->ulprbbl, prbbl, MAX_BWP_SIZE * sizeof(prbbl[0]));
      }
      nr_pdsch_AntennaPorts_t ports = {.N1 = 1, .N2 = 1, .XP = 2}; // todo config
      // Antenna ports
      set_antenna_ports(&ports, &gNB->ap_N1, &gNB->ap_N2, &gNB->ap_XP);
    // }

    // L1 params
      gNB->ofdm_offset_divisor = UINT_MAX; //UINT_MAX; // todo config
      gNB->pucch0_thres = 150; // todo config
      gNB->prach_thres = 200; // todo config
      gNB->pusch_thres = 50; // todo config
      gNB->srs_thres = 30; // todo config
      gNB->max_ldpc_iterations = 8; // todo config
      gNB->L1_rx_thread_core = -1; // todo config
      gNB->L1_tx_thread_core = -1; // todo config
      // LOG_I(NR_PHY, "L1_RX_THREAD_CORE %d (%d)\n", *(L1_ParamList.paramarray[j][L1_RX_THREAD_CORE].iptr), L1_RX_THREAD_CORE);
      int tx_amp_backoff_dB = 36; // todo config
      if (tx_amp_backoff_dB == 0) {
          gNB->TX_AMP = INT16_MAX; // Если 0 дБ, отдаем максимум (32767)
      } else {
          // Формула перевода: Max_Amplitude / (10 ^ (db / 20))
          double calculated_amp = 32767.0 / pow(10.0, 0.05 * tx_amp_backoff_dB);
          gNB->TX_AMP = (calculated_amp > INT16_MAX) ? INT16_MAX : (int)calculated_amp;
      }
      gNB->phase_comp = 1; // todo config
      gNB->dmrs_num_antennas_per_thread = 1; // todo config
      gNB->enable_analog_das = 0; // todo config
      LOG_I(NR_PHY, "TX_AMP = %d (-%d dBFS)\n", gNB->TX_AMP, tx_amp_backoff_dB);
      AssertFatal(gNB->TX_AMP > 300, "TX_AMP is too small, must be larger than 300 (is %d)\n", gNB->TX_AMP);
      // Midhaul configuration
      // if (strcmp(*(L1_ParamList.paramarray[j][L1_TRANSPORT_N_PREFERENCE_IDX].strptr), "local_mac") == 0) {
        // do nothing
      // } else if (strcmp(*(L1_ParamList.paramarray[j][L1_TRANSPORT_N_PREFERENCE_IDX].strptr), "nfapi") == 0) {
      //   gNB->eth_params_n.my_addr = strdup(*(L1_ParamList.paramarray[j][L1_LOCAL_N_ADDRESS_IDX].strptr));
      //   gNB->eth_params_n.remote_addr = strdup(*(L1_ParamList.paramarray[j][L1_REMOTE_N_ADDRESS_IDX].strptr));
      //   gNB->eth_params_n.my_portc = *(L1_ParamList.paramarray[j][L1_LOCAL_N_PORTC_IDX].iptr);
      //   gNB->eth_params_n.remote_portc = *(L1_ParamList.paramarray[j][L1_REMOTE_N_PORTC_IDX].iptr);
      //   gNB->eth_params_n.my_portd = *(L1_ParamList.paramarray[j][L1_LOCAL_N_PORTD_IDX].iptr);
      //   gNB->eth_params_n.remote_portd = *(L1_ParamList.paramarray[j][L1_REMOTE_N_PORTD_IDX].iptr);
      //   gNB->eth_params_n.transp_preference = ETH_UDP_MODE;

      //   configure_nr_nfapi_pnf(gNB->eth_params_n.remote_addr,
      //                          gNB->eth_params_n.remote_portc,
      //                          gNB->eth_params_n.my_addr,
      //                          gNB->eth_params_n.my_portd,
      //                          gNB->eth_params_n.remote_portd);
      // } else {
        // other midhaul, do nothing
      // }
      LOG_D(NR_PHY, "Initializing northbound interface for L1\n");
      l1_north_init_gNB(gNB);

}


void set_function_spec_param(RU_t *ru)
{
  switch (ru->if_south) {
    case LOCAL_RF:   // this is an RU with integrated RF (RRU, gNB)
      reset_meas(&ru->rx_fhaul);
      if (ru->function == gNodeB_3GPP) {
        ru->do_prach             = 0;                       // no prach processing in RU
        ru->feprx                = nr_fep_tp;     // this is frequency-shift + DFTs
        ru->feptx_ofdm           = nr_feptx_tp;             // this is fep with idft and precoding
        ru->feptx_prec           = NULL;                    
        ru->fh_north_in          = NULL;                    // no incoming fronthaul from north
        ru->fh_north_out         = NULL;                    // no outgoing fronthaul to north
        ru->nr_start_if          = NULL;                    // no if interface
        ru->rfdevice.host_type   = RAU_HOST;
        ru->fh_south_in            = NULL;// rx_rf;                 // local synchronous RF RX
        ru->fh_south_out           = NULL;//tx_rf;                 // local synchronous RF TX
        ru->start_rf               = NULL;//start_rf;              // need to start the local RF interface
        ru->stop_rf                = NULL;//stop_rf;
        ru->start_write_thread     = NULL;//start_write_thread;                  // starting RF TX in different thread
      }

      /*
      fill_rf_config(ru,rf_config_file);
      init_frame_parms(&ru->frame_parms,1);
      nr_phy_init_RU(ru);

      ret = openair0_device_load(&ru->rfdevice,&ru->openair0_cfg);
      if (setup_RU_buffers(ru)!=0) {
      exit(-1);
      }
      */
      break;

    default:
      LOG_E(PHY,"RU with invalid or unknown southbound interface type %d\n",ru->if_south);
      break;
  } // switch on interface type
}
/* --------------------------------------------------------*/
/* from here function to use configuration module          */
static void NRRCconfig_RU(PHY_VARS_gNB *gNB)
{
  gNB->RU_list[0] = (RU_t *)calloc(1, sizeof(RU_t));
  if (!gNB->RU_list[0]) {
    return;
  }
  RU_t *ru = gNB->RU_list[0];
  ru->idx = gNB->Mod_id;
  ru->nr_frame_parms = calloc(1, sizeof(*ru->nr_frame_parms));
  ru->frame_parms = calloc(1, sizeof(*ru->frame_parms));
  ru->if_timing = synch_to_ext_device;
  ru->num_gNB = 1;
  ru->config = gNB->gNB_config;
  ru->sl_ahead = 10;

  ru->nb_tx = 1;
  ru->nb_rx = 1;
  NR_DL_FRAME_PARMS *fp = ru->nr_frame_parms;

  LOG_D(PHY, "Copying frame parms from gNB in RC to gNB %d in ru %d and frame_parms in ru\n", gNB->Mod_id, ru->idx);
  memcpy((void *)fp, &gNB->frame_parms, sizeof(NR_DL_FRAME_PARMS));
  memcpy((void *)&gNB->frame_parms, (void *)&gNB->frame_parms, sizeof(NR_DL_FRAME_PARMS));
  // attach all RU to all gNBs in its list/
  LOG_D(PHY,"ru->num_gNB:%d gNB0->num_RU:%d\n", ru->num_gNB, gNB->num_RU);
  ru->gNB_list[0] = gNB;
  gNB->RU_list[gNB->num_RU++] = ru;
  set_function_spec_param(ru);

  char pool[80] = "";
  LOG_I(PHY, "RU thread-pool core string %s\n", pool);
  ru->threadPool = (tpool_t*)malloc(sizeof(tpool_t));
  initTpool(pool, ru->threadPool, cpumeas(CPUMEAS_GETSTATE));
  // FEP RX result FIFO
  ru->respfeprx = (notifiedFIFO_t*) malloc(sizeof(notifiedFIFO_t));
  initNotifiedFIFO(ru->respfeprx);
  // FEP TX result FIFO
  ru->respfeptx = (notifiedFIFO_t*) malloc(sizeof(notifiedFIFO_t));
  initNotifiedFIFO(ru->respfeptx);

}

int new_nr_gnb_phy_entity(PHY_VARS_gNB *gNB, phy_config_t *phy_cfg) {

  if (!gNB) {
    return -1;
  }

  gNB->max_nb_pdsch = MAX_MOBILES_PER_GNB; // MAX HARQ processes
    // Initialize L1
  RCconfig_NR_L1(gNB);
  
  // Initialize gNB structure in RAN context
  init_gNB(gNB, phy_cfg->id);
  NR_DL_FRAME_PARMS *fp = &gNB->frame_parms;
  nr_init_frame_parms(&gNB->gNB_config, fp);
  nr_dump_frame_parms(fp);
  NRRCconfig_RU(gNB);
  nr_phy_init_RU(gNB->RU_list[0]);
  // fill_rf_config(ru, ru->rf_config_file);
  // fill_split7_2_config(&ru->openair0_cfg.split7, &ru->config, fp->slots_per_frame, fp->ofdm_symbol_size);
 // map antennas and PRACH signals to gNB RX
    if (0) AssertFatal(gNB->num_RU>0,"Number of RU attached to gNB %d is zero\n",gNB->Mod_id);

    LOG_D(NR_PHY, "Mapping RX ports from %d RUs to gNB %d\n", gNB->num_RU, gNB->Mod_id);
    int aa = 0;
    for (int ru_id = 0; ru_id < gNB->num_RU; ru_id++) {
      AssertFatal(gNB->RU_list[ru_id]->common.rxdataF != NULL, "RU %d : common.rxdataF is NULL\n", gNB->RU_list[ru_id]->idx);
      AssertFatal(gNB->RU_list[ru_id]->prach_rxsigF != NULL, "RU %d : prach_rxsigF is NULL\n", gNB->RU_list[ru_id]->idx);
      for (int i = 0; i < gNB->RU_list[ru_id]->nb_rx; aa++, i++) {
        LOG_I(PHY,"Attaching RU %d antenna %d to gNB antenna %d\n", gNB->RU_list[ru_id]->idx, i, aa);
        gNB->prach_vars.rxsigF[aa] = gNB->RU_list[ru_id]->prach_rxsigF[0][i];
        for (int b = 0; b < gNB->RU_list[ru_id]->num_beams_period; b++) {
          int idx = i + b * gNB->RU_list[ru_id]->nb_rx;
          gNB->common_vars.rxdataF[b][aa] = (c16_t *)gNB->RU_list[ru_id]->common.rxdataF[idx];
        }
      }
    }
    /* TODO: review this code, there is something wrong.
     * In monolithic mode, we come here with nb_antennas_rx == 0
     * (not tested in other modes).
     */
    //init_precoding_weights(gNB[inst]);
    // init_gNB_Tpool(inst);
    
  gNB->num_pusch_symbols_per_thread = 1;
  // // ULSCH decoding threadpool
  // initTpool(get_softmodem_params()->threadPoolConfig, &gNB->threadPool, cpumeas(CPUMEAS_GETSTATE));
  // // ULSCH decoder result FIFO
  // initNotifiedFIFO(&gNB->respPuschSymb);
  // initNotifiedFIFO(&gNB->respDecode);

  // // L1 RX result FIFO
  // initNotifiedFIFO(&gNB->resp_L1);
  // // L1 TX result FIFO 
  // initNotifiedFIFO(&gNB->L1_tx_free);
  // initNotifiedFIFO(&gNB->L1_tx_filled);
  // initNotifiedFIFO(&gNB->L1_tx_out);
  // initNotifiedFIFO(&gNB->L1_rx_out);

  // // create the RX thread responsible for RX processing start event (resp_L1 msg queue), then launch rx_func()
  // threadCreate(&gNB->L1_rx_thread, L1_rx_thread, (void *)gNB, "L1_rx_thread", gNB->L1_rx_thread_core, OAI_PRIORITY_RT_MAX);
  // // create the TX thread responsible for TX processing start event (L1_tx_out msg queue), then launch tx_func()
  // threadCreate(&gNB->L1_tx_thread, L1_tx_thread, (void *)gNB, "L1_tx_thread", gNB->L1_tx_thread_core, OAI_PRIORITY_RT_MAX);

  return 0;

}

void phy_gnb_tx_tick(PHY_VARS_gNB *gNB, void *data_out, int frame, int slot) {
  // LOG_I({HY_gNB, "phy tx tick\n");

  // Schedule from sched resp from l1 fapi
  processingData_L1tx_t *info = gNB->msgDataTx;

  int frame_tx = info->frame;
  int slot_tx = info->slot;
  int frame_rx = info->frame_rx;
  int slot_rx = info->slot_rx;
  LOG_D(NR_PHY, "%d.%d running tx_func\n", frame_tx, slot_tx);
  module_id_t module_id = gNB->Mod_id;
  uint8_t CC_id = gNB->CC_id;
  NR_IF_Module_t *ifi = gNB->if_inst;
  nfapi_nr_config_request_scf_t *cfg = &gNB->gNB_config;

  // T(T_GNB_PHY_DL_TICK, T_INT(gNB->Mod_id), T_INT(frame_tx), T_INT(slot_tx));

  if (slot_rx == 0) {
    reset_active_stats(gNB, frame_rx);
    reset_active_ulsch(gNB, frame_rx);
  }

  // start_meas(&gNB->slot_indication_stats);
  // ifi->NR_slot_indication(module_id, CC_id, frame_tx, slot_tx);
  // stop_meas(&gNB->slot_indication_stats);
  // gNB->msgDataTx->timestamp_tx = info->timestamp_tx;
  info->gNB = gNB;

  // At this point, MAC scheduler just ran, including scheduling
  // PRACH/PUCCH/PUSCH, so trigger RX chain processing
  // LOG_D(NR_PHY, "Trigger RX for %d.%d\n", frame_rx, slot_rx);
  // notifiedFIFO_elt_t *res = newNotifiedFIFO_elt(sizeof(processingData_L1_t), 0, &gNB->resp_L1, NULL);
  // processingData_L1_t *syncMsg = NotifiedFifoData(res);
  // syncMsg->gNB = gNB;
  // syncMsg->frame_rx = frame_rx;
  // syncMsg->slot_rx = slot_rx;
  // syncMsg->timestamp_tx = info->timestamp_tx;
  // res->key = slot_rx;
  // pushNotifiedFIFO(&gNB->resp_L1, res);

  int tx_slot_type = nr_slot_select(cfg, frame_tx, slot_tx);
  if (tx_slot_type == NR_DOWNLINK_SLOT || tx_slot_type == NR_MIXED_SLOT) {
    start_meas(&info->gNB->phy_proc_tx);
    phy_procedures_gNB_TX(info, frame_tx, slot_tx, 1);

    // PHY_VARS_gNB *gNB = info->gNB;
    // processingData_RU_t syncMsgRU;
    // syncMsgRU.frame_tx = frame_tx;
    // syncMsgRU.slot_tx = slot_tx;
    // syncMsgRU.ru = gNB->RU_list[0];
    // syncMsgRU.timestamp_tx = info->timestamp_tx;
    // LOG_D(PHY, "gNB: %d.%d : calling RU TX function\n", syncMsgRU.frame_tx, syncMsgRU.slot_tx);
    // ru_tx_func((void *)&syncMsgRU);
    stop_meas(&info->gNB->phy_proc_tx);
  }
#if ENABLE_GUI   
  if (gNB->updateDataF) {
    int offset = slot_tx * gNB->frame_parms.samples_per_slot_wCP;
    for (int i = 0; i < gNB->common_vars.num_beams_period; i++) {
      for (int aa = 0; aa < cfg->carrier_config.num_tx_ant.value; aa++) {
          gNB->updateDataF(&gNB->common_vars.txdataF[i][aa][offset], 
            gNB->frame_parms.samples_per_slot_wCP, 0, i, aa, offset);
      }
    }
  }
#endif // ENABLE_GUI

// if (slot == 72) {
//   LOG_MATLAB("/mnt/c/Users/andre/OneDrive/Desktop/txdataF_gNB.m", "txdataF", cfg->carrier_config.num_tx_ant.value, gNB->frame_parms.samples_per_frame_wCP, gNB->common_vars.txdataF[0]);
  // if (NFAPI_MODE == NFAPI_MONOLITHIC) {
  //   /* this thread is done with the sched_info, decrease the reference counter.
  //    * This only applies for monolithic; in the PNF, the memory is allocated in
  //    * a ring buffer that should never be overwritten (one frame duration). */
  //   LOG_D(NR_PHY, "Calling deref_sched_response for id %d (tx_func) in %d.%d\n", info->sched_response_id, frame_tx, slot_tx);
  //   deref_sched_response(info->sched_response_id);
  // }

    // freq to time
  RU_t *ru = gNB->RU_list[0];
  // do TX front-end processing if needed (precoding and/or IDFTs)
  if (ru->feptx_prec)
    ru->feptx_prec(ru, frame,slot);

  // do OFDM with/without TX front-end processing  if needed
  if ((ru->fh_north_asynch_in == NULL) && (ru->feptx_ofdm))
    ru->feptx_ofdm(ru, frame, slot);
  memcpy(data_out, &ru->common.txdata[0][gNB->frame_parms.get_samples_slot_timestamp(slot, &gNB->frame_parms, 0)], gNB->frame_parms.get_samples_per_slot(slot, &gNB->frame_parms) * sizeof(int32_t));
  LOG_D(PHY, "Copy txdata to data_out\n");
// if (slot == 0)
//   LOG_MATLAB("/mnt/c/Users/andre/OneDrive/Desktop/txdata_gNB.m", "txdata", 1, gNB->frame_parms.samples_per_frame, ((c16_t**)ru->common.txdata));

}
typedef struct {
  PHY_VARS_NR_UE *UE;
  UE_nr_rxtx_proc_t proc;
  nr_gscn_info_t gscnInfo[MAX_GSCN_BAND];
  int numGscn;
  int rx_offset;
} syncData_t;



static int nr_ue_adjust_rx_gain(PHY_VARS_NR_UE *UE, openair0_config_t *cfg0, int gain_change)
{
  // Increase the RX gain by the value determined by adjust_rxgain
  cfg0->rx_gain[0] += gain_change;

  // Set new RX gain.
  int ret_gain = UE->rfdevice.trx_set_gains_func(&UE->rfdevice, cfg0);
  // APPLY RX gain again if crossed the MAX RX gain threshold
  if (ret_gain < 0) {
    gain_change += ret_gain;
    cfg0->rx_gain[0] += ret_gain;
    ret_gain = UE->rfdevice.trx_set_gains_func(&UE->rfdevice, cfg0);
  }

  int applied_rxgain = cfg0->rx_gain[0] - cfg0->rx_gain_offset[0];
  LOG_I(PHY, "Rxgain adjusted by %d dB, RX gain: %d dB \n", gain_change, applied_rxgain);

  return gain_change;
}


static void UE_synch(void *arg) {
  syncData_t *syncD = (syncData_t *)arg;
  PHY_VARS_NR_UE *UE = syncD->UE;
  UE->is_synchronized = 0;
  openair0_config_t *cfg0 = &UE->openair0_cfg[UE->rf_map.card];

  if (UE->target_Nid_cell != -1) {
    LOG_W(NR_PHY, "Starting re-sync detection for target Nid_cell %i\n", UE->target_Nid_cell);
  } else {
    LOG_W(NR_PHY, "Starting sync detection\n");
  }

  LOG_I(PHY, "[UE thread Synch] Running Initial Synch \n");

  uint64_t dl_carrier, ul_carrier;
  NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  nr_initial_sync_t ret = {false, 0, 0};
  nr_get_carrier_frequencies(UE, &dl_carrier, &ul_carrier);
  ret = nr_initial_sync(&UE->proc, UE, UE->nframes_sync, syncD->gscnInfo, syncD->numGscn);

  if (ret.cell_detected) {
    syncD->rx_offset = ret.rx_offset;
    const int freq_offset = UE->common_vars.freq_offset; // frequency offset computed with pss in initial sync
    const int hw_slot_offset =
        ((ret.rx_offset << 1) / fp->samples_per_subframe * fp->slots_per_subframe)
        + round((float)((ret.rx_offset << 1) % fp->samples_per_subframe) / fp->samples_per_slot0);

    if (UE->cont_fo_comp) {
      UE->freq_offset = freq_offset;
    } else {
      // rerun with new cell parameters and frequency-offset
      nr_rf_card_config_freq(UE, cfg0, ul_carrier, dl_carrier, freq_offset);
      // UE->rfdevice.trx_set_freq_func(&UE->rfdevice, cfg0);
    }

    if (UE->agc) {
      nr_ue_adjust_rx_gain(UE, cfg0, UE->adjust_rxgain);
    }

    LOG_I(PHY,
          "Got synch: hw_slot_offset %d, carrier off %d Hz, rxgain %f (DL %f Hz, UL %f Hz)\n",
          hw_slot_offset,
          freq_offset,
          cfg0->rx_gain[0] - cfg0->rx_gain_offset[0],
          cfg0->rx_freq[0],
          cfg0->tx_freq[0]);

    UE->is_synchronized = 1;
    UE->absolute_slot -= hw_slot_offset / 2;
  } else {
    int gain_change = 0;
    if (UE->agc)
      gain_change = nr_ue_adjust_rx_gain(UE, cfg0, INCREASE_IN_RXGAIN);
    if (gain_change)
      LOG_I(PHY, "synch retry: Rx gain increased \n");
    else
      LOG_E(PHY, "synch Failed: \n");
  }
}


static int nr_ue_slot_select(const fapi_nr_config_request_t *cfg, int nr_slot)
{
  if (cfg->cell_config.frame_duplex_type == FDD)
    return NR_UPLINK_SLOT | NR_DOWNLINK_SLOT;

  const fapi_nr_tdd_table_t *tdd_table = &cfg->tdd_table;
  int rel_slot = nr_slot % tdd_table->tdd_period_in_slots;

  if (tdd_table->max_tdd_periodicity_list == NULL) // this happens before receiving TDD configuration
    return NR_DOWNLINK_SLOT;

  const fapi_nr_max_tdd_periodicity_t *current_slot = &tdd_table->max_tdd_periodicity_list[rel_slot];

  // if the 1st symbol is UL the whole slot is UL
  if (current_slot->max_num_of_symbol_per_slot_list[0].slot_config == 1)
    return NR_UPLINK_SLOT;

  // if the 1st symbol is flexible the whole slot is mixed
  if (current_slot->max_num_of_symbol_per_slot_list[0].slot_config == 2)
    return NR_MIXED_SLOT;

  for (int i = 1; i < NR_NUMBER_OF_SYMBOLS_PER_SLOT; i++) {
    // if the 1st symbol is DL and any other is not, the slot is mixed
    if (current_slot->max_num_of_symbol_per_slot_list[i].slot_config != 0) {
      return NR_MIXED_SLOT;
    }
  }

  // if here, all the symbols where DL
  return NR_DOWNLINK_SLOT;
}
static int UE_dl_preprocessing(PHY_VARS_NR_UE *UE,
                               const UE_nr_rxtx_proc_t *proc,
                               int *tx_wait_for_dlsch,
                               nr_phy_data_t *phy_data,
                               bool *stats_printed)
{
  int sampleShift = INT_MAX;
  NR_DL_FRAME_PARMS *fp = &UE->frame_parms;

  // Таймеры
  if (UE->if_inst)
    UE->if_inst->slot_indication(UE->stack_p->mac, false);

  bool dl_slot = false;
  if (proc->rx_slot_type == NR_DOWNLINK_SLOT || proc->rx_slot_type == NR_MIXED_SLOT) {
    dl_slot = true;
    if(UE->if_inst != NULL && UE->if_inst->dl_indication != NULL) {
      nr_downlink_indication_t dl_indication;
      nr_fill_dl_indication(&dl_indication, NULL, NULL, proc, UE, phy_data);
      UE->if_inst->dl_indication(UE->stack_p, &dl_indication);
    }

    sampleShift = pbch_pdcch_processing(UE, proc, phy_data);
    if (phy_data->dlsch[0].active
        && (phy_data->dlsch[0].rnti_type == TYPE_C_RNTI_ || phy_data->dlsch[0].rnti_type == TYPE_RA_RNTI_)) {
      // indicate to tx thread to wait for DLSCH decoding
      if (phy_data->dlsch[0].dlsch_config.k1_feedback) {  // if feedback is 0 there is no HARQ associated with this DLSCH
        const int ack_nack_slot = (proc->nr_slot_rx + phy_data->dlsch[0].dlsch_config.k1_feedback) % fp->slots_per_frame;
        tx_wait_for_dlsch[ack_nack_slot]++;
      }
    }
  }
  if (fp->frame_type == FDD || !dl_slot) {
    // good time to print statistics, we don't have to spend time  to decode DCI
    if (proc->frame_rx % 128 == 0) {
      if (*stats_printed == false) {
        print_ue_mac_stats(UE->stack_p->mac, proc->frame_rx, proc->nr_slot_rx);
        *stats_printed = true;
      }
    } else {
      *stats_printed = false;
    }
  }

  ue_ta_procedures(UE, proc->nr_slot_tx, proc->frame_tx);

  return sampleShift;
}

void UE_dl_processing(void *arg) {
  // TracyCZone(ctx, true);;
  nr_rxtx_thread_data_t *rxtxD = (nr_rxtx_thread_data_t *) arg;
  UE_nr_rxtx_proc_t *proc = &rxtxD->proc;
  PHY_VARS_NR_UE    *UE   = rxtxD->UE;
  nr_phy_data_t *phy_data = &rxtxD->phy_data;

  pdsch_processing(UE, proc, phy_data);

}

void fix_ntn_epoch_hfn(PHY_VARS_NR_UE *UE, int hfn, int frame)
{
  if (!UE->nrUE_config.ntn_config.is_targetcell)
    return;
  UE->nrUE_config.ntn_config.is_targetcell = false;

  const int epoch_frame = UE->nrUE_config.ntn_config.epoch_sfn;
  const int diff1 = (frame - epoch_frame + 1024) % 1024;
  const int diff2 = (epoch_frame - frame + 1024) % 1024;

  int *epoch_hfn = &UE->nrUE_config.ntn_config.epoch_hfn;
  if (diff1 < diff2) { // epoch_frame in the past
    LOG_I(PHY, "epoch is %d frames in the past\n", diff1);
    if (epoch_frame <= frame)
      *epoch_hfn = hfn;
    else
      *epoch_hfn = hfn - 1;
  } else { // epoch_frame in the future
    LOG_I(PHY, "epoch is %d frames in the future\n", diff2);
    if (epoch_frame >= frame)
      *epoch_hfn = hfn;
    else
      *epoch_hfn = hfn + 1;
  }
  LOG_I(PHY, "setting epoch_hfn = %d\n", *epoch_hfn);
}

// calculate TA and Doppler based on the NTN-Config, if abs_subframe_tx < 0 then apply only Doppler
void apply_ntn_timing_advance_and_doppler(PHY_VARS_NR_UE *UE, const NR_DL_FRAME_PARMS *fp, int abs_subframe_tx)
{
  const fapi_nr_ntn_config_t *ntn_config_params = &UE->nrUE_config.ntn_config;

  // Handle terrestrial networks
  if (ntn_config_params->cell_specific_k_offset == 0) {
    if (abs_subframe_tx >= 0)
      UE->timing_advance_ntn = 0;
    UE->dl_Doppler_shift = 0;
    UE->ul_Doppler_shift = 0;
    return;
  }

  const int abs_subframe_epoch = ntn_config_params->epoch_subframe
                               + ntn_config_params->epoch_sfn * 10
                               + ntn_config_params->epoch_hfn * 10240;
  const int ms_since_epoch = abs_subframe_tx < 0 ? 0 : abs_subframe_tx - abs_subframe_epoch;

  const position_t pos_sat_0 = ntn_config_params->pos_sat_0;
  const position_t vel_sat_0 = ntn_config_params->vel_sat_0;

  position_t pos_sat;
  position_t vel_sat;

  const double omega = ntn_config_params->omega;
  if (omega) {
    const double cos_wt = cos(omega * ms_since_epoch);
    const double sin_wt = sin(omega * ms_since_epoch);

    const position_t pos_sat_90 = ntn_config_params->pos_sat_90;
    pos_sat = (position_t){pos_sat_0.X * cos_wt + pos_sat_90.X * sin_wt,
                           pos_sat_0.Y * cos_wt + pos_sat_90.Y * sin_wt,
                           pos_sat_0.Z * cos_wt + pos_sat_90.Z * sin_wt};

    const position_t vel_sat_90 = ntn_config_params->vel_sat_90;
    vel_sat = (position_t){vel_sat_0.X * cos_wt + vel_sat_90.X * sin_wt,
                           vel_sat_0.Y * cos_wt + vel_sat_90.Y * sin_wt,
                           vel_sat_0.Z * cos_wt + vel_sat_90.Z * sin_wt};
  } else {
    pos_sat = (position_t){pos_sat_0.X + vel_sat_0.X * ms_since_epoch / 1000,
                           pos_sat_0.Y + vel_sat_0.Y * ms_since_epoch / 1000,
                           pos_sat_0.Z + vel_sat_0.Z * ms_since_epoch / 1000};
    vel_sat = vel_sat_0;
  }

  position_t pos_ue = UE->ue_pos;

  // calculate directional vector from SAT to UE
  const position_t dir_sat_ue = {pos_ue.X - pos_sat.X, pos_ue.Y - pos_sat.Y, pos_ue.Z - pos_sat.Z};

  // calculate distance between SAT and UE
  const double distance = sqrt(dir_sat_ue.X * dir_sat_ue.X + dir_sat_ue.Y * dir_sat_ue.Y + dir_sat_ue.Z * dir_sat_ue.Z);

  // calculate projected velocity from SAT towards UE
  const double vel_sat_ue = (vel_sat.X * dir_sat_ue.X + vel_sat.Y * dir_sat_ue.Y + vel_sat.Z * dir_sat_ue.Z) / distance;

  // calculate DL Doppler shift (moving source)
  const double dl_Doppler_shift = (vel_sat_ue / (SPEED_OF_LIGHT - vel_sat_ue)) * fp->dl_CarrierFreq;

  // calculate UL Doppler shift (moving target)
  const double ul_Doppler_shift = (vel_sat_ue / SPEED_OF_LIGHT) * fp->ul_CarrierFreq;

  // calculate round-trip-time (factor 2) between SAT and UE in ms (factor 1000)
  const double N_UE_TA_adj = 2000 * distance / SPEED_OF_LIGHT;

  const double N_common_ta_adj = ntn_config_params->N_common_ta_adj;
  const double N_common_ta_drift = ntn_config_params->N_common_ta_drift;
  const double N_common_ta_drift_variant = ntn_config_params->N_common_ta_drift_variant;

  if (abs_subframe_tx >= 0) {
    UE->timing_advance_ntn = (N_UE_TA_adj + N_common_ta_adj + N_common_ta_drift * ms_since_epoch / 1e6
                              + N_common_ta_drift_variant * ((int64_t)ms_since_epoch * ms_since_epoch) / 1e9)
                             * fp->samples_per_subframe;
  }

  UE->freq_offset -= dl_Doppler_shift - UE->dl_Doppler_shift;
  UE->dl_Doppler_shift = dl_Doppler_shift;
  UE->ul_Doppler_shift = ul_Doppler_shift;

  if (abs_subframe_tx < 0) {
    LOG_I(PHY,
          "satellite velocity towards UE = %f m/s, DL Doppler shift = %f kHz, UL Doppler shift = %f kHz\n",
          vel_sat_ue,
          dl_Doppler_shift / 1000,
          ul_Doppler_shift / 1000);
  }
}
uint32_t get_samples_slot_duration(const NR_DL_FRAME_PARMS *fp, unsigned int start_slot, unsigned int num_slots)
{
  if (start_slot == 0 && num_slots == 0)
    return 0;

  return (fp->get_samples_slot_timestamp(start_slot + num_slots, fp, 0) - fp->get_samples_slot_timestamp(start_slot, fp, 0));
}
// apply values based on the NTN-Config
void apply_ntn_config(PHY_VARS_NR_UE *UE,
                      NR_DL_FRAME_PARMS *fp,
                      int hfn_rx,
                      int frame_rx,
                      int slot_rx,
                      int *duration_rx_to_tx,
                      int *timing_advance,
                      int *ntn_koffset,
                      bool *ntn_targetcell)
{
  // return if there is no pending update
  if (!UE->nrUE_config.ntn_config.params_changed)
    return;

  *ntn_targetcell = UE->nrUE_config.ntn_config.is_targetcell;

  // skip update if it is for the target cell
  if (UE->nrUE_config.ntn_config.is_targetcell)
    return;

  UE->nrUE_config.ntn_config.params_changed = false;

  const fapi_nr_ntn_config_t *ntn_config_params = &UE->nrUE_config.ntn_config;

  const int mu = fp->numerology_index;
  const int koffset = ntn_config_params->cell_specific_k_offset;
  if ((NR_UE_CAPABILITY_SLOT_RX_TO_TX + (koffset << mu)) < fp->slots_per_frame) {
    *duration_rx_to_tx = NR_UE_CAPABILITY_SLOT_RX_TO_TX + (koffset << mu);
  } else {
    *duration_rx_to_tx = fp->slots_per_frame / 2;
  }
  if (koffset > *ntn_koffset)
    *timing_advance += get_samples_slot_duration(fp, slot_rx, (koffset - *ntn_koffset) << mu);
  else if (koffset < *ntn_koffset)
    *timing_advance -= get_samples_slot_duration(fp, slot_rx, (*ntn_koffset - koffset) << mu);
  *ntn_koffset = koffset;

  const int abs_subframe_tx = 10240 * hfn_rx + 10 * frame_rx + ((slot_rx + *duration_rx_to_tx) >> mu);
  apply_ntn_timing_advance_and_doppler(UE, fp, abs_subframe_tx);

  LOG_I(PHY,
        "k_offset: %dms, N_Common_Ta: %fms, drift: %fµs/s, variant: %fµs/s², "
        "timing_advance_ntn: %d samples, DL Doppler shift: %fkHz, UL Doppler shift: %fkHz\n",
        koffset,
        ntn_config_params->N_common_ta_adj,
        ntn_config_params->N_common_ta_drift,
        ntn_config_params->N_common_ta_drift_variant,
        UE->timing_advance_ntn,
        UE->dl_Doppler_shift / 1000,
        UE->ul_Doppler_shift / 1000);
}

void phy_ue_rx_tick(PHY_VARS_NR_UE *UE, void *data_in, int frame, int slot) {

  int duration_rx_to_tx = UE->duration_rx_to_tx;
  NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  const int nb_slot_frame = fp->slots_per_frame;
  // update thread index for received subframe
  UE->curMsg->proc.nr_slot_rx  = UE->absolute_slot % nb_slot_frame;
  UE->curMsg->proc.nr_slot_tx  = (UE->absolute_slot + duration_rx_to_tx) % nb_slot_frame;
  UE->curMsg->proc.frame_rx    = (UE->absolute_slot / nb_slot_frame) % MAX_FRAME_NUMBER;
  UE->curMsg->proc.frame_tx    = ((UE->absolute_slot + duration_rx_to_tx) / nb_slot_frame) % MAX_FRAME_NUMBER;
  UE->absolute_slot++;

  memcpy(&UE->common_vars.rxdata[0][UE->frame_parms.get_samples_slot_timestamp(UE->curMsg->proc.nr_slot_rx, &UE->frame_parms, 0)], data_in, UE->frame_parms.get_samples_per_slot(UE->curMsg->proc.nr_slot_rx, &UE->frame_parms) * sizeof(int32_t));

  // LOG_MATLAB("/mnt/c/Users/andre/OneDrive/Desktop/rxdata_ue.m", "rxdata", 1, fp->samples_per_frame, UE->common_vars.rxdata);

  if (!UE->is_synchronized) {
    // будем ждать 1 кадр сэмплов, чтоб разом в них найти синхру
      if (slot != (UE->frame_parms.slots_per_frame - 1)) {
        return;
      }
      syncData_t syncMsg = {0};
      NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
      if (UE->UE_scan_carrier) {
        // Get list of GSCN in this band for UE's bandwidth and center frequency.
        LOG_W(PHY, "UE set to scan all GSCN in current bandwidth\n");
        syncMsg.numGscn =
            get_scan_ssb_first_sc(fp->dl_CarrierFreq, fp->N_RB_DL, fp->nr_band, fp->numerology_index, syncMsg.gscnInfo);
      } else {
        LOG_W(PHY, "SSB position provided\n");
        syncMsg.gscnInfo[0] = (nr_gscn_info_t){.ssbFirstSC = fp->ssb_start_subcarrier};
        syncMsg.numGscn = 1;
      }
      syncMsg.UE = UE;
      memset(&syncMsg.proc, 0, sizeof(syncMsg.proc));
    UE_synch(&syncMsg);
    return;
  }

  // if (stream_status == STREAM_STATUS_UNSYNC) {

  // }
  /* check if MAC has sent sync request */
  // if (handle_sync_req_from_mac(UE) == 0)
  //   continue;

  if (UE->received_config_request) {
    UE->curMsg->proc.rx_slot_type = nr_ue_slot_select(&UE->nrUE_config, UE->curMsg->proc.nr_slot_rx);
    UE->curMsg->proc.tx_slot_type = nr_ue_slot_select(&UE->nrUE_config, UE->curMsg->proc.nr_slot_tx);
  } else {
    UE->curMsg->proc.rx_slot_type = NR_DOWNLINK_SLOT;
    UE->curMsg->proc.tx_slot_type = NR_DOWNLINK_SLOT;
  }
  // RX slot processing. We launch and forget.
  notifiedFIFO_elt_t *newRx = newNotifiedFIFO_elt(sizeof(nr_rxtx_thread_data_t), UE->curMsg->proc.nr_slot_tx, NULL, UE_dl_processing);
  nr_rxtx_thread_data_t *curMsgRx = (nr_rxtx_thread_data_t *)NotifiedFifoData(newRx);
  *curMsgRx = (nr_rxtx_thread_data_t){.proc = UE->curMsg->proc, .UE = UE};
  
  bool stats_printed = false;

  int ret = UE_dl_preprocessing(UE, &curMsgRx->proc, UE->tx_wait_for_dlsch, &curMsgRx->phy_data, &stats_printed);
  // if (ret != INT_MAX)
    // shiftForNextFrame = ret;
  // if (get_nrUE_params()->num_dl_actors > 0) {
  //   pushNotifiedFIFO(&UE->dl_actors[UE->curMsg->proc.nr_slot_rx % get_nrUE_params()->num_dl_actors].fifo, newRx);
  // } else {
    newRx->processingFunc(curMsgRx);
  // }

}

static void start_process_slot_tx(void* arg) {
  notifiedFIFO_elt_t *newTx = arg;
  nr_rxtx_thread_data_t *curMsgTx = NotifiedFifoData(newTx);
  int num_ul_actors = curMsgTx->UE->num_ul_actors;
  if (num_ul_actors > 0) {
    pushNotifiedFIFO(&curMsgTx->UE->ul_actors[curMsgTx->proc.nr_slot_tx % num_ul_actors].fifo, newTx);
  } else {
    newTx->processingFunc(curMsgTx);
  }
}

void processSlotTX(void *arg)
{
  // TracyCZone(ctx, true);
  nr_rxtx_thread_data_t *rxtxD = arg;
  const UE_nr_rxtx_proc_t *proc = &rxtxD->proc;
  PHY_VARS_NR_UE *UE = rxtxD->UE;
  nr_phy_data_tx_t phy_data = {0};
  bool sl_tx_action = false;

  if (UE->if_inst)
    UE->if_inst->slot_indication(UE->stack_p->mac, true);

  LOG_D(PHY, "SlotTx %d.%d => slot type %d\n", proc->frame_tx, proc->nr_slot_tx, proc->tx_slot_type);

  NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  c16_t *txp[fp->nb_antennas_tx];
  for (int i = 0; i < fp->nb_antennas_tx; i++) {
    txp[i] = UE->common_vars.txData[i] + fp->get_samples_slot_timestamp(proc->nr_slot_tx, fp, 0);
  }

  if (proc->tx_slot_type == NR_UPLINK_SLOT || proc->tx_slot_type == NR_MIXED_SLOT) {
   
      // trigger L2 to run ue_scheduler thru IF module
      // [TODO] mapping right after NR initial sync
      if (UE->if_inst != NULL && UE->if_inst->ul_indication != NULL) {
        start_meas(&UE->ue_ul_indication_stats);
        nr_uplink_indication_t ul_indication = {.module_id = UE->Mod_id,
                                                .gNB_index = proc->gNB_id,
                                                .cc_id = UE->CC_id,
                                                .frame = proc->frame_tx,
                                                .slot = proc->nr_slot_tx,
                                                .phy_data = &phy_data};

        UE->if_inst->ul_indication(UE->stack_p->mac, &ul_indication);
        stop_meas(&UE->ue_ul_indication_stats);
      }
      // dynamic_barrier_join(rxtxD->next_barrier);

      phy_procedures_nrUE_TX(UE, proc, &phy_data, txp);
    
  } else {
    // dynamic_barrier_join(rxtxD->next_barrier);
  }
  // RU_write(rxtxD, sl_tx_action, txp);
  // TracyCZoneEnd(ctx);
}
void phy_ue_tx_tick(PHY_VARS_NR_UE *UE, void *data_out, int frame, int slot) {
  NR_DL_FRAME_PARMS *fp = &UE->frame_parms;

  int clear_slot = (slot + UE->duration_rx_to_tx + 1) % fp->slots_per_frame;
  memset(&UE->common_vars.txData[0][fp->get_samples_slot_timestamp(clear_slot, fp, 0)], 0, fp->get_samples_per_slot(clear_slot, fp) * sizeof(int32_t));

  // Start TX slot processing here. It runs in parallel with RX slot processing
  // in current code, DURATION_RX_TO_TX constant is the limit to get UL data to encode from a RX slot
  notifiedFIFO_elt_t *newTx = newNotifiedFIFO_elt(sizeof(nr_rxtx_thread_data_t), 0, 0, processSlotTX);
  nr_rxtx_thread_data_t *curMsgTx = NotifiedFifoData(newTx);
  memset(curMsgTx, 0, sizeof(*curMsgTx));
  curMsgTx->proc = UE->curMsg->proc;
  // curMsgTx->writeBlockSize = writeBlockSize;
  // curMsgTx->proc.timestamp_tx = writeTimestamp;
  curMsgTx->UE = UE;
  // curMsgTx->absolute_deadline_us = absolute_deadline_us;
  // Calculate new TA based on SIB19 information for each subframe in NTN mode, if "autonomous_ta" is not enabled
  if (UE->ntn_koffset && !UE->ntn_targetcell
      && (UE->absolute_slot + UE->duration_rx_to_tx) % fp->slots_per_subframe == 0) {
    const int abs_subframe_tx = (UE->absolute_slot + UE->duration_rx_to_tx) / fp->slots_per_subframe;
    apply_ntn_timing_advance_and_doppler(UE, fp, abs_subframe_tx);
  }

  int timing_advance = UE->timing_advance;
  int hfn_rx = (UE->absolute_slot / fp->slots_per_frame) / MAX_FRAME_NUMBER;
  // apply new NTN timing information
  apply_ntn_config(UE,
                   fp,
                   hfn_rx,
                   curMsgTx->proc.frame_rx,
                   curMsgTx->proc.nr_slot_rx,
                   &UE->duration_rx_to_tx,
                   &timing_advance,
                   &UE->ntn_koffset,
                   &UE->ntn_targetcell);

  int slot_tx = curMsgTx->proc.nr_slot_tx;
  // int slot_and_frame = slot_tx + curMsgTx->proc.frame_tx * fp->slots_per_frame;
  // int next_tx_slot_and_frame = UE->absolute_slot + UE->duration_rx_to_tx + 1;
  // int wait_for_prev_slot = UE->stream_status == STREAM_STATUS_SYNCED ? 1 : 0;

  // dynamic_barrier_t *next_barrier = &UE->process_slot_tx_barriers[next_tx_slot_and_frame % NUM_PROCESS_SLOT_TX_BARRIERS];
  // curMsgTx->next_barrier = next_barrier;
  // dynamic_barrier_update(&UE->process_slot_tx_barriers[slot_and_frame % NUM_PROCESS_SLOT_TX_BARRIERS],
  //                         UE->tx_wait_for_dlsch[slot_tx] + wait_for_prev_slot,
  //                         start_process_slot_tx,
  //                         newTx);
  start_process_slot_tx(newTx);
  UE->stream_status = STREAM_STATUS_SYNCED;
  UE->tx_wait_for_dlsch[slot_tx] = 0;

  // uint64_t samples_offset = get_samples_slot_duration(fp, slot_tx, duration_rx_to_tx) - UE->N_TA_offset - timing_advance;
  // printf(">>>> slot %d slot_tx %d dur %d, off %llu\n", slot, slot_tx, duration_rx_to_tx, samples_offset);
  uint32_t slot_timestamp = (fp->get_samples_slot_timestamp(slot, fp, 0)) % fp->samples_per_frame; //  - 15408 + 122880
  uint32_t slot_samples = fp->get_samples_per_slot(slot, fp);
  UE->timing_advance_ntn = -fp->get_samples_slot_timestamp(UE->static_delay_slots, fp, 0);
  memcpy(data_out, &UE->common_vars.txData[0][slot_timestamp], slot_samples * sizeof(int32_t));
  
#if 0
  // тест синхры в аплинке
  // *((uint32_t*)data_out) = INT_MAX;
#endif
  LOG_D(PHY, "[UE %d] Copy txdata to data_out\n", UE->Mod_id);
  // if (frame == 17 && slot == 19) {
  //   LOG_MATLAB("/mnt/c/Users/andre/OneDrive/Desktop/txdata_ue.m", "txdata", 1, fp->samples_per_frame, ((c16_t**)UE->common_vars.txData));
  //   printf("done copy matlab\n");
  // }

}


static void rx_func(PHY_VARS_gNB *gNB, int frame_rx, int slot_rx)
{
  nfapi_nr_config_request_scf_t *cfg = &gNB->gNB_config;

  // RX processing
  int rx_slot_type = nr_slot_select(cfg, frame_rx, slot_rx);
  if (rx_slot_type == NR_UPLINK_SLOT || rx_slot_type == NR_MIXED_SLOT) {
    LOG_D(NR_PHY, "%d.%d Starting RX processing\n", frame_rx, slot_rx);

    // UE-specific RX processing for subframe n
    /* NR_UL_IND_t ~516 КБ: на стеке воркера -> stack overflow. Держим в куче. */
    NR_UL_IND_t *UL_INFO = calloc(1, sizeof(*UL_INFO));
    if (!UL_INFO)
      return;
    UL_INFO->frame = frame_rx;
    UL_INFO->slot = slot_rx;
    UL_INFO->module_id = gNB->Mod_id;
    UL_INFO->CC_id = gNB->CC_id;
    // Do PRACH RU processing
    UL_INFO->rach_ind.pdu_list = UL_INFO->prach_pdu_indication_list;
    L1_nr_prach_procedures(gNB, frame_rx, slot_rx, &UL_INFO->rach_ind);

    //WA: comment rotation in tx/rx
    if (gNB->phase_comp) {
      //apply the rx signal rotation here
      int soffset = (slot_rx & 3) * gNB->frame_parms.symbols_per_slot * gNB->frame_parms.ofdm_symbol_size;
      for (int bb = 0; bb < gNB->common_vars.num_beams_period; bb++) {
        for (int aa = 0; aa < gNB->frame_parms.nb_antennas_rx; aa++) {
          apply_nr_rotation_RX(&gNB->frame_parms,
                               gNB->common_vars.rxdataF[bb][aa],
                               gNB->frame_parms.symbol_rotation[1],
                               slot_rx,
                               gNB->frame_parms.N_RB_UL,
                               soffset,
                               0,
                               gNB->frame_parms.Ncp == EXTENDED ? 12 : 14);
        }
      }
    }
    
  // if (frame_rx == 18 && slot_rx == 18) {
    // LOG_MATLAB("/mnt/c/Users/andre/OneDrive/Desktop/rxdataF_gNB.m", "rxdataF", cfg->carrier_config.num_rx_ant.value, RU_RX_SLOT_DEPTH * gNB->frame_parms.symbols_per_slot *  gNB->frame_parms.ofdm_symbol_size, gNB->common_vars.rxdataF[0]);
    // printf("rxdataF gNB\n");
  // }
    phy_procedures_gNB_uespec_RX(gNB, frame_rx, slot_rx, UL_INFO);

    // Call the scheduler
    start_meas(&gNB->ul_indication_stats);
    if (gNB->if_inst && gNB->if_inst->NR_UL_indication) {
      gNB->if_inst->NR_UL_indication(gNB->mac_p, UL_INFO);
    }
    stop_meas(&gNB->ul_indication_stats);

    notifiedFIFO_elt_t *res = newNotifiedFIFO_elt(sizeof(processingData_L1_t), 0, &gNB->L1_rx_out, NULL);
    processingData_L1_t *syncMsg = NotifiedFifoData(res);
    syncMsg->gNB = gNB;
    syncMsg->frame_rx = frame_rx;
    syncMsg->slot_rx = slot_rx;
    res->key = slot_rx;
    LOG_D(NR_PHY, "Signaling completion for %d.%d (mod_slot %d) on L1_rx_out\n", frame_rx, slot_rx, slot_rx % RU_RX_SLOT_DEPTH);
    pushNotifiedFIFO(&gNB->L1_rx_out, res);
    free(UL_INFO);
  }

}

void phy_gnb_rx_tick(PHY_VARS_gNB *gNB, void *data_in, int frame, int slot) {
  RU_t *ru = gNB->RU_list[0];
  memcpy(&ru->common.rxdata[0][gNB->frame_parms.get_samples_slot_timestamp(slot, &gNB->frame_parms, 0)], data_in, gNB->frame_parms.get_samples_per_slot(slot, &gNB->frame_parms) * sizeof(int32_t));
// if (frame == 33 && slot == 9) {
//   LOG_MATLAB("/mnt/c/Users/andre/OneDrive/Desktop/rxdata_gNB.m", "rxdata", 1, gNB->frame_parms.samples_per_frame, ((c16_t**)ru->common.rxdata));
//   printf("done\n");
// }
  // do RX front-end processing (frequency-shift, dft) if needed
  int slot_type = nr_slot_select(&ru->config, frame, slot);
  if (slot_type == NR_UPLINK_SLOT || slot_type == NR_MIXED_SLOT) {
    // if (!wait_free_rx_tti(&gNB->L1_rx_out, rx_tti_busy, frame, slot))
    //   break; // nothing to wait for: we have to stop
    if (ru->feprx) {
      ru->proc.tti_rx = slot;
      ru->feprx(ru,slot);
      LOG_D(NR_PHY, "Setting %d.%d (%d) to busy\n", frame, slot, slot % RU_RX_SLOT_DEPTH);
      //LOG_M("rxdata.m","rxs",ru->common.rxdata[0],1228800,1,1);
        // gNBscopeCopy(RC.gNB[0],
        //              gNBRxdataF,
        //              ru->common.rxdataF[0],
        //              sizeof(c16_t),
        //              1,
        //              gNB->frame_parms.samples_per_slot_wCP,
        //              slot * gNB->frame_parms.samples_per_slot_wCP);

      // Do PRACH RU processing
      int prach_id = find_nr_prach_ru(ru, frame, slot, SEARCH_EXIST);
      if (prach_id >= 0) {
          LOG_D(PHY,"RU proc: frame_rx = %d, tti_rx = %d, prach_id %d\n", frame, slot, prach_id);

          // VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME( VCD_SIGNAL_DUMPER_FUNCTIONS_PHY_RU_PRACH_RX, 1 );

          // T(T_GNB_PHY_PRACH_INPUT_SIGNAL,
          //   T_INT(frame),
          //   T_INT(slot),
          //   T_INT(0),
          //   T_BUFFER(&ru->common.rxdata[0][fp->get_samples_slot_timestamp(slot - 1, fp, 0) /*-ru->N_TA_offset*/],
          //            (fp->get_samples_per_slot(slot - 1, fp) + fp->get_samples_per_slot(slot, fp)) * 4));
          RU_PRACH_list_t *p = ru->prach_list + prach_id;
          int N_dur = get_nr_prach_duration(p->fmt);

          for (int prach_oc = 0; prach_oc < p->num_prach_ocas; prach_oc++) {
            int prachStartSymbol = p->prachStartSymbol + prach_oc * N_dur;
            int beam_id = ru->prach_list[prach_id].beam ? ru->prach_list[prach_id].beam[prach_oc] : 0;
            //comment FK: the standard 38.211 section 5.3.2 has one extra term +14*N_RA_slot. This is because there prachStartSymbol is given wrt to start of the 15kHz slot or 60kHz slot. Here we work slot based, so this function is anyway only called in slots where there is PRACH. Its up to the MAC to schedule another PRACH PDU in the case there are there N_RA_slot \in {0,1}.
            rx_nr_prach_ru(ru,
                           p->fmt, // could also use format
                           p->numRA,
                           beam_id,
                           prachStartSymbol,
                           p->slot,
                           prach_oc,
                           frame,
                           slot);
        }
        free_nr_ru_prach_entry(ru,prach_id);
          // VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME(VCD_SIGNAL_DUMPER_FUNCTIONS_PHY_RU_PRACH_RX, 0);
      } // end if (prach_id >= 0)
    } // end if (ru->feprx)
  } // end if (slot_type == NR_UPLINK_SLOT || slot_type == NR_MIXED_SLOT) {

  rx_func(gNB, frame, slot);
}