#ifndef _MAC_CONFIG_H_
#define _MAC_CONFIG_H_

#include <stdint.h>
#include <stdbool.h>
#include "stack/mac_nr/NR_MAC_COMMON/platform_types.h"

typedef struct nr_pdsch_AntennaPorts_t {
  int N1;
  int N2;
  int XP;
} nr_pdsch_AntennaPorts_t;

typedef struct nr_mac_timers {
  int sr_ProhibitTimer;
  int sr_TransMax;
  int sr_ProhibitTimer_v1700;
  int t300;
  int t301;
  int t310;
  int n310;
  int t311;
  int n311;
  int t319;
} nr_mac_timers_t;

typedef struct nr_redcap_config {
  int8_t cellBarredRedCap1Rx_r17;
  int8_t cellBarredRedCap2Rx_r17;
  uint8_t intraFreqReselectionRedCap_r17;
} nr_redcap_config_t;
typedef struct mac_config_s {
    uint32_t id;
    int numerology; // scs

    int sib1_tda;
    nr_pdsch_AntennaPorts_t pdsch_AntennaPorts;
    int pusch_AntennaPorts;
    int minRXTXTIME;
    int do_CSIRS;
    int do_SRS;
    bool force_256qam_off;
    bool force_UL256qam_off;
    bool use_deltaMCS;
    int maxMIMO_layers;
    bool disable_harq;
    nr_mac_timers_t timer_config;
    int num_dlharq;
    int num_ulharq;
    /// beamforming weight matrix size
    int nb_bfw[2];
    int32_t *bw_list;
    int num_agg_level_candidates[NUM_PDCCH_AGG_LEVELS];
    nr_redcap_config_t *redcap;
    bool do_SINR;
} gnb_mac_config_t;
#endif // _MAC_CONFIG_H_
