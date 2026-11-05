#include <iostream>
#include <string>
#include <cstdio>
#include <cstring>
#include <unistd.h>
#include "sim/simulation_controller.h"
#include "log.h"

#ifdef ENABLE_GUI
#include "gui/gui.h"
#endif

/* UE-parallelisation lives on the C-model side (src/sim/model.c):
 *  - the thread pool is created once in nr_model_init()  (SIM_UE_THREADS env),
 *  - every TTI the per-UE MAC RX/TX is submitted as one task per UE and the
 *    calling thread blocks on a task_ans_t barrier (join_task_ans), so the
 *    next TTI never starts before ALL UEs of the current one finished.
 * This file only drives the SimulationController and, for reference, reports
 * the pool shape; teardown (abortTpool -> join worker threads) is done by
 * SimulationController::shutdown()/~SimulationController().
 *
 * КОНФИГ ЗАХАРДКОЖЕН (вместе с расписанием): двухпериодное SSB/PRACH
 * N=64, A=12, B=4, T_ssb=160 мс, T_prach=80 мс, c_ssb=8, c_prach=24 слота,
 * Δ=2 мс, k_offset=2 мс, гейт Msg1 по prach-фазе, discovery_report=1,
 * UE on_ms=200. Источник — configs/hop_prach/T9_N64_a12_b4_ssb160_tp80_s0.json
 * и его *.sched.json. Аргумент argv[1] по-прежнему перекрывает конфиг файлом.
 */
int sync_var=-1; //!< protected by mutex \ref sync_mutex.
int config_sync_var=-1;
int sf_ahead=4;

static const char *kHardcodedScheduleJson = R"JSON(
{"slot_ms": 0.125, "phases": [{"slots": 8, "type": "bc", "cells": [0, 1, 2, 3]}, {"slots": 8, "type": "bc", "cells": [8, 9, 10, 11]}, {"slots": 8, "type": "bc", "cells": [16, 17, 18, 19]}, {"slots": 8, "type": "bc", "cells": [24, 25, 26, 27]}, {"slots": 8, "type": "bc", "cells": [32, 33, 34, 35]}, {"slots": 8, "type": "bc", "cells": [40, 41, 42, 43]}, {"slots": 8, "type": "bc", "cells": [48, 49, 50, 51]}, {"slots": 8, "type": "bc", "cells": [56, 57, 58, 59]}, {"slots": 16, "type": "data", "cells": [0, 1, 2, 3]}, {"slots": 24, "type": "prach", "cells": [0, 1, 2, 3]}, {"slots": 24, "type": "prach", "cells": [4, 5, 6, 7]}, {"slots": 24, "type": "prach", "cells": [8, 9, 10, 11]}, {"slots": 24, "type": "prach", "cells": [12, 13, 14, 15]}, {"slots": 24, "type": "prach", "cells": [16, 17, 18, 19]}, {"slots": 24, "type": "prach", "cells": [20, 21, 22, 23]}, {"slots": 24, "type": "prach", "cells": [24, 25, 26, 27]}, {"slots": 24, "type": "prach", "cells": [28, 29, 30, 31]}, {"slots": 24, "type": "prach", "cells": [32, 33, 34, 35]}, {"slots": 24, "type": "prach", "cells": [36, 37, 38, 39]}, {"slots": 24, "type": "prach", "cells": [40, 41, 42, 43]}, {"slots": 24, "type": "prach", "cells": [44, 45, 46, 47]}, {"slots": 24, "type": "prach", "cells": [48, 49, 50, 51]}, {"slots": 24, "type": "prach", "cells": [52, 53, 54, 55]}, {"slots": 24, "type": "prach", "cells": [56, 57, 58, 59]}, {"slots": 24, "type": "prach", "cells": [60, 61, 62, 63]}, {"slots": 80, "type": "data", "cells": [4, 5, 6, 7]}, {"slots": 80, "type": "data", "cells": [8, 9, 10, 11]}, {"slots": 16, "type": "data", "cells": [0, 1, 2, 3]}, {"slots": 8, "type": "bc", "cells": [4, 5, 6, 7]}, {"slots": 8, "type": "bc", "cells": [12, 13, 14, 15]}, {"slots": 8, "type": "bc", "cells": [20, 21, 22, 23]}, {"slots": 8, "type": "bc", "cells": [28, 29, 30, 31]}, {"slots": 8, "type": "bc", "cells": [36, 37, 38, 39]}, {"slots": 8, "type": "bc", "cells": [44, 45, 46, 47]}, {"slots": 8, "type": "bc", "cells": [52, 53, 54, 55]}, {"slots": 8, "type": "bc", "cells": [60, 61, 62, 63]}, {"slots": 16, "type": "data", "cells": [4, 5, 6, 7]}, {"slots": 24, "type": "prach", "cells": [0, 1, 2, 3]}, {"slots": 24, "type": "prach", "cells": [4, 5, 6, 7]}, {"slots": 24, "type": "prach", "cells": [8, 9, 10, 11]}, {"slots": 24, "type": "prach", "cells": [12, 13, 14, 15]}, {"slots": 24, "type": "prach", "cells": [16, 17, 18, 19]}, {"slots": 24, "type": "prach", "cells": [20, 21, 22, 23]}, {"slots": 24, "type": "prach", "cells": [24, 25, 26, 27]}, {"slots": 24, "type": "prach", "cells": [28, 29, 30, 31]}, {"slots": 24, "type": "prach", "cells": [32, 33, 34, 35]}, {"slots": 24, "type": "prach", "cells": [36, 37, 38, 39]}, {"slots": 24, "type": "prach", "cells": [40, 41, 42, 43]}, {"slots": 24, "type": "prach", "cells": [44, 45, 46, 47]}, {"slots": 24, "type": "prach", "cells": [48, 49, 50, 51]}, {"slots": 24, "type": "prach", "cells": [52, 53, 54, 55]}, {"slots": 24, "type": "prach", "cells": [56, 57, 58, 59]}, {"slots": 24, "type": "prach", "cells": [60, 61, 62, 63]}, {"slots": 80, "type": "data", "cells": [8, 9, 10, 11]}, {"slots": 80, "type": "data", "cells": [0, 1, 2, 3]}, {"slots": 16, "type": "data", "cells": [4, 5, 6, 7]}]}
)JSON";

static const char *kHardcodedConfigJson = R"JSON(
{
    "UEs": [
        {
            "ue_id": 0,
            "cell_id": 123,
            "latitude": 54.942868,
            "longitude": 83.167263,
            "rlc_config": {
                "srb": {
                    "0": {
                        "mode": "TM",
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    },
                    "1": {
                        "mode": "AM",
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8,
                        "t_reassembly": 35,
                        "sn_field_length": 12,
                        "rx_maxsize": 100000,
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    }
                },
                "drb": {
                    "0": {
                        "mode": "AM",
                        "t_reassembly": 35,
                        "sn_field_length": 18,
                        "rx_maxsize": 1000000,
                        "tx_maxsize": 1000000,
                        "traffic_mode": "cbr",
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8,
                        "traffic_rate_pps": 550,
                        "traffic_pkt_size": 1500,
                        "traffic_pkt_size_min": 100
                    }
                }
            },
            "mac_config": {
                "dl_CarrierFreq": 19051680000,
                "N_RB_DL": 66,
                "numerology": 3,
                "rlf_watchdog_slots": 8000
            },
            "channel_model": {
                "static": false,
                "sinr_dl_db": 1.5,
                "sinr_ul_db": 1.5,
                "mcs_dl": -1,
                "mcs_ul": -1,
                "seed": 12345,
                "bler_dl": null,
                "extra_loss_mode": "lognormal",
                "sh_sigma0_db": 1.0,
                "sh_exponent": 0.5,
                "sh_tau_ms": 60.0
            },
            "on_ms": 200
        },
        {
            "ue_id": 1,
            "cell_id": 123,
            "latitude": 55.323109,
            "longitude": 82.79167,
            "rlc_config": {
                "srb": {
                    "0": {
                        "mode": "TM",
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    },
                    "1": {
                        "mode": "AM",
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8,
                        "t_reassembly": 35,
                        "sn_field_length": 12,
                        "rx_maxsize": 100000,
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    }
                },
                "drb": {
                    "0": {
                        "mode": "AM",
                        "t_reassembly": 35,
                        "sn_field_length": 18,
                        "rx_maxsize": 1000000,
                        "tx_maxsize": 1000000,
                        "traffic_mode": "cbr",
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8,
                        "traffic_rate_pps": 550,
                        "traffic_pkt_size": 1500,
                        "traffic_pkt_size_min": 100
                    }
                }
            },
            "mac_config": {
                "dl_CarrierFreq": 19051680000,
                "N_RB_DL": 66,
                "numerology": 3,
                "rlf_watchdog_slots": 8000
            },
            "channel_model": {
                "static": false,
                "sinr_dl_db": 1.5,
                "sinr_ul_db": 1.5,
                "mcs_dl": -1,
                "mcs_ul": -1,
                "seed": 12352,
                "static_loss_db": 1.5,
                "bler_dl": null,
                "extra_loss_mode": "lognormal",
                "sh_sigma0_db": 1.0,
                "sh_exponent": 0.5,
                "sh_tau_ms": 60.0
            },
            "on_ms": 200
        },
        {
            "ue_id": 2,
            "cell_id": 123,
            "latitude": 54.952675,
            "longitude": 82.411979,
            "rlc_config": {
                "srb": {
                    "0": {
                        "mode": "TM",
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    },
                    "1": {
                        "mode": "AM",
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8,
                        "t_reassembly": 35,
                        "sn_field_length": 12,
                        "rx_maxsize": 100000,
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    }
                },
                "drb": {
                    "0": {
                        "mode": "AM",
                        "t_reassembly": 35,
                        "sn_field_length": 18,
                        "rx_maxsize": 1000000,
                        "tx_maxsize": 1000000,
                        "traffic_mode": "cbr",
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8,
                        "traffic_rate_pps": 550,
                        "traffic_pkt_size": 1500,
                        "traffic_pkt_size_min": 100
                    }
                }
            },
            "mac_config": {
                "dl_CarrierFreq": 19051680000,
                "N_RB_DL": 66,
                "numerology": 3,
                "rlf_watchdog_slots": 8000
            },
            "channel_model": {
                "static": false,
                "sinr_dl_db": 1.5,
                "sinr_ul_db": 1.5,
                "mcs_dl": -1,
                "mcs_ul": -1,
                "seed": 12359,
                "static_loss_db": 3.0,
                "bler_dl": null,
                "extra_loss_mode": "lognormal",
                "sh_sigma0_db": 1.0,
                "sh_exponent": 0.5,
                "sh_tau_ms": 60.0
            },
            "on_ms": 200
        },
        {
            "ue_id": 3,
            "cell_id": 123,
            "latitude": 55.310565,
            "longitude": 83.552321,
            "rlc_config": {
                "srb": {
                    "0": {
                        "mode": "TM",
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    },
                    "1": {
                        "mode": "AM",
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8,
                        "t_reassembly": 35,
                        "sn_field_length": 12,
                        "rx_maxsize": 100000,
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    }
                },
                "drb": {
                    "0": {
                        "mode": "AM",
                        "t_reassembly": 35,
                        "sn_field_length": 18,
                        "rx_maxsize": 1000000,
                        "tx_maxsize": 1000000,
                        "traffic_mode": "cbr",
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8,
                        "traffic_rate_pps": 550,
                        "traffic_pkt_size": 1500,
                        "traffic_pkt_size_min": 100
                    }
                }
            },
            "mac_config": {
                "dl_CarrierFreq": 19051680000,
                "N_RB_DL": 66,
                "numerology": 3,
                "rlf_watchdog_slots": 8000
            },
            "channel_model": {
                "static": false,
                "sinr_dl_db": 1.5,
                "sinr_ul_db": 1.5,
                "mcs_dl": -1,
                "mcs_ul": -1,
                "seed": 12366,
                "static_loss_db": 4.5,
                "bler_dl": null,
                "extra_loss_mode": "lognormal",
                "sh_sigma0_db": 1.0,
                "sh_exponent": 0.5,
                "sh_tau_ms": 60.0
            },
            "on_ms": 200
        }
    ],
    "gNBs": [
        {
            "gNB_id": 0,
            "cell_id": 123,
            "altitude_km": 600.0,
            "inclination_deg": 56.0,
            "raan_deg": 8.302,
            "arg_perigee_deg": 0.0,
            "mean_anomaly_deg": 74.636,
            "eccentricity": 0.001,
            "initial_latitude": 48.81,
            "initial_longitude": 58.73,
            "rlc_config": {
                "srb": {
                    "0": {
                        "mode": "TM",
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    },
                    "1": {
                        "mode": "AM",
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8,
                        "t_reassembly": 35,
                        "sn_field_length": 12,
                        "rx_maxsize": 100000,
                        "tx_maxsize": 100000,
                        "traffic_mode": 0
                    }
                },
                "drb": {
                    "0": {
                        "mode": "AM",
                        "t_reassembly": 35,
                        "sn_field_length": 18,
                        "rx_maxsize": 1000000,
                        "tx_maxsize": 1000000,
                        "traffic_mode": 1,
                        "t_poll_retransmit": 45,
                        "t_status_prohibit": 0,
                        "poll_pdu": -1,
                        "poll_byte": -1,
                        "max_retx_threshold": 8
                    }
                }
            },
            "mac_config": {
                "dl_min_mcs": 0,
                "dl_max_mcs": 16,
                "ul_min_mcs": 0,
                "ul_max_mcs": 16,
                "id": 12345,
                "numerology": 3,
                "minRXTXTIME": 6,
                "ssb_bitmap": "ff",
                "enable_TCI": 0,
                "scc": {
                    "physCellId": 123,
                    "n_TimingAdvanceOffset": 0,
                    "ssbSubcarrierSpacing": 3,
                    "absoluteFrequencySSB": 1667520,
                    "dl_frequencyBand": 512,
                    "dl_absoluteFrequencyPointA": 1666944,
                    "dl_offsetToCarrier": 0,
                    "dl_subcarrierSpacing": 3,
                    "dl_carrierBandwidth": 66,
                    "initialDLBWPlocationAndBandwidth": 17875,
                    "initialDLBWPsubcarrierSpacing": 3,
                    "initialDLBWPcontrolResourceSetZero": 2,
                    "initialDLBWPsearchSpaceZero": 0,
                    "ul_frequencyBand": 512,
                    "ul_absoluteFrequencyPointA": 2087500,
                    "ul_offsetToCarrier": 0,
                    "ul_subcarrierSpacing": 3,
                    "ul_carrierBandwidth": 66,
                    "pMax": 20,
                    "initialULBWPlocationAndBandwidth": 17875,
                    "initialULBWPsubcarrierSpacing": 3,
                    "prach_ConfigurationIndex": 170,
                    "prach_msg1_FDM": 0,
                    "prach_msg1_FrequencyStart": 0,
                    "zeroCorrelationZoneConfig": 0,
                    "preambleReceivedTargetPower": -100,
                    "preambleTransMax": 6,
                    "powerRampingStep": 1,
                    "ra_ResponseWindow": 7,
                    "ssb_perRACH_OccasionAndCB_PreamblesPerSSB_PR": 4,
                    "ssb_perRACH_OccasionAndCB_PreamblesPerSSB": 15,
                    "ra_ContentionResolutionTimer": 7,
                    "rsrp_ThresholdSSB": 19,
                    "prach_RootSequenceIndex_PR": 1,
                    "prach_RootSequenceIndex": 1,
                    "msg1_SubcarrierSpacing": 3,
                    "restrictedSetConfig": 0,
                    "msg3_DeltaPreamble": 1,
                    "p0_NominalWithGrant": -90,
                    "pucchGroupHopping": 0,
                    "hoppingId": 40,
                    "p0_nominal": -90,
                    "ssb_periodicityServingCell": 5,
                    "dmrs_TypeA_Position": 0,
                    "subcarrierSpacing": 3,
                    "referenceSubcarrierSpacing": 3,
                    "dl_UL_TransmissionPeriodicity": 0,
                    "nrofDownlinkSlots": 0,
                    "nrofDownlinkSymbols": 0,
                    "nrofUplinkSlots": 0,
                    "nrofUplinkSymbols": 0,
                    "ssPBCH_BlockPower": -25,
                    "cellSpecificKoffset_r17": 2
                },
                "sib1_tda": 1,
                "pdsch_AntennaPorts": {
                    "N1": 1,
                    "N2": 1,
                    "XP": 1
                },
                "pusch_AntennaPorts": 1,
                "do_CSIRS": 0,
                "do_SRS": 0,
                "force_256qam_off": false,
                "force_UL256qam_off": false,
                "use_deltaMCS": true,
                "maxMIMO_layers": 4,
                "disable_harq": true,
                "timer_config": {
                    "sr_ProhibitTimer": 64,
                    "sr_TransMax": 64,
                    "sr_ProhibitTimer_v1700": 192,
                    "t300": 1000,
                    "t301": 1000,
                    "t310": 1000,
                    "n310": 1,
                    "t311": 30000,
                    "n311": 1,
                    "t319": 1000
                },
                "num_dlharq": 32,
                "num_ulharq": 32,
                "dl_harq_rounds": 4,
                "ul_harq_rounds": 4,
                "adaptive_mcs_dl": true,
                "adaptive_mcs_ul": true,
                "dl_bler_lower": 0.05,
                "dl_bler_upper": 0.15,
                "ul_bler_lower": 0.05,
                "ul_bler_upper": 0.15,
                "nb_bfw": [
                    2,
                    2
                ],
                "bw_list": [
                    10,
                    20,
                    40
                ],
                "num_agg_level_candidates": [
                    0,
                    0,
                    5,
                    2,
                    1
                ],
                "beam_config": {
                    "num_beams": 4,
                    "duration_slots": 80,
                    "beam_hopping_mode": 3,
                    "beam_hopping_period_slots": 1280,
                    "beam_hopping_max_active": 4,
                    "sdm": {
                        "mode": 1,
                        "n_az": 8,
                        "n_el": 8,
                        "eta": 0.65,
                        "theta_3db_deg": 4.83,
                        "sll_db": 25.0,
                        "iso_extra_db": 20.0,
                        "activity": "slot",
                        "ewma_alpha": 0.1,
                        "rsrp_report": 1,
                        "csi_with_interf": 1,
                        "interf_correct": 1,
                        "beam_hyst_db": 3.0,
                        "fallback_radius_km": 75.9
                    }
                },
                "beam_cells": [
                    {
                        "lat": 54.942868,
                        "lon": 83.167263,
                        "beam": 0,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 55.323109,
                        "lon": 82.79167,
                        "beam": 1,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 54.952675,
                        "lon": 82.411979,
                        "beam": 2,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 55.310565,
                        "lon": 83.552321,
                        "beam": 3,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 55.691229,
                        "lon": 83.177332,
                        "beam": 0,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 54.572876,
                        "lon": 82.788079,
                        "beam": 1,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 54.928418,
                        "lon": 83.920508,
                        "beam": 2,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 55.330937,
                        "lon": 82.029075,
                        "beam": 3,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 54.561157,
                        "lon": 83.536126,
                        "beam": 0,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 55.701802,
                        "lon": 82.409196,
                        "beam": 1,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 54.57999,
                        "lon": 82.038153,
                        "beam": 2,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 55.675903,
                        "lon": 83.943355,
                        "beam": 3,
                        "time_s": -1,
                        "active": true
                    },
                    {
                        "lat": 55.293341,
                        "lon": 84.310767,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.957804,
                        "lon": 81.654911,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.070332,
                        "lon": 82.795384,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.19162,
                        "lon": 83.157525,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.544867,
                        "lon": 84.282047,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 55.707584,
                        "lon": 81.639217,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.05697,
                        "lon": 83.56907,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.200653,
                        "lon": 82.41467,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.909363,
                        "lon": 84.671462,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 55.334017,
                        "lon": 81.264799,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.178053,
                        "lon": 83.89841,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.078865,
                        "lon": 82.019685,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.582466,
                        "lon": 81.286598,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 55.65586,
                        "lon": 84.707002,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.205119,
                        "lon": 81.670089,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.038817,
                        "lon": 84.340469,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 55.271476,
                        "lon": 85.066753,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.958226,
                        "lon": 80.896319,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.436466,
                        "lon": 83.18775,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 53.819873,
                        "lon": 82.784606,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.524045,
                        "lon": 85.025598,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 55.708547,
                        "lon": 80.867665,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.447795,
                        "lon": 82.406317,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.159989,
                        "lon": 84.637088,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 53.808986,
                        "lon": 83.52046,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.082536,
                        "lon": 81.24225,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.420269,
                        "lon": 83.966992,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 53.826263,
                        "lon": 82.046934,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.885742,
                        "lon": 85.419881,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 55.332319,
                        "lon": 80.499108,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.204989,
                        "lon": 80.924027,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.015913,
                        "lon": 85.109314,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.580279,
                        "lon": 80.533667,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 55.631144,
                        "lon": 85.468014,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 53.793636,
                        "lon": 84.254261,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.454221,
                        "lon": 81.622977,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 53.828127,
                        "lon": 81.307683,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.399245,
                        "lon": 84.743767,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 55.245015,
                        "lon": 85.82003,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.953916,
                        "lon": 80.136464,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.81431,
                        "lon": 82.799228,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.137466,
                        "lon": 85.373323,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 53.437728,
                        "lon": 83.148102,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.800139,
                        "lon": 83.586404,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 54.498734,
                        "lon": 85.766542,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 53.445979,
                        "lon": 82.417274,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.081314,
                        "lon": 80.463359,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 55.704662,
                        "lon": 80.094818,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 53.77386,
                        "lon": 84.985779,
                        "beam": 0,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.823538,
                        "lon": 82.009967,
                        "beam": 1,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 53.42505,
                        "lon": 83.877027,
                        "beam": 2,
                        "time_s": -1,
                        "active": false
                    },
                    {
                        "lat": 56.455711,
                        "lon": 80.838017,
                        "beam": 3,
                        "time_s": -1,
                        "active": false
                    }
                ],
                "redcap": {
                    "cellBarredRedCap1Rx_r17": 0,
                    "cellBarredRedCap2Rx_r17": 0,
                    "intraFreqReselectionRedCap_r17": 1
                },
                "do_SINR": true,
                "cellSpecificKoffset_r17": 2,
                "keep_ue_stats_on_rlf": true,
                "disable_rlf": false,
                "ntn_delay_mode": "dynamic",
                "ntn_ephemeris": {
                    "kmac_r17": 1,
                    "ntn_UlSyncValidityDuration_r17": 10,
                    "ta_Common_r17": 0,
                    "ta_CommonDrift_r17": 0,
                    "ta_CommonDriftVariant_r17": 0
                },
                "csi_feedback_mode": "delayed_quantized",
                "pred_mode": "eph_kalman",
                "pred_q_db2_per_slot": 0.00417,
                "pred_margin_z": 0.0,
                "pred_mcs_rule": "risk",
                "pred_bler_target": 0.05,
                "csi_report_period_slots": 0,
                "ul_pred_enable": false,
                "ul_full_buffer": false,
                "risk_aware_pf": 0,
                "cell_schedule_file": "/home/kruffka/5g_player/configs/hop_prach/T9_N64_a12_b4_ssb160_tp80_s0.sched.json",
                "beam_mac_hyst_db": 3.0,
                "prach_delta_ms": 2.0,
                "prach_gate_by_schedule": 1,
                "discovery_report": 1
            }
        }
    ]
}
)JSON";

/* Загрузчик читает конфиг из файла (parse_json_file), поэтому захардкоженные
 * JSON материализуем во /tmp с pid: конфиг и расписание, а в тексте конфига
 * подменяем путь cell_schedule_file на временный файл расписания. */
static std::string write_tmp(const std::string &suffix, const std::string &data) {
    std::string path = "/tmp/test_mac_" + suffix + "_" + std::to_string((long)getpid()) + ".json";
    FILE *f = fopen(path.c_str(), "wb");
    if (!f) {
        LOG_E(TEST_MAC, "cannot write %s\n", path.c_str());
        return std::string();
    }
    fwrite(data.data(), 1, data.size(), f);
    fclose(f);
    return path;
}

static std::string materialize_hardcoded_config(std::string &sched_path) {
    sched_path = write_tmp("sched", kHardcodedScheduleJson);
    if (sched_path.empty()) return std::string();
    std::string cfg = kHardcodedConfigJson;
    const std::string old_path = "/home/kruffka/5g_player/configs/hop_prach/T9_N64_a12_b4_ssb160_tp80_s0.sched.json";
    size_t pos = cfg.find(old_path);
    if (pos == std::string::npos) {
        LOG_E(TEST_MAC, "schedule path not found in hardcoded config\n");
        return std::string();
    }
    cfg.replace(pos, old_path.size(), sched_path);
    std::string path = write_tmp("cfg", cfg);
    LOG_I(TEST_MAC, "hardcoded config materialized: %s (schedule %s)\n",
          path.c_str(), sched_path.c_str());
    return path;
}

int main(int argc, char *argv[]) {
    LOG_I(TEST_MAC, "5G Player starting...\n");

    bool temp_config = false;
    std::string sched_path;
    std::string config_path;
    if (argc > 1) {
        config_path = argv[1];
    } else {
        config_path = materialize_hardcoded_config(sched_path);
        if (config_path.empty()) return -1;
        temp_config = true;
    }

#ifdef ENABLE_GUI
    // Запуск GUI (неблокирующий)
    LOG_I(TEST_MAC, "Starting GUI...\n");
    main_gui(config_path.data());
#else

    // Инициализация симуляции
    auto& simulator = SimulationController::getInstance();
    if (!simulator.initialize(config_path)) {
        LOG_E(TEST_MAC, "Failed to initialize simulation\n");
        if (temp_config) {
            std::remove(config_path.c_str());
            if (!sched_path.empty()) std::remove(sched_path.c_str());
        }
        return -1;
    }

    LOG_I(TEST_MAC, "UE thread pool: %d worker(s) configured\n",
          simulator.getUEThreadCount());

    // Режим без GUI - консольное управление
    LOG_I(TEST_MAC, "Starting in console mode...\n");

    simulator.start();
    simulator.resume();

    // Простой консольный интерфейс
    std::cout << "5G Simulation running. Commands: p=pause, r=resume, s=step, q=quit\n";

    std::string command;
    while (true) {
        std::cout << "> ";
        std::getline(std::cin, command);

        if (command == "q" || command == "quit") break;
        else if (command == "p" || command == "pause") simulator.pause();
        else if (command == "r" || command == "resume") simulator.resume();
        else if (command == "s" || command == "step") simulator.step();
        else if (command == "t" || command == "toggle") simulator.togglePause();
        else if (command == "1") simulator.setSpeed(1);
        else if (command == "0.5") simulator.setSpeed(0.5);
        else if (command == "0.25") simulator.setSpeed(0.25);
        else std::cout << "Unknown command\n";

        std::cout << "Ticks: " << simulator.getTicksCompleted()
                  << ", Paused: " << (simulator.isPaused() ? "Yes" : "No")
                  << ", Speed: " << simulator.getSpeed() << "x"
                  << ", Stop at tick: " << simulator.getTargetTick() << "\n";
    }

    simulator.shutdown(); // stops the sim thread + aborts the UE thread pool
#endif

    if (temp_config) {
        std::remove(config_path.c_str());
        if (!sched_path.empty()) std::remove(sched_path.c_str());
    }
    LOG_I(TEST_MAC, "5G Player shutting down...\n");
    return 0;
}
