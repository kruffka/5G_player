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
 * КОНФИГ ЗАХАРДКОЖЕН: 16 UE на 12 активных сотах, 4 DL + 4 UL луча,
 * RR scheduler, FDD SSB/PRACH schedules, HARQ off, Koffset 14 мс,
 * орбита 600 км, mean_anomaly_deg = 73.547 (участок около 30° -> 90°).
 * Это копия bin/fdd_wave_16ue/configs/rr.json.
 * Аргумент argv[1] перекрывает конфиг файлом.
 */
int sync_var=-1; //!< protected by mutex \ref sync_mutex.
int config_sync_var=-1;
int sf_ahead=4;

/* FDD DL и UL расписания заданы отдельными файлами в bin/fdd_wave_16ue. */

static const char *kHardcodedConfigJson = R"JSON({
 "UEs": [
  {
   "ue_id": 0,
   "cell_id": 123,
   "latitude": 54.933393,
   "longitude": 83.175974,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
   }
  },
  {
   "ue_id": 1,
   "cell_id": 123,
   "latitude": 55.489104,
   "longitude": 82.619879,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
   }
  },
  {
   "ue_id": 2,
   "cell_id": 123,
   "latitude": 54.948791,
   "longitude": 82.394553,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
   }
  },
  {
   "ue_id": 3,
   "cell_id": 123,
   "latitude": 55.424834,
   "longitude": 83.824053,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
   }
  },
  {
   "ue_id": 4,
   "cell_id": 123,
   "latitude": 55.701796,
   "longitude": 83.179939,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 44021,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 5,
   "cell_id": 123,
   "latitude": 54.386074,
   "longitude": 82.70139,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 51940,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 6,
   "cell_id": 123,
   "latitude": 54.925177,
   "longitude": 83.938247,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 59859,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 7,
   "cell_id": 123,
   "latitude": 55.405611,
   "longitude": 81.716275,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 67778,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 8,
   "cell_id": 123,
   "latitude": 54.551741,
   "longitude": 83.544994,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 75697,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 9,
   "cell_id": 123,
   "latitude": 54.391678,
   "longitude": 83.695741,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 83616,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 10,
   "cell_id": 123,
   "latitude": 55.711038,
   "longitude": 82.399654,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 91535,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 11,
   "cell_id": 123,
   "latitude": 55.868061,
   "longitude": 82.237444,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 99454,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 12,
   "cell_id": 123,
   "latitude": 54.572798,
   "longitude": 82.024332,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 107373,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 13,
   "cell_id": 123,
   "latitude": 54.450541,
   "longitude": 81.789367,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 115292,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 14,
   "cell_id": 123,
   "latitude": 55.683852,
   "longitude": 83.95592,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 123211,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
  },
  {
   "ue_id": 15,
   "cell_id": 123,
   "latitude": 55.818999,
   "longitude": 84.169531,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 0,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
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
    "seed": 131130,
    "bler_dl": null,
    "extra_loss_mode": "lognormal",
    "sh_sigma0_db": 1.0,
    "sh_exponent": 0.5,
    "sh_tau_ms": 60.0
   }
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
    "mean_anomaly_deg": 73.547,
   "eccentricity": 0.001,
   "initial_latitude": 48.81,
   "initial_longitude": 58.73,
   "rlc_config": {
    "srb": {
     "0": {
      "mode": "TM",
      "tx_maxsize": 100000,
      "traffic_mode": 0,
      "max_retx_threshold": 8
     },
     "1": {
      "mode": "AM",
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
      "poll_pdu": -1,
      "poll_byte": -1,
      "max_retx_threshold": 8,
      "t_reassembly": 20,
      "sn_field_length": 12,
      "rx_maxsize": 100000,
      "tx_maxsize": 100000,
      "traffic_mode": 0
     }
    },
    "drb": {
     "0": {
      "mode": "AM",
      "t_reassembly": 20,
      "sn_field_length": 18,
      "rx_maxsize": 1000000,
      "tx_maxsize": 1000000,
      "traffic_mode": 1,
      "t_poll_retransmit": 35,
      "t_status_prohibit": 15,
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
     "cellSpecificKoffset_r17": 14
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
      "mode": 0,
      "n_az": 8,
      "n_el": 8,
      "eta": 0.65,
      "theta_3db_deg": 4.83,
      "sll_db": 25.0,
      "iso_extra_db": 20.0,
      "activity": "slot",
      "ewma_alpha": 0.1,
      "rsrp_report": 1,
      "csi_with_interf": 0,
      "interf_correct": 0,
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
     },
     {
      "lat": 56.781062,
      "lon": 84.371206,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.449772,
      "lon": 81.684773,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.857601,
      "lon": 86.165522,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.200238,
      "lon": 80.176735,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 55.988305,
      "lon": 85.87534,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 55.325819,
      "lon": 79.732274,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.825437,
      "lon": 80.567095,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.373437,
      "lon": 85.517801,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.573403,
      "lon": 79.779619,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 55.601802,
      "lon": 86.226136,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.40798,
      "lon": 84.603822,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.827788,
      "lon": 81.218911,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.449079,
      "lon": 80.950836,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.757124,
      "lon": 85.153352,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.178347,
      "lon": 83.198534,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 55.214005,
      "lon": 86.570353,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.110528,
      "lon": 86.106886,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.94485,
      "lon": 79.37561,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.064346,
      "lon": 82.781244,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.190424,
      "lon": 82.403337,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.7497,
      "lon": 85.714786,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.054297,
      "lon": 83.505296,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.075176,
      "lon": 79.683299,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.161288,
      "lon": 83.99146,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.468978,
      "lon": 86.504646,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.070005,
      "lon": 82.055433,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.452237,
      "lon": 80.051726,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 55.695908,
      "lon": 79.320953,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.386557,
      "lon": 85.328263,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.197481,
      "lon": 81.606165,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.039891,
      "lon": 84.227366,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.81817,
      "lon": 79.825415,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.827028,
      "lon": 80.426359,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.190845,
      "lon": 79.428464,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.342894,
      "lon": 86.288829,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 55.95604,
      "lon": 86.638292,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.139287,
      "lon": 84.781822,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.824989,
      "lon": 86.908151,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.071246,
      "lon": 81.32809,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 55.314498,
      "lon": 78.964569,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.443876,
      "lon": 80.215699,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.72837,
      "lon": 85.932566,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 55.567883,
      "lon": 86.981123,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.561819,
      "lon": 79.024712,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.021164,
      "lon": 84.947233,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.199485,
      "lon": 80.807321,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.554815,
      "lon": 82.803209,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.721198,
      "lon": 86.441061,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.539843,
      "lon": 83.604353,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.079221,
      "lon": 86.837552,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 52.68144,
      "lon": 83.138979,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 52.688903,
      "lon": 82.419794,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.112391,
      "lon": 85.569332,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.068042,
      "lon": 80.599447,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 55.178497,
      "lon": 87.317485,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 53.360822,
      "lon": 86.050131,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.564727,
      "lon": 81.999902,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.443778,
      "lon": 79.264399,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.931012,
      "lon": 78.614026,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 56.0641,
      "lon": 78.902355,
      "beam": 3,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 52.669656,
      "lon": 83.856324,
      "beam": 0,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 57.51985,
      "lon": 84.403032,
      "beam": 1,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 54.434828,
      "lon": 87.239683,
      "beam": 2,
      "time_s": -1,
      "active": false
     },
     {
      "lat": 52.692015,
      "lon": 81.698989,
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
    "cellSpecificKoffset_r17": 14,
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
    "ul_full_buffer": false,
    "cell_schedule_file": "/home/kruffka/5g_player/bin/fdd_wave_16ue/configs/genesis.sched.fdd.dl.json",
    "beam_mac_hyst_db": 3.0,
    "prach_delta_ms": 2.0,
    "prach_gate_by_schedule": 1,
    "cell_hop_policy": "rr",
    "cell_schedule_file_ul": "/home/kruffka/5g_player/bin/fdd_wave_16ue/configs/genesis.sched.fdd.ul.json"
   }
  }
 ]
}
)JSON";

/* Загрузчик читает конфиг из файла (parse_json_file), поэтому захардкоженный
 * JSON материализуем во /tmp с pid. Пути двух FDD расписаний остаются такими,
 * как заданы в конфиге. */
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
    /* Встроенный конфиг совпадает с 16-UE FDD RR профилем. */
    sched_path.clear();
    std::string path = write_tmp("cfg", kHardcodedConfigJson);
    if (path.empty()) return std::string();
    LOG_I(TEST_MAC, "hardcoded config materialized: %s\n", path.c_str());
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
