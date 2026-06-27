#ifndef _RLC_CONFIG_H_
#define _RLC_CONFIG_H_

#include <stdint.h>

#define MAX_SRBS_PER_INST         (4)
#define MAX_DRBS_PER_INST         (32)  /* Maximum number of Data Radio Bearers per UE
                                       * defined for NGAP in TS 38.413 - maxnoofDRBs */

typedef enum nr_lcid_rb_type { NR_LCID_NONE = 0, NR_LCID_SRB = 1, NR_LCID_DRB = 2 } nr_lcid_rb_type;
typedef enum { RLC_MODE_AM = 0, RLC_MODE_UM = 1, RLC_MODE_TM = 2 } rlc_mode_e;

typedef struct nr_lcid_rb_t {
  nr_lcid_rb_type type;
  union {
    int srb_id;
    int drb_id;
  } choice;
} nr_lcid_rb_t;

typedef enum {
    TRAFFIC_OFF,
    TRAFFIC_FULL_LOAD,
    TRAFFIC_POISSON,
    TRAFFIC_POISSON_PARETO
} traffic_mode_t;
typedef struct rlc_entity_conf_s {
    rlc_mode_e mode;
    traffic_mode_t traffic_mode;

    /* AM */
    int t_poll_retransmit;
    int t_status_prohibit;
    int poll_pdu;
    int poll_byte;
    int max_retx_threshold;

    /* AM/UM */
    int t_reassembly;
    int sn_field_length;
    int rx_maxsize;

    /* AM/UM/TM */
    int tx_maxsize;  
} rlc_entity_conf_t;

typedef struct rlc_config_s {
    uint32_t id;
    rlc_entity_conf_t *srb[MAX_SRBS_PER_INST];
    rlc_entity_conf_t *drb[MAX_DRBS_PER_INST];
} rlc_config_t;
#endif // _RLC_CONFIG_H_