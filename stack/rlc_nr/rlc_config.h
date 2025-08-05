#ifndef _RLC_CONFIG_H_
#define _RLC_CONFIG_H_

#include <stdint.h>

#define MAX_SRBS_PER_UE         (4)
#define MAX_DRBS_PER_UE         (32)  /* Maximum number of Data Radio Bearers per UE
                                       * defined for NGAP in TS 38.413 - maxnoofDRBs */

typedef enum nr_lcid_rb_type { NR_LCID_NONE = 0, NR_LCID_SRB = 1, NR_LCID_DRB = 2 } nr_lcid_rb_type;
typedef enum { RLC_MODE_NONE = 0, RLC_MODE_AM = 1, RLC_MODE_UM = 2, RLC_MODE_TM = 4 } rlc_mode_e;

typedef struct nr_lcid_rb_t {
  nr_lcid_rb_type type;
  union {
    int srb_id;
    int drb_id;
  } choice;
} nr_lcid_rb_t;

typedef struct rlc_entity_conf_s {
    rlc_mode_e mode;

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
    uint32_t ue_id;
    rlc_entity_conf_t *srb[MAX_SRBS_PER_UE];
    rlc_entity_conf_t *drb[MAX_DRBS_PER_UE];
} rlc_config_t;
#endif // _RLC_CONFIG_H_