#ifndef _RRC_PROC_H_
#define _RRC_PROC_H_

void nr_rrc_ue_prepare_RRCSetupRequest(const void *stack_p);

void nr_rrc_gnb_proc_msg3_send_msg4(const void *stack_p,
                                    void *UE,
                                    char *buffer_pP,
                                    const unsigned int tb_sizeP);
#endif // _RRC_PROC_H_