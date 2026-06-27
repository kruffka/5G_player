#ifndef _RRC_PROC_H_
#define _RRC_PROC_H_

void nr_rrc_ue_prepare_RRCSetupRequest(const void *stack_p);

void nr_rrc_gnb_proc_msg3_send_msg4(const void *stack_p,
                                    void *UE,
                                    char *buffer_pP,
                                    const unsigned int tb_sizeP);

void nr_rrc_ue_decode_ccch(const void *stack_p, void *UE_p, uint8_t * sdu, const uint8_t sdu_size);

void nr_rrc_ue_decode_NR_BCCH_BCH_Message(struct nr_ue_stack_s *stack_p,
                                          const uint32_t phycellid,
                                          uint8_t *const bufferP,
                                          const uint8_t buffer_len);

void nr_rrc_ue_decode_NR_BCCH_DL_SCH_Message(struct nr_ue_stack_s *stack_p,
                                             uint8_t *const Sdu,
                                             const uint8_t Sdu_len);
#endif // _RRC_PROC_H_