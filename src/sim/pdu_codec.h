#ifndef NR_PDU_CODEC_H
#define NR_PDU_CODEC_H

#include <stddef.h>

/* Компактный wire-кодек mac2mac для модели: сериализует ТОЛЬКО «живые» PDU и
 * реальные bytes TLV, а не огромные inline-буферы NR_Sched_Rsp_t (5 МБ).
 * Распаковка кладёт payload в value.direct (tag=0), поэтому указатели не нужны. */
int nr_codec_pack_dl(const void *rsp, void *out, size_t cap);
int nr_codec_unpack_dl(const void *in, size_t len, void *rsp);

int nr_codec_pack_ul(const void *req, void *out, size_t cap);
/* Распаковка UL: для PDU типа NR_MODEL_MAC_RX_IND_PDU payload (pdu_length
 * байт) копируется в свежий malloc и кладётся в rx_ind.pdu. UCI payload'ы
 * (PUCCH format 2/3/4: harq/sr/csi_part1; PUSCH-UCI: harq/csi) тоже
 * копируются в свежие malloc'и и ставятся в указатели nfapi_nr_uci_t.
 * Владение payload'ами переходит к запросу: RX-IND освобождает
 * mac_gnb_rx_tick() (как и payload, выделенный mac_ue_tx_tick в local-режиме),
 * UCI — существующий путь handle_nr_uci_* в gNB.
 * При любой ошибке (битый буфер, pdu_length > MAX_ULSCH_PAYLOAD_BYTES,
 * длины UCI не сходятся с bit_len) уже выделенные payload'ы освобождаются,
 * возвращается -1; такой запрос доставлять в стек нельзя. */
int nr_codec_unpack_ul(const void *in, size_t len, void *req);

/* Освободить UCI payload'ы (harq/sr/csi_part1 PUCCH 2/3/4, harq/csi PUSCH),
 * которые mac_ue_tx_tick выделил внутри запроса. В local их освобождает gNB
 * (тот же процесс); в split gNB освобождает свои копии, созданные
 * nr_codec_unpack_ul, поэтому UE обязан освободить свои после упаковки.
 * Для запросов без UCI-PDU — no-op. */
struct ul_model_request_s;
void nr_codec_free_ul_uci_payloads(struct ul_model_request_s *req);

#endif /* NR_PDU_CODEC_H */
