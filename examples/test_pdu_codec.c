// Round-trip компактного mac2mac-кодека: заполняем NR_Sched_Rsp_t (DL_req +
// TX_req + TLV payload), pack -> unpack -> сверяем поля. 5-МБ inline TLV не
// шлём: на проводе только length байт.
// UL: ul_model_request_t с реальным RX-IND PDU и payload'ом (куча): tb_lost,
// ue_crnti и сами байты обязаны пережить pack/unpack; отдельно проверяем
// отказ на pdu_length > MAX_ULSCH_PAYLOAD_BYTES.
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim/pdu_codec.h"
#include "stack/mac_nr/NR_PHY_INTERFACE/NR_IF_Module.h"
#include "stack/mac_nr/nr_mac_api.h"

enum { UL_PAYLOAD_BYTES = 300 };

int main(void)
{
    NR_Sched_Rsp_t *a = calloc(1, sizeof(NR_Sched_Rsp_t));
    NR_Sched_Rsp_t *b = calloc(1, sizeof(NR_Sched_Rsp_t));
    if (!a || !b) {
        printf("pdu_codec: alloc failed\n");
        return 1;
    }

    a->sched_response_id = 7;
    a->module_id = 0;
    a->CC_id = 1;
    a->frame = 10;
    a->slot = 3;

    a->DL_req[0].SFN = 10;
    a->DL_req[0].Slot = 3;
    a->DL_req[0].dl_tti_request_body.nPDUs = 1;
    a->DL_req[0].dl_tti_request_body.dl_tti_pdu_list[0].PDUType = 0;
    a->DL_req[0].dl_tti_request_body.dl_tti_pdu_list[0].PDUSize = 123;

    a->TX_req[0].SFN = 10;
    a->TX_req[0].Slot = 3;
    a->TX_req[0].Number_of_PDUs = 1;
    nfapi_nr_pdu_t *pdu = &a->TX_req[0].pdu_list[0];
    pdu->PDU_length = 100;
    pdu->PDU_index = 0;
    pdu->num_TLV = 1;
    pdu->TLVs[0].tag = 0;
    pdu->TLVs[0].length = 50;
    for (int i = 0; i < 50; i++)
        ((uint8_t *)pdu->TLVs[0].value.direct)[i] = (uint8_t)(i * 3);

    const size_t cap = 1 << 20;
    uint8_t *buf = malloc(cap);
    int n = nr_codec_pack_dl(a, buf, cap);
    if (n < 0) {
        printf("pdu_codec: pack failed\n");
        return 1;
    }
    int r = nr_codec_unpack_dl(buf, (size_t)n, b);
    if (r < 0) {
        printf("pdu_codec: unpack failed\n");
        return 1;
    }

    int ok = 1;
    if (b->sched_response_id != 7 || b->frame != 10 || b->slot != 3 || b->CC_id != 1)
        ok = 0;
    if (b->DL_req[0].dl_tti_request_body.nPDUs != 1 ||
        b->DL_req[0].dl_tti_request_body.dl_tti_pdu_list[0].PDUType != 0 ||
        b->DL_req[0].dl_tti_request_body.dl_tti_pdu_list[0].PDUSize != 123)
        ok = 0;
    if (b->TX_req[0].Number_of_PDUs != 1 ||
        b->TX_req[0].pdu_list[0].TLVs[0].length != 50)
        ok = 0;
    for (int i = 0; i < 50; i++)
        if (((uint8_t *)b->TX_req[0].pdu_list[0].TLVs[0].value.direct)[i] !=
            (uint8_t)(i * 3))
            ok = 0;

    printf("pdu_codec DL round-trip: %s (wire=%d bytes, struct=%zu)\n",
           ok ? "OK" : "FAIL", n, sizeof(NR_Sched_Rsp_t));

    /* ---- UL: ul_model_request_t ---- */
    ul_model_request_t *ra = calloc(1, sizeof(ul_model_request_t));
    ul_model_request_t *rb = calloc(1, sizeof(ul_model_request_t));
    ra->header = 0xC0FFEE;
    ra->SFN = 10;
    ra->Slot = 3;
    ra->nPDUs = 2;
    ra->CC_id = 1;
    ra->ue_crnti = 0x1234;
    ra->ul_bler = 0.05;

    /* PDU 0: не-RX PDU (старые проверки PDUType/PDUSize). */
    ra->ul_req_body[0].PDUType = 2;
    ra->ul_req_body[0].PDUSize = 42;

    /* PDU 1: реальный RX-IND с payload'ом в куче (как из mac_ue_tx_tick). */
    uint8_t *ul_payload = malloc(UL_PAYLOAD_BYTES);
    for (int i = 0; i < UL_PAYLOAD_BYTES; i++)
        ul_payload[i] = (uint8_t)(i * 7 + 1);
    ul_request_pdu_t *src = &ra->ul_req_body[1];
    src->PDUType = NR_MODEL_MAC_RX_IND_PDU;
    src->PDUSize = sizeof(nfapi_nr_rx_data_pdu_t);
    src->tb_lost = 1;
    src->rx_ind.handle = 77;
    src->rx_ind.harq_id = 3;
    src->rx_ind.rnti = 0x4567;
    src->rx_ind.pdu_length = UL_PAYLOAD_BYTES;
    src->rx_ind.pdu = ul_payload;

    int un = nr_codec_pack_ul(ra, buf, cap);
    uint8_t *wire_copy = un > 0 ? malloc((size_t)un) : NULL;
    if (wire_copy)
        memcpy(wire_copy, buf, (size_t)un);
    int ur = un > 0 ? nr_codec_unpack_ul(buf, (size_t)un, rb) : -1;
    int uok = un > 0 && ur > 0 && rb->header == 0xC0FFEE && rb->SFN == 10 &&
              rb->Slot == 3 && rb->nPDUs == 2 && rb->CC_id == 1 &&
              rb->ue_crnti == 0x1234 && rb->ul_bler == 0.05 && rb->ul_rng == NULL;
    if (rb->ul_req_body[0].PDUType != 2 || rb->ul_req_body[0].PDUSize != 42 ||
        rb->ul_req_body[0].tb_lost != 0)
        uok = 0;
    ul_request_pdu_t *dst = &rb->ul_req_body[1];
    if (dst->PDUType != NR_MODEL_MAC_RX_IND_PDU ||
        dst->PDUSize != sizeof(nfapi_nr_rx_data_pdu_t) || dst->tb_lost != 1 ||
        dst->rx_ind.handle != 77 || dst->rx_ind.harq_id != 3 ||
        dst->rx_ind.rnti != 0x4567 ||
        dst->rx_ind.pdu_length != UL_PAYLOAD_BYTES || dst->rx_ind.pdu == NULL)
        uok = 0;
    /* payload — свежая копия на приёмной стороне, а не указатель отправителя */
    if (dst->rx_ind.pdu == ul_payload)
        uok = 0;
    if (dst->rx_ind.pdu != NULL)
        for (int i = 0; i < UL_PAYLOAD_BYTES; i++)
            if (dst->rx_ind.pdu[i] != (uint8_t)(i * 7 + 1))
                uok = 0;

    printf("pdu_codec UL round-trip: %s (wire=%d bytes, struct=%zu, payload=%d)\n",
           uok ? "OK" : "FAIL", un, sizeof(ul_model_request_t), UL_PAYLOAD_BYTES);

    /* ---- UL errors: pdu_length > MAX_ULSCH_PAYLOAD_BYTES и NULL+length ---- */
    ul_model_request_t *bad = calloc(1, sizeof(ul_model_request_t));
    bad->header = 0xC0FFEE;
    bad->nPDUs = 1;
    bad->ul_req_body[0].PDUType = NR_MODEL_MAC_RX_IND_PDU;
    bad->ul_req_body[0].PDUSize = sizeof(nfapi_nr_rx_data_pdu_t);
    bad->ul_req_body[0].rx_ind.pdu_length = MAX_ULSCH_PAYLOAD_BYTES + 1;
    bad->ul_req_body[0].rx_ind.pdu = ul_payload; /* длина отсекается до чтения */
    int bad_pack = nr_codec_pack_ul(bad, buf, cap);
    bad->ul_req_body[0].rx_ind.pdu_length = 10;
    bad->ul_req_body[0].rx_ind.pdu = NULL;
    int null_pack = nr_codec_pack_ul(bad, buf, cap);

    /* unpack: портим pdu_length в копии валидного wire-буфера на MAX+1 -> отказ.
     * PDU 1 начинается после шапки и PDU 0 (оба пишутся как ul_request_pdu_t),
     * смещение pdu_length считаем от layout'а структуры, а не литералом. */
    const size_t hdr_len = 3 * sizeof(uint32_t) + 2 * sizeof(uint16_t) +
                           2 * sizeof(uint8_t); /* MAGIC,header,ue_crnti + SFN,Slot + nPDUs,CC_id */
    const size_t length_off = hdr_len + sizeof(ul_request_pdu_t) +
                              offsetof(ul_request_pdu_t, rx_ind) +
                              offsetof(nfapi_nr_rx_data_pdu_t, pdu_length);
    const uint32_t huge_len = MAX_ULSCH_PAYLOAD_BYTES + 1;
    int bad_unpack = 0;
    if (wire_copy) {
        memcpy(wire_copy + length_off, &huge_len, sizeof(huge_len));
        ul_model_request_t *rb_bad = calloc(1, sizeof(ul_model_request_t));
        bad_unpack = nr_codec_unpack_ul(wire_copy, (size_t)un, rb_bad);
        free(rb_bad);
    }
    int eok = bad_pack == -1 && null_pack == -1 && bad_unpack == -1;
    printf("pdu_codec UL errors: %s (oversized pack=%d, NULL+len pack=%d, "
           "oversized unpack=%d)\n", eok ? "OK" : "FAIL", bad_pack, null_pack,
           bad_unpack);

    /* ---- UCI PUCCH format 2/3/4: harq 9 бит (2 B) + sr (1 B) + csi 19 бит (3 B) ----
     * mac_ue_tx_tick кладёт payload'ы в кучу и ссылки в nfapi_nr_uci_t;
     * codec обязан передать байты, а не указатели (иначе gNB делает invalid
     * free/read — valgrind gNB_scheduler_uci.c). */
    ul_model_request_t *ua = calloc(1, sizeof(ul_model_request_t));
    ul_model_request_t *ub = calloc(1, sizeof(ul_model_request_t));
    ua->header = 0xC0FFEE;
    ua->SFN = 11;
    ua->Slot = 4;
    ua->nPDUs = 1;
    ua->CC_id = 0;
    ua->ue_crnti = 0x1234;
    ua->ul_req_body[0].PDUType = NR_MODEL_MAC_UCI_IND_PDU;
    ua->ul_req_body[0].PDUSize = sizeof(nfapi_nr_uci_indication_t);
    ua->ul_req_body[0].uci_ind.sfn = 11;
    ua->ul_req_body[0].uci_ind.slot = 4;
    ua->ul_req_body[0].uci_ind.num_ucis = 1;
    ua->ul_req_body[0].uci_ind.uci_list = &ua->uci_list_pdu[0];
    nfapi_nr_uci_t *uci = &ua->uci_list_pdu[0];
    uci->pdu_type = NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE;
    uci->pdu_size = sizeof(nfapi_nr_uci_pucch_pdu_format_2_3_4_t);
    nfapi_nr_uci_pucch_pdu_format_2_3_4_t *uf = &uci->pucch_pdu_format_2_3_4;
    uf->pduBitmap = 0x7; /* sr | harq | csi_part1 */
    uf->rnti = 0x4567;
    uf->pucch_format = 2;
    uf->harq.harq_bit_len = 9;
    uf->harq.harq_crc = 0;
    uf->harq.harq_payload = malloc(2);
    uf->harq.harq_payload[0] = 0xA5;
    uf->harq.harq_payload[1] = 0x01;
    uf->sr.sr_bit_len = 1;
    uf->sr.sr_payload = malloc(1);
    uf->sr.sr_payload[0] = 1;
    uf->csi_part1.csi_part1_bit_len = 19;
    uf->csi_part1.csi_part1_crc = 0;
    uf->csi_part1.csi_part1_payload = malloc(3);
    for (int i = 0; i < 3; i++)
        uf->csi_part1.csi_part1_payload[i] = (uint8_t)(0x10 + i);

    int ci_n = nr_codec_pack_ul(ua, buf, cap);
    int ci_r = ci_n > 0 ? nr_codec_unpack_ul(buf, (size_t)ci_n, ub) : -1;
    int ci_ok = 0;
    if (ci_r > 0) {
        /* codec уже восстановил внутренний uci_list на uci_list_pdu[0];
         * fix-up как в gnb_ul_phase_split идемпотентен */
        int fix_ok = ub->ul_req_body[0].uci_ind.uci_list == &ub->uci_list_pdu[0];
        ub->ul_req_body[0].uci_ind.uci_list = &ub->uci_list_pdu[0];
        nfapi_nr_uci_t *ru = &ub->uci_list_pdu[0];
        nfapi_nr_uci_pucch_pdu_format_2_3_4_t *rf = &ru->pucch_pdu_format_2_3_4;
        ci_ok = fix_ok && ub->nPDUs == 1 && ub->ue_crnti == 0x1234 &&
                ub->ul_req_body[0].PDUType == NR_MODEL_MAC_UCI_IND_PDU &&
                ru->pdu_type == NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE &&
                ru->pdu_size == sizeof(nfapi_nr_uci_pucch_pdu_format_2_3_4_t) &&
                rf->pduBitmap == 0x7 && rf->rnti == 0x4567 &&
                rf->harq.harq_bit_len == 9 && rf->harq.harq_payload != NULL &&
                rf->sr.sr_bit_len == 1 && rf->sr.sr_payload != NULL &&
                rf->csi_part1.csi_part1_bit_len == 19 &&
                rf->csi_part1.csi_part1_payload != NULL &&
                rf->csi_part2.csi_part2_payload == NULL;
        if (rf->harq.harq_payload != NULL && rf->sr.sr_payload != NULL &&
            rf->csi_part1.csi_part1_payload != NULL) {
            /* payload — свежие копии, а не указатели отправителя */
            if (rf->harq.harq_payload == uf->harq.harq_payload ||
                rf->harq.harq_payload[0] != 0xA5 ||
                rf->harq.harq_payload[1] != 0x01 ||
                rf->sr.sr_payload[0] != 1 ||
                rf->csi_part1.csi_part1_payload[0] != 0x10 ||
                rf->csi_part1.csi_part1_payload[1] != 0x11 ||
                rf->csi_part1.csi_part1_payload[2] != 0x12)
                ci_ok = 0;
        } else {
            ci_ok = 0;
        }
        free(rf->harq.harq_payload);
        free(rf->sr.sr_payload);
        free(rf->csi_part1.csi_part1_payload);
    }
    printf("pdu_codec UCI round-trip: %s (wire=%d bytes)\n", ci_ok ? "OK" : "FAIL",
           ci_n);

    /* ---- UCI без payload'ов (pduBitmap=0): указатели обязаны быть NULL ---- */
    ul_model_request_t *uc = calloc(1, sizeof(ul_model_request_t));
    ul_model_request_t *ud = calloc(1, sizeof(ul_model_request_t));
    uc->header = 0xC0FFEE;
    uc->nPDUs = 1;
    uc->ul_req_body[0].PDUType = NR_MODEL_MAC_UCI_IND_PDU;
    uc->ul_req_body[0].PDUSize = sizeof(nfapi_nr_uci_indication_t);
    uc->ul_req_body[0].uci_ind.num_ucis = 1;
    uc->ul_req_body[0].uci_ind.uci_list = &uc->uci_list_pdu[0];
    uc->uci_list_pdu[0].pdu_type = NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE;
    uc->uci_list_pdu[0].pdu_size = sizeof(nfapi_nr_uci_pucch_pdu_format_2_3_4_t);
    int no_n = nr_codec_pack_ul(uc, buf, cap);
    int no_r = no_n > 0 ? nr_codec_unpack_ul(buf, (size_t)no_n, ud) : -1;
    int no_ok = 0;
    if (no_r > 0) {
        nfapi_nr_uci_t *nru = &ud->uci_list_pdu[0];
        nfapi_nr_uci_pucch_pdu_format_2_3_4_t *nrf = &nru->pucch_pdu_format_2_3_4;
        no_ok = nru->pdu_type == NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE &&
                nrf->pduBitmap == 0 && nrf->harq.harq_bit_len == 0 &&
                nrf->sr.sr_bit_len == 0 && nrf->csi_part1.csi_part1_bit_len == 0 &&
                nrf->harq.harq_payload == NULL && nrf->sr.sr_payload == NULL &&
                nrf->csi_part1.csi_part1_payload == NULL &&
                nrf->csi_part2.csi_part2_payload == NULL;
    }
    printf("pdu_codec UCI empty-payload: %s (wire=%d bytes)\n", no_ok ? "OK" : "FAIL",
           no_n);

    /* ---- UCI errors: рассогласование bit_len <-> указатель -> pack -1 ---- */
    ul_model_request_t *ubad = calloc(1, sizeof(ul_model_request_t));
    ubad->header = 0xC0FFEE;
    ubad->nPDUs = 1;
    ubad->ul_req_body[0].PDUType = NR_MODEL_MAC_UCI_IND_PDU;
    ubad->ul_req_body[0].PDUSize = sizeof(nfapi_nr_uci_indication_t);
    ubad->uci_list_pdu[0].pdu_type = NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE;
    ubad->uci_list_pdu[0].pdu_size = sizeof(nfapi_nr_uci_pucch_pdu_format_2_3_4_t);
    nfapi_nr_uci_pucch_pdu_format_2_3_4_t *bf = &ubad->uci_list_pdu[0].pucch_pdu_format_2_3_4;
    bf->harq.harq_bit_len = 9; /* bit_len>0, указателя нет */
    int uci_null_pack = nr_codec_pack_ul(ubad, buf, cap);
    bf->harq.harq_bit_len = 0;
    bf->sr.sr_bit_len = 0;
    bf->sr.sr_payload = malloc(1); /* указатель есть, bit_len==0 */
    int uci_ptr_pack = nr_codec_pack_ul(ubad, buf, cap);
    free(bf->sr.sr_payload);
    int uci_err_ok = uci_null_pack == -1 && uci_ptr_pack == -1;
    printf("pdu_codec UCI errors: %s (bit_len>0/NULL=%d, ptr/bit_len==0=%d)\n",
           uci_err_ok ? "OK" : "FAIL", uci_null_pack, uci_ptr_pack);

    /* ua-владелец payload'ов: в local их освобождает gNB, здесь — тест */
    free(uf->harq.harq_payload);
    free(uf->sr.sr_payload);
    free(uf->csi_part1.csi_part1_payload);
    free(ua);
    free(ub);
    free(uc);
    free(ud);
    free(ubad);

    free(wire_copy);
    free(rb->ul_req_body[1].rx_ind.pdu);
    free(ul_payload);
    free(bad);
    free(ra);
    free(rb);
    free(a);
    free(b);
    free(buf);
    return (ok && uok && eok && ci_ok && no_ok && uci_err_ok) ? 0 : 1;
}
