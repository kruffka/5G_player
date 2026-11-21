// End-to-end: реальные mac2mac-структуры (NR_Sched_Rsp_t / ul_model_request_t)
// компактно упакованы и прогнаны через ZMQ HAL на одной машине (gNB bind, UE
// connect). Проверяем DL и UL.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "sim/pdu_codec.h"
#include "stack/mac_nr/NR_PHY_INTERFACE/NR_IF_Module.h"
#include "stack/mac_nr/nr_mac_api.h"
#include "transport/link_hal.h"

static int recv_retry(nr_link_hal_t *h, nr_hal_dir_t dir, void *buf, size_t cap,
                      uint64_t now, int ms)
{
    for (int t = 0; t < ms; t += 5) {
        int r = h->recv(h->ctx, dir, 0, 0, buf, cap, now);
        if (r != 0)
            return r;
        usleep(5000);
    }
    return 0;
}

int main(void)
{
    nr_link_hal_t *gnb = nr_link_hal_create(NR_HAL_ZMQ, "tcp://127.0.0.1:5630", 1,
                                            "tcp://127.0.0.1:5631", 1);
    nr_link_hal_t *ue = nr_link_hal_create(NR_HAL_ZMQ, "tcp://127.0.0.1:5631", 0,
                                           "tcp://127.0.0.1:5630", 0);
    if (!gnb || !ue) {
        printf("mac2mac_zmq: HAL create failed\n");
        return 1;
    }
    usleep(300000);

    const size_t cap = 4u << 20;
    uint8_t *wire = malloc(cap);
    NR_Sched_Rsp_t *a = calloc(1, sizeof(NR_Sched_Rsp_t));
    NR_Sched_Rsp_t *b = calloc(1, sizeof(NR_Sched_Rsp_t));
    ul_model_request_t *ra = calloc(1, sizeof(ul_model_request_t));
    ul_model_request_t *rb = calloc(1, sizeof(ul_model_request_t));

    /* ---- DL: gNB -> UE ---- */
    a->sched_response_id = 7;
    a->frame = 10;
    a->slot = 3;
    a->CC_id = 1;
    a->DL_req[0].dl_tti_request_body.nPDUs = 1;
    a->DL_req[0].dl_tti_request_body.dl_tti_pdu_list[0].PDUType = 0;
    a->TX_req[0].Number_of_PDUs = 1;
    a->TX_req[0].pdu_list[0].PDU_length = 100;
    a->TX_req[0].pdu_list[0].num_TLV = 1;
    a->TX_req[0].pdu_list[0].TLVs[0].tag = 0;
    a->TX_req[0].pdu_list[0].TLVs[0].length = 50;
    for (int i = 0; i < 50; i++)
        ((uint8_t *)a->TX_req[0].pdu_list[0].TLVs[0].value.direct)[i] = (uint8_t)(i * 3);

    int n = nr_codec_pack_dl(a, wire, cap);
    gnb->send(gnb->ctx, NR_HAL_DL, 0, 0, wire, (size_t)n, 100);
    int r = recv_retry(ue, NR_HAL_DL, wire, cap, 1000, 2000);
    int dl_ok = 0;
    if (r > 0 && nr_codec_unpack_dl(wire, (size_t)r, b) >= 0) {
        dl_ok = b->sched_response_id == 7 && b->frame == 10 && b->slot == 3 &&
                b->TX_req[0].Number_of_PDUs == 1 &&
                b->TX_req[0].pdu_list[0].TLVs[0].length == 50;
        for (int i = 0; i < 50; i++)
            if (((uint8_t *)b->TX_req[0].pdu_list[0].TLVs[0].value.direct)[i] !=
                (uint8_t)(i * 3))
                dl_ok = 0;
    }

    /* ---- UL: UE -> gNB ---- */
    enum { UL_PAYLOAD_BYTES = 256 };
    uint8_t *ul_payload = malloc(UL_PAYLOAD_BYTES);
    for (int i = 0; i < UL_PAYLOAD_BYTES; i++)
        ul_payload[i] = (uint8_t)(i * 5 + 3);
    ra->header = 0xC0FFEE;
    ra->SFN = 10;
    ra->Slot = 3;
    ra->nPDUs = 2;
    ra->CC_id = 1;
    ra->ue_crnti = 0x1234;
    /* PDU 0: прежняя проверка не-RX PDU. */
    ra->ul_req_body[0].PDUType = 2;
    ra->ul_req_body[0].PDUSize = 42;
    /* PDU 1: реальный RX-IND с payload'ом в куче: над ZMQ байты и флаги
     * (tb_lost/ue_crnti) должны дойти, а указатель — не протечь. */
    ra->ul_req_body[1].PDUType = NR_MODEL_MAC_RX_IND_PDU;
    ra->ul_req_body[1].PDUSize = sizeof(nfapi_nr_rx_data_pdu_t);
    ra->ul_req_body[1].tb_lost = 1;
    ra->ul_req_body[1].rx_ind.harq_id = 5;
    ra->ul_req_body[1].rx_ind.rnti = 0x2345;
    ra->ul_req_body[1].rx_ind.pdu_length = UL_PAYLOAD_BYTES;
    ra->ul_req_body[1].rx_ind.pdu = ul_payload;
    ra->ul_bler = 0.05;
    n = nr_codec_pack_ul(ra, wire, cap);
    if (n > 0)
        ue->send(ue->ctx, NR_HAL_UL, 0, 0, wire, (size_t)n, 100);
    r = recv_retry(gnb, NR_HAL_UL, wire, cap, 1000, 2000);
    int ul_ok = 0;
    if (r > 0 && nr_codec_unpack_ul(wire, (size_t)r, rb) >= 0) {
        ul_ok = rb->nPDUs == 2 && rb->CC_id == 1 && rb->ue_crnti == 0x1234 &&
                rb->ul_bler == 0.05 &&
                rb->ul_req_body[0].PDUType == 2 &&
                rb->ul_req_body[0].PDUSize == 42 &&
                rb->ul_req_body[1].PDUType == NR_MODEL_MAC_RX_IND_PDU &&
                rb->ul_req_body[1].tb_lost == 1 &&
                rb->ul_req_body[1].rx_ind.harq_id == 5 &&
                rb->ul_req_body[1].rx_ind.rnti == 0x2345 &&
                rb->ul_req_body[1].rx_ind.pdu_length == UL_PAYLOAD_BYTES &&
                rb->ul_req_body[1].rx_ind.pdu != NULL;
        for (int i = 0; i < UL_PAYLOAD_BYTES; i++)
            if (rb->ul_req_body[1].rx_ind.pdu == NULL ||
                rb->ul_req_body[1].rx_ind.pdu[i] != (uint8_t)(i * 5 + 3))
                ul_ok = 0;
    }

    printf("mac2mac ZMQ: DL %s, UL %s\n", dl_ok ? "OK" : "FAIL",
           ul_ok ? "OK" : "FAIL");

    free(rb->ul_req_body[1].rx_ind.pdu);
    free(ul_payload);
    free(ra);
    free(rb);
    free(wire);
    nr_link_hal_destroy(gnb);
    nr_link_hal_destroy(ue);
    return (dl_ok && ul_ok) ? 0 : 1;
}
