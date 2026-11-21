#include "pdu_codec.h"

#include <stdlib.h>
#include <string.h>

#include "stack/mac_nr/NR_PHY_INTERFACE/NR_IF_Module.h"
#include "stack/mac_nr/nr_mac_api.h"

enum { DL_MAGIC = 0x4e52444c /* "NRDL" */ };

/* ---- byte cursor (host order; x86-64 LE для одной машины/кластера) ---- */
typedef struct { uint8_t *p; size_t cap, off; int err; } bw_t;
static void w_bytes(bw_t *w, const void *d, size_t n)
{
    if (w->err || w->off + n > w->cap) { w->err = 1; return; }
    if (n) memcpy(w->p + w->off, d, n);
    w->off += n;
}
static void w_u8(bw_t *w, uint8_t v) { w_bytes(w, &v, 1); }
static void w_u16(bw_t *w, uint16_t v) { w_bytes(w, &v, 2); }
static void w_u32(bw_t *w, uint32_t v) { w_bytes(w, &v, 4); }
static void w_i32(bw_t *w, int32_t v) { w_bytes(w, &v, 4); }

typedef struct { const uint8_t *p; size_t len, off; int err; } br_t;
static void r_bytes(br_t *r, void *d, size_t n)
{
    if (r->err || r->off + n > r->len) { r->err = 1; return; }
    if (n) memcpy(d, r->p + r->off, n);
    r->off += n;
}
static uint8_t r_u8(br_t *r) { uint8_t v = 0; r_bytes(r, &v, 1); return v; }
static uint16_t r_u16(br_t *r) { uint16_t v = 0; r_bytes(r, &v, 2); return v; }
static uint32_t r_u32(br_t *r) { uint32_t v = 0; r_bytes(r, &v, 4); return v; }
static int32_t r_i32(br_t *r) { int32_t v = 0; r_bytes(r, &v, 4); return v; }

int nr_codec_pack_dl(const void *rsp_in, void *out, size_t cap)
{
    const NR_Sched_Rsp_t *rsp = (const NR_Sched_Rsp_t *)rsp_in;
    bw_t w = { (uint8_t *)out, cap, 0, 0 };
    w_u32(&w, DL_MAGIC);
    w_i32(&w, rsp->sched_response_id);
    w_i32(&w, (int32_t)rsp->module_id);
    w_u8(&w, rsp->CC_id);
    w_u16(&w, (uint16_t)rsp->frame);
    w_u16(&w, (uint16_t)rsp->slot);

    for (int cc = 0; cc < NFAPI_CC_MAX; cc++) {
        const nfapi_nr_dl_tti_request_t *dl = &rsp->DL_req[cc];
        w_u16(&w, dl->SFN);
        w_u16(&w, dl->Slot);
        w_u8(&w, dl->dl_tti_request_body.nPDUs);
        for (int i = 0; i < dl->dl_tti_request_body.nPDUs &&
                        i < NFAPI_NR_MAX_DL_TTI_PDUS; i++)
            w_bytes(&w, &dl->dl_tti_request_body.dl_tti_pdu_list[i],
                    sizeof(nfapi_nr_dl_tti_request_pdu_t));

        const nfapi_nr_tx_data_request_t *tx = &rsp->TX_req[cc];
        w_u16(&w, tx->SFN);
        w_u16(&w, tx->Slot);
        w_u16(&w, tx->Number_of_PDUs);
        for (int i = 0; i < tx->Number_of_PDUs &&
                        i < NFAPI_NR_MAX_TX_REQUEST_PDUS; i++) {
            const nfapi_nr_pdu_t *pdu = &tx->pdu_list[i];
            w_u32(&w, pdu->PDU_length);
            w_u16(&w, pdu->PDU_index);
            w_u32(&w, pdu->num_TLV);
            for (int t = 0; t < (int)pdu->num_TLV &&
                            t < NFAPI_NR_MAX_TX_REQUEST_TLV; t++) {
                const nfapi_nr_tx_data_request_tlv_t *tlv = &pdu->TLVs[t];
                /* FAPI: tag 0 — payload в value.direct, 1 — value.ptr. Любое
                 * другое значение — битый/устаревший rsp: не разыменовываем
                 * указатель, помечаем ошибку (split-упаковщик не должен
                 * читать по мусорному адресу из переиспользованной памяти). */
                if (tlv->tag > 1) {
                    w.err = 1;
                    break;
                }
                const uint8_t *src = (tlv->tag == 1)
                                         ? (const uint8_t *)tlv->value.ptr
                                         : (const uint8_t *)tlv->value.direct;
                w_u16(&w, tlv->tag);
                w_u32(&w, tlv->length);
                w_bytes(&w, src, tlv->length);
            }
        }

        const nfapi_nr_ul_tti_request_t *ul = &rsp->UL_tti_req[cc];
        w_u16(&w, ul->SFN);
        w_u16(&w, ul->Slot);
        w_u8(&w, ul->n_pdus);
        w_u8(&w, ul->rach_present);
        w_u8(&w, ul->n_ulsch);
        w_u8(&w, ul->n_ulcch);
        w_u8(&w, ul->n_group);
        for (int i = 0; i < ul->n_pdus && i < NFAPI_MAX_NUM_UL_PDU; i++)
            w_bytes(&w, &ul->pdus_list[i],
                    sizeof(nfapi_nr_ul_tti_request_number_of_pdus_t));
        for (int i = 0; i < ul->n_group && i < NFAPI_MAX_NUM_GROUPS; i++)
            w_bytes(&w, &ul->groups_list[i],
                    sizeof(nfapi_nr_ul_tti_request_number_of_groups_t));

        const nfapi_nr_ul_dci_request_t *ud = &rsp->UL_dci_req[cc];
        w_u16(&w, ud->SFN);
        w_u16(&w, ud->Slot);
        w_u8(&w, ud->numPdus);
        for (int i = 0; i < ud->numPdus && i < NFAPI_NR_MAX_NB_CORESETS; i++)
            w_bytes(&w, &ud->ul_dci_pdu_list[i],
                    sizeof(nfapi_nr_ul_dci_request_pdus_t));
    }
    return w.err ? -1 : (int)w.off;
}

int nr_codec_unpack_dl(const void *in, size_t len, void *rsp_out)
{
    NR_Sched_Rsp_t *rsp = (NR_Sched_Rsp_t *)rsp_out;
    br_t r = { (const uint8_t *)in, len, 0, 0 };
    if (r_u32(&r) != DL_MAGIC)
        return -1;
    rsp->sched_response_id = r_i32(&r);
    rsp->module_id = (module_id_t)r_i32(&r);
    rsp->CC_id = r_u8(&r);
    rsp->frame = (frame_t)r_u16(&r);
    rsp->slot = (slot_t)r_u16(&r);

    for (int cc = 0; cc < NFAPI_CC_MAX; cc++) {
        nfapi_nr_dl_tti_request_t *dl = &rsp->DL_req[cc];
        dl->SFN = r_u16(&r);
        dl->Slot = r_u16(&r);
        dl->dl_tti_request_body.nPDUs = r_u8(&r);
        if (dl->dl_tti_request_body.nPDUs > NFAPI_NR_MAX_DL_TTI_PDUS)
            return -1;
        for (int i = 0; i < dl->dl_tti_request_body.nPDUs; i++)
            r_bytes(&r, &dl->dl_tti_request_body.dl_tti_pdu_list[i],
                    sizeof(nfapi_nr_dl_tti_request_pdu_t));

        nfapi_nr_tx_data_request_t *tx = &rsp->TX_req[cc];
        tx->SFN = r_u16(&r);
        tx->Slot = r_u16(&r);
        tx->Number_of_PDUs = r_u16(&r);
        if (tx->Number_of_PDUs > NFAPI_NR_MAX_TX_REQUEST_PDUS)
            return -1;
        for (int i = 0; i < tx->Number_of_PDUs; i++) {
            nfapi_nr_pdu_t *pdu = &tx->pdu_list[i];
            pdu->PDU_length = r_u32(&r);
            pdu->PDU_index = r_u16(&r);
            pdu->num_TLV = r_u32(&r);
            for (int t = 0; t < (int)pdu->num_TLV &&
                            t < NFAPI_NR_MAX_TX_REQUEST_TLV; t++) {
                pdu->TLVs[t].tag = r_u16(&r);
                pdu->TLVs[t].length = r_u32(&r);
                if (pdu->TLVs[t].length > NFAPI_NR_MAX_TX_TLV_WORDS * 4u)
                    return -1;
                /* payload кладём в inline value.direct => tag=0 */
                r_bytes(&r, pdu->TLVs[t].value.direct, pdu->TLVs[t].length);
                pdu->TLVs[t].tag = 0;
            }
        }

        nfapi_nr_ul_tti_request_t *ul = &rsp->UL_tti_req[cc];
        ul->SFN = r_u16(&r);
        ul->Slot = r_u16(&r);
        ul->n_pdus = r_u8(&r);
        ul->rach_present = r_u8(&r);
        ul->n_ulsch = r_u8(&r);
        ul->n_ulcch = r_u8(&r);
        ul->n_group = r_u8(&r);
        if (ul->n_pdus > NFAPI_MAX_NUM_UL_PDU || ul->n_group > NFAPI_MAX_NUM_GROUPS)
            return -1;
        for (int i = 0; i < ul->n_pdus; i++)
            r_bytes(&r, &ul->pdus_list[i],
                    sizeof(nfapi_nr_ul_tti_request_number_of_pdus_t));
        for (int i = 0; i < ul->n_group; i++)
            r_bytes(&r, &ul->groups_list[i],
                    sizeof(nfapi_nr_ul_tti_request_number_of_groups_t));

        nfapi_nr_ul_dci_request_t *ud = &rsp->UL_dci_req[cc];
        ud->SFN = r_u16(&r);
        ud->Slot = r_u16(&r);
        ud->numPdus = r_u8(&r);
        if (ud->numPdus > NFAPI_NR_MAX_NB_CORESETS)
            return -1;
        for (int i = 0; i < ud->numPdus; i++)
            r_bytes(&r, &ud->ul_dci_pdu_list[i],
                    sizeof(nfapi_nr_ul_dci_request_pdus_t));
    }
    return r.err ? -1 : (int)r.off;
}

/* ======================= UL: ul_model_request_t ======================= */

enum { UL_MAGIC = 0x4e52554c /* "NRUL" */ };

/* ---------- UCI payload'ы: PUCCH format 2/3/4 и PUSCH-UCI ----------
 * В nfapi_nr_uci_t полезная нагрузка harq/sr/csi лежит в указателях на кучу
 * UE (их выделяет mac_ue_tx_tick), поэтому структуру нельзя гнать по проводу
 * «как есть»: gNB получал бы чужой адрес и делал по нему free/read (valgrind:
 * invalid free в gNB_scheduler_uci.c:1030, SIGSEGV в pickandreverse_bits).
 * После структуры кладём u16 длину + байты для каждого payload'а; длины
 * выводятся из bit_len (ceil(bit_len/8)), sr в этой модели всегда 1 бит = 1
 * байт. Формат 0/1 указателей не содержит и сериализуется как раньше. */
static size_t uci_bit_bytes(uint16_t bit_len)
{
    return bit_len ? ((size_t)bit_len + 7u) / 8u : 0;
}

/* Сериализует nfapi_nr_uci_t: для вариантов с указателями — копию структуры
 * с обнулёнными указателями, затем payload'ы harq, sr (только PUCCH 2/3/4),
 * csi. Возвращает -1 при рассогласовании bit_len и указателя. */
static int pack_uci(bw_t *w, const nfapi_nr_uci_t *uci)
{
    if (uci->pdu_type == NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE) {
        const nfapi_nr_uci_pucch_pdu_format_2_3_4_t *f =
            &uci->pucch_pdu_format_2_3_4;
        const size_t sr_bytes = f->sr.sr_bit_len ? 1u : 0u;
        const size_t harq_bytes = uci_bit_bytes(f->harq.harq_bit_len);
        const size_t csi_bytes = uci_bit_bytes(f->csi_part1.csi_part1_bit_len);
        if ((f->sr.sr_bit_len > 0) != (f->sr.sr_payload != NULL) ||
            (f->harq.harq_bit_len > 0) != (f->harq.harq_payload != NULL) ||
            (f->csi_part1.csi_part1_bit_len > 0) !=
                (f->csi_part1.csi_part1_payload != NULL))
            return -1;
        nfapi_nr_uci_t no_ptr = *uci;
        no_ptr.pucch_pdu_format_2_3_4.sr.sr_payload = NULL;
        no_ptr.pucch_pdu_format_2_3_4.harq.harq_payload = NULL;
        no_ptr.pucch_pdu_format_2_3_4.csi_part1.csi_part1_payload = NULL;
        no_ptr.pucch_pdu_format_2_3_4.csi_part2.csi_part2_payload = NULL;
        w_bytes(w, &no_ptr, sizeof(no_ptr));
        w_u16(w, (uint16_t)harq_bytes);
        if (harq_bytes) w_bytes(w, f->harq.harq_payload, harq_bytes);
        w_u16(w, (uint16_t)sr_bytes);
        if (sr_bytes) w_bytes(w, f->sr.sr_payload, sr_bytes);
        w_u16(w, (uint16_t)csi_bytes);
        if (csi_bytes) w_bytes(w, f->csi_part1.csi_part1_payload, csi_bytes);
        return w->err ? -1 : 0;
    }
    if (uci->pdu_type == NFAPI_NR_UCI_PUSCH_PDU_TYPE) {
        const nfapi_nr_uci_pusch_pdu_t *p = &uci->pusch_pdu;
        const size_t harq_bytes = uci_bit_bytes(p->harq.harq_bit_len);
        const size_t csi_bytes = uci_bit_bytes(p->csi_part1.csi_part1_bit_len);
        if ((p->harq.harq_bit_len > 0) != (p->harq.harq_payload != NULL) ||
            (p->csi_part1.csi_part1_bit_len > 0) !=
                (p->csi_part1.csi_part1_payload != NULL))
            return -1;
        nfapi_nr_uci_t no_ptr = *uci;
        no_ptr.pusch_pdu.harq.harq_payload = NULL;
        no_ptr.pusch_pdu.csi_part1.csi_part1_payload = NULL;
        no_ptr.pusch_pdu.csi_part2.csi_part2_payload = NULL;
        w_bytes(w, &no_ptr, sizeof(no_ptr));
        w_u16(w, (uint16_t)harq_bytes);
        if (harq_bytes) w_bytes(w, p->harq.harq_payload, harq_bytes);
        w_u16(w, (uint16_t)csi_bytes);
        if (csi_bytes) w_bytes(w, p->csi_part1.csi_part1_payload, csi_bytes);
        return w->err ? -1 : 0;
    }
    /* Формат 0/1: указателей в структуре нет. */
    w_bytes(w, uci, sizeof(*uci));
    return w->err ? -1 : 0;
}

/* Есть ли в запросе UCI-PDU. Нужно, чтобы не трактовать uci_list_pdu[0] как
 * валидную UCI, когда её в запросе нет: это переиспользуемая память пула. */
static bool ul_req_has_uci(const ul_model_request_t *req)
{
    for (int i = 0; i < req->nPDUs && i < NRMODEL_NR_MAX_UL_PDUS; i++)
        if (req->ul_req_body[i].PDUType == NR_MODEL_MAC_UCI_IND_PDU)
            return true;
    return false;
}

/* Читает u16 длину и ровно столько байт; длина обязана совпасть с ожидаемой
 * (ожидание считается из bit_len уже прочитанной структуры). */
static int read_uci_blob(br_t *r, size_t expect, uint8_t **out,
                         uint8_t **allocs, int *n_allocs)
{
    const uint16_t n = r_u16(r);
    if (r->err || n != expect)
        return -1;
    if (n == 0)
        return 0;
    uint8_t *p = malloc(n);
    if (p == NULL)
        return -1;
    allocs[(*n_allocs)++] = p;
    r_bytes(r, p, n);
    if (r->err)
        return -1;
    *out = p;
    return 0;
}

/* Обратная операция к pack_uci: malloc+copy payload'ов и установка
 * указателей структуры; прочие указатели (csi_part2) обнуляются. Формат 0/1
 * не трогаем — указателей там нет. */
static int unpack_uci(br_t *r, nfapi_nr_uci_t *uci,
                      uint8_t **allocs, int *n_allocs)
{
    if (uci->pdu_type == NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE) {
        nfapi_nr_uci_pucch_pdu_format_2_3_4_t *f = &uci->pucch_pdu_format_2_3_4;
        f->sr.sr_payload = NULL;
        f->harq.harq_payload = NULL;
        f->csi_part1.csi_part1_payload = NULL;
        f->csi_part2.csi_part2_payload = NULL;
        if (read_uci_blob(r, uci_bit_bytes(f->harq.harq_bit_len),
                          &f->harq.harq_payload, allocs, n_allocs) < 0)
            return -1;
        if (read_uci_blob(r, f->sr.sr_bit_len ? 1u : 0u, &f->sr.sr_payload,
                          allocs, n_allocs) < 0)
            return -1;
        if (read_uci_blob(r, uci_bit_bytes(f->csi_part1.csi_part1_bit_len),
                          &f->csi_part1.csi_part1_payload, allocs, n_allocs) < 0)
            return -1;
        return 0;
    }
    if (uci->pdu_type == NFAPI_NR_UCI_PUSCH_PDU_TYPE) {
        nfapi_nr_uci_pusch_pdu_t *p = &uci->pusch_pdu;
        p->harq.harq_payload = NULL;
        p->csi_part1.csi_part1_payload = NULL;
        p->csi_part2.csi_part2_payload = NULL;
        if (read_uci_blob(r, uci_bit_bytes(p->harq.harq_bit_len),
                          &p->harq.harq_payload, allocs, n_allocs) < 0)
            return -1;
        if (read_uci_blob(r, uci_bit_bytes(p->csi_part1.csi_part1_bit_len),
                          &p->csi_part1.csi_part1_payload, allocs, n_allocs) < 0)
            return -1;
        return 0;
    }
    return 0;
}

/* Формат UL (DESIGN_zmq_split.md §4): шапка (включая ue_crnti), затем на
 * каждый PDU — ul_request_pdu_t как есть (в нём едут PDUType/PDUSize/tb_lost
 * и поля union), но для RX-IND указатель rx_ind.pdu обнуляется: вместо него
 * на провод уходят pdu_length байт payload'а. Так gNB никогда не получает
 * чужой адрес кучи. */
int nr_codec_pack_ul(const void *req_in, void *out, size_t cap)
{
    const ul_model_request_t *req = (const ul_model_request_t *)req_in;
    bw_t w = { (uint8_t *)out, cap, 0, 0 };
    w_u32(&w, UL_MAGIC);
    w_u32(&w, req->header);
    w_u16(&w, req->SFN);
    w_u16(&w, req->Slot);
    w_u8(&w, req->nPDUs);
    w_u8(&w, req->CC_id);
    w_u32(&w, req->ue_crnti);
    for (int i = 0; i < req->nPDUs && i < NRMODEL_NR_MAX_UL_PDUS; i++) {
        const ul_request_pdu_t *body = &req->ul_req_body[i];
        if (body->PDUType == NR_MODEL_MAC_UCI_IND_PDU) {
            /* uci_list — внутренний указатель запроса (на uci_list_pdu[0]),
             * по проводу его не гоняем; unpack восстановит. */
            ul_request_pdu_t no_ptr = *body;
            no_ptr.uci_ind.uci_list = NULL;
            w_bytes(&w, &no_ptr, sizeof(no_ptr));
            continue;
        }
        if (body->PDUType != NR_MODEL_MAC_RX_IND_PDU) {
            w_bytes(&w, body, sizeof(*body));
            continue;
        }
        const nfapi_nr_rx_data_pdu_t *rx = &body->rx_ind;
        if (rx->pdu_length > MAX_ULSCH_PAYLOAD_BYTES)
            return -1;
        if (rx->pdu_length > 0 && rx->pdu == NULL)
            return -1;
        ul_request_pdu_t no_ptr = *body;
        no_ptr.rx_ind.pdu = NULL;
        w_bytes(&w, &no_ptr, sizeof(no_ptr));
        if (rx->pdu_length > 0)
            w_bytes(&w, rx->pdu, rx->pdu_length);
    }
    /* UCI: структура пишется всегда (формат wire не зависит от наличия
     * UCI-PDU), payload'ы — только когда UCI-PDU реально есть в запросе;
     * иначе uci_list_pdu[0] — переиспользованная память пула. */
    if (ul_req_has_uci(req)) {
        if (pack_uci(&w, &req->uci_list_pdu[0]) < 0)
            return -1;
    } else {
        w_bytes(&w, &req->uci_list_pdu[0], sizeof(nfapi_nr_uci_t));
    }
    w_bytes(&w, &req->ul_bler, sizeof(double));
    return w.err ? -1 : (int)w.off;
}

int nr_codec_unpack_ul(const void *in, size_t len, void *req_out)
{
    ul_model_request_t *req = (ul_model_request_t *)req_out;
    br_t r = { (const uint8_t *)in, len, 0, 0 };
    /* Payload'ы (RX-IND и UCI), уже выделенные этим вызовом: при ошибке их
     * надо освободить, иначе частично распакованный запрос течёт (DESIGN §4).
     * Максимум: NRMODEL_NR_MAX_UL_PDUS RX-IND + 3 UCI (harq/sr/csi). */
    uint8_t *allocs[NRMODEL_NR_MAX_UL_PDUS + 4] = { 0 };
    int n_allocs = 0;

    if (r_u32(&r) != UL_MAGIC)
        return -1;
    req->header = r_u32(&r);
    req->SFN = r_u16(&r);
    req->Slot = r_u16(&r);
    req->nPDUs = r_u8(&r);
    req->CC_id = r_u8(&r);
    req->ue_crnti = r_u32(&r);
    if (r.err || req->nPDUs > NRMODEL_NR_MAX_UL_PDUS)
        return -1;
    for (int i = 0; i < req->nPDUs; i++) {
        ul_request_pdu_t *body = &req->ul_req_body[i];
        r_bytes(&r, body, sizeof(*body));
        if (r.err)
            break;
        if (body->PDUType == NR_MODEL_MAC_UCI_IND_PDU) {
            /* Восстанавливаем внутренний указатель на uci_list_pdu[0] этого
             * запроса (при упаковке он был обнулён). */
            body->uci_ind.uci_list = &req->uci_list_pdu[0];
            continue;
        }
        if (body->PDUType != NR_MODEL_MAC_RX_IND_PDU)
            continue;
        nfapi_nr_rx_data_pdu_t *rx = &body->rx_ind;
        /* Указатель с провода игнорируем (при упаковке там был NULL): payload
         * выделяется заново и принадлежит запросу. */
        rx->pdu = NULL;
        if (rx->pdu_length > MAX_ULSCH_PAYLOAD_BYTES)
            goto fail;
        if (rx->pdu_length > 0) {
            uint8_t *p = malloc(rx->pdu_length);
            if (p == NULL)
                goto fail;
            allocs[n_allocs++] = p;
            r_bytes(&r, p, rx->pdu_length);
            if (r.err)
                goto fail;
            rx->pdu = p;
        }
    }
    if (r.err)
        goto fail;
    const bool has_uci = ul_req_has_uci(req);
    r_bytes(&r, &req->uci_list_pdu[0], sizeof(nfapi_nr_uci_t));
    if (r.err || (has_uci &&
                  unpack_uci(&r, &req->uci_list_pdu[0], allocs, &n_allocs) < 0))
        goto fail;
    r_bytes(&r, &req->ul_bler, sizeof(double));
    if (r.err)
        goto fail;
    /* Указатель на RNG UE не пересекает транспорт: на gNB-стороне он
     * невалиден, решение о потере UL принимает UE (tb_lost в каждом PDU). */
    req->ul_rng = NULL;
    return (int)r.off;
fail:
    for (int i = 0; i < n_allocs; i++)
        free(allocs[i]);
    return -1;
}

/* Освободить UCI payload'ы, которые mac_ue_tx_tick выделил в запросе.
 * Нужно UE-процессу split-режима после nr_codec_pack_ul: в local их
 * освобождает gNB (тот же процесс), а в split gNB освобождает свои копии,
 * созданные nr_codec_unpack_ul, поэтому UE должен освободить свои. */
void nr_codec_free_ul_uci_payloads(struct ul_model_request_s *req)
{
    if (req == NULL)
        return;
    nfapi_nr_uci_t *uci = &req->uci_list_pdu[0];
    if (uci->pdu_type == NFAPI_NR_UCI_FORMAT_2_3_4_PDU_TYPE) {
        nfapi_nr_uci_pucch_pdu_format_2_3_4_t *f = &uci->pucch_pdu_format_2_3_4;
        free(f->sr.sr_payload);
        free(f->harq.harq_payload);
        free(f->csi_part1.csi_part1_payload);
        f->sr.sr_payload = NULL;
        f->harq.harq_payload = NULL;
        f->csi_part1.csi_part1_payload = NULL;
    } else if (uci->pdu_type == NFAPI_NR_UCI_PUSCH_PDU_TYPE) {
        nfapi_nr_uci_pusch_pdu_t *p = &uci->pusch_pdu;
        free(p->harq.harq_payload);
        free(p->csi_part1.csi_part1_payload);
        p->harq.harq_payload = NULL;
        p->csi_part1.csi_part1_payload = NULL;
    }
}
