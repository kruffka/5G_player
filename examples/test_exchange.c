// Проверка обмена ВСЕХ трёх уровней (rlc2rlc / mac2mac / phy2phy) через HAL
// на одной машине: local (loopback) и ZMQ (gNB bind + UE connect).
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "transport/exchange.h"
#include "transport/link_hal.h"
#include "transport/transport.h"

static int recv_retry(nr_link_hal_t *h, nr_hal_dir_t dir, void *buf, size_t cap,
                      uint64_t now, int timeout_ms)
{
    for (int t = 0; t < timeout_ms; t += 5) {
        int r = h->recv(h->ctx, dir, 0, 0, buf, cap, now);
        if (r != 0)
            return r;
        usleep(5000);
    }
    return 0;
}

static int run_level(nr_link_hal_t *tx, nr_link_hal_t *rx, int level, nr_hal_dir_t dir)
{
    uint8_t pkt[8192], in[8192];
    int n = -1;

    if (level == EX_RLC2RLC) {
        const char *s = "rlc-pdu-0123456789";
        n = ex_pack(EX_RLC2RLC, s, strlen(s), pkt, sizeof(pkt));
    } else if (level == EX_MAC2MAC) {
        nr_mac_tb_t tb;
        memset(&tb, 0, sizeof(tb));
        tb.rnti = 0x1234;
        tb.mcs = 16;
        tb.nrb = 10;
        tb.len = 64;
        for (int i = 0; i < 64; i++)
            tb.data[i] = (uint8_t)(i * 7);
        n = ex_pack_mac(&tb, pkt, sizeof(pkt));
    } else {
        int32_t s[8] = {1, 2, 3, 4, 5, 6, 7, 8};
        n = ex_pack_iq(s, 8, pkt, sizeof(pkt));
    }
    if (n < 0)
        return 0;
    if (tx->send(tx->ctx, dir, 0, 0, pkt, (size_t)n, 100) != 0)
        return 0;

    memset(in, 0, sizeof(in));
    int r = recv_retry(rx, dir, in, sizeof(in), 1000, 1000);
    if (r <= 0)
        return 0;

    if (level == EX_RLC2RLC) {
        const char *s = "rlc-pdu-0123456789";
        ex_msg_t m;
        if (ex_unpack(in, (size_t)r, &m) != 0 || m.level != EX_RLC2RLC)
            return 0;
        if (m.len != strlen(s) || memcmp(m.payload, s, m.len) != 0)
            return 0;
    } else if (level == EX_MAC2MAC) {
        nr_mac_tb_t tb;
        if (ex_unpack_mac(in, (size_t)r, &tb) != 0)
            return 0;
        if (tb.rnti != 0x1234 || tb.mcs != 16 || tb.nrb != 10 || tb.len != 64)
            return 0;
        for (int i = 0; i < 64; i++)
            if (tb.data[i] != (uint8_t)(i * 7))
                return 0;
    } else {
        int32_t s[8];
        if (ex_unpack_iq(in, (size_t)r, s, 8) != 8)
            return 0;
        for (int i = 0; i < 8; i++)
            if (s[i] != i + 1)
                return 0;
    }
    return 1;
}

int main(void)
{
    const int levels[3] = {EX_RLC2RLC, EX_MAC2MAC, EX_PHY2PHY};
    int pass = 0, total = 0;

    /* local: один контекст, отправка и приём на нём же */
    nr_link_hal_t *lh = nr_link_hal_create(NR_HAL_LOCAL, NULL, 0, NULL, 0);
    if (lh) {
        for (int i = 0; i < 3; i++)
            pass += run_level(lh, lh, levels[i], NR_HAL_DL);
        total += 3;
        nr_link_hal_destroy(lh);
    }

    /* zmq: gNB bind + UE connect (одна машина) */
    if (tr_has_zmq()) {
        nr_link_hal_t *gnb = nr_link_hal_create(NR_HAL_ZMQ, "tcp://127.0.0.1:5620", 1,
                                                "tcp://127.0.0.1:5621", 1);
        nr_link_hal_t *ue = nr_link_hal_create(NR_HAL_ZMQ, "tcp://127.0.0.1:5621", 0,
                                               "tcp://127.0.0.1:5620", 0);
        if (gnb && ue) {
            usleep(300000);
            for (int i = 0; i < 3; i++)
                pass += run_level(gnb, ue, levels[i], NR_HAL_DL);
            total += 3;
            nr_link_hal_destroy(gnb);
            nr_link_hal_destroy(ue);
        }
    }

    printf("exchange (rlc/mac/phy x local/zmq): %d/%d ok\n", pass, total);
    return (total > 0 && pass == total) ? 0 : 1;
}
