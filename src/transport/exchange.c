#include "exchange.h"

#include <string.h>

enum { EX_HDR = 3 }; /* level(1) + len(2) */

int ex_pack(uint8_t level, const void *payload, size_t len, void *out, size_t cap)
{
    if (out == NULL || len > 0xffff || cap < EX_HDR + len)
        return -1;
    uint8_t *p = out;
    p[0] = level;
    p[1] = (uint8_t)(len & 0xff);
    p[2] = (uint8_t)((len >> 8) & 0xff);
    if (len)
        memcpy(p + EX_HDR, payload, len);
    return (int)(EX_HDR + len);
}

int ex_unpack(const void *in, size_t in_len, ex_msg_t *msg)
{
    if (in == NULL || msg == NULL || in_len < EX_HDR)
        return -1;
    const uint8_t *p = in;
    uint16_t len = (uint16_t)(p[1] | ((uint16_t)p[2] << 8));
    if (in_len < (size_t)EX_HDR + len)
        return -1;
    msg->level = p[0];
    msg->len = len;
    msg->payload = p + EX_HDR;
    return 0;
}

int ex_pack_mac(const nr_mac_tb_t *tb, void *out, size_t cap)
{
    if (tb == NULL)
        return -1;
    return ex_pack(EX_MAC2MAC, tb, sizeof(*tb), out, cap);
}

int ex_unpack_mac(const void *in, size_t in_len, nr_mac_tb_t *tb)
{
    ex_msg_t m;
    if (tb == NULL || ex_unpack(in, in_len, &m) != 0)
        return -1;
    if (m.level != EX_MAC2MAC || m.len != sizeof(*tb))
        return -1;
    memcpy(tb, m.payload, sizeof(*tb));
    return 0;
}

int ex_pack_iq(const int32_t *s, size_t n, void *out, size_t cap)
{
    if (s == NULL)
        return -1;
    return ex_pack(EX_PHY2PHY, s, n * sizeof(int32_t), out, cap);
}

int ex_unpack_iq(const void *in, size_t in_len, int32_t *s, size_t cap)
{
    ex_msg_t m;
    if (s == NULL || ex_unpack(in, in_len, &m) != 0)
        return -1;
    if (m.level != EX_PHY2PHY)
        return -1;
    size_t n = m.len / sizeof(int32_t);
    if (n > cap)
        n = cap;
    memcpy(s, m.payload, n * sizeof(int32_t));
    return (int)n;
}
