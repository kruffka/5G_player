#ifndef NR_EXCHANGE_H
#define NR_EXCHANGE_H

#include <stddef.h>
#include <stdint.h>

/* Уровни обмена, которые могут идти через транспорт (см. план). */
typedef enum {
    EX_RLC2RLC = 1, /* плоские байты RLC PDU/SDU */
    EX_MAC2MAC = 2, /* MAC TB (упрощённый конверт TB) */
    EX_PHY2PHY = 3, /* I/Q-сэмплы (int32) */
} ex_level_t;

/* Общий конверт: [u8 level][u16 len][payload]. Позволяет одному HAL-каналу
 * нести любой уровень; приёмник сначала читает level, потом payload. */
typedef struct {
    uint8_t level;
    uint16_t len;
    const uint8_t *payload; /* указывает внутрь входного буфера */
} ex_msg_t;

/* Упаковать payload в out. Возврат: длина пакета или -1 (мало места/ошибка). */
int ex_pack(uint8_t level, const void *payload, size_t len, void *out, size_t cap);
/* Разобрать пакет. 0 = ok, -1 = ошибка/битый. */
int ex_unpack(const void *in, size_t in_len, ex_msg_t *msg);

/* mac2mac: упрощённый MAC TB (то, что реально уходит по эфиру + метаданные). */
typedef struct {
    uint16_t rnti;
    uint8_t  mcs;
    uint16_t nrb;
    uint16_t len;
    uint8_t  data[4096];
} nr_mac_tb_t;

int ex_pack_mac(const nr_mac_tb_t *tb, void *out, size_t cap);
int ex_unpack_mac(const void *in, size_t in_len, nr_mac_tb_t *tb);

/* phy2phy: n int32 I/Q-сэмплов. */
int ex_pack_iq(const int32_t *s, size_t n, void *out, size_t cap);
int ex_unpack_iq(const void *in, size_t in_len, int32_t *s, size_t cap);

#endif /* NR_EXCHANGE_H */
