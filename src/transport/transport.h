#ifndef NR_TRANSPORT_H
#define NR_TRANSPORT_H

#include <stddef.h>
#include <stdint.h>

/* Уровень обмена: что именно пересекает транспорт.
 * local  — текущее in-process поведение (A/B-эталон);
 * rlc2rlc — плоские байты RLC PDU/SDU;
 * mac2mac — сериализованные MAC TB + индикации (nFAPI);
 * phy2phy — I/Q-сэмплы (только реальный PHY / USRP). */
typedef enum {
    TR_LEVEL_LOCAL = 0,
    TR_LEVEL_RLC2RLC = 1,
    TR_LEVEL_MAC2MAC = 2,
    TR_LEVEL_PHY2PHY = 3,
} tr_level_t;

typedef struct tr_ctx tr_ctx_t;

/* Двунаправленный транспорт: PUSH (send) + PULL (recv).
 * send_ep/recv_ep — ZMQ-endpoint, напр. "tcp://*:5600" / "tcp://host:5601".
 * send_bind/recv_bind: 1 = bind (сервер), 0 = connect (клиент).
 * hwm — high-water mark на сокет (<=0 => 1000). */
tr_ctx_t *tr_create(const char *send_ep, int send_bind,
                    const char *recv_ep, int recv_bind, int hwm);
void tr_destroy(tr_ctx_t *t);

/* Отправить сообщение. 0 = ok, <0 = ошибка. */
int tr_send(tr_ctx_t *t, const void *buf, size_t len);

/* Принять сообщение (blocking до timeout_ms). >0 длина, 0 = таймаут, <0 ошибка. */
int tr_recv(tr_ctx_t *t, void *buf, size_t cap, int timeout_ms);

/* 1, если ZMQ-бэкенд собран, 0 — заглушка. */
int tr_has_zmq(void);

#endif /* NR_TRANSPORT_H */
