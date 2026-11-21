#ifndef NR_LINK_HAL_H
#define NR_LINK_HAL_H

#include <stddef.h>
#include <stdint.h>

/* HAL обмена gNB <-> UE. Модель вызывает только эти указатели на функции и
 * не знает, что под ними: локальный in-memory обмен, ZMQ или USRP/PHY. */
typedef enum {
    NR_HAL_LOCAL = 0, /* in-process очередь с задержкой (текущее поведение) */
    NR_HAL_ZMQ = 1,   /* PUSH/PULL по ZMQ (локально/удалённо) */
    NR_HAL_USRP = 2,  /* реальный PHY / I/Q (USRP) */
} nr_hal_backend_t;

typedef enum {
    NR_HAL_DL = 0,
    NR_HAL_UL = 1,
    NR_HAL_SYNC = 2, /* синхронизация тика gNB->UE (payload см. model.h) */
    NR_HAL_CTRL = 3, /* UE->gNB control (RLF notify); payload — model.h */
} nr_hal_dir_t;

typedef struct nr_link_hal {
    void *ctx;
    /* Отправить PDU по линку (dir, g, u); доставить не раньше deliver_tick. */
    int (*send)(void *ctx, nr_hal_dir_t dir, int g, int u,
                const void *buf, size_t len, uint64_t deliver_tick);
    /* Принять готовый к now_tick PDU (не блокирует). >0 = длина, 0 = нет, <0 ошибка. */
    int (*recv)(void *ctx, nr_hal_dir_t dir, int g, int u,
                void *buf, size_t cap, uint64_t now_tick);
    /* Блокирующий приём (dir,g,u) с deliver_tick <= now_tick.
     * Возврат: >0 — длина PDU; 0 — таймаут; <0 — ошибка.
     * Сообщения «не нам»/«рано» не теряются, а кладутся в stash и
     * отдаются последующим recv(). */
    int (*recv_block)(void *ctx, nr_hal_dir_t dir, int g, int u,
                      void *buf, size_t cap, uint64_t now_tick, int timeout_ms);
    void (*destroy)(void *ctx);
} nr_link_hal_t;

/* Создать HAL выбранного бэкенда.
 * Для ZMQ: send_ep/recv_ep + флаги bind (1=bind/сервер, 0=connect/клиент).
 * Для local/usrp endpoint'ы игнорируются. */
nr_link_hal_t *nr_link_hal_create(nr_hal_backend_t backend,
                                  const char *send_ep, int send_bind,
                                  const char *recv_ep, int recv_bind);
void nr_link_hal_destroy(nr_link_hal_t *h);

#endif /* NR_LINK_HAL_H */
