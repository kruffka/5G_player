// Smoke-тест HAL обмена gNB<->UE: local и ZMQ через ОДИН и тот же
// интерфейс указателей на функции (link_hal.h). Модель ниже не знает,
// какой бэкенд под ним.
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "transport/link_hal.h"
#include "transport/transport.h"

static int test_local(void)
{
    nr_link_hal_t *h = nr_link_hal_create(NR_HAL_LOCAL, NULL, 0, NULL, 0);
    if (!h) {
        printf("HAL local: create failed\n");
        return 0;
    }
    int ok = 0;
    for (int i = 0; i < 5; i++) {
        char msg[64], buf[64];
        int n = snprintf(msg, sizeof(msg), "local %d", i);
        if (h->send(h->ctx, NR_HAL_DL, 0, 0, msg, (size_t)n, 100) != 0)
            break;
        memset(buf, 0, sizeof(buf));
        int r = h->recv(h->ctx, NR_HAL_DL, 0, 0, buf, sizeof(buf), 100);
        if (r != n || memcmp(buf, msg, (size_t)n) != 0)
            break;
        /* ещё не наступил deliver_tick -> пусто */
        h->send(h->ctx, NR_HAL_DL, 0, 0, msg, (size_t)n, 200);
        if (h->recv(h->ctx, NR_HAL_DL, 0, 0, buf, sizeof(buf), 150) != 0)
            break;
        ok++;
    }
    nr_link_hal_destroy(h);
    return ok;
}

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

static int test_zmq(void)
{
    if (!tr_has_zmq())
        return -1; /* бэкенд не собран */
    nr_link_hal_t *gnb = nr_link_hal_create(NR_HAL_ZMQ, "tcp://127.0.0.1:5610", 1,
                                            "tcp://127.0.0.1:5611", 1);
    nr_link_hal_t *ue = nr_link_hal_create(NR_HAL_ZMQ, "tcp://127.0.0.1:5611", 0,
                                           "tcp://127.0.0.1:5610", 0);
    if (!gnb || !ue) {
        printf("HAL zmq: create failed\n");
        return 0;
    }
    usleep(300000);
    int ok = 0;
    for (int i = 0; i < 5; i++) {
        char msg[64], buf[64];
        int n = snprintf(msg, sizeof(msg), "zmqDL %d", i);
        gnb->send(gnb->ctx, NR_HAL_DL, 0, 0, msg, (size_t)n, 100);
        memset(buf, 0, sizeof(buf));
        int r = recv_retry(ue, NR_HAL_DL, buf, sizeof(buf), 1000, 1000);
        if (r != n || memcmp(buf, msg, (size_t)n) != 0)
            break;

        n = snprintf(msg, sizeof(msg), "zmqUL %d", i);
        ue->send(ue->ctx, NR_HAL_UL, 0, 0, msg, (size_t)n, 100);
        memset(buf, 0, sizeof(buf));
        r = recv_retry(gnb, NR_HAL_UL, buf, sizeof(buf), 1000, 1000);
        if (r != n || memcmp(buf, msg, (size_t)n) != 0)
            break;
        ok++;
    }
    nr_link_hal_destroy(gnb);
    nr_link_hal_destroy(ue);
    return ok;
}

int main(void)
{
    int l = test_local();
    int z = test_zmq();
    printf("HAL local: %d/5\n", l);
    if (z < 0)
        printf("HAL zmq: skipped (no ZMQ build)\n");
    else
        printf("HAL zmq: %d/5\n", z);
    return (l == 5) ? 0 : 1;
}
