// Smoke-тест HAL обмена gNB<->UE: local и ZMQ через ОДИН и тот же
// интерфейс указателей на функции (link_hal.h). Модель ниже не знает,
// какой бэкенд под ним.
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "transport/link_hal.h"
#include "transport/transport.h"

static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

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

static int recv_retry(nr_link_hal_t *h, nr_hal_dir_t dir, int g, int u,
                      void *buf, size_t cap, uint64_t now, int timeout_ms)
{
    for (int t = 0; t < timeout_ms; t += 5) {
        int r = h->recv(h->ctx, dir, g, u, buf, cap, now);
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
        int r = recv_retry(ue, NR_HAL_DL, 0, 0, buf, sizeof(buf), 1000, 1000);
        if (r != n || memcmp(buf, msg, (size_t)n) != 0)
            break;

        n = snprintf(msg, sizeof(msg), "zmqUL %d", i);
        ue->send(ue->ctx, NR_HAL_UL, 0, 0, msg, (size_t)n, 100);
        memset(buf, 0, sizeof(buf));
        r = recv_retry(gnb, NR_HAL_UL, 0, 0, buf, sizeof(buf), 1000, 1000);
        if (r != n || memcmp(buf, msg, (size_t)n) != 0)
            break;
        ok++;
    }
    nr_link_hal_destroy(gnb);
    nr_link_hal_destroy(ue);
    return ok;
}

/* Отправитель «с задержкой»: для проверки пробуждения recv_block из другого
 * потока (для local — тот же контекст, для zmq — соседний PUSH-контекст). */
typedef struct {
    nr_link_hal_t *h;
    nr_hal_dir_t dir;
    int g, u;
    int delay_ms;
    const char *msg;
} later_send_t;

static void *later_send_thread(void *arg)
{
    later_send_t *a = arg;
    usleep((useconds_t)a->delay_ms * 1000);
    a->h->send(a->h->ctx, a->dir, a->g, a->u, a->msg, strlen(a->msg), 0);
    return NULL;
}

/* Контракт §2: stash + блокирующий приём на local-бэкенде.
 * 5 проверок: (a) будущий deliver_tick; (b) чужое (g,u); (c) новый SYNC;
 * (d) таймаут; (e) пробуждение по приходу данных. */
static int test_local_block(void)
{
    nr_link_hal_t *h = nr_link_hal_create(NR_HAL_LOCAL, NULL, 0, NULL, 0);
    if (!h) {
        printf("HAL local block: create failed\n");
        return 0;
    }
    int ok = 0;
    char buf[64];
    const char *m;

    /* (a) сообщение с будущим deliver_tick: рано — 0, позже — приходит */
    m = "future";
    h->send(h->ctx, NR_HAL_DL, 0, 0, m, strlen(m), 200);
    if (h->recv(h->ctx, NR_HAL_DL, 0, 0, buf, sizeof(buf), 150) == 0 &&
        h->recv(h->ctx, NR_HAL_DL, 0, 0, buf, sizeof(buf), 200) == (int)strlen(m) &&
        memcmp(buf, m, strlen(m)) == 0)
        ok++;

    /* (b) «чужое» (g=0,u=1), отправленное раньше (g=0,u=0), не теряется */
    h->send(h->ctx, NR_HAL_DL, 0, 1, "u1", 2, 100);
    h->send(h->ctx, NR_HAL_DL, 0, 0, "u0", 2, 100);
    if (recv_retry(h, NR_HAL_DL, 0, 0, buf, sizeof(buf), 1000, 100) == 2 &&
        memcmp(buf, "u0", 2) == 0 &&
        recv_retry(h, NR_HAL_DL, 0, 1, buf, sizeof(buf), 1000, 100) == 2 &&
        memcmp(buf, "u1", 2) == 0)
        ok++;

    /* (c) новое направление SYNC проходит через тот же интерфейс */
    h->send(h->ctx, NR_HAL_SYNC, 0, 0, "sync", 4, 100);
    if (recv_retry(h, NR_HAL_SYNC, 0, 0, buf, sizeof(buf), 1000, 100) == 4 &&
        memcmp(buf, "sync", 4) == 0)
        ok++;

    /* (d) пусто -> recv_block возвращает 0 примерно через timeout_ms */
    int64_t t0 = now_ms();
    int rt = h->recv_block(h->ctx, NR_HAL_DL, 3, 3, buf, sizeof(buf), 1000, 100);
    int64_t dt = now_ms() - t0;
    if (rt == 0 && dt >= 50 && dt <= 1000)
        ok++;

    /* (e) recv_block просыпается, когда данные приходят из другого потока */
    later_send_t arg = { h, NR_HAL_DL, 0, 0, 50, "wake" };
    pthread_t th;
    if (pthread_create(&th, NULL, later_send_thread, &arg) == 0) {
        t0 = now_ms();
        int rw = h->recv_block(h->ctx, NR_HAL_DL, 0, 0, buf, sizeof(buf), 1000, 2000);
        dt = now_ms() - t0;
        pthread_join(th, NULL);
        if (rw == 4 && memcmp(buf, "wake", 4) == 0 && dt >= 30 && dt < 1500)
            ok++;
    }

    nr_link_hal_destroy(h);
    return ok;
}

/* То же для ZMQ: (a) будущий deliver_tick кладётся в stash и отдаётся позже;
 * (b) сообщение для другого (g,u) не теряется; (c) SYNC; (d) таймаут;
 * (e) пробуждение по приходу данных от соседнего контекста. */
static int test_zmq_block(void)
{
    if (!tr_has_zmq())
        return -1; /* бэкенд не собран */
    nr_link_hal_t *gnb = nr_link_hal_create(NR_HAL_ZMQ, "tcp://127.0.0.1:5640", 1,
                                            "tcp://127.0.0.1:5641", 1);
    nr_link_hal_t *ue = nr_link_hal_create(NR_HAL_ZMQ, "tcp://127.0.0.1:5641", 0,
                                           "tcp://127.0.0.1:5640", 0);
    if (!gnb || !ue) {
        printf("HAL zmq block: create failed\n");
        if (gnb) nr_link_hal_destroy(gnb);
        if (ue) nr_link_hal_destroy(ue);
        return 0;
    }
    usleep(300000); /* дать PUSH/PULL соединиться */
    int ok = 0;
    char buf[64];
    const char *m;

    /* (a) рано — 0 и сообщение уходит в stash, позже — достаётся оттуда */
    m = "future";
    gnb->send(gnb->ctx, NR_HAL_DL, 0, 0, m, strlen(m), 200);
    usleep(100000); /* сообщение уже в PULL, чтобы сработал именно stash */
    if (ue->recv(ue->ctx, NR_HAL_DL, 0, 0, buf, sizeof(buf), 150) == 0 &&
        recv_retry(ue, NR_HAL_DL, 0, 0, buf, sizeof(buf), 200, 1000) == (int)strlen(m) &&
        memcmp(buf, m, strlen(m)) == 0)
        ok++;

    /* (b) (0,1) отправлен раньше (0,0): оба должны достаться по своему ключу */
    gnb->send(gnb->ctx, NR_HAL_DL, 0, 1, "u1", 2, 100);
    gnb->send(gnb->ctx, NR_HAL_DL, 0, 0, "u0", 2, 100);
    usleep(100000);
    if (recv_retry(ue, NR_HAL_DL, 0, 0, buf, sizeof(buf), 1000, 1000) == 2 &&
        memcmp(buf, "u0", 2) == 0 &&
        recv_retry(ue, NR_HAL_DL, 0, 1, buf, sizeof(buf), 1000, 1000) == 2 &&
        memcmp(buf, "u1", 2) == 0)
        ok++;

    /* (c) SYNC-направление */
    gnb->send(gnb->ctx, NR_HAL_SYNC, 0, 0, "sync", 4, 100);
    if (recv_retry(ue, NR_HAL_SYNC, 0, 0, buf, sizeof(buf), 1000, 1000) == 4 &&
        memcmp(buf, "sync", 4) == 0)
        ok++;

    /* (d) тишина -> 0 через timeout_ms */
    int64_t t0 = now_ms();
    int rt = ue->recv_block(ue->ctx, NR_HAL_DL, 0, 2, buf, sizeof(buf), 1000, 100);
    int64_t dt = now_ms() - t0;
    if (rt == 0 && dt >= 50 && dt <= 1000)
        ok++;

    /* (e) пробуждение: соседний контекст шлёт через 50 мс */
    later_send_t arg = { gnb, NR_HAL_DL, 0, 2, 50, "wake" };
    pthread_t th;
    if (pthread_create(&th, NULL, later_send_thread, &arg) == 0) {
        t0 = now_ms();
        int rw = ue->recv_block(ue->ctx, NR_HAL_DL, 0, 2, buf, sizeof(buf), 1000, 2000);
        dt = now_ms() - t0;
        pthread_join(th, NULL);
        if (rw == 4 && memcmp(buf, "wake", 4) == 0 && dt >= 30 && dt < 1500)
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
    int lb = test_local_block();
    int zb = test_zmq_block();
    printf("HAL local: %d/5\n", l);
    if (z < 0)
        printf("HAL zmq: skipped (no ZMQ build)\n");
    else
        printf("HAL zmq: %d/5\n", z);
    printf("HAL local block: %d/5\n", lb);
    if (zb < 0)
        printf("HAL zmq block: skipped (no ZMQ build)\n");
    else
        printf("HAL zmq block: %d/5\n", zb);
    return (l == 5 && (z < 0 || z == 5) && lb == 5 && (zb < 0 || zb == 5)) ? 0 : 1;
}
