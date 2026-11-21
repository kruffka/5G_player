/* HAL обмена gNB<->UE: local (in-memory) / ZMQ / USRP-заглушка.
 *
 * ВАЖНО про потоки: ZMQ-сокеты НЕ потокобезопасны, поэтому в zmq-бэкенде
 * каждый сокет защищён мьютексом (весь сокет-оперирующий участок под lock).
 * local-очередь тоже под мьютексом. Так HAL можно звать из UE-воркеров или
 * тик-потока без гонок. */

#include "link_hal.h"
#include "radio/usrp_link.h"

#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#if HAVE_ZMQ
#include <zmq.h>
#endif

/* Монотонное время, мс: дедлайны блокирующего приёма. */
static int64_t hal_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/* ============================ local ============================ */

typedef struct lmsg {
    struct lmsg *next;
    uint64_t deliver_tick;
    nr_hal_dir_t dir;
    int g, u;
    size_t len;
    uint8_t data[];
} lmsg_t;

typedef struct {
    pthread_mutex_t mu;
    lmsg_t *head;
} local_ctx_t;

static int local_send(void *ctx, nr_hal_dir_t dir, int g, int u,
                      const void *buf, size_t len, uint64_t deliver_tick)
{
    local_ctx_t *lc = ctx;
    if (len == 0)
        return 0;
    lmsg_t *m = malloc(sizeof(*m) + len);
    if (!m)
        return -1;
    m->next = NULL;
    m->deliver_tick = deliver_tick;
    m->dir = dir;
    m->g = g;
    m->u = u;
    m->len = len;
    memcpy(m->data, buf, len);

    pthread_mutex_lock(&lc->mu);
    lmsg_t **pp = &lc->head;
    while (*pp)
        pp = &(*pp)->next;
    *pp = m;
    pthread_mutex_unlock(&lc->mu);
    return 0;
}

/* Взять из локальной очереди самый старый подходящий (dir,g,u, deliver<=now).
 * Вызывается под lc->mu. Возврат как у recv: >0 длина, 0 — нет. */
static int local_take_locked(local_ctx_t *lc, nr_hal_dir_t dir, int g, int u,
                             void *buf, size_t cap, uint64_t now_tick)
{
    for (lmsg_t **pp = &lc->head; *pp; pp = &(*pp)->next) {
        lmsg_t *m = *pp;
        if (m->dir != dir || m->g != g || m->u != u || m->deliver_tick > now_tick)
            continue;
        size_t n = m->len < cap ? m->len : cap;
        memcpy(buf, m->data, n);
        *pp = m->next;
        free(m);
        return (int)n;
    }
    return 0;
}

static int local_recv(void *ctx, nr_hal_dir_t dir, int g, int u,
                      void *buf, size_t cap, uint64_t now_tick)
{
    local_ctx_t *lc = ctx;
    pthread_mutex_lock(&lc->mu);
    int rv = local_take_locked(lc, dir, g, u, buf, cap, now_tick);
    pthread_mutex_unlock(&lc->mu);
    return rv;
}

/* Блокирующий приём: опрос очереди до deadline (в split local не используется,
 * но контракт HAL держим единым для обоих бэкендов). */
static int local_recv_block(void *ctx, nr_hal_dir_t dir, int g, int u,
                            void *buf, size_t cap, uint64_t now_tick, int timeout_ms)
{
    local_ctx_t *lc = ctx;
    int64_t deadline = hal_now_ms() + (timeout_ms > 0 ? timeout_ms : 0);
    for (;;) {
        pthread_mutex_lock(&lc->mu);
        int rv = local_take_locked(lc, dir, g, u, buf, cap, now_tick);
        pthread_mutex_unlock(&lc->mu);
        if (rv != 0)
            return rv;
        if (hal_now_ms() >= deadline)
            return 0; /* таймаут */
        usleep(1000); /* 1 мс: не жечь CPU на длинном таймауте */
    }
}

static void local_destroy(void *ctx)
{
    local_ctx_t *lc = ctx;
    if (!lc)
        return;
    pthread_mutex_lock(&lc->mu);
    lmsg_t *m = lc->head;
    while (m) {
        lmsg_t *n = m->next;
        free(m);
        m = n;
    }
    pthread_mutex_unlock(&lc->mu);
    pthread_mutex_destroy(&lc->mu);
    free(lc);
}

/* ============================ ZMQ ============================ */

#if HAVE_ZMQ
enum { ZH_MAGIC = 0x4e52484c /* "NRHL" */, ZH_HDR = 28 };

/* Сообщение, прочитанное из PULL, но ещё не отданное: адресовано другому
 * (dir,g,u) либо deliver_tick ещё не наступил. Такие сообщения не
 * выбрасываем — копим в stash и отдаём следующему recv/recv_block. */
typedef struct zstash {
    struct zstash *next;
    nr_hal_dir_t dir;
    int g, u;
    uint64_t deliver_tick;
    size_t len;
    uint8_t data[];
} zstash_t;

typedef struct {
    void *zctx;
    void *push;
    void *pull;
    /* Один мьютекс на контекст: покрывает PUSH, PULL и stash. Держим его и
     * во время zmq_poll — сокеты libzmq не потокобезопасны. */
    pthread_mutex_t mu;
    zstash_t *stash;
} zmq_ctx_t;

static void put_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static void put_u64(uint8_t *p, uint64_t v) { memcpy(p, &v, 8); }
static uint32_t get_u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static uint64_t get_u64(const uint8_t *p) { uint64_t v; memcpy(&v, p, 8); return v; }

static int zmq_send_op(void *ctx, nr_hal_dir_t dir, int g, int u,
                       const void *buf, size_t len, uint64_t deliver_tick)
{
    zmq_ctx_t *zc = ctx;
    uint8_t hdr[ZH_HDR];
    memset(hdr, 0, sizeof(hdr));
    put_u32(hdr + 0, ZH_MAGIC);
    hdr[4] = 1; /* version */
    hdr[5] = (uint8_t)dir;
    put_u32(hdr + 8, (uint32_t)g);
    put_u32(hdr + 12, (uint32_t)u);
    put_u64(hdr + 16, deliver_tick);
    put_u32(hdr + 24, (uint32_t)len);

    pthread_mutex_lock(&zc->mu);
    int rc = zmq_send(zc->push, hdr, ZH_HDR, ZMQ_SNDMORE);
    if (rc >= 0 && len > 0)
        rc = zmq_send(zc->push, buf, len, 0);
    pthread_mutex_unlock(&zc->mu);
    return rc < 0 ? -1 : 0;
}

/* --- stash: «не нам»/«рано» не теряем ---------------------------------- */

static int zmq_stash_put(zmq_ctx_t *zc, nr_hal_dir_t dir, int g, int u,
                         uint64_t deliver_tick, const uint8_t *data, size_t len)
{
    zstash_t *m = malloc(sizeof(*m) + len);
    if (!m)
        return -1;
    m->next = NULL;
    m->dir = dir;
    m->g = g;
    m->u = u;
    m->deliver_tick = deliver_tick;
    m->len = len;
    if (len)
        memcpy(m->data, data, len);
    zstash_t **pp = &zc->stash;
    while (*pp)
        pp = &(*pp)->next;
    *pp = m; /* в хвост: порядок прихода = порядок отправки одним PUSH */
    return 0;
}

static void zmq_stash_free(zmq_ctx_t *zc)
{
    zstash_t *m = zc->stash;
    while (m) {
        zstash_t *next = m->next;
        free(m);
        m = next;
    }
    zc->stash = NULL;
}

/* Взять из stash самое старое подходящее (dir,g,u, deliver<=now).
 * Возврат как у recv: >0 — длина, 0 — подходящего нет. */
static int zmq_stash_take(zmq_ctx_t *zc, nr_hal_dir_t dir, int g, int u,
                          void *buf, size_t cap, uint64_t now_tick)
{
    for (zstash_t **pp = &zc->stash; *pp; pp = &(*pp)->next) {
        zstash_t *m = *pp;
        if (m->dir != dir || m->g != g || m->u != u || m->deliver_tick > now_tick)
            continue;
        size_t n = m->len < cap ? m->len : cap;
        if (n)
            memcpy(buf, m->data, n);
        *pp = m->next;
        free(m);
        return (int)n;
    }
    return 0;
}

/* Дочитать и выбросить оставшиеся части текущего multipart-сообщения. */
static void zmq_drain_parts(zmq_ctx_t *zc)
{
    uint8_t tmp[256];
    for (;;) {
        int more = 0;
        size_t more_sz = sizeof(more);
        if (zmq_getsockopt(zc->pull, ZMQ_RCVMORE, &more, &more_sz) != 0 || !more)
            return;
        if (zmq_recv(zc->pull, tmp, sizeof(tmp), ZMQ_DONTWAIT) < 0)
            return;
    }
}

/* Прочитать одно сообщение из PULL без блокировки.
 * Возврат: 1 — прочитано (*out malloc'ом, освобождает вызывающий),
 *          0 — в сокете пусто, <0 — ошибка/битый кадр. */
static int zmq_pull_msg(zmq_ctx_t *zc, nr_hal_dir_t *dir, int *g, int *u,
                        uint64_t *deliver_tick, uint8_t **out, size_t *out_len)
{
    uint8_t hdr[ZH_HDR];
    int n = zmq_recv(zc->pull, hdr, sizeof(hdr), ZMQ_DONTWAIT);
    if (n < 0)
        return zmq_errno() == EAGAIN ? 0 : -1;
    if (n != ZH_HDR || get_u32(hdr) != ZH_MAGIC) {
        zmq_drain_parts(zc);
        return -1;
    }
    uint32_t len = get_u32(hdr + 24);
    int more = 0;
    size_t more_sz = sizeof(more);
    if (zmq_getsockopt(zc->pull, ZMQ_RCVMORE, &more, &more_sz) != 0 ||
        (more != 0) != (len != 0)) {
        /* хедер и payload разъехались — кадр битый */
        zmq_drain_parts(zc);
        return -1;
    }
    uint8_t *data = NULL;
    if (len) {
        data = malloc(len);
        if (!data) {
            zmq_drain_parts(zc);
            return -1;
        }
        int got = zmq_recv(zc->pull, data, len, ZMQ_DONTWAIT);
        if (got < 0 || (uint32_t)got != len) {
            free(data);
            zmq_drain_parts(zc);
            return -1;
        }
    }
    *dir = (nr_hal_dir_t)hdr[5];
    *g = (int)get_u32(hdr + 8);
    *u = (int)get_u32(hdr + 12);
    *deliver_tick = get_u64(hdr + 16);
    *out = data;
    *out_len = len;
    return 1;
}

/* Вычитать из PULL всё доступное: подходящее сразу отдать, остальное —
 * в stash. Возврат как у recv (>0/0/<0). */
static int zmq_drain_socket(zmq_ctx_t *zc, nr_hal_dir_t dir, int g, int u,
                            void *buf, size_t cap, uint64_t now_tick)
{
    for (;;) {
        nr_hal_dir_t mdir;
        int mg, mu;
        uint64_t mdeliver;
        uint8_t *data = NULL;
        size_t len = 0;
        int rc = zmq_pull_msg(zc, &mdir, &mg, &mu, &mdeliver, &data, &len);
        if (rc == 0)
            return 0; /* сокет пуст */
        if (rc < 0)
            return -1;
        if (len == 0) { /* пустые PDU не доставляем (local_send их тоже не кладёт) */
            free(data);
            continue;
        }
        if (mdir == dir && mg == g && mu == u && mdeliver <= now_tick) {
            size_t take = len < cap ? len : cap;
            if (take)
                memcpy(buf, data, take);
            free(data);
            return (int)take;
        }
        int prc = zmq_stash_put(zc, mdir, mg, mu, mdeliver, data, len);
        free(data);
        if (prc != 0)
            return -1; /* OOM: сообщение потеряно — честно сообщаем ошибку */
    }
}

static int zmq_recv_op(void *ctx, nr_hal_dir_t dir, int g, int u,
                       void *buf, size_t cap, uint64_t now_tick)
{
    zmq_ctx_t *zc = ctx;
    pthread_mutex_lock(&zc->mu);
    int rv = zmq_stash_take(zc, dir, g, u, buf, cap, now_tick);
    if (rv == 0)
        rv = zmq_drain_socket(zc, dir, g, u, buf, cap, now_tick);
    pthread_mutex_unlock(&zc->mu);
    return rv;
}

/* Блокирующий приём: stash -> сокет -> zmq_poll с остатком дедлайна.
 * Мьютекс держим и во время ожидания (сокет не потокобезопасен); в split
 * send и recv_block одного контекста не вызываются одновременно из разных
 * потоков, поэтому взаимной блокировки нет. */
static int zmq_recv_block_op(void *ctx, nr_hal_dir_t dir, int g, int u,
                             void *buf, size_t cap, uint64_t now_tick, int timeout_ms)
{
    zmq_ctx_t *zc = ctx;
    int64_t deadline = hal_now_ms() + (timeout_ms > 0 ? timeout_ms : 0);
    int rv;

    pthread_mutex_lock(&zc->mu);
    for (;;) {
        rv = zmq_stash_take(zc, dir, g, u, buf, cap, now_tick);
        if (rv == 0)
            rv = zmq_drain_socket(zc, dir, g, u, buf, cap, now_tick);
        if (rv != 0)
            break;
        int64_t remain = deadline - hal_now_ms();
        if (remain <= 0) {
            rv = 0; /* таймаут */
            break;
        }
        zmq_pollitem_t it = { zc->pull, 0, ZMQ_POLLIN, 0 };
        int prc = zmq_poll(&it, 1, (long)remain);
        if (prc < 0 && zmq_errno() != EINTR) {
            rv = -1;
            break;
        }
        /* EINTR — просто пересчитываем остаток и ждём снова */
    }
    pthread_mutex_unlock(&zc->mu);
    return rv;
}

static void zmq_destroy_op(void *ctx)
{
    zmq_ctx_t *zc = ctx;
    if (!zc)
        return;
    pthread_mutex_lock(&zc->mu);
    zmq_stash_free(zc);
    if (zc->push) zmq_close(zc->push);
    if (zc->pull) zmq_close(zc->pull);
    pthread_mutex_unlock(&zc->mu);
    if (zc->zctx) zmq_ctx_term(zc->zctx);
    pthread_mutex_destroy(&zc->mu);
    free(zc);
}

static void *zmq_mk(void *zctx, int type, const char *ep, int bind, int hwm)
{
    void *s = zmq_socket(zctx, type);
    if (!s)
        return NULL;
    zmq_setsockopt(s, ZMQ_SNDHWM, &hwm, sizeof(hwm));
    zmq_setsockopt(s, ZMQ_RCVHWM, &hwm, sizeof(hwm));
    /* Отправка не должна блокироваться навсегда, если второй процесс не
     * подключился (PUSH в mute-state ждёт вечно). Ограничиваем её тем же
     * таймаутом, что и блокирующий приём (SIM_ZMQ_TIMEOUT_MS, дефолт 60 с):
     * send вернёт -1, модель напечатает split-fatal и корректно завершится. */
    if (type == ZMQ_PUSH) {
        int snd_timeout_ms = 60000;
        const char *env_to = getenv("SIM_ZMQ_TIMEOUT_MS");
        if (env_to != NULL && atoi(env_to) > 0)
            snd_timeout_ms = atoi(env_to);
        zmq_setsockopt(s, ZMQ_SNDTIMEO, &snd_timeout_ms, sizeof(snd_timeout_ms));
    }
    int rc = bind ? zmq_bind(s, ep) : zmq_connect(s, ep);
    if (rc != 0) {
        fprintf(stderr, "hal-zmq: %s %s: %s\n", bind ? "bind" : "connect", ep,
                zmq_strerror(zmq_errno()));
        zmq_close(s);
        return NULL;
    }
    return s;
}
#endif /* HAVE_ZMQ */

/* ============================ factory ============================ */

static int usrp_send(void *ctx, nr_hal_dir_t dir, int g, int u,
                     const void *buf, size_t len, uint64_t deliver_tick)
{
    (void)dir; (void)g; (void)u; (void)deliver_tick;
    if (!ctx)
        return -1;
    size_t ns = len / (2 * sizeof(int32_t));
    return usrp_link_tx((usrp_link_t *)ctx, (const int32_t *)buf, ns, 0.05) < 0
               ? -1 : 0;
}
static int usrp_recv(void *ctx, nr_hal_dir_t dir, int g, int u,
                     void *buf, size_t cap, uint64_t now_tick)
{
    (void)dir; (void)g; (void)u; (void)now_tick;
    if (!ctx)
        return 0;
    int n = usrp_link_rx((usrp_link_t *)ctx, (int32_t *)buf,
                         cap / (2 * sizeof(int32_t)), 0.001);
    return n < 0 ? 0 : (int)((size_t)n * 2 * sizeof(int32_t));
}
static int usrp_recv_block(void *ctx, nr_hal_dir_t dir, int g, int u,
                           void *buf, size_t cap, uint64_t now_tick,
                           int timeout_ms)
{
    (void)dir; (void)g; (void)u; (void)now_tick;
    if (!ctx)
        return -1;
    int n = usrp_link_rx((usrp_link_t *)ctx, (int32_t *)buf,
                         cap / (2 * sizeof(int32_t)), timeout_ms / 1000.0);
    return n < 0 ? -1 : (int)((size_t)n * 2 * sizeof(int32_t));
}
static void usrp_destroy(void *ctx)
{
    if (ctx)
        usrp_link_close((usrp_link_t *)ctx);
}

nr_link_hal_t *nr_link_hal_create(nr_hal_backend_t backend,
                                  const char *send_ep, int send_bind,
                                  const char *recv_ep, int recv_bind)
{
    nr_link_hal_t *h = calloc(1, sizeof(*h));
    if (!h)
        return NULL;

    if (backend == NR_HAL_LOCAL) {
        local_ctx_t *lc = calloc(1, sizeof(*lc));
        if (!lc) { free(h); return NULL; }
        pthread_mutex_init(&lc->mu, NULL);
        h->ctx = lc;
        h->send = local_send;
        h->recv = local_recv;
        h->recv_block = local_recv_block;
        h->destroy = local_destroy;
        return h;
    }
    if (backend == NR_HAL_ZMQ) {
#if HAVE_ZMQ
        zmq_ctx_t *zc = calloc(1, sizeof(*zc));
        if (!zc) { free(h); return NULL; }
        pthread_mutex_init(&zc->mu, NULL);
        zc->zctx = zmq_ctx_new();
        if (!zc->zctx) { free(zc); free(h); return NULL; }
        zc->push = zmq_mk(zc->zctx, ZMQ_PUSH, send_ep, send_bind, 1000);
        zc->pull = zmq_mk(zc->zctx, ZMQ_PULL, recv_ep, recv_bind, 1000);
        if (!zc->push || !zc->pull) { zmq_destroy_op(zc); free(h); return NULL; }
        h->ctx = zc;
        h->send = zmq_send_op;
        h->recv = zmq_recv_op;
        h->recv_block = zmq_recv_block_op;
        h->destroy = zmq_destroy_op;
        return h;
#else
        (void)send_ep; (void)send_bind; (void)recv_ep; (void)recv_bind;
        free(h);
        return NULL;
#endif
    }

    /* USRP/PHY: I/Q через UHD. Параметры из env (USRP_ARGS/FREQ/RATE/GAIN/
     * CLOCK/TIME); send_ep — fallback для аргументов устройства. */
    {
        const char *args = getenv("USRP_ARGS");
        if (!args || !args[0])
            args = send_ep;
        double freq = getenv("USRP_FREQ") ? atof(getenv("USRP_FREQ")) : 3.5e9;
        double rate = getenv("USRP_RATE") ? atof(getenv("USRP_RATE")) : 23.04e6;
        double gain = getenv("USRP_GAIN") ? atof(getenv("USRP_GAIN")) : 40.0;
        h->ctx = usrp_link_open(args, freq, rate, gain,
                                getenv("USRP_CLOCK"), getenv("USRP_TIME"));
    }
    h->send = usrp_send;
    h->recv = usrp_recv;
    h->recv_block = usrp_recv_block;
    h->destroy = usrp_destroy;
    return h;
}

void nr_link_hal_destroy(nr_link_hal_t *h)
{
    if (!h)
        return;
    if (h->destroy)
        h->destroy(h->ctx);
    free(h);
}
