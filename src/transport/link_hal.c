/* HAL обмена gNB<->UE: local (in-memory) / ZMQ / USRP-заглушка.
 *
 * ВАЖНО про потоки: ZMQ-сокеты НЕ потокобезопасны, поэтому в zmq-бэкенде
 * каждый сокет защищён мьютексом (весь сокет-оперирующий участок под lock).
 * local-очередь тоже под мьютексом. Так HAL можно звать из UE-воркеров или
 * тик-потока без гонок. */

#include "link_hal.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if HAVE_ZMQ
#include <zmq.h>
#endif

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

static int local_recv(void *ctx, nr_hal_dir_t dir, int g, int u,
                      void *buf, size_t cap, uint64_t now_tick)
{
    local_ctx_t *lc = ctx;
    pthread_mutex_lock(&lc->mu);
    for (lmsg_t **pp = &lc->head; *pp; pp = &(*pp)->next) {
        lmsg_t *m = *pp;
        if (m->dir != dir || m->g != g || m->u != u || m->deliver_tick > now_tick)
            continue;
        size_t n = m->len < cap ? m->len : cap;
        memcpy(buf, m->data, n);
        *pp = m->next;
        free(m);
        pthread_mutex_unlock(&lc->mu);
        return (int)n;
    }
    pthread_mutex_unlock(&lc->mu);
    return 0;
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

typedef struct {
    void *zctx;
    void *push;
    void *pull;
    pthread_mutex_t mu;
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

static int zmq_recv_op(void *ctx, nr_hal_dir_t dir, int g, int u,
                       void *buf, size_t cap, uint64_t now_tick)
{
    zmq_ctx_t *zc = ctx;
    int rv = 0;
    pthread_mutex_lock(&zc->mu);
    for (;;) {
        uint8_t hdr[ZH_HDR];
        int n = zmq_recv(zc->pull, hdr, sizeof(hdr), ZMQ_DONTWAIT);
        if (n < 0)
            break; /* EAGAIN -> пусто */
        if (n != ZH_HDR || get_u32(hdr) != ZH_MAGIC) {
            /* битый хедер: съесть возможный payload и выйти */
            uint8_t tmp[256];
            while (zmq_recv(zc->pull, tmp, sizeof(tmp), ZMQ_DONTWAIT) >= 0) {}
            break;
        }
        uint32_t len = get_u32(hdr + 24);
        /* читаем payload целиком во временный буфер */
        uint8_t *tmp = len ? malloc(len) : NULL;
        int got = -1;
        if (!len) {
            got = 0;
        } else if (tmp) {
            int r = 0;
            while ((size_t)r < len) {
                int k = zmq_recv(zc->pull, tmp + r, len - (size_t)r, 0);
                if (k <= 0) { r = -1; break; }
                r += k;
            }
            got = r;
        }
        int match = (hdr[5] == (uint8_t)dir) && (get_u32(hdr + 8) == (uint32_t)g) &&
                    (get_u32(hdr + 12) == (uint32_t)u) &&
                    (get_u64(hdr + 16) <= now_tick);
        if (match && got >= 0) {
            size_t take = (size_t)len < cap ? len : cap;
            if (take)
                memcpy(buf, tmp, take);
            rv = (int)take;
            free(tmp);
            break;
        }
        free(tmp); /* не наш/рано — отбрасываем (упрощённый single-link режим) */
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
    (void)ctx; (void)dir; (void)g; (void)u; (void)buf; (void)len; (void)deliver_tick;
    return -1; /* USRP/PHY: ещё не подключён */
}
static int usrp_recv(void *ctx, nr_hal_dir_t dir, int g, int u,
                     void *buf, size_t cap, uint64_t now_tick)
{
    (void)ctx; (void)dir; (void)g; (void)u; (void)buf; (void)cap; (void)now_tick;
    return 0;
}
static void usrp_destroy(void *ctx) { (void)ctx; }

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
        h->destroy = zmq_destroy_op;
        return h;
#else
        (void)send_ep; (void)send_bind; (void)recv_ep; (void)recv_bind;
        free(h);
        return NULL;
#endif
    }

    /* USRP/PHY — пока заглушка: модель может работать, но обмен через PHY ещё
     * не подключён (Tier 2). */
    h->ctx = NULL;
    h->send = usrp_send;
    h->recv = usrp_recv;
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
