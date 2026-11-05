#include "transport.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if HAVE_ZMQ
#include <zmq.h>
#endif

struct tr_ctx {
#if HAVE_ZMQ
    void *zctx;
    void *send_sock; /* PUSH */
    void *recv_sock; /* PULL */
#endif
};

#if HAVE_ZMQ
static void *mk_sock(void *zctx, int type, const char *ep, int bind, int hwm)
{
    void *s = zmq_socket(zctx, type);
    if (s == NULL)
        return NULL;
    if (hwm > 0) {
        zmq_setsockopt(s, ZMQ_SNDHWM, &hwm, sizeof(hwm));
        zmq_setsockopt(s, ZMQ_RCVHWM, &hwm, sizeof(hwm));
    }
    int rc = bind ? zmq_bind(s, ep) : zmq_connect(s, ep);
    if (rc != 0) {
        fprintf(stderr, "transport: %s %s failed: %s\n",
                bind ? "bind" : "connect", ep, zmq_strerror(zmq_errno()));
        zmq_close(s);
        return NULL;
    }
    return s;
}
#endif

tr_ctx_t *tr_create(const char *send_ep, int send_bind,
                    const char *recv_ep, int recv_bind, int hwm)
{
    tr_ctx_t *t = calloc(1, sizeof(*t));
    if (t == NULL)
        return NULL;
#if HAVE_ZMQ
    if (hwm <= 0)
        hwm = 1000;
    t->zctx = zmq_ctx_new();
    if (t->zctx == NULL) {
        free(t);
        return NULL;
    }
    t->send_sock = mk_sock(t->zctx, ZMQ_PUSH, send_ep, send_bind, hwm);
    t->recv_sock = mk_sock(t->zctx, ZMQ_PULL, recv_ep, recv_bind, hwm);
    if (t->send_sock == NULL || t->recv_sock == NULL) {
        tr_destroy(t);
        return NULL;
    }
#else
    (void)send_ep; (void)send_bind; (void)recv_ep; (void)recv_bind; (void)hwm;
    free(t);
    return NULL;
#endif
    return t;
}

void tr_destroy(tr_ctx_t *t)
{
    if (t == NULL)
        return;
#if HAVE_ZMQ
    if (t->send_sock) zmq_close(t->send_sock);
    if (t->recv_sock) zmq_close(t->recv_sock);
    if (t->zctx) zmq_ctx_term(t->zctx);
#endif
    free(t);
}

int tr_send(tr_ctx_t *t, const void *buf, size_t len)
{
#if HAVE_ZMQ
    int rc = zmq_send(t->send_sock, buf, len, 0);
    return rc < 0 ? -1 : 0;
#else
    (void)t; (void)buf; (void)len;
    return -1;
#endif
}

int tr_recv(tr_ctx_t *t, void *buf, size_t cap, int timeout_ms)
{
#if HAVE_ZMQ
    if (timeout_ms >= 0) {
        int tmo = timeout_ms;
        zmq_setsockopt(t->recv_sock, ZMQ_RCVTIMEO, &tmo, sizeof(tmo));
    }
    return zmq_recv(t->recv_sock, buf, cap, 0);
#else
    (void)t; (void)buf; (void)cap; (void)timeout_ms;
    return -1;
#endif
}

int tr_has_zmq(void)
{
#if HAVE_ZMQ
    return 1;
#else
    return 0;
#endif
}
