// Smoke-тест ZMQ-транспорта (шаг 0 плана): gNB-контекст (bind) и UE-контекст
// (connect) в одном процессе пингуют друг друга DL/UL сообщениями.
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "transport/transport.h"

int main(void)
{
    if (!tr_has_zmq()) {
        printf("transport: ZMQ not available (stub build)\n");
        return 1;
    }

    tr_ctx_t *gnb = tr_create("tcp://127.0.0.1:5600", 1,
                              "tcp://127.0.0.1:5601", 1, 1000);
    tr_ctx_t *ue = tr_create("tcp://127.0.0.1:5601", 0,
                             "tcp://127.0.0.1:5600", 0, 1000);
    if (gnb == NULL || ue == NULL) {
        printf("transport: create failed\n");
        return 1;
    }
    usleep(200000); /* дать PUSH/PULL установить соединение */

    int ok = 0;
    for (int i = 0; i < 10; i++) {
        char msg[64], buf[64];
        int n = snprintf(msg, sizeof(msg), "DL %d", i);
        if (tr_send(gnb, msg, (size_t)n) != 0) { printf("send DL %d failed\n", i); break; }
        memset(buf, 0, sizeof(buf));
        int r = tr_recv(ue, buf, sizeof(buf), 1000);
        if (r != n || memcmp(buf, msg, (size_t)n) != 0) { printf("recv DL %d mismatch\n", i); break; }

        n = snprintf(msg, sizeof(msg), "UL %d", i);
        if (tr_send(ue, msg, (size_t)n) != 0) { printf("send UL %d failed\n", i); break; }
        memset(buf, 0, sizeof(buf));
        r = tr_recv(gnb, buf, sizeof(buf), 1000);
        if (r != n || memcmp(buf, msg, (size_t)n) != 0) { printf("recv UL %d mismatch\n", i); break; }
        ok++;
    }

    tr_destroy(gnb);
    tr_destroy(ue);
    printf("transport smoke: %d/10 ok\n", ok);
    return ok == 10 ? 0 : 1;
}
