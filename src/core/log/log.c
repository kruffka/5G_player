// Asynchronous logging backend for log.h.
// Producers (any thread, C or C++) format into a bounded FIFO of malloc'd
// strings; a single worker thread drains it to stdout and flushes.
// SIM_ASYNC_LOG=0 falls back to direct synchronous printing.

#include <pthread.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <time.h>

#include "log.h"

#define LOG_QUEUE_CAP 8192  /* max queued messages       */
#define LOG_MSG_MAX   2048  /* max formatted line length */
#define LOG_TIME_MAX  64

typedef struct {
    char *msg;
    int   lvl;   /* log_level_t of the queued message */
} log_item_t;

typedef struct {
    pthread_mutex_t m;
    pthread_cond_t  not_empty;
    log_item_t      q[LOG_QUEUE_CAP];
    int             head, tail, count;
    unsigned long   dropped;
    int             async_enabled; /* cached env lookup    */
    int             started;
    int             stopping;
    pthread_t       worker;
    int             worker_valid;
} log_state_t;

static log_state_t g_log = {
    .m = PTHREAD_MUTEX_INITIALIZER,
    .not_empty = PTHREAD_COND_INITIALIZER,
};

static void *log_worker(void *arg);

static const char *lvl_color(log_level_t lvl) {
    switch (lvl) {
        case LOG_LVL_ERR:  return ANSI_COLOR_RED;
        case LOG_LVL_WARN: return ANSI_COLOR_YELLOW;
        default:           return "";
    }
}

static const char *lvl_tag(log_level_t lvl) {
    switch (lvl) {
        case LOG_LVL_ERR:  return " E ";
        case LOG_LVL_WARN: return " W ";
        default:           return " I ";
    }
}

static void format_timestamp(char *dst, size_t cap) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tmv;
    localtime_r(&ts.tv_sec, &tmv);
    snprintf(dst, cap, "[%04d-%02d-%02d %02d:%02d:%02d]",
             tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
}

static void log_start_worker_locked(void) {
    const char *env = getenv("SIM_ASYNC_LOG");
    g_log.async_enabled = !(env && env[0] == '0');
    if (!g_log.async_enabled)
        return;
    if (pthread_create(&g_log.worker, NULL, log_worker, NULL) == 0)
        g_log.worker_valid = 1;
    else
        g_log.async_enabled = 0;
}

/* One message to stdout. No newline is added: callers pass it in the format
 * (as before), and no flush: the caller decides when to flush. */
static void log_print_direct(const char *line, int lvl) {
    const char *c = lvl_color(lvl);
    if (c[0] != '\0')
        fputs(c, stdout);
    fputs(line, stdout);
    if (c[0] != '\0')
        fputs(ANSI_COLOR_RESET, stdout);
}

static void *log_worker(void *arg) {
    (void)arg;
    pthread_mutex_lock(&g_log.m);
    for (;;) {
        while (g_log.count == 0 && !g_log.stopping)
            pthread_cond_wait(&g_log.not_empty, &g_log.m);

        /* Remember the batch size, release the lock while printing. */
        int batch = g_log.count;
        pthread_mutex_unlock(&g_log.m);

        for (int i = 0; i < batch; i++) {
            pthread_mutex_lock(&g_log.m);
            if (g_log.count == 0) {
                pthread_mutex_unlock(&g_log.m);
                break;
            }
            char *msg = g_log.q[g_log.head].msg;
            int   lvl = g_log.q[g_log.head].lvl;
            g_log.head = (g_log.head + 1) % LOG_QUEUE_CAP;
            g_log.count--;
            pthread_mutex_unlock(&g_log.m);

            log_print_direct(msg, lvl);
            free(msg);
        }
        fflush(stdout);

        pthread_mutex_lock(&g_log.m);
        if (g_log.stopping && g_log.count == 0)
            break;
    }
    pthread_mutex_unlock(&g_log.m);
    return NULL;
}

static int g_min_level = LOG_LVL_INFO;

void log_set_min_level(log_level_t lvl) {
    g_min_level = (int)lvl;
}

/* LOG_LEVEL=err|warn|info (or 0|1|2) drops lower-level messages before any
 * formatting/allocation: a large win on RACH-heavy 32-UE runs. */
__attribute__((constructor))
static void log_init_level_from_env(void) {
    const char *e = getenv("LOG_LEVEL");
    if (!e) return;
    if (e[0] == 'e' || e[0] == 'E') g_min_level = LOG_LVL_ERR;
    else if (e[0] == 'w' || e[0] == 'W') g_min_level = LOG_LVL_WARN;
    else if (e[0] == 'i' || e[0] == 'I') g_min_level = LOG_LVL_INFO;
    else if (e[0] >= '0' && e[0] <= '2') g_min_level = e[0] - '0';
}

void log_write(log_level_t lvl, const char *comp, const char *fmt, ...) {
    if ((int)lvl < g_min_level)
        return;
    char ts[LOG_TIME_MAX];
    format_timestamp(ts, sizeof(ts));

    char prefix[LOG_TIME_MAX + 64];
    snprintf(prefix, sizeof(prefix), "%s[%s][%s] ", ts, comp, lvl_tag(lvl));

    char body[LOG_MSG_MAX];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);
    if (n < 0)
        n = 0;
    if ((size_t)n >= sizeof(body))
        n = sizeof(body) - 1;

    size_t plen = strlen(prefix);
    size_t total = plen + (size_t)n + 1; /* + NUL */
    char *line = (char *)malloc(total);
    if (!line)
        return; /* OOM: drop silently */
    memcpy(line, prefix, plen);
    memcpy(line + plen, body, (size_t)n + 1);

    pthread_mutex_lock(&g_log.m);
    if (!g_log.started) {
        g_log.started = 1;
        log_start_worker_locked();
        atexit(log_shutdown);
    }
    if (g_log.async_enabled && !g_log.stopping && g_log.count < LOG_QUEUE_CAP) {
        g_log.q[g_log.tail].msg = line;
        g_log.q[g_log.tail].lvl = (int)lvl;
        g_log.tail = (g_log.tail + 1) % LOG_QUEUE_CAP;
        g_log.count++;
        pthread_cond_signal(&g_log.not_empty);
        pthread_mutex_unlock(&g_log.m);
        return;
    }
    if (g_log.async_enabled && g_log.count >= LOG_QUEUE_CAP)
        g_log.dropped++;
    int sync_now = g_log.async_enabled && g_log.count >= LOG_QUEUE_CAP;
    pthread_mutex_unlock(&g_log.m);

    if (!sync_now) {
        log_print_direct(line, (int)lvl); /* async disabled: direct print */
        fflush(stdout);
    } else if (lvl != LOG_LVL_INFO) {
        log_print_direct(line, (int)lvl); /* queue full: never drop E/W */
        fflush(stdout);
    }
    /* queue full + INFO: dropped */
    free(line);
}

unsigned long log_dropped(void) {
    return g_log.dropped;
}

void log_shutdown(void) {
    pthread_mutex_lock(&g_log.m);
    if (!g_log.started || g_log.stopping) {
        g_log.stopping = 1;
        pthread_mutex_unlock(&g_log.m);
        return;
    }
    g_log.stopping = 1;
    int valid = g_log.worker_valid;
    pthread_cond_broadcast(&g_log.not_empty);
    pthread_mutex_unlock(&g_log.m);

    if (valid)
        pthread_join(g_log.worker, NULL);
    fflush(stdout);
}