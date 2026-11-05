#ifndef _COMMON_UTIL_LOG_H_
#define _COMMON_UTIL_LOG_H_

#include <stdio.h>
#include <time.h>

#define ANSI_COLOR_RED     "\x1b[31m"
#define ANSI_COLOR_GREEN   "\x1b[32m"
#define ANSI_COLOR_YELLOW  "\x1b[33m"
#define ANSI_COLOR_BLUE    "\x1b[34m"
#define ANSI_COLOR_MAGENTA "\x1b[35m"
#define ANSI_COLOR_CYAN    "\x1b[36m"
#define ANSI_COLOR_RESET   "\x1b[0m"

/*
 * Asynchronous logging.
 *
 * LOG_E/W/I format their message into a bounded queue and a dedicated worker
 * thread prints it, so the hot path (simulation / UE / gNB tick threads) pays
 * only one vsnprintf + a short mutex hold instead of several printfs with a
 * flush to the terminal. The worker keeps messages ordered and prints them
 * under a single consumer, which also removes inter-thread interleaving.
 *
 * Set SIM_ASYNC_LOG=0 to restore synchronous printing (e.g. for gdb).
 * The queue never blocks the producer: if it is full the message is dropped
 * and a drop counter is kept (see log_dropped()).
 */

typedef enum {
    LOG_LVL_ERR = 0,
    LOG_LVL_WARN,
    LOG_LVL_INFO,
} log_level_t;

/* Format + enqueue one log line. Thread-safe, never blocks on the terminal. */
void log_write(log_level_t lvl, const char *comp, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

/* Messages below this level are dropped BEFORE formatting (perf knob). */
void log_set_min_level(log_level_t lvl);

/* Number of messages dropped because the async queue was full. */
unsigned long log_dropped(void);

/* Flush the queue and stop the worker thread (called automatically at exit). */
void log_shutdown(void);

// Основные макросы логирования
#define LOG_E(x, ...) log_write(LOG_LVL_ERR,  #x, __VA_ARGS__)
#define LOG_W(x, ...) log_write(LOG_LVL_WARN, #x, __VA_ARGS__)
#define LOG_I(x, ...) log_write(LOG_LVL_INFO, #x, __VA_ARGS__)
#define LOG_D(x, ...)   /* debug logging is compiled out */

#define LOG_BUF(x, buf, size) do {                                  \
                                printf("[" #x "] ");                \
                                for (int i = 0; i < size; i++) {    \
                                    printf("%02x", buf[i]);         \
                                }                                   \
                                printf("\n");                       \
                            } while(0)

#endif // _COMMON_UTIL_LOG_H_