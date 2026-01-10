#ifndef _COMMON_UTIL_LOG_H_
#define _COMMON_UTIL_LOG_H_

#include <stdio.h>

#define ANSI_COLOR_RED     "\x1b[31m"
#define ANSI_COLOR_GREEN   "\x1b[32m"
#define ANSI_COLOR_YELLOW  "\x1b[33m"
#define ANSI_COLOR_BLUE    "\x1b[34m"
#define ANSI_COLOR_MAGENTA "\x1b[35m"
#define ANSI_COLOR_CYAN    "\x1b[36m"
#define ANSI_COLOR_RESET   "\x1b[0m"

#define LOG_E(x, ...) do { printf(ANSI_COLOR_RED "[" #x "]" "[ E ] " __VA_ARGS__); printf(ANSI_COLOR_RESET); } while (0)
#define LOG_W(x, ...) do { printf(ANSI_COLOR_YELLOW "[" #x "]" "[ W ] " __VA_ARGS__); printf(ANSI_COLOR_RESET); } while (0)
#define LOG_I(x, ...) do { printf("[" #x "]" "[ I ] " __VA_ARGS__); printf(ANSI_COLOR_RESET); } while (0)
#define LOG_D(x, ...) 

//do { printf(ANSI_COLOR_BLUE "[" #x "]" "[ D ] " __VA_ARGS__); printf(ANSI_COLOR_RESET); } while (0)
#define LOG_BUF(x, buf, size) do {                                  \
                                printf("[" #x "] ");                \
                                for (int i = 0; i < size; i++) {    \
                                    printf("%02x", buf[i]);         \
                                }                                   \
                                printf("\n");                       \
                            } while(0)

#endif // _COMMON_UTIL_LOG_H_