#ifndef _COMMON_UTIL_LOG_H_
#define _COMMON_UTIL_LOG_H_

#include <stdio.h>

#define LOG_E(x, ...) printf("[" #x "]" "[ E ] " __VA_ARGS__);
#define LOG_W(x, ...) printf("[" #x "]" "[ W ] " __VA_ARGS__);
#define LOG_I(x, ...) printf("[" #x "]" "[ I ] " __VA_ARGS__);
#define LOG_D(x, ...) printf("[" #x "]" "[ D ] " __VA_ARGS__);
#define LOG_BUF(x, buf, size) do {                                  \
                                printf("[" #x "] ");                \
                                for (int i = 0; i < size; i++) {    \
                                    printf("%02x", buf[i]);         \
                                }                                   \
                                printf("\n");                       \
                            } while(0)

#endif // _COMMON_UTIL_LOG_H_