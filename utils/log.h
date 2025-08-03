#ifndef _COMMON_UTIL_LOG_H_
#define _COMMON_UTIL_LOG_H_

#include <stdio.h>

#define LOG_E(x, ...) printf("[ E ] " __VA_ARGS__);
#define LOG_W(x, ...) printf("[ W ] " __VA_ARGS__);
#define LOG_I(x, ...) printf("[ I ] " __VA_ARGS__);
#define LOG_D(x, ...) printf("[ D ] " __VA_ARGS__);

#endif // _COMMON_UTIL_LOG_H_