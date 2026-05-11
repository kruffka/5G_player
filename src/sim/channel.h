#ifndef _NR_CHANNEL_H_
#define _NR_CHANNEL_H_

#include <stdio.h>


// Режимы работы канала
enum {
    CHANNEL_EMPTY = 0,
    CHANNEL_LOCAL_MODE,
    CHANNEL_TCP_MODE,
    CHANNEL_USRP_MODE,
};

// Типы функций обратного вызова
typedef void (*dl_func)(void *gnb, const void *ue, int samples);
typedef void (*ul_func)(void *gnb, const void *ue, int samples);

// Структура канала
typedef struct channel_s {
    int mode;
    void *user_data;          // Пользовательские данные
    dl_func channel_apply_dl; // Канал: path loss, doppler, delay
    ul_func channel_apply_ul; // Канал: path loss, doppler, delay
    pthread_mutex_t mutex;    // Мьютекс для thread-safe
    volatile int is_active;   // Флаг активности
} channel_t;


#endif // _NR_CHANNEL_H_