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
typedef void (*rx_func)(void *user_data, void *data, size_t size);
typedef size_t (*tx_func)(void *user_data, const void *data, size_t size);

// Структура канала
typedef struct channel_s {
    int mode;
    void *user_data;          // Пользовательские данные
    rx_func rx_callback;      // Функция приема
    tx_func tx_callback;      // Функция передачи
    pthread_mutex_t mutex;    // Мьютекс для thread-safe
    volatile int is_active;   // Флаг активности
} channel_t;


#endif // _NR_CHANNEL_H_