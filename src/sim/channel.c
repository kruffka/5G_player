#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <pthread.h>
#include "channel.h"

/**
 * Инициализация канала
 */
int channel_init(channel_t *channel, int mode, void *user_data) {
    if (channel == NULL || mode < CHANNEL_EMPTY || mode > CHANNEL_USRP_MODE) {
        return -1;
    }
    
    if (pthread_mutex_init(&channel->mutex, NULL) != 0) {
        return -1;
    }
    
    channel->mode = mode;
    channel->user_data = user_data;
    channel->rx_callback = NULL;
    channel->tx_callback = NULL;
    channel->is_active = 0;
    
    return 0;
}

/**
 * Установка функции приема
 */
int channel_set_rx_callback(channel_t *channel, rx_func callback) {
    if (channel == NULL) {
        return -1;
    }
    
    pthread_mutex_lock(&channel->mutex);
    channel->rx_callback = callback;
    pthread_mutex_unlock(&channel->mutex);
    
    return 0;
}

/**
 * Установка функции передачи
 */
int channel_set_tx_callback(channel_t *channel, tx_func callback) {
    if (channel == NULL) {
        return -1;
    }
    
    pthread_mutex_lock(&channel->mutex);
    channel->tx_callback = callback;
    pthread_mutex_unlock(&channel->mutex);
    
    return 0;
}

/**
 * Активация канала
 */
int channel_start(channel_t *channel) {
    if (channel == NULL) {
        return -1;
    }
    
    pthread_mutex_lock(&channel->mutex);
    channel->is_active = 1;
    pthread_mutex_unlock(&channel->mutex);
    
    return 0;
}

/**
 * Деактивация канала
 */
int channel_stop(channel_t *channel) {
    if (channel == NULL) {
        return -1;
    }
    
    pthread_mutex_lock(&channel->mutex);
    channel->is_active = 0;
    pthread_mutex_unlock(&channel->mutex);
    
    return 0;
}

/**
 * Отправка данных через канал
 */
size_t channel_send(channel_t *channel, const void *data, size_t size) {
    if (channel == NULL || data == NULL || size == 0) {
        return 0;
    }
    
    pthread_mutex_lock(&channel->mutex);
    
    size_t result = 0;
    if (channel->is_active && channel->tx_callback != NULL) {
        result = channel->tx_callback(channel->user_data, data, size);
    }
    
    pthread_mutex_unlock(&channel->mutex);
    return result;
}

/**
 * Обработка принятых данных (вызывается извне при поступлении данных)
 */
int channel_receive(channel_t *channel, void *data, size_t size) {
    if (channel == NULL || data == NULL || size == 0) {
        return -1;
    }
    
    pthread_mutex_lock(&channel->mutex);
    
    int result = -1;
    if (channel->is_active && channel->rx_callback != NULL) {
        channel->rx_callback(channel->user_data, data, size);
        result = 0;
    }
    
    pthread_mutex_unlock(&channel->mutex);
    return result;
}

/**
 * Получение режима канала
 */
int channel_get_mode(channel_t *channel) {
    if (channel == NULL) {
        return CHANNEL_EMPTY;
    }
    
    pthread_mutex_lock(&channel->mutex);
    int mode = channel->mode;
    pthread_mutex_unlock(&channel->mutex);
    
    return mode;
}

/**
 * Изменение режима канала
 */
int channel_set_mode(channel_t *channel, int mode) {
    if (channel == NULL || mode < CHANNEL_EMPTY || mode > CHANNEL_USRP_MODE) {
        return -1;
    }
    
    pthread_mutex_lock(&channel->mutex);
    channel->mode = mode;
    pthread_mutex_unlock(&channel->mutex);
    
    return 0;
}

/**
 * Освобождение ресурсов канала
 */
void channel_destroy(channel_t *channel) {
    if (channel == NULL) {
        return;
    }
    
    channel_stop(channel);
    pthread_mutex_destroy(&channel->mutex);
    
    // Обнуление полей для безопасности
    memset(channel, 0, sizeof(channel_t));
}

// Примеры реализации конкретных режимов

// Локальный режим (буферизация в памяти)
typedef struct {
    void *buffer;
    size_t buffer_size;
    size_t data_size;
} local_mode_data_t;

void local_rx_callback(void *user_data, void *data, size_t size) {
    local_mode_data_t *local_data = (local_mode_data_t *)user_data;
    printf("Local RX: Received %zu bytes\n", size);
    
    if (local_data->buffer != NULL && size <= local_data->buffer_size) {
        memcpy(local_data->buffer, data, size);
        local_data->data_size = size;
    }
}

size_t local_tx_callback(void *user_data, const void *data, size_t size) {
    local_mode_data_t *local_data = (local_mode_data_t *)user_data;
    printf("Local TX: Sending %zu bytes\n", size);
    
    // В локальном режиме просто возвращаем размер
    return size;
}

// TCP режим
typedef struct {
    int socket_fd;
    const char *host;
    int port;
} tcp_mode_data_t;

void tcp_rx_callback(void *user_data, void *data, size_t size) {
    tcp_mode_data_t *tcp_data = (tcp_mode_data_t *)user_data;
    printf("TCP RX: Received %zu bytes from %s:%d\n", 
           size, tcp_data->host, tcp_data->port);
}

size_t tcp_tx_callback(void *user_data, const void *data, size_t size) {
    tcp_mode_data_t *tcp_data = (tcp_mode_data_t *)user_data;
    printf("TCP TX: Sending %zu bytes to %s:%d\n", 
           size, tcp_data->host, tcp_data->port);
    
    // Здесь была бы реальная отправка по TCP
    return size;
}

// USRP режим
typedef struct {
    const char *device_args;
    double frequency;
    double sample_rate;
} usrp_mode_data_t;

void usrp_rx_callback(void *user_data, void *data, size_t size) {
    usrp_mode_data_t *usrp_data = (usrp_mode_data_t *)user_data;
    printf("USRP RX: Received %zu samples at %.1f MHz\n", 
           size / sizeof(float), usrp_data->frequency / 1e6);
}

size_t usrp_tx_callback(void *user_data, const void *data, size_t size) {
    usrp_mode_data_t *usrp_data = (usrp_mode_data_t *)user_data;
    printf("USRP TX: Sending %zu samples at %.1f MHz\n", 
           size / sizeof(float), usrp_data->frequency / 1e6);
    
    return size;
}

// Пример использования
#ifdef TEST_CHANNEL

int main() {
    channel_t channel;
    
    // Тестирование локального режима
    local_mode_data_t local_data = {
        .buffer = malloc(1024),
        .buffer_size = 1024,
        .data_size = 0
    };
    
    if (channel_init(&channel, CHANNEL_LOCAL_MODE, &local_data) != 0) {
        fprintf(stderr, "Failed to initialize channel\n");
        return 1;
    }
    
    channel_set_rx_callback(&channel, local_rx_callback);
    channel_set_tx_callback(&channel, local_tx_callback);
    channel_start(&channel);
    
    // Тестирование отправки
    char test_data[] = "Hello, Channel!";
    size_t sent = channel_send(&channel, test_data, sizeof(test_data));
    printf("Sent %zu bytes\n", sent);
    
    // Тестирование приема
    char rx_data[100];
    channel_receive(&channel, rx_data, sizeof(rx_data));
    
    channel_stop(&channel);
    channel_destroy(&channel);
    free(local_data.buffer);
    
    printf("Channel test completed\n");
    return 0;
}

#endif