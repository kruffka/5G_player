#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mempool.h"

/**
 * Инициализация пула памяти
 * 
 * @param pool Указатель на пул
 * @param item_size Размер одного элемента данных
 * @param pool_size Количество элементов в пуле
 * @return 0 при успехе, -1 при ошибке
 */
int memory_pool_init(memory_pool_t *pool, size_t item_size, size_t pool_size) {
    if (pool == NULL || item_size == 0 || pool_size == 0) {
        return -1;
    }

    // Выравнивание размера для улучшения производительности
    item_size = (item_size + sizeof(void*) - 1) & ~(sizeof(void*) - 1);
    
    // Выделение памяти для массива элементов
    pool->items = (pool_item_t*)calloc(pool_size, sizeof(pool_item_t));
    if (pool->items == NULL) {
        return -1;
    }
    
    // Выделение памяти для данных
    pool->memory = malloc(pool_size * item_size);
    if (pool->memory == NULL) {
        free(pool->items);
        return -1;
    }
    
    // Инициализация мьютекса
    if (pthread_mutex_init(&pool->mutex, NULL) != 0) {
        free(pool->items);
        free(pool->memory);
        return -1;
    }
    
    // Инициализация пула
    pool->free_list = NULL;
    pool->item_size = item_size;
    pool->pool_size = pool_size;
    pool->used_count = 0;
    
    // Создание списка свободных элементов
    char *memory_ptr = (char*)pool->memory;
    for (size_t i = 0; i < pool_size; i++) {
        pool->items[i].data = memory_ptr + i * item_size;
        pool->items[i].next = pool->free_list;
        pool->free_list = &pool->items[i];
    }
    
    return 0;
}

/**
 * Освобождение пула памяти
 * 
 * @param pool Указатель на пул
 */
void memory_pool_destroy(memory_pool_t *pool) {
    if (pool == NULL) {
        return;
    }
    
    pthread_mutex_destroy(&pool->mutex);
    free(pool->items);
    free(pool->memory);
    
    // Обнуление указателей для безопасности
    pool->items = NULL;
    pool->memory = NULL;
    pool->free_list = NULL;
    pool->used_count = 0;
    pool->pool_size = 0;
}

/**
 * Выделение элемента из пула
 * 
 * @param pool Указатель на пул
 * @return Указатель на данные элемента или NULL при ошибке
 */
void* memory_pool_alloc(memory_pool_t *pool) {
    if (pool == NULL) {
        return NULL;
    }
    
    pthread_mutex_lock(&pool->mutex);
    
    if (pool->free_list == NULL) {
        pthread_mutex_unlock(&pool->mutex);
        return NULL; // Пул пуст
    }
    
    // Извлечение элемента из начала свободного списка
    pool_item_t *item = pool->free_list;
    pool->free_list = item->next;
    pool->used_count++;
    
    pthread_mutex_unlock(&pool->mutex);
    
    // Очистка памяти (опционально)
    memset(item->data, 0, pool->item_size);
    
    return item->data;
}

void* memory_pool_alloc_raw(memory_pool_t *pool) {
    if (pool == NULL) {
        return NULL;
    }

    pthread_mutex_lock(&pool->mutex);

    if (pool->free_list == NULL) {
        pthread_mutex_unlock(&pool->mutex);
        return NULL;
    }

    pool_item_t *item = pool->free_list;
    pool->free_list = item->next;
    pool->used_count++;

    pthread_mutex_unlock(&pool->mutex);
    return item->data;
}

void* memory_pool_alloc_raw_unlocked(memory_pool_t *pool) {
    if (pool == NULL || pool->free_list == NULL)
        return NULL;

    pool_item_t *item = pool->free_list;
    pool->free_list = item->next;
    pool->used_count++;
    return item->data;
}

/**
 * Освобождение элемента и возврат в пул
 * 
 * @param pool Указатель на пул
 * @param ptr Указатель на данные элемента
 * @return 0 при успехе, -1 при ошибке
 */
int memory_pool_free(memory_pool_t *pool, void *ptr) {
    if (pool == NULL || ptr == NULL) {
        return -1;
    }
    
    // Проверка, что указатель принадлежит пулу
    char *memory_start = (char*)pool->memory;
    char *memory_end = memory_start + pool->pool_size * pool->item_size;
    char *ptr_char = (char*)ptr;
    
    if (ptr_char < memory_start || ptr_char >= memory_end) {
        return -1; // Указатель не принадлежит пулу
    }
    
    // Проверка выравнивания
    size_t offset = ptr_char - memory_start;
    if (offset % pool->item_size != 0) {
        return -1; // Неправильное выравнивание
    }
    
    pthread_mutex_lock(&pool->mutex);
    
    // Поиск соответствующего элемента
    size_t index = offset / pool->item_size;
    if (index >= pool->pool_size) {
        pthread_mutex_unlock(&pool->mutex);
        return -1;
    }
    
    pool_item_t *item = &pool->items[index];
    
    // Добавление элемента в начало свободного списка
    item->next = pool->free_list;
    pool->free_list = item;
    pool->used_count--;
    
    pthread_mutex_unlock(&pool->mutex);
    
    return 0;
}

int memory_pool_free_unlocked(memory_pool_t *pool, void *ptr) {
    if (pool == NULL || ptr == NULL)
        return -1;

    char *memory_start = (char *)pool->memory;
    char *ptr_char = (char *)ptr;
    if (ptr_char < memory_start ||
        ptr_char >= memory_start + pool->pool_size * pool->item_size)
        return -1;

    size_t offset = (size_t)(ptr_char - memory_start);
    if (offset % pool->item_size != 0)
        return -1;

    size_t index = offset / pool->item_size;
    if (index >= pool->pool_size)
        return -1;

    pool_item_t *item = &pool->items[index];
    item->next = pool->free_list;
    pool->free_list = item;
    pool->used_count--;
    return 0;
}

/**
 * Получение статистики пула
 * 
 * @param pool Указатель на пул
 * @param total_size Общий размер пула (выходной параметр)
 * @param used_count Количество используемых элементов (выходной параметр)
 * @param free_count Количество свободных элементов (выходной параметр)
 * @return 0 при успехе, -1 при ошибке
 */
int memory_pool_stats(memory_pool_t *pool, size_t *total_size, 
                      size_t *used_count, size_t *free_count) {
    if (pool == NULL) {
        return -1;
    }
    
    pthread_mutex_lock(&pool->mutex);
    
    if (total_size != NULL) {
        *total_size = pool->pool_size;
    }
    if (used_count != NULL) {
        *used_count = pool->used_count;
    }
    if (free_count != NULL) {
        *free_count = pool->pool_size - pool->used_count;
    }
    
    pthread_mutex_unlock(&pool->mutex);
    
    return 0;
}

// Пример использования
#ifdef TEST_POOL

#define ITEM_SIZE 256
#define POOL_SIZE 10

void* worker_thread(void *arg) {
    memory_pool_t *pool = (memory_pool_t*)arg;
    
    for (int i = 0; i < 5; i++) {
        // Выделение памяти из пула
        char *data = (char*)memory_pool_alloc(pool);
        if (data != NULL) {
            snprintf(data, ITEM_SIZE, "Thread %ld, iteration %d", 
                    pthread_self(), i);
            printf("Allocated: %s\n", data);
            
            // Имитация работы
            usleep(100000);
            
            // Освобождение памяти
            memory_pool_free(pool, data);
            printf("Freed memory\n");
        } else {
            printf("Failed to allocate memory\n");
        }
    }
    
    return NULL;
}

int main() {
    memory_pool_t pool;
    
    // Инициализация пула
    if (memory_pool_init(&pool, ITEM_SIZE, POOL_SIZE) != 0) {
        fprintf(stderr, "Failed to initialize memory pool\n");
        return 1;
    }
    
    printf("Memory pool initialized: item_size=%zu, pool_size=%zu\n", 
           pool.item_size, pool.pool_size);
    
    // Создание нескольких потоков для тестирования
    pthread_t threads[3];
    for (int i = 0; i < 3; i++) {
        pthread_create(&threads[i], NULL, worker_thread, &pool);
    }
    
    // Ожидание завершения потоков
    for (int i = 0; i < 3; i++) {
        pthread_join(threads[i], NULL);
    }
    
    // Вывод статистики
    size_t total, used, free;
    memory_pool_stats(&pool, &total, &used, &free);
    printf("Final stats: total=%zu, used=%zu, free=%zu\n", total, used, free);
    
    // Освобождение пула
    memory_pool_destroy(&pool);
    printf("Memory pool destroyed\n");
    
    return 0;
}

#endif