#ifndef __MEMPOOL__H__
#define __MEMPOOL__H__

#include <pthread.h>

// Структура элемента пула
typedef struct pool_item {
    void *data;
    struct pool_item *next;
} pool_item_t;

// Структура пула памяти
typedef struct {
    pool_item_t *free_list;      // Список свободных элементов
    pool_item_t *items;          // Массив всех элементов
    void *memory;                // Память для данных
    size_t item_size;            // Размер одного элемента данных
    size_t pool_size;            // Общее количество элементов
    size_t used_count;           // Количество используемых элементов
    pthread_mutex_t mutex;       // Мьютекс для синхронизации
} memory_pool_t;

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
                      size_t *used_count, size_t *free_count);


/**
 * Освобождение элемента и возврат в пул
 * 
 * @param pool Указатель на пул
 * @param ptr Указатель на данные элемента
 * @return 0 при успехе, -1 при ошибке
 */
int memory_pool_free(memory_pool_t *pool, void *ptr);
int memory_pool_free_unlocked(memory_pool_t *pool, void *ptr);

/**
 * Выделение элемента из пула
 * 
 * @param pool Указатель на пул
 * @return Указатель на данные элемента или NULL при ошибке
 */
void* memory_pool_alloc(memory_pool_t *pool);

/* Allocate an item without clearing its payload. The caller must initialize
 * every field that it will read. */
void* memory_pool_alloc_raw(memory_pool_t *pool);
void* memory_pool_alloc_raw_unlocked(memory_pool_t *pool);

/**
 * Освобождение пула памяти
 * 
 * @param pool Указатель на пул
 */
void memory_pool_destroy(memory_pool_t *pool);

/**
 * Инициализация пула памяти
 * 
 * @param pool Указатель на пул
 * @param item_size Размер одного элемента данных
 * @param pool_size Количество элементов в пуле
 * @return 0 при успехе, -1 при ошибке
 */
int memory_pool_init(memory_pool_t *pool, size_t item_size, size_t pool_size);

#endif // __MEMPOOL__H__