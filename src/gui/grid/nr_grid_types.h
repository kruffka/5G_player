#ifndef NR_RESOURCE_GRID_H
#define NR_RESOURCE_GRID_H

#include <stdint.h>
#include <stdbool.h>

#define MAX_ALLOCATIONS_PER_SLOT 64

typedef enum {
    CHANNEL_UNKNOWN = 0,
    CHANNEL_SSB,
    CHANNEL_PDCCH,
    CHANNEL_PDSCH,
    CHANNEL_CSIRS,
    CHANNEL_PRACH,
    CHANNEL_PUSCH,
    CHANNEL_PUCCH,
    CHANNEL_SRS
} NRChannelType;

typedef struct {
    uint8_t direction : 1;  // 1 - DL (Downlink), 0 - UL (Uplink)
    uint8_t type      : 7;  // Хранит значения из NRChannelType

    uint16_t rnti;          // Идентификатор пользователя (RNTI)
    
    int start_rb;           // Начальный ресурсный блок
    int num_rb;             // Количество выделенных RB
    int start_sym;          // Абсолютный начальный OFDM-символ
    int num_sym;            // Количество символов длительности
    int slot;
    int beam;               // Индекс луча (analogue beamforming), -1 если не применимо
} NRAllocation;

// Контейнер данных для текущего обновления планировщика
typedef struct {
    int frame;
    int slot;
    int ul_future_slot;
    int timing_advance;
    
    NRAllocation allocations[MAX_ALLOCATIONS_PER_SLOT];
    int allocation_count;
} NRResourceGridData;

// Обновляет поле луча у последней добавленной аллокации (удобно, если beam не известен в момент fill)
inline static
bool set_last_allocation_beam(NRResourceGridData *data, int beam) {
    if (data == NULL || data->allocation_count == 0) return false;
    data->allocations[data->allocation_count - 1].beam = beam;
    return true;
}

inline static
bool fill_resourceGridData(NRResourceGridData *data, uint8_t is_dl, NRChannelType type, 
                           uint16_t rnti, int start_rb, int num_rb, int start_sym, int num_sym, int slot) 
{
    if (data == NULL || data->allocation_count >= MAX_ALLOCATIONS_PER_SLOT) {
        return false;
    }
    
    NRAllocation *alloc = &data->allocations[data->allocation_count++];
    
    alloc->direction = is_dl;
    alloc->type = (uint8_t)type;
    alloc->rnti = rnti;
    alloc->start_rb = start_rb;
    alloc->num_rb = num_rb;
    alloc->start_sym = start_sym;
    alloc->num_sym = num_sym;
    alloc->slot = slot;
    alloc->beam = -1; // не известно, пока не заполнено set_last_allocation_beam()
    return true;
}

#endif // NR_RESOURCE_GRID_H