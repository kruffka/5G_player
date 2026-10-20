#ifndef NR_RESOURCE_GRID_H
#define NR_RESOURCE_GRID_H

#include <stdint.h>
#include <stdbool.h>

/* На слот: 4 CC × (PDSCH + PDCCH + PUCCH + SSB/PRACH + SIB) — 64 мало,
 * при multi-CC часть аллокаций молча терялась (fill_resourceGridData
 * возвращал false), и сетка/GUI показывали не всё. */
#define MAX_ALLOCATIONS_PER_SLOT 256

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

/* --- Учёт занятости сетки по типам каналов (метрики планировщика) ------------
 * Считаем занятость в PRB-символах (PRB x символы) отдельно по типу канала,
 * чтобы разделить полезные данные абонентов (PDSCH/PUSCH) и НАКЛАДНЫЕ сигналы
 * (SSB, SIB1/SI, PRACH, PUCCH, SRS, CSI-RS). В NTN накладные особенно весомы:
 * SSB идёт на каждый луч, SIB19 возит эфемериды, PRACH-окна расширены под RTT,
 * и «утилизация PRB» без такого разделения вводит в заблуждение: у всех
 * устойчивых планировщиков она упирается в потолок, а различается полезная доля
 * (разд. 2.6, формулы (33)-(35)).
 * Реализация счётчиков — nr_mac_ovh_* в stack/mac_nr/nr_mac_api.c. */
void nr_mac_ovh_add(int type, int is_dl, uint16_t rnti, int start_rb, int num_rb,
                    int start_sym, int num_sym, int slot);
uint64_t nr_mac_ovh_get(int type);
uint64_t nr_mac_ovh_get_data(void);      /* PDSCH/PUSCH абонентов (не SIB/SI) */
uint64_t nr_mac_ovh_get_overhead(void);  /* всё остальное */
/* Занятость направления целиком (данные ∪ накладные), PRB-символы за окно:
 * is_dl != 0 — DL-сетка, 0 — UL-сетка. Основа строк U_DL/U_UL в отчёте
 * [Grid occupancy]; внутри направления перекрытия не удваиваются. */
uint64_t nr_mac_ovh_get_dir_total(int is_dl);
void nr_mac_ovh_win_reset(void);

inline static
bool fill_resourceGridData(NRResourceGridData *data, uint8_t is_dl, NRChannelType type, 
                           uint16_t rnti, int start_rb, int num_rb, int start_sym, int num_sym, int slot) 
{
    if (data == NULL || data->allocation_count >= MAX_ALLOCATIONS_PER_SLOT) {
        return false;
    }

    /* Учёт занятости: единственная точка на все каналы (см. nr_mac_ovh_* выше).
     * Раньше сетка заполнялась, но суммарная занятость нигде не считалась —
     * «PRB DL» в отчёте отражала только PDSCH абонентов (nr_mac_api.c, dl_util). */
    nr_mac_ovh_add((int)type, is_dl, rnti, start_rb, num_rb, start_sym, num_sym, slot);
    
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