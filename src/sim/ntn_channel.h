// ntn_channel.h
#ifndef NTN_CHANNEL_H
#define NTN_CHANNEL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    double carrier_freq_hz;
    double sample_rate_hz;
    double distance_m;
    double velocity_ms;
    double tx_power_scale;
} ntn_params_t;

typedef struct {
    ntn_params_t p;
    bool active;
    
    // Флаги для раздельного управления эффектами
    bool enable_delay;
    bool enable_doppler;
    bool enable_path_loss;
    
    // Кольцевой буфер для задержки
    int16_t *ring;
    size_t   ring_len;
    size_t   ring_pos;
    
    // Текущая геометрия
    double cur_distance_m;
    double ref_distance_m;
    double delay_samples;
    double doppler_hz;
    double amp_scale;
    
    // Фаза для непрерывного доплера
    double phase_acc;
    uint32_t renorm_cnt;
    int ta_samples;
    bool apply_ta;
} ntn_link_t;

/* ==================== MAC-level NTN link (задержка в слотах) ====================
 * Аналог ntn_link_t для режима без PHY: данные уровня MAC (NR_Sched_Rsp_t для DL,
 * ul_model_request_t для UL) проходят через очередь задержки с точностью до слота.
 * Очередь обобщённая (байтовое кольцо), чтобы не тащить типы MAC в этот заголовок. */
typedef struct {
    size_t   elem_size;
    int      cap;        // ёмкость кольца = max_delay_slots + 1
    uint64_t wr;         // сколько всего элементов записано
    uint64_t rd;         // сколько всего прочитано
    uint64_t *tx_slot;   // abs-слот записи каждого элемента
    void     *data;
} ntn_delay_queue_t;

typedef struct ntn_mac_link_s {
    bool     active;
    bool     dynamic;            // обновлять задержку по орбитальной модели
    ntn_delay_queue_t dl;        // gNB -> UE
    ntn_delay_queue_t ul;        // UE -> gNB
    double   slot_duration_s;    // длительность слота [с]
    double   ue_lat_deg, ue_lon_deg, ue_alt_km;
    double   distance_m;         // текущая наклонная дальность
    int      delay_slots;        // текущая задержка (в одну сторону, слотов)
    int      max_delay_slots;    // верхняя граница (глубина очереди - 1)
} ntn_mac_link_t;

typedef struct {
    bool       is_active;
    ntn_link_t ul;   // UE -> gNB
    ntn_link_t dl;   // gNB -> UE
    ntn_mac_link_t mac_link; // MAC-уровневая задержка (режим без PHY)
} nr_channel_t;

int  ntn_mac_link_init(ntn_mac_link_t *l, int numerology,
                       double initial_distance_m, double max_distance_m,
                       int static_delay_slots, bool dynamic);
int  ntn_mac_link_alloc_queues(ntn_mac_link_t *l, size_t dl_elem_size, size_t ul_elem_size);
void ntn_mac_link_free(ntn_mac_link_t *l);
void ntn_mac_link_set_ue_position(ntn_mac_link_t *l, double lat_deg, double lon_deg, double alt_km);
int  ntn_mac_link_update_distance(ntn_mac_link_t *l,
                                  double sat_x_km, double sat_y_km, double sat_z_km);
static inline bool ntn_mac_link_active(const ntn_mac_link_t *l) { return l != NULL && l->active; }

bool ntn_mac_dl_push(ntn_mac_link_t *l, const void *pdu, uint64_t abs_slot);
bool ntn_mac_dl_pop(ntn_mac_link_t *l, uint64_t cur_abs_slot, void *out);
bool ntn_mac_ul_push(ntn_mac_link_t *l, const void *pdu, uint64_t abs_slot);
bool ntn_mac_ul_pop(ntn_mac_link_t *l, uint64_t cur_abs_slot, void *out);

#endif