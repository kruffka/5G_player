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

/* ==================== Упрощённая link-budget модель SINR/BLER (mac2mac) ====
 * Формула (FSPL + коррекция на угол места):
 *   FSPL_dB       = 20*log10(d_km*1000) + 20*log10(f_hz) - 147.55
 *   L_atm_dB(el)  = L_ZENITH_DB / sin(max(el_deg, MIN_ELEVATION_DEG))
 *   SINR_dB       = EIRP_dBm + G_RX_DB - FSPL_dB - L_atm_dB - L_POL_DB
 *                   - (N0_dBm + NF_DB) - I_DB
 * где N0_dBm = -174 + 10*log10(bw_hz) - тепловой шум приёмника.
 * Сигмоида SINR->BLER (Шаг 1, без зависимости от MCS в первой версии):
 *   BLER(SINR) = 1 / (1 + exp((SINR - SINR_50) / SLOPE))
 * ограничено диапазоном [NR_CHANNEL_BLER_MIN, NR_CHANNEL_BLER_MAX].
 * ============================================================================ */

/* Атмосфера/поляризация/шум-фактор/интерференция - типовые значения Ka/Ku. */
#define NR_CHANNEL_L_ZENITH_DB   0.5   // атмосферные потери в зените, дБ
#define NR_CHANNEL_L_POL_DB      3.0   // поляризационные потери, дБ
#define NR_CHANNEL_NF_DB         7.0   // шум-фактор приёмника, дБ
#define NR_CHANNEL_I_DB          2.0   // запас на интерференцию, дБ
#define NR_CHANNEL_MIN_ELEVATION_DEG 5.0 // маска по углу места (защита от деления на ~0)

/* Сигмоида SINR->BLER: единые параметры (без зависимости от MCS, первая версия). */
#define NR_CHANNEL_SINR50_DB_DEFAULT  8.0  // точка перегиба (QPSK R=1/3, типично)
#define NR_CHANNEL_SLOPE_DB_DEFAULT   2.0

/* Приближение SINR_50(mcs)/slope(mcs), используется только если явно включена
 * MCS-зависимость (см. nr_channel_bler_sigmoid_mcs()). */
#define NR_CHANNEL_SINR50_DB(mcs)  (5.0 + 2.5 * (double)(mcs))
#define NR_CHANNEL_SLOPE_DB(mcs)   (1.5 + 0.1 * (double)(mcs))

#define NR_CHANNEL_BLER_MIN 1e-4
#define NR_CHANNEL_BLER_MAX 0.99

/* EIRP/G_rx по умолчанию (типовые для Ka-диапазона LEO VSAT), используются,
 * если конкретные значения не заданы в channel_model конфига. */
#define NR_CHANNEL_DEFAULT_EIRP_DBM  50.0
#define NR_CHANNEL_DEFAULT_GRX_DB    35.0

/* SINR по упрощённой модели свободного пространства с коррекцией на угол
 * места. d_m - наклонная дальность [м], f_hz - несущая [Гц],
 * elevation_deg - угол места [градусы], eirp_dbm/g_rx_db - параметры
 * передатчика/приёмника (антенны + усилители), bw_hz - полоса приёмника
 * для расчёта теплового шума. */
double nr_channel_calc_sinr(double d_m, double f_hz, double elevation_deg,
                            double eirp_dbm, double g_rx_db, double bw_hz);

/* SINR[dB] -> BLER, единая сигмоида без зависимости от MCS (первая версия). */
double nr_channel_bler_sigmoid(double sinr_db);

/* SINR[dB] -> BLER с приближённой MCS-зависимостью (см. макросы выше). */
double nr_channel_bler_sigmoid_mcs(double sinr_db, int mcs);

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
                       bool dynamic);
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