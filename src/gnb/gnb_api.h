#ifndef _GNB_API_H_
#define _GNB_API_H_

#include "log.h"
#include "stack/rlc_nr/nr_rlc_api.h"
#include "stack/mac_nr/nr_mac_api.h"
#include "stack/phy_nr/nr_phy_api.h"
#include "stack/mac_nr/NR_MAC_gNB/nr_mac_gNB.h"
#include "stack/phy_nr/PHY/defs_gNB.h"
#include "sim/orbital_math.h"

typedef struct nr_gNB_config_s {
    uint32_t cell_id;
    uint32_t gNB_id;
    rlc_config_t *rlc;
    gnb_mac_config_t *mac;
    phy_config_t *phy;

    double altitude_km;          // Высота орбиты [км]
    double inclination_deg;      // Наклонение [градусы]
    double raan_deg;             // Долгота восходящего узла [градусы]
    double arg_perigee_deg;      // Аргумент перигея [градусы]
    double mean_anomaly_deg;     // Средняя аномалия [градусы]
    double eccentricity;         // Эксцентриситет (безразмерный)
    double initial_latitude;
    double initial_longitude;
} nr_gNB_config_t;

typedef struct nr_gNB_stack_s {
    nr_rlc_t *rlc; // gnb
    nr_mac_gnb_t *mac;
    PHY_VARS_gNB *phy;
    nr_gNB_config_t *gnb_cfg;
} nr_gNB_stack_t;

typedef struct nr_gNB_s {
    uint32_t cell_id;
    uint32_t gNB_id;
    int frame_tx;
    int slot_tx;
    int frame_rx;
    int slot_rx;
    nr_gNB_stack_t stack;

    // Орбитальные параметры
    orbital_elements_t orbit;
    
    double latitude;      // [градусы] - для визуализации
    double longitude;     // [градусы] - для визуализации
    double altitude_km;   // [км] - для визуализации
    
    // ECEF координаты [км] - для расчетов канала
    double x_ecef, y_ecef, z_ecef;
    
    // ECEF скорость [км/с] - для доплера
    double vx_ecef, vy_ecef, vz_ecef;
    
    // Предыдущие ECEF координаты [км] - для численного дифференцирования
    double prev_x_ecef, prev_y_ecef, prev_z_ecef;

} nr_gnb_t;


void nr_gnb_app_deinit(nr_gnb_t *gNB);

nr_gnb_t *nr_gnb_app_init(nr_gNB_config_t *gNB_cfg);

// MAC
void gNB_dl_scheduler(nr_mac_gnb_t *gNB, frame_t frame, slot_t slot, NR_Sched_Rsp_t *sched_info);
void gNB_ul_scheduler(nr_mac_gnb_t *gNB, frame_t frame, slot_t slot, NR_Sched_Rsp_t *sched_info);

// stack
void gnb_tx_tick(nr_gnb_t *gNB, void *data);
void gnb_rx_tick(nr_gnb_t *gNB, void *data);

// Обновить SIB19 positionVelocity-r17 из орбитальной модели (ECEF, epoch = текущий SFN/subframe)
bool nr_gnb_update_sib19_ephemeris(nr_gnb_t *gnb, double time_sec);
bool nr_gnb_update_sib19_ephemeris_state(nr_gnb_t *gnb,
                                         double x_ecef, double y_ecef, double z_ecef,
                                         double vx_ecef, double vy_ecef, double vz_ecef);

#endif // _GNB_API_H_