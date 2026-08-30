#ifndef ORBITAL_MECHANICS_H
#define ORBITAL_MECHANICS_H
#include <math.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Физические константы
#define C_LIGHT             299792458.0      // м/с
#define EARTH_RADIUS_KM 6371.0
#define EARTH_ROTATION_RATE 0.00007292115   // рад/с
#define EARTH_ECCENTRICITY 0.0818191908426
#define EARTH_ECCENTRICITY_SQ (EARTH_ECCENTRICITY * EARTH_ECCENTRICITY)
#define GRAVITATIONAL_CONSTANT 398600.4418  // км³/с²
#define TWO_PI  6.283185307179586
// Вспомогательные макросы
#define DEG2RAD(x) ((x) * M_PI / 180.0)
#define RAD2DEG(x) ((x) * 180.0 / M_PI)

// Структура для позиции в 3D
typedef struct {
    double x, y, z;      // ECEF координаты [км]
    double lat, lon, alt; // LLA координаты [градусы, км]
} ecef_pos_t;

// Структура для скорости
typedef struct {
    double vx, vy, vz;   // ECEF скорость [км/с]
} ecef_vel_t;

typedef struct {
    double semi_major_axis;      // a [км]
    double eccentricity;          // e
    double inclination;           // i [рад]
    double raan;                  // Ω [рад]
    double arg_perigee;           // ω [рад]
    double mean_anomaly;          // M [рад]
    double mean_motion;           // n [рад/с] - СРЕДНЕЕ ДВИЖЕНИЕ
    double epoch;                 // Эпоха
} orbital_elements_t;


void calculate_satellite_position(orbital_elements_t *orb, double time,
                                  double *x, double *y, double *z);
void calculate_satellite_velocity_eci(orbital_elements_t *orb, double time,
                                      double *vx, double *vy, double *vz);
void eci_to_ecef(double x_eci, double y_eci, double z_eci, double time,
                 double *x_ecef, double *y_ecef, double *z_ecef);
void eci_vel_to_ecef(double vx_eci, double vy_eci, double vz_eci,
                     double x_ecef, double y_ecef, double z_ecef, double time,
                     double *vx_ecef, double *vy_ecef, double *vz_ecef);
void calculate_satellite_ecef_state(orbital_elements_t *orb, double time,
                                    double *x_ecef, double *y_ecef, double *z_ecef,
                                    double *vx_ecef, double *vy_ecef, double *vz_ecef);
void ecef_to_lla(double x, double y, double z,
                 double *lat, double *lon, double *alt);

/* Угол места (elevation) наблюдаемого объекта (спутника) относительно
 * локального горизонта наблюдателя (UE/gNB-терминала).
 * sat_ecef / ue_ecef - координаты ECEF в одних и тех же единицах (км или м,
 * главное - одинаковые для обоих векторов), порядок компонент {x, y, z}.
 * Возвращает угол в градусах: 90 = зенит, 0 = горизонт, <0 = под горизонтом
 * (объект не виден). Реализация: ECEF -> локальный ENU/топоцентрический
 * базис в точке наблюдателя, elevation = asin(up-компонента направленного
 * на спутник единичного вектора). */
double compute_elevation_angle(const double sat_ecef[3], const double ue_ecef[3]);

/* SIB19 positionVelocity-r17: decoded as value * scale (see TS 38.331 / OAI MAC) */
#define SIB19_POSITION_SCALE_M   1.3
#define SIB19_VELOCITY_SCALE_M_S 0.06

typedef struct {
    int64_t positionX_r17;
    int64_t positionY_r17;
    int64_t positionZ_r17;
    int64_t velocityVX_r17;
    int64_t velocityVY_r17;
    int64_t velocityVZ_r17;
} sib19_ephemeris_encoded_t;

void ecef_to_sib19_ephemeris(double x_km, double y_km, double z_km,
                             double vx_km_s, double vy_km_s, double vz_km_s,
                             sib19_ephemeris_encoded_t *out);

#ifdef __cplusplus
}
#endif

#endif
