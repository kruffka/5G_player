#ifndef ORBITAL_MECHANICS_H
#define ORBITAL_MECHANICS_H
#include <math.h>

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
void eci_to_ecef(double x_eci, double y_eci, double z_eci, double time,
                 double *x_ecef, double *y_ecef, double *z_ecef);
void ecef_to_lla(double x, double y, double z,
                 double *lat, double *lon, double *alt);

#ifdef __cplusplus
}
#endif

#endif
