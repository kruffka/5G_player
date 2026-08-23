#include "orbital_math.h"
#include <math.h>
#include <stdio.h>


#define RAD2DEG(x) ((x) * 180.0 / M_PI)
#define DEG2RAD(x) ((x) * M_PI / 180.0)

static double solve_kepler(double M, double e) {
    if (e < 0.001) return M;
    double E = M;
    for (int i = 0; i < 100; i++) {
        double delta = (E - e * sin(E) - M) / (1.0 - e * cos(E));
        E -= delta;
        if (fabs(delta) < 1e-12) break;
    }
    return E;
}

static void orbital_plane_state(orbital_elements_t *orb, double time,
                                double *x_orb, double *y_orb,
                                double *vx_orb, double *vy_orb)
{
    double M = orb->mean_anomaly + orb->mean_motion * (time - orb->epoch);
    M = fmod(M, 2.0 * M_PI);
    if (M < 0) M += 2.0 * M_PI;
    double E = solve_kepler(M, orb->eccentricity);
    double nu = 2.0 * atan2(sqrt(1.0 + orb->eccentricity) * sin(E / 2.0),
                            sqrt(1.0 - orb->eccentricity) * cos(E / 2.0));
    double r = orb->semi_major_axis * (1.0 - orb->eccentricity * cos(E));

    *x_orb = r * cos(nu);
    *y_orb = r * sin(nu);

    double p = orb->semi_major_axis * (1.0 - orb->eccentricity * orb->eccentricity);
    double sqrt_mu_p = sqrt(GRAVITATIONAL_CONSTANT / p);
    *vx_orb = -sqrt_mu_p * sin(nu);
    *vy_orb = sqrt_mu_p * (orb->eccentricity + cos(nu));
}

static void eci_from_orbital_plane(orbital_elements_t *orb,
                                   double x_orb, double y_orb,
                                   double vx_orb, double vy_orb,
                                   double *x, double *y, double *z,
                                   double *vx, double *vy, double *vz)
{
    double cos_raan = cos(orb->raan);
    double sin_raan = sin(orb->raan);
    double cos_inc = cos(orb->inclination);
    double sin_inc = sin(orb->inclination);
    double cos_omega = cos(orb->arg_perigee);
    double sin_omega = sin(orb->arg_perigee);

    double r11 = cos_raan * cos_omega - sin_raan * sin_omega * cos_inc;
    double r12 = -(cos_raan * sin_omega + sin_raan * cos_omega * cos_inc);
    double r21 = sin_raan * cos_omega + cos_raan * sin_omega * cos_inc;
    double r22 = -(sin_raan * sin_omega - cos_raan * cos_omega * cos_inc);
    double r31 = sin_omega * sin_inc;
    double r32 = cos_omega * sin_inc;

    *x = x_orb * r11 + y_orb * r12;
    *y = x_orb * r21 + y_orb * r22;
    *z = x_orb * r31 + y_orb * r32;
    *vx = vx_orb * r11 + vy_orb * r12;
    *vy = vx_orb * r21 + vy_orb * r22;
    *vz = vx_orb * r31 + vy_orb * r32;
}

void calculate_satellite_position(orbital_elements_t *orb, double time,
                                  double *x, double *y, double *z)
{
    double x_orb, y_orb, vx_orb, vy_orb, vx, vy, vz;
    orbital_plane_state(orb, time, &x_orb, &y_orb, &vx_orb, &vy_orb);
    eci_from_orbital_plane(orb, x_orb, y_orb, vx_orb, vy_orb, x, y, z, &vx, &vy, &vz);
    // printf("mean_anomaly: %.6f\n", orb->mean_anomaly);
    // printf("mean_motion: %.8f\n", orb->mean_motion);
    // printf("time: %.6f\n", time);
    // printf("M: %.6f\n", M);
    // printf("E: %.6f\n", E);
    // printf("nu: %.6f\n", nu);
    // printf("r: %.2f\n", r);
    // printf("x_orb: %.2f, y_orb: %.2f\n", r * cos(nu), r * sin(nu));
    // printf("=====================\n\n");
}

void calculate_satellite_velocity_eci(orbital_elements_t *orb, double time,
                                      double *vx, double *vy, double *vz)
{
    double x_orb, y_orb, vx_orb, vy_orb, x, y, z;
    orbital_plane_state(orb, time, &x_orb, &y_orb, &vx_orb, &vy_orb);
    eci_from_orbital_plane(orb, x_orb, y_orb, vx_orb, vy_orb, &x, &y, &z, vx, vy, vz);
}

void eci_to_ecef(double x_eci, double y_eci, double z_eci, double time,
                 double *x_ecef, double *y_ecef, double *z_ecef) {
    double theta = EARTH_ROTATION_RATE * time;
    double cos_theta = cos(theta);
    double sin_theta = sin(theta);

    *x_ecef =  x_eci * cos_theta + y_eci * sin_theta;
    *y_ecef = -x_eci * sin_theta + y_eci * cos_theta;
    *z_ecef = z_eci;
}

void eci_vel_to_ecef(double vx_eci, double vy_eci, double vz_eci,
                     double x_ecef, double y_ecef, double z_ecef, double time,
                     double *vx_ecef, double *vy_ecef, double *vz_ecef)
{
    double theta = EARTH_ROTATION_RATE * time;
    double cos_theta = cos(theta);
    double sin_theta = sin(theta);

    *vx_ecef = vx_eci * cos_theta + vy_eci * sin_theta + EARTH_ROTATION_RATE * y_ecef;
    *vy_ecef = -vx_eci * sin_theta + vy_eci * cos_theta - EARTH_ROTATION_RATE * x_ecef;
    *vz_ecef = vz_eci;
}

void calculate_satellite_ecef_state(orbital_elements_t *orb, double time,
                                    double *x_ecef, double *y_ecef, double *z_ecef,
                                    double *vx_ecef, double *vy_ecef, double *vz_ecef)
{
    double x_eci, y_eci, z_eci, vx_eci, vy_eci, vz_eci;
    calculate_satellite_position(orb, time, &x_eci, &y_eci, &z_eci);
    calculate_satellite_velocity_eci(orb, time, &vx_eci, &vy_eci, &vz_eci);
    eci_to_ecef(x_eci, y_eci, z_eci, time, x_ecef, y_ecef, z_ecef);
    eci_vel_to_ecef(vx_eci, vy_eci, vz_eci, *x_ecef, *y_ecef, *z_ecef, time,
                    vx_ecef, vy_ecef, vz_ecef);
}

void ecef_to_sib19_ephemeris(double x_km, double y_km, double z_km,
                             double vx_km_s, double vy_km_s, double vz_km_s,
                             sib19_ephemeris_encoded_t *out)
{
    const double x_m = x_km * 1000.0;
    const double y_m = y_km * 1000.0;
    const double z_m = z_km * 1000.0;
    const double vx_m_s = vx_km_s * 1000.0;
    const double vy_m_s = vy_km_s * 1000.0;
    const double vz_m_s = vz_km_s * 1000.0;

    out->positionX_r17 = (int64_t)llround(x_m / SIB19_POSITION_SCALE_M);
    out->positionY_r17 = (int64_t)llround(y_m / SIB19_POSITION_SCALE_M);
    out->positionZ_r17 = (int64_t)llround(z_m / SIB19_POSITION_SCALE_M);
    out->velocityVX_r17 = (int64_t)llround(vx_m_s / SIB19_VELOCITY_SCALE_M_S);
    out->velocityVY_r17 = (int64_t)llround(vy_m_s / SIB19_VELOCITY_SCALE_M_S);
    out->velocityVZ_r17 = (int64_t)llround(vz_m_s / SIB19_VELOCITY_SCALE_M_S);
}

void ecef_to_lla(double x, double y, double z,
                 double *lat, double *lon, double *alt) {
    *lon = atan2(y, x);
    
    double p = sqrt(x*x + y*y);
    double lat_rad = atan2(z, p * (1.0 - EARTH_ECCENTRICITY_SQ));
    double h = 0.0;
    
    for (int i = 0; i < 5; i++) {
        double N = EARTH_RADIUS_KM / sqrt(1.0 - EARTH_ECCENTRICITY_SQ * sin(lat_rad) * sin(lat_rad));
        h = p / cos(lat_rad) - N;
        lat_rad = atan2(z, p * (1.0 - EARTH_ECCENTRICITY_SQ * N / (N + h)));
    }
    
    *alt = h;
    
    *lat = RAD2DEG(lat_rad);
    *lon = RAD2DEG(*lon);
}
