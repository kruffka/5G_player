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

void calculate_satellite_position(orbital_elements_t *orb, double time,
                                  double *x, double *y, double *z) {


    double M = orb->mean_anomaly + orb->mean_motion * (time - orb->epoch);
    M = fmod(M, 2.0 * M_PI);
    if (M < 0) M += 2.0 * M_PI; // гарантируем положительный угол
    double E = solve_kepler(M, orb->eccentricity);
    double nu = 2.0 * atan2(sqrt(1.0 + orb->eccentricity) * sin(E/2.0),
                            sqrt(1.0 - orb->eccentricity) * cos(E/2.0));
    double r = orb->semi_major_axis * (1.0 - orb->eccentricity * cos(E));
    
    double x_orb = r * cos(nu);
    double y_orb = r * sin(nu);
    
    double cos_raan = cos(orb->raan);
    double sin_raan = sin(orb->raan);
    double cos_inc  = cos(orb->inclination);
    double sin_inc  = sin(orb->inclination);
    double cos_omega = cos(orb->arg_perigee);
    double sin_omega = sin(orb->arg_perigee);

    // Классическая матрица перехода (учитывает и x_orb, и y_orb)
    *x = x_orb * (cos_raan * cos_omega - sin_raan * sin_omega * cos_inc) -
        y_orb * (cos_raan * sin_omega + sin_raan * cos_omega * cos_inc);

    *y = x_orb * (sin_raan * cos_omega + cos_raan * sin_omega * cos_inc) -
        y_orb * (sin_raan * sin_omega - cos_raan * cos_omega * cos_inc);

    *z = x_orb * (sin_omega * sin_inc) + 
        y_orb * (cos_omega * sin_inc);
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

void eci_to_ecef(double x_eci, double y_eci, double z_eci, double time,
                 double *x_ecef, double *y_ecef, double *z_ecef) {
    double theta = EARTH_ROTATION_RATE * time;    
    
    // printf("ECI: %.2f, %.2f, %.2f\n", x_eci, y_eci, z_eci);
    // printf("theta: %.6f rad\n", theta);
    
    double cos_theta = cos(theta);
    double sin_theta = sin(theta);
    
    *x_ecef =  x_eci * cos_theta + y_eci * sin_theta;
    *y_ecef = -x_eci * sin_theta + y_eci * cos_theta; 
    *z_ecef = z_eci;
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
