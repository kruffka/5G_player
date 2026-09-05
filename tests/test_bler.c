// test_bler.c
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "src/sim/ntn_channel.h"

/* Вспомогательная функция для вывода проверки одного MCS */
static void print_mcs_verification(int mcs_idx, const double* sinr_array, int array_size) {
    printf("\n--- MCS=%d (Qm=%d, Rate=%d) ---\n", 
           mcs_idx, mcs_qm_table[mcs_idx], mcs_rate_table[mcs_idx]);
    printf("%8s %12s %12s %10s\n", "SINR", "Exact", "LUT", "Err%");
    
    for (int i = 0; i < array_size; i++) {
        double sinr = sinr_array[i];
        double exact = nr_channel_bler_sigmoid_mcs(sinr, mcs_idx);
        double lut   = nr_channel_bler_fast_mcs(sinr, mcs_idx, true);  // clamp включён
        double err_percent = fabs(exact - lut) / (exact > 1e-12 ? exact : 1e-12) * 100.0;
        printf("%8.1f %12.6f %12.6f %9.4f%%\n", sinr, exact, lut, err_percent);
    }
}

int main(void) {
    // Инициализация LUT (обязательно перед вызовом любых fast-функций)
    nr_channel_bler_fast_init();

    printf("=== BLER verification using ntn_channel functions ===\n");
    printf("Default SINR_50 = %.1f dB, slope = %.1f\n\n",
           NR_CHANNEL_SINR50_DB_DEFAULT, NR_CHANNEL_SLOPE_DB_DEFAULT);

    /* ---- Тест 1: MCS-независимый (fallback) ---- */
    double test_sinr[] = {0, 2, 4, 5, 6, 8, 10, 12, 15, 20, 25, 30};
    int n = sizeof(test_sinr) / sizeof(test_sinr[0]);

    printf("--- Default (MCS-independent) ---\n");
    printf("%8s %12s %12s %10s\n", "SINR", "Exact", "LUT", "Err%");
    for (int i = 0; i < n; i++) {
        double sinr = test_sinr[i];
        double exact = nr_channel_bler_sigmoid(sinr);
        double lut   = nr_channel_bler_fast(sinr);
        double err_percent = fabs(exact - lut) / (exact > 1e-12 ? exact : 1e-12) * 100.0;
        printf("%8.1f %12.6f %12.6f %9.4f%%\n", sinr, exact, lut, err_percent);
    }

    /* ---- Тесты для конкретных MCS (0..28) ---- */
    print_mcs_verification(4,  test_sinr, n);   // QPSK, низкая скорость
    print_mcs_verification(9,  test_sinr, n);   // QPSK, высокая скорость
    print_mcs_verification(15, test_sinr, n);   // 16-QAM

    // Для 64-QAM (MCS 24) нужен более высокий диапазон SINR
    double test_sinr_high[] = {5, 10, 12, 14, 15, 16, 18, 20, 25, 30};
    int n_high = sizeof(test_sinr_high) / sizeof(test_sinr_high[0]);
    print_mcs_verification(24, test_sinr_high, n_high);

    return 0;
}