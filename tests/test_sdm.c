// test_sdm.c
/* Юнит-тесты физики SDM (nr_sdm_* из src/sim/ntn_channel.c):
 *   1) диаграмма A(θ) = -min(12·(θ/θ_3dB)², SLL): A(0) = 0, A(θ_3dB/2) = -3 дБ,
 *      A(θ_3dB) = -12 дБ, боковики = -SLL, монотонность, без NaN;
 *   2) SINR = S/N - 10log10(1 + I/N), I/N = Σ activity[b']·C/N(b')·A(θ)/iso;
 *   3) SDM выключен (mode = 0 или 1 луч) => возвращается прежний C/N
 *      (обратная совместимость: заглушка NR_CHANNEL_I_DB остаётся в силе);
 *   4) UL считается по обратной диаграмме и отдельной занятости activity_ul;
 *   5) геометрия: центры лучей из beam_cells, синтетическое кольцо для лучей
 *      без сот, клампинг n_beams > NR_SDM_MAX_BEAMS.
 * Запуск: ./build/test_sdm */
#include <stdio.h>
#include <math.h>
#include "src/sim/ntn_channel.h"

#define TEST_EARTH_R_KM 6371.0

static int checks = 0;
static int failures = 0;

static void check(int cond, const char *what)
{
    checks++;
    if (!cond) {
        failures++;
        printf("  FAIL: %s\n", what);
    } else {
        printf("  ok  : %s\n", what);
    }
}

static void check_near(double got, double want, double tol, const char *what)
{
    checks++;
    if (!(fabs(got - want) <= tol)) {
        failures++;
        printf("  FAIL: %s (got %.6f, want %.6f +- %g)\n", what, got, want, tol);
    } else {
        printf("  ok  : %s (%.6f)\n", what, got);
    }
}

/* Расстояние по земле (плоская аппроксимация, км) — для проверки радиуса
 * синтетического кольца лучей. */
static double ground_dist_km(double lat1, double lon1, double lat2, double lon2)
{
    const double dla = (lat2 - lat1) * M_PI / 180.0 * TEST_EARTH_R_KM;
    const double dlo = (lon2 - lon1) * M_PI / 180.0 * TEST_EARTH_R_KM *
                       cos(0.5 * (lat1 + lat2) * M_PI / 180.0);
    return sqrt(dla * dla + dlo * dlo);
}

/* Раскладка 4 лучей: по одной «соте» на луч (шаг 0.5° по долготе). */
static void build_beams(nr_sdm_beams_t *b, int mode, int nb, double t3, double sll,
                        double iso)
{
    double clat[4]  = {55.0, 55.0, 55.0, 55.0};
    double clon[4]  = {83.0, 83.5, 84.0, 84.5};
    int    cbeam[4] = {0, 1, 2, 3};
    double ulat[2]  = {55.0, 55.4};
    double ulon[2]  = {83.0, 84.2};
    nr_sdm_init(b, mode, nb, 8, 8, 0.65, t3, sll, iso, 0,
                clat, clon, cbeam, 4, ulat, ulon, 2, 150.0);
}

/* Геометрия из 2 лучей с ОДНИМ центром (cos_cell[0][1] = 1 ровно):
 * нужна для точной проверки UL-помех по обратной диаграмме. */
static void build_two_same_center(nr_sdm_beams_t *b)
{
    double clat[2]  = {55.0, 55.0};
    double clon[2]  = {83.0, 83.0};
    int    cbeam[2] = {0, 1};
    double ulat[1]  = {55.0};
    double ulon[1]  = {83.0};
    nr_sdm_init(b, 1, 2, 8, 8, 0.65, 1.5, 25.0, 20.0, 0,
                clat, clon, cbeam, 2, ulat, ulon, 1, 150.0);
}

int main(void)
{
    printf("=== SDM (multi-beam interference) verification ===\n");

    /* ---- 1. Диаграмма луча A(theta) ---- */
    printf("\n[1] Антенная диаграмма A(theta)\n");
    nr_sdm_beams_t sdm;
    build_beams(&sdm, 1, 4, 1.5, 25.0, 20.0);
    check(sdm.enabled, "mode=1, 4 луча => SDM включён");
    check(!sdm.synthetic, "все лучи покрыты beam_cells => без синтетики");
    check_near(sdm.g_max_db, 10.0 * log10(8.0 * 8.0 * 0.65), 1e-9,
               "G_max = 10log10(n_az*n_el*eta)");
    check_near(nr_sdm_rolloff_db(&sdm, 1.0), 0.0, 1e-12, "A(0) = 0 дБ (boresight)");
    check_near(nr_sdm_rolloff_db(&sdm, cos(0.5 * sdm.theta_3db_rad)), -3.0, 1e-9,
               "A(theta_3dB/2) = -3 дБ");
    check_near(nr_sdm_rolloff_db(&sdm, cos(sdm.theta_3db_rad)), -12.0, 1e-9,
               "A(theta_3dB) = -12 дБ (формула 12·(θ/θ3dB)²)");
    check_near(nr_sdm_rolloff_db(&sdm, cos(sdm.theta_sll_rad)), -25.0, 1e-9,
               "A(theta_SLL) = -SLL (стык главного лепестка и боковиков)");
    check_near(nr_sdm_rolloff_db(&sdm, -1.0), -25.0, 1e-9,
               "A(180 град) = -SLL (боковики)");
    check(!isnan(nr_sdm_rolloff_db(&sdm, -1.5)) &&
          !isnan(nr_sdm_rolloff_db(&sdm, 1.5)),
          "cos вне [-1,1] => без NaN (нет acos на границе)");

    int mono = 1;
    double prev = 1.0;
    double nan_seen = 0;
    for (int i = 0; i <= 1800; i++) {
        const double a = nr_sdm_rolloff_db(&sdm, cos(M_PI * (double)i / 1800.0));
        if (a > prev + 1e-12)
            mono = 0;
        if (isnan(a))
            nan_seen = 1;
        prev = a;
    }
    check(mono, "A(theta) монотонно не возрастает по theta (0..180 град)");
    check(!nan_seen, "A(theta) без NaN на всём диапазоне");

    /* ---- 2. Обратная совместимость: SDM выключен ---- */
    printf("\n[2] Обратная совместимость (SDM off)\n");
    nr_sdm_beams_t sdm_off;
    build_beams(&sdm_off, 0, 4, 1.5, 25.0, 20.0);
    check(!sdm_off.enabled, "mode=0 => SDM выключен (прежний link budget)");

    nr_sdm_beams_t sdm_one;
    build_beams(&sdm_one, 1, 1, 1.5, 25.0, 20.0);
    check(!sdm_one.enabled, "mode=1, 1 луч => SDM выключен");

    nr_sdm_slot_t slot;
    nr_sdm_slot_begin(&slot, 4);
    nr_sdm_slot_set_activity(&slot, 1, 1.0, 1.0);
    nr_sdm_slot_add_ue(&slot, 1, 10.0, 10.0);
    double ct_one[4] = {1.0, 1.0, 0.0, 0.0};
    nr_sdm_sinr_t r_off = nr_sdm_ue_sinr(&sdm_off, &slot, 0, ct_one, 12.0, false, NULL);
    check_near(r_off.sinr_db, 12.0, 1e-12,
               "SDM off: SINR = C/N (12 дБ) — бит-в-бит прежнее поведение");
    check_near(r_off.rolloff_db, 0.0, 1e-12, "SDM off: rolloff = 0 дБ");
    check(r_off.n_interf == 0 && r_off.inter_db <= -119.0,
          "SDM off: помех нет (inter_db в полу) ");

    /* ---- 3. DL-помехи: точная формула I/N ---- */
    printf("\n[3] DL-помехи (точная формула I/N)\n");
    nr_sdm_beams_t s3;
    build_beams(&s3, 1, 4, 1.5, 25.0, 20.0);
    nr_sdm_slot_begin(&slot, 4);
    nr_sdm_slot_add_ue(&slot, 0, 12.0, 12.0);   /* свой луч */
    nr_sdm_slot_add_ue(&slot, 1, 10.0, 10.0);   /* мешающий луч */
    double ct3[4] = {1.0, 1.0, 0.0, 0.0};

    nr_sdm_sinr_t r_a = nr_sdm_ue_sinr(&s3, &slot, 0, ct3, 12.0, false, NULL);
    check_near(r_a.sinr_db, 12.0, 1e-12, "соседние лучи молчат: SINR = C/N = 12 дБ");
    check(r_a.n_interf == 0 && r_a.ci_db >= 119.0,
          "помех нет: ci_db в верхнем полу (120 дБ)");

    nr_sdm_slot_set_activity(&slot, 1, 1.0, 0.0);
    nr_sdm_sinr_t r_b = nr_sdm_ue_sinr(&s3, &slot, 0, ct3, 12.0, false, NULL);
    check(r_b.n_interf == 1, "учтён ровно один мешающий луч");
    check_near(r_b.inter_db, 10.0 - 20.0, 1e-9,
               "I/N = C/N(луч1) + A(0) - iso = 10 - 20 = -10 дБ");
    check_near(r_b.ci_db, 12.0 + 10.0, 1e-9, "C/I = S/N - I/N = 22 дБ");
    check_near(r_b.sinr_db, 12.0 - 10.0 * log10(1.0 + 0.1), 1e-9,
               "SINR = S/N - 10log10(1 + I/N)");
    check(r_b.sinr_db < r_b.ci_db, "SINR строго ниже C/I (шум + помеха)");

    nr_sdm_slot_set_activity(&slot, 1, 0.5, 0.0);
    nr_sdm_sinr_t r_c = nr_sdm_ue_sinr(&s3, &slot, 0, ct3, 12.0, false, NULL);
    check_near(r_c.inter_db, r_b.inter_db - 10.0 * log10(2.0), 1e-9,
               "I/N линейно по занятости: activity 0.5 => -3.01 дБ");
    check(r_c.sinr_db > r_b.sinr_db, "ниже занятость соседа => SINR выше");

    /* Свой луч косит на UE (край луча): A(theta_3dB/2) = -3 дБ. */
    nr_sdm_slot_set_activity(&slot, 1, 0.0, 0.0);
    double ct_edge[4] = {cos(0.5 * s3.theta_3db_rad), 0.0, 0.0, 0.0};
    nr_sdm_sinr_t r_d = nr_sdm_ue_sinr(&s3, &slot, 0, ct_edge, 12.0, false, NULL);
    check_near(r_d.rolloff_db, -3.0, 1e-9, "rolloff своего луча = -3 дБ (край луча)");
    check_near(r_d.sinr_db, 9.0, 1e-9, "SINR = C/N + A(theta) = 9 дБ (без помех)");

    /* Мешающий луч в боковиках (угол 90 град => A = -SLL). */
    double ct_sl[4] = {1.0, 0.0, 0.0, 0.0};
    nr_sdm_slot_set_activity(&slot, 1, 1.0, 0.0);
    nr_sdm_sinr_t r_e = nr_sdm_ue_sinr(&s3, &slot, 0, ct_sl, 12.0, false, NULL);
    check_near(r_e.inter_db, 10.0 - 25.0 - 20.0, 1e-9,
               "боковики мешающего луча: I/N = 10 - SLL - iso = -35 дБ");
    check(r_e.sinr_db > r_b.sinr_db && r_e.sinr_db < 12.0,
          "боковиковая помеха слабее, но SINR всё ещё ниже C/N");

    /* Луч занят по полосе, но UE на нём нет (C/N = -120 дБ, заглушка
     * nr_sdm_slot_begin) => вклада в I/N нет и в n_interf он не входит. */
    nr_sdm_slot_begin(&slot, 4);
    nr_sdm_slot_add_ue(&slot, 0, 12.0, 12.0);
    nr_sdm_slot_set_activity(&slot, 1, 1.0, 1.0);
    nr_sdm_sinr_t r_g = nr_sdm_ue_sinr(&s3, &slot, 0, ct3, 12.0, false, NULL);
    check(r_g.n_interf == 0 && fabs(r_g.sinr_db - 12.0) < 1e-6,
          "луч без UE (C/N = -120 дБ) не считается мешающим");

    /* ---- 4. UL: обратная диаграмма + отдельная занятость ---- */
    printf("\n[4] UL-помехи (обратная диаграмма, activity_ul)\n");
    nr_sdm_beams_t s4;
    build_two_same_center(&s4);                  /* cos_cell[0][1] = 1 ровно */
    check(s4.enabled && !s4.synthetic, "2 луча с общим центром => SDM включён");
    /* Спутник в зените центра лучей (ECEF считаем прямо в тесте,
     * nr_sdm_lla_to_ecef не входит в публичный SDM-API). */
    const double sat_r = TEST_EARTH_R_KM + 550.0;
    const double c_lat = cos(55.0 * M_PI / 180.0);
    double sat_zenith[3];
    sat_zenith[0] = sat_r * c_lat * cos(83.0 * M_PI / 180.0);
    sat_zenith[1] = sat_r * c_lat * sin(83.0 * M_PI / 180.0);
    sat_zenith[2] = sat_r * sin(55.0 * M_PI / 180.0);
    nr_sdm_slot_begin(&slot, 2);
    nr_sdm_slot_add_ue(&slot, 0, 12.0, 12.0);
    nr_sdm_slot_add_ue(&slot, 1, 10.0, 10.0);
    nr_sdm_slot_fill_cos_cell(&slot, &s4, sat_zenith);
    check_near(slot.cos_cell[0][1], 1.0, 1e-9, "cos_cell[0][1] = 1 (общий центр лучей)");

    nr_sdm_slot_set_activity(&slot, 1, 0.0, 1.0);  /* занят только UL */
    nr_sdm_sinr_t u_dl = nr_sdm_ue_sinr(&s4, &slot, 0, ct_one, 12.0, false, NULL);
    nr_sdm_sinr_t u_ul = nr_sdm_ue_sinr(&s4, &slot, 0, ct_one, 12.0, true, NULL);
    check(u_dl.n_interf == 0 && u_ul.n_interf == 1,
          "activity_ul не влияет на DL-расчёт (и наоборот)");
    check_near(u_ul.inter_db, 10.0 - 20.0, 1e-9, "I/N(UL) = C/N_ul - iso = -10 дБ");
    check_near(u_ul.sinr_db, 12.0 - 10.0 * log10(1.1), 1e-9,
               "SINR(UL) по той же формуле, что DL");
    check(u_ul.sinr_db <= u_ul.ci_db, "UL: SINR <= C/I");

    /* Контракт DL/UL-разделения: сдвиг UL-boresight мешающего луча обязан
     * менять UL-SINR и НЕ обязан менять DL-SINR. Проверяем на уровне
     * nr_sdm_ue_sinr, а не только матриц: при откате чтения cos_cell_ul на
     * s->cos_cell[...] UL-значение не изменится и тест упадёт. */
    nr_sdm_slot_set_activity(&slot, 1, 1.0, 1.0);
    nr_sdm_sinr_t dl_before = nr_sdm_ue_sinr(&s4, &slot, 0, ct_one, 12.0, false, NULL);
    nr_sdm_sinr_t ul_before = nr_sdm_ue_sinr(&s4, &slot, 0, ct_one, 12.0, true, NULL);
    nr_sdm_lla_to_ecef_public(55.0, 84.0, 0.0, s4.cell_ecef_ul_km[1]);
    nr_sdm_slot_fill_cos_cell(&slot, &s4, sat_zenith);
    nr_sdm_sinr_t dl_after = nr_sdm_ue_sinr(&s4, &slot, 0, ct_one, 12.0, false, NULL);
    nr_sdm_sinr_t ul_after = nr_sdm_ue_sinr(&s4, &slot, 0, ct_one, 12.0, true, NULL);
    check_near(slot.cos_cell[0][1], 1.0, 1e-9,
               "изменение UL boresight не меняет DL geometry");
    check(slot.cos_cell_ul[0][1] < slot.cos_cell[0][1] - 1e-5,
          "UL interference uses its independent boresight geometry");
    check_near(dl_after.sinr_db, dl_before.sinr_db, 1e-12,
               "сдвиг UL-луча не меняет DL SINR");
    check(ul_after.inter_db < ul_before.inter_db - 1e-6,
          "сдвиг UL-boresight ослабляет UL-помеху (SINR(UL) растёт)");
    check(ul_after.sinr_db > ul_before.sinr_db + 1e-6,
          "UL SINR читает UL-геометрию, а не DL cos_cell");
    check(fabs(nr_sdm_cos_theta_direction(&s4, 1, sat_zenith,
                                          s4.cell_ecef_ul_km[1], true) - 1.0) < 1e-9,
          "UL UE rolloff uses the UL boresight");

    /* ---- 5. Геометрия: синтетическое кольцо и кламп лучей ---- */
    printf("\n[5] Геометрия лучей\n");
    nr_sdm_beams_t ring;
    double rlat[1] = {55.0}, rlon[1] = {83.0};
    int rbeam[1] = {0};
    double ulat3[3] = {55.0, 55.5, 56.0}, ulon3[3] = {83.0, 83.5, 84.0};
    int nb = nr_sdm_build_geometry(&ring, 4, rlat, rlon, rbeam, 1,
                                   ulat3, ulon3, 3, 150.0);
    check(nb == 4 && ring.synthetic, "луч без сот => синтетическое кольцо");
    check(ring.beam_cells_n[0] == 1 && ring.beam_cells_n[3] == 0,
          "beam_cells_n отражает покрытие лучей конфигом");
    check_near(ring.cell_lat[0], 55.0, 1e-6, "луч 0 с сотой конфига => свой центр (lat)");
    check_near(ring.cell_lon[0], 83.0, 1e-6, "луч 0 с сотой конфига => свой центр (lon)");
    /* Центр кольца: лучи 1 и 3 синтетические (az = 90/270 град => их широта
     * равна широте центра, а среднее их долгот — долгота центра). */
    const double ring_clat = ring.cell_lat[1];
    const double ring_clon = 0.5 * (ring.cell_lon[1] + ring.cell_lon[3]);
    check_near(ground_dist_km(ring.cell_lat[1], ring.cell_lon[1], ring_clat, ring_clon),
               150.0, 0.5, "радиус кольца = fallback_radius_km (150 км)");
    check_near(ground_dist_km(ring.cell_lat[2], ring.cell_lon[2], ring_clat, ring_clon),
               150.0, 1.0, "синтетический центр луча 2 тоже на кольце");
    check(ring.cell_lat[2] < ring_clat && ring.cell_lon[1] > ring_clon &&
          ring.cell_lon[3] < ring_clon,
          "синтетические лучи разнесены вокруг центра кольца");

    double bl[12], bo[12];
    int bb[12];
    for (int b = 0; b < 12; b++) {
        bl[b] = 55.0;
        bo[b] = 83.0 + 0.1 * b;
        bb[b] = b;
    }
    nr_sdm_beams_t big;
    nr_sdm_init(&big, 1, 12, 8, 8, 0.65, 1.5, 25.0, 20.0, 0,
                bl, bo, bb, 12, ulat3, ulon3, 3, 150.0);
    check(big.n_beams == NR_SDM_MAX_BEAMS && big.enabled,
          "n_beams > NR_SDM_MAX_BEAMS клампится до 8");
    check(!isnan(big.g_max_db), "g_max_db посчитан (без NaN)");

    printf("\n=== Итог: %d проверок, %d провалов ===\n", checks, failures);
    printf("SDM: %s\n", failures ? "ТЕСТ НЕ ПРОЙДЕН" : "ОК");
    return failures ? 1 : 0;
}
