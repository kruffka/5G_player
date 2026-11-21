// rule_lut.h — таблицы поправок δ_m(σ, p*) для бортового правила MCS.
//
// СГЕНЕРИРОВАНО tools/rule_lut.py; не править вручную.
// Правило (5'): m* = max{ m : S*(m, p*) <= μ̂ − δ_m(σ̂) }.
// δ_m(σ) = μ*(m,σ) − S*(m,p*), где μ* — корень Ē(m; μ, σ) = p*,
// Ē — 5-точечная квадратура Гаусса–Эрмита (та же, что в ntn_csi.c).
//
// Таблица хранится как uint16 в единицах 0.001 дБ; пороги S* — double.
// σ: 41 узел(ов) от 0.0 до 4.0 дБ с шагом 0.1 дБ; линейная
// интерполяция по σ в рантайме. π* ∈ {0.05, 0.10}.
#ifndef NTN_RULE_LUT_H
#define NTN_RULE_LUT_H

#include <stdint.h>

#define NTN_RULE_LUT_NMCS  29
#define NTN_RULE_LUT_NSIG  41
#define NTN_RULE_LUT_SIG_STEP 0.1
#define NTN_RULE_LUT_SIG_MAX  4.0
#define NTN_RULE_LUT_DELTA_QUANT 0.001
#define NTN_RULE_LUT_NP    2

typedef struct {
    double        p_target;             /* p*, доли */
    const double *s_star;               /* [NMCS] порог S*(m,p*), дБ */
    const uint16_t (*delta)[NTN_RULE_LUT_NSIG]; /* [NMCS][NSIG] δ, квант 0.001 дБ */
} ntn_rule_lut_t;

extern const ntn_rule_lut_t ntn_rule_lut_tables[NTN_RULE_LUT_NP];

#endif /* NTN_RULE_LUT_H */
