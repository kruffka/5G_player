// ntn_lstm.h — обучаемый предиктор SINR (LSTM) для правила выбора MCS.
// Инференс один в один повторяет torch-модель из tools/ml/train_lstm.py:
// 1-слойный LSTM (вход 3 -> скрытое H) + линейная голова -> (mu, log sigma).
// Веса лежат в ntn_lstm_weights.h (автогенерация train_lstm.py --export).
#ifndef NTN_LSTM_H
#define NTN_LSTM_H

/* x — окно K шагов, row-major, размер K*NTN_LSTM_IN.
 * Признаки шага: [cqi_rx - geo_now, age_rx / tau, geo_k - geo_now] (как в
 * train_lstm.py, см. make_windows). Выход: mu_residual (остаток над базой
 * geo_now, дБ) и sigma (СКО остатка, дБ). */
void ntn_lstm_predict(const float *x, float *mu_out, float *sigma_out);

#endif /* NTN_LSTM_H */
