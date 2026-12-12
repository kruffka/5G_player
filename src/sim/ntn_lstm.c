// ntn_lstm.c — C-инференс обучаемого предиктора (LSTM).
// Воспроизводит forward из tools/ml/train_lstm.py (LSTMPredictor.forward):
//   out,_ = lstm(x); z = head(out[:,-1,:]); mu = z[:,0];
//   log_sigma = clamp(z[:,1], -4, 3); sigma = exp(log_sigma).
// Порядок ворот PyTorch LSTM: i, f, g, o. Смещение = b_ih + b_hh (один массив).
#include "ntn_lstm.h"
#include "ntn_lstm_weights.h"

#include <math.h>
#include <string.h>

static inline float sigmoidf_(float x)
{
    return 1.0f / (1.0f + expf(-x));
}

void ntn_lstm_predict(const float *x, float *mu_out, float *sigma_out)
{
    const int I = NTN_LSTM_IN;   /* 3 */
    const int H = NTN_LSTM_HID;  /* 16 */
    const int K = NTN_LSTM_K;    /* 32 */

    float h[H], c[H];
    memset(h, 0, sizeof(h));
    memset(c, 0, sizeof(c));

    for (int t = 0; t < K; t++) {
        const float *xt = x + (size_t)t * I;
        float g[4 * NTN_LSTM_HID];
        for (int j = 0; j < 4 * H; j++) {
            float s = ntn_lstm_b[j];
            for (int k = 0; k < I; k++)
                s += ntn_lstm_w_ih[(size_t)j * I + k] * xt[k];
            for (int k = 0; k < H; k++)
                s += ntn_lstm_w_hh[(size_t)j * H + k] * h[k];
            g[j] = s;
        }
        float hn[H], cn[H];
        for (int j = 0; j < H; j++) {
            const float ig = sigmoidf_(g[j]);         /* i */
            const float fg = sigmoidf_(g[H + j]);     /* f */
            const float gg = tanhf(g[2 * H + j]);     /* g */
            const float og = sigmoidf_(g[3 * H + j]); /* o */
            cn[j] = fg * c[j] + ig * gg;
            hn[j] = og * tanhf(cn[j]);
        }
        memcpy(h, hn, sizeof(h));
        memcpy(c, cn, sizeof(c));
    }

    float mu        = ntn_lstm_head_b[0];
    float log_sigma = ntn_lstm_head_b[1];
    for (int j = 0; j < H; j++) {
        mu        += ntn_lstm_head_w[j]     * h[j];
        log_sigma += ntn_lstm_head_w[H + j] * h[j];
    }
    if (log_sigma < -4.0f) log_sigma = -4.0f;
    if (log_sigma >  3.0f) log_sigma =  3.0f;

    *mu_out    = mu;
    *sigma_out = expf(log_sigma);
}
