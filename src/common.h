#ifndef _NR_MODEL_COMMON_H_
#define _NR_MODEL_COMMON_H_

enum {
    RLC_TRX = 0,
    MAC_TRX,
    PHY_TRX,
    NONE,
};

typedef void (*rx_func)(void *, void *, size_t);
typedef size_t (*tx_func)(void *, void *, size_t);

#endif // _NR_MODEL_COMMON_H_