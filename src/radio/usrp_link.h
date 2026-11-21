#ifndef NR_USRP_LINK_H
#define NR_USRP_LINK_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Тонкая обёртка над UHD multi_usrp (C API поверх C++).
 * IQ — interleaved int32: {I0,Q0,I1,Q1,...} (2 значения на сэмпл). */

typedef struct usrp_link usrp_link_t;

/* args: UHD device args, напр. "type=b200"; freq/rate/gain — параметры тракта;
 * clock_src/time_src: "internal"|"external"|"gpsdo" (NULL = не трогать). */
usrp_link_t *usrp_link_open(const char *args, double freq_hz, double rate_hz,
                            double gain_db, const char *clock_src,
                            const char *time_src);
/* Возврат: число переданных/принятых IQ-сэмплов, или -1. */
int usrp_link_tx(usrp_link_t *u, const int32_t *iq, size_t nsamples,
                 double timeout_s);
int usrp_link_rx(usrp_link_t *u, int32_t *iq, size_t nsamples,
                 double timeout_s);
void usrp_link_close(usrp_link_t *u);

/* 1, если собрано с UHD, иначе 0 (заглушка). */
int usrp_link_has_uhd(void);

#ifdef __cplusplus
}
#endif

#endif /* NR_USRP_LINK_H */
