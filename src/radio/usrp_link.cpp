#include "usrp_link.h"

#if HAVE_UHD

#include <complex>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <uhd/usrp/multi_usrp.hpp>
#include <uhd/types/tune_request.hpp>

struct usrp_link {
    uhd::usrp::multi_usrp::sptr usrp;
    uhd::tx_streamer::sptr tx;
    uhd::rx_streamer::sptr rx;
    size_t spp = 1024;
    std::vector<std::complex<float>> buf;
};

namespace {
constexpr float IQ_SCALE = 1.0f / 2147483648.0f; /* int32 -> [-1,1) */
}

extern "C" int usrp_link_has_uhd(void) { return 1; }

extern "C" usrp_link_t *usrp_link_open(const char *args, double freq_hz,
                                       double rate_hz, double gain_db,
                                       const char *clock_src,
                                       const char *time_src)
{
    auto *l = new usrp_link;
    try {
        uhd::device_addr_t dev_args(args ? args : "");
        l->usrp = uhd::usrp::multi_usrp::make(dev_args);
        if (clock_src && clock_src[0])
            l->usrp->set_clock_source(clock_src);
        if (time_src && time_src[0])
            l->usrp->set_time_source(time_src);
        l->usrp->set_rx_rate(rate_hz);
        l->usrp->set_tx_rate(rate_hz);
        l->usrp->set_rx_freq(uhd::tune_request_t(freq_hz));
        l->usrp->set_tx_freq(uhd::tune_request_t(freq_hz));
        l->usrp->set_rx_gain(gain_db);
        l->usrp->set_tx_gain(gain_db);

        uhd::stream_args_t sa("fc32", "sc16");
        sa.args["spp"] = std::to_string(l->spp);
        l->tx = l->usrp->get_tx_stream(sa);
        l->rx = l->usrp->get_rx_stream(sa);
        l->buf.resize(l->spp);
    } catch (const std::exception &) {
        delete l;
        return nullptr;
    }
    return l;
}

extern "C" int usrp_link_tx(usrp_link_t *l, const int32_t *iq, size_t nsamples,
                            double timeout_s)
{
    if (!l || !iq)
        return -1;
    size_t done = 0;
    try {
        while (done < nsamples) {
            size_t m = nsamples - done;
            if (m > l->spp)
                m = l->spp;
            for (size_t i = 0; i < m; i++)
                l->buf[i] = std::complex<float>(
                    (float)iq[2 * (done + i)] * IQ_SCALE,
                    (float)iq[2 * (done + i) + 1] * IQ_SCALE);
            uhd::tx_metadata_t md;
            md.start_of_burst = (done == 0);
            md.end_of_burst = (done + m >= nsamples);
            l->tx->send(&l->buf[0], m, md, timeout_s);
            done += m;
        }
    } catch (const std::exception &) {
        return -1;
    }
    return (int)done;
}

extern "C" int usrp_link_rx(usrp_link_t *l, int32_t *iq, size_t nsamples,
                            double timeout_s)
{
    if (!l || !iq)
        return -1;
    size_t done = 0;
    try {
        while (done < nsamples) {
            size_t m = nsamples - done;
            if (m > l->spp)
                m = l->spp;
            uhd::rx_metadata_t md;
            size_t got = l->rx->recv(&l->buf[0], m, md, timeout_s);
            if (got == 0 && md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE)
                break;
            for (size_t i = 0; i < got; i++) {
                iq[2 * (done + i)] =
                    (int32_t)(l->buf[i].real() * 2147483647.0f);
                iq[2 * (done + i) + 1] =
                    (int32_t)(l->buf[i].imag() * 2147483647.0f);
            }
            done += got;
            if (got == 0)
                break;
        }
    } catch (const std::exception &) {
        return -1;
    }
    return (int)done;
}

extern "C" void usrp_link_close(usrp_link_t *l) { delete l; }

#else /* !HAVE_UHD: заглушка, чтобы сборка не ломалась без UHD */

extern "C" int usrp_link_has_uhd(void) { return 0; }
extern "C" usrp_link_t *usrp_link_open(const char *args, double f, double r,
                                       double g, const char *c, const char *t)
{
    (void)args; (void)f; (void)r; (void)g; (void)c; (void)t;
    return nullptr;
}
extern "C" int usrp_link_tx(usrp_link_t *l, const int32_t *iq, size_t n, double to)
{
    (void)l; (void)iq; (void)n; (void)to;
    return -1;
}
extern "C" int usrp_link_rx(usrp_link_t *l, int32_t *iq, size_t n, double to)
{
    (void)l; (void)iq; (void)n; (void)to;
    return -1;
}
extern "C" void usrp_link_close(usrp_link_t *l) { (void)l; }

#endif /* HAVE_UHD */
