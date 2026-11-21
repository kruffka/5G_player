/* UHD-драйвер openair0_device для 5g_player: реализует trx_* callback'и поверх
 * uhd::multi_usrp (sc16, interleaved int16 I/Q). Собирается в radio_usrp.
 * Без устройства device_init создаёт «пустое» устройство (callbacks есть, но
 * стримы не подняты), чтобы PHY-путь не падал. */

#include <cstring>
#include <complex>
#include <exception>
#include <vector>

#include <uhd/usrp/multi_usrp.hpp>
#include <uhd/types/tune_request.hpp>
#include <uhd/types/stream_cmd.hpp>

extern "C" {
#include "stack/phy_nr/PHY/radio/common_lib.h"
}

struct usrp_priv {
    uhd::usrp::multi_usrp::sptr usrp;
    uhd::tx_streamer::sptr tx;
    uhd::rx_streamer::sptr rx;
    size_t spp = 1024;
    std::vector<std::complex<int16_t>> txbuf, rxbuf;
    int rx_num = 1, tx_num = 1;
    double rate = 23.04e6;
    unsigned long long tx_samps = 0, rx_samps = 0, overflows = 0, underflows = 0;
    bool started = false;
};

extern "C" int usrp_device_init(openair0_device *dev, openair0_config_t *cfg);

static usrp_priv *priv(openair0_device *dev) { return (usrp_priv *)dev->priv; }

static int usrp_config(openair0_device *dev, openair0_config_t *cfg)
{
    usrp_priv *p = priv(dev);
    if (!p) return -1;
    try {
        uhd::device_addr_t args(cfg->sdr_addrs ? cfg->sdr_addrs : "");
        p->usrp = uhd::usrp::multi_usrp::make(args);
        p->rx_num = cfg->rx_num_channels > 0 ? cfg->rx_num_channels : 1;
        p->tx_num = cfg->tx_num_channels > 0 ? cfg->tx_num_channels : 1;
        p->rate = cfg->sample_rate > 0 ? cfg->sample_rate : 23.04e6;
        p->usrp->set_rx_rate(p->rate);
        p->usrp->set_tx_rate(p->rate);
        for (int i = 0; i < p->rx_num; i++)
            p->usrp->set_rx_freq(uhd::tune_request_t(cfg->rx_freq[i] + cfg->tune_offset), i);
        for (int i = 0; i < p->tx_num; i++)
            p->usrp->set_tx_freq(uhd::tune_request_t(cfg->tx_freq[i] + cfg->tune_offset), i);
        for (int i = 0; i < p->rx_num; i++) p->usrp->set_rx_gain(cfg->rx_gain[i], i);
        for (int i = 0; i < p->tx_num; i++) p->usrp->set_tx_gain(cfg->tx_gain[i], i);

        uhd::stream_args_t sa("sc16", "sc16");
        for (int i = 0; i < p->rx_num; i++) sa.channels.push_back(i);
        p->tx = p->usrp->get_tx_stream(sa);
        p->rx = p->usrp->get_rx_stream(sa);
        p->txbuf.resize(p->spp);
        p->rxbuf.resize(p->spp);
        dev->openair0_cfg = cfg;
        return 0;
    } catch (const std::exception &) {
        return -1;
    }
}

static int usrp_start(openair0_device *dev)
{
    usrp_priv *p = priv(dev);
    if (!p || !p->usrp) return -1;
    try {
        uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
        cmd.stream_now = true;
        p->rx->issue_stream_cmd(cmd);
        p->started = true;
        return 0;
    } catch (const std::exception &) { return -1; }
}

static int usrp_write(openair0_device *dev, openair0_timestamp ts, void **buff,
                      int nsamps, int antenna_id, int flags)
{
    usrp_priv *p = priv(dev);
    if (!p || !p->usrp) return 0;
    if (antenna_id < 0 || antenna_id >= p->tx_num || nsamps <= 0) return -1;
    const size_t n = (size_t)nsamps;
    try {
        size_t done = 0;
        const int16_t *src = (const int16_t *)buff[antenna_id];
        while (done < n) {
            size_t m = n - done;
            if (m > p->spp) m = p->spp;
            for (size_t i = 0; i < m; i++)
                p->txbuf[i] = std::complex<int16_t>(src[2 * (done + i)],
                                                    src[2 * (done + i) + 1]);
            uhd::tx_metadata_t md;
            md.start_of_burst = false;
            md.end_of_burst = false;
            md.has_time_spec = (flags != 0);
            md.time_spec = uhd::time_spec_t::from_ticks((uint64_t)(ts + done), p->rate);
            size_t sent = p->tx->send(&p->txbuf[0], m, md, 0.1);
            if (sent < m)
                p->underflows++;
            done += m;
        }
        p->tx_samps += n;
        return nsamps;
    } catch (const std::exception &) { return -1; }
}

static int usrp_read(openair0_device *dev, openair0_timestamp *ptimestamp, void **buff,
                     int nsamps, int num_antennas)
{
    usrp_priv *p = priv(dev);
    if (!p || !p->usrp) return 0;
    if (num_antennas <= 0 || nsamps <= 0) return -1;
    const size_t want = (size_t)nsamps;
    try {
        size_t total = 0;
        uhd::rx_metadata_t md;
        while (total < want) {
            size_t m = want - total;
            if (m > p->spp) m = p->spp;
            size_t got = p->rx->recv(&p->rxbuf[0], m, md, 0.1);
            if (md.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW)
                p->overflows++;
            if (got == 0 && md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE)
                break;
            for (int a = 0; a < num_antennas; a++) {
                int16_t *dst = (int16_t *)buff[a];
                for (size_t i = 0; i < got; i++) {
                    dst[2 * (total + i)] = p->rxbuf[i].real();
                    dst[2 * (total + i) + 1] = p->rxbuf[i].imag();
                }
            }
            total += got;
            if (got == 0) break;
        }
        if (ptimestamp) *ptimestamp = 0;
        p->rx_samps += total;
        return (int)total;
    } catch (const std::exception &) { return -1; }
}

static int usrp_get_stats(openair0_device *dev)
{
    usrp_priv *p = priv(dev);
    if (!p) return -1;
    printf("[USRP] tx=%llu rx=%llu overflow=%llu underflow=%llu\n",
           p->tx_samps, p->rx_samps, p->overflows, p->underflows);
    return 0;
}

static int usrp_set_freq(openair0_device *dev, openair0_config_t *cfg)
{
    usrp_priv *p = priv(dev);
    if (!p || !p->usrp) return -1;
    try {
        for (int i = 0; i < p->rx_num; i++)
            p->usrp->set_rx_freq(uhd::tune_request_t(cfg->rx_freq[i] + cfg->tune_offset), i);
        for (int i = 0; i < p->tx_num; i++)
            p->usrp->set_tx_freq(uhd::tune_request_t(cfg->tx_freq[i] + cfg->tune_offset), i);
        return 0;
    } catch (const std::exception &) { return -1; }
}

static int usrp_set_gains(openair0_device *dev, openair0_config_t *cfg)
{
    usrp_priv *p = priv(dev);
    if (!p || !p->usrp) return -1;
    try {
        for (int i = 0; i < p->rx_num; i++) p->usrp->set_rx_gain(cfg->rx_gain[i], i);
        for (int i = 0; i < p->tx_num; i++) p->usrp->set_tx_gain(cfg->tx_gain[i], i);
        return 0;
    } catch (const std::exception &) { return -1; }
}

static int usrp_stop(openair0_device *dev)
{
    usrp_priv *p = priv(dev);
    if (!p || !p->usrp) return -1;
    try {
        uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
        p->rx->issue_stream_cmd(cmd);
        p->started = false;
        return 0;
    } catch (const std::exception &) { return -1; }
}

static void usrp_end(openair0_device *dev)
{
    usrp_priv *p = priv(dev);
    if (!p) return;
    delete p;
    dev->priv = nullptr;
}

extern "C" int usrp_device_init(openair0_device *dev, openair0_config_t *cfg)
{
    if (!dev) return -1;
    memset(dev, 0, sizeof(*dev));
    dev->priv = new usrp_priv;
    dev->trx_config_func = usrp_config;
    dev->trx_start_func = usrp_start;
    dev->trx_write_func = usrp_write;
    dev->trx_read_func = usrp_read;
    dev->trx_get_stats_func = usrp_get_stats;
    dev->trx_end_func = usrp_end;
    dev->trx_stop_func = usrp_stop;
    dev->trx_set_freq_func = usrp_set_freq;
    dev->trx_set_gains_func = usrp_set_gains;
    if (cfg && usrp_config(dev, cfg) != 0) {
        /* нет устройства — оставляем «пустое», callbacks безопасны */
    }
    return 0;
}
