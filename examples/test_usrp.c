// Smoke USRP: (1) usrp_link; (2) полный openair0_device-драйвер без устройства.
#include <stdio.h>
#include <string.h>

#include "radio/usrp_link.h"
#include "stack/phy_nr/PHY/radio/common_lib.h"

int main(void)
{
    printf("usrp_link_has_uhd: %d\n", usrp_link_has_uhd());

    usrp_link_t *u = usrp_link_open(NULL, 3.5e9, 23.04e6, 40.0, NULL, NULL);
    if (!u)
        printf("usrp_link_open: no USRP device (graceful)\n");
    else {
        printf("usrp_link_open: OK (device present)\n");
        usrp_link_close(u);
    }

    /* Полный openair0_device: загрузка без устройства не должна падать. */
    openair0_device dev;
    openair0_config_t cfg;
    memset(&dev, 0, sizeof(dev));
    memset(&cfg, 0, sizeof(cfg));
    cfg.rx_num_channels = cfg.tx_num_channels = 1;
    cfg.sample_rate = 23.04e6;
    cfg.rx_freq[0] = cfg.tx_freq[0] = 3.5e9;
    cfg.rx_gain[0] = cfg.tx_gain[0] = 40.0;
    int rc = openair0_device_load(&dev, &cfg);
    printf("openair0_device_load: %d (callbacks=%s)\n", rc,
           dev.trx_write_func ? "set" : "null");
    if (dev.trx_get_stats_func)
        dev.trx_get_stats_func(&dev);
    if (dev.trx_end_func)
        dev.trx_end_func(&dev);
    return 0;
}
