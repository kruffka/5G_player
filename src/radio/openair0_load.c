/* Загрузчик openair0_device для 5g_player: без dlopen, напрямую вызывает
 * usrp_device_init (драйвер UHD в этом же radio_usrp). Если в будущем нужен
 * выбор драйвера — заменить на dlopen("lib_<name>.so"). */

#include "stack/phy_nr/PHY/radio/common_lib.h"

extern int usrp_device_init(openair0_device *dev, openair0_config_t *cfg);

int openair0_device_load(openair0_device *dev, openair0_config_t *cfg)
{
    return usrp_device_init(dev, cfg);
}
