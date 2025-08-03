#include <stdlib.h>
#include "src/ue/ue_api.h"
#include "gui/gui.h"
#include "config.h"

int main(int argc, char *argv[]) {

    LOG_I(UE_APP, "start\n");
    LOG_I(UE_APP, "Version: TODO\n");

    // signal handler
    // load ue configs

#if ENABLE_GUI 
    gui();
#endif

    int num_ues = 0;
    rlc_config_t *rlc_cfg = parse_json_file("../configs/test.json", &num_ues);
    print_config(rlc_cfg, num_ues);

    nr_ue_config_t config = { .rlc = rlc_cfg };

    nr_ue_t *ue = nr_ue_app_init(&config);
    if (ue == NULL) {
        LOG_E(UE_APP, "ue is null\n");
        return -1;
    }

    test_rlc(ue->stack.rlc);

    nr_ue_app_deinit(ue);
    LOG_I(UE_APP, "bye\n");

    return 0;
}

