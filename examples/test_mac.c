#include <stdlib.h>
#include "model.h"
#include "utils/log.h"

#if ENABLE_GUI 
#include "gui/gui.h"
#endif

int main(int argc, char *argv[]) {

    LOG_I(TEST_MAC, "start\n");

    char config_path[256] = "/home/kruffka/nr_model/configs/test_mac.json";
// #if ENABLE_GUI 
//     main_gui(config_path);
// #endif

    nr_model_t *model = nr_model_init(config_path);
    if (model == NULL) {
        LOG_E(TEST_MAC, "Error init NR model\n");
        return -1;
    }
    

    for (int i = 0; i < 100; i++) { // 10000
        nr_model_tick(model);
    }
    // print_nr_mac_entity_stats("UE SRB1", &model->UEs[0]->stack.mac->srb[1]->stats);
    // print_nr_mac_entity_stats("gNB SRB1", &model->gNBs[0]->stack.mac->srb[1]->stats);

    nr_model_deinit(model);
    LOG_I(TEST_MAC, "bye\n");

    return 0;
}

