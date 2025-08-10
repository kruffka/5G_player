#include <stdlib.h>
#include "model.h"
#include "log.h"

#if ENABLE_GUI 
#include "gui/gui.h"
#endif

int main(int argc, char *argv[]) {

    LOG_I(TEST_RLC, "start\n");

    char config_path[256] = "../configs/test_rlc.json";
#if ENABLE_GUI 
    main_gui();
#endif
return 0;
    nr_model_t *model = nr_model_init(config_path);
    if (model == NULL) {
        LOG_E(TEST_RLC, "Error init NR model\n");
        return -1;
    }

    for (int i = 0; i < 10000; i++) {
        nr_model_tick(model);
    }

    nr_model_deinit(model);
    LOG_I(TEST_RLC, "bye\n");

    return 0;
}

