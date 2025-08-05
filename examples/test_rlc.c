#include <stdlib.h>
#include "model.h"
#include "log.h"

int main(int argc, char *argv[]) {

    LOG_I(TEST_RLC, "start\n");

#if ENABLE_GUI 
    gui();
#endif
    nr_model_t *model = nr_model_init("../configs/test_rlc.json");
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

