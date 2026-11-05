add_library(nr_rlc_core OBJECT
            nr_rlc_entity.c
            nr_rlc_entity_am.c
            nr_rlc_entity_tm.c
            nr_rlc_entity_um.c
            nr_rlc_pdu.c
            nr_rlc_sdu.c
            nr_rlc_rx_manager.c)

target_link_libraries(nr_rlc_core PRIVATE)
# Hot RLC data path: -O3 over the project-wide -O2 (logic-neutral, deterministic).
target_compile_options(nr_rlc_core PRIVATE -O3)
add_library(nr_rlc STATIC nr_rlc_api.c)
target_link_libraries(nr_rlc PUBLIC nr_rlc_core UTIL)