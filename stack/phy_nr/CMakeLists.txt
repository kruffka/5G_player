# add_subdirectory(PHY)

# add_library(nr_rlc_core OBJECT
#             nr_rlc_entity.c
#             nr_rlc_entity_am.c
#             nr_rlc_entity_tm.c
#             nr_rlc_entity_um.c
#             nr_rlc_pdu.c
#             nr_rlc_sdu.c
#             nr_rlc_rx_manager.c)
# target_link_libraries(nr_phy_core PRIVATE)

add_library(nr_phy STATIC nr_phy_api.c)
target_link_libraries(nr_phy PUBLIC UTIL)