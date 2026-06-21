add_library(ue_api STATIC ue_api.c)
target_link_libraries(ue_api nr_rrc nr_rlc nr_mac nr_phy)