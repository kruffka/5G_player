add_library(gnb_api STATIC gnb_api.c)
target_link_libraries(gnb_api nr_rrc nr_rlc nr_mac nr_phy)