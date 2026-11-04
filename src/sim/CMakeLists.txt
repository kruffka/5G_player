add_library(sim STATIC model.c ntn_channel.c ntn_csi.c beam_budget.c simulation_controller.cc orbital_math.c sim_stats_collect.cc)
target_link_libraries(sim ue_api gnb_api)