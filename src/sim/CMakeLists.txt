add_library(sim STATIC model.c ntn_channel.c ntn_csi.c beam_budget.c simulation_controller.cc orbital_math.c sim_stats_collect.cc)
target_link_libraries(sim ue_api gnb_api)
# Hot simulation loop: -O3 over the project-wide -O2 (logic-neutral, deterministic).
target_compile_options(sim PRIVATE -O3)