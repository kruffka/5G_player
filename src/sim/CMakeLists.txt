add_library(sim STATIC model.c ntn_channel.c simulation_controller.cc)
target_link_libraries(sim ue_api gnb_api)