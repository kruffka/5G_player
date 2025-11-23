add_library(sim STATIC model.c channel.c simulation_controller.cc)
target_link_libraries(sim ue_api gnb_api)