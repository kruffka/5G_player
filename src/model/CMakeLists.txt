add_library(nr_model STATIC model.c)
target_link_libraries(nr_model ue_api gnb_api)