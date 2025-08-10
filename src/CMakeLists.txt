# common utils
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/utils)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/ue)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/gnb)

add_library(nr_model STATIC model.c)
target_link_libraries(nr_model ue_api gnb_api)