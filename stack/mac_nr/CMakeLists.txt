include_directories(${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_COMMON/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_UE/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_gNB/)


add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_UE)

add_library(nr_mac STATIC nr_mac_api.c)