include_directories("${CMAKE_CURRENT_SOURCE_DIR}/PHY")
include_directories("${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR_UE")

add_subdirectory(PHY)

set(FAPI_SRC
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR/fapi_nr_l1.c
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR/phy_procedures_nr_gNB.c
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR/nr_prach_procedures.c
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR/phy_frame_config_nr.c
)
add_library(fapi STATIC ${FAPI_SRC})

add_library(nr_phy STATIC nr_phy_api.c)
target_link_libraries(nr_phy PUBLIC -Wl,--start-group UTIL fapi PHY_NR -Wl,--end-group )

