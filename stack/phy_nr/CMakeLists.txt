include_directories("${CMAKE_CURRENT_SOURCE_DIR}/PHY")
include_directories("${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR_UE")

add_subdirectory(PHY)

set(SCHED_SRC_RU
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR/nr_ru_procedures.c
)
add_library(SCHED_RU_LIB STATIC ${SCHED_SRC_RU})

set(SCHED_SRC_NR_gNB
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR/fapi_nr_l1.c
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR/phy_procedures_nr_gNB.c
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR/nr_prach_procedures.c
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR/phy_frame_config_nr.c
)

set(SCHED_SRC_NR_UE
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR_UE/phy_procedures_nr_ue.c
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR_UE/fapi_nr_ue_l1.c
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR_UE/harq_nr.c
  ${CMAKE_CURRENT_SOURCE_DIR}/SCHED_NR_UE/pucch_uci_ue_nr.c
)
add_library(fapi STATIC ${SCHED_SRC_NR_gNB} ${SCHED_SRC_NR_UE})

add_library(nr_phy STATIC nr_phy_api.c)
target_link_libraries(nr_phy PUBLIC -Wl,--start-group UTIL fapi PHY_NR PHY_NR_UE SCHED_RU_LIB -Wl,--end-group)

