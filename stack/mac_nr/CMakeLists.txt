include_directories(${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_COMMON/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_UE/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_gNB/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/)

set(NR_UE_MAC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_UE)
set(NR_GNB_MAC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_gNB)
set(NR_MAC_COMMON_DIR ${CMAKE_CURRENT_SOURCE_DIR}/NR_MAC_COMMON)
set(NR_PHY_INTERFACE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/NR_PHY_INTERFACE)
set(NR_UE_PHY_INTERFACE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/NR_UE_PHY_INTERFACE)

set (MAC_NR_SRC_UE
  ${NR_UE_PHY_INTERFACE_DIR}/NR_IF_Module.c
  ${NR_UE_PHY_INTERFACE_DIR}/NR_Packet_Drop.c
  ${NR_UE_MAC_DIR}/config_ue.c
  ${NR_UE_MAC_DIR}/config_ue_sl.c
  ${NR_UE_MAC_DIR}/mac_tables.c
  ${NR_UE_MAC_DIR}/main_ue_nr.c
  ${NR_UE_MAC_DIR}/nr_ue_procedures.c
  ${NR_UE_MAC_DIR}/nr_ue_procedures_sl.c
  ${NR_UE_MAC_DIR}/nr_ue_scheduler.c
  ${NR_UE_MAC_DIR}/nr_ue_scheduler_sl.c
  ${NR_UE_MAC_DIR}/nr_ue_dci_configuration.c

  ${NR_UE_MAC_DIR}/nr_ue_power_procedures.c

  ${NR_UE_MAC_DIR}/nr_ra_procedures.c
)

add_library(MAC_UE_NR ${MAC_NR_SRC_UE})
add_library(MAC_NR_COMMON
            ${NR_MAC_COMMON_DIR}/nr_mac_common.c
            ${NR_MAC_COMMON_DIR}/nr_mac_common_tdd.c
            ${NR_MAC_COMMON_DIR}/nr_compute_tbs_common.c
            ${NR_MAC_COMMON_DIR}/nr_common.c
)

set(MAC_NR_SRC_GNB
  ${NR_GNB_MAC_DIR}/seq_arr.c
  ${NR_GNB_MAC_DIR}/byte_array.c
  
  ${NR_PHY_INTERFACE_DIR}/NR_IF_Module.c
  ${NR_PHY_INTERFACE_DIR}/nr_sched_response.c
  # ${NR_GNB_MAC_DIR}/main.c
  ${NR_GNB_MAC_DIR}/config.c
  # ${NR_GNB_MAC_DIR}/gNB_scheduler.c
  ${NR_GNB_MAC_DIR}/gNB_scheduler_bch.c
  ${NR_GNB_MAC_DIR}/gNB_scheduler_dlsch.c
  ${NR_GNB_MAC_DIR}/gNB_scheduler_ulsch.c
  ${NR_GNB_MAC_DIR}/gNB_scheduler_primitives.c
  # ${NR_GNB_MAC_DIR}/gNB_scheduler_phytest.c
  ${NR_GNB_MAC_DIR}/gNB_scheduler_uci.c
  # ${NR_GNB_MAC_DIR}/gNB_scheduler_srs.c
  ${NR_GNB_MAC_DIR}/gNB_scheduler_RA.c
  # ${NR_GNB_MAC_DIR}/mac_rrc_dl_handler.c
  # ${NR_GNB_MAC_DIR}/mac_rrc_ul_direct.c
  # ${NR_GNB_MAC_DIR}/mac_rrc_ul_f1ap.c
  ${NR_GNB_MAC_DIR}/nr_radio_config.c
 )

add_library(MAC_UE_GNB ${MAC_NR_SRC_GNB})
add_library(nr_mac STATIC nr_mac_api.c)

target_link_libraries(nr_mac MAC_UE_GNB MAC_UE_NR MAC_NR_COMMON SCHED_NR_UE ASN1_LIB fapi)

if (${ENABLE_GUI})
  target_sources(nr_mac PUBLIC resource_grid_if.cc)
  target_link_libraries(nr_mac gui)

endif(${ENABLE_GUI})
