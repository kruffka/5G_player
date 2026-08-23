# TEST RLC
##################################################
add_executable(test_rlc test_rlc.c)
target_link_libraries(test_rlc PRIVATE sim ${FAPI_LIBS})

if (${ENABLE_GUI})
    target_link_libraries(test_rlc PRIVATE gui)
endif(${ENABLE_GUI})

# TEST MAC
##################################################
add_executable(test_run_mac test_run_mac.cc)
target_link_libraries(test_run_mac PRIVATE sim ${FAPI_LIBS} rt sctp z)

add_executable(test_mac test_mac.cc)
target_link_libraries(test_mac PRIVATE sim ${FAPI_LIBS} rt sctp z)

# TEST PHY
##################################################
add_executable(test_phy test_phy.cc)
target_link_libraries(test_phy PRIVATE sim ${FAPI_LIBS})

if (${ENABLE_GUI})
    target_link_libraries(test_phy PRIVATE gui)
endif(${ENABLE_GUI})


if (OAI_WLS)
    target_link_libraries(test_mac PUBLIC wls_integration_lib)
else()
    target_link_libraries(test_mac PUBLIC nfapi_socket_lib)
endif()