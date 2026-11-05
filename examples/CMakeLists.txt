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

# Headless runner to a target simulation time (usage: run_sim <cfg> <sim_s>)
add_executable(run_sim run_sim.cc)
target_link_libraries(run_sim PRIVATE sim ${FAPI_LIBS} rt sctp z)

# Web dashboard + socket telemetry (usage: web_run <cfg> [port=8080])
add_executable(web_run web_run.cc)
target_link_libraries(web_run PRIVATE sim ${FAPI_LIBS} rt sctp z)

# ZMQ/socket transport smoke test (step 0 of )
add_executable(test_transport test_transport.c)
target_link_libraries(test_transport PRIVATE transport)

# HAL (gNB<->UE exchange) smoke: local + zmq through the same function pointers
add_executable(test_link_hal test_link_hal.c)
target_link_libraries(test_link_hal PRIVATE transport)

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