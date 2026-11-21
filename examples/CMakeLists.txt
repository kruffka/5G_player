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

# All three exchange levels (rlc2rlc / mac2mac / phy2phy) via HAL, local + zmq
add_executable(test_exchange test_exchange.c)
target_link_libraries(test_exchange PRIVATE transport)

# Compact mac2mac PDU codec (NR_Sched_Rsp_t) round-trip
add_executable(test_pdu_codec test_pdu_codec.c)
target_link_libraries(test_pdu_codec PRIVATE sim ${FAPI_LIBS})

# Real mac2mac structs (compact codec) over ZMQ HAL, DL+UL on one machine
add_executable(test_mac2mac_zmq test_mac2mac_zmq.c)
target_link_libraries(test_mac2mac_zmq PRIVATE sim ${FAPI_LIBS} transport)

# USRP wrapper smoke (UHD build; open without device -> graceful NULL)
add_executable(test_usrp test_usrp.c)
target_link_libraries(test_usrp PRIVATE radio_usrp)

# PSS multi-offset search (coarse+fine) synthetic test
add_executable(test_pss_search test_pss_search.c)
target_link_libraries(test_pss_search PRIVATE sim ${FAPI_LIBS})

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