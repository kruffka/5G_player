add_executable(test_rlc test_rlc.c)
target_link_libraries(test_rlc PRIVATE ue_api)

if (${ENABLE_GUI})
    target_link_libraries(test_rlc PRIVATE gui)
endif(${ENABLE_GUI})