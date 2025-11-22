# TEST RLC
##################################################
add_executable(test_rlc test_rlc.c)
target_link_libraries(test_rlc PRIVATE nr_model)

if (${ENABLE_GUI})
    target_link_libraries(test_rlc PRIVATE gui)
endif(${ENABLE_GUI})

# TEST MAC
##################################################
add_executable(test_mac test_mac.cc)
target_link_libraries(test_mac PRIVATE nr_model)

if (${ENABLE_GUI})
    target_link_libraries(test_mac PRIVATE gui)
endif(${ENABLE_GUI})


# TEST PHY
##################################################
add_executable(test_phy test_phy.c)
target_link_libraries(test_phy PRIVATE nr_model)

if (${ENABLE_GUI})
    target_link_libraries(test_phy PRIVATE gui)
endif(${ENABLE_GUI})
