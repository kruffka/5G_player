# USRP I/Q front-end (UHD). Опционально: без UHD собирается заглушка.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(UHD_PC uhd)
endif()

add_library(radio_usrp STATIC usrp_link.cpp usrp_openair0.cpp openair0_load.c)

if(UHD_PC_FOUND)
    target_include_directories(radio_usrp PRIVATE ${UHD_PC_INCLUDE_DIRS})
    target_link_libraries(radio_usrp PRIVATE ${UHD_PC_LIBRARIES})
    target_compile_definitions(radio_usrp PUBLIC HAVE_UHD=1)
    message(STATUS "radio: UHD enabled (${UHD_PC_LIBRARIES})")
else()
    target_compile_definitions(radio_usrp PUBLIC HAVE_UHD=0)
    message(STATUS "radio: UHD NOT found (stub)")
endif()
