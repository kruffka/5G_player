cmake_minimum_required(VERSION 3.22)
project(nr_model)

include("cmake/macros.cmake")
include(FetchContent)

# third-party
option(ENABLE_GUI "GUI to I/O params and plots" ON)
option(INSTALL_ASN1C "Download and install ASN1C" OFF)

# cJSON for config
FetchContent_Declare(
  cJSON
  GIT_REPOSITORY https://github.com/DaveGamble/cJSON.git
  GIT_TAG        master 
)
FetchContent_MakeAvailable(cJSON)

include_directories(${cJSON_SOURCE_DIR})
include_directories(${CMAKE_CURRENT_SOURCE_DIR})
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/utils)

set(NR_RRC_FULL_DIR ${CMAKE_CURRENT_BINARY_DIR}/NR_RRC_MESSAGES)
include_directories(${NR_RRC_FULL_DIR})


# ASN1C
if (${INSTALL_ASN1C})
  FetchContent_Declare(
    asn1c
    GIT_REPOSITORY https://github.com/mouse07410/asn1c
    GIT_TAG        940dd5fa9f3917913fd487b13dfddfacd0ded06e 
  )
  FetchContent_MakeAvailable(asn1c)

  execute_process(WORKING_DIRECTORY ${asn1c_SOURCE_DIR} COMMAND autoreconf -iv)
  execute_process(WORKING_DIRECTORY ${asn1c_SOURCE_DIR} COMMAND ./configure)
  execute_process(WORKING_DIRECTORY ${asn1c_SOURCE_DIR} COMMAND make -j8)
  execute_process(WORKING_DIRECTORY ${asn1c_SOURCE_DIR} COMMAND sudo make install)
endif(${INSTALL_ASN1C})

find_program(ASN1C_EXEC_PATH asn1c HINTS /opt/asn1c/bin)
set(ASN1C_EXEC ${ASN1C_EXEC_PATH} CACHE FILEPATH "path to asn1c executable")
if(NOT ASN1C_EXEC)
    message(FATAL_ERROR "No asn1c found!
  You might want to re-run cmake .. -DINSTALL_ASN1C=1
  Or provide a path to asn1c using
  cmake .. ... --cmake-opt -DASN1C_EXEC=/path/to/asn1c
")
endif()

check_option(${ASN1C_EXEC} -gen-APER ASN1C_EXEC)
check_option(${ASN1C_EXEC} -no-gen-UPER ASN1C_EXEC)
check_option(${ASN1C_EXEC} -no-gen-JER ASN1C_EXEC)
check_option(${ASN1C_EXEC} -no-gen-BER ASN1C_EXEC)
check_option(${ASN1C_EXEC} -no-gen-OER ASN1C_EXEC)


# IMGUI
if (${ENABLE_GUI})
  # Дополнительные зависимости (GLFW и OpenGL)
  find_package(glfw3 REQUIRED)
  find_package(OpenGL REQUIRED)

  FetchContent_Declare(
      imgui
      GIT_REPOSITORY https://github.com/ocornut/imgui.git
      GIT_TAG        docking  # Ветка "docking" для продвинутых возможностей (опционально)
  )
  FetchContent_MakeAvailable(imgui)

  message(STATUS "GUI is enabled")
  add_definitions(-DENABLE_GUI=1)
  add_subdirectory(gui)
endif(${ENABLE_GUI})


# common utils
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/utils)

# 5G stack
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/stack)

# nr model api
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/src)

# examples
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/examples)
