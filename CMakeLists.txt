cmake_minimum_required(VERSION 3.22)
project(nr_model)

# third-party
include(FetchContent)
option(ENABLE_GUI "GUI to I/O params and plots" ON)

# IMGUI
if (${ENABLE_GUI})
    message(STATUS "GUI is enabled")
    add_definitions(-DENABLE_GUI=1)
    add_subdirectory(gui)

endif(${ENABLE_GUI})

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

# common utils
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/utils)

# 5G stack
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/stack)

# nr model api
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/src)

# examples
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/examples)
