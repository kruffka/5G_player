cmake_minimum_required(VERSION 3.22)
project(nr_model)

# third-party
include(FetchContent)
option(ENABLE_GUI "GUI to I/O params and plots" ON)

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
