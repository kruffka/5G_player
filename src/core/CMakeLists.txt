include_directories(${CMAKE_CURRENT_SOURCE_DIR}/time)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/log)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/config)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/threadPool)
add_library(UTIL STATIC log/log.c time/time_stat.c config/config.c)
target_link_libraries(UTIL PRIVATE cjson)
target_link_libraries(UTIL PUBLIC thread-pool)